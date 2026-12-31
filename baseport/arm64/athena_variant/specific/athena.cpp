// SPDX-License-Identifier: Apache-2.0
// athena.cpp -- BlackBerry KEY2 (athena, Qualcomm SDM660) board for the AArch64 EKA2 port (docs/sdm660-port-plan.md).
// Constants verified on the target unit (serial kept private): runtime DTB /sys/firmware/fdt, /proc/iomem, fb0 sysfs.
//   GICv3: GICD 0x17a00000 (64 KB), GICR 0x17b00000 (1 MB, redistributor-stride 0x20000, 8 frames for 2x4 CPUs)
//   Timer: system tick from memory-mapped timer@17920000 frame 0 physical timer (SPI 8 -> INTID 40, NS-writable
//         Group 1 SPI); EL1 virtual timer PPI 3 (INTID 19) is Group 0 Secure and GICR_IGROUPR0 is RAZ/WI from NS EL1
//         on the k2fb boot path (SecurityExtn=1, DS=0), proven on-device by probe v7-v11. PSCI "smc" (A64_PsciSmc = 1).
//   CPUs: MPIDR Aff0/Aff1: cluster0 = 0x000..0x003, cluster1 = 0x100..0x103. A64_Mpidr() packs Aff3:Aff2:Aff1:Aff0
//         in 32 bits, which matches GICR_TYPER[63:32] and GICD_IROUTER's Aff1:Aff0 fields.
//   Splash framebuffer: cont_splash_mem @ 0x9d400000 (reserved 0x2300000 = 35 MB, excluded from RAM banks by both
//         /reserved-memory and A64_IoRegions); ABL DisplayDxe scanout pitch 4320 B (1080 px x 4 B, unpadded),
//         physical panel 1080x1620. (Linux fb0 later reports line_length 4352 for its own fbdev surface, not ABL's.)
// No UART driver (UARTDM 0x0c170000 is not PL011): the console draws into the splash framebuffer via A64_Io().
// Storage: no block driver in variant_drivers() -> weak A64BlkDev_Init -> RAM C: (Media.IRam) only.
#include "board.h"
#include "font.h"

typedef unsigned int TUint32;
typedef unsigned long long TUint64;

#define SYSREG(r)		({ TUint64 _v; __asm__ __volatile__("mrs %0, " #r : "=r"(_v)); _v; })
#define SYSREG_W(r, v)	__asm__ __volatile__("msr " #r ", %0" :: "r"((TUint64)(v)) : "memory")

#ifndef ATHENA_CPU_LIMIT
#define ATHENA_CPU_LIMIT 8
#endif

extern "C" {
const char* const A64_BoardName = "BlackBerry KEY2 (athena)";
const unsigned long A64_GicdBase = 0x17a00000, A64_GicrBase = 0x17b00000;
const unsigned long A64_HeapBase = 0x84000000, A64_HeapSize = 0x01000000;	// 16 MB below wlan_msa_guard@85600000 (nkernsa)
const int A64_PsciSmc = 1;
const int A64_HoldResults = 1;		// a human reads the result off the screen
const unsigned int A64_TimerPpi = 40;	// system tick INTID: MMIO timer frame 0 phys timer SPI (INTID 40), routed via GICD to CPU 0
unsigned long A64_MmioTimerBase = 0x17921000;	// non-0 selects MMIO timer tick (frame 0 TVAL +0x28, CTL +0x2c) in a64_platform.cpp
int A64_MmioTimerIsVirt = 0;		// 0 = physical timer registers (+0x28/+0x2c)
// SMP (Phase 3): Group 1 NS SPI software doorbells replace SGI IPIs (SGIs/PPIs 0-31 are Secure Group 0 under k2fb
// NS EL1; GICD_TYPER.MBIS=1 on this GIC-500). INTIDs 55..62 = SPIs 23..30: DTB-verified free of every peripheral IRQ
// (avoids SPI 18 = INTID 50 PMIC bat-if and SPI 22 = INTID 54 gladiator), clear of INTID 36 (secure) and timer
// INTIDs 39..46, and inside the hardware-verified NS-controllable GICD_ISENABLER1 mask (0xffffffef). Static IROUTER
// per target CPU; GICD_SETSPI_NSR / CLRSPI_NSR trigger and clear them. Never touches Group 0 or FIQ.
unsigned long A64_IpiDoorbellBase = 55;	// non-0 enables SPI doorbell IPIs in a64_platform.cpp / a64s_ncsched.cpp
// Per-CPU MMIO timer frames from DTB timer@17920000: frame 0 phys 0x17921000 / INTID 40 (CPU0, unchanged),
// frame n (1..6) phys 0x17921000 + (n+1)*0x1000 / INTID 40+n (CPU1..CPU6). Hardware CNTTIDR=0x01111117 has 7 frames
// (0..6) only, so logical CPU 7 (and any frame whose CNTACRn lacks NS RPCT|RWPT=0x21) ticks via CPU 0's doorbell kick.
// Frames 0..6 + CNTCTLBase all lie inside the already mapped Device region {0x17920000, 0x10000}.
unsigned long A64_MmioTimerPerCpu = (ATHENA_CPU_LIMIT > 1) ? 1UL : 0UL;
unsigned long A64_CntCtlBase = 0x17920000UL;
unsigned long A64_MmioTimerFramePhys[8] = {
	0x17921000UL, 0x17923000UL, 0x17924000UL, 0x17925000UL,
	0x17926000UL, 0x17927000UL, 0x17928000UL, 0UL
};
const unsigned int A64_UserCpuAffinity = 0xffffffff;	// any online CPU

// PSCI target_cpu / GIC IROUTER affinity value for logical CPU aCpu. Logical 0 is MPIDR 0x0 (A73 cluster cpu0).
// Past ATHENA_CPU_LIMIT return cluster 2 (0x200), which does not exist on SDM660: PSCI AFFINITY_INFO answers
// INVALID_PARAMETERS (-2), so a64_platform.cpp's A64_CpuCount() stops at exactly ATHENA_CPU_LIMIT CPUs.
unsigned int A64_CpuMpidr(int aCpu)
	{
	static const unsigned int kMpidr[8] = { 0x000, 0x001, 0x002, 0x003, 0x100, 0x101, 0x102, 0x103 };
	if (aCpu < 0 || aCpu >= ATHENA_CPU_LIMIT || aCpu >= 8)
		return 0x200u;
	return kMpidr[aCpu];
	}

// Minimal IO window map (KPrimaryIOBase..KPrimaryIOEnd is 32 MB). All sizes page multiples and all inside the
// low-4GB / non-RAM address space; only the framebuffer carve-out lies in RAM and is DTB reserved anyway.
const SA64IoRegion A64_IoRegions[] = {
	{ 0x17a00000, 0x00200000, 1 },		// GICv3 distributor + redistributors (0x17a00000..0x17c00000)
	{ 0x00778000, 0x00007000, 1 },		// qcom,rpm-msg-ram (RPM GLINK FIFOs + TOC at 0x77ef00)
	{ 0x17911000, 0x00001000, 1 },		// APCS HMSS global (0x17911008 kick reg = BIT(0))
	{ 0x9d400000, 0x01000000, 2 },		// splash framebuffer: first 16 MB of cont_splash (one 4320 x 1620 B frame = 0x6ac800 B)
	{ 0x17817000, 0x00001000, 1 },		// APSS watchdog (mapped for read-only identification; not armed here)
	{ 0x17920000, 0x00010000, 1 },		// arm,armv7-timer-mem control + frame 0 (MMIO timer SPI tick, NS EL1 reachable)
	{ 0x00100000, 0x00094000, 1 },		// P4: GCC clocks/votes (BLSP1 AHB vote 0x52004, QUP1 RCG 0x19020, QUP4 RCG 0x1f020)
	{ 0x0c175000, 0x00001000, 1 },		// P4: BLSP1 QUP1 I2C (physical keyboard STMPE at 0x40)
	{ 0x0c178000, 0x00001000, 1 },		// P4: BLSP1 QUP4 I2C (screen touch Synaptics RMI4 at 0x70)
	{ 0x0c1b6000, 0x00001000, 1 },		// T3d: BLSP2 QUP2 I2C (i2c_6: TFA98xx@34 + AK4376@10)
	{ 0x03100000, 0x00200000, 1 },		// P4: TLMM SOUTH tile (gpio2/3 QUP1 SDA/SCL, gpio42 keyboard vdd, gpio48 TFA98xx rst)
	{ 0x03500000, 0x00100000, 1 },		// T3d: TLMM CENTER tile (gpio22/23 i2c_6 SDA/SCL)
	{ 0x03900000, 0x00100000, 1 },		// P4: TLMM NORTH tile (gpio13/14/15/61/67 + microSD CD gpio54 read-only; GPIO 53 panel reset never touched)
	{ 0x15070000, 0x00010000, 1 },		// T3j: LPI TLMM (ter_mi2s gpio4/5/6/7 func4 drv8 for TFA9892@0x34)
	{ 0x05100000, 0x00040000, 1 },		// T3k: lpass_q6_smmu (msm_audio_ion stream 1 S1-bypass for ADSP ASM DMA)
	{ 0x0c084000, 0x00001000, 1 },		// microSD slot SDHCI (sdhci@c084000, mmc1) -- READ-ONLY driver only; internal eMMC 0x0c0c4000 NEVER mapped
	{ 0x0800f000, 0x00001000, 1 },		// SPMI PMIC arbiter core (battery read-only FG telemetry; ee0 observer EXT_READL only)
	{ 0x09400000, 0x00020000, 1 },		// SPMI observer channels 0..511 (read-only EXT_READL; no channel write pages mapped)
	{ 0x0a800000, 0x00100000, 1 },		// USB3 DWC3 core + QSCRATCH (+0xf8800): ssusb@a800000 HS CDC-ACM monitor only
	{ 0x0c012000, 0x00001000, 1 },		// QUSB2 HS PHY (qusb@c012000, qusb2phy rev1) for USB CDC-ACM monitor
	{ 0x01fcb000, 0x00001000, 1 },		// TCSR USB digital clamp tcsr_clamp_dig_n_1p8 (0x01fcb24c, cleared for USB device mode)
	{ 0x86000000, 0x00200000, 2 },		// SMEM (Normal NC; modem shared-memory area only)
	{ 0x01f43000, 0x00001000, 1 },		// TCSR hwlock 3 for SMEM (Device-nGnRE)
	{ 0x04180000, 0x00001000, 1 },		// MSS RMB
	{ 0x04080000, 0x00001000, 1 },		// QDSP6SS MSS reset/power
	{ 0x016c0000, 0x00040000, 1 },		// WLAN ANOC2 SMMU (0x40000 bytes)
	{ 0x18800000, 0x00260000, 1 },		// WCN3990 WLAN MMIO (CE windows + shadow registers)
	{ 0x00793000, 0x00001000, 1 },		// SoC PRNG MMIO (future HAL helper)
};
const int A64_IoRegionCount = sizeof(A64_IoRegions) / sizeof(A64_IoRegions[0]);

// Extra RAM hole [0x95000000, 0xA2000000) is passed to a64boot.cpp RamMap via BOOT_DEFS in variant.conf
// (A64_BOOT_RAM_HOLE_BASE / _SIZE): pre-MMU boot must never call board functions linked at ROM-linear VMA.

const unsigned long A64_FbPhys = 0x9d400000;
const int A64_FbWidth = 1080, A64_FbHeight = 1620, A64_FbStride = 4320;	// measured ABL splash scanout pitch (calibration probe)
}

// Persistent kernel log ring (a64_dbgmon.cpp LogInit; weak default returns 0). Sits inside the already mapped
// Normal NC splash window {0x9d400000, 0x01000000, 2} at +0xb00000, well past the single visible 1080x1620 BGRA
// frame (0x6ac800 B, ends at 0x9daac800), and inside DTB reserved splash_region@9d400000 (36 MiB). Survives a warm
// reset so `lastlog` can recover the final ~64 KB of logs after a crash or hard hang even when USB TX died.
extern "C" unsigned long A64_LastLogPhys() { return 0x9df00000; }

/* --- framebuffer text console (same proven pattern as oneplus_fajita.cpp) ------------------------------------ */
#define KFb A64_Io(0x9d400000)
static const int KFbW = 1080, KFbH = 1620, KFbStride = 4320;
static const int KCols = KFbW / FONT_W, KRows = KFbH / FONT_H;
static const int KPinRows = 8;		// rows 1..8: pinned failure lines; console scrolls below them
static int gCol, gRow;
static int gFirstRow = 1 + KPinRows;
static const int KOverlayPixels = 240;	// dev mode: overlay strip height once the user side owns the screen
#ifndef A64_CONSOLE
#define A64_CONSOLE 1
#endif
static int gConsoleOn = A64_CONSOLE;
static int gShared;

static void DrawGlyph(int aCol, int aRow, char c, TUint32 aFg, TUint32 aBg = 0xFF000000)
	{
	const unsigned int* g = (c >= FONT_FIRST && c <= FONT_LAST) ? KFont[c - FONT_FIRST] : KFont[0];
	volatile TUint32* p = (volatile TUint32*)(KFb + (unsigned long)aRow * FONT_H * KFbStride + aCol * FONT_W * 4);
	for (int y = 0; y < FONT_H; ++y, p += KFbStride / 4)
		for (int x = 0; x < FONT_W; ++x)
			p[x] = (g[y] & (0x80000000u >> x)) ? aFg : aBg;
	}

static void ClearRow(int aRow)
	{
	volatile TUint32* p = (volatile TUint32*)(KFb + (unsigned long)aRow * FONT_H * KFbStride);
	for (int i = 0; i < FONT_H * KFbStride / 4; ++i) p[i] = 0xFF000000;
	}

static void NewLine()
	{
	gCol = 0;
	if (++gRow >= KRows - 1) gRow = gFirstRow;	// wrap instead of scrolling (pixel-safe)
	ClearRow(gRow);
	ClearRow(gRow + 1 < KRows ? gRow + 1 : gFirstRow);
	}

/* Full-kernel (ekern) summary mirror: pins key [iram]/[media]/[probe]/[user]/panic lines on rows 1..8 and draws
 * a green/red/blue verdict on row 0 so a single photo suffices. Stays inactive for nkernsa runs, which drive
 * A64_ConsoleStatus themselves (sets gStatusByTest). Plain C++ helpers only (no libc string functions linked). */
static int gStatusByTest;
static void DrawStatusBar(const char* aMsg, TUint32 aBg)
	{
	char buf[KCols + 1];
	int n = 0;
	buf[n++] = ' ';
	for (const char* p = aMsg; *p && n < KCols; ++p) buf[n++] = *p;
	while (n < KCols) buf[n++] = ' ';
	for (int i = 0; i < KCols; ++i) DrawGlyph(i, 0, buf[i], 0xFFFFFFFF, aBg);
	}
static bool HasSub(const char* s, const char* sub)
	{
	for (const char* p = s; *p; ++p)
		{
		const char* a = p; const char* b = sub;
		while (*b && *a == *b) { ++a; ++b; }
		if (!*b) return true;
		}
	return false;
	}
static char gPinText[KPinRows][KCols + 1];
static TUint32 gPinBg[KPinRows];
static TUint32 gBarBg = 0xFF103060;
static volatile unsigned gHbTicks;
static int gStage, gFaultFlag, gIrOk, gIrFail, gPrOk, gPrFail, gUsOk, gUsFail, gCfOk, gCfFail;

static void DrawPinSlot(int aSlot)
	{
	const char* t = gPinText[aSlot];
	TUint32 bg = gPinBg[aSlot];
	int i = 0;
	for (; i < KCols && t[i]; ++i) DrawGlyph(i, 1 + aSlot, t[i], 0xFFFFFFFF, bg);
	for (; i < KCols; ++i) DrawGlyph(i, 1 + aSlot, ' ', 0xFFFFFFFF, bg);
	}
static void SetPinSlot(int aSlot, const char* aLine, TUint32 aBg)
	{
	if (aSlot < 0 || aSlot >= KPinRows) return;
	int i = 0;
	for (; i < KCols && aLine[i]; ++i) gPinText[aSlot][i] = aLine[i];
	gPinText[aSlot][i] = 0;
	gPinBg[aSlot] = aBg;
	DrawPinSlot(aSlot);
	}
static void AppendDec(char* aBuf, int& aN, int aMax, int aV)
	{
	char d[12]; int k = 0;
	if (aV < 0 && aN < aMax) { aBuf[aN++] = '-'; aV = -aV; }
	unsigned u = (unsigned)aV;
	do { d[k++] = (char)('0' + u % 10); u /= 10; } while (u && k < 10);
	while (k && aN < aMax) aBuf[aN++] = d[--k];
	}
static void RefreshEkernBar()
	{
	char buf[80];
	const char* msg;
	TUint32 bg;
	if (gFaultFlag || gCfFail) { msg = "RESULT FAULT st="; bg = 0xFF8B0000; }
	else if (gIrFail || gPrFail || gUsFail) { msg = "RESULT FAIL st="; bg = 0xFF8B0000; }
	else if (gCfOk) { msg = "RESULT PASS USERSIDE=1 FAT C: st="; bg = 0xFF105830; }
	else if (gIrOk && gPrOk && gUsOk) { msg = "RESULT PASS IRAM+probe+A32 st="; bg = 0xFF105830; }
	else { msg = "ekern U0 running st="; bg = 0xFF103060; }
	int n = 0;
	int maxText = KCols - 14;						// leave right-most 14 columns for the tick heartbeat
	if (maxText > 60) maxText = 60;
	for (const char* p = msg; *p && n < maxText; ++p) buf[n++] = *p;
	AppendDec(buf, n, maxText + 4, gStage);
	buf[n] = 0;
	gBarBg = bg;
	DrawStatusBar(buf, bg);
}
static void DrawHeartbeatDigits()
	{
	if (gStatusByTest || !gConsoleOn) return;
	// Draw raw decimal tick count right-aligned in the last 12 columns of row 0 (over spaces cleared here)
	unsigned v = gHbTicks;
	char tmp[16];
	int k = 0;
	do { tmp[k++] = (char)('0' + v % 10); v /= 10; } while (v && k < 12);
	char slots[12];
	for (int i = 0; i < 12; ++i) slots[i] = ' ';
	int start = 12 - k;
	for (int i = 0; i < k; ++i) slots[start + i] = tmp[k - 1 - i];
	for (int i = 0; i < 12; ++i)
		DrawGlyph(KCols - 12 + i, 0, slots[i], 0xFFFFFFFF, gBarBg);
}
extern "C" void A64_TickHeartbeat()
	{
	if (gStatusByTest) return;
	unsigned t = ++gHbTicks;
	if ((t % 50u) == 0)							// every 50 ticks (50 ms at 1 kHz): ~8 glyph writes, ISR-cheap
		DrawHeartbeatDigits();
	}
static void RedrawAllEkernPins()
	{
	if (!gConsoleOn) return;
	for (int s = 0; s < KPinRows; ++s) DrawPinSlot(s);
	RefreshEkernBar();
	DrawHeartbeatDigits();
}
static void EkernSummaryLine(const char* line)
	{
	bool hit = false;
	const TUint32 PBG = 0xFF103860, FBG = 0xFF700000;	// blue-ish progress pins, dark red fault pins
	// Note: [exc] kernel abort also prints for EXPECTED trapped probes (A64Probe TExcTrap reads 0x0BAD0000 and
	// recovers with -38, followed by [probe] PASS) -- it must NOT be treated as fatal. Likewise user SWP/LDRD
	// fix-ups raise expected user aborts. Real fatal paths always print FAULT: / *** CRASH / *** unexpected /
	// PANIC / FATAL or go through StartCrashDebugger -> A64_CrashReset (slot 7 root-cause line stays first).
	if (HasSub(line, "FAULT:") || HasSub(line, "*** CRASH") || HasSub(line, "*** unexpected") ||
	    HasSub(line, "PANIC") || HasSub(line, "FATAL") || HasSub(line, " Panic "))
		{
		if (!gFaultFlag) SetPinSlot(7, line, FBG);
		gFaultFlag = 1; hit = true;
		}
	if (HasSub(line, "[iram]"))
		{
		if (HasSub(line, "FAIL")) gIrFail = 1; else if (HasSub(line, "PASS")) gIrOk = 1;
		SetPinSlot(0, line, PBG); if (gStage < 12) gStage = 12; hit = true;
		}
	if (!HasSub(line, "[iram]") && (HasSub(line, "InstallPhysicalDevice(Media.IRam)") || HasSub(line, "IRAM = local drive")))
		{ SetPinSlot(1, line, PBG); hit = true; }
	if (HasSub(line, "[probe] PASS") || HasSub(line, "[probe] FAIL"))
		{
		if (HasSub(line, "FAIL")) gPrFail = 1; else gPrOk = 1;
		SetPinSlot(2, line, PBG); if (gStage < 15) gStage = 15; hit = true;
		}
	if (HasSub(line, "[exstart]"))
		{
		SetPinSlot(3, line, PBG);
		int ns = 0;
		if (HasSub(line, "SecondaryInfo begin")) ns = 20;
		else if (HasSub(line, "SecondaryInfo r=")) ns = 21;
		else if (HasSub(line, "ProcessCreate r=")) ns = 22;
		else if (HasSub(line, "Loaded r=")) ns = 23;
		else if (HasSub(line, "Resume begin")) ns = 24;
		else if (HasSub(line, "Resume done")) ns = 25;
		if (ns > gStage) gStage = ns;
		hit = true;
		}
	if (HasSub(line, "[proc]"))
		{
		SetPinSlot(4, line, PBG);
		if (gStage < 30) gStage = 30;
		hit = true;
		}
	if (HasSub(line, "[user]"))
		{
		int ns = 0;
		if (HasSub(line, "hello")) ns = 31;
		else if (HasSub(line, "NTickCount")) ns = 32;
		else if (HasSub(line, "ThreadId")) ns = 33;
		else if (HasSub(line, "spun")) ns = 34;
		else if (HasSub(line, "SWP")) ns = 35;
		else if (HasSub(line, "LDRD")) ns = 36;
		if (HasSub(line, "hello") || HasSub(line, "NTickCount") || HasSub(line, "ThreadId") || HasSub(line, "spun"))
			SetPinSlot(5, line, PBG);
		else
			SetPinSlot(6, line, PBG);
		if (HasSub(line, "PASS")) { gUsOk = 1; ns = 37; }
		else if (HasSub(line, "FAIL")) { gUsFail = 1; ns = 38; }
		if (ns > gStage) gStage = ns;
		hit = true;
		}
	if (HasSub(line, "[cfat]"))
		{
		if (HasSub(line, "FAIL")) { gCfFail = 1; gFaultFlag = 1; SetPinSlot(7, line, FBG); SetPinSlot(1, line, FBG); if (gStage < 60) gStage = 60; }
		else if (HasSub(line, "PASS")) { gCfOk = 1; SetPinSlot(1, line, 0xFF105830); SetPinSlot(2, line, 0xFF105830); gStage = 61; }
		else { SetPinSlot(2, line, PBG); if (gStage < 50) gStage = 50; }
		hit = true;
		}
	if (gCfOk && !gFaultFlag)
		SetPinSlot(7, "USERSIDE=1 OK: C: FAT mount/format + file R/W on IRAM", 0xFF105830);
	else if (gIrOk && gPrOk && gUsOk && !gFaultFlag && !gPinText[7][0])
		SetPinSlot(7, "ALL 3 PASS OK: IRAM + probe + A32 EL0 (idle alive)", 0xFF105830);
	if (hit) RedrawAllEkernPins();
	}
static void EkernSummaryChar(char c)
	{
	static char line[180];
	static int len;
	if (c == '\n')
		{
		line[len] = 0;
		if (len) EkernSummaryLine(line);
		len = 0;
		}
	else if (c >= 32 && len < (int)sizeof(line) - 1)
		line[len++] = c;
	}

extern "C" void A64_DebugPutc(char c)
	{
	static int started;
	if (!gConsoleOn)
		return;
	if (!gStatusByTest) EkernSummaryChar(c);
	if (!started)
		{
		// Wipe the ENTIRE framebuffer so stale ABL fastboot/menu pixels can never masquerade as a live bootloader UI.
		started = 1;
		gRow = gFirstRow;
		for (int r = 0; r < KRows; ++r) ClearRow(r);
		RedrawAllEkernPins();
		}
	if (c == '\r') return;
	if (c == '\n') { NewLine(); return; }
	DrawGlyph(gCol, gRow, c, 0xFF00FF66);
	if (++gCol >= KCols) NewLine();
	}

extern "C" void A64_ConsoleStatus(const char* aTest, unsigned aLines, unsigned aFails, unsigned aSecs)
	{
	char buf[KCols + 1];
	int n = 0;
	gStatusByTest = 1;
	auto put = [&](const char* s) { while (*s && n < KCols) buf[n++] = *s++; };
	auto num = [&](unsigned v) { char d[12]; int i = 0; do { d[i++] = (char)('0' + v % 10); v /= 10; } while (v); while (i && n < KCols) buf[n++] = d[--i]; };
	put(" "); num(aSecs); put("s  lines "); num(aLines); put("  FAIL "); num(aFails); put("  | "); put(aTest);
	while (n < KCols) buf[n++] = ' ';
	TUint32 bg = aFails ? 0xFF8B0000 : 0xFF103060;
	for (int i = 0; i < KCols; ++i)
		DrawGlyph(i, 0, buf[i], 0xFFFFE066, bg);
	}

extern "C" void A64_ConsoleReserveTop(int aPixels)
	{
	gShared = 1;
	if (!gConsoleOn)
		return;
	// Keep the kernel console directly below pinned rows 1..KPinRows during bring-up: pushing gFirstRow down to the
	// bottom left a band of stale ABL fastboot/menu pixels in the middle of the screen (looked like ABL menu hang).
	(void)aPixels;
	gFirstRow = 1 + KPinRows;
	gCol = 0;
	gRow = gFirstRow;
	for (int r = gFirstRow; r < KRows; ++r)
		ClearRow(r);
	RedrawAllEkernPins();
	}

extern "C" void A64_ConsoleShow(int aOn)
	{
	gConsoleOn = aOn != 0;
	if (gConsoleOn && gShared)
		{
		for (int r = gFirstRow; r < KRows; ++r)
			ClearRow(r);
		RedrawAllEkernPins();
		}
	}

extern "C" int A64_ConsoleShown() { return gConsoleOn; }

// P4 bring-up status strip drawn directly into the splash framebuffer at glyph rows 10..21 (12 slots, well below
// the eshell prompt area). Independent of gConsoleOn. Drawn immediately on text/color change; a periodic timer in
// athena_qup.cpp calls A64_P4RedrawStatus() + A64_P4TouchOverlay() every 300 ms so EWSRV repainting its white window
// cannot permanently erase diagnostics or the touch indicator box.
// Weak no-op fallback so standalone nkernsa (which links board.o without variant_drivers' QUP objects) still
// links; full kernel links athena_qup.o's strong definition and overrides it cleanly.
extern "C" __attribute__((weak)) void AthenaQupEnsureStatusTimer(void) {}

extern "C" int A64_P4OverlayOff =
#ifdef A64_P4_OVERLAY_OFF
	1;				// clean full-screen UI build (neoui): skip P4 status strip, indicator box and red touch trace
#else
	0;
#endif

static char gP4Cache[12][KCols + 1];
static TUint32 gP4Color[12];
static int gP4Used[12];

static void P4DrawRow(int aSlot)
	{
	for (int c = 0; c < KCols; ++c)
		DrawGlyph(c, 10 + aSlot, gP4Cache[aSlot][c], gP4Color[aSlot], 0xFF101820u);
	}

extern "C" void A64_P4Status(int aSlot, const char* aText, unsigned aColor)
	{
	if (A64_P4OverlayOff)
		return;							// also skips starting the 300 ms status redraw timer
	if (aSlot < 0 || aSlot >= 12)
		return;
	char tmp[KCols + 1];
	int n = 0;
	for (; n < KCols && aText && aText[n]; ++n)
		tmp[n] = aText[n];
	for (; n < KCols; ++n)
		tmp[n] = ' ';
	tmp[KCols] = 0;
	bool same = gP4Used[aSlot] && gP4Color[aSlot] == (TUint32)aColor;
	for (int c = 0; c < KCols && same; ++c)
		if (gP4Cache[aSlot][c] != tmp[c])
			same = false;
	if (same)
		return;
	gP4Used[aSlot] = 1;
	gP4Color[aSlot] = (TUint32)aColor;
	for (int c = 0; c <= KCols; ++c)
		gP4Cache[aSlot][c] = tmp[c];
	P4DrawRow(aSlot);
	// Start the background status redraw timer lazily on first status line (thread context).
	AthenaQupEnsureStatusTimer();
	}

extern "C" void A64_P4RedrawStatus()
	{
	if (A64_P4OverlayOff)
		return;
	for (int s = 0; s < 12; ++s)
		if (gP4Used[s])
			P4DrawRow(s);
	}

// Kern::Restart (also triggered on controlled reboot paths): PSCI SYSTEM_RESET (SMC 0x84000009, conduit "smc").
// Never writes a boot reason or touches boot/recovery slots -> resets into normal boot. Faults use A64_CrashReset
// (weak default wfi loop in console_io.cpp) so crash text stays on screen for a human.
extern "C" void A64_Restart(int)
	{
	register unsigned long x0 __asm__("x0") = 0x84000009ul;
	register unsigned long x1 __asm__("x1") = 0;
	register unsigned long x2 __asm__("x2") = 0;
	register unsigned long x3 __asm__("x3") = 0;
	__asm__ __volatile__("smc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3) : "memory");
	for (;;) __asm__ __volatile__("wfi");
	}

int A64Log_Read(unsigned long& aPos, unsigned char* aBuf, int aMax);	// a64_dbgmon.cpp: TUint32 is unsigned long

namespace
	{
	void CrashPutStr(char* b, int& p, const char* s)
		{
		while (*s && p < KCols) b[p++] = *s++;
		b[p] = 0;
		}
	void CrashPutHex(char* b, int& p, TUint32 v, int digits)
		{
		for (int i = digits - 1; i >= 0 && p < KCols; --i)
			b[p++] = "0123456789abcdef"[(v >> (4 * i)) & 0xf];
		b[p] = 0;
		}
	void CrashDrawRow(int aRow, const char* s, TUint32 bg)
		{
		if (aRow < 0 || aRow >= KRows) return;
		int i = 0;
		for (; s[i] && i < KCols; ++i) DrawGlyph(i, aRow, s[i], 0xFFFFFFFF, bg);
		for (; i < KCols; ++i) DrawGlyph(i, aRow, ' ', 0xFFFFFFFF, bg);
		}
	}

// Called by NKern::NotifyCrash and A::StartCrashDebugger (both disable interrupts and halt right after). On clean-screen
// builds (gConsoleOn == 0) A64_DebugPutc returns early, so a FAULT: line never reaches EkernSummaryLine/gFaultFlag.
// Draw real ESR/FAR/ELR plus the last 20 lines of the A64Log kernel log ring directly onto framebuffer rows 0..23.
extern "C" void A64_CrashReset()
	{
	if (gStatusByTest)
		return;
	static char hdr[80], lines[20][KCols + 1], chunk[1024];
	TUint64 esr = SYSREG(esr_el1), far = SYSREG(far_el1), elr = SYSREG(elr_el1), spsr = SYSREG(spsr_el1);
	gFaultFlag = 1;
	int p = 0;
	CrashPutStr(hdr, p, " CRASH DUMP: clean-screen kernel halt (see ESR/FAR/log below)");
	CrashDrawRow(0, hdr, 0xFF8B0000);

	p = 0; CrashPutStr(hdr, p, "ESR="); CrashPutHex(hdr, p, (TUint32)esr, 8);
	CrashPutStr(hdr, p, " EC="); CrashPutHex(hdr, p, (TUint32)((esr >> 26) & 0x3f), 2);
	CrashPutStr(hdr, p, " SPSR="); CrashPutHex(hdr, p, (TUint32)spsr, 8);
	CrashDrawRow(1, hdr, 0xFF600000);

	p = 0; CrashPutStr(hdr, p, "FAR lo="); CrashPutHex(hdr, p, (TUint32)far, 8);
	CrashPutStr(hdr, p, " hi="); CrashPutHex(hdr, p, (TUint32)(far >> 32), 4);
	CrashPutStr(hdr, p, "  ELR lo="); CrashPutHex(hdr, p, (TUint32)elr, 8);
	CrashPutStr(hdr, p, " hi="); CrashPutHex(hdr, p, (TUint32)(elr >> 32), 4);
	CrashDrawRow(2, hdr, 0xFF600000);

	for (int i = 0; i < 20; ++i) lines[i][0] = 0;
	unsigned long pos = 0;
	int total = 0;
	for (;;)
		{
		int n = A64Log_Read(pos, (unsigned char*)chunk, (int)sizeof(chunk));
		if (n <= 0) break;
		int st = 0;
		for (int k = 0; k <= n; ++k)
			{
			if (k == n || chunk[k] == '\n')
				{
				while (st < k && (chunk[st] == '\r' || chunk[st] < 32)) ++st;
				if (k > st)
					{
					int slot = (int)(total % 20), m = 0;
					for (int j = st; j < k && m < KCols; ++j)
						if (chunk[j] >= 32 && chunk[j] < 127) lines[slot][m++] = chunk[j];
					lines[slot][m] = 0;
					if (m > 0) ++total;
					}
				st = k + 1;
				}
			}
		}
	p = 0; CrashPutStr(hdr, p, "Last kernel log lines (A64Log ring):");
	CrashDrawRow(3, hdr, 0xFF103060);
	int count = total < 20 ? (int)total : 20;
	for (int i = 0; i < count; ++i)
		{
		int slot = (int)((total - count + i) % 20);
		CrashDrawRow(4 + i, lines[slot], i == count - 1 ? 0xFF700000 : 0xFF101010);
		}
	}

extern "C" void A64_ConsolePin(int aSlot, const char* aText)
	{
	if (aSlot < 0 || aSlot >= KPinRows) return;
	SetPinSlot(aSlot, aText, 0xFF600000);
	}

/* --- MMU for nkernsa (full kernel builds its own tables in a64boot.cpp) ---------------------------------------
 * Identity map with 1 GB L1 -> 2 MB L2 blocks:
 *   0x00000000..0x00200000 -> phys 0x17a00000 GICv3 (Device-nGnRnE, XN)  -- NB: VA 0x0 L2 only used if VA low mapped;
 *     map GIC at its own 1 GB region? GIC is at 0x17a00000 which is inside L1[0] (VA 0..1 GB): map L2Dev VA 0 block
 *     for 0x17a00000 directly (VA == PA), like bonito/fajita do.
 *   0x80000000..0x85600000 (86 MB) Normal WB: kernel image, stacks, DTB and nkernsa heap, stops BEFORE wlan guard
 *     and all modem/DSP/SMEM carve-outs at 0x85600000+ (unmapped = no speculative access to TZ/modem memory).
 *   0x9d400000 + 16 MB Normal NC: splash framebuffer.
 */
static TUint64 gL1[512] __attribute__((aligned(4096)));
static TUint64 gL2Dev[512] __attribute__((aligned(4096)));		// VA 0x00000000-0x3fffffff
static TUint64 gL2Ram[512] __attribute__((aligned(4096)));		// VA 0x80000000-0xbfffffff

enum { KAttrDev = 0, KAttrWb = 1, KAttrNc = 2 };

static void MapBlocks(TUint64* aL2, TUint64 aL2Base, TUint64 aPa, TUint64 aSize, int aAttr)
	{
	const TUint64 KAf = 1ull << 10, KInnerSh = 3ull << 8, KXn = (1ull << 54) | (1ull << 53);
	for (TUint64 a = aPa; a < aPa + aSize; a += 0x200000)
		{
		TUint64 d = a | 1 | KAf | ((TUint64)aAttr << 2);
		d |= (aAttr == KAttrDev) ? KXn : KInnerSh;
		aL2[(a - aL2Base) >> 21] = d;
		}
	}

static void MmuEnable()
	{
	SYSREG_W(mair_el1, 0x44FF00ull);		// attr0 Device-nGnRnE, attr1 Normal WB, attr2 Normal NC
	SYSREG_W(tcr_el1, 32ull | (1ull << 8) | (1ull << 10) | (3ull << 12) | (1ull << 23));
	SYSREG_W(ttbr0_el1, (TUint64)(unsigned long)gL1);
	__asm__ __volatile__("dsb ish\n\ttlbi vmalle1\n\tdsb ish\n\tisb" ::: "memory");
	SYSREG_W(sctlr_el1, SYSREG(sctlr_el1) | 1 | (1 << 2) | (1 << 12));
	__asm__ __volatile__("isb" ::: "memory");
	}

extern "C" void A64_MmuInit()
	{
	MapBlocks(gL2Dev, 0x00000000, 0x17a00000, 0x00200000, KAttrDev);
	MapBlocks(gL2Dev, 0x00000000, 0x17800000, 0x00200000, KAttrDev);	// 0x17800000..0x17a00000: MMIO timer @0x17920000 (L2 index 0xBC)
	MapBlocks(gL2Ram, 0x80000000, 0x80000000, 0x05600000, KAttrWb);	// 0x80000000..0x85600000, below modem carve-outs
	MapBlocks(gL2Ram, 0x80000000, 0x9d400000, 0x01000000, KAttrNc);	// 0x9d400000..0x9e000000 splash fb
	gL1[0] = (TUint64)(unsigned long)gL2Dev | 3;		// VA 0..1 GB (only 0x17a00000 populated)
	gL1[2] = (TUint64)(unsigned long)gL2Ram | 3;		// VA 0x80000000..0xbfffffff
	__asm__ __volatile__("dsb ishst" ::: "memory");
	MmuEnable();
	}

extern "C" void A64_MmuInitAp() { MmuEnable(); }
