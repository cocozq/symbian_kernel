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
	{ 0x9d400000, 0x01000000, 2 },		// splash framebuffer: first 16 MB of cont_splash (one 4320 x 1620 B frame = 0x6ac800 B)
	{ 0x17817000, 0x00001000, 1 },		// APSS watchdog (mapped for read-only identification; not armed here)
	{ 0x17920000, 0x00010000, 1 },		// arm,armv7-timer-mem control + frame 0 (MMIO timer SPI tick, NS EL1 reachable)
};
const int A64_IoRegionCount = sizeof(A64_IoRegions) / sizeof(A64_IoRegions[0]);

const unsigned long A64_FbPhys = 0x9d400000;
const int A64_FbWidth = 1080, A64_FbHeight = 1620, A64_FbStride = 4320;	// measured ABL splash scanout pitch (calibration probe)
}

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

extern "C" void A64_DebugPutc(char c)
	{
	static int started;
	if (gShared && !gConsoleOn)
		return;
	if (!started) { started = 1; gRow = gFirstRow; for (int r = 0; r <= gRow; ++r) ClearRow(r); }
	if (c == '\r') return;
	if (c == '\n') { NewLine(); return; }
	DrawGlyph(gCol, gRow, c, 0xFF00FF66);
	if (++gCol >= KCols) NewLine();
	}

extern "C" void A64_ConsoleStatus(const char* aTest, unsigned aLines, unsigned aFails, unsigned aSecs)
	{
	char buf[KCols + 1];
	int n = 0;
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
	if (aPixels > KFbH - KOverlayPixels)
		aPixels = KFbH - KOverlayPixels;
	int first = (aPixels + FONT_H - 1) / FONT_H;
	if (first >= KRows - 2)
		return;
	gFirstRow = first;
	gCol = 0;
	gRow = first;
	for (int r = first; r < KRows; ++r)
		ClearRow(r);
	}

extern "C" void A64_ConsoleShow(int aOn)
	{
	gConsoleOn = aOn != 0;
	if (gConsoleOn && gShared)
		for (int r = gFirstRow; r < KRows; ++r)
			ClearRow(r);
	}

extern "C" int A64_ConsoleShown() { return gConsoleOn; }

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

extern "C" void A64_ConsolePin(int aSlot, const char* aText)
	{
	if (aSlot < 0 || aSlot >= KPinRows) return;
	int i = 0;
	for (; i < KCols && aText[i]; ++i) DrawGlyph(i, 1 + aSlot, aText[i], 0xFFFFFFFF, 0xFF600000);
	for (; i < KCols; ++i) DrawGlyph(i, 1 + aSlot, ' ', 0xFFFFFFFF, 0xFF600000);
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
