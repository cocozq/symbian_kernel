// SPDX-License-Identifier: Apache-2.0
//
// athena_sd.cpp -- Stage-1 READ-ONLY microSD (SDHC/SDXC) controller probe on KEY2's external card slot only:
// sdhci@c084000 (physical 0x0c084000). Never touches internal eMMC 0x0c0c4000 (mmc0/mmcblk0).
//
// Hard safety boundaries (docs sdm660-port-plan.md section 6):
//  - Emits ONLY identification/status and READ commands: CMD0, CMD8 (SD SEND_IF_COND), CMD55/ACMD41, CMD2, CMD3,
//    CMD9 (CSD), CMD7, ACMD51 (SCR), CMD13, CMD17 and CMD18 (with auto-CMD12). NO CMD6 (SD SWITCH_FUNC is a write),
//    NO CMD24/25, NO erase/CMD38/lock CMD42, NO partition/GPT writes, NO discard/TRIM, NO voltage switch to 1.8 V.
//  - Does NOT define A64BlkDev_Init / A64BlkDev_Write: weak A64BlkDev_Init stays KErrNotSupported so local drive 0
//    stays IRAM C: (a64_media.cpp). Results go to the kernel log ring and the HAL 0x4e19 device registry ("sd"),
//    viewable on screen in neoui's Dev tools (no P4 overlay needed).
//  - Does NOT write SPMI/PMIC registers or touch GPIO 53. Power VDD/VDD-IO are voted only via RPM GLINK LDOB5/LDOB2
//    (in athena_rpm.cpp, no PMIC writes); QDSD SDC2 pull/drive control reg is set per DTB sdc2_*_on.

#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include <mmboot.h>
#include "board.h"
#include "a64_device.h"

TInt AthenaRpm_SdPowerVote();

namespace
	{
	const TUint32 KHc = 0x0c084000;								// microSD ONLY (internal eMMC is 0x0c0c4000)
	const TUint32 KGcc = 0x00100000;
	const TUint32 KGccSdcc2AppsCbcr = 0x14004, KGccSdcc2AhbCbcr = 0x14008, KGccSdcc2Rcg = 0x14010;
	const TUint32 KCardDetGpioIo = 0x03936004;					// TLMM NORTH 0x03900000 + 54*0x1000 + 4 (input bit 0; read-only)
	const TUint32 KQdsdSdc2Ctl = 0x0399b000;						// TLMM NORTH + QDSD sdc2 ctl_reg 0x9b000 (mainline pinctrl-sdm660.c SDC_QDSD_PINGROUP)
	const TUint32 KQdsdSdc2OnMask = 0x0000dfffu;					// sdc2_clk pull[15:14],drv[8:6]; cmd pull[12:11],drv[5:3]; data pull[10:9],drv[2:0] (bit13 untouched)
	const TUint32 KQdsdSdc2OnVal = 0x00001fe4u;						// DTB sdc2_*_on: clk bias-disable drv16mA(7); cmd/data bias-pull-up(3) drv10mA(4)

	enum
		{
		EBlockSizeCount = 0x04, EArgument = 0x08, EModeCommand = 0x0c, EResponse0 = 0x10, EBuffer = 0x20,
		EPresentState = 0x24, EHostCtrl1 = 0x28, EClockCtrl = 0x2c, EIntStatus = 0x30, EIntStatusEn = 0x34,
		ECaps = 0x40, EPowerCtrl = 0x29, ETimeoutCtrl = 0x2e, EHostCtrl2 = 0x3e, EAdmaError = 0x54, EAdmaAddr = 0x58,
		EDllConfig = 0x200, EVendorSpec = 0x20c, EPwrStatus = 0x240, EPwrMask = 0x244, EPwrClear = 0x248, EPwrCtl = 0x24c,
		EVendorSpec3 = 0x250,
		ESlotVersion = 0xfc,
		};
	enum { EPsCmdInhibit = 1 << 0, EPsDatInhibit = 1 << 1, EPsCardPresent = 1 << 16 };
	enum { EIntCmd = 1 << 0, EIntXfer = 1 << 1, EIntErr = 1 << 15 };
	enum { EModeDma = 1 << 0, EModeCount = 1 << 1, EModeAutoCmd12 = 1 << 2, EModeRead = 1 << 4, EModeMulti = 1 << 5 };
	enum { ERespR1 = 0x1a, ERespR1b = 0x1b, ERespR2 = 0x09, ERespR3 = 0x02, ERespR1Data = 0x3a };

	const TInt KSpin = 2000000;								// ~0.2 s bounded register polls: never hang boot
	const TInt KDmaMax = 32;									// 32 sectors = 16 KB data bounce per transfer
	const TInt KAdmaChunk = 16 * 1024;						// <= 32 KB ADMA2 16-bit length field

	volatile TUint32& R(TUint32 aOff) { return *(volatile TUint32*)(A64_Io(KHc + aOff)); }
	volatile TUint32& Gcc(TUint32 aOff) { return *(volatile TUint32*)(A64_Io(KGcc + aOff)); }

	// This host can answer 8/16-bit accesses with an asynchronous SError: sub-word registers are read-modify-written
	// through their aligned 32-bit word (same rule as Pixel qcom_sdhci.cpp).
	TUint32 Get(TUint32 aOff, TInt aBits) { return (R(aOff & ~3u) >> ((aOff & 3) * 8)) & ((1u << aBits) - 1); }
	void Set(TUint32 aOff, TInt aBits, TUint32 aVal)
		{
		TUint32 sh = (aOff & 3) * 8, mask = ((1u << aBits) - 1) << sh;
		R(aOff & ~3u) = (R(aOff & ~3u) & ~mask) | ((aVal << sh) & mask);
		}
	void Dmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	TPhysAddr DmaPhys = 0;
	TUint8* DmaBuf = NULL;
	volatile TUint32* Desc = NULL;

	// Read-only results published to the device registry and logs.
	enum { EStateIdle, EStateRunning, EStateOk, EStateNoCard, EStatePowerOrBus, EStateUnsupported, EStateError };
	volatile TInt SdState = EStateIdle;
	TUint32 PsBefore, VendorBefore, Caps0, ClockCtrlBefore, Gpio54Ctl, Gpio54Val;
	TUint32 Ocr = 0, Rca = 0, Cid[4], CsdRaw[4];
	TUint64 Sectors = 0;
	TInt LastErr = 0;
	TUint32 LastErrStat16 = 0;								// SDHCI Error Interrupt Status (bits 16..31 of EIntStatus)
	char StageText[96] = "not run";
	char DetailExtra[80] = "";

	void Say(const char* aFmt, ...)
		{
		VA_LIST list;
		VA_START(list, aFmt);
		TBuf8<200> b;
		Kern::AppendFormat(b, aFmt, list);
		VA_END(list);
		Kern::Printf("[sd] %S", &b);
		}

	void Fmt(TDes8& aOut, const char* aFmt, ...)
		{
		VA_LIST list;
		VA_START(list, aFmt);
		Kern::AppendFormat(aOut, aFmt, list);
		VA_END(list);
		}

	void SetStage(const char* aText, TInt aErr)
		{
		LastErr = aErr;
		int i = 0;
		while (aText[i] && i < (int)sizeof(StageText) - 1) { StageText[i] = aText[i]; ++i; }
		StageText[i] = 0;
		}

	TBool WaitClear(TUint32 aOff, TUint32 aMask)
		{
		for (TInt i = 0; i < KSpin; ++i)
			if (!(R(aOff) & aMask))
				return ETrue;
		return EFalse;
		}

	void ResetLines()
		{
		Set(EClockCtrl + 3, 8, 0x06);							// SOFTWARE_RESET CMD + DAT
		for (TInt i = 0; i < KSpin && (Get(EClockCtrl + 3, 8) & 0x06); ++i)
			{}
		R(EIntStatus) = 0xffffffff;
		}

	// msm raises pwr interrupt for bus/IO power changes; in polled mode mask its IRQ (EPwrMask) and ack status here
	// per sdhci-msm.c sdhci_msm_handle_pwr_irq + check_power_status: wait for EPwrStatus, clear with retry-until-clear,
	// ack BUS_SUCCESS (1) for bus bits and IO_SUCCESS (4) for IO bits (BUS_ON also sets io_level=REQ_IO_HIGH in Linux),
	// and for REQ_IO_HIGH clear CORE_IO_PAD_PWR_SWITCH (3.0 V pads) with CORE_IO_PAD_PWR_SWITCH_EN set.
	// Only completes the SDHCI host's internal handshake; never writes any PMIC/RPM register.
	TUint32 PwrAck()
		{
		TUint32 st = R(EPwrStatus) & 0xfu;
		for (TInt i = 0; i < KSpin && !st; ++i)
			st = R(EPwrStatus) & 0xfu;
		TUint32 io = (st & 0xcu) | ((st & 2u) ? 4u : 0u);
		TUint32 ack = ((st & 3u) ? 1u : 0u) | (io ? 4u : 0u);
		if (st)
			{
			for (TInt r = 0; r < 10 && (R(EPwrStatus) & st); ++r)
				{
				R(EPwrClear) = st;
				Dmb();
				}
			}
		R(EPwrCtl) = ack;
		Dmb();
		// sdhci-msm.c handle_pwr_irq only touches CORE_IO_PAD_PWR_SWITCH bits 15/16 when caps_0 has CORE_VOLT_SUPPORT
		// (bits 25|26 = 0x06000000); KEY2 caps_0=0x3029c8b2 has neither set, so Linux leaves both bits untouched.
		(void)io;
		return st | (ack << 16);
		}

	// Qualcomm __sdhci_msm_set_clock: "MSM controller does not use internal divider" — always writes divider 0
	// into CLOCK_CONTROL and enables INT_EN then CARD_EN; the target card clock is set in GCC SDCC2 RCG instead.
	void SdClock(TUint aDiv)
		{
		(void)aDiv;
		Set(EClockCtrl, 16, 0);
		Set(EClockCtrl, 16, 1u);								// SDHCI_CLOCK_INT_EN
		for (TInt i = 0; i < KSpin && !(Get(EClockCtrl, 16) & 2); ++i)
			{}
		Set(EClockCtrl, 16, 1u | 4u);							// INT_EN | CARD_EN (stable + card enable reads back 0x7)
		}

	// RCG2 fields and update sequence follow CAF/Linux clk-rcg2.c and gcc-sdm660.c.
	TInt ProgramAppsRcg(TUint32 aCfg, TUint32 aM, TUint32 aN, TUint32 aD)
		{
		Gcc(KGccSdcc2Rcg + 8) = (Gcc(KGccSdcc2Rcg + 8) & ~0xffu) | aM;
		Gcc(KGccSdcc2Rcg + 0xc) = (Gcc(KGccSdcc2Rcg + 0xc) & ~0xffu) | aN;
		Gcc(KGccSdcc2Rcg + 0x10) = (Gcc(KGccSdcc2Rcg + 0x10) & ~0xffu) | aD;
		Gcc(KGccSdcc2Rcg + 4) = (Gcc(KGccSdcc2Rcg + 4) & ~0x33ffu) | aCfg;
		Dmb();
		Gcc(KGccSdcc2Rcg) = Gcc(KGccSdcc2Rcg) | 1u;			// Linux clk_rcg2_update_config: set CMD_UPDATE only; ROOT_OFF is status
		Dmb();
		for (TInt i = 0; i < KSpin && (Gcc(KGccSdcc2Rcg) & 1u); ++i)
			{}
		return (Gcc(KGccSdcc2Rcg) & 1u) ? KErrTimedOut : KErrNone;
		}

	TInt Set25MHzBody()
		{
		if (SdState != EStateOk || !DmaBuf)
			return KErrNotReady;
		if (!WaitClear(EPresentState, EPsCmdInhibit | EPsDatInhibit))
			return KErrNotReady;

		// Stop the SD clock at an idle command boundary before changing the RCG parent/dividers.
		Set(EClockCtrl, 16, 0);
		Dmb();
		for (TInt i = 0; i < KSpin && (Get(EClockCtrl, 16) & 4u); ++i)
			{}
		if (Get(EClockCtrl, 16) & 4u)
			return KErrTimedOut;

		// CAF gcc-sdm660.c: SDCC2 selects gcc_parent_map_8; PLL0_EARLY_DIV maps to selector 2 (map_7 uses 6).
		// F(25000000, P_PLL0_EARLY_DIV_CLK_SRC, 6, 1, 2): 300 MHz / 6 / 2 dual-edge = 25 MHz.
		// RCG CFG = mode 0x2000 | src_sel(2)<<8 | pre_div(2*6-1) = 0x220b; M=1, N=~(2-1)=0xfe, D=~2=0xfd.
		TInt r = ProgramAppsRcg(0x220bu, 1u, 0xfeu, 0xfdu);
		if (r != KErrNone)
			{
			// Linux clk_rcg2 also treats an update timeout as unresolved; do not queue another update while CMD_UPDATE is stuck.
			Say("25MHz RCG update failed r=%d cmd=%08x cfg=%08x", r,
				(unsigned)Gcc(KGccSdcc2Rcg), (unsigned)Gcc(KGccSdcc2Rcg + 4));
			Say("RCG m=%x n=%x d=%x; SD clock left gated",
				(unsigned)Gcc(KGccSdcc2Rcg + 8), (unsigned)Gcc(KGccSdcc2Rcg + 0xc),
				(unsigned)Gcc(KGccSdcc2Rcg + 0x10));
			return r;
			}

		SdClock(0); // Qualcomm SDHCI uses divider 0; card frequency is set only by the GCC RCG.
		for (TInt i = 0; i < KSpin && (Get(EClockCtrl, 16) & 7u) != 7u; ++i)
			{}
		if ((Get(EClockCtrl, 16) & 7u) == 7u)
			{
			Say("clock set 25MHz cfg=%08x m=%08x n=%08x d=%08x ctrl=%04x",
				(unsigned)Gcc(KGccSdcc2Rcg + 4), (unsigned)Gcc(KGccSdcc2Rcg + 8),
				(unsigned)Gcc(KGccSdcc2Rcg + 0xc), (unsigned)Gcc(KGccSdcc2Rcg + 0x10),
				(unsigned)Get(EClockCtrl, 16));
			SetStage("SDHC/SDXC read-only probe PASS; 25 MHz clock", KErrNone);
			return KErrNone;
			}

		// The RCG change completed, but SDHCI did not resume its clock. Attempt source-backed 400 kHz recovery only now.
		TInt rr = ProgramAppsRcg(0x2017u, 1u, 0xfcu, 0xfbu);
		if (rr == KErrNone)
			{
			SdClock(0);
			for (TInt i = 0; i < KSpin && (Get(EClockCtrl, 16) & 7u) != 7u; ++i)
				{}
			if ((Get(EClockCtrl, 16) & 7u) == 7u)
				Say("clock 25MHz host-enable timeout; 400k restored");
			else
				Say("400k RCG restored; SDHCI clock unstable ctrl=%x", (unsigned)Get(EClockCtrl, 16));
			}
		else
			Say("400k RCG recovery failed r=%d cmd=%08x; SD clock gated", rr, (unsigned)Gcc(KGccSdcc2Rcg));
		return KErrTimedOut;
		}

	// Enable SDCC2 GCC clocks FIRST (AHB interface clock before touching any SDHCI MMIO register at 0x0c084xxx: reading
	// SDHCI while AHB is gated after LOS runtime-suspend can trigger an async SError / NoC hang). Returns ETrue only if
	// both CBCR CLK_OFF bits (bit 31) read back clear.
	TBool ClocksOn()
		{
		Gcc(KGccSdcc2AhbCbcr) = Gcc(KGccSdcc2AhbCbcr) | 1u;			// gcc_sdcc2_ahb_clk enable (branch clock first)
		Dmb();
		for (TInt i = 0; i < KSpin && (Gcc(KGccSdcc2AhbCbcr) & (1u << 31)); ++i)
			{}
		TBool ahbOn = !(Gcc(KGccSdcc2AhbCbcr) & (1u << 31));
		// GCC sdcc2_apps_clk_src = 400 kHz from XO exactly as Linux clk_rcg2_configure + LOS live clk_print_regs:
		// ftbl_sdcc2_apps_clk_src F(400000, P_XO, 12, 1, 4) -> reg pre_div = 2*12-1 = 0x17, MODE=DUAL_EDGE (2<<12),
		// src_sel=0 (XO), M=1, N=~(n-m)=~(4-1)=0xfc, D=~4=0xfb (mnd_width=8); 19.2MHz*2/(0x17+1)*(1/4) = 400 kHz.
		// Verified on LOS while SD active: CMD_RCGR=0, CFG_RCGR=0x2017, M=1, N=0xfc, D=0xfb, sdcc2_apps=400000 Hz.
		Gcc(KGccSdcc2Rcg + 4) = (Gcc(KGccSdcc2Rcg + 4) & ~0x33ffu) | 0x2017u;
		Gcc(KGccSdcc2Rcg + 8) = (Gcc(KGccSdcc2Rcg + 8) & ~0xffu) | 1u;
		Gcc(KGccSdcc2Rcg + 0xc) = (Gcc(KGccSdcc2Rcg + 0xc) & ~0xffu) | 0xfcu;
		Gcc(KGccSdcc2Rcg + 0x10) = (Gcc(KGccSdcc2Rcg + 0x10) & ~0xffu) | 0xfbu;
		Dmb();
		Gcc(KGccSdcc2Rcg) = Gcc(KGccSdcc2Rcg) | 1u;			// Linux clk_rcg2_update_config: set CMD_UPDATE only
		Dmb();
		for (TInt i = 0; i < KSpin && (Gcc(KGccSdcc2Rcg) & 1u); ++i)
			{}
		Say("rcg cmd=%08x cfg=%08x m=%08x n=%08x d=%08x",
			(unsigned)Gcc(KGccSdcc2Rcg), (unsigned)Gcc(KGccSdcc2Rcg + 4), (unsigned)Gcc(KGccSdcc2Rcg + 8),
			(unsigned)Gcc(KGccSdcc2Rcg + 0xc), (unsigned)Gcc(KGccSdcc2Rcg + 0x10));
		Gcc(KGccSdcc2AppsCbcr) = Gcc(KGccSdcc2AppsCbcr) | 1u;
		Dmb();
		for (TInt i = 0; i < KSpin && (Gcc(KGccSdcc2AppsCbcr) & (1u << 31)); ++i)
			{}
		TBool appsOn = !(Gcc(KGccSdcc2AppsCbcr) & (1u << 31));
		return ahbOn && appsOn;
		}

	TInt WaitInt(TUint32 aBit)
		{
		for (TInt i = 0; i < KSpin; ++i)
			{
			TUint32 st = R(EIntStatus);
			if (st & EIntErr)
				{
				TUint32 full = st;
				LastErrStat16 = (full >> 16) & 0xffffu;
				R(EIntStatus) = full;
				return -100 - (TInt)LastErrStat16;			// preserve SDHCI error status for diagnostics
				}
			if (st & aBit)
				{
				R(EIntStatus) = aBit;
				return KErrNone;
				}
			}
		return KErrTimedOut;
		}

	// One command; aBlocks > 0 starts a read of aBlocks blocks of aBlockBytes with transfer mode aMode (ADMA2).
	TInt Command(TUint aIndex, TUint32 aArg, TUint32 aFlags, TUint32 aMode = 0, TInt aBlocks = 0, TInt aBlockBytes = 512)
		{
		if (!WaitClear(EPresentState, EPsCmdInhibit | (aBlocks ? EPsDatInhibit : 0)))
			return KErrNotReady;
		R(EIntStatus) = 0xffffffff;
		if (aBlocks)
			{
			R(EBlockSizeCount) = (aBlocks << 16) | (TUint32)aBlockBytes;
			R(EAdmaAddr) = (TUint32)(DmaPhys + KDmaMax * 512);	// descriptor table after bounce data
			R(EAdmaAddr + 4) = 0;
			}
		R(EArgument) = aArg;
		R(EModeCommand) = (aIndex << 24) | (aFlags << 16) | aMode;
		TInt r = WaitInt(EIntCmd);
		if (r != KErrNone)
			{
			static TInt sFailLogs = 0;
			if (sFailLogs < 8)
				{
				++sFailLogs;
				Say("cmd%u fail r=%d st=%08x ps=%08x mc=%08x r0=%08x", (unsigned)aIndex, (int)r,
					(unsigned)R(EIntStatus), (unsigned)R(EPresentState), (unsigned)R(EModeCommand), (unsigned)R(EResponse0));
				}
			ResetLines();
			}
		return r;
		}

	// Single or multi-block READ into bounce buffer (CMD17/CMD18 or ACMD51); never any write path.
	TInt ReadBlocks(TUint aCmd, TUint32 aArg, TInt aCount, TInt aBlockBytes, TUint8* aBuf)
		{
		TInt bytes = aCount * aBlockBytes;
		if (aCount < 1 || aCount > KDmaMax || bytes > KDmaMax * 512 || DmaPhys + (TUint64)KDmaMax * 512 >= 0x100000000ull)
			return KErrArgument;
		TInt nd = 0;
		for (TInt off = 0; off < bytes; off += KAdmaChunk)
			{
			TInt len = bytes - off < KAdmaChunk ? bytes - off : KAdmaChunk;
			Desc[2 * nd] = (TUint32)len << 16 | 0x21 | (off + len >= bytes ? 0x2 : 0);	// VALID [| END]
			Desc[2 * nd + 1] = (TUint32)(DmaPhys + (TUint64)off);
			++nd;
			}
		Dmb();
		Cache::SyncMemoryBeforeDmaRead((TLinAddr)DmaBuf, bytes);
		TUint32 mode = EModeDma | EModeRead | (aCount > 1 ? EModeMulti | EModeCount | EModeAutoCmd12 : 0);
		TInt r = Command(aCmd, aArg, ERespR1Data, mode, aCount, aBlockBytes);
		if (r == KErrNone)
			{
			for (TInt i = 0; i < KSpin; ++i)
				{
				TUint32 st = R(EIntStatus);
				if (st & EIntErr)
					{
					R(EIntStatus) = st;
					r = -100 - (TInt)(st & 0xffff);
					break;
					}
				if (st & EIntXfer)
					{
					R(EIntStatus) = EIntXfer;
					r = KErrNone;
					break;
					}
				r = KErrTimedOut;
				}
			}
		Cache::SyncMemoryAfterDmaRead((TLinAddr)DmaBuf, bytes);
		if (r == KErrNone)
			memcpy(aBuf, DmaBuf, bytes);
		else
			{
			Say("read CMD%d n=%d err=%d int=%04x", aCmd, aCount, r, (TInt)(R(EIntStatus) & 0xffff));
			ResetLines();
			}
		return r;
		}

	// Linux sdhci.c R2 (136-bit) response unpack using only aligned 32-bit reads (sdhci.c lines 1259-1265):
	// resp[i] = W(3-i) << 8 | (i != 3 ? top byte of W(2-i) : 0), then Linux sd.c UNSTUFF_BITS.
	void ReadR2(TUint32 aOut[4])
		{
		TUint32 w0 = R(EResponse0), w1 = R(EResponse0 + 4), w2 = R(EResponse0 + 8), w3 = R(EResponse0 + 12);
		aOut[0] = (w3 << 8) | (w2 >> 24);
		aOut[1] = (w2 << 8) | (w1 >> 24);
		aOut[2] = (w1 << 8) | (w0 >> 24);
		aOut[3] = (w0 << 8);
		}

	TUint32 Unstuff(const TUint32 aR[4], TInt aStart, TInt aSize)
		{
		const TUint32 mask = aSize < 32 ? ((1u << aSize) - 1) : 0xffffffffu;
		const TInt off = 3 - (aStart / 32);
		const TInt shft = aStart & 31;
		TUint32 res = aR[off] >> shft;
		if (aSize + shft > 32)
			res |= aR[off - 1] << ((32 - shft) % 32);
		return res & mask;
		}

	TUint32 Fnv1a(const TUint8* aData, TInt aBytes)
		{
		TUint32 h = 0x811c9dc5u;								// software hash only (no CRC32 instruction on ARMv8.0)
		for (TInt i = 0; i < aBytes; ++i) { h ^= aData[i]; h *= 16777619u; }
		return h;
		}

	TBool AllocDma()
		{
		if (DmaBuf)
			return ETrue;
		const TInt data = KDmaMax * 512;
		NKern::ThreadEnterCS();
		TInt r = Epoc::AllocPhysicalRam(data + 4096, DmaPhys, 12);
		DPlatChunkHw* chunk = NULL;
		DPlatChunkHw* desc = NULL;
		if (r == KErrNone)
			r = DPlatChunkHw::New(chunk, DmaPhys, data, EMapAttrSupRw | EMapAttrCachedMax);
		if (r == KErrNone)
			r = DPlatChunkHw::New(desc, DmaPhys + data, 4096, EMapAttrSupRw | EMapAttrBufferedNC);
		NKern::ThreadLeaveCS();
		if (r != KErrNone)
			{
			Say("bounce alloc failed %d", r);
			return EFalse;
			}
		DmaBuf = (TUint8*)chunk->LinearAddress();
		Desc = (volatile TUint32*)desc->LinearAddress();
		return ETrue;
		}

	void ProbeBody()
		{
		SdState = EStateRunning;
		SetStage("step1: GPIO54 CD + SDCC2 clocks", KErrNone);
		Gpio54Ctl = *(volatile TUint32*)A64_Io(KCardDetGpioIo - 4);		// GPIO 54 TLMM_CFG (TLMM always clocked; read-only)
		Gpio54Val = *(volatile TUint32*)A64_Io(KCardDetGpioIo);			// GPIO 54 TLMM_INOUT bit 0 (read-only)
		// TLMM/QDSD pin pull/drive config for SDC2 per DTB pinctrl-0 (sdc2_clk_on, sdc2_cmd_on, sdc2_data_on).
		// After k2fb handover QDSD reg 0x0399b000 reads 0x00000bdb (CMD/DAT pull-down=1, drv=3), which holds the
		// CMD line low (PresentState CMD_LVL=0) and makes CMD8 fail with END_BIT+INDEX error. Linux sets these
		// same fields via sdhci-msm.c pinctrl_select_state("active") -> msm_config_group_set().
		volatile TUint32* qdsd = (volatile TUint32*)A64_Io(KQdsdSdc2Ctl);
		TUint32 qBefore = *qdsd;
		*qdsd = (qBefore & ~KQdsdSdc2OnMask) | (KQdsdSdc2OnVal & KQdsdSdc2OnMask);
		Dmb();
		NKern::Sleep(NKern::TimerTicks(2));							// pull-up settle on CMD/DAT lines
		Say("qdsd sdc2 %08x -> %08x", (unsigned)qBefore, (unsigned)*qdsd);		// do NOT touch SDHCI MMIO before ClocksOn()
		TBool clkOk = ClocksOn();
		Say("gpio54 ctl=%08x in=%u", Gpio54Ctl, Gpio54Val & 1u);
		Say("clk ok=%d apps=%08x ahb=%08x", (TInt)clkOk, Gcc(KGccSdcc2AppsCbcr), Gcc(KGccSdcc2AhbCbcr));
		if (!clkOk)
			{
			SdState = EStatePowerOrBus;
			SetStage("SDCC2 AHB clock CLK_OFF stuck (no SDHCI access)", KErrNotReady);
			return;
			}

		SetStage("step2: read SDHCI regs (AHB clock on)", KErrNone);
		PsBefore = R(EPresentState);
		VendorBefore = R(EVendorSpec);
		Caps0 = R(ECaps);
		ClockCtrlBefore = R(EClockCtrl);
		Say("hc ver=%x ps=%08x", R(ESlotVersion) >> 16, PsBefore);
		Say("caps=%08x ven=%08x", Caps0, VendorBefore);

		// Linux sdhci-msm.c sets SDHCI_QUIRK_BROKEN_CARD_DETECTION ("Card detection is handled using separate GPIO")
		// and KEY2 DTB has cd-gpios = <&tlmm 54 0> (GPIO 54, active high, GPIO 54 read == 1 means card inserted).
		// Native SDHCI PresentState bit 16 is intentionally NOT used by Qualcomm's driver for card presence.
		if (!(Gpio54Val & 1u))
			{
			SdState = EStateNoCard;
			SetStage("CD GPIO54=0 (slot reports no card)", KErrNotReady);
			Say("GPIO54 CD low -> no card");
			return;
			}
		Say("card present via GPIO54=1");
		SetStage("step3: bounce DMA alloc", KErrNone);
		if (!AllocDma())
			{
			SdState = EStateError;
			SetStage("bounce DMA alloc failed", KErrNoMemory);
			return;
			}
		SetStage("step4: host reset + 3.0V power + clk", KErrNone);

		// Host controller reset and legacy 3.0 V identification setup (sdhci-msm.c probe + qcom_sdhci.cpp Reinit).
		R(EPwrMask) = 0xf;
		Set(EClockCtrl + 3, 8, 0x01);							// SOFTWARE_RESET_ALL
		for (TInt i = 0; i < KSpin && (Get(EClockCtrl + 3, 8) & 1); ++i)
			{}
		TUint32 ackReset = PwrAck();
		// CORE_VENDOR_SPEC_POR_VAL (0xa9c, sdhci-msm.c) already has CORE_HC_MCLK_SEL_DFLT (2<<8) and bit15/16 clear;
		// msm_hc_select_default also clears CORE_PWRSAVE_DLL (bit3) in core_vendor_spec3 (0x250).
		R(EVendorSpec) = 0xa9c;
		R(EVendorSpec3) = R(EVendorSpec3) & ~(1u << 3);
		Dmb();
		R(EDllConfig) = R(EDllConfig) | (1u << 30) | (1u << 29);	// DLL_RST | DLL_PDN: DLL off below 100 MHz (sdhci-msm.c)
		Set(EHostCtrl2, 16, Get(EHostCtrl2, 16) & ~7u);			// UHS mode = 0 (legacy SDR, 1.8V enable bit3 = 0)
		R(EIntStatusEn) = 0xffff003f;							// status bits visible, interrupt signals off (polling)
		R(EPwrMask) = 0xf;

		// 3.0 V bus power on: DTB rail is 2960000 uV -> MMC_VDD_29_30 -> SDHCI_POWER_300 (0x0c) | POWER_ON (1) = 0x0d
		// (sdhci.c sdhci_get_vdd_value; 0x0f selects 3.3V which is not advertised in caps). No 1.8 V switch.
		Set(EPowerCtrl, 8, 0x0d);
		TUint32 ackPwrOn = PwrAck();
		SdClock(0);										// divider 0: RCG already at 400 kHz (sdhci_msm_set_clock)
		Set(ETimeoutCtrl, 8, 0x0e);
		Set(EHostCtrl1, 8, 0x10);							// 1-bit bus, DMA select = ADMA2 32-bit (2 << 3)
		Set(EClockCtrl + 3, 8, 0x04);							// reset DAT lines after bus power settle
		NKern::Sleep(NKern::TimerTicks(20));

		Say("pwr-on ps=%08x clk=%04x ackR=%x ackP=%x vs=%08x", R(EPresentState), Get(EClockCtrl, 16),
			(unsigned)ackReset, (unsigned)ackPwrOn, (unsigned)R(EVendorSpec));

		Command(0, 0, 0);										// GO_IDLE_STATE (no response)
		NKern::Sleep(NKern::TimerTicks(2));

		// SD SEND_IF_COND (CMD8, R7): voltage 2.7-3.6 V (0x100), check pattern 0xAA. Distinguishes SD v2 from v1.
		SetStage("step5: CMD0 + CMD8", KErrNone);
		TInt r8 = Command(8, 0x000001aa, ERespR1);
		TUint32 r7 = R(EResponse0);
		Say("CMD8 r=%d es=%04x r7=%x", r8, LastErrStat16, r7);
		if (r8 != KErrNone)
			{
			SdState = EStatePowerOrBus;
			SetStage("CMD8 fail after L5/L2 RPM vote", r8);
			Say("CMD8 fail -> stop (read-only; no PMIC/SD write)");
			return;
			}

		// ACMD41 with HCS=1 (SDHC/SDXC block addressing), voltage window 2.7-3.6 V, S18R=0 (no 1.8V switch).
		// Timing per Linux sd_ops.c: SD_APP_OP_COND_PERIOD_US = 10 ms between polls, 2000 ms overall budget.
		TBool ready = EFalse;
		TInt lastC55 = KErrNone, lastC41 = KErrNone;
		for (TInt i = 0; i < 200 && !ready; ++i)
			{
			lastC55 = Command(55, 0, ERespR1);					// APP_CMD (RCA=0 during identification)
			TUint32 c55r0 = lastC55 == KErrNone ? R(EResponse0) : 0;
			lastC41 = KErrNotReady;
			if (lastC55 == KErrNone)
				{
				lastC41 = Command(41, 0x40ff8000u, ERespR3);
				if (lastC41 == KErrNone)
					{
					Ocr = R(EResponse0);
					if (Ocr & 0x80000000u)
						ready = ETrue;
					}
				}
			if (!ready)
				{
				if (i < 4 || (i % 50) == 0)
					Say("acmd41 i=%d c55=%d r1=%08x c41=%d ocr=%08x", i, lastC55, c55r0, lastC41, Ocr);
				// If CMD55 itself stops responding after failed ACMD41, stop early rather than spin 200x.
				if (i >= 3 && lastC55 != KErrNone)
					break;
				NKern::Sleep(NKern::TimerTicks(10));
				}
			}
		Say("ACMD41 ready=%d ocr=%08x last c55=%d c41=%d", (TInt)ready, Ocr, lastC55, lastC41);
		if (!ready || !(Ocr & 0x40000000u))					// reject non-ready or SDSC (CCS=0): first stage is SDHC/SDXC only
			{
			SdState = EStateUnsupported;
			SetStage(ready ? "OCR CCS=0 (SDSC not supported)" : "ACMD41 ready timeout", KErrNotSupported);
			return;
			}

		TInt r2 = Command(2, 0, ERespR2);						// ALL_SEND_CID
		if (r2 != KErrNone)
			{
			SdState = EStateError; SetStage("CMD2 CID failed", r2); return;
			}
		ReadR2(Cid);

		TInt r3 = Command(3, 0, ERespR1);						// SEND_RELATIVE_ADDR: SD card assigns RCA in resp[31:16]
		if (r3 != KErrNone)
			{
			SdState = EStateError; SetStage("CMD3 RCA failed", r3); return;
			}
		Rca = R(EResponse0) >> 16;
		if (!Rca) Rca = 1;

		// Keep 400 kHz RCG / divider-0 legacy 1-bit clock for CMD9/7/51/17/18 (safe at identification clock; no tuning/UHS).
		SdClock(0);
		TInt r9 = Command(9, Rca << 16, ERespR2);				// SEND_CSD
		if (r9 != KErrNone)
			{
			SdState = EStateError; SetStage("CMD9 CSD failed", r9); return;
			}
		ReadR2(CsdRaw);
		TUint32 csdStruct = Unstuff(CsdRaw, 126, 2);
		if (csdStruct == 1)										// CSD v2 (SDHC/SDXC block addressed): sectors = (C_SIZE + 1) << 10
			{
			TUint32 csize = Unstuff(CsdRaw, 48, 22);
			Sectors = (TUint64)(csize + 1) << 10;
			}
		else
			{
			SdState = EStateUnsupported;
			SetStage("CSD structure not v2 (not SDHC/SDXC)", KErrNotSupported);
			return;
			}

		TInt r7sel = Command(7, Rca << 16, ERespR1b);			// SELECT_CARD (R1b)
		TInt xfer7 = r7sel == KErrNone ? WaitInt(EIntXfer) : r7sel;
		if (xfer7 != KErrNone)
			{
			SdState = EStateError;
			Say("CMD7 fail r=%d x=%d ps=%08x", r7sel, xfer7, R(EPresentState));
			SetStage("CMD7 select failed", xfer7);
			return;
			}

		// SCR via APP_CMD + ACMD51 (8 bytes over DMA), block size temporarily 8, then restore 512 for block reads.
		// Buffers are static (BSS) rather than stack arrays to keep the supervisor stack tiny and XTRAP-safe.
		static TUint8 scr[8], s0[512], s1[512], sp[512], multi[8 * 512];
		SetStage("step6: selected; reading SCR + CMD17/18 blocks", KErrNone);
		TInt scrR = Command(55, Rca << 16, ERespR1);
		if (scrR == KErrNone)
			scrR = ReadBlocks(51, 0, 1, 8, scr);
		for (TInt i = 0; i < 8; ++i)
			for (TInt j = 0; j < 512; ++j)
				multi[i * 512 + j] = 0;
		TInt r17a = ReadBlocks(17, 0, 1, 512, s0);			// CMD17 sector 0 (MBR)
		TUint32 sig = (TUint32)s0[510] | ((TUint32)s0[511] << 8);
		TUint32 p1Lba = (TUint32)s0[446 + 8] | ((TUint32)s0[446 + 9] << 8) | ((TUint32)s0[446 + 10] << 16) | ((TUint32)s0[446 + 11] << 24);
		TUint32 p1Sect = (TUint32)s0[446 + 12] | ((TUint32)s0[446 + 13] << 8) | ((TUint32)s0[446 + 14] << 16) | ((TUint32)s0[446 + 15] << 24);
		TUint32 p1Type = s0[446 + 4];
		TInt r17b = -999, r18 = -999, r17p = -999;
		if (r17a == KErrNone)
			{
			r17b = ReadBlocks(17, 1, 1, 512, s1);				// LBA 1 single-block read
			if (Sectors > 8)
				r18 = ReadBlocks(18, 1, 8, 512, multi);		// CMD18 8-block read + auto-CMD12
			if (sig == 0xaa55 && p1Lba < Sectors)
				r17p = ReadBlocks(17, p1Lba, 1, 512, sp);	// first sector of MBR partition 1
			}
		TUint32 h0 = Fnv1a(s0, 512), hm = r18 == KErrNone ? Fnv1a(multi, sizeof(multi)) : 0;
		TBool ok = (r17a == KErrNone && r17b == KErrNone && r18 == KErrNone);
		TUint32 capMb = (TUint32)(Sectors >> 11);			// AppendFormat supports only single 'l' (no %llu)
		Say("CID hi %08x %08x", Cid[3], Cid[2]);
		Say("CID lo %08x %08x", Cid[1], Cid[0]);
		Say("RCA=%u MB=%u SCRr=%d", Rca, capMb, scrR);
		Say("17a=%d sig=%04x h=%08x", r17a, sig, h0);
		Say("17b=%d 18x8=%d hm=%08x", r17b, r18, hm);
		Say("p1 t=%02x lba=%u rp=%d", p1Type, p1Lba, r17p);

		// Compact single-line summary for the device registry (Dev tools -> devices on neoui).
		if (ok)
			{
			TBuf8<80> tb;
			Fmt(tb, "RCA %u, %u MB, p1 t=%02x LBA %u, CMD17/18 OK",
				Rca, capMb, p1Type, p1Lba);
			int n = tb.Length(); if (n > 79) n = 79;
			for (int i = 0; i < n; ++i) DetailExtra[i] = (char)tb[i];
			DetailExtra[n] = 0;
			SetStage("SDHC/SDXC read-only probe PASS (CMD17/CMD18 OK)", KErrNone);
			}
		else
			{
			SetStage("CMD17/18 read failed", r17a != KErrNone ? r17a : (r17b != KErrNone ? r17b : r18));
			Say("read incomplete %d/%d/%d", r17a, r17b, r18);
			}
		Dmb();
		SdState = ok ? EStateOk : EStateError;
		}

	TInt ReadSectorsBody(TUint32 aLba, TUint32 aCount, TUint8* aBuf)
		{
		if (SdState != EStateOk || !DmaBuf)
			return KErrNotReady;
		Dmb();
		if (!aCount)
			return KErrNone;
		if (!aBuf)
			return KErrArgument;
		TUint64 end = (TUint64)aLba + (TUint64)aCount;
		TUint64 bytes = (TUint64)aCount * 512u;
		if (end > Sectors || bytes > 0xffffffffull || (TUint64)(TUint32)aBuf + bytes > 0x100000000ull)
			return KErrArgument;
		TUint32 done = 0;
		while (done < aCount)
			{
			TInt n = (aCount - done) > (TUint32)KDmaMax ? KDmaMax : (TInt)(aCount - done);
			TUint cmd = n > 1 ? 18u : 17u;
			TInt r = ReadBlocks(cmd, aLba + done, n, 512, aBuf + (TUint64)done * 512);
			if (r != KErrNone)
				{
				Say("ReadSectors CMD18 lba=%u count=%d err=%d", aLba + done, n, r);
				return r;
				}
			done += (TUint32)n;
			}
		return KErrNone;
		}

	TUint32 TrapEsr = 0, TrapFar = 0;

	void SdTrapHandler(TExcTrap* aTrap, DThread*, TAny*)
		{
		TUint64 esr = 0, far = 0;
		__asm__ __volatile__("mrs %0, esr_el1" : "=r"(esr));
		__asm__ __volatile__("mrs %0, far_el1" : "=r"(far));
		TrapEsr = (TUint32)esr;
		TrapFar = (TUint32)far;
		aTrap->Exception(-9500);							// synchronous data/prefetch abort caught inside ProbeBody
		}

	void Probe()
		{
		TInt r = 0;
		XTRAP(r, SdTrapHandler, ProbeBody());
		if (r != KErrNone)
			{
			SdState = EStateError;
			Say("PROBE TRAP r=%d ESR=%08x", r, TrapEsr);
			Say("TRAP FAR=%08x (contained)", TrapFar);
			char msg[96], hex[8]; int p = 0;
			const char* m = "SD probe trapped abort (no crash), ESR=";
			while (*m && p < (int)sizeof(msg) - 12) msg[p++] = *m++;
			for (int i = 7; i >= 0; --i) hex[7 - i] = "0123456789abcdef"[(TrapEsr >> (4 * i)) & 0xf];
			for (int i = 0; i < 8; ++i) msg[p++] = hex[i];
			msg[p] = 0;
			SetStage(msg, r);
			DetailExtra[0] = 0;
			}
		}

	TInt SdProbeThread(TAny*)
		{
		NKern::Sleep(NKern::TimerTicks(2500));					// let kernel threads/timers settle after extension init
		TInt rRpm = AthenaRpm_SdPowerVote();			// R9: GLINK native open rpm_requests + ldob5/ldob2 2.96 V active votes
		Say("RPM SD rail vote r=%d", rRpm);
		NKern::Sleep(NKern::TimerTicks(150));			// VDD/VDD-IO ramp and card power-up settle before CMD0
		Probe();
		return KErrNone;
		}

	TA64DevState SdStatus(TDes8& aDetail)
		{
		A64Device_Format(aDetail, "%s (err %d)", StageText, LastErr);
		if (DetailExtra[0])
			A64Device_Format(aDetail, "; %s", DetailExtra);
		switch (SdState)
			{
			case EStateIdle: return EA64DevOff;
			case EStateRunning: return EA64DevStarting;
			case EStateOk: return EA64DevOk;
			case EStateNoCard: return EA64DevAbsent;
			case EStatePowerOrBus: return EA64DevOff;			// card slot rails off in current handover: not an error crash
			case EStateUnsupported: return EA64DevPartial;
			default: return EA64DevError;
			}
		}
	A64_DEVICE("sd", "microSD card (read-only stage 1)", "athena_sd", SdStatus);
	}

TBool AthenaSd_IsReady()
	{
	return SdState == EStateOk;
	}

TUint64 AthenaSd_Sectors()
	{
	if (SdState != EStateOk)
		return 0;
	Dmb();
	return Sectors;
	}

TInt AthenaSd_ReadSectors(TUint32 aLba, TUint32 aCount, TUint8* aBuf)
	{
	if (!aCount)
		return KErrNone;
	if (!aBuf)
		return KErrArgument;
	TInt r = KErrNone;
	XTRAP(r, SdTrapHandler, r = ReadSectorsBody(aLba, aCount, aBuf));
	if (r == -9500)
		{
		SdState = EStateError;
		Say("ReadSectors trapped ESR=%08x FAR=%08x", TrapEsr, TrapFar);
		return KErrGeneral;
		}
	return r;
	}

TInt AthenaSd_Set25MHz()
	{
	TInt r = KErrNone;
	XTRAP(r, SdTrapHandler, r = Set25MHzBody());
	if (r == -9500)
		{
		SdState = EStateError;
		Say("clock switch trapped ESR=%08x FAR=%08x", TrapEsr, TrapFar);
		return KErrGeneral;
		}
	if (r != KErrNone)
		LastErr = r;
	return r;
	}

void AthenaSd_StartAsync()
	{
	SThreadCreateInfo info;
	info.iType = EThreadSupervisor;
	info.iFunction = SdProbeThread;
	info.iPtr = NULL;
	info.iSupervisorStack = NULL;
	info.iSupervisorStackSize = 0;
	info.iInitialThreadPriority = 24;
	_LIT(KName, "AthenaSdRo");
	info.iName.Set(KName);
	info.iTotalSize = sizeof(info);
	TInt r = Kern::ThreadCreate(info);
	if (r == KErrNone)
		{
		DThread* t = (DThread*)info.iHandle;
		Kern::ThreadResume(*t);
		}
	else
		Kern::Printf("[sd] failed to create probe thread: %d", r);
	}
