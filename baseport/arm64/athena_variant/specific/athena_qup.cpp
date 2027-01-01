// SPDX-License-Identifier: Apache-2.0
//
// athena_qup.cpp -- BLSP QUP v2 I2C controller for KEY2 (athena), FIFO mode with Tag version 2, polled in DFC/thread
// context (no GIC IRQ bound for QUP, so a missing clock or slow bus can only time out, never hang an interrupt).
// Verified against reference/bb-kernel-sdm660 drivers/i2c/busses/i2c-msm-v2.c, include/linux/i2c/i2c-msm-v2.h,
// drivers/clk/qcom/gcc-sdm660.c, drivers/clk/qcom/clk-rcg2.c and drivers/pinctrl/qcom/pinctrl-sdm660.c:
//   - QUP_CLK_CTL = (noise_scl=3)<<24 | (noise_sda=3)<<26 | (ht_div=14)<<16 | fs_div=28;
//   - Tag2 new-address tags are 4 bytes {0x81, addr_rw, tag2, len}: DATA_WRITE=0x82 (no stop), DATA_WRITE_N_STOP=0x83,
//     DATA_READ_N_STOP=0x87 (the _N_STOP variants are the is_last=1 end-of-transfer tags);
//   - input FIFO stream has QUP_BUF_OVERHD_BC (2) overhead bytes at the front of each RX buffer (discarded), so
//     MX_READ_COUNT = rlen + 2 and MX_WRITE_COUNT = write payload bytes + 4 tag bytes per TX buffer;
//   - completion: last_is_rx -> OPERATIONAL bit QUP_MAX_INPUT_DONE_FLAG (bit 11); write-only -> OUTPUT_SERVICE_FLAG
//     (bit 8) or MAX_OUTPUT_DONE_FLAG (bit 10), then wait for I2C_STATUS BUS_ACTIVE (bit 8) to clear.
//   - SDM660 TLMM: SOUTH tile +0x100000, NORTH tile +0x900000, pin CTL = tile + 0x1000*pin (+0 io), pull[1:0],
//     mux[5:2], drv[8:6], OE[9], IO in[0]/out[1]. BLSP1 QUP1 i2c on gpio2/3 (SOUTH) func 3; QUP4 i2c on gpio14/15
//     (NORTH) func 2.
#include <kernel/kern_priv.h>
#include "board.h"
#include "athena_qup.h"

namespace
	{
	const unsigned int KGccPhys = 0x00100000;
	const unsigned int KQup1Phys = 0x0c175000, KQup4Phys = 0x0c178000, KQup6Phys = 0x0c1b6000;

	// GCC offsets (gcc-sdm660.c)
	const unsigned int KOffVoteReg = 0x52004, KVoteMask = 1u << 17, KVoteBlsp2 = 1u << 15, KOffAhbHalt = 0x17004;

	// QUP register offsets (i2c-msm-v2.h)
	enum EReg {
		ERConfig = 0x000, ERState = 0x004, ERIoModes = 0x008, ERSwReset = 0x00c,
		EROperational = 0x018, ERErrorFlags = 0x01c, ERErrorFlagsEn = 0x020,
		EROperationalMask = 0x028, ERHwVersion = 0x030,
		EROutFifoBase = 0x110, ERMxWriteCount = 0x150, ERMxInputCount = 0x200,
		ERInFifoBase = 0x218, ERMxReadCount = 0x208, ERMxOutputCount = 0x100,
		ERInFifoCnt = 0x214,
		ERI2cClkCtl = 0x400, ERI2cStatus = 0x404, ERI2cMasterConfig = 0x408
	};

	// QUP_STATE values / flags
	const unsigned int KStateMask = 3, KStateReset = 0, KStateRun = 1, KStatePause = 3;
	const unsigned int KStateValid = 1u << 2, KMastGen = 1u << 4;
	// CONFIG fields
	const unsigned int KMiniCoreMask = 0xf00, KMiniCoreI2c = 0x200, KNMask = 0x1f, KNVal = 7;
	const unsigned int KNoOutput = 1u << 6, KNoInput = 1u << 7;
	// OPERATIONAL flags
	const unsigned int KOpInNotEmpty = 1u << 5, KOpOutService = 1u << 8, KOpInService = 1u << 9;
	const unsigned int KOpOutDone = 1u << 10, KOpInDone = 1u << 11;
	// IO_MODES fields
	const unsigned int KIoOutMode = 3u << 10, KIoInMode = 3u << 12, KIoUnpack = 1u << 14, KIoPack = 1u << 15,
		KIoBitShift = 1u << 16;
	// I2C_STATUS fields
	const unsigned int KBusActive = 1u << 8, KStatusErrMask = 0x380003cu, KNackBit = 1u << 3;
	const unsigned int KErrFlgsMask = 0x3c;
	const unsigned int KI2cClkCtl400k = (3u << 24) | (3u << 26) | (14u << 16) | 28u;

	struct SBusInfo
		{
		unsigned int iPhys;
		unsigned int iOutFifoBytes, iInFifoBytes, iIoModes, iClkCtl;
		};
	SBusInfo Buses[3] = {
		{KQup1Phys, 32, 32, 0, KI2cClkCtl400k},
		{KQup4Phys, 32, 32, 0, KI2cClkCtl400k},
		{KQup6Phys, 32, 32, 0, KI2cClkCtl400k}
	};

	unsigned int DiagStatus[3], DiagOp[3], DiagErrFlags[3];
	unsigned int RxDiagW[3][4], RxDiagCnt[3], RxDiagFifoCnt[3];
	unsigned int LastXferUs[3], LastRxLeftover[3];

	volatile unsigned int& Reg(unsigned long aAddr) { return *(volatile unsigned int*)aAddr; }
	void Wmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	unsigned int GRead(unsigned int aOff) { return Reg(A64_Io(KGccPhys) + aOff); }
	void GWrite(unsigned int aOff, unsigned int aVal) { Reg(A64_Io(KGccPhys) + aOff) = aVal; Wmb(); }

	unsigned int QRead(unsigned int aPhys, unsigned int aReg) { return Reg(A64_Io(aPhys) + aReg); }
	void QWrite(unsigned int aPhys, unsigned int aReg, unsigned int aVal) { Reg(A64_Io(aPhys) + aReg) = aVal; }

	TUint64 Now() { return NKern::Timestamp(); }
	TBool Expired(TUint64 aStart, unsigned int aMs)
		{
		TUint64 dt = Now() - aStart;
		return dt * 1000ull / NKern::TimestampFrequency() >= (TUint64)aMs;
		}

	// Busy micro-delay using NKern timestamps (called from DFC thread context during bring-up).
	void UDelay(unsigned int aUs)
		{
		TUint64 s = Now();
		while ((Now() - s) * 1000000ull / NKern::TimestampFrequency() < (TUint64)aUs) {}
		}

	struct SPinMap { unsigned int iPin, iTile; };
	const SPinMap PinMaps[] = {
		{2, 0x00100000}, {3, 0x00100000},					// SOUTH
		{13, 0x00900000}, {14, 0x00900000}, {15, 0x00900000},	// NORTH
		{22, 0x00500000}, {23, 0x00500000},					// CENTER (BLSP2 QUP2 / i2c_6)
		{24, 0x00900000}, {25, 0x00900000}, {26, 0x00900000},	// NORTH (SEC_MI2S SCK/WS/SD0 for AK4376)
		{27, 0x00900000},									// NORTH (AK4376 dac-gpio)
		{42, 0x00100000}, {48, 0x00100000},					// SOUTH (48 = TFA98xx reset-gpio)
		// NOTE: GPIO 53 is deliberately NOT in PinMaps (it is also the LCD panel reset oem,disp-rst-n-gpio).
		{61, 0x00900000}, {67, 0x00900000}, {70, 0x00900000},	// NORTH (70 = touchpad power_2p8_en)
		{77, 0x00900000}									// NORTH (hph_lr_swap)
	};
	const int KPinMapCount = sizeof(PinMaps) / sizeof(PinMaps[0]);

	unsigned long PinPhys(unsigned int aPin)
		{
		for (int i = 0; i < KPinMapCount; ++i)
			if (PinMaps[i].iPin == aPin)
				return 0x03000000ul + PinMaps[i].iTile + (unsigned long)aPin * 0x1000ul;
		return 0;
		}

	volatile unsigned int& PinCtl(unsigned int aPin) { return Reg(A64_Io(PinPhys(aPin))); }
	volatile unsigned int& PinIo(unsigned int aPin) { return Reg(A64_Io(PinPhys(aPin)) + 4); }

	int BusIndex(unsigned int aPhys)
		{
		return aPhys == KQup1Phys ? 0 : aPhys == KQup4Phys ? 1 : aPhys == KQup6Phys ? 2 : -1;
		}

	// Vendor i2c_msm_qup_state_set: first wait for current QUP_STATE_VALID, write new state, then poll
	// QUP_STATE_VALID && (state & MASK) == new_state (vendor allows ~10-15 ms).
	TBool SetState(unsigned int aBase, unsigned int aState)
		{
		TUint64 s0 = Now();
		while (!(QRead(aBase, ERState) & KStateValid) && !Expired(s0, 15)) {}
		if (!(QRead(aBase, ERState) & KStateValid))
			return EFalse;
		QWrite(aBase, ERState, aState);
		Wmb();
		TUint64 s = Now();
		while (!Expired(s, 15))
			{
			unsigned int st = QRead(aBase, ERState);
			if ((st & KStateValid) && (st & KStateMask) == (aState & KStateMask))
				return ETrue;
			}
		return EFalse;
		}

	TBool WaitResetState(unsigned int aBase)
		{
		return SetState(aBase, KStateReset);
		}

	void ClearFlags(unsigned int aBase)
		{
		unsigned int st = QRead(aBase, ERI2cStatus);
		unsigned int ef = QRead(aBase, ERErrorFlags);
		unsigned int op = QRead(aBase, EROperational);
		if (st & KStatusErrMask) QWrite(aBase, ERI2cStatus, st & KStatusErrMask);
		if (ef & KErrFlgsMask) QWrite(aBase, ERErrorFlags, ef & KErrFlgsMask);
		if (op & (KOpOutService | KOpInService | KOpOutDone | KOpInDone))
			QWrite(aBase, EROperational, op & (KOpOutService | KOpInService | KOpOutDone | KOpInDone));
		Wmb();
		}

	int RecoverBus(unsigned int aBase)
		{
		QWrite(aBase, ERState, KStateReset);
		QWrite(aBase, ERSwReset, 1);
		Wmb();
		UDelay(20);
		if (!WaitResetState(aBase))
			return EQupStateErr;
		// SW_RESET may reset config registers: restore Tag2 I2C mini-core setup (same as i2c_msm_qup_init).
		QWrite(aBase, ERConfig, KNVal | KMiniCoreI2c);
		QWrite(aBase, ERErrorFlagsEn, KErrFlgsMask);
		QWrite(aBase, EROperationalMask, KOpInService | KOpOutService);
		QWrite(aBase, ERI2cMasterConfig, 1u | 2u);
		ClearFlags(aBase);
		Wmb();
		return EQupOk;
		}

	// One FIFO-mode Tag2 transaction with 0 or 1 RX buffer (and at most 1 TX buffer before it).
	int TransferOne(unsigned int aBase, unsigned int aAddr7,
			const unsigned char* aW, int aWLen, unsigned char* aR, int aRLen)
		{
		int bi = BusIndex(aBase);
		if (bi < 0 || aAddr7 > 0x7f || aWLen < 0 || aWLen > 24 || aRLen < 0 || aRLen > 64)
			return EQupStateErr;
		unsigned char tx[64];
		int txLen = 0, rxTotal = aRLen ? aRLen + 2 : 0;
		if (aWLen)
			{
			// Buffer 1: write. Not last overall when an RX buffer follows (no STOP -> repeated START).
			tx[txLen++] = 0x81;							// QUP_TAG2_START
			tx[txLen++] = (unsigned char)(aAddr7 << 1);	// slave addr write
			tx[txLen++] = aRLen ? 0x82 : 0x83;			// DATA_WRITE (no stop) or DATA_WRITE_N_STOP
			tx[txLen++] = (unsigned char)aWLen;
			for (int i = 0; i < aWLen; ++i) tx[txLen++] = aW[i];
			}
		if (aRLen)
			{
			// RX buffer: START tag (repeated START when chained after the write buffer).
			tx[txLen++] = 0x81;							// QUP_TAG2_START
			tx[txLen++] = (unsigned char)((aAddr7 << 1) | 1);	// slave addr read
			tx[txLen++] = 0x87;							// QUP_TAG2_DATA_READ_N_STOP (last)
			tx[txLen++] = (unsigned char)aRLen;
			}
		if (txLen > (int)Buses[bi].iOutFifoBytes || rxTotal > (int)Buses[bi].iInFifoBytes)
			{
			DiagStatus[bi] = aWLen; DiagOp[bi] = aRLen; DiagErrFlags[bi] = 0xdead0000 | (txLen << 8) | rxTotal;
			return EQupStateErr;						// never overflow the hardware FIFO: caller chunks smaller
			}

		// Vendor i2c_msm_frmwrk_xfer -> i2c_msm_pm_xfer_start -> i2c_msm_qup_init runs QUP_SW_RESET before EVERY
		// transfer. STATE_RESET alone does NOT clear sticky MAX_INPUT_DONE_FLAG (bit 11) / MAX_OUTPUT_DONE_FLAG
		// (bit 10) or reset FIFO read/write pointers; without SW_RESET, once a transfer sets KOpInDone it stays 1
		// and later transfers "complete" in microseconds without touching the wire, popping stale FIFO words.
		TUint64 xferStart = Now();
		if (RecoverBus(aBase) != EQupOk)
			return EQupTimeout;

		QWrite(aBase, ERMxInputCount, 0);
		QWrite(aBase, ERMxOutputCount, 0);
		QWrite(aBase, ERMxReadCount, (unsigned int)rxTotal);
		QWrite(aBase, ERMxWriteCount, (unsigned int)txLen);

		unsigned int cfg = QRead(aBase, ERConfig) & ~(KNoInput | KNoOutput | KNMask | KMiniCoreMask);
		cfg |= (rxTotal ? 0 : KNoInput) | KNVal | KMiniCoreI2c;
		QWrite(aBase, ERConfig, cfg);
		QWrite(aBase, ERI2cMasterConfig, 1u | 2u);			// Tag v2 enable (idempotent; ensures Tag2 after any reset)

		unsigned int io = QRead(aBase, ERIoModes) & ~(KIoInMode | KIoOutMode | KIoPack | KIoUnpack | KIoBitShift);
		io |= KIoPack | KIoUnpack;						// FIFO mode (mode code 0) + pack/unpack
		QWrite(aBase, ERIoModes, io);
		QWrite(aBase, EROperationalMask, 0);				// FIFO mode unmasked (QUP GIC IRQ stays disabled at GIC)
		ClearFlags(aBase);
		Wmb();

		if (!SetState(aBase, KStateRun))					// reset -> run: apply config
			{ RecoverBus(aBase); return EQupTimeout; }
		QWrite(aBase, ERI2cClkCtl, Buses[bi].iClkCtl ? Buses[bi].iClkCtl : KI2cClkCtl400k);	// must be programmed in run state
		Wmb();

		// RX FIFO is already clean after SW_RESET; belt-and-suspenders drain while in RUN state just in case.
		for (int pre = 0; pre < 32 && (QRead(aBase, EROperational) & KOpInNotEmpty); ++pre)
			(void)QRead(aBase, ERInFifoBase);
		Wmb();

		if (!SetState(aBase, KStatePause))
			{ RecoverBus(aBase); return EQupTimeout; }

		// Load the whole output stream into the output FIFO while paused (no IRQ races).
		for (int i = 0; i < txLen; i += 4)
			{
			unsigned int w = tx[i];
			if (i + 1 < txLen) w |= (unsigned int)tx[i + 1] << 8;
			if (i + 2 < txLen) w |= (unsigned int)tx[i + 2] << 16;
			if (i + 3 < txLen) w |= (unsigned int)tx[i + 3] << 24;
			QWrite(aBase, EROutFifoBase, w);
			}
		Wmb();

		if (!SetState(aBase, KStateRun))
			{ RecoverBus(aBase); return EQupTimeout; }

		TUint64 start = Now();
		while (!Expired(start, 80))
			{
			unsigned int op = QRead(aBase, EROperational);
			unsigned int st = QRead(aBase, ERI2cStatus);
			unsigned int ef = QRead(aBase, ERErrorFlags);
			if ((st & KStatusErrMask) || (ef & KErrFlgsMask))
				{
				DiagStatus[bi] = st; DiagOp[bi] = op; DiagErrFlags[bi] = ef;
				ClearFlags(aBase);
				RecoverBus(aBase);
				return (st & KNackBit) ? EQupNack : EQupBusErr;
				}
			if (aRLen)
				{
				if (op & KOpInDone)
					{
					// Vendor i2c_msm_fifo_read_xfer_buf pops ceil(MX_READ_COUNT/4) words where
					// MX_READ_COUNT = aRLen + 2 (QUP_BUF_OVERHD_BC). Skip the 2 leading overhead bytes.
					QWrite(aBase, EROperational, KOpInService | KOpOutService);
					Wmb();
					RxDiagFifoCnt[bi] = QRead(aBase, ERInFifoCnt);
					const int needWords = (rxTotal + 3) / 4;
					int got = 0, skip = 2, words = 0, okPop = 1;
					RxDiagW[bi][0] = RxDiagW[bi][1] = RxDiagW[bi][2] = RxDiagW[bi][3] = 0;
					for (int w = 0; w < needWords; ++w)
						{
						TUint64 wStart = Now();
						while (!(QRead(aBase, EROperational) & KOpInNotEmpty) && !Expired(wStart, 15)) {}
						if (!(QRead(aBase, EROperational) & KOpInNotEmpty))
							{ okPop = 0; break; }
						unsigned int v = QRead(aBase, ERInFifoBase);
						if (w < 4) RxDiagW[bi][w] = v;
						++words;
						for (int b = 0; b < 4; ++b)
							{
							unsigned char c = (unsigned char)((v >> (8 * b)) & 0xff);
							if (skip > 0) { --skip; continue; }
							if (got < aRLen) aR[got++] = c;
							}
						}
					// Count and drain any unexpected extra RX words so FIFO never carries residue.
					int extra = 0;
					if (okPop)
						for (int ex = 0; ex < 32 && (QRead(aBase, EROperational) & KOpInNotEmpty); ++ex)
							{ (void)QRead(aBase, ERInFifoBase); ++extra; }
					LastRxLeftover[bi] = (unsigned int)extra;
					RxDiagCnt[bi] = (unsigned int)words | ((unsigned int)needWords << 8) |
						((unsigned int)extra << 16);
					// Vendor i2c_msm_qup_post_xfer -> i2c_msm_qup_poll_bus_active_unset: wait for STOP on wire
					// (BUS_ACTIVE clears) before declaring success / entering RESET for the next transfer.
					TUint64 idleStart = Now();
					unsigned int ist = 0;
					while (!Expired(idleStart, 20))
						{
						ist = QRead(aBase, ERI2cStatus);
						if (!(ist & KBusActive)) break;
						}
					LastXferUs[bi] = (unsigned int)((Now() - xferStart) * 1000000ull / NKern::TimestampFrequency());
					if (!okPop || got != aRLen || (ist & KBusActive))
						{
						DiagStatus[bi] = ist; DiagOp[bi] = op;
						DiagErrFlags[bi] = 0xd4100000u | (unsigned int)(okPop ? got : 0xff);
						RecoverBus(aBase);
						return EQupTimeout;
						}
					WaitResetState(aBase);
					return EQupOk;
					}
				}
			else if (op & (KOpOutDone | KOpOutService))
				{
				// Pure write: clear output service flag, let STOP finish (bus idle) in current state, then reset.
				QWrite(aBase, EROperational, KOpOutService);
				Wmb();
				TUint64 idleStart = Now();
				while (!Expired(idleStart, 20) && (QRead(aBase, ERI2cStatus) & KBusActive))
					{}
				unsigned int ist = QRead(aBase, ERI2cStatus);
				LastXferUs[bi] = (unsigned int)((Now() - xferStart) * 1000000ull / NKern::TimestampFrequency());
				if (ist & KBusActive)
					{
					DiagStatus[bi] = ist; DiagOp[bi] = op; DiagErrFlags[bi] = 0xb0b00001u;
					RecoverBus(aBase);
					return EQupTimeout;
					}
				WaitResetState(aBase);
				return EQupOk;
				}
			}

		DiagStatus[bi] = QRead(aBase, ERI2cStatus);
		DiagOp[bi] = QRead(aBase, EROperational);
		DiagErrFlags[bi] = QRead(aBase, ERErrorFlags);
		RecoverBus(aBase);
		return EQupTimeout;
		}
	}

unsigned int AthenaQupReadReg(unsigned int aQupPhys, unsigned int aRegOff)
	{
	return QRead(aQupPhys, aRegOff);
	}

void AthenaQupSetClkCtl(unsigned int aQupPhys, unsigned int aClkCtl)
	{
	int bi = BusIndex(aQupPhys);
	if (bi >= 0 && aClkCtl)
		Buses[bi].iClkCtl = aClkCtl;
	}

// Persistent P4 on-screen diagnostics redraw timer: runs on the standard kernel DFC queue (same proven pattern as
// athena_display_hw.cpp / bonito a64_keys.cpp). No DynamicDfcQCreate from DFC callbacks and no PMIC SPMI access.
extern "C" void A64_P4RedrawStatus(void);
extern "C" void A64_P4TouchOverlay(void);

namespace
	{
	void StatusRedrawDfcFn(TAny*);
	TDfc StatusRedrawDfc(StatusRedrawDfcFn, NULL, 1);
	void StatusTimerFn(TAny*) { StatusRedrawDfc.Add(); }
	NTimer StatusTimer(StatusTimerFn, NULL);

	void StatusRedrawDfcFn(TAny*)
		{
		A64_P4RedrawStatus();
		A64_P4TouchOverlay();
		StatusTimer.OneShot(NKern::TimerTicks(300));
		}
	}

extern "C" void AthenaQupEnsureStatusTimer(void)
	{
	static TBool started = EFalse;
	if (started)
		return;
	started = ETrue;
	StatusRedrawDfc.SetDfcQ(Kern::DfcQue0());
	StatusTimer.OneShot(NKern::TimerTicks(200));
	}

extern "C" __attribute__((weak)) void A64_P4TouchOverlay(void) {}

unsigned int AthenaGpioGetCtl(unsigned int aPin)
	{
	unsigned long p = PinPhys(aPin);
	return p ? PinCtl(aPin) : 0;
	}

void AthenaGpioSetCtl(unsigned int aPin, unsigned int aCtl)
	{
	if (!PinPhys(aPin))
		return;
	PinCtl(aPin) = aCtl;
	Wmb();
	}

int AthenaGpioRead(unsigned int aPin)
	{
	unsigned long p = PinPhys(aPin);
	return p ? (int)(PinIo(aPin) & 1) : -1;
	}

void AthenaGpioWriteOut(unsigned int aPin, int aHigh)
	{
	unsigned long p = PinPhys(aPin);
	if (!p)
		return;
	// Set the data bit before enabling OE to avoid a glitch, then enable OE with function 0 (gpio) and drv 2.
	PinIo(aPin) = aHigh ? 2u : 0u;
	Wmb();
	unsigned int ctl = (AthenaGpioGetCtl(aPin) & ~0x3ffu) | (2u << 6) | (1u << 9);
	PinCtl(aPin) = ctl;
	Wmb();
	}

int AthenaQupBusInit(unsigned int aQupPhys, unsigned int aRcgOff, unsigned int aCbcrOff,
		     unsigned int aSdaPin, unsigned int aSclPin, unsigned int aI2cFunc)
	{
	int bi = BusIndex(aQupPhys);
	if (bi < 0 || !PinPhys(aSdaPin) || !PinPhys(aSclPin))
		return EQupStateErr;

	// 1. BLSP shared AHB vote (gcc_blsp1_ahb_clk bit 17, or gcc_blsp2_ahb_clk bit 15)
	GWrite(KOffVoteReg, GRead(KOffVoteReg) | (aQupPhys == KQup6Phys ? KVoteBlsp2 : KVoteMask));

	// 2. I2C apps core clock: RCG2 CFG = src_sel 0 (XO 19.2 MHz), src_div 0 (pre-divider 1); update; then CBCR enable bit0.
	GWrite(aRcgOff + 4, 0);
	GWrite(aRcgOff, (GRead(aRcgOff) | 1u) & ~(1u << 31));
	TUint64 s = Now();
	while ((GRead(aRcgOff) & 1u) && !Expired(s, 5)) {}
	GWrite(aCbcrOff, GRead(aCbcrOff) | 1u);

	// 3. TLMM mux for SDA/SCL: func = aI2cFunc, drive-strength = 2, pull = bias-disable (0), OE = 0 (QUP drives pins).
	unsigned int pinCtlVal = (aI2cFunc << 2) | (2u << 6);
	AthenaGpioSetCtl(aSdaPin, pinCtlVal);
	AthenaGpioSetCtl(aSclPin, pinCtlVal);

	// 4. Controller reset and Tag v2 mini-core config (i2c_msm_qup_init).
	QWrite(aQupPhys, ERSwReset, 1);
	UDelay(10);
	WaitResetState(aQupPhys);
	QWrite(aQupPhys, ERConfig, KNVal | KMiniCoreI2c);	// 0x207: I2C mini-core, N_VAL 7
	QWrite(aQupPhys, ERErrorFlagsEn, KErrFlgsMask);		// over/under-run error flags enabled
	QWrite(aQupPhys, EROperationalMask, KOpInService | KOpOutService);
	QWrite(aQupPhys, ERI2cMasterConfig, 1u | 2u);		// QUP_EN_VERSION_TWO_TAG | 0x2
	Wmb();

	unsigned int io = QRead(aQupPhys, ERIoModes);
	static const unsigned int BlkTbl[4] = {16, 16, 32, 0}, FifoSzTbl[4] = {2, 4, 8, 16};
	unsigned int outB = BlkTbl[io & 3] * FifoSzTbl[(io >> 2) & 3];
	unsigned int inB = BlkTbl[(io >> 5) & 3] * FifoSzTbl[(io >> 7) & 3];
	Buses[bi].iOutFifoBytes = outB ? outB : 32;
	Buses[bi].iInFifoBytes = inB ? inB : 32;
	Buses[bi].iIoModes = io;
	Buses[bi].iClkCtl = KI2cClkCtl400k;
	DiagStatus[bi] = 0; DiagOp[bi] = 0; DiagErrFlags[bi] = 0;

	Kern::Printf("[qup] bus %x: hw=%08x iomodes=%08x outF=%d inF=%d cbcr=%08x vote=%08x ahbhalt=%08x ctl=%08x state=%08x",
		aQupPhys, QRead(aQupPhys, ERHwVersion), io, (TInt)Buses[bi].iOutFifoBytes, (TInt)Buses[bi].iInFifoBytes,
		GRead(aCbcrOff), GRead(KOffVoteReg), GRead(KOffAhbHalt), QRead(aQupPhys, ERConfig), QRead(aQupPhys, ERState));

	if (!outB || !inB)
		return EQupStateErr;
	(void)KMastGen;
	return (QRead(aQupPhys, ERState) & KStateValid) ? EQupOk : EQupStateErr;
	}

int AthenaQupWrite(unsigned int aQupPhys, unsigned int aAddr7, const unsigned char* aBuf, int aLen)
	{
	if (aLen < 1 || aLen > 24)
		return EQupStateErr;
	return TransferOne(aQupPhys, aAddr7, aBuf, aLen, 0, 0);
	}

int AthenaQupWriteRead(unsigned int aQupPhys, unsigned int aAddr7,
		       const unsigned char* aWBuf, int aWLen,
		       unsigned char* aRBuf, int aRLen)
	{
	if (aRLen == 0)
		return aWLen >= 1 && aWLen <= 24 ? AthenaQupWrite(aQupPhys, aAddr7, aWBuf, aWLen) : EQupStateErr;
	if (aWLen != 1)
		return EQupStateErr;
	int bi = BusIndex(aQupPhys);
	if (bi < 0)
		return EQupStateErr;
	// Split into FIFO-sized chunks (each <= min(20, inFifoBytes-4) bytes), advancing the 8-bit register offset so
	// every chunk is an explicit register-address read and stays inside the FIFO without BLOCK mode.
	int maxChunk = (int)Buses[bi].iInFifoBytes - 4;
	if (maxChunk > 20) maxChunk = 20;
	if (maxChunk < 1) maxChunk = 1;
	int done = 0;
	while (done < aRLen)
		{
		int n = aRLen - done;
		if (n > maxChunk) n = maxChunk;
		unsigned char reg = (unsigned char)(aWBuf[0] + done);
		int r = TransferOne(aQupPhys, aAddr7, &reg, 1, aRBuf + done, n);
		if (r != EQupOk)
			return r;
		done += n;
		}
	return EQupOk;
	}

void AthenaQupLastRxDiag(unsigned int aQupPhys, unsigned int* aW, unsigned int* aInfo)
	{
	int bi = BusIndex(aQupPhys);
	if (bi < 0)
		return;
	for (int i = 0; i < 4; ++i)
		if (aW) aW[i] = RxDiagW[bi][i];
	if (aInfo)
		{
		// aInfo[0] = poppedWords | (needWords << 8) | (extraDrained << 16); aInfo[1] = last transfer duration in us.
		aInfo[0] = RxDiagCnt[bi];
		aInfo[1] = LastXferUs[bi];
		}
	}

unsigned int AthenaQupLastDiag(unsigned int aQupPhys, int aWhich)
	{
	int bi = BusIndex(aQupPhys);
	if (bi < 0) return 0;
	if (aWhich == 0) return DiagStatus[bi];
	if (aWhich == 1) return DiagOp[bi];
	if (aWhich == 2) return DiagErrFlags[bi];
	return Buses[bi].iIoModes;
	}
