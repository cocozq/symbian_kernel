// SPDX-License-Identifier: Apache-2.0
//
// athena_usb.cpp -- KEY2 (athena, SDM660) USB CDC-ACM live kernel log monitor over the USB cable (VID:PID 1209:0001).
// Adapted from the verified sdm670_assp/qcom_dwc3.cpp (EP0, TRB and single-transfer model unchanged) with KEY2
// board-specific controller / wrapper / PHY / clock values taken from KEY2 DTB and KEY2 Linux sources:
//  - Controller & QSCRATCH: ssusb@a800000 -> core 0x0a800000; dwch-msm.c QSCRATCH_REG_OFFSET = 0xf8800 ->
//    KQscratch = 0x0a8f8800 (QSCRATCH_GENERAL_CFG 0x08, CGCTL 0x28, HS_PHY_CTRL 0x10, SS_PHY_CTRL 0x30).
//  - QUSB2 HS PHY: qusb@c012000 (compatible "qcom,qusb2phy", qcom,major-rev = <1>, qcom,phy-clk-scheme = "cml"),
//    phy_type = utmi. Register layout from drivers/usb/phy/phy-msm-qusb.c (NOT Pixel's qusb2-v2):
//      PORT_POWERDOWN = 0xb4 (CLAMP_N_EN bit5, FREEZIO_N bit1, POWER_DOWN bit0), PLL_STATUS = 0x38 (LOCK bit5),
//      PLL_TEST = 0x04 (CLK_REF_SEL bit7), UTMI_CTRL2 = 0xc4, INTR_CTRL = 0xbc.
//      Init sequence uses DTB qcom,qusb-phy-init-seq {value, offset} pairs via 32-bit writes (qusb_phy_write_seq),
//      major_rev 1 power-down/up sequence, and ref_clk_base = 0x00188018 (GCC gcc_rx0_usb2_clkref_clk CBCR 0x88018)
//      disabled before reset and re-enabled after PHY power-up. TCT build skips efuse tune2 override (KEY2 config).
//      TCSR clamp tcsr_clamp_dig_n_1p8 at 0x01fcb24c cleared (0) so D+/D- pads are released.
//  - GCC clocks (gcc-sdm660.c, clock-controller@100000 = 0x00100000): GDSC USB3 at 0x10f004, core reset BCR 0xf000,
//    master RCG CMD 0xf014 / CFG 0xf018 (66.67 MHz cfg 0x608 = pre_div 8 + PLL0_EARLY_DIV src 6), mock_utmi RCG
//    CMD 0xf028 / CFG 0xf02c (XO 19.2 MHz cfg 0x001, utmi_clk_rate = 19200000), branches core 0xf008, iface 0x5018,
//    bus_aggr 0xf03c, utmi(mock) 0xf010, sleep 0xf00c, cfg_ahb 0x6a004. Branch2 CLK_OFF check per clk-branch.c.
//  - SAFETY: zero PMIC/SPMI writes, zero RPM-SMD writes (PHY LDO rails are NOT voted here; if PLL fails to lock we
//    report and stop). DWC3 core MMIO is touched ONLY after GDSC PWR_ON and core CBCR CLK_OFF are verified.
//    Pure polling on UsbQ DFC: monitor iIsr is NULL, no SGI7 / Group-0 interrupt is ever bound or raised, and
//    initial bring-up runs under XTRAP so a synchronous fault is logged rather than crashing neoui.

#include <kernel/kern_priv.h>
#include "board.h"
#include "a64_usb_function.h"
#include "a64_usb_dma.h"
#include "a64_usb_link.h"
#include <mmboot.h>
#include <nkernsmp/arm64/a64_platform.h>

const TUint32 KDwc3 = 0x0a800000;
const TUint32 KQscratch = 0x0a8f8800, KQusb2 = 0x0c012000;	// KEY2 core+QSCRATCH; QUSB2 qusb2phy (phy-msm-qusb.c)
enum { EGeneralCfg = 0x08, EHsPhyCtrl = 0x10, ESsPhyCtrl = 0x30 };	// QSCRATCH (Linux dwc3-qcom.c)
const TUint32 KUtmiClockSelect = 1u << 0, KPipePhyStatus = 1u << 3, KUtmiClockDisable = 1u << 8;	// its GENERAL_CFG
enum { EPhyPllStatus = 0x38, EPhyPowerDown = 0xB4 };		// qusb2phy rev1 (phy-msm-qusb.c): PLL_STATUS, PORT_POWERDOWN
enum
	{
	EGctl = 0xc110, EGsnpsid = 0xc120, EGusb2PhyCfg = 0xc200, EGevntAdrLo = 0xc400, EGevntAdrHi = 0xc404,
	EGevntSiz = 0xc408, EGevntCount = 0xc40c, EDcfg = 0xc700, EDctl = 0xc704, EDevten = 0xc708, EDsts = 0xc70c,
	EDalepena = 0xc720, EDepBase = 0xc800,
	};
enum { EDepPar2 = 0x0, EDepPar1 = 0x4, EDepPar0 = 0x8, EDepCmd = 0xc };
enum { ECmdSetEpConfig = 1, ECmdSetXferRes = 2, ECmdClearStall = 5, ECmdSetStall = 4, ECmdStartXfer = 6, ECmdEndXfer = 8, ECmdStartCfg = 9 };
const TUint32 KCmdAct = 1u << 10, KCmdIoc = 1u << 8, KForceRm = 1u << 11;
enum { ETrbHwo = 1, ETrbLst = 2, ETrbIsp = 1 << 10, ETrbIoc = 1 << 11 };
enum { ETrbNormal = 1 << 4, ETrbSetup = 2 << 4, ETrbStatus2 = 3 << 4, ETrbStatus3 = 4 << 4, ETrbData = 5 << 4 };
enum { EEvXferComplete = 1, EEvXferNotReady = 3, EEvCommandComplete = 7 };
enum { EDevDisconnect = 0, EDevReset = 1, EDevConnectDone = 2 };
enum { EPhysEp0Out = 0, EPhysEp0In = 1 };
const TInt KEp0Max = 64, KPhysEps = 16;
const TInt KMaxEvents = 64;									// per pass; the rest stay in the ring for the next
const TUint32 KStopTimeout = 2000;							// ticks (ms) for an ENDTRANSFER to complete

// DMA area, physically contiguous and mapped non-cached: event buffer, TRBs, setup packet, EP0 data, then the
// function's endpoint buffers (from EOffEpBufs, in its endpoint order)
const TInt KAreaSize = 0x8000, KEvSize = 4096;
enum { EOffEv = 0x0000, EOffTrb = 0x1000, EOffSetup = 0x1100, EOffEp0Buf = 0x1200, EOffEpBufs = 0x2000 };
static TPhysAddr AreaPhys;
static TLinAddr Area;
static TUint32 EvPos;

const TInt KMaxFns = 2;
const TUint32 KDoorbellSgi = 7;								// a software interrupt (the IPIs use SGI 0-4)
static const SA64UsbFunction* Fns[KMaxFns];
static TInt FnCount, Interfaces;
static TInt ActiveFns;									// the functions exposed: 1, or 2 with USB debugging on
static volatile TInt WantFns;								// what A64UsbDebugSet asked for; the poll applies it
static TInt BufOff[KPhysEps], Armed[KPhysEps];				// each endpoint's buffer; the length its transfer was armed with
static TInt EpOwner[KPhysEps];								// the function an endpoint belongs to
static TUint32 FnMask;										// the functions' endpoints
static TUint8 Device[18], Qualifier[10], Config[256];		// the device's descriptors (the core composes them)
static TInt ConfigLen;
static TBool DoorbellBound;
static TInt OutDataFn;										// the function whose class request has a data stage

struct STrb { TUint32 iBpl, iBph, iSize, iCtrl; };
static volatile STrb* Trb(TInt aPhysEp) { return (volatile STrb*)(Area + EOffTrb + 16 * aPhysEp); }
static volatile TUint32& R(TUint32 aOff) { return *(volatile TUint32*)(A64_Io(KDwc3) + aOff); }
static volatile TUint32& Q(TUint32 aOff) { return *(volatile TUint32*)(A64_Io(KQscratch) + aOff); }
static volatile TUint32& P(TUint32 aOff) { return *(volatile TUint32*)(A64_Io(KQusb2) + aOff); }

// ---- state
static TBool Running, Restart;								// the controller runs; it must be restarted (from the poll)
static TEp0State Ep0;
static TBool Ep0RearmNeeded;								// a disconnect left EP0 idle: re-arm SETUP on the next connect
static TUint8 Setup[8];
static TBool Configured;
static TInt PendingConfig = -1;								// a deferred SET_CONFIGURATION's value
static TInt DeferredStatusEp = -1;							// its status stage, once the host asked for it
static TUint32 RscIdx[KPhysEps], StopTick[KPhysEps];
static TUsbDmaOwnership Dma;
static TInt Events, Resets, Setups, Restarts;
static TUsbResumeTracker Link;
static TInt Suspends, Resumes;
static TUint32 SetupLog[6];

// ---- endpoint commands
static TInt DepCmd(TInt aPhysEp, TUint32 aCmd, TUint32 aP0 = 0, TUint32 aP1 = 0, TUint32 aP2 = 0)
	{
	TUint32 base = EDepBase + 0x10 * aPhysEp;
	R(base + EDepPar2) = aP2;
	R(base + EDepPar1) = aP1;
	R(base + EDepPar0) = aP0;
	R(base + EDepCmd) = aCmd | KCmdAct;
	for (TInt i = 0; i < 1000000; ++i)
		{
		TUint32 c = R(base + EDepCmd);
		if (!(c & KCmdAct))
			{
			if (aPhysEp < KPhysEps && (aCmd & 0xf) == ECmdStartXfer)
				RscIdx[aPhysEp] = (c >> 16) & 0x7f;
			return (c >> 12) & 0xf ? KErrGeneral : KErrNone;
			}
		}
	Kern::Printf("[usb] endpoint timeout: ep %d cmd %08x final %08x par %08x/%08x/%08x", aPhysEp, aCmd,
		R(base + EDepCmd), aP0, aP1, aP2);
	Kern::Printf("[usb] timeout clocks: general %08x gctl %08x usb2 %08x dctl %08x dsts %08x", Q(EGeneralCfg),
		R(EGctl), R(EGusb2PhyCfg), R(EDctl), R(EDsts));
	return KErrTimedOut;
	}

static TInt EpConfig(TInt aPhysEp, TUint32 aType, TInt aMaxPacket, TUint32 aAction, TUint32 aInterval = 0)
	{
	TUint32 p0 = (aType << 1) | (aMaxPacket << 3) | aAction;
	if (aPhysEp & 1)
		p0 |= (aPhysEp >> 1) << 17;						// IN: its TX FIFO
	TUint32 p1 = (1u << 8) | ((TUint32)aPhysEp << 25);	// XferComplete events, the endpoint number
	if (aPhysEp <= 1)
		p1 |= 1u << 10;									// EP0 also needs XferNotReady (the status phase)
	if (aInterval)
		p1 |= (aInterval - 1) << 16;
	return DepCmd(aPhysEp, ECmdSetEpConfig, p0, p1);
	}

// one TRB, one transfer
static TInt Start(TInt aPhysEp, TUint32 aType, TUint32 aBufOff, TInt aLen)
	{
	if (aPhysEp >= 2 && !Dma.CanStart(aPhysEp))
		return KErrNotReady;
	volatile STrb* t = Trb(aPhysEp);
	t->iBpl = AreaPhys + aBufOff;
	t->iBph = 0;
	t->iSize = aLen;
	t->iCtrl = aType | ETrbLst | ETrbIoc | ((aPhysEp & 1) ? 0 : ETrbIsp) | ETrbHwo;
	__e32_memory_barrier();
	Armed[aPhysEp] = aLen;
	TInt r = DepCmd(aPhysEp, ECmdStartXfer, 0, AreaPhys + EOffTrb + 16 * aPhysEp);
	if (aPhysEp >= 2)
		{
		if (r == KErrNone)
			Dma.Started(aPhysEp);
		else
			Dma.StartFailed(aPhysEp);						// accepted or not is unknown: only a core reset frees it
		}
	return r;
	}

// ask for a stop: KErrNone = nothing owned, KErrNotReady = stopping (its command-complete event frees it)
static TInt EndXfer(TInt aPhysEp)
	{
	const TUint32 bit = 1u << aPhysEp;
	if (Dma.iQuarantined & bit)
		return KErrGeneral;
	if (Dma.iPending & bit)
		return KErrNotReady;
	if (!(Dma.iOwned & bit))
		return KErrNone;
	Dma.StopRequested(aPhysEp);
	StopTick[aPhysEp] = NKern::TickCount();
	TInt r = DepCmd(aPhysEp, ECmdEndXfer | KCmdIoc | KForceRm | (RscIdx[aPhysEp] << 16));
	if (r != KErrNone)
		Dma.StopFailed(aPhysEp);
	return r == KErrNone ? KErrNotReady : r;
	}

static void StopFunction()
	{
	for (TInt ep = 2; ep < KPhysEps; ++ep)
		if (FnMask & (1u << ep))
			EndXfer(ep);
	}

static void StartSetup()
	{
	PendingConfig = DeferredStatusEp = -1;
	Ep0RearmNeeded = EFalse;
	Ep0 = ESetup;
	Start(EPhysEp0Out, ETrbSetup, EOffSetup, 8);
	}

// ---- the function's side
TUint8* A64Usb_Buf(TInt aPhysEp) { return (TUint8*)(Area + BufOff[aPhysEp]); }
TBool A64Usb_CanStart(TInt aPhysEp) { return Running && !Restart && Dma.CanStart(aPhysEp); }
TInt A64Usb_Start(TInt aPhysEp, TInt aLen)
	{ return Running && !Restart ? Start(aPhysEp, ETrbNormal, BufOff[aPhysEp], aLen) : KErrNotReady; }
void A64Usb_EndXfer(TInt aPhysEp) { if (Running && !Restart) EndXfer(aPhysEp); }
TBool A64Usb_Ep0Idle() { return Ep0 == ESetup; }
TBool A64Usb_Configured() { return Configured; }

void A64Usb_Stats(SA64UsbStats& aStats)
	{
	aStats.iEvents = Events;
	aStats.iResets = Resets;
	aStats.iSetups = Setups;
	aStats.iEp0 = Ep0;
	aStats.iRestarts = Restarts;
	aStats.iConfigured = Configured;
	aStats.iDsts = R(EDsts);
	memcpy(aStats.iSetupLog, SetupLog, sizeof(SetupLog));
	aStats.iDmaOwned = Dma.iOwned;
	aStats.iDmaPending = Dma.iPending;
	aStats.iDmaQuarantined = Dma.iQuarantined;
	aStats.iSuspends = Suspends;
	aStats.iResumes = Resumes;
	aStats.iFunctions = ActiveFns;
	}

void A64Usb_Trb(TInt aPhysEp, TUint32& aSize, TUint32& aCtrl, TUint32& aRscIdx)
	{
	volatile STrb* t = Trb(aPhysEp);
	aSize = t->iSize;
	aCtrl = t->iCtrl;
	aRscIdx = RscIdx[aPhysEp];
	}

// ---- descriptors
static TInt StringDesc(TInt aIndex, TUint8* aBuf)
	{
	if (aIndex == 0)
		{
		aBuf[0] = 4; aBuf[1] = 3; aBuf[2] = 0x09; aBuf[3] = 0x04;
		return 4;
		}
	if (aIndex >= Fns[0]->iStringCount)
		return -1;
	TInt n = 0;
	for (const char* s = Fns[0]->iStrings[aIndex]; *s; ++s, ++n)
		{
		aBuf[2 + 2 * n] = (TUint8)*s;
		aBuf[3 + 2 * n] = 0;
		}
	aBuf[0] = (TUint8)(2 + 2 * n);
	aBuf[1] = 3;
	return aBuf[0];
	}

static TInt Configure()
	{
	TInt r = DepCmd(EPhysEp0Out, ECmdStartCfg | (2 << 16));	// transfer resources for the other endpoints
	for (TInt f = 0; f < ActiveFns; ++f)
	for (TInt i = 0; r == KErrNone && i < Fns[f]->iEndpointCount; ++i)
		{
		const SA64UsbEndpoint& e = Fns[f]->iEndpoints[i];
		r = EpConfig(e.iPhysEp, e.iType, e.iMaxPacket, 0, e.iInterval);
		if (r == KErrNone)
			r = DepCmd(e.iPhysEp, ECmdSetXferRes, 1);
		if (r == KErrNone)
			R(EDalepena) |= 1u << e.iPhysEp;
		}
	if (r == KErrNone)
		for (TInt f = 0; r == KErrNone && f < ActiveFns; ++f)
			r = Fns[f]->iConfigured();
	Configured = r == KErrNone;
	return r;
	}

// a deferred SET_CONFIGURATION: once its endpoints' stops completed, configure and start its status stage
static void ProgressControl()
	{
	if (PendingConfig < 0 || Restart)
		return;
	TUsbStopProgress stop = UsbStopProgress(Dma.iPending, Dma.iQuarantined, FnMask);
	if (stop == EUsbStopRestart)							// a later SETUP can block ENDTRANSFER (Linux gadget.c)
		{
		Restart = ETrue;
		return;
		}
	if (stop == EUsbStopWait)
		return;
	TInt value = PendingConfig;
	PendingConfig = -1;
	R(EDalepena) = 3;
	TInt r = value == 1 ? Configure() : KErrNone;
	if (r != KErrNone)
		{
		DepCmd(EPhysEp0Out, ECmdSetStall);
		StartSetup();
		return;
		}
	Ep0 = EWaitStatus2;
	if (DeferredStatusEp >= 0)
		{
		Ep0 = EStatus;
		Start(DeferredStatusEp, ETrbStatus2, EOffEp0Buf, 0);
		DeferredStatusEp = -1;
		}
	}

// the host's session ended (or a new configuration begins): the function forgets it, its transfers stop
static void EndSession()
	{
	PendingConfig = DeferredStatusEp = -1;
	Configured = EFalse;
	for (TInt f = 0; f < ActiveFns; ++f)
		Fns[f]->iReset();
	StopFunction();
	}

// a SETUP packet arrived: answer it (data stage started here), or stall
static void HandleSetup()
	{
	PendingConfig = DeferredStatusEp = -1;					// a new SETUP cancels a deferred one (not its stops)
	SetupLog[Setups % 6] = (Setup[0] << 24) | (Setup[1] << 16) | (Setup[2] << 8) | Setup[4];	// type req value index
	++Setups;
	TUint8 type = Setup[0], req = Setup[1];
	TUint16 value = Setup[2] | (Setup[3] << 8), index = Setup[4] | (Setup[5] << 8), length = Setup[6] | (Setup[7] << 8);
	TUint8* buf = (TUint8*)(Area + EOffEp0Buf);
	TInt in = -1;											// bytes to send, -1 = none
	TBool out = EFalse, ok = ETrue;
	const TUint16 interfaces = Interfaces;
	if ((type & 0x60) == 0x00)								// standard
		switch (req)
			{
		case 6:												// GET_DESCRIPTOR
			switch (value >> 8)
				{
			case 1: memcpy(buf, Device, sizeof(Device)); in = sizeof(Device); break;
			case 2: memcpy(buf, Config, ConfigLen); in = ConfigLen; break;
			case 3: in = StringDesc(value & 0xff, buf); ok = in >= 0; break;
			case 6: memcpy(buf, Qualifier, sizeof(Qualifier)); in = sizeof(Qualifier); break;
			default: ok = EFalse; break;
				}
			break;
		case 5:												// SET_ADDRESS: before the status stage
			R(EDcfg) = (R(EDcfg) & ~(0x7f << 3)) | ((value & 0x7f) << 3);
			break;
		case 9:												// SET_CONFIGURATION: stop the old one first, then
			if (value > 1 || type != 0 || index != 0 || length != 0)	// configure (fresh data toggles) and only
				{											// then the status stage (ProgressControl)
				ok = EFalse;
				break;
				}
			EndSession();
			PendingConfig = value;
			Ep0 = EDeferred;
			ProgressControl();
			return;
		case 8: buf[0] = Configured ? 1 : 0; in = 1; break;	// GET_CONFIGURATION
		case 0: buf[0] = buf[1] = 0; in = 2; break;			// GET_STATUS
		case 1:												// CLEAR_FEATURE: an endpoint's halt (macOS on each open)
			if ((type & 0x1f) == 2 && value == 0)			// -- resets its data toggle: so must the controller,
				{											// or both sides drop each other's packets as repeats
				TInt ep = Setup[4] & 0x0f, phys = 2 * ep + ((Setup[4] & 0x80) ? 1 : 0);
				if (phys >= 2 && phys < KPhysEps && (FnMask & (1u << phys)))
					DepCmd(phys, ECmdClearStall);
				else if (phys >= 2)
					ok = EFalse;
				}
			break;
		case 10:											// GET_INTERFACE: alternate setting 0 only
			ok = Configured && type == 0x81 && value == 0 && length == 1 && index < interfaces;
			buf[0] = 0;
			in = 1;
			break;
		case 11:											// SET_INTERFACE
			ok = Configured && type == 0x01 && value == 0 && length == 0 && index < interfaces;
			break;
		case 3: break;										// SET_FEATURE: accept
		default: ok = EFalse; break;
			}
	else if ((type & 0x60) == 0x20)						// class: the function's
		{
		TInt r = KA64UsbStall;								// to the function that owns the interface (wIndex)
		for (TInt f = 0; f < ActiveFns; ++f)
			if (Setup[4] >= Fns[f]->iFirstInterface && Setup[4] < Fns[f]->iFirstInterface + Fns[f]->iInterfaceCount)
				{
				r = Fns[f]->iClassSetup(Setup, buf);
				OutDataFn = f;
				}
		ok = r != KA64UsbStall;
		out = r == KA64UsbDataOut;
		if (r >= 0)
			in = r;
		}
	else
		ok = EFalse;
	if (!ok)
		{
		DepCmd(EPhysEp0Out, ECmdSetStall);
		StartSetup();
		return;
		}
	if (in >= 0)
		{
		Ep0 = EDataIn;
		Start(EPhysEp0In, ETrbData, EOffEp0Buf, Min(in, (TInt)length));
		}
	else if (out && length)
		{
		Ep0 = EDataOut;
		Start(EPhysEp0Out, ETrbData, EOffEp0Buf, KEp0Max);	// OUT lengths are whole packets
		}
	else
		Ep0 = EWaitStatus2;
	}

static void Ep0Event(TInt aPhysEp, TInt aType, TInt aStatus)
	{
	if (aType == EEvXferComplete)
		{
		if (Ep0 == ESetup && aPhysEp == EPhysEp0Out)
			{
			memcpy(Setup, (const TAny*)(Area + EOffSetup), 8);
			HandleSetup();
			}
		else if (Ep0 == EDataIn)
			Ep0 = EWaitStatus3Out;
		else if (Ep0 == EDataOut)
			{
			Fns[OutDataFn]->iClassOutData(Setup, (const TUint8*)(Area + EOffEp0Buf));
			Ep0 = EWaitStatus3In;
			}
		else if (Ep0 == EStatus)
			StartSetup();
		}
	else if (aType == EEvXferNotReady && (aStatus & 3) == 2)	// the host wants the status phase
		{
		if (Ep0 == EDeferred)
			DeferredStatusEp = aPhysEp;						// ProgressControl starts it
		else if (Ep0 == EWaitStatus2 || Ep0 == EWaitStatus3In || Ep0 == EWaitStatus3Out)
			{
			TUint32 kind = Ep0 == EWaitStatus2 ? ETrbStatus2 : ETrbStatus3;
			Ep0 = EStatus;
			Start(aPhysEp, kind, EOffEp0Buf, 0);
			}
		}
	}

// ---- the event buffer
void A64Usb_ProcessEvents()
	{
	if (!Running || Restart)
		return;
	if (Dma.iQuarantined)
		{
		Restart = ETrue;
		return;
		}
	TUint32 count = R(EGevntCount) & 0xffff;
	__e32_memory_barrier();									// the count publishes the controller's ring writes
	for (TInt n = 0; count >= 4 && n < KMaxEvents && !Restart; ++n)
		{
		TUint32 e = *(volatile TUint32*)(Area + EOffEv + EvPos);
		__e32_memory_barrier();								// read the event before giving its slot back
		EvPos = (EvPos + 4) % KEvSize;
		R(EGevntCount) = 4;
		count -= 4;
		++Events;
		if (!(e & 1))										// an endpoint event
			{
			TInt ep = (e >> 1) & 0x1f, type = (e >> 6) & 0xf, status = (e >> 12) & 0xf;
			if (ep >= KPhysEps)
				continue;
			if (type == EEvCommandComplete)					// ENDTRANSFER's (command in event[27:24]) frees the DMA
				{
				if (ep >= 2 && ((e >> 24) & 0xf) == ECmdEndXfer && Dma.StopCompleted(ep, status == 0))
					{
					__e32_memory_barrier();
					Trb(ep)->iCtrl &= ~ETrbHwo;
					RscIdx[ep] = 0;
					}
				continue;
				}
			if (ep <= 1)
				Ep0Event(ep, type, status);
			else if (type == EEvXferComplete && Dma.Completed(ep))	// else: a stop is pending, or it's an old one
				Fns[EpOwner[ep]]->iXferComplete(ep, Armed[ep] - (TInt)(Trb(ep)->iSize & 0xffffff));
			}
		else if (((e >> 1) & 0x7f) == 0)					// a device event
			{
			TInt type = (e >> 8) & 0xf;
			if (type == EDevReset)
				{
				++Resets;
				EndSession();
				R(EDcfg) &= ~(0x7f << 3);
				if (UsbResetNeedsRestart(Ep0, Dma.iQuarantined))
					Restart = ETrue;						// a control transfer may still be live: restart
				else if (UsbEp0Rearmable(Ep0) || Ep0RearmNeeded)
					StartSetup();
				}
			else if (type == EDevConnectDone)
				{
				EpConfig(EPhysEp0Out, 0, KEp0Max, 2u << 30);	// modify: EP0 max packet for this speed
				EpConfig(EPhysEp0In, 0, KEp0Max, 2u << 30);
				if (Ep0RearmNeeded)
					StartSetup();
				}
			else if (type == EDevDisconnect)
				{
				EndSession();
				if (UsbEp0Rearmable(Ep0))
					Ep0RearmNeeded = ETrue;				// re-armed at the next reset or connect
				if (UsbResetNeedsRestart(Ep0, Dma.iQuarantined))
					Restart = ETrue;
				}
			}
		}
	for (TInt ep = 2; ep < KPhysEps; ++ep)
		if ((Dma.iPending & ~Dma.iQuarantined & (1u << ep)) && NKern::TickCount() - StopTick[ep] >= KStopTimeout)
			{
			Dma.StopFailed(ep);
			Kern::Printf("[usb] ENDTRANSFER ep %d timed out; DMA quarantined until a controller restart", ep);
			}
	if (Dma.iQuarantined)
		Restart = ETrue;
	ProgressControl();
	}

static void Append(TDes8& aBuf, const char* aFmt, ...)
	{
	VA_LIST list;
	VA_START(list, aFmt);
	Kern::AppendFormat(aBuf, aFmt, list);
	VA_END(list);
	}

TInt A64UsbPowerOn(TUint32& aPll);						// qcom_usbpower.cpp

static TInt Halt()
	{
	R(EDctl) &= ~(1u << 31);								// RunStop off
	// The core halts only once its pending events are taken (as Linux dwc3_gadget_run_stop): a switch or restart
	// during traffic otherwise timed out here and left USB stopped. The events are dropped: a halt is always followed
	// by a core reset (Bringup) or a power-off, which rebuild the event buffer.
	for (TInt i = 0; i < 1000000 && !(R(EDsts) & (1u << 22)); ++i)		// until halted
		{
		const TUint32 n = R(EGevntCount) & 0xffff;
		if (n)
			{
			EvPos = (EvPos + n) % KEvSize;
			R(EGevntCount) = n;
			}
		}
	return R(EDsts) & (1u << 22) ? KErrNone : KErrTimedOut;
	}

// halt and reset the device controller and start it as the function's gadget (the PHY setup stays). Only a proven
// halt + core reset clears the DMA area and quarantine; on failure the area stays untouched (the controller may own it).
static TInt Bringup()
	{
	Running = EFalse;
	Kern::Printf("[usb] bringup: general %08x gctl %08x usb2 %08x dctl %08x dsts %08x", Q(EGeneralCfg), R(EGctl),
		R(EGusb2PhyCfg), R(EDctl), R(EDsts));
	TInt r = Halt();
	if (r != KErrNone)
		return r;
	// bonito's DTB has qcom,select-utmi-as-pipe-clk (no SuperSpeed PHY gives a PIPE clock). A GCC reset loses the
	// wrapper's mux (0x0d -> 0x04 on a cold power-up), and the first endpoint command then times out: restore it while
	// halted, as Linux dwc3_qcom_select_utmi_clk() does (disable, select, enable).
	// shortcut: HS-only board policy fixed here; board data when a second SDM670 board wants USB3.
	const TUint32 clockMask = KUtmiClockSelect | KPipePhyStatus | KUtmiClockDisable;
	if ((Q(EGeneralCfg) & clockMask) != (KUtmiClockSelect | KPipePhyStatus))
		{
		Q(EGeneralCfg) |= KUtmiClockDisable;
		if (!(Q(EGeneralCfg) & KUtmiClockDisable))			// read back: the write has landed before the wait
			return KErrGeneral;
		Kern::NanoWait(100000);
		Q(EGeneralCfg) |= KUtmiClockSelect | KPipePhyStatus;
		if ((Q(EGeneralCfg) & clockMask) != clockMask)
			return KErrGeneral;
		Kern::NanoWait(100000);
		Q(EGeneralCfg) &= ~KUtmiClockDisable;
		__e32_memory_barrier();
		Kern::Printf("[usb] UTMI/PIPE clock restored: general %08x", Q(EGeneralCfg));
		if ((Q(EGeneralCfg) & clockMask) != (KUtmiClockSelect | KPipePhyStatus))
			return KErrGeneral;
		}
	TUint32 phy = R(EGusb2PhyCfg);
	R(EDctl) |= 1u << 30;									// CSFTRST
	for (TInt i = 0; i < 1000000 && (R(EDctl) & (1u << 30)); ++i)
		{}
	if (R(EDctl) & (1u << 30))
		return KErrTimedOut;
	__e32_memory_barrier();
	Dma.ControllerReset();
	memclr((TAny*)Area, KAreaSize);
	memclr(RscIdx, sizeof(RscIdx));
	Ep0RearmNeeded = EFalse;
	Link.Reset();
	EndSession();											// nothing is owned now: it only resets the function
	R(EGusb2PhyCfg) = phy & ~((1u << 6) | (1u << 8));		// DTB: dis_u2_susphy_quirk, dis_enblslpm_quirk
	R(EGctl) = (R(EGctl) & ~(3u << 12)) | (2u << 12);		// device mode
	// Linux dwc3-msm.c: CGCTL master clock for RAMs (qscratch_reg_init on controller reset) + 19.2 MHz refclk
	// GUCTL/GFLADJ per dwc3_msm_update_ref_clk() for mdwc->utmi_clk_rate = 19200000.
	Q(0x28) |= 0x18u;
	R(0xc12c) = (R(0xc12c) & ~(0x3ffu << 22)) | (52u << 22);		// DWC3_GUCTL REFCLKPER = 52 (19.2 MHz)
	if (R(EGsnpsid) >= 0x5533250a)
		R(0xc630) = (R(0xc630) & ~((1u << 31) | (0x7fu << 24) | (1u << 23) | (0x3fffu << 8))) |
			(1u << 31) | (12u << 24) | (1u << 23) | (200u << 8);	// DWC3_GFLADJ 19.2 MHz
	R(EGevntAdrLo) = AreaPhys + EOffEv;
	R(EGevntAdrHi) = 0;
	R(EGevntSiz) = (1u << 31) | KEvSize;					// interrupt masked: polled
	R(EGevntCount) = R(EGevntCount) & 0xffff;				// drop stale events
	EvPos = 0;
	R(EDcfg) = (R(EDcfg) & ~((7u) | (0x7f << 3))) | 0;		// high speed, address 0
	R(EDevten) = (1u << 0) | (1u << 1) | (1u << 2);			// disconnect, reset, connect done
	// ABL drops the session when it leaves fastboot: no VBUS sensing in device mode, so override it as Linux
	// dwc3-qcom does (vbus_override_enable), and power the HS PHY back up if ABL powered it down
	Kern::Printf("[usb] hsphy %08x qusb2 pd %02x pll %02x", Q(EHsPhyCtrl), P(EPhyPowerDown) & 0xff, P(EPhyPllStatus) & 0xff);
	Q(ESsPhyCtrl) |= 1u << 24;								// LANE0_PWR_PRESENT
	Q(EHsPhyCtrl) |= (1u << 20) | (1u << 28);				// UTMI_OTG_VBUS_VALID, SW_SESSVLD_SEL
	if (P(EPhyPowerDown) & 1)
		P(EPhyPowerDown) &= ~1u;
	r = DepCmd(EPhysEp0Out, ECmdStartCfg);
	if (r == KErrNone)
		r = EpConfig(EPhysEp0Out, 0, KEp0Max, 0);
	if (r == KErrNone)
		r = EpConfig(EPhysEp0In, 0, KEp0Max, 0);
	if (r == KErrNone)
		r = DepCmd(EPhysEp0Out, ECmdSetXferRes, 1);
	if (r == KErrNone)
		r = DepCmd(EPhysEp0In, ECmdSetXferRes, 1);
	if (r != KErrNone)
		return r;
	R(EDalepena) = 3;
	StartSetup();
	R(EDctl) = (R(EDctl) & ~(1u << 30)) | (1u << 31);		// RunStop: connect
	Running = ETrue;
	return KErrNone;
	}

// from the poll only: halt (the host sees a disconnect), then a full bring-up. On failure USB stays stopped and
// everything the controller might own stays quarantined.
static TInt RestartFailures;								// in a row; a few more tries before USB stays stopped
const TInt KRestartTries = 3;
// After a restart the host must reset the bus within KHostWaitMs; else the device goes and comes again, a few times
// (a host that missed the reconnect: seen on a Mac when the USB debugging switch changed the device's functions)
static TUint32 RestartTick;
static TInt ResetsAtRestart, Reconnects;
const TInt KHostWaitMs = 5000, KReconnects = 3;

static void RestartController()
	{
	Restart = EFalse;
	Running = EFalse;
	++Restarts;
	TInt r = Halt();
	const TBool halted = r == KErrNone;
	if (halted)
		{
		NKern::Sleep(NKern::TimerTicks(1000));				// long enough for the host to see the device go
		r = Bringup();
		}
	if (r != KErrNone)
		Dma.iQuarantined |= Dma.iOwned | Dma.iPending;
	Kern::Printf("[usb] controller restart %d (%s; dctl %08x dsts %08x); DMA %s", r, halted ? "bring-up" : "halt",
		R(EDctl), R(EDsts), r == KErrNone ? "reinitialised" : "kept quarantined");
	// another full try (halt, core reset, bring-up): only a proven halt + reset frees the quarantined DMA
	Restart = r != KErrNone && ++RestartFailures <= KRestartTries;
	if (r == KErrNone)
		{
		RestartFailures = 0;
		RestartTick = NKern::TickCount();
		ResetsAtRestart = Resets;
		}
	}

// from the poll: a restart the host hasn't answered with a bus reset in time gets another disconnect and connect
static void WatchHost()
	{
	if (!RestartTick)
		return;
	if (Resets != ResetsAtRestart)
		{
		RestartTick = 0;
		Reconnects = 0;
		return;
		}
	if (NKern::TickCount() - RestartTick < (TUint32)NKern::TimerTicks(KHostWaitMs))
		return;
	RestartTick = 0;
	if (++Reconnects > KReconnects)
		return;
	Kern::Printf("[usb] no bus reset %d ms after a restart (dsts %08x): reconnect %d", KHostWaitMs, R(EDsts), Reconnects);
	Restart = ETrue;
	}

static void PollDfcFn(TAny*);
static TDfc PollDfc(PollDfcFn, NULL, 1);
static void PollTimerFn(TAny*) { PollDfc.Add(); }
static NTimer PollTimer(PollTimerFn, NULL);
static TDynamicDfcQue* UsbQ;

static TInt ComposeDescriptors()
	{
	memcpy(Device, Fns[0]->iDevice, sizeof(Device));
	memcpy(Qualifier, Fns[0]->iQualifier, sizeof(Qualifier));
	const TUint8 header[9] = { 9, 2, 0, 0, 0, 1, 0, 0x80, 50 };
	(void)header;
	TInt len = 9;
	Interfaces = Fns[0]->iInterfaceCount;
	memcpy(Config + len, Fns[0]->iFragment, Fns[0]->iFragmentLen);
	len += Fns[0]->iFragmentLen;
	const TUint8 h[9] = { 9, 2, (TUint8)len, (TUint8)(len >> 8), (TUint8)Interfaces, 1, 0, 0x80, 50 };	// 100 mA
	memcpy(Config, h, 9);
	ConfigLen = len;
	return KErrNone;
	}

static void PollDfcFn(TAny*)
	{
	if (Restart)
		RestartController();
	if (Running)
		{
		TUint32 dsts = R(EDsts);
		TUsbResumeTracker::TAction link = Link.Observe((dsts >> 18) & 0xf);
		if (link != TUsbResumeTracker::ENone)
			{
			if (link == TUsbResumeTracker::ESuspend)
				++Suspends;
			else
				++Resumes;
			Kern::Printf("[usb] link %s (dsts %08x)", link == TUsbResumeTracker::ESuspend ? "suspend" : "resume", dsts);
			}
		A64Usb_ProcessEvents();
		WatchHost();
		if (Restart)
			RestartController();
		if (Running && !Restart)
			for (TInt f = 0; f < ActiveFns; ++f)
				Fns[f]->iPoll();
		if (Restart)
			RestartController();
		}
	PollTimer.OneShot(1);
	}

static TInt ComposeDescriptors();

__attribute__((weak)) const SA64UsbFunction* A64UsbDebugFunction() { return NULL; }
__attribute__((weak)) TBool A64UsbDebugAtBoot() { return EFalse; }

// Monitor-only console: no second ACM function and no SGI doorbell (iIsr is NULL; everything is polled on UsbQ).
TInt A64UsbDebugSet(TInt aOn) { return aOn ? KErrNone : KErrNone; }
TInt A64UsbDebugGet() { return 0; }
void A64Usb_Doorbell() {}

// ---- KEY2 USB3 GDSC, GCC clocks and QUSB2 (rev1) PHY bring-up (thread context, before DWC3 core access) ----
namespace
	{
	volatile TUint32& G(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
	const TUint32 KGcc = 0x00100000, KPhyBase = 0x0c012000, KRefClkCbcr = 0x00188018, KTcsrClamp = 0x01fcb24c;
	volatile TUint32& P32(TUint32 aOff) { return *(volatile TUint32*)(A64_Io(KPhyBase) + aOff); }
	void DmbU() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	// clk_branch2_check_halt (clk-branch.c): CLK_OFF (bit31) clear OR NOC FSM status == 0x2 (bits 28..30).
	TBool BranchHaltedCleared(TUint32 aCbcrPhys)
		{
		TUint32 v = G(aCbcrPhys);
		return !(v & (1u << 31)) || ((v & (0x7u << 28)) == (0x2u << 28));
		}
	TInt BranchOn(TUint32 aCbcrOff)
		{
		G(KGcc + aCbcrOff) = G(KGcc + aCbcrOff) | 1u;
		DmbU();
		for (TInt i = 0; i < 2000; ++i)
			{
			if (BranchHaltedCleared(KGcc + aCbcrOff))
				return KErrNone;
			Kern::NanoWait(10000); // 10 us
			}
		return KErrTimedOut;
		}
	TInt RcgCfg(TUint32 aCmdOff, TUint32 aCfgVal)
		{
		TUint32 m = (0x1fu) | (7u << 8) | (3u << 12);
		G(KGcc + aCmdOff + 4) = (G(KGcc + aCmdOff + 4) & ~m) | aCfgVal;
		DmbU();
		G(KGcc + aCmdOff) = G(KGcc + aCmdOff) & ~(1u << 31); // CMD_ROOT_OFF clear
		G(KGcc + aCmdOff) = G(KGcc + aCmdOff) | 1u;         // CMD_UPDATE
		DmbU();
		for (TInt i = 0; i < 2000; ++i)
			{
			if (!(G(KGcc + aCmdOff) & 1u))
				return KErrNone;
			Kern::NanoWait(10000);
			}
		return KErrTimedOut;
		}

	// DTB qcom,qusb-phy-init-seq on qusb@c012000: {value, offset} pairs written with 32-bit writes (qusb_phy_write_seq).
	const TUint32 KPhyInitSeq[][2] =
		{
		{ 0xb8, 0x80 }, { 0x93, 0x84 }, { 0x83, 0x88 }, { 0xc0, 0x8c }, { 0x30, 0x08 },
		{ 0x79, 0x0c }, { 0x21, 0x10 }, { 0x14, 0x9c }, { 0x9f, 0x1c }, { 0x00, 0x18 },
		};
	}

TInt A64UsbPowerOn(TUint32& aPll)
	{
	// 1. USB3 GDSC at 0x0010f004 (DTB USB3_GDSC-supply -> gdsc@10f004): SW_COLLAPSE (bit 0) off, PWR_ON (bit 31) on.
	G(KGcc + 0xf004) = G(KGcc + 0xf004) & ~1u;
	DmbU();
	TBool gdscOn = EFalse;
	for (TInt i = 0; i < 1000; ++i)
		{
		if (G(KGcc + 0xf004) & (1u << 31)) { gdscOn = ETrue; break; }
		Kern::NanoWait(10000);
		}
	Kern::Printf("[usb] gdsc %08x", G(KGcc + 0xf004));
	if (!gdscOn)
		return -100;

	// 2. Root clock configs (freq tables + gcc_parent_map_0 in gcc-sdm660.c): master 66.67 MHz, mock_utmi XO 19.2 MHz.
	TInt rr = RcgCfg(0xf014, 0x608u);
	if (rr != KErrNone) return -101;
	rr = RcgCfg(0xf028, 0x001u);
	if (rr != KErrNone) return -102;

	// 3. Branch clocks on (dwc3-msm.c order: iface, core, sleep, utmi, plus bus_aggr and cfg_ahb).
	const TUint32 branches[] = { 0x5018, 0xf008, 0xf00c, 0xf010, 0xf03c, 0x6a004 };
	for (TUint i = 0; i < sizeof(branches) / sizeof(branches[0]); ++i)
		if (BranchOn(branches[i]) != KErrNone)
			{
			Kern::Printf("[usb] CBCR %x off=%08x FAIL", branches[i], G(KGcc + branches[i]));
			return -110 - (TInt)i;
			}

	// 4. Controller core reset (GCC_USB_30_BCR at 0xf000, reset ID 7).
	G(KGcc + 0xf000) = 1;
	DmbU();
	Kern::NanoWait(100000); // 100 us
	G(KGcc + 0xf000) = 0;
	DmbU();
	Kern::NanoWait(100000);

	// 5. QUSB2 rev1 PHY init (phy-msm-qusb.c qusb_phy_init with major_rev < 2, "cml" diff clock, TCT tune2 policy).
	//    Zero regulator/SPMI/RPM writes: rails must already be supplied (USB cable attached / proxy LDOs).
	G(KTcsrClamp) = 0;                                      // release tcsr_clamp_dig_n_1p8
	DmbU();
	P32(0xbc) = 0;                                          // QUSB2PHY_PORT_INTR_CTRL = 0
	G(KRefClkCbcr) = G(KRefClkCbcr) & ~1u;                  // ref_clk_base bit 0 off before PHY reset
	DmbU();
	G(KGcc + 0x12000) = 1;                                  // GCC_QUSB2PHY_PRIM_BCR (reset ID 0) pulse
	DmbU();
	Kern::NanoWait(150000); // 150 us
	G(KGcc + 0x12000) = 0;
	DmbU();
	Kern::NanoWait(150000);

	TUint32 resetVal = P32(0x04);                           // QUSB2PHY_PLL_TEST
	P32(0xB4) = (1u << 5) | (1u << 1) | 1u;                  // PORT_POWERDOWN: CLAMP_N_EN|FREEZIO_N|POWER_DOWN = 0x23
	DmbU();
	for (TUint i = 0; i < sizeof(KPhyInitSeq) / sizeof(KPhyInitSeq[0]); ++i)
		P32(KPhyInitSeq[i][1]) = KPhyInitSeq[i][0];           // write seq[i] (value) to seq[i+1] (offset)
	DmbU();
	P32(0xB4) = (1u << 5) | (1u << 1);                       // enable PHY: CLAMP_N_EN|FREEZIO_N = 0x22 (POWER_DOWN=0)
	DmbU();
	Kern::NanoWait(160000); // ~150-160 us
	(void)resetVal;
	G(KRefClkCbcr) = G(KRefClkCbcr) | 1u;                    // diff clk (!is_se_clk): ref_clk_base |= REFCLK_ENABLE
	DmbU();
	Kern::NanoWait(110000); // ~100-110 us
	DmbU();
	aPll = P32(0x38) & 0xff;                               // QUSB2PHY_PLL_STATUS
	Kern::Printf("[usb] phy pd=%02x pll=%02x lock=%d cb8=%08x", P32(0xB4) & 0xff, aPll, !!(aPll & (1u << 5)), G(KRefClkCbcr));
	return (aPll & (1u << 5)) ? KErrNone : KErrGeneral;      // PLL_LOCK = BIT(5)
	}

static TInt UsbStartBody()
	{
	TUint32 pll = 0;
	TInt r = A64UsbPowerOn(pll);
	if (r != KErrNone)
		{
		Kern::Printf("[usb] USB power/PHY failed %d pll=%02x (0 PMIC/RPM writes)", r, pll);
		return r;
		}
	TUint32 id = R(EGsnpsid);
	Kern::Printf("[usb] DWC3 id=%08x dctl=%08x dsts=%08x", id, R(EDctl), R(EDsts));
	if ((id & 0xffff0000u) != 0x55330000u)
		return KErrGeneral;

	Fns[0] = &KA64UsbFunction;
	FnCount = 1;
	ActiveFns = 1;
	WantFns = 1;
	if (ComposeDescriptors() != KErrNone)
		return KErrOverflow;
	TInt off = EOffEpBufs;
	for (TInt i = 0; i < Fns[0]->iEndpointCount; ++i)
		{
		const SA64UsbEndpoint& e = Fns[0]->iEndpoints[i];
		if (e.iPhysEp < 2 || e.iPhysEp >= KPhysEps || off + e.iBufSize > KAreaSize || (FnMask & (1u << e.iPhysEp)))
			return KErrOverflow;
		BufOff[e.iPhysEp] = off;
		off += e.iBufSize;
		FnMask |= 1u << e.iPhysEp;
		EpOwner[e.iPhysEp] = 0;
		}
	NKern::ThreadEnterCS();
	TInt r2 = Epoc::AllocPhysicalRam(KAreaSize, AreaPhys, 12);
	const TBool allocated = r2 == KErrNone;
	DPlatChunkHw* chunk = NULL;
	if (r2 == KErrNone)
		r2 = DPlatChunkHw::New(chunk, AreaPhys, KAreaSize, EMapAttrSupRw | EMapAttrBufferedNC);
	_LIT(KName, "UsbQ");
	if (r2 == KErrNone)
		r2 = Kern::DynamicDfcQCreate(UsbQ, 27, KName);
	if (r2 != KErrNone)
		{
		if (chunk)
			chunk->Close(NULL);
		if (allocated)
			Epoc::FreePhysicalRam(AreaPhys, KAreaSize);
		}
	NKern::ThreadLeaveCS();
	if (r2 != KErrNone)
		return r2;
	Area = chunk->LinearAddress();
	r = Bringup();
	if (r != KErrNone)
		{
		Kern::Printf("[usb] bringup failed %d", r);
		return r;
		}
	Fns[0]->iDump();
	PollDfc.SetDfcQ(UsbQ);
	PollTimer.OneShot(1);
	Kern::Printf("[usb] ACM monitor up (poll only)");
	return KErrNone;
	}

static TInt TrapEsr = 0, TrapFar = 0;
static void UsbTrapHandler(TExcTrap* aTrap, DThread*, TAny*)
	{
	__asm__ __volatile__("mrs %0, esr_el1\n\tmrs %1, far_el1" : "=r"(TrapEsr), "=r"(TrapFar));
	aTrap->Exception(-9500);
	}

void A64StartUsbConsole()
	{
	TInt r = KErrNone;
	XTRAP(r, UsbTrapHandler, UsbStartBody());
	if (r != KErrNone)
		Kern::Printf("[usb] USB start stopped r=%d ESR=%08x FAR=%08x", r, TrapEsr, TrapFar);
	}
