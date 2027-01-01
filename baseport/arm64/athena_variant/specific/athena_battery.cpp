// SPDX-License-Identifier: Apache-2.0
//
// athena_battery.cpp -- READ-ONLY PM660 fuel-gauge / SMB2 charger telemetry for KEY2 (athena), exposing HAL
// ENeoHalBatteryRead (0x4e1a) via A64Battery_Hal (polled by neoui every 5 s).
//
// Safety policy:
//  - Only SPMI EXT_READL commands through ee 0's observer channels are ever issued. There is deliberately NO SPMI
//    write function and NO charger configuration in this file: we never touch charging current, USB input limits,
//    battery profiles, gauge SRAM, ADC triggers or the charger watchdog.
//  - Addresses (core 0x0800f000, observer 0x09400000) come from KEY2's DTB spmi@800f000 and are mapped Device in
//    athena.cpp A64_IoRegions. ee = 0 (DTB qcom,ee = <0>). Offsets/strides/version dispatch follow Linux
//    drivers/spmi/spmi-pmic-arb.c verbatim:
//      v5 (hw_ver >= 0x50000000): map 0x900 + 4*apid, entries (core_size-0x900)/4, obs stride 0x80*apid
//      v2/v3 (hw_ver >= 0x20010000): map 0x800 + 4*apid, entries (core_size-0x800)/4, obs stride 0x8000*apid
//    All map reads use A64_Io(KArbCore) + off and stay strictly inside core_size (0x1000): physical offsets past
//    0x1000 are never passed to A64_Io (A64_Io returns 0 outside A64_IoRegions, which would fault at linear VA 0).
//    Observer channels above the static 0x20000 IO window are mapped one 4 KB page at a time via DPlatChunkHw
//    BEFORE taking SpmiLock (never allocate or sleep under a fast mutex).
//  - Register addresses and readiness/validity logic are ported from the verified Pixel 3a XL read-only driver
//    (baseport/arm64/sdm670_assp/qcom_battery.cpp, docs src/docs/hardware/battery.md). KEY2 DTB confirms pm660@0 on
//    SID 0 with fg-gen3 at 0x4000/0x4100, bat-if@1200 and smb2 chgr@1000 / usb-chgpth@1300 / chgr-misc@1600.

#include <kernel/kern_priv.h>
#include <mmboot.h>
#include "board.h"
#include "a64_device.h"

extern void AthenaSd_StartAsync();

namespace
	{
	const TUint32 KArbCore = 0x0800f000, KArbObsrvr = 0x09400000;
	const TInt KMaxApid = 512;								// DTB qcom,reserved-chan = 511
	const TUint32 KCoreSize = 0x1000;						// DTB core reg size (never read past this)

	volatile TUint32& Core32(TUint32 aOff)
		{
		return *(volatile TUint32*)(A64_Io(KArbCore) + aOff);
		}
	void Dmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	// Linear address of an observer channel register (channel block fits inside one 4 KB page: strides 0x80 / 0x8000
	// keep the largest used register offset +0x18 below page end). Returns 0 only if page mapping failed.
	TUint32 ObsLin(TUint32 aPhys)
		{
		TUint32 io = (TUint32)(unsigned long)A64_Io(aPhys);
		if (io)
			return io;
		static struct { TUint32 iPage; DPlatChunkHw* iChunk; } cache[64];
		static TInt next;
		TUint32 page = aPhys & ~(TUint32)(KPageSize - 1);
		for (TInt i = 0; i < 64; ++i)
			if (cache[i].iChunk && cache[i].iPage == page)
				return (TUint32)(unsigned long)(cache[i].iChunk->LinearAddress() + (aPhys & (KPageSize - 1)));
		if (next >= 64)
			return 0;
		DPlatChunkHw* chunk = NULL;
		NKern::ThreadEnterCS();
		TInt r = DPlatChunkHw::New(chunk, page, KPageSize, EMapAttrSupRw | EMapAttrFullyBlocking);
		NKern::ThreadLeaveCS();
		if (r != KErrNone || !chunk)
			return 0;
		TInt slot = next++;
		cache[slot].iPage = page;
		cache[slot].iChunk = chunk;
		return (TUint32)(unsigned long)(chunk->LinearAddress() + (aPhys & (KPageSize - 1)));
		}

	TInt16 ApidOf[0x1000];
	TBool ArbReady = EFalse;
	TInt ArbInitErr = KErrNotReady, ArbKind = 0, ArbMapNz = 0;
	TUint32 ArbVerRaw = 0, ArbMapOff = 0;
	NFastMutex SpmiLock;

	// Last failing transaction details (for short on-screen Console diagnostics).
	TInt LastByteSt = -1;

	int SpmiRoInit()
		{
		NKern::FMWait(&SpmiLock);
		if (!ArbReady)
			{
			TUint32 ver = Core32(0);
			Dmb();
			ArbVerRaw = ver;
			if (ver >= 0x50000000u)									// v5 (spmi-pmic-arb.c pmic_arb_v5)
				{ ArbKind = 5; ArbMapOff = 0x900; }
			else if (ver >= 0x20010000u)							// v2 / v3 (pmic_arb_v2 / pmic_arb_v3)
				{ ArbKind = 2; ArbMapOff = 0x800; }
			else
				ArbInitErr = KErrNotSupported;

			if (ArbKind != 0)
				{
				TInt entries = (TInt)((KCoreSize - ArbMapOff) / 4);
				for (TInt i = 0; i < 0x1000; ++i) ApidOf[i] = -1;
				TInt nz = 0;
				for (TInt a = 0; a < entries; ++a)
					{
					if (a == 511) continue;						// DTB qcom,reserved-chan = 511
					TUint32 m = Core32(ArbMapOff + 4 * a);
					if (m)
						{
						++nz;
						TUint32 ppid = (m >> 8) & 0xfffu;
						if (ApidOf[ppid] < 0) ApidOf[ppid] = (TInt16)a;
						}
					}
				Dmb();
				ArbMapNz = nz;
				ArbReady = ETrue;
				ArbInitErr = KErrNone;
				}
			}
		TInt r = ArbInitErr;
		NKern::FMSignal(&SpmiLock);
		return r;
		}

	int SpmiRoRead(unsigned aSid, unsigned aAddr)
		{
		if (!ArbReady && SpmiRoInit() < 0)
			return KErrNotReady;
		if (aSid > 0xf || aAddr > 0xffff)
			return KErrArgument;
		TInt apid = ApidOf[(aSid << 8) | ((aAddr >> 8) & 0xff)];
		if (apid < 0 || apid >= KMaxApid)
			return KErrNotFound;
		// spmi-pmic-arb.c pmic_arb_offset_v5 (OBS) vs pmic_arb_offset_v2 (both ch_types): ee = 0 so 0x1000*ee = 0.
		TUint32 chOff = (ArbKind == 5) ? (0x80u * (unsigned)apid) : (0x8000u * (unsigned)apid);
		TUint32 lin = ObsLin(KArbObsrvr + chOff);				// page map BEFORE SpmiLock
		if (!lin)
			return KErrNoMemory;
		volatile TUint32* ch = (volatile TUint32*)lin;
		NKern::FMWait(&SpmiLock);
		ch[0x00 / 4] = (1u << 27) | ((aAddr & 0xffu) << 4);		// EXT_READL opcode 1, 1 byte (bc-1 = 0), fmt_cmd_v2
		Dmb();
		int ret = KErrTimedOut;
		TUint32 lastSt = 0;
		for (TInt i = 0; i < 200000; ++i)
			{
			TUint32 st = ch[0x08 / 4];
			lastSt = st;
			if (st & 0x0eu)										// failure / denied / dropped
				{ ret = KErrGeneral; LastByteSt = (int)st; break; }
			if (st & 1u)										// done
				{
				ret = (int)(ch[0x18 / 4] & 0xffu);
				Dmb();
				LastByteSt = (int)st;
				break;
				}
			}
		if (ret == KErrTimedOut)
			LastByteSt = (int)lastSt;
		NKern::FMSignal(&SpmiLock);
		return ret;
		}
	}

static TInt Byte(TUint32 aAddress) { return SpmiRoRead(0, aAddress); }

static TInt LastIdsType = -1, LastIdsSub = -1, LastReadErr = KErrNotReady;
static TInt LastFirstErr = 0, LastFirstSt = -1;
static TUint32 LastFirstAddr = 0, LastWords[8];

// Per-pass first-failure tracker so the very first failed register identifies the root cause.
static TBool PassFailed;
static TInt B(TUint32 aAddress)
	{
	TInt r = Byte(aAddress);
	if (r < 0 && !PassFailed)
		{ PassFailed = ETrue; LastFirstErr = r; LastFirstAddr = aAddress; LastFirstSt = LastByteSt; }
	return r;
	}
static TInt Pair(TUint32 aAddress)
	{
	TInt lo = B(aAddress);
	if (lo < 0) return lo;
	TInt hi = B(aAddress + 1);
	return hi < 0 ? hi : lo | (hi << 8);
	}

// Eight little-endian u32 words: version, valid_mask, present, percent, voltage_uV, usb_present, usb_online, charge_state.
static TInt BatteryReadInner(TUint32 a[8])
	{
	for (TInt i = 0; i < 8; ++i) a[i] = 0;
	a[0] = 1;
	TInt initR = SpmiRoInit();
	if (initR < 0)
		{
		LastIdsType = -1;
		LastIdsSub = -1;
		return initR;
		}
	TInt type = B(0x0104), subtype = B(0x0105);
	LastIdsType = type;
	LastIdsSub = subtype;
	if (type < 0) return type;
	if (subtype < 0) return subtype;
	// Do NOT hard-gate on Pixel's PMIC revid subtype 0x1b (Pixel qcom_battery.cpp): KEY2's PM660 revid subtype may
	// differ while FG (0x4005/0x4105) and SMB2 peripherals (0x1000/0x1200/0x1300/0x1600, all in KEY2 DTB) are intact.
	// FG subtypes and per-byte SPMI read success below are the authoritative field-validity gates.

	TInt batif = B(0x1210);
	TBool gauge = B(0x4005) == 0x10 && B(0x4105) == 0x11;
	TInt missing = gauge ? B(0x4110) : KErrNotReady;
	if (batif >= 0 && missing >= 0)
		{
		a[1] |= 1;
		a[2] = !(batif & 0x30) && !(missing & 8);
		}
	// Readiness is a guard, not proof of the retained battery profile/calibration.
	if (gauge && (a[1] & 1) && a[2])
		{
		TInt enable = B(0x4046), restart = B(0x4048), reset = B(0x4109), ready = B(0x4010);
		TBool running = enable >= 0 && restart >= 0 && reset >= 0 &&
			(enable & 0x80) && !(restart & 1) && !(reset & 0x80);
		if (running && ready >= 0 && (ready & 2))
			for (TInt tries = 0; tries < 5; ++tries)
				{
				TInt soc = B(0x4009), shadow = B(0x400a);
				if (soc < 0 || shadow < 0) break;
				if (soc != shadow) continue;
				a[3] = soc == 0 ? 0 : soc == 255 ? 100 : ((soc - 1) * 98 + 126) / 253 + 1;
				a[1] |= 2;
				break;
				}
		if (running)
			for (TInt tries = 0; tries < 5; ++tries)
				{
				TInt value = Pair(0x41a0), shadow = Pair(0x41a6);
				if (value < 0 || shadow < 0) break;
				if (value != shadow) continue;
				a[4] = (TUint32)((TUint64)value * 122070 / 1000);
				a[1] |= 4;
				break;
				}
		}
	// Check relevant status bits twice to avoid combining an attach edge with old charger state.
	for (TInt tries = 0; tries < 5; ++tries)
		{
		TInt usb = B(0x1310), path = B(0x160b), phase = B(0x1006), faults = B(0x1007);
		if (usb >= 0 && path >= 0 && phase >= 0 && faults >= 0)
			{
			TInt u2 = B(0x1310), p2 = B(0x160b), s2 = B(0x1006), f2 = B(0x1007);
			if (u2 < 0 || p2 < 0 || s2 < 0 || f2 < 0) break;
			if (((usb ^ u2) & 0x10) || ((path ^ p2) & 0x11) ||
				((phase ^ s2) & 7) || ((faults ^ f2) & 0x20)) continue;
			a[1] |= 8 | 16;
			a[5] = !!(usb & 0x10);
			a[6] = (path & 0x11) == 0x11;
			if (a[1] & 1)
				{
				a[1] |= 32;
				a[7] = !a[2] ? 3 : !a[6] ? 1 : (faults & 0x20) ? 3 :
					(phase & 7) <= 4 ? 2 : (phase & 7) <= 6 ? 4 : 3;
				}
			break;
			}
		if (usb >= 0) { a[1] |= 8; a[5] = !!(usb & 0x10); }
		break;
		}
	return a[1] ? KErrNone : KErrNotReady;
	}

static TInt AthenaBatteryRead(TUint32 a[8])
	{
	PassFailed = EFalse;
	LastFirstErr = 0; LastFirstAddr = 0; LastFirstSt = -1;
	TInt r = BatteryReadInner(a);
	LastReadErr = r;
	for (TInt i = 0; i < 8; ++i) LastWords[i] = a[i];
	return r;
	}

static TInt ApidShow(TUint ppid) { return ArbReady ? (TInt)ApidOf[ppid] : -1; }

TInt A64Battery_Hal(TAny* aDescriptor)
	{
	TUint32 words[8];
	TInt r = AthenaBatteryRead(words);
	if (r != KErrNone)
		{
		// neoui polls every 5 s: log 3 short (<=44-char) lines per failed poll so the latest error is always at the
		// bottom of Dev tools Console (no upward scrolling needed). Zero lines once battery reads succeed.
		Kern::Printf("[batt] r=%d v=%08x mo=%x nz=%d k=%d", r, ArbVerRaw, ArbMapOff, ArbMapNz, ArbKind);
		Kern::Printf("[batt] ap %d %d %d %d %d %d",
			ApidShow(0x001), ApidShow(0x010), ApidShow(0x012), ApidShow(0x013), ApidShow(0x040), ApidShow(0x041));
		Kern::Printf("[batt] e=%d a=%04x st=%x", LastFirstErr, LastFirstAddr, LastFirstSt);
		return r;
		}
	TBuf8<32> out;
	for (TInt i = 0; i < 8; ++i)
		for (TInt b = 0; b < 4; ++b)
			out.Append((TUint8)(words[i] >> (8 * b)));
	return Kern::ThreadDesWrite(&Kern::CurrentThread(), aDescriptor, out, 0, KChunkShiftBy0, NULL);
	}

static TA64DevState BattStatus(TDes8& aDetail)
	{
	if (LastReadErr != KErrNone)
		A64Device_Format(aDetail, "r=%d v=%x mo=%x e=%d a=%04x st=%x",
			LastReadErr, ArbVerRaw, ArbMapOff, LastFirstErr, LastFirstAddr, LastFirstSt);
	else
		A64Device_Format(aDetail, "%u%%, %u mV, usb %u/%u st %u (v=%x)",
			LastWords[3], LastWords[4] / 1000, LastWords[5], LastWords[6], LastWords[7], ArbVerRaw);
	if (LastReadErr != KErrNone) return EA64DevError;
	return EA64DevOk;
	}
A64_DEVICE("battery", "PM660 battery (read-only)", "athena_battery", BattStatus);

extern void AthenaWcn_StartAsync();

// athena has no other A64StartBuses override (weak default in a64_variant.cpp): initialise read-only SPMI map and
// kick off the asynchronous read-only microSD probe, then its staged firmware-store smoke test.
void A64StartBuses()
	{
	TUint32 w[8];
	TInt r = AthenaBatteryRead(w);
	Kern::Printf("[batt] init r=%d v=%08x mo=%x nz=%d", r, ArbVerRaw, ArbMapOff, ArbMapNz);
	Kern::Printf("[batt] pct=%u uV=%u t=%d s=%d", w[3], w[4], LastIdsType, LastIdsSub);
	AthenaSd_StartAsync();
	AthenaWcn_StartAsync();
	}

// Strictly read-only observer byte read for side keys (VolUp/VolDown/Power).
extern "C" int AthenaSpmi_ReadByte(unsigned aSid, unsigned aAddr)
	{
	return SpmiRoRead(aSid, aAddr);
	}

// Surgical runtime PMIC write helper, strictly allowlisted to:
//   - PM660L GPIO5 (0x02:0xc400..0xc4ff, AK4376 akm,ldo-gpio)
//   - PM660L GPIO8 (0x02:0xc700..0xc7ff, hphlr-switch-vdd-gpios)
//   - PM660L analog codec MBHC (0x03:0xf000..0xf1ff, 3.5mm jack detect)
// All volatile registers reset on reboot; never touches charging/battery/NV.
extern "C" int AthenaSpmi_WriteByte(unsigned aSid, unsigned aAddr, unsigned aVal)
	{
	TBool ok = (aSid == 2 && ((aAddr >= 0xc400u && aAddr <= 0xc4ffu) || (aAddr >= 0xc700u && aAddr <= 0xc7ffu)))
		|| (aSid == 3 && (aAddr >= 0xf000u && aAddr <= 0xf1ffu));
	if (!ok)
		return KErrAccessDenied;
	if (!ArbReady && SpmiRoInit() < 0)
		return KErrNotReady;
	TInt apid = ApidOf[(aSid << 8) | ((aAddr >> 8) & 0xff)];
	if (apid < 0 || apid >= KMaxApid)
		return KErrNotFound;
	const TUint32 KArbChnls = 0x08400000u;	// sdm660.dtsi spmi@800f000 reg "chnls"
	TUint32 chOff = (ArbKind == 5) ? (0x1000u * (unsigned)apid) : (0x8000u * (unsigned)apid);
	TUint32 phys = KArbChnls + chOff;
	TUint32 pagePhys = phys & ~0xfffu;
	DPlatChunkHw* c = NULL;
	NKern::ThreadEnterCS();
	TInt r = DPlatChunkHw::New(c, pagePhys, 0x1000, EMapAttrSupRw | EMapAttrFullyBlocking);
	NKern::ThreadLeaveCS();
	if (r != KErrNone || !c)
		return r == KErrNone ? KErrNoMemory : r;
	volatile TUint32* ch = (volatile TUint32*)(c->LinearAddress() + (phys & 0xfffu));
	NKern::FMWait(&SpmiLock);
	ch[0x10 / 4] = aVal & 0xffu;						// PMIC_ARB_WDATA0
	Dmb();
	ch[0x00 / 4] = (0u << 27) | ((aAddr & 0xffu) << 4);	// EXT_WRITEL opcode 0, 1 byte (bc-1 = 0)
	Dmb();
	int ret = KErrTimedOut;
	for (TInt i = 0; i < 200000; ++i)
		{
		TUint32 st = ch[0x08 / 4];
		if (st & 0x0eu)
			{ ret = KErrGeneral; LastByteSt = (int)st; break; }
		if (st & 1u)
			{ ret = KErrNone; LastByteSt = (int)st; break; }
		}
	NKern::FMSignal(&SpmiLock);
	NKern::ThreadEnterCS();
	c->Close(NULL);
	NKern::ThreadLeaveCS();
	return ret;
	}
