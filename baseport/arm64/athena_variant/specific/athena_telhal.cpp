// SPDX-License-Identifier: Apache-2.0
//
// athena_telhal.cpp -- KEY2 (athena) variant HAL functions the Wi-Fi user side needs from the kernel, as NeoSymbian
// EHalGroupVariant (a64_variant.cpp forwards 0x4e1b/0x4e1c/0x4e1d/0x4e23 here), matching the Pixel 3a XL
// sdm670_assp/qcom_telhal.cpp ABI that reference/neohw's WIFID.EXE and NEONET.EXE are built against
// (sys/src/lib.rs FW_READ/WLAN_MSA/WLAN_START/PRNG, wifid/src/hal.rs, neonet/src/lib.rs).
//   0x4e1b FwRead      a1 = SIo { 0; byte offset; len <= 64 KB; buf }, a2 = "IMAGE/NAME.EXT" (8.3, in a 32-byte
//                      buffer): read-only access to the microSD /fw files (WcnFw_* in wcn_fwstore.cpp), the role of
//                      the Pixel's modem_a FAT16. len 0 -> the file's size; else the bytes read. WIFID's board data
//                      source on OnePlus (IMAGE/BDWLAN.Bxx / IMAGE/BDWLAN.BIN).
//   0x4e1c WlanMsa     a1 = SIo { op; phys; size; secure }: op 2 returns the MSA carve-out address >> 12 (wifid
//                      hal.rs Fw::msa()); op 1 assign / op 0 release are idempotent checks here because athena's W1
//                      (athena_wcn_services.cpp WlfwAssignMsa) already made the SCM VMID assignment at WLFW
//                      MSA_INFO. Regions are inside [KMsaPhys, KMsaPhys + KMsaSize), 4K aligned.
//   0x4e1d WlanStart   Wcn3990_Start() (athena_wcn3990.cpp): already up from W1; KErrInUse while it runs, as Pixel
//   0x4e23 Prng        a1 = TDes8* (1..256 bytes): the SoC hardware PRNG at 0x00793000, AHB clock voted through
//                      GCC 0x152004 bit 13 (gcc-sdm660.c gcc_prng_ahb_clk), for WIFID's SNonce and NEONET's seed.
// Everything else the dispatcher forwards here (0x4e0d..0x4e18, 0x4e24..0x4e28, 0x4e2a: modem/ADSP/IPA/audio/haptic)
// stays KErrNotSupported on KEY2: this port runs no MODEMD/HWHUB/ADSP.
// Safety: every access here is a read (WcnFw_* is read-only; Prng reads the SoC PRNG only). No SPMI/PMIC writes.
#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "athena_qup.h"
#include "../../common/inc/a64_mutex.h"

TInt WcnFw_Find(const char* aName, TUint64& aSize);			// wcn_fwstore.cpp: /fw on microSD, read-only
TInt WcnFw_ReadAt(TUint32 aIdx, TUint64 aOffset, TUint32 aLen, TUint8* aBuf);
TInt Wcn3990_Start();										// athena_wcn3990.cpp: W2 data path on its own thread
void WcnQrtr_GetState(TUint32 aOut[4]);						// athena_wcn_bringup.cpp: T2 HWHUB QRTR relay
TInt WcnQrtr_RelaySend(const TUint8* aPkt, TInt aLen);
TInt WcnQrtr_RelayRecv(TUint8* aBuf, TInt aMaxLen);
void WcnServices_GetRmtfsInfo(TUint32& aPhys, TUint32& aSize);
void WcnAdsp_GetState(TUint32 aOut[4]);						// athena_wcn_bringup.cpp: T3b ADSP relay
TInt WcnAdsp_ChanSend(TInt aChan, const TUint8* aData, TInt aLen);
TInt WcnAdsp_ChanRecv(TInt aChan, TUint8* aBuf, TInt aMaxLen);
TInt AthenaRpm_AudioPowerVote();								// athena_rpm.cpp: pm660_l13 1.8V for TFA98xx/AK4376
extern "C" int AthenaSpmi_ReadByte(unsigned aSid, unsigned aAddr);	// athena_battery.cpp
extern "C" int AthenaSpmi_WriteByte(unsigned aSid, unsigned aAddr, unsigned aVal);	// athena_battery.cpp (PM660L GPIO5 only)

namespace
	{
	struct SIo { TUint32 iA, iB, iLen, iBuf; };
	const TInt KChunk = 0x10000;
	const TUint32 KMsaPhys = 0x85700000u, KMsaSize = 0x00100000u;	// athena_wcn_services.cpp KMsaPhys/KMsaSize
	const TUint32 KPrng = 0x00793000u, KPrngClkVote = 0x00152004u;	// Pixel qcom_telhal.cpp; SDM660 gcc-sdm660.c

	// a file of /fw (microSD, read-only) by its 8.3 path under IMAGE/ -- the Pixel FwRead accepts only IMAGE/NAME.EXT
	static TInt FwRead(const SIo& aIo, const TAny* aUserPath)
		{
		if (!aUserPath || aIo.iLen > (TUint32)KChunk)
			return KErrArgument;
		char path[32];
		kumemget(path, aUserPath, sizeof(path) - 1);
		path[sizeof(path) - 1] = 0;
		TInt n = 0;
		for (; path[n]; ++n)
			{
			char c = path[n];
			if (!((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' ||
				c == '-' || (c == '.' && n && path[n - 1] != '.') || (c == '/' && n == 5)))
				return KErrArgument;
			}
		if (n < 7 || memcompare((const TUint8*)path, 6, (const TUint8*)"IMAGE/", 6))
			return KErrArgument;
		TUint64 size = 0;
		TInt idx = WcnFw_Find(path + 6, size);				// basename, case-insensitive, /fw directory
		if (idx < 0)
			return idx;
		if (!aIo.iLen)
			return (TInt)size;
		if (aIo.iB >= size)
			return 0;
		TUint32 len = aIo.iLen;
		if ((TUint64)len > size - aIo.iB)
			len = (TUint32)(size - aIo.iB);
		NKern::ThreadEnterCS();
		TUint8* k = (TUint8*)Kern::Alloc(len);
		NKern::ThreadLeaveCS();
		if (!k)
			return KErrNoMemory;
		TInt r = WcnFw_ReadAt((TUint32)idx, aIo.iB, len, k);
		if (r == KErrNone)
			kumemput((TAny*)aIo.iBuf, k, len);
		NKern::ThreadEnterCS();
		Kern::Free(k);
		NKern::ThreadLeaveCS();
		return r == KErrNone ? (TInt)len : r;
		}

	// the Wi-Fi firmware's MSA regions: op 2 address query (wifid), op 1/0 idempotent (W1 already assigned them)
	static TInt WlanMsa(const SIo& aIo)
		{
		if (aIo.iA == 2)									// WiFi::Fw::msa(): the carve-out base >> 12
			{
			if (aIo.iB || aIo.iLen || aIo.iBuf)
				return KErrArgument;
			return (TInt)(KMsaPhys >> 12);
			}
		TUint32 phys = aIo.iB, size = aIo.iLen;
		if (aIo.iA > 1 || !size || (phys | size) & 0xfff || phys < KMsaPhys || size > KMsaSize ||
			phys - KMsaPhys > KMsaSize - size)
			return KErrArgument;
		// athena W1 (athena_wcn_services.cpp WlfwAssignMsa) did the Scm_AssignMem for the WLFW MSA_INFO regions;
		// re-assigning here would need the "owners" mask of a region TZ may no longer see as HLOS-owned. Idempotent.
		if (aIo.iA == 1)
			{
			Kern::Printf("[telhal] WlanMsa op1 %08x+%x secure=%u: already assigned in W1 -> ok",
				(unsigned)phys, size, (unsigned)(aIo.iBuf ? 1 : 0));
			return KErrNone;
			}
		Kern::Printf("[telhal] WlanMsa op0 release %08x+%x -> ok", (unsigned)phys, size);
		return KErrNone;
		}

	// ---- Prng (0x4e23): a1 = TDes8* whose length (1..256) is the bytes wanted, filled from the SoC's PRNG (the
	// execution-environment view at 0x793000, as Linux qcom-rng "prng-ee": DATA_OUT +0, STATUS +4 bit 0 = data
	// available, nothing to configure). Its AHB clock is the "prng" vote at GCC 0x152004 bit 13 (SDM660 gcc-sdm660.c
	// gcc_prng_ahb_clk: enable_reg 0x52004, BIT(13); GCC base 0x00100000), voted again here. For the Wi-Fi
	// handshake's nonces (W4) and NEONET's RNG seed.
	static TUint32 PrngWord()			// 0 = none within ~1 ms
		{
		TLinAddr lin = A64_Io(KPrng);
		if (!lin)
			return 0;
		volatile TUint32* prng = (volatile TUint32*)lin;
		*(volatile TUint32*)A64_Io(KPrngClkVote) |= 1u << 13;
		TUint32 v = 0;
		for (TInt t = 0; t < 1000 && !v; ++t)		// a word takes well under 1 ms; 0 counts as "not yet", as Linux
			{
			if (prng[1] & 1)
				v = prng[0];
			if (!v)
				Kern::NanoWait(1000);
			}
		return v;
		}

	static TInt Prng(TAny* aDes)
		{
		if (!aDes)
			return KErrArgument;
		TInt len = Kern::ThreadGetDesLength(&Kern::CurrentThread(), aDes);
		if (len < 1 || len > 256)
			return KErrArgument;
		for (TInt i = 0; i < len; i += 4)
			{
			TUint32 v = PrngWord();
			if (!v)
				return KErrNotReady;
			TPtrC8 word((const TUint8*)&v, Min(4, len - i));
			TInt r = Kern::ThreadDesWrite(&Kern::CurrentThread(), aDes, word, i, KChunkShiftBy0, NULL);
			if (r != KErrNone)
				return r;
			}
		return KErrNone;
		}

	// ---- T3c: AudioMem (0x4e26) — 256 KiB DMA region for AUDIOD.EXE ringtone/media PCM streaming.
	// Matches sdm670_assp/qcom_telhal.cpp ABI verbatim.
	const TUint32 KAudioBytes = 0x40000u;
	const TInt KAudioPubs = 16;
	struct SAudioPub { TUint32 iOff, iLen, iTicket, iGen; };
	static TPhysAddr gAudioPhys;
	static DPlatChunkHw* gAudioChunk;
	static TUint32 gAudioTicket, gAudioGen;
	static SAudioPub gAudioPubs[KAudioPubs];
	static DMutex* gAudioLock;
	static NFastMutex gAudioInit;
	static DMutex* gAudioI2cLock;
	static NFastMutex gAudioI2cInit;
	static TBool gAudioSmmu;
	static TBool gAudioRun, gAudioMute;
	static TInt gAudioRoute = 1, gAudioVol = 7;
	static TUint32 gAudioOps;

	// ---- T3k: lpass_q6_smmu@05100000 S1-bypass for ADSP ASM DMA (msm-audio.dtsi iommus = <&lpass_q6_smmu 1>).
	// Unmapped, stream 1 faults on the first ASM_WRITE and freezes the entire SoC (identical to Pixel 3a 0x1801).
	const TUint32 KAudioStream = 1u;
	const TUint32 KLpassSmmuBase = 0x05100000u;
	const TUint32 KLpassSmmuWin = 0x00040000u;
	const TUint32 KGccLpassGdsc = 0x0017d034u;			// msm-gdsc-660.dtsi gdsc_hlos1_vote_lpass_adsp
	const TUint32 KGccLpassSmmuClk = 0x0017d014u;		// gcc-sdm660.c hlos1_vote_lpass_adsp_smmu_clk

	static const TUint32 KLpassImplDef[][2] =
		{
		{ 0x6000, 0x2378 }, { 0x6060, 0x1055 }, { 0x6070, 0xe0 }, { 0x6074, 0xe0 },
		{ 0x6078, 0xe0 }, { 0x607c, 0xe0 }, { 0x60f0, 0xc0 }, { 0x60f4, 0xc8 },
		{ 0x60f8, 0xd0 }, { 0x60fc, 0xd8 }, { 0x6170, 0x0 }, { 0x6174, 0x30 },
		{ 0x6178, 0x60 }, { 0x617c, 0x90 }, { 0x6270, 0x0 }, { 0x6274, 0x2 },
		{ 0x6278, 0x4 }, { 0x627c, 0x6 }, { 0x62f0, 0x8 }, { 0x62f4, 0xe },
		{ 0x62f8, 0x14 }, { 0x62fc, 0x1a }, { 0x6370, 0x20 }, { 0x6374, 0x40 },
		{ 0x6378, 0x60 }, { 0x637c, 0x80 }, { 0x6784, 0x0 }, { 0x678c, 0x10 },
		{ 0x67a0, 0x0 }, { 0x67a4, 0x0 }, { 0x67a8, 0x20 }, { 0x67b0, 0x0 },
		{ 0x67b4, 0x8 }, { 0x67b8, 0xc8 }, { 0x67d0, 0x4 }, { 0x67dc, 0x8 },
		{ 0x67e0, 0x8 }, { 0x6800, 0x6 }, { 0x6900, 0x3ff }, { 0x6924, 0x202 },
		{ 0x6928, 0x10a00 }, { 0x6930, 0x500 }, { 0x6960, 0xffffffff }, { 0x6b64, 0x121151 },
		{ 0x6b68, 0xea800080 }, { 0x6c00, 0x0 }, { 0x6c04, 0x0 }, { 0x6c08, 0x0 },
		{ 0x6c0c, 0x0 }, { 0x6c10, 0x1 }, { 0x6c14, 0x1 }, { 0x6c18, 0x1 },
		{ 0x6c1c, 0x1 }, { 0x6c20, 0x2 }, { 0x6c24, 0x2 }, { 0x6c28, 0x2 },
		{ 0x6c2c, 0x2 }, { 0x6c30, 0x3 }, { 0x6c34, 0x3 }, { 0x6c38, 0x3 },
		{ 0x6c3c, 0x3 },
		};

	static TUint32 gLpassTrapEsr, gLpassTrapFar, gLpassTrapElr;
	static void LpassSmmuTrap(TExcTrap* aTrap, DThread*, TAny*)
		{
		TUint64 esr = 0, far = 0, elr = 0;
		__asm__ __volatile__("mrs %0, esr_el1" : "=r"(esr));
		__asm__ __volatile__("mrs %0, far_el1" : "=r"(far));
		__asm__ __volatile__("mrs %0, elr_el1" : "=r"(elr));
		gLpassTrapEsr = (TUint32)esr;
		gLpassTrapFar = (TUint32)far;
		gLpassTrapElr = (TUint32)elr;
		aTrap->Exception(-9502);
		}

	static inline volatile TUint32& LpassG0(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KLpassSmmuBase + aOff); }
	static inline volatile TUint32& LpassG1(TUint32 aPage, TUint32 aOff) { return *(volatile TUint32*)A64_Io(KLpassSmmuBase + aPage + aOff); }
	static inline volatile TUint32& LpassCB(TUint32 aPage, TInt aCb, TUint32 aOff)
		{ return *(volatile TUint32*)A64_Io(KLpassSmmuBase + (KLpassSmmuWin >> 1) + aCb * aPage + aOff); }

	static TInt LpassSmmuRouteBody(TUint32 aId, TUint32 aMask)
		{
		TUint32 cr0 = LpassG0(0x000);
		TUint32 idr0 = LpassG0(0x020);
		TUint32 idr1 = LpassG0(0x024);
		TUint32 idr2 = LpassG0(0x028);
		TUint32 gfsr = LpassG0(0x048);
		TUint32 page = (idr1 >> 31) ? 0x10000u : 0x1000u;
		TInt smrs = (TInt)(idr0 & 0xffu);
		TInt cbs = (TInt)(idr1 & 0xffu);
		Kern::Printf("[lsmu] @%08x cr0=%08x idr0=%08x idr1=%08x idr2=%08x gfsr=%08x page=%x smrs=%d cbs=%d",
			(unsigned)KLpassSmmuBase, (unsigned)cr0, (unsigned)idr0, (unsigned)idr1, (unsigned)idr2,
			(unsigned)gfsr, (unsigned)page, smrs, cbs);
		if (!idr0 || !idr1 || page < 0x1000u || smrs <= 0 || cbs <= 0)
			return KErrNotReady;
		if (2u * page > (KLpassSmmuWin >> 1) || (TUint64)(KLpassSmmuWin >> 1) + (TUint64)cbs * page > KLpassSmmuWin)
			return KErrNotSupported;

		// Clear stale global fault status if any.
		if (gfsr)
			LpassG0(0x048) = gfsr;

		// Log existing valid SMRs and find a free slot + free CB.
		TUint64 usedCb = 0;
		TInt slot = -1, freeSlot = -1;
		for (TInt n = 0; n < smrs; ++n)
			{
			TUint32 smr = LpassG0(0x800u + 4u * n);
			TUint32 s2cr = LpassG0(0xc00u + 4u * n);
			if (smr >> 31)
				{
				Kern::Printf("[lsmu] existing SMR[%d]=%08x S2CR=%08x", n, (unsigned)smr, (unsigned)s2cr);
				if (((s2cr >> 16) & 3u) == 0 && (s2cr & 0x3fu) < 64u)
					usedCb |= 1ull << (s2cr & 0x3fu);
				if (((smr >> 16) & 0x7fffu) == (aMask & 0x7fffu) && (smr & 0x7fffu) == (aId & 0x7fffu))
					slot = n;
				}
			else if (freeSlot < 0)
				freeSlot = n;
			}
		TInt chosen = (slot >= 0) ? slot : freeSlot;
		if (chosen < 0)
			return KErrOverflow;

		// Program attach-impl-defs from msm-arm-smmu-impl-defs-660.dtsi (required on uninitialised SMMUv2).
		const TInt nImpl = (TInt)(sizeof(KLpassImplDef) / sizeof(KLpassImplDef[0]));
		for (TInt i = 0; i < nImpl; ++i)
			LpassG0(KLpassImplDef[i][0]) = KLpassImplDef[i][1];
		__asm__ __volatile__("dmb sy" ::: "memory");

		TInt cb = -1;
		for (TInt c = cbs - 1; c >= 0; --c)
			if (!((usedCb >> c) & 1ull))
				{ cb = c; break; }
		if (cb < 0)
			return KErrOverflow;

		// Program S1-bypass context bank (identical to anoc2_smmu athena_wlan_smmu.cpp).
		LpassCB(page, cb, 0x000) = 0;								// SCTLR = 0
		LpassG1(page, 0x800u + 4u * cb) = 1u;						// CBA2R RW64 = 1
		const TUint32 KCbarBypass = (1u << 16) | (3u << 8) | (0xfu << 12);
		LpassG1(page, 0x000u + 4u * cb) = KCbarBypass | (TUint32)(cb + 2);
		LpassCB(page, cb, 0x020) = 0;								// TTBR0
		LpassCB(page, cb, 0x024) = (TUint32)(cb + 1) << 16;			// TTBR0_HI (ASID)
		LpassCB(page, cb, 0x028) = 0;								// TTBR1
		LpassCB(page, cb, 0x02c) = (TUint32)(cb + 1) << 16;			// TTBR1_HI (ASID)
		LpassCB(page, cb, 0x030) = 0;								// TTBCR
		LpassCB(page, cb, 0x010) = 0;								// TTBCR2
		LpassCB(page, cb, 0x038) = 0;								// MAIR0
		LpassCB(page, cb, 0x03c) = 0;								// MAIR1
		LpassCB(page, cb, 0x004) = 0x70000000u;						// ACTLR_QCOM OSH|ISH|NSH
		LpassCB(page, cb, 0x008) = 1u;								// RESUME_TERMINATE
		LpassCB(page, cb, 0x058) = 0xffffffffu;						// FSR clear
		LpassCB(page, cb, 0x618) = 0;								// TLBIALL
		LpassCB(page, cb, 0x7f0) = 0;								// TLBSYNC
		for (TInt i = 0; (LpassCB(page, cb, 0x7f4) & 1u) && i < 100000; ++i)
			Kern::NanoWait(1000);
		LpassCB(page, cb, 0x000) = 0x1000u | 0x20u | 0x6u;			// SCTLR: M=0 (S1 bypass), S1_ASIDPNE, CFRE, EAE
		__asm__ __volatile__("dmb sy" ::: "memory");

		TUint32 wantSmr = (1u << 31) | ((aMask & 0x7fffu) << 16) | (aId & 0x7fffu);
		TUint32 wantS2cr = (TUint32)cb;								// TYPE = TRANS (0)
		LpassG0(0xc00u + 4u * chosen) = wantS2cr;
		__asm__ __volatile__("dmb sy" ::: "memory");
		LpassG0(0x800u + 4u * chosen) = wantSmr;
		__asm__ __volatile__("dmb sy" ::: "memory");

		TUint32 rbSmr = LpassG0(0x800u + 4u * chosen);
		TUint32 rbS2cr = LpassG0(0xc00u + 4u * chosen);
		Kern::Printf("[lsmu] route stream %x (reused=%d) -> SMR[%d] cb=%d: smr=%08x s2cr=%08x cbar=%08x sctlr=%08x",
			(unsigned)aId, slot >= 0 ? 1 : 0, chosen, cb,
			(unsigned)rbSmr, (unsigned)rbS2cr,
			(unsigned)LpassG1(page, 0x000u + 4u * cb),
			(unsigned)LpassCB(page, cb, 0x000));
		if (rbSmr != wantSmr || (rbS2cr & 0xffu) != (TUint32)cb || ((rbS2cr >> 16) & 3u) != 0)
			return KErrGeneral;
		return KErrNone;
		}

	static TInt LpassSmmu_IdentityMap(TUint32 aId, TUint32 aMask)
		{
		// Vote gdsc_hlos1_vote_lpass_adsp and hlos1_vote_lpass_adsp_smmu_clk before touching 0x05100000.
		volatile TUint32& gdsc = *(volatile TUint32*)A64_Io(KGccLpassGdsc);
		gdsc &= ~1u;												// clear SW_COLLAPSE
		for (TInt i = 0; !(gdsc & (1u << 31)) && i < 5000; ++i)
			Kern::NanoWait(1000);
		volatile TUint32& clk = *(volatile TUint32*)A64_Io(KGccLpassSmmuClk);
		clk |= 1u;													// enable hlos1_vote_lpass_adsp_smmu_clk
		for (TInt i = 0; (clk & (1u << 31)) && i < 5000; ++i)
			Kern::NanoWait(1000);
		__asm__ __volatile__("dmb sy" ::: "memory");
		Kern::Printf("[lsmu] clk/gdsc voted: gdsc=%08x clk=%08x", (unsigned)gdsc, (unsigned)clk);

		TInt r = KErrNone;
		XTRAP(r, LpassSmmuTrap, r = LpassSmmuRouteBody(aId, aMask));
		if (r == -9502)
			{
			Kern::Printf("[lsmu] TRAP esr=%08x far=%08x elr=%08x",
				(unsigned)gLpassTrapEsr, (unsigned)gLpassTrapFar, (unsigned)gLpassTrapElr);
			return KErrNotReady;
			}
		return r;
		}

	static TBool AudioBusyAt(TUint32 aOff, TUint32 aLen)
		{
		for (TInt i = 0; i < KAudioPubs; ++i)
			if (gAudioPubs[i].iLen && aOff < gAudioPubs[i].iOff + gAudioPubs[i].iLen && gAudioPubs[i].iOff < aOff + aLen)
				return ETrue;
		return EFalse;
		}

	static TBool gAudioProbed = EFalse;
	static void ProbeKey2Audio();

	static TInt AudioMem(SIo& aIo)
		{
		if (aIo.iA == 0 && A64Mutex_Init(gAudioI2cLock, gAudioI2cInit, _L("AudioI2c"), KMutexOrdGeneral0) == KErrNone)
			{
			NKern::ThreadEnterCS();
			Kern::MutexWait(*gAudioI2cLock);
			ProbeKey2Audio();
			Kern::MutexSignal(*gAudioI2cLock);
			NKern::ThreadLeaveCS();
			}
		TInt r = A64Mutex_Init(gAudioLock, gAudioInit, _L("AudioMem"), KMutexOrdGeneral0);
		if (r != KErrNone)
			return r;
		TUint8* copy = NULL;
		if (aIo.iA == 1 || aIo.iA == 2 || aIo.iA == 4)
			if (aIo.iB > KAudioBytes || aIo.iLen > KAudioBytes - aIo.iB)
				return KErrArgument;
		if (aIo.iA == 1 || aIo.iA == 4)
			{
			NKern::ThreadEnterCS();
			copy = (TUint8*)Kern::Alloc(aIo.iLen ? aIo.iLen : 1);
			NKern::ThreadLeaveCS();
			if (!copy)
				return KErrNoMemory;
			if (aIo.iA == 1)
				kumemget(copy, (const TAny*)aIo.iBuf, aIo.iLen);
			}
		NKern::ThreadEnterCS();
		Kern::MutexWait(*gAudioLock);
		if (!gAudioChunk && aIo.iA == 0)
			{
			r = Epoc::AllocPhysicalRam(KAudioBytes, gAudioPhys);
			if (r == KErrNone)
				{
				r = DPlatChunkHw::New(gAudioChunk, gAudioPhys, KAudioBytes, EMapAttrSupRw | EMapAttrBufferedNC);
				if (r != KErrNone)
					Epoc::FreePhysicalRam(gAudioPhys, KAudioBytes);
				else
					{
					memclr((TAny*)gAudioChunk->LinearAddress(), KAudioBytes);
					Kern::Printf("[audio] AudioMem allocated phys=0x%08x size=0x%x",
						(unsigned)gAudioPhys, (unsigned)KAudioBytes);
					}
				}
			}
		if (r == KErrNone && gAudioChunk && !gAudioSmmu && aIo.iA == 0)
			{
			r = LpassSmmu_IdentityMap(KAudioStream, 0);
			gAudioSmmu = (r == KErrNone);
			Kern::Printf("[audio] ADSP stream %u through lpass_q6_smmu -> %d", (unsigned)KAudioStream, r);
			}
		if (r == KErrNone && !gAudioChunk)
			r = KErrNotReady;
		if (r == KErrNone)
			switch (aIo.iA)
				{
			case 0:
				aIo.iB = (TUint32)gAudioPhys;
				aIo.iLen = KAudioBytes;
				aIo.iBuf = gAudioGen;
				break;
			case 1:
				if (AudioBusyAt(aIo.iB, aIo.iLen))
					r = KErrInUse;
				else
					memcpy((TUint8*)gAudioChunk->LinearAddress() + aIo.iB, copy, aIo.iLen);
				break;
			case 2:
				{
				TUint32 off = aIo.iLen ? aIo.iB : 0, len = aIo.iLen ? aIo.iLen : KAudioBytes;
				TInt e = 0;
				while (e < KAudioPubs && gAudioPubs[e].iLen)
					++e;
				if (AudioBusyAt(off, len) || e == KAudioPubs)
					r = KErrInUse;
				else
					{
					__e32_memory_barrier();
					if (!++gAudioTicket)
						++gAudioTicket;
					gAudioPubs[e].iOff = off;
					gAudioPubs[e].iLen = len;
					gAudioPubs[e].iTicket = gAudioTicket;
					gAudioPubs[e].iGen = gAudioGen;
					aIo.iB = gAudioTicket;
					aIo.iLen = len;
					aIo.iBuf = gAudioGen;
					}
				break;
				}
			case 3:
				{
				r = KErrNotReady;
				for (TInt e = 0; e < KAudioPubs; ++e)
					if (gAudioPubs[e].iLen && gAudioPubs[e].iTicket == aIo.iB && gAudioPubs[e].iGen == aIo.iBuf
						&& aIo.iBuf == gAudioGen)
						{
						gAudioPubs[e].iLen = 0;
						r = KErrNone;
						break;
						}
				break;
				}
			case 4:
				if (AudioBusyAt(aIo.iB, aIo.iLen))
					r = KErrInUse;
				else
					{
					__e32_memory_barrier();
					memcpy(copy, (TUint8*)gAudioChunk->LinearAddress() + aIo.iB, aIo.iLen);
					}
				break;
			default:
				r = KErrArgument;
				}
		Kern::MutexSignal(*gAudioLock);
		NKern::ThreadLeaveCS();
		if (r == KErrNone && aIo.iA == 4)
			kumemput((TAny*)aIo.iBuf, copy, aIo.iLen);
		NKern::ThreadEnterCS();
		Kern::Free(copy);
		NKern::ThreadLeaveCS();
		return r;
		}

	// ---- T3d: Audio (0x4e18) — KEY2 speaker PA (TFA98xx@34) + headphone DAC (AK4376@10) on i2c_6 (0x0c1b6000).
	static void ProbeKey2Audio()
		{
		if (gAudioProbed)
			return;
		gAudioProbed = ETrue;
		TInt pr = AthenaRpm_AudioPowerVote();
		Kern::Printf("[audio] AthenaRpm_AudioPowerVote(pm660_l13 1.8V) -> %d", pr);
		// Configure LPI TLMM (0x15070000) ter_mi2s pins using KEY2 pinctrl-lpi.c lpi_offset[]:
		//   gpio4 (CLK) = 0x3000, gpio5 (WS) = 0x3010, gpio6 (SD0) = 0x4000, gpio7 (SD1) = 0x4010.
		//   (NOT pin * 0x1000! That bug missed gpio4/5 completely.)
		TLinAddr lpi = A64_Io(0x15070000u);
		if (lpi)
			{
			static const TUint32 KTerOff[4] = { 0x3000u, 0x3010u, 0x4000u, 0x4010u };
			for (TUint32 i = 0; i < 4; ++i)
				{
				volatile TUint32& ctl = *(volatile TUint32*)(lpi + KTerOff[i]);
				ctl = (ctl & ~0x3ffu) | (4u << 2) | (3u << 6);
				}
			__asm__ __volatile__("dmb sy" ::: "memory");
			Kern::Printf("[audio] LPI ter_mi2s gpio4..7 muxed func4 drv8 @3000/3010/4000/4010 (ctl4=0x%08x ctl5=0x%08x ctl6=0x%08x ctl7=0x%08x)",
				(unsigned)*(volatile TUint32*)(lpi + 0x3000u),
				(unsigned)*(volatile TUint32*)(lpi + 0x3010u),
				(unsigned)*(volatile TUint32*)(lpi + 0x4000u),
				(unsigned)*(volatile TUint32*)(lpi + 0x4010u));
			}
		NKern::Sleep(Max(1, NKern::TimerTicks(5)));
		const unsigned int KQup6 = 0x0c1b6000u, KRcg = 0x28020u, KCbcr = 0x28008u;
		int bi = AthenaQupBusInit(KQup6, KRcg, KCbcr, 22, 23, 3);
		Kern::Printf("[audio] i2c_6 (BLSP2 QUP2 0x%x) init -> %d", KQup6, bi);
		if (bi != EQupOk)
			return;
		// TFA98xx reset-gpio (gpio48) is active-HIGH: pulse high to reset, then hold LOW to release.
		AthenaGpioWriteOut(48, 1);
		NKern::Sleep(Max(1, NKern::TimerTicks(2)));
		AthenaGpioWriteOut(48, 0);
		// AK4376 dac-gpio (gpio27) PDN release: drive HIGH.
		// Also enable PM660L GPIO5 (0x02:0xc400, akm,ldo-gpio) per sdm660-bbry-athena.dtsi:475,786
		// and pinctrl-spmi-gpio.c (LV_MV subtype 0x10: output value HIGH is bit 7 of 0x44!).
		{
		int t = AthenaSpmi_ReadByte(2, 0xc404), st = AthenaSpmi_ReadByte(2, 0xc405);
		int pre40 = AthenaSpmi_ReadByte(2, 0xc440), pre44 = AthenaSpmi_ReadByte(2, 0xc444), pre46 = AthenaSpmi_ReadByte(2, 0xc446);
		int w1 = AthenaSpmi_WriteByte(2, 0xc441, 0x00);	// DIG_VIN_CTL = VIN1
		int w2 = AthenaSpmi_WriteByte(2, 0xc442, 0x05);	// DIG_PULL_CTL = NO_PULL
		int w3 = AthenaSpmi_WriteByte(2, 0xc445, 0x00);	// DIG_OUT_CTL = CMOS push-pull
		int w4 = AthenaSpmi_WriteByte(2, 0xc444, 0x80);	// LV_MV_DIG_OUT_SOURCE_CTL = OUTPUT_HIGH (bit 7)
		int w5 = AthenaSpmi_WriteByte(2, 0xc440, 0x01);	// MODE_CTL = DIGITAL_OUTPUT
		int w6 = AthenaSpmi_WriteByte(2, 0xc446, 0x80);	// EN_CTL = ENABLE
		int post40 = AthenaSpmi_ReadByte(2, 0xc440), post44 = AthenaSpmi_ReadByte(2, 0xc444), post46 = AthenaSpmi_ReadByte(2, 0xc446);
		int st1 = AthenaSpmi_ReadByte(2, 0xc408);
		Kern::Printf("[audio] AK4376 PM660L GPIO5 type=%02x/%02x pre=%02x/%02x/%02x wr=%d/%d/%d/%d/%d/%d post=%02x/%02x/%02x st1=%02x",
			t, st, pre40, pre44, pre46, w1, w2, w3, w4, w5, w6, post40, post44, post46, st1);
		}
		// SEC_MI2S TLMM pin mux for AK4376@10 headphone DAC (pinctrl-sdm660.c:1538-1542):
		//   gpio24 (SEC_MI2S_SCK) func 3 drv 8mA = 0x0cc
		//   gpio25 (SEC_MI2S_WS)  func 3 drv 8mA = 0x0cc
		//   gpio26 (SEC_MI2S_SD0) func 4 drv 8mA = 0x0d0
		//   gpio77 (hph_lr_swap)  func 0 output LOW
		AthenaGpioSetCtl(24, (3u << 2) | (3u << 6));
		AthenaGpioSetCtl(25, (3u << 2) | (3u << 6));
		AthenaGpioSetCtl(26, (4u << 2) | (3u << 6));
		AthenaGpioWriteOut(77, 0);	// hph_lr_swap_idle (0) = HPH_AKM (AK4376@10) per sdm660-internal.c:949 + sdm660-bbry-athena.dtsi:623
		// Enable PM660L GPIO8 (0x02:0xc700, hph_switch_vdd_gpio): raw output HIGH (1) per sdm660-common.c:3483.
		{
		int g8w1 = AthenaSpmi_WriteByte(2, 0xc741, 0x00);
		int g8w2 = AthenaSpmi_WriteByte(2, 0xc742, 0x05);
		int g8w3 = AthenaSpmi_WriteByte(2, 0xc745, 0x00);
		int g8w4 = AthenaSpmi_WriteByte(2, 0xc744, 0x80);	// LV_MV output HIGH (bit 7 = 1)
		int g8w5 = AthenaSpmi_WriteByte(2, 0xc740, 0x01);	// DIGITAL_OUTPUT
		int g8w6 = AthenaSpmi_WriteByte(2, 0xc746, 0x80);	// ENABLE
		Kern::Printf("[audio] SEC_MI2S gpio24..26=%03x/%03x/%03x hph_sw77=0(AKM) pm660l_g8(hi) wr=%d/%d/%d/%d/%d/%d",
			AthenaGpioGetCtl(24), AthenaGpioGetCtl(25), AthenaGpioGetCtl(26),
			g8w1, g8w2, g8w3, g8w4, g8w5, g8w6);
		}
		AthenaGpioWriteOut(27, 1);
		NKern::Sleep(Max(1, NKern::TimerTicks(10)));
		// Fast 7-bit scan of i2c_6 (0x08..0x77) to confirm every powered slave address.
		TUint8 found[16];
		TInt nFound = 0;
		unsigned char z = 0x00, tmp = 0;
		for (unsigned int addr = 0x08; addr <= 0x77; ++addr)
			{
			if (AthenaQupWriteRead(KQup6, addr, &z, 1, &tmp, 1) == EQupOk)
				{
				if (nFound < 16)
					found[nFound] = (TUint8)addr;
				++nFound;
				Kern::Printf("[audio] i2c_6 ACK at 0x%02x (reg00=0x%02x)", addr, tmp);
				}
			}
		Kern::Printf("[audio] i2c_6 scan done: %d device(s) ACKed", nFound);
		unsigned char reg3 = 0x03, rev[2] = { 0, 0 };
		int tr = AthenaQupWriteRead(KQup6, 0x34, &reg3, 1, rev, 2);
		Kern::Printf("[audio] TFA98xx@34 (rst=0) reg03 -> r=%d val=0x%02x%02x", tr, rev[0], rev[1]);
		if (tr == EQupOk)
			{
			static const unsigned char KRegs[] = { 0x00, 0x01, 0x02, 0x04, 0x06, 0x07, 0x09, 0x0a };
			for (unsigned int i = 0; i < sizeof(KRegs); ++i)
				{
				unsigned char rg = KRegs[i], rv[2] = { 0, 0 };
				int rr = AthenaQupWriteRead(KQup6, 0x34, &rg, 1, rv, 2);
				Kern::Printf("[audio] TFA9892 reg 0x%02x -> r=%d val=0x%02x%02x", rg, rr, rv[0], rv[1]);
				}
			// Keep TFA9892 powered down until AUDIOD starts TERTIARY_MI2S_RX BCLK (TfaSetPower(ETrue)).
			unsigned char r9[3] = { 0x09, 0x80, 0x01 };
			int wr = AthenaQupWrite(KQup6, 0x34, r9, 3);
			unsigned char g9 = 0x09, v9[2] = { 0, 0 };
			int rb = AthenaQupWriteRead(KQup6, 0x34, &g9, 1, v9, 2);
			unsigned char g0 = 0x00, v0[2] = { 0, 0 };
			int sb = AthenaQupWriteRead(KQup6, 0x34, &g0, 1, v0, 2);
			Kern::Printf("[audio] TFA9892 standby wr=%d reg09=0x%02x%02x(%d) status=0x%02x%02x(%d)",
				wr, v9[0], v9[1], rb, v0[0], v0[1], sb);
			}
		unsigned char reg0 = 0x00, cid = 0;
		int ar = AthenaQupWriteRead(KQup6, 0x10, &reg0, 1, &cid, 1);
		Kern::Printf("[audio] AK4376@10 (pdn=1) reg00 -> r=%d val=0x%02x", ar, cid);
		}

	static void TfaSetPower(TBool aOn)
		{
		if (A64Mutex_Init(gAudioI2cLock, gAudioI2cInit, _L("AudioI2c"), KMutexOrdGeneral0) != KErrNone)
			return;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*gAudioI2cLock);
		if (!gAudioProbed)
			ProbeKey2Audio();
		// TFA9892 SYS_CTRL (0x09):
		//   bit0=PWDN, bit1=I2CR, bit2=CFE(DSP en), bit3=AMPE, bit4=DCA(DCDC), bit5=SBSL, bit6=AMPC(DSP owns amp),
		//   bit7=DCDIS, bit15=MANSCONF.
		// DSP-bypass ON: 0x8038 (PWDN=0, CFE=0, AMPE=1, DCA=1, SBSL=1, AMPC=0, DCDIS=0).
		// Standby OFF:   0x8001 (PWDN=1).
		unsigned char g0 = 0x00, pre0[2] = { 0, 0 }, post0[2] = { 0, 0 };
		unsigned char g4 = 0x04, v4[2] = { 0, 0 }, g6 = 0x06, v6[2] = { 0, 0 };
		unsigned char g9 = 0x09, v9[2] = { 0, 0 }, ga = 0x0a, va[2] = { 0, 0 };
		if (aOn)
			AthenaQupWriteRead(0x0c1b6000u, 0x34, &g0, 1, pre0, 2);
		// TFA9892 I2SREG (0x04): default 0x888b has CHSA[7:6]=2 (route through CoolFlux DSP).
		// In DSP-bypass mode, clear CHSA[7:6] -> 0 (direct Left I2S -> Class-D amp): 0x880b.
		if (aOn)
			{
			unsigned char r4[3] = { 0x04, 0x88, 0x0b };
			AthenaQupWrite(0x0c1b6000u, 0x34, r4, 3);
			}
		unsigned char r9[3] = { 0x09, 0x80, aOn ? (unsigned char)0x38 : (unsigned char)0x01 };
		int wr = AthenaQupWrite(0x0c1b6000u, 0x34, r9, 3);
		if (aOn)
			{
			// Apply exact KEY2 pinctrl-lpi.c lpi_offset[] for ter_mi2s gpio4..7 (func4, drv8).
			TLinAddr lpi = A64_Io(0x15070000u);
			TUint32 lpiPre[4] = { 0, 0, 0, 0 }, clkT = 0, wsT = 0;
			if (lpi)
				{
				static const TUint32 KTerOff[4] = { 0x3000u, 0x3010u, 0x4000u, 0x4010u };
				for (TUint32 i = 0; i < 4; ++i)
					{
					volatile TUint32& ctl = *(volatile TUint32*)(lpi + KTerOff[i]);
					lpiPre[i] = ctl;
					ctl = (ctl & ~0x3ffu) | (4u << 2) | (3u << 6);
					}
				__asm__ __volatile__("dmb sy" ::: "memory");
				volatile TUint32& val4 = *(volatile TUint32*)(lpi + 0x3004u);
				volatile TUint32& val5 = *(volatile TUint32*)(lpi + 0x3014u);
				TUint32 p4 = val4 & 1u, p5 = val5 & 1u;
				for (TUint32 s = 0; s < 256; ++s)
					{
					TUint32 c4 = val4 & 1u, c5 = val5 & 1u;
					if (c4 != p4) { ++clkT; p4 = c4; }
					if (c5 != p5) { ++wsT; p5 = c5; }
					Kern::NanoWait(500);
					}
				}
			Kern::Printf("[audio] LPI ter_mi2s @3000/3010/4000/4010 pre=%03x/%03x/%03x/%03x clkT=%u wsT=%u",
				(unsigned)lpiPre[0], (unsigned)lpiPre[1], (unsigned)lpiPre[2], (unsigned)lpiPre[3],
				(unsigned)clkT, (unsigned)wsT);
			NKern::Sleep(Max(1, NKern::TimerTicks(15)));
			AthenaQupWriteRead(0x0c1b6000u, 0x34, &g0, 1, post0, 2);
			AthenaQupWriteRead(0x0c1b6000u, 0x34, &g4, 1, v4, 2);
			AthenaQupWriteRead(0x0c1b6000u, 0x34, &g6, 1, v6, 2);
			AthenaQupWriteRead(0x0c1b6000u, 0x34, &g9, 1, v9, 2);
			AthenaQupWriteRead(0x0c1b6000u, 0x34, &ga, 1, va, 2);
			}
		Kern::MutexSignal(*gAudioI2cLock);
		NKern::ThreadLeaveCS();
		if (aOn)
			Kern::Printf("[audio] TFA9892@34 ON wr=%d pre0=%02x%02x post0=%02x%02x r4=%02x%02x r6=%02x%02x r9=%02x%02x ra=%02x%02x",
				wr, pre0[0], pre0[1], post0[0], post0[1],
				v4[0], v4[1], v6[0], v6[1], v9[0], v9[1], va[0], va[1]);
		else
			Kern::Printf("[audio] TFA9892@34 OFF wr=%d (reg09=0x%02x%02x)", wr, r9[1], r9[2]);
		}

	static void TfaSetVolume(TInt aVol, TBool aMute)
		{
		if (!gAudioProbed)
			return;
		if (aVol < 0) aVol = 0;
		if (aVol > 10) aVol = 10;
		// TFA9892 AUDIO_CTR (0x06): bits [15:8] = VOL (0x00 = 0 dB max, ~0.5 dB/step down, 0xff = mute),
		// keep bits [7:0] = 0x0f intact.
		unsigned char volByte = (aMute || aVol == 0) ? 0xffu : (unsigned char)((10 - aVol) * 8);
		if (A64Mutex_Init(gAudioI2cLock, gAudioI2cInit, _L("AudioI2c"), KMutexOrdGeneral0) != KErrNone)
			return;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*gAudioI2cLock);
		unsigned char r6[3] = { 0x06, volByte, 0x0f };
		int wr = AthenaQupWrite(0x0c1b6000u, 0x34, r6, 3);
		Kern::MutexSignal(*gAudioI2cLock);
		NKern::ThreadLeaveCS();
		Kern::Printf("[audio] TFA9892@34 vol=%d mute=%d -> r6=%02x0f wr=%d", aVol, (int)aMute, (unsigned)volByte, wr);
		}

	static TInt Ak4376Write(unsigned char aReg, unsigned char aVal)
		{
		unsigned char buf[2] = { aReg, aVal };
		return AthenaQupWrite(0x0c1b6000u, 0x10, buf, 2);
		}

	static int Ak4376Read(unsigned char aReg)
		{
		unsigned char reg = aReg, val = 0;
		TInt r = AthenaQupWriteRead(0x0c1b6000u, 0x10, &reg, 1, &val, 1);
		return (r == KErrNone) ? (int)val : -1;
		}

	static void Ak4376SetPower(TBool aOn)
		{
		if (!gAudioProbed)
			return;
		if (A64Mutex_Init(gAudioI2cLock, gAudioI2cInit, _L("AudioI2c"), KMutexOrdGeneral0) != KErrNone)
			return;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*gAudioI2cLock);
		TInt errs = 0;
		if (aOn)
			{
			// Exact sequence from KEY2 sound/soc/codecs/akm/ak4376.c ak4376_hw_params_set(48kHz, 32fs=1.536MHz) + akm4376_set_hp(HP_ON)
			if (Ak4376Write(0x05, 0x0a)) ++errs;	// CLOCK_MODE_SELECT: FS=48kHz (0x0A), CM=0 (256fs)
			if (Ak4376Write(0x0f, 0x00)) ++errs;	// PLL_REF_CLK_DIVIDER1: PLD=1-1=0
			if (Ak4376Write(0x10, 0x00)) ++errs;	// PLL_REF_CLK_DIVIDER2
			if (Ak4376Write(0x11, 0x00)) ++errs;	// PLL_FB_CLK_DIVIDER1: PLM=80-1=79 (0x4F) -> 122.88 MHz
			if (Ak4376Write(0x12, 0x4f)) ++errs;	// PLL_FB_CLK_DIVIDER2
			if (Ak4376Write(0x13, 0x01)) ++errs;	// SRC_CLK_SOURCE: DIV=0, SRCCKS=1 (PLL)
			if (Ak4376Write(0x0e, 0x01)) ++errs;	// PLL_CLK_SOURCE_SELECT: PLS=1 (BICK)
			if (Ak4376Write(0x14, 0x09)) ++errs;	// DAC_CLK_DIVIDER: MDIV=10-1=9 -> 12.288 MHz (256fs)
			if (Ak4376Write(0x0a, 0x00)) ++errs;	// JITTER_CLEANER_SETTING3: SRC bypass
			if (Ak4376Write(0x0d, 0x73)) ++errs;	// HP_VOLUME_CONTROL
			if (Ak4376Write(0x07, 0x21)) ++errs;	// DAC_MONO_MIXING: stereo
			if (Ak4376Write(0x15, 0x21)) ++errs;	// AUDIO_IF_FORMAT: I2S 16-bit (>=32fs)
			if (Ak4376Write(0x00, 0x01)) ++errs;	// PMPLL=1
			if (Ak4376Write(0x01, 0x01)) ++errs;	// PMCP1=1
			NKern::Sleep(Max(1, NKern::TimerTicks(7)));
			if (Ak4376Write(0x01, 0x31)) ++errs;	// PMLDO1P/N=1
			NKern::Sleep(Max(1, NKern::TimerTicks(1)));
			if (Ak4376Write(0x02, 0x01)) ++errs;	// PMDA=1
			if (Ak4376Write(0x01, 0x33)) ++errs;	// PMCP2=1
			NKern::Sleep(Max(1, NKern::TimerTicks(5)));
			if (Ak4376Write(0x03, 0x53)) ++errs;	// HPL/HPR amp ON
			}
		else
			{
			// Exact sequence from akm4376_set_hp(HP_OFF)
			if (Ak4376Write(0x03, 0x00)) ++errs;
			if (Ak4376Write(0x01, 0x31)) ++errs;
			if (Ak4376Write(0x02, 0x00)) ++errs;
			if (Ak4376Write(0x01, 0x00)) ++errs;
			if (Ak4376Write(0x00, 0x00)) ++errs;
			}
		int r0 = Ak4376Read(0x00), r1 = Ak4376Read(0x01), r2 = Ak4376Read(0x02), r3 = Ak4376Read(0x03);
		int r5 = Ak4376Read(0x05), r12 = Ak4376Read(0x12), r13 = Ak4376Read(0x13), r15 = Ak4376Read(0x15);
		Kern::MutexSignal(*gAudioI2cLock);
		NKern::ThreadLeaveCS();
		Kern::Printf("[audio] AK4376@10 %s errs=%d rb=%02x/%02x/%02x/%02x clk=%02x/%02x/%02x if=%02x",
			aOn ? "ON" : "OFF", errs, r0, r1, r2, r3, r5, r12, r13, r15);
		}

	static void Ak4376SetVolume(TInt aVol, TBool aMute)
		{
		if (!gAudioProbed)
			return;
		if (aVol < 0) aVol = 0;
		if (aVol > 10) aVol = 10;
		// AK4376 0x0B/0x0C L/R output volume: 0x00..0x1F (0x00 = mute, 0x1F = max).
		unsigned char v = (aMute || aVol == 0) ? 0x00u : (unsigned char)((aVol * 0x1fu) / 10);
		if (A64Mutex_Init(gAudioI2cLock, gAudioI2cInit, _L("AudioI2c"), KMutexOrdGeneral0) != KErrNone)
			return;
		NKern::ThreadEnterCS();
		Kern::MutexWait(*gAudioI2cLock);
		Ak4376Write(0x0b, v);
		Ak4376Write(0x0c, v);
		Kern::MutexSignal(*gAudioI2cLock);
		NKern::ThreadLeaveCS();
		Kern::Printf("[audio] AK4376@10 vol=%d mute=%d -> 0x0b/0x0c=0x%02x", aVol, (int)aMute, (unsigned)v);
		}

	static TBool gHpOn = EFalse;
	static TBool gJackReady = EFalse;
	static TInt gJackStable = 0;
	static TInt gJackCand = -1;
	static TUint32 gJackTick = 0;
	static TInt gJackLastRaw = -1;

	static TInt AthenaJack_Poll()
		{
		const unsigned KSid = 3;
		if (!gJackReady)
			{
			int v46 = AthenaSpmi_ReadByte(KSid, 0xf046);
			int v4a = AthenaSpmi_ReadByte(KSid, 0xf04a);
			int v59pre = AthenaSpmi_ReadByte(KSid, 0xf159);
			if (v46 < 0 || v4a < 0)
				return 0;
			// Enable PM660L MBHC plug detector (same registers as bonito_variant/specific/a64_jack.cpp:369-394).
			if (!(v46 & 0x80))
				AthenaSpmi_WriteByte(KSid, 0xf046, (unsigned)(v46 | 0x80));
			AthenaSpmi_WriteByte(KSid, 0xf147, 0xb4);	// L detector, insertion, auto clamp, MBHC bias
			AthenaSpmi_WriteByte(KSid, 0xf150, 0xf9);	// HPHL and GND normally open
			AthenaSpmi_WriteByte(KSid, 0xf152, 0x98);	// 256 ms insertion / 16 ms button HW debounce
			AthenaSpmi_WriteByte(KSid, 0xf04a, (unsigned)(v4a | 0x08));	// MBHC clock enable
			int v51 = AthenaSpmi_ReadByte(KSid, 0xf151);
			if (v51 >= 0)
				AthenaSpmi_WriteByte(KSid, 0xf151, (unsigned)((v51 & ~0xf0) | 0x80));	// FSM on
			gJackReady = ETrue;
			gJackTick = NKern::TickCount();
			Kern::Printf("[audio] jack MBHC init: f046=%02x f04a=%02x f159pre=%02x f151=%02x",
				v46, v4a, v59pre >= 0 ? v59pre : 0xff, v51 >= 0 ? v51 : 0xff);
			return gJackStable;
			}
		TUint32 now = NKern::TickCount();
		if (gJackCand >= 0 && (now - gJackTick) < (TUint32)Max(1, NKern::TimerTicks(250)))
			return gJackStable;
		int elect = AthenaSpmi_ReadByte(KSid, 0xf159);
		if (elect < 0)
			return gJackStable;
		// SWCH_LEVEL_REMOVE (bit 4): 0 = headphones plugged in, 1 = removed (a64_jack.cpp:436)
		TInt raw = !(elect & 0x10) ? 1 : 0;
		if (elect != gJackLastRaw)
			{
			gJackLastRaw = elect;
			Kern::Printf("[audio] jack f159=0x%02x -> plugged=%d (stable=%d)", elect, raw, gJackStable);
			}
		if (gJackCand == raw && raw != gJackStable)
			{
			gJackStable = raw;
			Kern::Printf("[audio] jack stable=%d (f159=0x%02x)", gJackStable, elect);
			}
		gJackCand = raw;
		gJackTick = now;
		return gJackStable;
		}

	static TInt AudioControl(TUint32 aOp, TUint32 aArg)
		{
		++gAudioOps;
		if (aOp == 8)
			return AthenaJack_Poll();
		if (aOp == 9)
			{
			ProbeKey2Audio();
			gHpOn = (aArg != 0);
			if (gHpOn)
				{
				TfaSetPower(EFalse);
				Ak4376SetPower(ETrue);
				Ak4376SetVolume(gAudioVol, gAudioMute);
				}
			else
				{
				Ak4376SetPower(EFalse);
				}
			Kern::Printf("[audio] op=9 arg=%u (hp=%d vol=%d mute=%d)", (unsigned)aArg, (int)gHpOn, gAudioVol, (int)gAudioMute);
			return KErrNone;
			}
		if (aOp == 1)
			{
			ProbeKey2Audio();
			gAudioRoute = (TInt)aArg;
			if (gAudioRoute == 3)
				TfaSetPower(EFalse);	// audiod: both speaker amps off before op=9 headphone path
			else if (gAudioRoute == 2)
				{
				TfaSetPower(EFalse);
				Ak4376SetPower(ETrue);
				Ak4376SetVolume(gAudioVol, gAudioMute);
				}
			else
				{
				Ak4376SetPower(EFalse);
				TfaSetPower(ETrue);
				TfaSetVolume(gAudioVol, gAudioMute);
				}
			}
		else if (aOp == 2)
			{
			TfaSetPower(EFalse);
			Ak4376SetPower(EFalse);
			gHpOn = EFalse;
			}
		switch (aOp)
			{
		case 1: gAudioRun = ETrue; break;
		case 2: gAudioRun = EFalse; break;
		case 3:
			gAudioRoute = (TInt)aArg;
			if (gAudioRun)
				{
				if (gAudioRoute == 3)
					TfaSetPower(EFalse);
				else if (gAudioRoute == 2)
					{ TfaSetPower(EFalse); Ak4376SetPower(ETrue); Ak4376SetVolume(gAudioVol, gAudioMute); }
				else
					{ Ak4376SetPower(EFalse); TfaSetPower(ETrue); TfaSetVolume(gAudioVol, gAudioMute); }
				}
			break;
		case 4:
			gAudioVol = (TInt)aArg;
			if (gAudioRun)
				{ if (gHpOn || gAudioRoute == 2) Ak4376SetVolume(gAudioVol, gAudioMute); else TfaSetVolume(gAudioVol, gAudioMute); }
			break;
		case 5:
			gAudioMute = (aArg != 0);
			if (gAudioRun)
				{ if (gHpOn || gAudioRoute == 2) Ak4376SetVolume(gAudioVol, gAudioMute); else TfaSetVolume(gAudioVol, gAudioMute); }
			break;
		default: break;
			}
		if (gAudioOps <= 16 || (aOp >= 1 && aOp <= 5))
			Kern::Printf("[audio] op=%u arg=%u (run=%d route=%d vol=%d mute=%d)",
				(unsigned)aOp, (unsigned)aArg, (int)gAudioRun, gAudioRoute, gAudioVol, (int)gAudioMute);
		return KErrNone;
		}
	}

TInt A64Tel_Hal(TInt aFunction, TAny* a1, TAny* a2)
	{
	if (!Kern::CurrentThreadHasCapability(ECapabilityCommDD, __PLATSEC_DIAGNOSTIC_STRING("NeoSymbian modem")))
		return KErrPermissionDenied;
	switch (aFunction)
		{
	case 0x4e0d:					// ModemBoot (kernel owns MSS boot)
		return KErrNone;
	case 0x4e0e:					// ModemState
		{
		TUint32 s[4];
		WcnQrtr_GetState(s);
		kumemput32(a1, s, sizeof(s));
		return KErrNone;
		}
	case 0x4e0f:					// QrtrSend
	case 0x4e28:					// QrtrTrySend
		{
		TInt len = (TInt)(TLinAddr)a2;
		if (!a1 || len < 32 || len > 0x2000)
			return KErrArgument;
		NKern::ThreadEnterCS();
		TUint8* k = (TUint8*)Kern::Alloc(len);
		NKern::ThreadLeaveCS();
		if (!k)
			return KErrNoMemory;
		kumemget(k, a1, len);
		TInt r = WcnQrtr_RelaySend(k, len);
		NKern::ThreadEnterCS();
		Kern::Free(k);
		NKern::ThreadLeaveCS();
		return r;
		}
	case 0x4e10:					// QrtrRecv
		{
		TInt cap = (TInt)(TLinAddr)a2;
		if (!a1 || cap < 32)
			return KErrArgument;
		if (cap > 0x2000)
			cap = 0x2000;
		NKern::ThreadEnterCS();
		TUint8* k = (TUint8*)Kern::Alloc(cap);
		NKern::ThreadLeaveCS();
		if (!k)
			return KErrNoMemory;
		TInt n = WcnQrtr_RelayRecv(k, cap);
		if (n > 0)
			kumemput(a1, k, n);
		NKern::ThreadEnterCS();
		Kern::Free(k);
		NKern::ThreadLeaveCS();
		return n;
		}
	case 0x4e11:					// PartRead (kernel owns RMTFS from microSD /fw; no internal eMMC reads!)
		return KErrNone;
	case 0x4e12:					// RmtfsMem
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		if (io.iA == 0)
			{
			TUint32 phys = 0, sz = 0;
			WcnServices_GetRmtfsInfo(phys, sz);
			// HWHUB rejects phys == 0 (-6) during early boot before WcnServices_Init completes.
			// Kernel owns RMTFS on port 0x10 and filters HWHUB's duplicate server, so any non-zero
			// aligned address satisfies attach_radio while HWHUB waits in Phase::Wait for STATE=8.
			io.iB = phys ? phys : 0x85a00000u;
			io.iLen = sz ? sz : 0x200000u;
			io.iBuf = 0;
			kumemput32(a1, &io, sizeof(io));
			}
		return KErrNone;
		}
	case 0x4e14:					// AdspLoad (kernel owns ADSP PAS 1 boot)
		return KErrNone;
	case 0x4e15:					// AdspState
		{
		TUint32 s[4];
		WcnAdsp_GetState(s);
		kumemput32(a1, s, sizeof(s));
		return KErrNone;
		}
	case 0x4e16:					// ChanSend (1 = ADSP IPCRTR, 2 = apr_audio_svc)
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		if (!io.iBuf || io.iLen == 0 || io.iLen > 4096)
			return KErrArgument;
		NKern::ThreadEnterCS();
		TUint8* k = (TUint8*)Kern::Alloc(io.iLen);
		NKern::ThreadLeaveCS();
		if (!k)
			return KErrNoMemory;
		kumemget(k, (const TAny*)io.iBuf, io.iLen);
		TInt r = WcnAdsp_ChanSend((TInt)io.iA, k, (TInt)io.iLen);
		NKern::ThreadEnterCS();
		Kern::Free(k);
		NKern::ThreadLeaveCS();
		return r;
		}
	case 0x4e17:					// ChanRecv (1 = ADSP IPCRTR, 2 = apr_audio_svc)
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		if (!io.iBuf || io.iLen == 0)
			return KErrArgument;
		TUint32 cap = io.iLen > 4096 ? 4096 : io.iLen;
		NKern::ThreadEnterCS();
		TUint8* k = (TUint8*)Kern::Alloc(cap);
		NKern::ThreadLeaveCS();
		if (!k)
			return KErrNoMemory;
		TInt n = WcnAdsp_ChanRecv((TInt)io.iA, k, (TInt)cap);
		if (n > 0)
			kumemput((TAny*)io.iBuf, k, n);
		NKern::ThreadEnterCS();
		Kern::Free(k);
		NKern::ThreadLeaveCS();
		return n;
		}
	case 0x4e18:					// Audio (T3c: state tracking for KEY2 tasha + tfa98xx@34)
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		return AudioControl(io.iA, io.iB);
		}
	case 0x4e26:					// AudioMem (T3c: 256 KiB DMA buffer for AUDIOD.EXE)
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		TInt r = AudioMem(io);
		if (r == KErrNone)
			kumemput32(a1, &io, sizeof(io));
		return r;
		}
	case 0x4e24:					// RprocStop
		return KErrNotSupported;
	case 0x4e25:					// RprocState (idle)
		{
		TUint32 s[4] = { 0, 0, 0, 0 };
		kumemput32(a1, s, sizeof(s));
		return KErrNone;
		}
	case 0x4e1b:					// FwRead
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		return FwRead(io, a2);
		}
	case 0x4e1c:					// WlanMsa
		{
		SIo io;
		kumemget32(&io, a1, sizeof(io));
		return WlanMsa(io);
		}
	case 0x4e1d:					// WlanStart -> the W2 data path (already up from W1; KErrInUse while it runs)
		return Wcn3990_Start();
	case 0x4e23:					// Prng
		return Prng(a1);
		}
	return KErrNotSupported;
	}

void AthenaAudio_ProbeOnce() { ProbeKey2Audio(); }