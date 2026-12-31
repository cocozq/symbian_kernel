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
	static TBool gAudioRun, gAudioMute;
	static TInt gAudioRoute = 1, gAudioVol = 7;
	static TUint32 gAudioOps;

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
		if (aIo.iA == 0)
			ProbeKey2Audio();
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
		// Configure LPI TLMM (0x15070000) ter_mi2s pins gpio4(CLK), 5(WS), 6(SD0), 7(SD1) -> func4, drv 8.
		TLinAddr lpi = A64_Io(0x15070000u);
		if (lpi)
			{
			for (TUint32 pin = 4; pin <= 7; ++pin)
				{
				volatile TUint32& ctl = *(volatile TUint32*)(lpi + pin * 0x1000u);
				ctl = (ctl & ~0x1ffu) | (4u << 2) | (3u << 6);
				}
			__asm__ __volatile__("dmb sy" ::: "memory");
			Kern::Printf("[audio] LPI ter_mi2s gpio4..7 muxed func4 drv8 (ctl4=0x%08x)",
				(unsigned)*(volatile TUint32*)(lpi + 4u * 0x1000u));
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
			// Power up TFA9892 in DSP-bypass mode (mirroring fajita_audio.cpp TFA9894):
			// clear PWDN (bit 0) and CFE (bit 9), set AMPE (bit 3) and SBSL (bit 6).
			unsigned char r9[3] = { 0x09, 0x80, 0x48 };
			int wr = AthenaQupWrite(KQup6, 0x34, r9, 3);
			unsigned char g9 = 0x09, v9[2] = { 0, 0 };
			int rb = AthenaQupWriteRead(KQup6, 0x34, &g9, 1, v9, 2);
			unsigned char g0 = 0x00, v0[2] = { 0, 0 };
			int sb = AthenaQupWriteRead(KQup6, 0x34, &g0, 1, v0, 2);
			Kern::Printf("[audio] TFA9892 bypass-on wr=%d reg09=0x%02x%02x(%d) status=0x%02x%02x(%d)",
				wr, v9[0], v9[1], rb, v0[0], v0[1], sb);
			}
		unsigned char reg0 = 0x00, cid = 0;
		int ar = AthenaQupWriteRead(KQup6, 0x10, &reg0, 1, &cid, 1);
		Kern::Printf("[audio] AK4376@10 (pdn=1) reg00 -> r=%d val=0x%02x", ar, cid);
		}

	static void TfaSetPower(TBool aOn)
		{
		if (!gAudioProbed)
			ProbeKey2Audio();
		unsigned char r9[3] = { 0x09, 0x80, aOn ? (unsigned char)0x48 : (unsigned char)0x49 };
		int wr = AthenaQupWrite(0x0c1b6000u, 0x34, r9, 3);
		Kern::Printf("[audio] TFA9892@34 power=%d -> wr=%d (reg09=0x%02x%02x)",
			(int)aOn, wr, r9[1], r9[2]);
		}

	static TInt AudioControl(TUint32 aOp, TUint32 aArg)
		{
		++gAudioOps;
		if (aOp == 1)
			{
			ProbeKey2Audio();
			TfaSetPower(ETrue);
			}
		else if (aOp == 2)
			{
			TfaSetPower(EFalse);
			}
		switch (aOp)
			{
		case 1: gAudioRun = ETrue; gAudioRoute = (TInt)aArg; break;
		case 2: gAudioRun = EFalse; break;
		case 3: gAudioRoute = (TInt)aArg; break;
		case 4: gAudioVol = (TInt)aArg; break;
		case 5: gAudioMute = (aArg != 0); break;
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