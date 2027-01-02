// SPDX-License-Identifier: Apache-2.0
// athena_wcn_bringup.cpp -- R18: MSS PIL self-auth boot + modem GLINK (IPCRTR) + minimal QRTR router.
// W0 milestone: bring the modem subsystem up with OEM KEY2 self-auth PIL sequence, bring up GLINK on the
// modem SMEM edge (items 478/479/480, APCS kick bit 15), open IPCRTR, speak QRTR HELLO / announce / RESUME_TX /
// NEW_LOOKUP, and log the modem's NEW_SERVER announcements (especially WLFW service 69).
// Hard rules preserved:
//   - Never touch internal eMMC or write microSD (firmware read-only via WcnFw_*).
//   - Never read/alloc/write SMEM item 134 (KEY2 SMEM_ID_VENDOR0 IMEI record).
//   - No SPMI writes; all RPM votes go through the RPM GLINK KVP channel in athena_rpm.cpp.
//   - No SPI/SGI/CE IRQs; GLINK uses 1 ms timer + DFC polling. QRTR packets go out via Glink_TrySend from our
//     supervisor thread ONLY (never from the GLINK DFC RX callback, which only enqueues into RAM rings).

#include <kernel/kern_priv.h>
#include "board.h"
#include "../../sdm670_assp/qcom_smem.h"
#include "../../sdm670_assp/qcom_smp2p.h"
#include "../../sdm670_assp/qcom_scm.h"
#include "athena_glink.h"
#include "athena_wcn_services.h"

TInt AthenaMss_BootModem();
void AthenaMss_ReserveMdt();
void AthenaIpa_HwInit();
TBool Ipa_IsDataReady();
extern TBool gDiagPostStartNet;
void AthenaAudio_ProbeOnce();
TInt AthenaRpm_MssReleaseProxy();
TBool AthenaSd_IsReady();
TInt AthenaSd_Set25MHz();
TInt WcnFw_Mount();
TInt WcnFw_Find(const char* aName, TUint64& aSize);
TInt WcnFw_ReadAt(TUint32 aIdx, TUint64 aOffset, TUint32 aLen, TUint8* aBuf);

namespace
	{
	struct TFixture
		{
		const char* iName;
		TUint64 iSize;
		TUint32 iFnv0;
		TUint32 iFnv510;
		TUint32 iFnv4090;
		};

	const TFixture KFixtures[] =
		{
		{ "mba.mbn",       242352,  0x3c340534u, 0x69691905u, 0x65bf10feu },
		{ "modem.mdt",       8412, 0x3c340534u, 0x396fd579u, 0xde641f7bu },
		{ "wlanmdsp.mbn", 3859580, 0x3c340534u, 0x69691905u, 0x65bf10feu },
		{ "bdwlan.bin",     19152, 0x6d1be1aau, 0x69691905u, 0x69691905u },
		};
	TUint8 gProbe[16] __attribute__((aligned(16)));
	TUint32 gTrapEsr, gTrapFar, gTrapElr;

	void Dmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	TUint32 Fnv16(const TUint8* aData)
		{
		TUint32 h = 0x811c9dc5u;
		for (TInt i = 0; i < 16; ++i)
			{
			h ^= aData[i];
			h *= 16777619u;
			}
		return h;
		}

	TUint32 ReadLe32(const TUint8* aData)
		{
		return (TUint32)aData[0] | ((TUint32)aData[1] << 8) |
			((TUint32)aData[2] << 16) | ((TUint32)aData[3] << 24);
		}

	void WriteLe32(TUint8* aData, TUint32 aVal)
		{
		aData[0] = (TUint8)aVal;
		aData[1] = (TUint8)(aVal >> 8);
		aData[2] = (TUint8)(aVal >> 16);
		aData[3] = (TUint8)(aVal >> 24);
		}

	TInt CheckFixture(const TFixture& aFixture)
		{
		TUint64 size = 0;
		TInt idx = WcnFw_Find(aFixture.iName, size);
		if (idx < 0)
			{
			Kern::Printf("[wcn] fw find %s err=%d", aFixture.iName, idx);
			return idx;
			}
		if (size != aFixture.iSize)
			{
			Kern::Printf("[wcn] fw size %s got=%u expected=%u", aFixture.iName,
				(unsigned)size, (unsigned)aFixture.iSize);
			return KErrCorrupt;
			}

		const TUint64 offsets[3] = { 0, 510, 4090 };
		const TUint32 expected[3] = { aFixture.iFnv0, aFixture.iFnv510, aFixture.iFnv4090 };
		for (TInt i = 0; i < 3; ++i)
			{
			TInt r = WcnFw_ReadAt((TUint32)idx, offsets[i], sizeof(gProbe), gProbe);
			if (r != KErrNone)
				{
				Kern::Printf("[wcn] fw read %s off=%u err=%d", aFixture.iName, (unsigned)offsets[i], r);
				return r;
				}
			if (Fnv16(gProbe) != expected[i])
				{
				Kern::Printf("[wcn] fw mismatch %s off=%u", aFixture.iName, (unsigned)offsets[i]);
				return KErrCorrupt;
				}
			}
		Kern::Printf("[wcn] fw file %s size=%u windows=3 PASS", aFixture.iName, (unsigned)size);
		return KErrNone;
		}

	// ---- Minimal QRTR router (wire format and behaviour mirror reference/neohw/crates/qrtr + hub) ----
	enum
		{
		KQrtrNode = 1, KQrtrModemNode = 0,
		KQrtrTypeData = 1, KQrtrTypeHello = 2, KQrtrTypeBye = 3, KQrtrTypeNewServer = 4,
		KQrtrTypeDelServer = 5, KQrtrTypeDelClient = 6, KQrtrTypeResumeTx = 7, KQrtrTypeNewLookup = 10
		};
	const TUint32 KQrtrPortCtrl = 0xfffffffeu, KQrtrNodeBcast = 0xffffffffu;

	struct SService { TUint32 iService, iVersion, iInstance, iPort; };
	// RMTFS (14, v1, i0, port 0x10), Locator (64, v1, i1, port 0x11), TFTP (4096, v1, i0, port 0x12),
	// MEMSHARE/DHMS (52/0x34, v1, i1, port 0x13) on linux,cma 0xf7400000,
	// DIAG (4097/0x1001, raw instance 0/2/4 in LOW byte per diagfwd_socket.c: MODEM_CNTL=0, MODEM_DATA=2, MODEM_DCI=4),
	// IPA (49/0x31, v1, i1, port 0x17) for IPA v2.6L QMI handshake (T4a).
	const SService KServices[] =
		{
		{ 14,   1, 0, 0x10 },
		{ 64,   1, 1, 0x11 },
		{ 4096, 1, 0, 0x12 },
		{ 52,   1, 1, 0x13 },
		{ 4097, 0, 0, 0x14 },
		{ 4097, 2, 0, 0x15 },
		{ 4097, 4, 0, 0x16 },
		{ 49,   1, 1, 0x17 },
		};
	const TInt KNumServices = sizeof(KServices) / sizeof(KServices[0]);

	// GLINK allows a message up to 0x2000 (8192 B) in a single (possibly multi-chunk) intent. Locator/RMTFS/WLFW
	// replies are small, but modem TFTP WRQ DATA blocks can be ~7.7 KB, so RX slots and TX packets carry 8 KB.
	const TInt KRxSlots = 32, KRxMaxBytes = 8192;
	const TInt KTxSlots = 64, KTxMaxBytes = 8256;
	const TInt KMaxQrtrWire = 8192;						// Glink_Send / Glink_TrySend hard cap (0x2000)

	TUint8 gRxRing[KRxSlots][KRxMaxBytes];
	TUint16 gRxSize[KRxSlots];
	volatile TInt gRxHead = 0, gRxTail = 0;
	TUint32 gRxDropped = 0;

	TUint8 gTxRing[KTxSlots][KTxMaxBytes];
	TUint16 gTxSize[KTxSlots];
	TUint32 gTxHead = 0, gTxTail = 0;					// guarded by gQrtrLock (shared with HWHUB relay)
	TUint32 gTxOkCount = 0, gTxDropCount = 0;
	NFastMutex gQrtrLock;

	// ---- T2 HWHUB.EXE / MODEMD.EXE QRTR relay ----
	// HWHUB owns ports 0x20..0x25 (DMS/UIM/NAS/VOICE/SSCTL) and 0x27..0x2f (WMS/SLIM/WDS/WDA/DPM).
	// Kernel retains 0x10..0x16 (RMTFS/Locator/TFTP/memshare/DIAG), 0x26 (WLFW), 0x30..0x3f (T1g/WLFW2), 0x100+.
	const TInt KHubRxSlots = 32;
	const TInt KMaxCachedSrvs = 48;
	TUint8 gHubRxRing[KHubRxSlots][KRxMaxBytes];
	TUint16 gHubRxSize[KHubRxSlots];
	volatile TInt gHubRxHead = 0, gHubRxTail = 0;
	TUint32 gHubRxDrop = 0;
	NFastMutex gHubLock;
	struct SCachedSrv { TBool iValid; TUint32 iService, iIw, iNode, iPort; };
	SCachedSrv gCachedSrvs[KMaxCachedSrvs];
	volatile TUint32 gHubSlaveBits = 0;

	inline TBool IsHubClientPort(TUint32 aPort)
		{
		// T2: DMS(0x20), UIM(0x21), NAS(0x22), VOICE(0x23), SSCTL(0x25), WMS(0x27), IMSA(0x2e), IMSS(0x2f).
		// Leave WLFW(0x26) to the kernel and 0x28 for GNSSD LOC. Allow WDS/WDA/DPM(0x2a..0x2d) only once IPA v2.6L BAM data path is up.
		if ((aPort >= 0x20 && aPort <= 0x25) || aPort == 0x27 || aPort == 0x2e || aPort == 0x2f)
			return ETrue;
		return Ipa_IsDataReady() && aPort >= 0x2a && aPort <= 0x2d;
		}

	void HubPushPkt(const TUint8* aPkt, TInt aLen)
		{
		if (!aPkt || aLen < 32 || aLen > KRxMaxBytes)
			return;
		NKern::FMWait(&gHubLock);
		TInt next = (gHubRxHead + 1) % KHubRxSlots;
		if (next == gHubRxTail)
			{
			++gHubRxDrop;
			NKern::FMSignal(&gHubLock);
			return;
			}
		memcpy(gHubRxRing[gHubRxHead], aPkt, aLen);
		gHubRxSize[gHubRxHead] = (TUint16)aLen;
		Dmb();
		gHubRxHead = next;
		NKern::FMSignal(&gHubLock);
		}

	void HubPushCtrl(TUint32 aTy, TUint32 aSrcNode, TUint32 aSrcPort, TUint32 aDstNode, TUint32 aDstPort,
		TUint32 w0, TUint32 w1, TUint32 w2, TUint32 w3)
		{
		TUint8 pkt[52];
		TUint32 hdr[8] = { 1, aTy, aSrcNode, aSrcPort, 0, 20, aDstNode, aDstPort };
		TUint32 body[5] = { aTy, w0, w1, w2, w3 };
		for (TInt i = 0; i < 8; ++i) WriteLe32(pkt + i * 4, hdr[i]);
		for (TInt i = 0; i < 5; ++i) WriteLe32(pkt + 32 + i * 4, body[i]);
		HubPushPkt(pkt, sizeof(pkt));
		}

	void HubCacheSrv(TBool aAdded, TUint32 aService, TUint32 aIw, TUint32 aNode, TUint32 aPort)
		{
		NKern::FMWait(&gHubLock);
		for (TInt i = 0; i < KMaxCachedSrvs; ++i)
			{
			if (gCachedSrvs[i].iValid && gCachedSrvs[i].iService == aService &&
				gCachedSrvs[i].iNode == aNode && gCachedSrvs[i].iPort == aPort)
				{
				if (!aAdded) gCachedSrvs[i].iValid = EFalse;
				else gCachedSrvs[i].iIw = aIw;
				NKern::FMSignal(&gHubLock);
				return;
				}
			}
		if (aAdded)
			{
			for (TInt i = 0; i < KMaxCachedSrvs; ++i)
				{
				if (!gCachedSrvs[i].iValid)
					{
					gCachedSrvs[i].iValid = ETrue;
					gCachedSrvs[i].iService = aService;
					gCachedSrvs[i].iIw = aIw;
					gCachedSrvs[i].iNode = aNode;
					gCachedSrvs[i].iPort = aPort;
					break;
					}
				}
			}
		NKern::FMSignal(&gHubLock);
		}

	volatile TInt gQrtrChan = 0;						// channel id (edge<<8 | lcid) once Glink_Open returns > 0
	volatile TInt gData5CntlChan = 0;
	volatile TBool gData5SyncNeeded = EFalse;
	volatile TBool gData5DtrNeeded = EFalse;

	void Data5CntlRx(TAny*, const TUint8* aData, TInt aLen)
		{
		static const char KHex[] = "0123456789abcdef";
		Kern::Printf("[data5-cntl] RX len=%d", aLen);
		if (aData && aLen > 0)
			{
			TInt show = Min(aLen, 64);
			for (TInt o = 0; o < show; o += 16)
				{
				char h[64];
				TInt p = 0;
				TInt n = Min(show - o, 16);
				for (TInt i = 0; i < n; ++i)
					{
					TUint8 b = aData[o + i];
					h[p++] = KHex[b >> 4];
					h[p++] = KHex[b & 0xf];
					h[p++] = ' ';
					}
				h[p] = 0;
				Kern::Printf("[data5-cntl]   +%02d: %s", o, h);
				}
			if (aLen >= 12 && aData[0] == 1 && aData[4] == 0 && aData[6] == 2 && aData[8] == 0x27 && aData[9] == 0x00)
				gData5SyncNeeded = ETrue;
			else if (aLen >= 12 && aData[0] == 1 && aData[4] == 0 && aData[6] == 1 && aData[8] == 0x27 && aData[9] == 0x00)
				gData5DtrNeeded = ETrue;
			}
		}

	void QrtrRx(TAny*, const TUint8* aData, TInt aLen)
		{
		// Runs on the GLINK poll DFC context: never send, sleep or allocate here. Just enqueue for our thread.
		if (!aData || aLen <= 0 || aLen > KRxMaxBytes)
			{
			++gRxDropped;
			return;
			}
		NKern::FMWait(&gQrtrLock);
		TInt next = (gRxHead + 1) % KRxSlots;
		if (next == gRxTail)
			{
			++gRxDropped;
			NKern::FMSignal(&gQrtrLock);
			return;
			}
		memcpy(gRxRing[gRxHead], aData, aLen);
		gRxSize[gRxHead] = (TUint16)aLen;
		gRxHead = next;
		NKern::FMSignal(&gQrtrLock);
		}

	inline TUint32 QrtrMonoMs()
		{
		return (TUint32)((TUint64)NKern::TickCount() * 1000ull / (TUint32)NKern::TimerTicks(1000));
		}

	void DumpPacketWords(const TUint8* aData, TInt aLen);

	// Read-only crash / SMP2P monitor (never writes SMEM or kicks modem):
	//   - modem inbound SMP2P SMEM item 428 (DTB /soc/qcom,smp2p-modem qcom,smem = <0x1b3, 0x1ac>, remote-pid = 1):
	//     entry "wlan" u32 has bit0 = force-fatal-error, bit1 = early-crash-ind (icnss DTB interrupts 0 and 1).
	//   - SMEM global item 421 = SMEM_SSR_REASON_MSS0 crash reason string (read by qcom_mss.cpp).
	void SmemCrashPoll()
		{
		static TUint32 lastVals[16];
		static char lastNames[16][17];
		static TUint32 lastSsrHash = 0;
		static TBool firstDone = EFalse;

		TUint32 len = 0;
		const TUint8* p = (const TUint8*)Smem_Get(KSmemHostModem, 435, &len);	// inbound from modem (KEY2 DTB qcom,smem=<435,428>)
		if (!p || len < 40 || ReadLe32(p) != 0x504d5324u)
			{
			TUint32 glen = 0;
			const TUint8* gp = (const TUint8*)Smem_Get(KSmemHostGlobal, 435, &glen);
			if (gp && glen >= 40 && ReadLe32(gp) == 0x504d5324u)
				{ p = gp; len = glen; }
			else
				{
				static TBool logged435Miss = EFalse;
				if (!logged435Miss)
					{
					logged435Miss = ETrue;
					Kern::Printf("[smp2p] item 435 not found under modem/global (p=%d len=%u)", p ? 1 : 0, (unsigned)len);
					}
				}
			}
		if (p && len >= 40 && ReadLe32(p) == 0x504d5324u)
			{
			TUint32 valid = (TUint32)p[14] | ((TUint32)p[15] << 8);
			if (valid > 16) valid = 16;
			if (20 + valid * 20 <= len)
				{
				for (TUint32 i = 0; i < valid; ++i)
					{
					const TUint8* ent = p + 20 + i * 20;
					char nm[17];
					for (TInt k = 0; k < 16; ++k)
						nm[k] = (ent[k] >= 32 && ent[k] < 127) ? (char)ent[k] : 0;
					nm[16] = 0;
					TUint32 val = ReadLe32(ent + 16);
					TBool nameDiff = EFalse;
					for (TInt k = 0; k < 17; ++k)
						if (nm[k] != lastNames[i][k]) { nameDiff = ETrue; break; }
					if (!firstDone || nameDiff || val != lastVals[i])
						{
						for (TInt k = 0; k < 17; ++k) lastNames[i][k] = nm[k];
						lastVals[i] = val;
						Kern::Printf("[smp2p] in435 entry[%u] \"%s\" val=0x%x (bit0_fatal=%u bit1_ready=%u bit2_handover=%u)",
							(unsigned)i, nm[0] ? nm : "?", val, val & 1, (val >> 1) & 1, (val >> 2) & 1);
						}
					}
				firstDone = ETrue;
				}
			}

		TUint32 slen = 0;
		const TUint8* ssr = (const TUint8*)Smem_Get(KSmemHostGlobal, 421, &slen);
		if (ssr && slen > 0)
			{
			TUint32 h = 2166136261u, nz = 0;
			TUint32 cap = Min(slen, (TUint32)192);
			for (TUint32 i = 0; i < cap; ++i)
				{
				if (ssr[i]) ++nz;
				h ^= ssr[i]; h *= 16777619u;
				}
			if (nz && h != lastSsrHash)
				{
				lastSsrHash = h;
				char sb1[91], sb2[93];
				for (TInt i = 0; i < 90; ++i)
					{
					TUint8 c = (i < (TInt)slen) ? ssr[i] : 0;
					sb1[i] = (c >= 32 && c < 127) ? (char)c : 0;
					if (!sb1[i]) { for (TInt j = i + 1; j < 90; ++j) sb1[j] = 0; break; }
					}
				sb1[90] = 0;
				for (TInt i = 0; i < 91; ++i)
					{
					TUint32 idx = (TUint32)(90 + i);
					TUint8 c = (idx < slen) ? ssr[idx] : 0;
					sb2[i] = (c >= 32 && c < 127) ? (char)c : 0;
					if (!sb2[i]) { for (TInt j = i + 1; j < 91; ++j) sb2[j] = 0; break; }
					}
				sb2[91] = 0; sb2[92] = 0;
				Kern::Printf("[ssr] SMEM_SSR_REASON_MSS0 (item 421) non-empty [0..90): \"%s\"", sb1[0] ? sb1 : "(binary)");
				if (sb2[0])
					Kern::Printf("[ssr] SMEM_SSR_REASON_MSS0 cont [90..181): \"%s\"", sb2);
				// Non-printable bytes (e.g. '\n' after "copy_engine.c:") cut the strings above; also dump
				// a '.'-substituted continuous ASCII view and raw hex for [0..min(slen,192)) (read-only).
				for (TInt part = 0; part < 2; ++part)
					{
					char asc[97];
					for (TInt i = 0; i < 96; ++i)
						{
						TUint32 idx = (TUint32)(part * 96 + i);
						TUint8 c = (idx < slen) ? ssr[idx] : 0;
						asc[i] = (c >= 32 && c < 127) ? (char)c : '.';
						}
					asc[96] = 0;
					Kern::Printf("[ssr] 421asc[%d..%d): %s", part * 96, part * 96 + 96, asc);
					}
				const char hexd[] = "0123456789abcdef";
				for (TInt row = 0; row < 6; ++row)
					{
					TUint32 base = (TUint32)(row * 32);
					char hl[104];
					hl[0] = hexd[(base >> 4) & 0xf]; hl[1] = hexd[base & 0xf]; hl[2] = ':'; hl[3] = ' ';
					for (TInt j = 0; j < 32; ++j)
						{
						TUint32 idx = base + (TUint32)j;
						TUint8 c = (idx < slen) ? ssr[idx] : 0;
						hl[4 + j * 3] = hexd[c >> 4];
						hl[5 + j * 3] = hexd[c & 0xf];
						hl[6 + j * 3] = ' ';
						}
					hl[4 + 32 * 3] = 0;
					Kern::Printf("[ssr] 421hex %s", hl);
					}
				}
			}
		}

	// General reliable QRTR v1 enqueue (TWcnQrtrSendFn). Thread-safe via gQrtrLock (shared with HWHUB relay).
	// Writes straight into the ring slot (no large stack frame); padded to 4-byte multiples like neohw wire::encode.
	void QrtrSendRaw(TUint32 aTy, TUint32 aSrcPort, TUint32 aDstNode, TUint32 aDstPort,
		const TUint8* aData, TInt aSize)
		{
		if (aSize < 0 || (aSize > 0 && !aData))
			return;
		TInt total = (32 + aSize + 3) & ~3;
		if (total > KMaxQrtrWire || total > KTxMaxBytes)
			{
			++gTxDropCount;
			Kern::Printf("[qrtr] oversized TX packet dropped: size=%d total=%d", aSize, total);
			return;
			}
		NKern::FMWait(&gQrtrLock);
		TInt next = (gTxHead + 1) % KTxSlots;
		if (next == gTxTail)
			{
			++gTxDropCount;
			NKern::FMSignal(&gQrtrLock);
			Kern::Printf("[qrtr] TX queue full: type %u dropped", (unsigned)aTy);
			return;
			}
		TUint8* pkt = gTxRing[gTxHead];
		TUint32 confirm = 0;
		TUint32 words[8] = { 1, aTy, KQrtrNode, aSrcPort, confirm, (TUint32)aSize, aDstNode, aDstPort };
		for (TInt i = 0; i < 8; ++i)
			WriteLe32(pkt + i * 4, words[i]);
		if (aSize > 0)
			memcpy(pkt + 32, aData, aSize);
		for (TInt pad = 32 + aSize; pad < total; ++pad)
			pkt[pad] = 0;
		gTxSize[gTxHead] = (TUint16)total;
		Dmb();
		gTxHead = next;
		NKern::FMSignal(&gQrtrLock);
		if (aSrcPort < 0x20 || aSrcPort >= 0x30)
			{
			Kern::Printf("[qrtr] t=%ums TXQ ty=%u src=%u:%u dst=%u:%u size=%u wire=%d",
				(unsigned)QrtrMonoMs(), (unsigned)aTy, (unsigned)KQrtrNode, (unsigned)aSrcPort, (unsigned)aDstNode,
				(unsigned)aDstPort, (unsigned)aSize, (unsigned)total);
			if (aTy == KQrtrTypeData && aSize > 0 && aSize <= 64)
				DumpPacketWords(pkt + 32, aSize);
			}
		}

	// One non-blocking QRTR v1 send straight to GLINK (TWcnQrtrTryFn) for TFTP window pumping.
	TUint8 gTryBuf[KMaxQrtrWire] __attribute__((aligned(4)));
	TUint32 gTryOkCount = 0, gTryFailCount = 0;

	TInt QrtrTryDirect(TUint32 aTy, TUint32 aSrcPort, TUint32 aDstNode, TUint32 aDstPort,
		const TUint8* aData, TInt aSize)
		{
		TInt ch = gQrtrChan;
		if (ch <= 0 || aSize < 0 || (aSize > 0 && !aData))
			return KErrNotReady;
		TInt total = (32 + aSize + 3) & ~3;
		if (total > KMaxQrtrWire)
			return KErrOverflow;
		TUint32 confirm = 0;	// R19i: align with neohw / Linux below-watermark
		TUint32 words[8] = { 1, aTy, KQrtrNode, aSrcPort, confirm, (TUint32)aSize, aDstNode, aDstPort };
		for (TInt i = 0; i < 8; ++i)
			WriteLe32(gTryBuf + i * 4, words[i]);
		if (aSize > 0)
			memcpy(gTryBuf + 32, aData, aSize);
		for (TInt pad = 32 + aSize; pad < total; ++pad)
			gTryBuf[pad] = 0;
		TInt r = Glink_TrySend(ch, gTryBuf, total);
		if (r == KErrNone) ++gTryOkCount; else ++gTryFailCount;
		return r;
		}

	void QrtrEnqueue(TUint32 aTy, TUint32 aSrcPort, TUint32 aDstNode, TUint32 aDstPort,
		const TUint32* aWords, TInt aNWords)
		{
		if (aNWords < 0 || aNWords > 5)
			return;
		QrtrSendRaw(aTy, aSrcPort, aDstNode, aDstPort, (const TUint8*)aWords, aNWords * 4);
		}

	void QrtrCtrl(TUint32 aTy, TUint32 aDstNode, TUint32 aDstPort, TUint32 w0, TUint32 w1, TUint32 w2, TUint32 w3)
		{
		// union rr_control_msg: { uint32 cmd; union { hello{checksum,versions,capability,reserved}, srv{service,instance,node_id,port_id} } }
		TUint32 w[5] = { aTy, w0, w1, w2, w3 };
		QrtrEnqueue(aTy, KQrtrPortCtrl, aDstNode, aDstPort, w, 5);
		}

	void QrtrAnnounceTo(TUint32 aDstNode, TUint32 aDstPort)
		{
		for (TInt i = 0; i < KNumServices; ++i)
			{
			TUint32 iw = (KServices[i].iInstance << 8) | KServices[i].iVersion;
			QrtrCtrl(KQrtrTypeNewServer, aDstNode, aDstPort, KServices[i].iService, iw, KQrtrNode, KServices[i].iPort);
			}
		}

	void QrtrFlushTx()
		{
		if (gData5SyncNeeded && gData5CntlChan > 0)
			{
			static TUint8 sSyncTxn = 0;
			TUint8 txn = ++sSyncTxn;
			if (txn == 0) txn = ++sSyncTxn;
			TUint8 syncReq[12] = { 0x01, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, txn, 0x27, 0x00, 0x00, 0x00 };
			TInt sr = Glink_TrySend(gData5CntlChan, syncReq, sizeof(syncReq));
			Kern::Printf("[data5-cntl] TX QMI_CTL_SYNC_REQ (0x27) txn=%u -> r=%d", (unsigned)txn, sr);
			if (sr == KErrNone)
				gData5SyncNeeded = EFalse;
			}
		if (gData5DtrNeeded && gData5CntlChan > 0)
			{
			gData5DtrNeeded = EFalse;
			TInt dr = Glink_SetSignals(gData5CntlChan, 0xc0000000u);	// SMD_DTR_SIG (bit31) | RTS/CTS (bit30)
			Kern::Printf("[data5-cntl] TX ESignals DTR|RTS (0xc0000000) -> r=%d", dr);
			}
		TUint32 now = NKern::TickCount();
		TUint32 stuckSince = 0;
		for (;;)
			{
			TInt ch = gQrtrChan;
			if (ch <= 0)
				return;
			static TUint8 sTxLocal[KTxMaxBytes];
			TInt sz = 0;
			NKern::FMWait(&gQrtrLock);
			if (gTxTail == gTxHead)
				{
				NKern::FMSignal(&gQrtrLock);
				return;
				}
			sz = gTxSize[gTxTail];
			memcpy(sTxLocal, gTxRing[gTxTail], sz);
			NKern::FMSignal(&gQrtrLock);
			TInt r = Glink_TrySend(ch, sTxLocal, sz);
			if (r == KErrNone)
				{
				NKern::FMWait(&gQrtrLock);
				gTxTail = (gTxTail + 1) % KTxSlots;
				++gTxOkCount;
				NKern::FMSignal(&gQrtrLock);
				stuckSince = 0;
				continue;
				}
			if (!stuckSince)
				stuckSince = now;
			else if ((TUint32)(now - stuckSince) > (TUint32)NKern::TimerTicks(20000))
				{
				Kern::Printf("[qrtr] TX head stuck 20s (err=%d), dropping type=%u (drops so far=%u)",
					r, (unsigned)ReadLe32(sTxLocal + 4), (unsigned)gTxDropCount);
				NKern::FMWait(&gQrtrLock);
				gTxTail = (gTxTail + 1) % KTxSlots;
				++gTxDropCount;
				NKern::FMSignal(&gQrtrLock);
				stuckSince = now;
				}
			return;
			}
		}

	void DumpPacketWords(const TUint8* aData, TInt aLen)
		{
		// Sequential hex dump: LE u32 printing hides the tail byte of non-multiple-of-4 packets.
		static const char kHex[] = "0123456789abcdef";
		char line[32 * 3 + 1];
		for (TInt row = 0; row < 2; ++row)
			{
			TInt start = row * 32;
			if (start >= aLen) break;
			TInt end = Min(aLen, start + 32);
			TInt p = 0;
			for (TInt i = start; i < end; ++i)
				{
				line[p++] = kHex[aData[i] >> 4];
				line[p++] = kHex[aData[i] & 0xf];
				line[p++] = ' ';
				}
			line[p] = 0;
			if (row == 0 && aLen >= 32)
				Kern::Printf("[qrtr] data hex (%dB) ty=%u src=%u:%u dst=%u:%u sz=%u: %s",
					aLen, ReadLe32(aData + 4), ReadLe32(aData + 8), ReadLe32(aData + 12),
					ReadLe32(aData + 24), ReadLe32(aData + 28), ReadLe32(aData + 20), line);
			else
				Kern::Printf("[qrtr] data hex2 (%dB): %s", aLen, line);
			}
		}

	// ---- Phase T3: KEY2 ADSP (15700000.qcom,lpass, PAS 1, 0x92a00000+0x1e00000) ----
	const TInt KAdspSlots = 16, KAdspMaxBytes = 4096;
	struct SAdspRing
		{
		TUint8 iBuf[KAdspSlots][KAdspMaxBytes];
		TUint16 iSize[KAdspSlots];
		volatile TInt iHead, iTail;
		TUint32 iDrop;
		};
	SAdspRing gAdspRings[2];				// [0]=ring 1 (IPCRTR), [1]=ring 2 (apr_audio_svc)
	NFastMutex gAdspLock;
	volatile TInt gAdspChanQrtr = 0, gAdspChanApr = 0;
	volatile TBool gAdspUp = EFalse;
	volatile TUint32 gAdspSlaveBits = 0;

	void AdspRxDummy(TAny* aTag, const TUint8* aData, TInt aLen)
		{
		static TUint32 sCnt[2];
		TInt idx = (TInt)(TLinAddr)aTag;
		if (idx < 0 || idx > 1 || !aData || aLen <= 0 || aLen > KAdspMaxBytes)
			return;
		TUint32 cnt = ++sCnt[idx];
		TBool isErrRsp = EFalse;
		if (idx == 1 && aLen >= 28)
			{
			TUint32 op = (TUint32)aData[16] | ((TUint32)aData[17] << 8) | ((TUint32)aData[18] << 16) | ((TUint32)aData[19] << 24);
			TUint32 st = (TUint32)aData[24] | ((TUint32)aData[25] << 8) | ((TUint32)aData[26] << 16) | ((TUint32)aData[27] << 24);
			if (op == 0x110e8u && st != 0)
				isErrRsp = ETrue;
			}
		if (cnt <= 64 || isErrRsp)
			{
			if (idx == 1 && aLen >= 20)
				{
				TUint32 op = (TUint32)aData[16] | ((TUint32)aData[17] << 8) | ((TUint32)aData[18] << 16) | ((TUint32)aData[19] << 24);
				if (op == 0x110e8u && aLen >= 28)
					{
					TUint32 co = (TUint32)aData[20] | ((TUint32)aData[21] << 8) | ((TUint32)aData[22] << 16) | ((TUint32)aData[23] << 24);
					TUint32 st = (TUint32)aData[24] | ((TUint32)aData[25] << 8) | ((TUint32)aData[26] << 16) | ((TUint32)aData[27] << 24);
					Kern::Printf("[adsp-rx] ch=apr #%u len=%d op=0x%x(cmd=0x%x st=%u)%s",
						(unsigned)cnt, aLen, (unsigned)op, (unsigned)co, (unsigned)st, isErrRsp ? " **ERR**" : "");
					}
				else
					Kern::Printf("[adsp-rx] ch=apr #%u len=%d op=0x%x", (unsigned)cnt, aLen, (unsigned)op);
				}
			else
				Kern::Printf("[adsp-rx] ch=%s #%u len=%d", idx ? "apr" : "ipcrtr", (unsigned)cnt, aLen);
			}
		NKern::FMWait(&gAdspLock);
		SAdspRing& ring = gAdspRings[idx];
		TInt next = (ring.iHead + 1) % KAdspSlots;
		if (next == ring.iTail)
			++ring.iDrop;
		else
			{
			memcpy(ring.iBuf[ring.iHead], aData, aLen);
			ring.iSize[ring.iHead] = (TUint16)aLen;
			Dmb();
			ring.iHead = next;
			}
		NKern::FMSignal(&gAdspLock);
		}

	TInt AthenaAdsp_Boot()
		{
		const TUint32 KAdspPas = 1, KAdspPhys = 0x92a00000u, KAdspSize = 0x01e00000u;
		const TUint32 ESvcPil = 2, EInitImage = 1, EMemSetup = 2, EAuthReset = 5;
		TUint64 mdtSz = 0;
		TInt mdtIdx = WcnFw_Find("adsp.mdt", mdtSz);
		if (mdtIdx < 0 || mdtSz < 0x34 || mdtSz > 0x10000)
			{
			Kern::Printf("[adsp] adsp.mdt find err=%d sz=%u", mdtIdx, (unsigned)mdtSz);
			return KErrNotFound;
			}
		TInt r = Smp2p_Start(KSmemHostAdsp);
		Kern::Printf("[adsp] Smp2p_Start(adsp) -> %d (in=443 out=429 bit=10)", r);

		NKern::ThreadEnterCS();
		TUint8* mdt = (TUint8*)Kern::Alloc((TUint32)mdtSz);
		NKern::ThreadLeaveCS();
		if (!mdt)
			return KErrNoMemory;
		r = WcnFw_ReadAt((TUint32)mdtIdx, 0, (TUint32)mdtSz, mdt);
		if (r != KErrNone)
			{
			NKern::ThreadEnterCS(); Kern::Free(mdt); NKern::ThreadLeaveCS();
			return r;
			}
		struct SPhdr { TUint32 iType, iOff, iVaddr, iPaddr, iFilesz, iMemsz, iFlags, iAlign; };
		TUint32 phoff = ReadLe32(mdt + 28), phnum = (TUint32)mdt[44] | ((TUint32)mdt[45] << 8);
		if (phoff + phnum * sizeof(SPhdr) > mdtSz || phnum > 32)
			{
			NKern::ThreadEnterCS(); Kern::Free(mdt); NKern::ThreadLeaveCS();
			return KErrCorrupt;
			}
		SPhdr ph[32];
		memcpy(ph, mdt + phoff, phnum * sizeof(SPhdr));

		// init_image (TZ needs 4K-aligned physically contiguous metadata buffer)
		TPhysAddr mdtPhys = 0;
		DPlatChunkHw* mdtCh = NULL;
		TUint32 mdtAlloc = ((TUint32)mdtSz + 0xfffu) & ~0xfffu;
		NKern::ThreadEnterCS();
		r = Epoc::AllocPhysicalRam(mdtAlloc, mdtPhys);
		if (r == KErrNone && mdtPhys)
			r = DPlatChunkHw::New(mdtCh, mdtPhys, mdtAlloc, EMapAttrSupRw | EMapAttrBufferedNC);
		NKern::ThreadLeaveCS();
		if (r == KErrNone && mdtCh)
			{
			memcpy((TUint8*)mdtCh->LinearAddress(), mdt, (TUint32)mdtSz);
			for (TUint32 off = 0; off < mdtAlloc; off += 64)
				__asm__ __volatile__("dc civac, %0" :: "r"((TUint8*)mdtCh->LinearAddress() + off) : "memory");
			__asm__ __volatile__("dsb sy" ::: "memory");
			TUint64 a1[2] = { KAdspPas, (TUint64)mdtPhys }, res[3] = { 0, 0, 0 };
			r = Scm_Call(ESvcPil, EInitImage, 2u | (2u << 6), a1, 2, res);
			Kern::Printf("[adsp] PAS init_image phys=%08x len=%u r=%d res0=%d tz=%d",
				(unsigned)mdtPhys, (unsigned)mdtSz, r, (TInt)res[0], (TInt)Scm_LastError);
			if (r == KErrNone && res[0]) r = KErrGeneral;
			}
		NKern::ThreadEnterCS();
		if (mdtCh) mdtCh->Close(NULL);
		if (mdtPhys) Epoc::FreePhysicalRam(mdtPhys, mdtAlloc);
		Kern::Free(mdt);
		NKern::ThreadLeaveCS();
		if (r != KErrNone)
			return r;

		// Compute reloc base = min loadable paddr, end = max (paddr + memsz) rounded up to 4K
		TUint32 base = 0xffffffffu, endAddr = 0;
		for (TUint32 i = 0; i < phnum; ++i)
			if (ph[i].iType == 1 && (ph[i].iFlags & (7u << 24)) != (2u << 24) && ph[i].iMemsz)
				{
				if (ph[i].iPaddr < base) base = ph[i].iPaddr;
				TUint32 e = (ph[i].iPaddr + ph[i].iMemsz + 0xfffu) & ~0xfffu;
				if (e > endAddr) endAddr = e;
				}
		TUint32 setupSize = (base < endAddr && endAddr - base <= KAdspSize) ? (endAddr - base) : KAdspSize;

		// mem_setup
		{
		TUint64 a2[3] = { KAdspPas, KAdspPhys, setupSize }, res[3] = { 0, 0, 0 };
		r = Scm_Call(ESvcPil, EMemSetup, 3u, a2, 3, res);
		Kern::Printf("[adsp] PAS mem_setup %08x+%x r=%d res0=%d tz=%d",
			(unsigned)KAdspPhys, (unsigned)setupSize, r, (TInt)res[0], (TInt)Scm_LastError);
		if (r != KErrNone || res[0]) return r != KErrNone ? r : KErrGeneral;
		}

		DPlatChunkHw* imgCh = NULL;
		NKern::ThreadEnterCS();
		r = DPlatChunkHw::New(imgCh, KAdspPhys, KAdspSize, EMapAttrSupRw | EMapAttrBufferedNC);
		NKern::ThreadLeaveCS();
		if (r != KErrNone || !imgCh)
			return r != KErrNone ? r : KErrNoMemory;
		TUint8* dstBase = (TUint8*)imgCh->LinearAddress();
		memclr(dstBase, KAdspSize);
		TInt loaded = 0;
		for (TUint32 i = 0; i < phnum; ++i)
			{
			if (ph[i].iType != 1 || (ph[i].iFlags & (7u << 24)) == (2u << 24) || !ph[i].iMemsz)
				continue;
			TUint32 off = ph[i].iPaddr - base;
			if (off > KAdspSize || ph[i].iMemsz > KAdspSize - off)
				{ r = KErrOverflow; break; }
			if (ph[i].iFilesz)
				{
				char nm[16];
				nm[0]='a'; nm[1]='d'; nm[2]='s'; nm[3]='p'; nm[4]='.'; nm[5]='b';
				nm[6] = (char)('0' + (i / 10)); nm[7] = (char)('0' + (i % 10)); nm[8] = 0;
				TUint64 fsz = 0;
				TInt fidx = WcnFw_Find(nm, fsz);
				if (fidx < 0 || fsz < ph[i].iFilesz)
					{ Kern::Printf("[adsp] missing/short %s fidx=%d", nm, fidx); r = KErrNotFound; break; }
				TUint32 pos = 0;
				while (pos < ph[i].iFilesz)
					{
					TUint32 chunk = Min(0x10000u, ph[i].iFilesz - pos);
					r = WcnFw_ReadAt((TUint32)fidx, pos, chunk, dstBase + off + pos);
					if (r != KErrNone) break;
					pos += chunk;
					}
				if (r != KErrNone) break;
				}
			++loaded;
			}
		Dmb();
		NKern::ThreadEnterCS();
		imgCh->Close(NULL);
		NKern::ThreadLeaveCS();
		if (r != KErrNone)
			{ Kern::Printf("[adsp] segment load failed r=%d (loaded=%d)", r, loaded); return r; }
		Kern::Printf("[adsp] loaded %d ADSP segments into %08x+%x", loaded, (unsigned)KAdspPhys, (unsigned)KAdspSize);

		// auth_and_reset
		{
		TUint64 a3[1] = { KAdspPas }, res[3] = { 0, 0, 0 };
		r = Scm_Call(ESvcPil, EAuthReset, 1u, a3, 1, res);
		Kern::Printf("[adsp] PAS auth_and_reset r=%d res0=%d tz=%d", r, (TInt)res[0], (TInt)Scm_LastError);
		if (r != KErrNone || res[0]) return r != KErrNone ? r : KErrGeneral;
		}

		// Wait up to 5s for ADSP SMP2P slave-kernel ready
		TUint32 sk = 0;
		TInt waited = 0;
		for (; waited < 5000; ++waited)
			{
			Smp2p_Poll(KSmemHostAdsp);
			if (Smp2p_In(KSmemHostAdsp, "slave-kernel", sk) == KErrNone && (sk & (KMssReady | KMssFatal)))
				break;
			NKern::Sleep(NKern::TimerTicks(1));
			}
		Kern::Printf("[adsp] SMP2P after %d ms: slave-kernel=0x%x (ready=%u fatal=%u handover=%u)",
			waited, sk, (sk & KMssReady) ? 1 : 0, (sk & KMssFatal) ? 1 : 0, (sk & KMssHandover) ? 1 : 0);
		if (!(sk & KMssReady))
			return (sk & KMssFatal) ? KErrDied : KErrTimedOut;

		gAdspSlaveBits = sk;
		r = Glink_Start(KSmemHostAdsp);
		TInt chQrtr = (r == KErrNone) ? Glink_Open(KSmemHostAdsp, "IPCRTR", AdspRxDummy, (TAny*)0) : r;
		TInt chApr  = (r == KErrNone) ? Glink_Open(KSmemHostAdsp, "apr_audio_svc", AdspRxDummy, (TAny*)1) : r;
		if (chQrtr > 0) gAdspChanQrtr = chQrtr;
		if (chApr > 0) gAdspChanApr = chApr;
		if (chQrtr > 0 || chApr > 0) gAdspUp = ETrue;
		Kern::Printf("[adsp] *** ADSP UP! glink=%d IPCRTR=%d apr_audio_svc=%d ***", r, chQrtr, chApr);
		return KErrNone;
		}

	TInt SmokeBody()
		{
		Kern::Printf("[wcn] R18 bring-up: SD 25MHz + /fw fixtures -> MSS PIL self-auth -> GLINK IPCRTR -> QRTR");
		TInt ticks = NKern::TimerTicks(100);
		TBool ready = EFalse;
		for (TInt i = 0; i < 600; ++i)
			{
			if (AthenaSd_IsReady())
				{
				ready = ETrue;
				break;
				}
			NKern::Sleep(ticks);
			}
		if (!ready)
			{
			Kern::Printf("[wcn] R18 abort: SD not ready after 60s");
			return KErrNotReady;
			}

		TInt r = AthenaSd_Set25MHz();
		Kern::Printf("[wcn] SD clock 25MHz result=%d", r);
		if (r != KErrNone)
			return r;
		r = WcnFw_Mount();
		if (r != KErrNone)
			{
			Kern::Printf("[wcn] fw mount failed=%d", r);
			return r;
			}

#if 0		// Disabled in normal builds to reduce cold-boot overhead; re-enable for /fw regression checks.
		for (TInt i = 0; i < (TInt)(sizeof(KFixtures) / sizeof(KFixtures[0])); ++i)
			{
			r = CheckFixture(KFixtures[i]);
			if (r != KErrNone)
				return r;
			}
#endif

		// SMEM init (needed by Glink_Start); read item 137 socinfo only, item 134 never touched.
		r = Smem_Init();
		Kern::Printf("[wcn] Smem_Init result=%d (item134 untouched)", r);
		if (r != KErrNone)
			return r;

		// R19: load RMTFS RAM images from microSD /fw and assign/map the rmtfs shared carve-out BEFORE modem boots
		r = WcnServices_Init();
		Kern::Printf("[wcn] WcnServices_Init (Locator/RMTFS/TFTP/WLFW) result=%d", r);
		if (r != KErrNone)
			return r;

		// W4: start SMP2P modem edge (SMEM 435 in / 428 out, APCS bit 14) BEFORE MSS boots, matching sdm670/sdm845
		r = Smp2p_Start(KSmemHostModem);
		Kern::Printf("[wcn] Smp2p_Start(modem) result=%d", r);

		r = AthenaMss_BootModem();
		Kern::Printf("[wcn] AthenaMss_BootModem result=%d", r);
		if (r != KErrNone)
			{
			Kern::Printf("[wcn] MSS did NOT boot; skipping GLINK/QRTR. Use USB/COM reboot to restore.");
			return r;
			}

		// Poll SMP2P briefly for slave-kernel KMssReady/KMssFatal (like sdm670_assp/qcom_mss.cpp)
		{
		TUint32 sk = 0;
		for (TInt i = 0; i < 5000; ++i)
			{
			Smp2p_Poll(KSmemHostModem);
			if (Smp2p_In(KSmemHostModem, "slave-kernel", sk) == KErrNone && (sk & (KMssReady | KMssFatal)))
				{ gHubSlaveBits = sk; break; }
			NKern::Sleep(NKern::TimerTicks(1));
			}
		gHubSlaveBits = sk;
		Kern::Printf("[wcn] SMP2P post-boot slave-kernel=0x%x (ready=%u handover=%u fatal=%u)",
			sk, (sk & KMssReady) ? 1 : 0, (sk & KMssHandover) ? 1 : 0, (sk & KMssFatal) ? 1 : 0);
		if ((sk & KMssHandover) && !(sk & KMssFatal))
			{
			TInt rel = AthenaRpm_MssReleaseProxy();
			Kern::Printf("[wcn] handover: AthenaRpm_MssReleaseProxy -> %d", rel);
			}
		}

		Kern::Printf("[wcn] MSS boot complete -> starting IPA v2.6L + modem GLINK (SMEM host %d, kick bit 15)", KSmemHostModem);
		AthenaIpa_HwInit();
		r = Glink_Start(KSmemHostModem);
		Kern::Printf("[wcn] Glink_Start result=%d", r);
		if (r != KErrNone)
			return r;

		// Wait for IPCRTR open; GLINK VERSION handshake runs in background (1 s resend until VERSION_ACK).
		TUint32 openStart = NKern::TickCount();
		TUint32 nextOpenTry = 0;
		TInt verAckLogged = 0;
		while (gQrtrChan <= 0)
			{
			TUint32 now = NKern::TickCount();
			if (Glink_IsVersionAcked(KSmemHostModem) && !verAckLogged)
				{
				verAckLogged = 1;
				Kern::Printf("[wcn] GLINK VERSION_ACK confirmed on modem edge");
				}
			if ((TInt)(now - nextOpenTry) >= 0)
				{
				TInt ch = Glink_Open(KSmemHostModem, "IPCRTR", QrtrRx, NULL);
				Kern::Printf("[wcn] Glink_Open IPCRTR -> %d (versionAcked=%d)", ch, (TInt)Glink_IsVersionAcked(KSmemHostModem));
				if (ch > 0)
					gQrtrChan = ch;
				nextOpenTry = now + (TUint32)NKern::TimerTicks(500);
				}
			if ((TUint32)(now - openStart) >= (TUint32)NKern::TimerTicks(45000))
				{
				Kern::Printf("[wcn] IPCRTR open timed out after 45s (GLINK up but modem QRTR not opening)");
				Glink_Dump(Kern::Printf);
				return KErrTimedOut;
				}
			NKern::Sleep(NKern::TimerTicks(10));
			}

		// Initial HELLO + announce to modem node 0 (neohw hub::start).
		QrtrCtrl(KQrtrTypeHello, KQrtrModemNode, KQrtrPortCtrl, 0, 0, 0, 0);
		QrtrAnnounceTo(KQrtrModemNode, KQrtrPortCtrl);
		QrtrFlushTx();

		Kern::Printf("[wcn] QRTR router active on IPCRTR (chan=%d, node=%d); watching for modem services...", gQrtrChan, KQrtrNode);

		// Open DATA5_CNTL from AP side so modem sees full GLINK channel open (EOpen + EOpenAck + intents).
		// Required for stock KEY2 DPM OPEN_PORT control_port="DATA5_CNTL" & ds_rmnet_meta_sm EP Configuring.
		if (gData5CntlChan <= 0)
			{
			TInt dc = Glink_Open(KSmemHostModem, "DATA5_CNTL", Data5CntlRx, NULL);
			Kern::Printf("[data5-cntl] Glink_Open(\"DATA5_CNTL\") -> %d", dc);
			if (dc > 0) gData5CntlChan = dc;
			}

		// T3: bring up KEY2 ADSP (PAS 1, lpass SMP2P/GLINK) once MSS+IPCRTR are already running.
		TInt adspR = AthenaAdsp_Boot();
		Kern::Printf("[wcn] AthenaAdsp_Boot -> %d", adspR);
		AthenaAudio_ProbeOnce();

		TUint32 helloNodes[8];
		TInt nHelloNodes = 0;	// neohw Router::new hello_seen is empty: answering modem's HELLO once is required

		TUint32 startTick = NKern::TickCount();
		TUint32 lastHelloTick = startTick;
		TUint32 lastStatTick = startTick;
		TUint32 lastSmpTick = startTick, lastResumeLogMs = 0;
		TUint32 lastResumeNode = 0xffffffffu, lastResumePort = 0xffffffffu;
		TUint32 pktsIn = 0, dataIn = 0, serversSeen = 0, wlfwSeen = 0;
		TBool gotAnyPacket = EFalse;

		for (;;)
			{
			Smp2p_Poll(KSmemHostModem);
			NKern::Sleep(NKern::TimerTicks(5));
			QrtrFlushTx();

			// Drain received QRTR packets (popped under FM lock, processed outside lock on our thread).
			for (TInt budget = 0; budget < 32; ++budget)
				{
				static TUint8 sLocal[KRxMaxBytes];
				TUint8* local = sLocal;
				TInt len = 0;
				NKern::FMWait(&gQrtrLock);
				if (gRxTail == gRxHead)
					{
					NKern::FMSignal(&gQrtrLock);
					break;
					}
				len = gRxSize[gRxTail];
				memcpy(local, gRxRing[gRxTail], len);
				gRxTail = (gRxTail + 1) % KRxSlots;
				NKern::FMSignal(&gQrtrLock);

				if (!gotAnyPacket)
					{
					gotAnyPacket = ETrue;
					Kern::Printf("[wcn] first QRTR packet arrived from modem after %u ms",
						(unsigned)(NKern::TickCount() - startTick) * 1000 / (unsigned)NKern::TimerTicks(1000));
					}
				++pktsIn;

				if (len < 32 || ReadLe32(local) != 1)
					{
					Kern::Printf("[qrtr] non-v1/short packet len=%d first=%08x", len, ReadLe32(local));
					continue;
					}
				TUint32 ty = ReadLe32(local + 4);
				TUint32 srcNode = ReadLe32(local + 8);
				TUint32 srcPort = ReadLe32(local + 12);
				TUint32 confirm = ReadLe32(local + 16);
				TUint32 size = ReadLe32(local + 20);
				TUint32 dstNode = ReadLe32(local + 24);
				TUint32 dstPort = ReadLe32(local + 28);
				if (32 + size > (TUint32)len)
					{
					Kern::Printf("[qrtr] truncated packet len=%d size=%u", len, size);
					continue;
					}
				if (dstNode != KQrtrNode && dstNode != KQrtrNodeBcast)
					{
					Kern::Printf("[qrtr] skip dst_node=%u ty=%u src=%u:%u", dstNode, ty, srcNode, srcPort);
					continue;
					}

				// Log non-DATA control packets (RESUME_TX deduplicated per client port to 1 line / 2 s to avoid floods).
				if (ty != KQrtrTypeData)
					{
					TUint32 p[5] = { 0, 0, 0, 0, 0 };
					for (TInt k = 0; k < 5 && 32 + (k + 1) * 4 <= len; ++k)
						p[k] = ReadLe32(local + 32 + k * 4);
					TUint32 nowMs = (TUint32)QrtrMonoMs();
					if (ty != KQrtrTypeResumeTx || p[1] != lastResumeNode || p[2] != lastResumePort ||
						nowMs - lastResumeLogMs >= 2000)
						{
						if (ty == KQrtrTypeResumeTx)
							{ lastResumeNode = p[1]; lastResumePort = p[2]; lastResumeLogMs = nowMs; }
						Kern::Printf("[qrtr] t=%ums RX ty=%u src=%u:%u dst=%u:%u conf=%u size=%u cmd=%u w=[%08x %08x %08x %08x]",
							(unsigned)nowMs, ty, srcNode, srcPort, dstNode, dstPort, confirm, size, p[0], p[1], p[2], p[3], p[4]);
						}
					}

				// Flow control first (neohw hub::handle + OEM ipc_router.h cli{cmd,node_id,port_id}):
				// every confirm_rx != 0 (except RESUME_TX itself) gets RESUME_TX; src_port = h.dst_port.
				if (confirm != 0 && ty != KQrtrTypeResumeTx)
					{
					TUint32 rw[5] = { KQrtrTypeResumeTx, KQrtrNode, dstPort, 0, 0 };
					QrtrEnqueue(KQrtrTypeResumeTx, dstPort, srcNode, srcPort, rw, 5);
					}

				switch (ty)
					{
				case KQrtrTypeData:
					++dataIn;
					if (IsHubClientPort(dstPort))
						{
						if ((dstPort >= 0x2a && dstPort <= 0x2f) && size >= 7)
							{
							TUint16 mid = (TUint16)(local[35] | (local[36] << 8));
							Kern::Printf("[hub-data] RX port=0x%x ty=%u txn=%u id=0x%x len=%u",
								(unsigned)dstPort, (unsigned)local[32],
								(unsigned)(local[33] | (local[34] << 8)), (unsigned)mid, (unsigned)size);
							if (mid == 0x0049 || mid == 0x002a || mid == 0x0020 || mid == 0x002b || mid == 0x0022 ||
								(dstPort == 0x2c && mid == 0x0020) || dstPort == 0x2e || dstPort == 0x2f)
								{
								static const char kH[] = "0123456789abcdef";
								TInt maxB = (mid == 0x001e) ? Min((TInt)size, 192) :
									((mid == 0x002b || dstPort == 0x2c) ? Min((TInt)size, 96) : Min((TInt)size, 36));
								for (TInt off = 0; off < maxB; off += 32)
									{
									char hex[104]; TInt pos = 0;
									for (TInt i = off; i < maxB && i < off + 32; ++i)
										{
										hex[pos++] = kH[local[32 + i] >> 4];
										hex[pos++] = kH[local[32 + i] & 0xf];
										hex[pos++] = ' ';
										}
									hex[pos] = 0;
									Kern::Printf("[hub-hex] RX p=0x%x id=0x%x+%d: %s", (unsigned)dstPort, (unsigned)mid, off, hex);
									}
								if (mid == 0x002b && size >= 7)
									{
									// Decode key TLVs of GET_PROFILE_SETTINGS: 0x10 name, 0x11 pdp, 0x14 apn
									TInt bodyEnd = Min((TInt)size, 7 + (TInt)(local[37] | (local[38] << 8)));
									TInt p = 7;
									char pName[36]; pName[0] = 0;
									char pApn[36]; pApn[0] = 0;
									TInt pPdp = -1;
									while (p + 3 <= bodyEnd)
										{
										TUint8 tt = local[32 + p];
										TUint16 tl = (TUint16)(local[32 + p + 1] | (local[32 + p + 2] << 8));
										p += 3;
										if (p + tl > bodyEnd) break;
										if (tt == 0x11 && tl >= 1) pPdp = local[32 + p];
										if (tt == 0x10 || tt == 0x14)
											{
											char* dst = (tt == 0x10) ? pName : pApn;
											TInt n = Min((TInt)tl, 35);
											for (TInt k = 0; k < n; ++k)
												{
												TUint8 ch = local[32 + p + k];
												dst[k] = (ch >= 32 && ch < 127) ? (char)ch : '.';
												}
											dst[n] = 0;
											}
										p += tl;
										}
									Kern::Printf("[wds-prof] txn=%u pdp=%d name=\"%s\" apn=\"%s\"",
										(unsigned)(local[33] | (local[34] << 8)), pPdp, pName, pApn);
									}
								}
							}
						WriteLe32(local + 16, 0);	// confirm_rx already handled by kernel
						HubPushPkt(local, (TInt)(32 + size));
						break;
						}
					WcnServices_OnData(QrtrSendRaw, QrtrTryDirect, srcNode, srcPort, dstPort, local + 32, (TInt)size);
					break;

				case KQrtrTypeHello:
					{
					TBool known = EFalse;
					for (TInt i = 0; i < nHelloNodes; ++i)
						if (helloNodes[i] == srcNode)
							known = ETrue;
					if (!known)
						{
						Kern::Printf("[qrtr] HELLO handshake reply -> %u: sending HELLO + service announce", srcNode);
						if (nHelloNodes < 8)
							helloNodes[nHelloNodes++] = srcNode;
						QrtrCtrl(KQrtrTypeHello, srcNode, KQrtrPortCtrl, 0, 0, 0, 0);
						QrtrAnnounceTo(srcNode, KQrtrPortCtrl);
						}
					break;
					}

				case KQrtrTypeNewServer:
				case KQrtrTypeDelServer:
					if (size >= 20)
						{
						const TUint8* p = local + 32;
						// struct { uint32 cmd; uint32 service, instance, node_id, port_id; }
						TUint32 service = ReadLe32(p + 4), iw = ReadLe32(p + 8);
						TUint32 node = ReadLe32(p + 12), port = ReadLe32(p + 16);
						if (ty == KQrtrTypeDelServer || (service == 0 && port == 0))
							{
							if (service != 0)
								{
								Kern::Printf("[qrtr] DEL_SERVER %u v%u i%u at %u:%u", service, iw & 0xff, iw >> 8, node, port);
								HubCacheSrv(EFalse, service, iw, node, port);
								HubPushPkt(local, (TInt)(32 + size));
								WcnServices_OnServer(QrtrSendRaw, EFalse, service, iw, node, port);
								}
							break;
							}
						++serversSeen;
						Kern::Printf("[qrtr] server %u v%u i%u at %u:%u%s", service, iw & 0xff, iw >> 8, node, port,
							service == 69 ? "  <-- WLFW!" : "");
						HubCacheSrv(ETrue, service, iw, node, port);
						HubPushPkt(local, (TInt)(32 + size));
						WcnServices_OnServer(QrtrSendRaw, ETrue, service, iw, node, port);
						if (service == 69 && !wlfwSeen)
							{
							wlfwSeen = 1;
							Kern::Printf("[qrtr] *** WLFW SERVICE 69 ONLINE at %u:%u -- WLAN MDSP firmware is running! ***", node, port);
							}
						}
					break;

				case KQrtrTypeNewLookup:
					if (size >= 20)
						{
						const TUint8* p = local + 32;
						TUint32 service = ReadLe32(p + 4), instance = ReadLe32(p + 8);
						Kern::Printf("[qrtr] NEW_LOOKUP service=%u instance=%08x from %u:%u -> reply NEW_SERVERs", service, instance, srcNode, srcPort);
						for (TInt i = 0; i < KNumServices; ++i)
							{
							TUint32 iw = (KServices[i].iInstance << 8) | KServices[i].iVersion;
							if ((service == 0 || service == 0xffffffffu || service == KServices[i].iService) &&
								(instance == 0 || instance == 0xffffffffu || instance == iw))
								QrtrCtrl(KQrtrTypeNewServer, srcNode, srcPort,
									KServices[i].iService, iw, KQrtrNode, KServices[i].iPort);
							}
						QrtrCtrl(KQrtrTypeNewServer, srcNode, srcPort, 0, 0, 0, 0);
						}
					break;

				default:
					break;
					}
				}

			WcnServices_Tick(QrtrSendRaw, QrtrTryDirect);
			QrtrFlushTx();
			if ((TUint32)(NKern::TickCount() - lastSmpTick) >= (TUint32)NKern::TimerTicks(500))
				{
				lastSmpTick = NKern::TickCount();
				TUint32 skNow = 0;
				if (Smp2p_In(KSmemHostModem, "slave-kernel", skNow) == KErrNone)
					gHubSlaveBits = skNow;
				if (gAdspUp)
					{
					Smp2p_Poll(KSmemHostAdsp);
					TUint32 ask = 0;
					if (Smp2p_In(KSmemHostAdsp, "slave-kernel", ask) == KErrNone)
						gAdspSlaveBits = ask;
					}
				SmemCrashPoll();
				}

			TUint32 now = NKern::TickCount();
			// If no packet received yet, re-send HELLO + announce to modem every 5 s (covers GLINK/QRTR startup races).
			if (!gotAnyPacket && (TUint32)(now - lastHelloTick) >= (TUint32)NKern::TimerTicks(5000))
				{
				lastHelloTick = now;
				QrtrCtrl(KQrtrTypeHello, KQrtrModemNode, KQrtrPortCtrl, 0, 0, 0, 0);
				QrtrAnnounceTo(KQrtrModemNode, KQrtrPortCtrl);
				Kern::Printf("[wcn] re-sent HELLO + announce to modem (still no inbound QRTR yet)");
				}
			if ((TUint32)(now - lastStatTick) >= (TUint32)NKern::TimerTicks(20000))
				{
				lastStatTick = now;
				Kern::Printf("[wcn] R19 heartbeat: %u ms elapsed, pktsIn=%u dataIn=%u servers=%u wlfw=%d txOk=%u txDrop=%u tryOk=%u tryFail=%u rxDrop=%u verAck=%d",
					(unsigned)(now - startTick) * 1000 / (unsigned)NKern::TimerTicks(1000),
					(unsigned)pktsIn, (unsigned)dataIn, (unsigned)serversSeen, (TInt)wlfwSeen,
					(unsigned)gTxOkCount, (unsigned)gTxDropCount, (unsigned)gTryOkCount, (unsigned)gTryFailCount,
					(unsigned)gRxDropped,
					(TInt)Glink_IsVersionAcked(KSmemHostModem));
				TUint32 dlen = 0;
				const TUint8* desc = (const TUint8*)Smem_Get(KSmemHostModem, 478, &dlen);
				if (desc && dlen >= 16)
					Kern::Printf("[wcn] smem478 [txTail=%x txHead=%x rxTail=%x rxHead=%x]",
						ReadLe32(desc), ReadLe32(desc + 4), ReadLe32(desc + 8), ReadLe32(desc + 12));
				}
			}
		}

	void WcnTrapHandler(TExcTrap* aTrap, DThread*, TAny*)
		{
		TUint64 esr = 0, far = 0, elr = 0;
		__asm__ __volatile__("mrs %0, esr_el1" : "=r"(esr));
		__asm__ __volatile__("mrs %0, far_el1" : "=r"(far));
		__asm__ __volatile__("mrs %0, elr_el1" : "=r"(elr));
		gTrapEsr = (TUint32)esr;
		gTrapFar = (TUint32)far;
		gTrapElr = (TUint32)elr;
		aTrap->Exception(-9501);
		}

	TInt SmokeThread(TAny*)
		{
		TInt r = KErrNone;
		XTRAP(r, WcnTrapHandler, r = SmokeBody());
		if (r == -9501)
			Kern::Printf("[wcn] R18 trapped esr=%08x far=%08x elr=%08x (system stays alive for COM inspection)", gTrapEsr, gTrapFar, gTrapElr);
		else if (r != KErrNone)
			Kern::Printf("[wcn] R18 bring-up stopped err=%d (system stays alive for COM inspection)", r);
		// Park forever; user sends `reboot` over USB ACM / COM monitor when done collecting logs.
		for (;;)
			NKern::Sleep(NKern::TimerTicks(1000));
		return KErrNone;
		}
	}

void AthenaWcn_StartAsync()
	{
	AthenaMss_ReserveMdt();
	SThreadCreateInfo info;
	info.iType = EThreadSupervisor;
	info.iFunction = SmokeThread;
	info.iPtr = NULL;
	info.iSupervisorStack = NULL;
	info.iSupervisorStackSize = 0;
	info.iInitialThreadPriority = 24;
	_LIT(KName, "AthenaWcnR18");
	info.iName.Set(KName);
	info.iTotalSize = sizeof(info);
	TInt r = Kern::ThreadCreate(info);
	if (r == KErrNone)
		{
		DThread* t = (DThread*)info.iHandle;
		Kern::ThreadResume(*t);
		}
	else
		Kern::Printf("[wcn] failed to create R18 thread: %d", r);
	}

// ---- T2 HWHUB.EXE relay exports (called from athena_telhal.cpp) ----
void WcnQrtr_GetState(TUint32 aOut[4])
	{
	TBool up = (gQrtrChan > 0);
	aOut[0] = up ? 8u : 0u;
	aOut[1] = 0u;
	aOut[2] = gHubSlaveBits;
	aOut[3] = up ? 1u : 0u;
	}

TInt WcnQrtr_RelaySend(const TUint8* aPkt, TInt aLen)
	{
	if (!aPkt || aLen < 32 || aLen > KMaxQrtrWire)
		return KErrArgument;
	if (ReadLe32(aPkt) != 1)
		return KErrArgument;
	TUint32 ty = ReadLe32(aPkt + 4);
	TUint32 srcPort = ReadLe32(aPkt + 12);
	TUint32 size = ReadLe32(aPkt + 20);
	TUint32 dstNode = ReadLe32(aPkt + 24);
	TUint32 dstPort = ReadLe32(aPkt + 28);
	if (32 + size > (TUint32)aLen)
		return KErrArgument;

	if (ty == KQrtrTypeHello)
		{
		// Synthesize modem HELLO + all cached NEW_SERVERs directly into HWHUB's RX ring; never duplicate on GLINK.
		Kern::Printf("[hub-relay] HWHUB HELLO -> replying with cached modem servers");
		HubPushCtrl(KQrtrTypeHello, KQrtrModemNode, KQrtrPortCtrl, KQrtrNode, KQrtrPortCtrl, 0, 0, 0, 0);
		SCachedSrv snap[KMaxCachedSrvs];
		TInt nSnap = 0;
		NKern::FMWait(&gHubLock);
		for (TInt i = 0; i < KMaxCachedSrvs; ++i)
			if (gCachedSrvs[i].iValid)
				snap[nSnap++] = gCachedSrvs[i];
		NKern::FMSignal(&gHubLock);
		for (TInt i = 0; i < nSnap; ++i)
			HubPushCtrl(KQrtrTypeNewServer, KQrtrModemNode, KQrtrPortCtrl, KQrtrNode, KQrtrPortCtrl,
				snap[i].iService, snap[i].iIw, snap[i].iNode, snap[i].iPort);
		return KErrNone;
		}
	if (ty == KQrtrTypeNewServer || ty == KQrtrTypeDelServer || ty == KQrtrTypeNewLookup)
		return KErrNone;	// kernel already owns and advertises RMTFS/Locator/TFTP/memshare/DIAG
	if (ty == KQrtrTypeResumeTx)
		return KErrNone;	// kernel handles modem flow control
	if (ty == KQrtrTypeData)
		{
		if (!IsHubClientPort(srcPort))
			return KErrNone;	// ignore HWHUB internal RMTFS/Locator/TFTP traffic
		if ((srcPort >= 0x2a && srcPort <= 0x2f) && size >= 7)
			{
			TUint16 mid = (TUint16)aPkt[35] | ((TUint16)aPkt[36] << 8);
			Kern::Printf("[hub-data] TX port=0x%x dst=%u:%u ty=%u txn=%u id=0x%x len=%u",
				(unsigned)srcPort, (unsigned)dstNode, (unsigned)dstPort, (unsigned)aPkt[32],
				(unsigned)(aPkt[33] | (aPkt[34] << 8)), (unsigned)mid, (unsigned)size);
			if (mid == 0x0020 || mid == 0x00a2)
				{
				char hex[120]; TInt pos = 0;
				for (TInt i = 0; i < (TInt)size && i < 36 && pos < 114; ++i)
					{
					static const char kH[] = "0123456789abcdef";
					hex[pos++] = kH[aPkt[32 + i] >> 4]; hex[pos++] = kH[aPkt[32 + i] & 0xf]; hex[pos++] = ' ';
					}
				hex[pos] = 0;
				Kern::Printf("[hub-hex] TX p=0x%x id=0x%x: %s", (unsigned)srcPort, (unsigned)mid, hex);
				}
			}
		if (srcPort == 0x2d && size >= 7 && aPkt[32] == 0)
			{
			TUint16 msgId = (TUint16)aPkt[35] | ((TUint16)aPkt[36] << 8);
			if (msgId == 0x0020 && gQrtrChan > 0)
				{
				// Match stock KEY2 /bin/netmgrd QMI_DPM_OPEN_PORT:
				//   prepend TLV 0x10 control_port_list = [{ port_name="DATA5_CNTL", ep_type=4 (EMBEDDED), iface_id=1 }]
				static TUint8 sDpmBuf[96];
				static const TUint8 kCtrlTlv[23] = {
					0x10, 0x14, 0x00,
					0x01,
					0x0a, 'D', 'A', 'T', 'A', '5', '_', 'C', 'N', 'T', 'L',
					0x04, 0x00, 0x00, 0x00,
					0x01, 0x00, 0x00, 0x00
				};
				TInt tlvLen = (TInt)size - 7;
				memcpy(sDpmBuf, aPkt + 32, 7);
				memcpy(sDpmBuf + 7, kCtrlTlv, sizeof(kCtrlTlv));
				if (tlvLen > 0)
					memcpy(sDpmBuf + 7 + sizeof(kCtrlTlv), aPkt + 39, tlvLen);
				TUint16 newBodyLen = (TUint16)((aPkt[37] | (aPkt[38] << 8)) + sizeof(kCtrlTlv));
				sDpmBuf[5] = (TUint8)newBodyLen;
				sDpmBuf[6] = (TUint8)(newBodyLen >> 8);
				Kern::Printf("[hub-relay] FWD DPM OPEN_PORT (0x20) +TLV 0x10 control_port=\"DATA5_CNTL\" (4,1)");
				QrtrSendRaw(ty, srcPort, dstNode, dstPort, sDpmBuf, (TInt)size + (TInt)sizeof(kCtrlTlv));
				return KErrNone;
				}
			}
		if (srcPort == 0x2c && size >= 7 && aPkt[32] == 0)
			{
			TUint16 msgId = (TUint16)aPkt[35] | ((TUint16)aPkt[36] << 8);
			if (msgId == 0x0020 && gQrtrChan > 0)
				{
				// Match stock KEY2 vendor /etc/data/netmgr_config.xml "Starlord" (SDM660) & live LOS dmesg:
				//   ul_agg=7, dl_agg=7, dl_agg_pkt=10, dl_agg_size=8192
				static TUint8 sWdaBuf[64];
				memcpy(sWdaBuf, aPkt + 32, size);
				TInt bodyEnd = Min((TInt)size, 7 + (TInt)(sWdaBuf[5] | (sWdaBuf[6] << 8)));
				TInt p = 7;
				while (p + 3 <= bodyEnd)
					{
					TUint8 tt = sWdaBuf[p];
					TUint16 tl = (TUint16)(sWdaBuf[p + 1] | (sWdaBuf[p + 2] << 8));
					p += 3;
					if (p + tl > bodyEnd) break;
					if ((tt == 0x12 || tt == 0x13) && tl == 4) { sWdaBuf[p] = 7; sWdaBuf[p+1] = 0; sWdaBuf[p+2] = 0; sWdaBuf[p+3] = 0; }
					else if (tt == 0x15 && tl == 4) { sWdaBuf[p] = 10; sWdaBuf[p+1] = 0; sWdaBuf[p+2] = 0; sWdaBuf[p+3] = 0; }
					else if (tt == 0x16 && tl == 4) { sWdaBuf[p] = 0; sWdaBuf[p+1] = 0x20; sWdaBuf[p+2] = 0; sWdaBuf[p+3] = 0; }
					p += tl;
					}
				Kern::Printf("[hub-relay] FWD WDA SET_DATA_FORMAT (0x20) Starlord: ul=7 dl=7 pkt=10 sz=8192");
				QrtrSendRaw(ty, srcPort, dstNode, dstPort, sWdaBuf, (TInt)size);
				// Also send QMI_WDA_SET_QMAP_SETTINGS_REQ_V01 (0x2b) matching KEY2 netmgrd (0x16ca10):
				//   TLV 0x10 in_band_flow_control=1, TLV 0x11 ep_id={EMBEDDED=4, iface=1}
				static const TUint8 kQmapSettings[22] = {
					0x00, 0x32, 0x77, 0x2b, 0x00, 0x0f, 0x00,
					0x10, 0x01, 0x00, 0x01,
					0x11, 0x08, 0x00, 0x04, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00
				};
				Kern::Printf("[hub-relay] TX WDA SET_QMAP_SETTINGS (0x2b) in_band_fc=1 ep=(4,1)");
				QrtrSendRaw(ty, srcPort, dstNode, dstPort, kQmapSettings, sizeof(kQmapSettings));
				return KErrNone;
				}
			}
		if ((srcPort == 0x2a || srcPort == 0x2b) && size >= 7 && aPkt[32] == 0)
			{
			TUint16 txn = (TUint16)aPkt[33] | ((TUint16)aPkt[34] << 8);
			TUint16 msgId = (TUint16)aPkt[35] | ((TUint16)aPkt[36] << 8);
			if (msgId == 0x00a2 && gQrtrChan > 0 && size == 29)
				{
				// Match live working KEY2 LOS q0_after.log: WDS BIND_MUX_DATA_PORT (0xa2) is 22B (body=15: TLV 0x10 + 0x11),
				// WITHOUT TLV 0x13 (client_type=1 TETHERED).
				static TUint8 sBindBuf[32];
				memcpy(sBindBuf, aPkt + 32, 22);
				sBindBuf[5] = 0x0f;
				sBindBuf[6] = 0x00;
				Kern::Printf("[hub-relay] FWD WDS BIND_MUX (0xa2) port=0x%x txn=%u -> 22B (strip TLV 0x13 client_type)",
					(unsigned)srcPort, (unsigned)txn);
				QrtrSendRaw(ty, srcPort, dstNode, dstPort, sBindBuf, 22);
				return KErrNone;
				}
			if (msgId == 0x004d && gQrtrChan > 0 && size == 11)
				{
				static TUint8 sFamBuf[32];
				memcpy(sFamBuf, aPkt + 32, size);
				sFamBuf[10] = 4;
				Kern::Printf("[hub-relay] FWD WDS SET_IP_FAMILY (0x4d) -> IPv4 (4)");
				QrtrSendRaw(ty, srcPort, dstNode, dstPort, sFamBuf, (TInt)size);
				return KErrNone;
				}
			if (msgId == 0x0020 && gQrtrChan > 0)
				{
				gDiagPostStartNet = ETrue;
				if (size == 11)
					{
					// Test IPv4 + APN="3gnet" with DIAG_CTRL_MSG_FEATURE (8) reply active (vs T4b-38 ps_logging_helper.c:1043).
					static TUint8 sSnBuf[32];
					static const TUint8 kApnTlv[8] = { 0x14, 0x05, 0x00, '3', 'g', 'n', 'e', 't' };
					memcpy(sSnBuf, aPkt + 32, size);
					sSnBuf[10] = 4;
					memcpy(sSnBuf + size, kApnTlv, sizeof(kApnTlv));
					TUint16 newBody = (TUint16)((sSnBuf[5] | (sSnBuf[6] << 8)) + sizeof(kApnTlv));
					sSnBuf[5] = (TUint8)newBody;
					sSnBuf[6] = (TUint8)(newBody >> 8);
					Kern::Printf("[hub-relay] FWD WDS START_NETWORK (0x20) port=0x%x txn=%u -> IPv4 (4) + APN=\"3gnet\"",
						(unsigned)srcPort, (unsigned)txn);
					QrtrSendRaw(ty, srcPort, dstNode, dstPort, sSnBuf, (TInt)size + (TInt)sizeof(kApnTlv));
					return KErrNone;
					}
				Kern::Printf("[hub-relay] FWD WDS START_NETWORK (0x20) port=0x%x txn=%u len=%u",
					(unsigned)srcPort, (unsigned)txn, (unsigned)size);
				}
			}
	// Allow MODEMD NAS SET_SYSTEM_SELECTION_PREFERENCE (0x33) now that IPA v2.6L + BAM EP3/4/5 + anoc2_smmu are UP,
	// matching sdm670/sdm845 CS voice calling (China Unicom CS registration).
		if (gQrtrChan <= 0)
			return KErrNotReady;
		QrtrSendRaw(ty, srcPort, dstNode, dstPort, aPkt + 32, (TInt)size);
		return KErrNone;
		}
	return KErrNone;
	}

TInt WcnQrtr_RelayRecv(TUint8* aBuf, TInt aMaxLen)
	{
	if (!aBuf || aMaxLen < 32)
		return KErrArgument;
	NKern::FMWait(&gHubLock);
	if (gHubRxTail == gHubRxHead)
		{
		NKern::FMSignal(&gHubLock);
		return KErrNotReady;
		}
	TInt len = gHubRxSize[gHubRxTail];
	if (len > aMaxLen)
		{
		NKern::FMSignal(&gHubLock);
		return KErrOverflow;
		}
	memcpy(aBuf, gHubRxRing[gHubRxTail], len);
	gHubRxTail = (gHubRxTail + 1) % KHubRxSlots;
	NKern::FMSignal(&gHubLock);
	return len;
	}

// ---- T3b ADSP relay exports (called from athena_telhal.cpp for HWHUB / AUDIOD) ----
void WcnAdsp_GetState(TUint32 aOut[4])
	{
	TUint32 mask = (gAdspChanQrtr > 0 ? 1u : 0u) | (gAdspChanApr > 0 ? 2u : 0u);
	aOut[0] = gAdspUp ? 3u : 0u;
	aOut[1] = 0u;
	aOut[2] = gAdspSlaveBits;
	aOut[3] = mask;
	}

TInt WcnAdsp_ChanSend(TInt aChan, const TUint8* aData, TInt aLen)
	{
	if (!aData || aLen <= 0 || aLen > KAdspMaxBytes)
		return KErrArgument;
	TInt ch = (aChan == 1) ? gAdspChanQrtr : (aChan == 2) ? gAdspChanApr : 0;
	if (ch <= 0)
		return KErrNotReady;
	if (aChan == 2)
		{
		static TUint32 sAprTx = 0;
		if (++sAprTx <= 96)
			{
			if (aLen >= 20)
				{
				TUint32 op = (TUint32)aData[16] | ((TUint32)aData[17] << 8) | ((TUint32)aData[18] << 16) | ((TUint32)aData[19] << 24);
				Kern::Printf("[adsp-tx] ch=apr #%u len=%d op=0x%x", (unsigned)sAprTx, aLen, (unsigned)op);
				}
			else
				Kern::Printf("[adsp-tx] ch=apr #%u len=%d", (unsigned)sAprTx, aLen);
			}
		}
	return Glink_Send(ch, aData, aLen);
	}

TInt WcnAdsp_ChanRecv(TInt aChan, TUint8* aBuf, TInt aMaxLen)
	{
	TInt idx = aChan - 1;
	if (idx < 0 || idx > 1 || !aBuf || aMaxLen <= 0)
		return KErrArgument;
	NKern::FMWait(&gAdspLock);
	SAdspRing& ring = gAdspRings[idx];
	if (ring.iTail == ring.iHead)
		{
		NKern::FMSignal(&gAdspLock);
		return KErrNotReady;
		}
	TInt len = ring.iSize[ring.iTail];
	if (len > aMaxLen)
		{
		NKern::FMSignal(&gAdspLock);
		return KErrOverflow;
		}
	memcpy(aBuf, ring.iBuf[ring.iTail], len);
	ring.iTail = (ring.iTail + 1) % KAdspSlots;
	NKern::FMSignal(&gAdspLock);
	return len;
	}
