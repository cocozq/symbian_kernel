// SPDX-License-Identifier: Apache-2.0
// athena_wcn_services.cpp -- R19: QRTR firmware support services for KEY2 (athena, SDM660) WCN3990 W0/W1.
// Ported from reference/neohw (crates/hub/src/{locator,rmtfs,tftp,lib}.rs, crates/qrtr/src/qmi.rs,
// crates/wlfw/src/lib.rs) cross-checked against KEY2 OEM ACW142 drivers (wlan_firmware_service_v01.c,
// icnss.c: server-arrive order IND_REGISTER -> MSA_INFO -> MSA_READY -> CAP, WLAN_CFG + WLAN_MODE by client)
// and tree Pixel sdm670_assp/qcom_telhal.cpp (RmtfsMap / WlanMsa SCM permission assignment).
// Hard rules:
//   - Runs ONLY on the bring-up supervisor thread (never inside the GLINK DFC RX callback).
//   - RMTFS writes touch RAM images only (never microSD / internal eMMC). microSD /fw is read-only via WcnFw_*.
//   - TFTP windows pump via non-blocking TWcnQrtrTryFn so a missing large modem intent never stalls QRTR replies.

#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include <platform.h>
#include "board.h"
#include "../../sdm670_assp/qcom_scm.h"
#include "../../sdm670_assp/qcom_smem.h"
#include "../../sdm670_assp/qcom_smp2p.h"
#include "athena_wcn_services.h"

TInt WcnFw_Find(const char* aName, TUint64& aSize);
TInt WcnFw_ReadAt(TUint32 aIdx, TUint64 aOffset, TUint32 aLen, TUint8* aBuf);
TInt AthenaRpm_WifiPowerVote();	// athena_rpm.cpp: idempotent cached Wi-Fi LDOA + rf_clk1_pin votes

// Defined in athena_wcn3990.cpp: starts the WCN3990 CE/HTC/WMI data path on its own WlanCe DFC thread.
TInt Wcn3990_Start();

namespace
	{
	enum
		{
	KQrtrTypeData = 1,
	KPortRmtfs = 0x10, KPortLocator = 0x11, KPortTftp = 0x12, KPortMemshare = 0x13,
	KPortDiagCntl = 0x14, KPortDiagData = 0x15, KPortDiagDci = 0x16, KPortIpa = 0x17,
	KPortDms = 0x30, KPortUim = 0x31, KPortNas = 0x32, KPortPdc = 0x35, KPortWlfw = 0x26,
	KPortWlfw2 = 0x37,					// second WLFW client (cnss-daemon role); moved off 0x27 so MODEMD WMS can own 0x27
	KQmiRequest = 0, KQmiResponse = 2, KQmiIndication = 4
	};

// Shared RFS buffer size: modem maps partition sector N linearly at physAddr = buff_address + N*512 (observed:
// sector 1 -> buff+0x200, sector 2 -> buff+0x400, then bulk read sector 2 + 8190 sectors up to buff+0x400000).
// Fixed addresses failed for two different reasons: 0x85e00000+4MiB collides with SMEM at 0x86000000, and TZ
// refused Scm_AssignMem on 0x86200000 (removed-dma-pool for other VMs, tzLast=-2). Instead allocate a dedicated
// 4 MiB HLOS RAM chunk via AllocPhysicalRam (owned by HLOS in TZ by construction, like mss mdt buffer 0x8557d000)
// and use the exact CAF/MSS ownership transfer protocol proven on 0x8557d000 (src HLOS->dst {15,RW} and back).
const TUint32 KRmtfsSize = 0x00400000u;
const TUint32 KImgCap = 0x00400000u;
const TUint32 KMsaPhys = 0x85700000u, KMsaSize = 0x00100000u;
const TUint32 KVmWlan = 0x18u, KVmWlanCe = 0x19u;	// KEY2 secure_buffer.h: WLAN=24, WLAN_CE=25
const TUint32 KWlfwClientId = 0x4b4e454cu;		// "KNEL" (icnss.c WLFW_CLIENT_ID)
const TUint32 KWlfwCnssClientId = 0x444d4f4eu;		// cnss-daemon wlfw_send_ind_register_req: w10 = 0x444d4f4e

// WLFW message ids (KEY2 wlan_firmware_service_v01.h == ath10k qmi_wlfw_v01.h)
enum
	{
	KWIndRegister = 0x20, KWfwReadyInd = 0x21, KWlanMode = 0x22, KWlanCfg = 0x23,
	KWCap = 0x24, KWBdfDownload = 0x25, KWCalReport = 0x26,
	KWMsaReadyInd = 0x2b, KWMsaInfo = 0x2d, KWMsaReady = 0x2e,
	KWIni = 0x2f, KWDynamicFeatureMask = 0x3b
	};

	const TUint32 KBdfSegBytes = 6144;
	const TInt KBdfBufCap = 65536;
	const TInt KQmiBufCap = 7200;		// holds BDF segment (~6.2 KB) and WLAN_CFG (~560 B) with headroom
	const TUint32 KMaxBlksize = 8156;	// 32 (QRTR) + 4 (TFTP hdr) + 8156 = 8192 = GLINK 0x2000 limit

	// ------------------------------------------------------------------ primitives
	void Dmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	TUint16 Rd16(const TUint8* p) { return (TUint16)((TUint16)p[0] | ((TUint16)p[1] << 8)); }
	void Wr16(TUint8* p, TUint16 v) { p[0] = (TUint8)v; p[1] = (TUint8)(v >> 8); }
	TUint32 Rd32(const TUint8* p)
		{
		return (TUint32)p[0] | ((TUint32)p[1] << 8) | ((TUint32)p[2] << 16) | ((TUint32)p[3] << 24);
		}
	void Wr32(TUint8* p, TUint32 v)
		{
		p[0] = (TUint8)v; p[1] = (TUint8)(v >> 8); p[2] = (TUint8)(v >> 16); p[3] = (TUint8)(v >> 24);
		}
	void Wr64(TUint8* p, TUint64 v)
		{
		Wr32(p, (TUint32)v); Wr32(p + 4, (TUint32)(v >> 32));
		}
	TUint64 Rd64(const TUint8* p) { return (TUint64)Rd32(p) | ((TUint64)Rd32(p + 4) << 32); }
	TUint16 Be16(const TUint8* p) { return (TUint16)(((TUint16)p[0] << 8) | p[1]); }
	void WrBe16(TUint8* p, TUint16 v) { p[0] = (TUint8)(v >> 8); p[1] = (TUint8)v; }

	TInt AsciiCmp(const char* a, const char* b)
		{
		TInt i = 0;
		while (a[i] && b[i] && a[i] == b[i]) ++i;
		return (TInt)(TUint8)a[i] - (TInt)(TUint8)b[i];
		}

	void CopyStr(char* aDst, TInt aCap, const char* aSrc)
		{
		if (aCap <= 0) return;
		TInt i = 0;
		while (aSrc[i] && i < aCap - 1) { aDst[i] = aSrc[i]; ++i; }
		aDst[i] = 0;
		}

	void AsciiCopy(char* aDst, TInt aCap, const char* aSrc) { CopyStr(aDst, aCap, aSrc); }

	TInt StrLenK(const char* s)
		{
		TInt n = 0;
		while (s && s[n]) ++n;
		return n;
		}

	TInt SpanCmp(const TUint8* a, TInt aLen, const char* b)
		{
		TInt bl = 0;
		while (b[bl]) ++bl;
		if (aLen != bl)
			return -1;
		for (TInt i = 0; i < aLen; ++i)
			if (a[i] != (TUint8)b[i])
				return -1;
		return 0;
		}

	TBool SpanEqNoCase(const TUint8* a, TInt aLen, const char* b)
		{
		TInt bl = 0;
		while (b[bl]) ++bl;
		if (aLen != bl)
			return EFalse;
		for (TInt i = 0; i < aLen; ++i)
			{
			TUint8 x = a[i], y = (TUint8)b[i];
			if (x >= 'A' && x <= 'Z') x = (TUint8)(x + 32);
			if (y >= 'A' && y <= 'Z') y = (TUint8)(y + 32);
			if (x != y)
				return EFalse;
			}
		return ETrue;
		}

	TBool SpanPlainFile(const TUint8* s, TInt n, char* aOut, TInt aCap)
		{
		// basename for WcnFw_Find: [A-Za-z0-9_.-], no '..', not "." / "..", fits aOut (and WcnFw SafeBaseName < 64)
		if (n <= 0 || n > 60 || n >= aCap || (n == 1 && s[0] == '.'))
			return EFalse;
		for (TInt i = 0; i < n; ++i)
			{
			TUint8 c = s[i];
			if (c == '.' && i + 1 < n && s[i + 1] == '.')
				return EFalse;
			if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
				c == '_' || c == '-' || c == '.'))
				return EFalse;
			aOut[i] = (char)c;
			}
		aOut[n] = 0;
		return ETrue;
		}

	// Copy a TLV (or path) into a NUL-terminated printable C string for logging.
	void SafeLogStr(char* aDst, TInt aCap, const TUint8* aSrc, TInt aLen, TBool aStripNul)
		{
		if (aStripNul && aLen > 0 && aSrc[aLen - 1] == 0)
			--aLen;
		TInt n = Min(aLen, aCap - 1);
		for (TInt i = 0; i < n; ++i)
			{
			TUint8 c = aSrc[i];
			aDst[i] = (c >= 32 && c < 127) ? (char)c : '.';
			}
		aDst[n] = 0;
		}

	TUint64 SpanDec(const TUint8* s, TInt n, TBool& aOk)
		{
		aOk = EFalse;
		if (n <= 0 || n > 18)
			return 0;
		TUint64 v = 0;
		for (TInt i = 0; i < n; ++i)
			{
			if (s[i] < '0' || s[i] > '9')
				return 0;
			v = v * 10 + (TUint64)(s[i] - '0');
			}
		aOk = ETrue;
		return v;
		}

	TInt AppendDec(TUint8* aDst, TUint64 aVal)
		{
		TUint8 tmp[20];
		TInt n = 0;
		do { tmp[n++] = (TUint8)('0' + (aVal % 10)); aVal /= 10; } while (aVal);
		for (TInt i = 0; i < n; ++i)
			aDst[i] = tmp[n - 1 - i];
		return n;
		}

	// NUL-separated string view iterator over b[0..aLen)
	struct SStrIter
		{
		const TUint8* iB;
		TInt iLen;
		TInt iPos;
		};

	TBool NextStr(SStrIter& aIt, const TUint8*& aS, TInt& aN)
		{
		if (aIt.iPos > aIt.iLen)
			return EFalse;
		TInt p = aIt.iPos;
		if (p == aIt.iLen)
			{
			aIt.iPos = aIt.iLen + 1;
			aS = aIt.iB + p;
			aN = 0;
			return ETrue;
			}
		TInt e = p;
		while (e < aIt.iLen && aIt.iB[e] != 0)
			++e;
		aS = aIt.iB + p;
		aN = e - p;
		aIt.iPos = (e < aIt.iLen) ? e + 1 : aIt.iLen + 1;
		return ETrue;
		}

	TUint8* MapPersistent(TUint32 aPhys, TUint32 aSize, DPlatChunkHw*& aChunk)
		{
		aChunk = NULL;
		if ((aPhys & 0xfffu) != 0 || !aSize || (aSize & 0xfffu) != 0)
			return NULL;
		NKern::ThreadEnterCS();
		TInt r = DPlatChunkHw::New(aChunk, aPhys, aSize, EMapAttrSupRw | EMapAttrBufferedNC);
		NKern::ThreadLeaveCS();
		return r == KErrNone ? (TUint8*)aChunk->LinearAddress() : NULL;
		}

	// ------------------------------------------------------------------ QMI wire helpers
	struct SQmi
		{
		TUint8 iTy;
		TUint16 iTxn, iId;
		const TUint8* iBody;
		TInt iBodyLen;
		};

	TBool QmiParse(const TUint8* aBuf, TInt aSize, SQmi& aOut)
		{
		if (!aBuf || aSize < 7)
			return EFalse;
		TUint16 len = Rd16(aBuf + 5);
		if ((TInt)len + 7 > aSize)
			return EFalse;
		aOut.iTy = aBuf[0];
		aOut.iTxn = Rd16(aBuf + 1);
		aOut.iId = Rd16(aBuf + 3);
		aOut.iBody = aBuf + 7;
		aOut.iBodyLen = len;
		return ETrue;
		}

	const TUint8* QmiTlv(const SQmi& aM, TUint8 aTag, TInt& aLen)
		{
		aLen = 0;
		const TUint8* p = aM.iBody;
		TInt rem = aM.iBodyLen;
		while (rem >= 3)
			{
			TInt l = Rd16(p + 1);
			if (l > rem - 3)
				return NULL;
			if (p[0] == aTag)
				{
				aLen = l;
				return p + 3;
				}
			p += 3 + l;
			rem -= 3 + l;
			}
		return NULL;
		}

	TUint32 QmiU32(const SQmi& aM, TUint8 aTag, TUint32 aDef)
		{
		TInt n = 0;
		const TUint8* v = QmiTlv(aM, aTag, n);
		return (v && n >= 4) ? Rd32(v) : aDef;
		}

	struct SQmiB
		{
		TUint8* b;
		TInt n, cap;
		TBool ok;

		void Init(TUint8 aTy, TUint16 aTxn, TUint16 aId, TUint8* aBuf, TInt aCap)
			{
			b = aBuf; cap = aCap; ok = (aCap >= 7);
			n = ok ? 7 : 0;
			if (ok)
				{
				b[0] = aTy; Wr16(b + 1, aTxn); Wr16(b + 3, aId); Wr16(b + 5, 0);
				}
			}
		SQmiB& Tlv(TUint8 aTag, const TUint8* aVal, TInt aLen)
			{
			if (!ok || aLen < 0 || aLen > 0xffff || n + 3 + aLen > cap)
				{ ok = EFalse; return *this; }
			b[n++] = aTag; Wr16(b + n, (TUint16)aLen); n += 2;
			if (aLen)
				memcpy(b + n, aVal, aLen);
			n += aLen;
			return *this;
			}
		SQmiB& U8(TUint8 aTag, TUint8 aV) { return Tlv(aTag, &aV, 1); }
		SQmiB& U16(TUint8 aTag, TUint16 aV) { TUint8 v[2]; Wr16(v, aV); return Tlv(aTag, v, 2); }
		SQmiB& U32(TUint8 aTag, TUint32 aV) { TUint8 v[4]; Wr32(v, aV); return Tlv(aTag, v, 4); }
		SQmiB& U64(TUint8 aTag, TUint64 aV) { TUint8 v[8]; Wr64(v, aV); return Tlv(aTag, v, 8); }
		SQmiB& Result(TUint16 aErr)
			{
			TUint16 r = aErr ? 1 : 0;
			TUint8 v[4]; Wr16(v, r); Wr16(v + 2, aErr);
			return Tlv(2, v, 4);
			}
		TInt Finish()
			{
			if (!ok)
				return 0;
			Wr16(b + 5, (TUint16)(n - 7));
			return n;
			}
		};

	// ------------------------------------------------------------------ Locator (QMI service 64, port 0x11)
	struct SDomain { const char* iName; TUint32 iInstance; const char* iSvc1; const char* iSvc2; };
	// neohw locator.rs DOMAINS (Linux qcom_pd_mapper.c for sdm670, matches KEY2 wlan_pd domain/instance)
	const SDomain KDomains[] =
		{
		{ "msm/adsp/audio_pd",  74,  "avs/audio",          NULL },
		{ "msm/adsp/root_pd",   74,  NULL,                 NULL },
		{ "msm/cdsp/root_pd",   76,  NULL,                 NULL },
		{ "msm/modem/root_pd",  180, NULL,                 NULL },
		{ "msm/modem/wlan_pd",  180, "kernel/elf_loader", "wlan/fw" }
		};
	const TInt KNumDomains = sizeof(KDomains) / sizeof(KDomains[0]);

	void HandleLocator(const SQmi& aM, TUint32 aSrcNode, TUint32 aSrcPort, TUint32 aDstPort, TWcnQrtrSendFn aSend)
		{
		static TUint8 buf[1024];
		SQmiB r;
		r.Init(KQmiResponse, aM.iTxn, aM.iId, buf, sizeof(buf));
		if (aM.iId == 0x21)			// SERVREG_GET_DOMAIN_LIST_REQ
			{
			TInt nameLen = 0;
			const TUint8* name = QmiTlv(aM, 1, nameLen);
			TUint8 emptyName = 0;
			if (!name) { name = &emptyName; nameLen = 0; }
			if (nameLen > 0 && name[nameLen - 1] == 0)
				--nameLen;
			TUint32 offset = QmiU32(aM, 0x10, 0);

			TBool match[KNumDomains];
			TInt found = 0;
			for (TInt i = 0; i < KNumDomains; ++i)
				{
				TBool m = (KDomains[i].iSvc1 && SpanCmp(name, nameLen, KDomains[i].iSvc1) == 0) ||
					(KDomains[i].iSvc2 && SpanCmp(name, nameLen, KDomains[i].iSvc2) == 0);
				match[i] = m;
				if (m) ++found;
				}
			char nm[96];
			SafeLogStr(nm, sizeof(nm), name, nameLen, EFalse);
			Kern::Printf("[locator] domain query \"%s\" off=%u found=%d", nm, (unsigned)offset, found);

			// KEY2 stock pd-mapper keeps domain_list_valid=1 even when nothing matches:
			// it always emits TLV 0x12 (u8 count + entries, so empty list = 12 01 00 00).
			r.Result(0);
			r.U16(0x10, (TUint16)found);
			r.U16(0x11, 1);
		TUint8 list[600];
		list[0] = 0;		// list[0] = u8 count of entries included (must init: empty list = 12 01 00 00)
		TInt ln = 1;
			TInt idx = 0;
			for (TInt i = 0; i < KNumDomains; ++i)
				{
				if (!match[i]) continue;
				if (idx++ < (TInt)offset) continue;
				TInt nl = (TInt)StrLenK(KDomains[i].iName);
				if (ln + 1 + nl + 9 > (TInt)sizeof(list)) continue;
				list[ln++] = (TUint8)nl;
				memcpy(list + ln, KDomains[i].iName, nl); ln += nl;
				Wr32(list + ln, KDomains[i].iInstance); ln += 4;
				list[ln++] = 0;	// data_valid = 0
				Wr32(list + ln, 0); ln += 4;
				list[0]++;
				}
			r.Tlv(0x12, list, ln);
			}
		else if (aM.iId == 0x20)	// INDICATION_REGISTER
			r.Result(0);
		else if (aM.iId == 0x24)	// PFR
			r.Result(0);
		else
			r.Result(2);

		TInt len = r.Finish();
		if (len > 0)
			aSend(KQrtrTypeData, aDstPort, aSrcNode, aSrcPort, buf, len);
		}

	// ------------------------------------------------------------------ RMTFS (QMI service 14, port 0x10)
	// caller_id is an opaque slot index (0..4); paths 0..3 keep their existing indices and slot 4 is modem_tunning.
	// modem RFS loop (0xc09eccf8, table 0xc22b9948) requires fs1/fs2/fsg/tunning (indices 0..3 there) to succeed;
	// fsg_oem_1/2 (indices 5/6) are tolerated failures and refused by stock storage.c too. Writes go only to RAM.
	DPlatChunkHw* gImgChunks[5] = { NULL, NULL, NULL, NULL, NULL };
	TUint8* gImgLin[5] = { NULL, NULL, NULL, NULL, NULL };
	TUint32 gImgSize[5] = { 0, 0, 0, 0, 0 };
	DPlatChunkHw* gSharedChunk = NULL;
	TUint8* gSharedLin = NULL;
	TUint32 gSharedPhys = 0, gRmtfsReads = 0, gRmtfsWrites = 0;
	TBool gSharedWithModem = EFalse;

	const char* const KRmtfsPaths[5] = { "/boot/modem_fs1", "/boot/modem_fs2", "/boot/modem_fsg", "/boot/modem_fsc", "/boot/modem_tunning" };
	const char* const KRmtfsFiles[5] = { "modem_fs1.bin", "modem_fs2.bin", "modem_fsg.bin", "modem_fsc.bin", "modem_tunning.bin" };

	// Exclusive ownership hand-off identical to athena_mss.cpp AssignToSubsys / AssignToLinux (both verified r=0).
	TInt SharedGiveToModem()
		{
		Dmb();
		if (gSharedWithModem)
			return KErrNone;
		SScmVmPerm dst[1] = { { KScmVmidMssMsa, KScmPermRw } };
		TUint64 src = 1ull << KScmVmidHlos;
		TInt r = Scm_AssignMem(gSharedPhys, KRmtfsSize, src, dst, 1);
		Kern::Printf("[rmtfs] shared HLOS->MSS_MSA %x+%x r=%d tz=%d", gSharedPhys, KRmtfsSize, r, (int)Scm_LastError);
		if (r == KErrNone)
			gSharedWithModem = ETrue;
		return r;
		}

	TInt SharedTakeFromModem()
		{
		if (!gSharedWithModem)
			return KErrNone;
		SScmVmPerm dst[1] = { { KScmVmidHlos, KScmPermRwx } };
		TUint64 src = 1ull << KScmVmidMssMsa;
		TInt r = Scm_AssignMem(gSharedPhys, KRmtfsSize, src, dst, 1);
		Kern::Printf("[rmtfs] shared MSS_MSA->HLOS %x+%x r=%d tz=%d", gSharedPhys, KRmtfsSize, r, (int)Scm_LastError);
		if (r == KErrNone)
			gSharedWithModem = EFalse;
		Dmb();
		return r;
		}

	TInt InitRmtfs()
		{
		for (TInt i = 0; i < 5; ++i)
			{
			TUint64 fsize = 0;
			TInt idx = WcnFw_Find(KRmtfsFiles[i], fsize);
			if (idx < 0 || fsize == 0 || fsize > KImgCap)
				{
				Kern::Printf("[rmtfs] missing/invalid %s idx=%d size=%u", KRmtfsFiles[i], idx, (unsigned)fsize);
				return idx < 0 ? idx : KErrCorrupt;
				}
			TPhysAddr phys = 0;
			NKern::ThreadEnterCS();
			TInt r = Epoc::AllocPhysicalRam((TInt)KImgCap, phys, 12);
			NKern::ThreadLeaveCS();
			if (r != KErrNone || !phys || (TUint64)phys + KImgCap > 0x100000000ull)
				{
				Kern::Printf("[rmtfs] AllocPhysicalRam 4MiB for %s failed r=%d", KRmtfsFiles[i], r);
				return r != KErrNone ? r : KErrNoMemory;
				}
			TUint8* lin = MapPersistent((TUint32)phys, KImgCap, gImgChunks[i]);
			if (!lin)
				{
				Kern::Printf("[rmtfs] map image %d phys=%x failed", i, (unsigned)phys);
				return KErrNoMemory;
				}
			gImgLin[i] = lin;
			memclr(lin, KImgCap);
			r = WcnFw_ReadAt((TUint32)idx, 0, (TUint32)fsize, lin);
			if (r != KErrNone)
				{
				Kern::Printf("[rmtfs] read %s err=%d", KRmtfsFiles[i], r);
				return r;
				}
			gImgSize[i] = (TUint32)fsize;
			Dmb();
			Kern::Printf("[rmtfs] RAM image %d %s loaded %u bytes (phys %x lin %x)",
				i, KRmtfsFiles[i], (unsigned)fsize, (unsigned)phys, (unsigned)(TUint32)lin);
			}

		// Dedicated 4 MiB shared buffer allocated from HLOS RAM (TZ HLOS-owned), mapped NC for zero cache maintenance.
		TPhysAddr sphys = 0;
		NKern::ThreadEnterCS();
		TInt sr = Epoc::AllocPhysicalRam((TInt)KRmtfsSize, sphys, 12);
		NKern::ThreadLeaveCS();
		if (sr != KErrNone || !sphys || (sphys & 0xfffu) != 0 || (TUint64)sphys + KRmtfsSize > 0x100000000ull)
			{
			Kern::Printf("[rmtfs] shared AllocPhysicalRam 4MiB failed r=%d phys=%x", sr, (unsigned)sphys);
			return sr != KErrNone ? sr : KErrNoMemory;
			}
		gSharedPhys = (TUint32)sphys;
		gSharedLin = MapPersistent(gSharedPhys, KRmtfsSize, gSharedChunk);
		if (!gSharedLin)
			return KErrNoMemory;
		memclr(gSharedLin, KRmtfsSize);
		Dmb();
		TInt ar = SharedGiveToModem();
		if (ar != KErrNone)
			return ar;
		Kern::Printf("[rmtfs] dedicated shared 4MiB at phys %08x lin %x owned by MSS_MSA, ready to serve",
			(unsigned)gSharedPhys, (unsigned)gSharedLin);
		return KErrNone;
		}

	// ---------------- MCFG RAM pack (preloaded from microSD /fw/mcfgpk.bin before modem boot) ----------------
	// Stock maps /readonly/firmware/image/ -> /vendor/rfs/msm/mpss/readonly/firmware/image -> /vendor/firmware_mnt/image.
	// KEY2 modem MCFG requests modem_pr/mcfg/... subdirectories (.dig / .txt / .mbn, 188 files, ~6.93 MB). Pack format:
	// {u32 magic='MCFG'(0x4d434647), u32 count}, then count entries {u32 pathLen, u32 dataOff, u32 dataSize, u8 path[pathLen], pad4}.
	DPlatChunkHw* gPackChunk[2] = { NULL, NULL };
	TUint8* gPackLin[2] = { NULL, NULL };
	TUint32 gPackHalf[2] = { 0, 0 };
	TUint32 gPackSize = 0;

	TBool McfgPackReadRaw(TUint32 aOff, TUint32 aLen, TUint8* aDst)
		{
		if (!aDst || !gPackLin[0] || !gPackSize || aOff > gPackSize || aLen > gPackSize - aOff)
			return EFalse;
		TUint32 h0 = gPackHalf[0];
		if (aOff < h0)
			{
			TUint32 n = Min(aLen, h0 - aOff);
			memcpy(aDst, gPackLin[0] + aOff, n);
			aOff += n; aLen -= n; aDst += n;
			}
		if (aLen > 0)
			{
			if (!gPackLin[1] || aOff < h0)
				return EFalse;
			memcpy(aDst, gPackLin[1] + (aOff - h0), aLen);
			}
		return ETrue;
		}

	TBool ValidMcfgRelPath(const TUint8* s, TInt n)
		{
		const char* pre = "modem_pr/mcfg/";
		TInt pl = (TInt)StrLenK(pre);
		if (!s || n <= pl || n >= 120 || SpanCmp(s, pl, pre) != 0)
			return EFalse;
		for (TInt i = 0; i < n; ++i)
			{
			TUint8 c = s[i];
			if (c == '.' && i + 1 < n && s[i + 1] == '.') return EFalse;
			if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
				c == '_' || c == '.' || c == '-' || c == '/'))
				return EFalse;
			}
		return ETrue;
		}

	TBool FindMcfgPackFile(const TUint8* aRel, TInt aRelLen, TUint32& aOutOff, TUint32& aOutSize)
		{
		if (!gPackSize || gPackHalf[0] < 64 || !ValidMcfgRelPath(aRel, aRelLen))
			return EFalse;
		TUint32 count = Rd32(gPackLin[0] + 4);
		if (count > 1024) count = 1024;
		TUint32 pos = 8;
		for (TUint32 i = 0; i < count; ++i)
			{
			if (pos + 12 > gPackHalf[0])
				break;
			TUint8 eh[12];
			if (!McfgPackReadRaw(pos, 12, eh))
				break;
			TUint32 pl = Rd32(eh), doff = Rd32(eh + 4), dsz = Rd32(eh + 8);
			if (pl == 0 || pl >= 120 || pos + 12 + pl > gPackHalf[0] || (TUint64)doff + dsz > gPackSize)
				break;
			if ((TInt)pl == aRelLen)
				{
				TUint8 nameBuf[120];
				if (!McfgPackReadRaw(pos + 12, pl, nameBuf))
					break;
				TBool same = ETrue;
				for (TInt k = 0; k < aRelLen; ++k)
					{
					TUint8 x = aRel[k], y = nameBuf[k];
					if (x >= 'A' && x <= 'Z') x = (TUint8)(x + 32);
					if (y >= 'A' && y <= 'Z') y = (TUint8)(y + 32);
					if (x != y) { same = EFalse; break; }
					}
				if (same)
					{
					aOutOff = doff;
					aOutSize = dsz;
					return ETrue;
					}
				}
			pos += (12 + pl + 3u) & ~3u;
			}
		return EFalse;
		}

	TBool LoadMcfgPack()
		{
		const TUint32 KHalfCap = 4u * 1024u * 1024u;
		TUint64 fsize = 0;
		TInt idx = WcnFw_Find("mcfgpk.bin", fsize);
		if (idx < 0 || fsize < 64 || fsize > 2ull * KHalfCap)
			{
			Kern::Printf("[tftp] MCFG pack mcfgpk.bin unavailable idx=%d size=%u (subdir MCFG disabled)", idx, (unsigned)fsize);
			return EFalse;
			}
		for (TInt h = 0; h < 2; ++h)
			{
			TPhysAddr phys = 0;
			NKern::ThreadEnterCS();
			TInt r = Epoc::AllocPhysicalRam((TInt)KHalfCap, phys, 12);
			NKern::ThreadLeaveCS();
			if (r != KErrNone || !phys || (TUint64)phys + KHalfCap > 0x100000000ull)
				{
				Kern::Printf("[tftp] MCFG pack alloc half %d failed r=%d phys=%x", h, r, (unsigned)phys);
				gPackSize = 0;
				return EFalse;
				}
			gPackLin[h] = MapPersistent((TUint32)phys, KHalfCap, gPackChunk[h]);
			if (!gPackLin[h])
				{
				Kern::Printf("[tftp] MCFG pack map half %d failed phys=%x", h, (unsigned)phys);
				gPackSize = 0;
				return EFalse;
				}
			memclr(gPackLin[h], (TInt)KHalfCap);
			}
		TUint32 total = (TUint32)fsize;
		TUint32 first = (total < KHalfCap) ? total : KHalfCap;
		if (WcnFw_ReadAt((TUint32)idx, 0, first, gPackLin[0]) != KErrNone ||
			(total > KHalfCap && WcnFw_ReadAt((TUint32)idx, KHalfCap, total - KHalfCap, gPackLin[1]) != KErrNone))
			{
			Kern::Printf("[tftp] MCFG pack SD read failed size=%u", total);
			gPackSize = 0;
			return EFalse;
			}
		gPackHalf[0] = first;
		gPackHalf[1] = total - first;
		gPackSize = total;
		Dmb();
		TUint32 magic = Rd32(gPackLin[0]), cnt = Rd32(gPackLin[0] + 4);
		if (magic != 0x4d434647u || cnt == 0 || cnt > 1024)
			{
			Kern::Printf("[tftp] MCFG pack bad header magic=%x cnt=%u", magic, cnt);
			gPackSize = 0;
			return EFalse;
			}
		Kern::Printf("[tftp] MCFG pack loaded %u bytes in 2x4MiB RAM (%u files)", total, cnt);
		return ETrue;
		}

	void HandleRmtfs(const SQmi& aM, TUint32 aSrcNode, TUint32 aSrcPort, TUint32 aDstPort, TWcnQrtrSendFn aSend)
		{
		static TUint8 buf[512];
		SQmiB r;
		r.Init(KQmiResponse, aM.iTxn, aM.iId, buf, sizeof(buf));
		switch (aM.iId)
			{
			case 1:					// OPEN
				{
				TInt pl = 0;
				const TUint8* p = QmiTlv(aM, 1, pl);
				if (p && pl > 0 && p[pl - 1] == 0) --pl;
				TInt found = -1;
				if (p)
					for (TInt i = 0; i < 5; ++i)
						if (SpanCmp(p, pl, KRmtfsPaths[i]) == 0) { found = i; break; }
				char path[96];
				if (p) SafeLogStr(path, sizeof(path), p, pl, EFalse); else path[0] = 0;
				if (found >= 0)
					{
					Kern::Printf("[rmtfs] open \"%s\" -> caller %d (imgSize=%u)", path, found, gImgSize[found]);
					r.Result(0).U32(0x10, (TUint32)found);
					}
				else
					{
					Kern::Printf("[rmtfs] open \"%s\" REFUSED", path);
					r.Result(1);
					}
				break;
				}
			case 2:					// CLOSE
				r.Result(0);
				break;
			case 4:					// ALLOC_BUF
				Kern::Printf("[rmtfs] alloc buf req size=%u -> phys %08x (len %x)", QmiU32(aM, 2, 0), (unsigned)gSharedPhys, (unsigned)KRmtfsSize);
				r.Result(0).U64(0x10, (TUint64)gSharedPhys);
				break;
			case 5:					// GET_DEV_ERROR
				r.Result(0).U8(0x10, 0);
				break;
			case 3:					// RW_IOVEC
				{
				TUint32 caller = QmiU32(aM, 1, 0xffffffffu);
				TInt wl = 0, ll = 0;
				const TUint8* wp = QmiTlv(aM, 2, wl);
				const TUint8* list = QmiTlv(aM, 3, ll);
				TBool write = (wp && wl >= 1 && wp[0] != 0);
				if (!wp || wl < 1 || caller >= 5 || !list || ll < 1)
					{
					r.Result(2);	// ERR_MALFORMED
					Kern::Printf("[rmtfs] RW_IOVEC malformed caller=%u", caller);
					break;
					}
				TInt n = list[0];
				if (ll < 1 + 12 * n)
					{
					r.Result(2);
					Kern::Printf("[rmtfs] RW_IOVEC truncated list len=%d n=%d", ll, n);
					break;
					}
				// Pre-validate all entries (pure arithmetic, shared buffer not touched) so we only toggle
				// TZ ownership when we are actually going to read/write the shared buffer.
				TUint16 err = 0;
				for (TInt e = 0; e < n; ++e)
					{
					const TUint8* ent = list + 1 + 12 * e;
					TUint32 sector = Rd32(ent), physAddr = Rd32(ent + 4), count = Rd32(ent + 8);
					TUint64 start = (TUint64)sector * 512u, len = (TUint64)count * 512u;
					if (physAddr < gSharedPhys || (TUint64)(physAddr - gSharedPhys) + len > KRmtfsSize ||
						start + len > KImgCap)
						{
						Kern::Printf("[rmtfs] iovec OUT OF RANGE caller=%u sector=%u cnt=%u phys=%08x start=%x len=%x",
							caller, sector, count, physAddr, (unsigned)start, (unsigned)len);
						err = 1;	// ERR_INTERNAL
						break;
						}
					}
				if (err == 0)
					SharedTakeFromModem();
				TUint32 totSectors = 0;
				for (TInt e = 0; err == 0 && e < n; ++e)
					{
					const TUint8* ent = list + 1 + 12 * e;
					TUint32 sector = Rd32(ent), physAddr = Rd32(ent + 4), count = Rd32(ent + 8);
					totSectors += count;
					TUint32 start = sector * 512u, len = count * 512u, off = physAddr - gSharedPhys;
					if (write)
						{
						// modem wrote into shared buffer -> copy into RAM image (grow logical size like rmtfs.rs)
						if (start + len > gImgSize[caller])
							{
							if (gImgSize[caller] < start)
								memclr(gImgLin[caller] + gImgSize[caller], (TInt)(start - gImgSize[caller]));
							gImgSize[caller] = start + len;
							}
						memcpy(gImgLin[caller] + start, gSharedLin + off, (TInt)len);
						++gRmtfsWrites;
						}
					else
						{
						// read RAM image -> shared buffer (zero-pad past logical image size)
						TUint32 avail = (start < gImgSize[caller]) ? (gImgSize[caller] - start) : 0;
						TUint32 c = Min(len, avail);
						if (c)
							memcpy(gSharedLin + off, gImgLin[caller] + start, (TInt)c);
						if (c < len)
							memclr(gSharedLin + off + c, (TInt)(len - c));
						++gRmtfsReads;
						}
					if (n <= 4)
						Kern::Printf("[rmtfs] %s %s sec=%u+%u @buf+%x", write ? "write" : "read",
							KRmtfsPaths[caller], sector, count, off);
					}
				if (err == 0)
					SharedGiveToModem();
				Dmb();
				if (n > 4)
					Kern::Printf("[rmtfs] %s %s entries=%d totSec=%u -> err=%u", write ? "write" : "read",
						KRmtfsPaths[caller], n, totSectors, (unsigned)err);
				r.Result(err);
				break;
				}
			default:
				r.Result(2);
				break;
			}
		TInt len = r.Finish();
		if (len > 0)
			aSend(KQrtrTypeData, aDstPort, aSrcNode, aSrcPort, buf, len);
		}

	// ------------------------------------------------------------------ TFTP over QRTR (service 4096)
	// Active windows store block-index ranges only and build each DATA block on demand from /fw (or a saved RAM
	// file) into one shared scratch buffer; pump() pops via non-blocking TrySend until intents run out.
	const TInt KMaxReaders = 8, KMaxWriters = 4, KRamFileCap = 65536;
	const TInt KTftpBlockCap = 4 + (TInt)KMaxBlksize;

	struct SReader
		{
		TBool iUsed;
		TUint32 iPort, iPeerNode, iPeerPort;
		TInt iFwIdx;			// >= 0: WcnFw index; -1: saved RAM file slot iRamSlot; -2: MCFG RAM pack at iPackOff
		TInt iRamSlot;
		TUint32 iPackOff;
		TUint64 iFileSize, iRsize, iSeek;
		TUint32 iBlksize, iWsize;
		TUint64 iWinNext, iWinEnd;
		TUint32 iWindowCount;
		char iName[96];
		};

	struct SWriter
		{
		TBool iUsed;			// currently receiving DATA blocks
		TBool iSaved;			// iData holds a completed RAM file for later /readwrite/ RRQ
		TUint32 iPort, iPeerNode, iPeerPort;
		TUint32 iBlksize;
		TUint16 iNext;
		TUint32 iLen;
		char iName[96];
		TUint8 iData[KRamFileCap];
		};

	SReader gReaders[KMaxReaders];
	SWriter gWriters[KMaxWriters];
	TUint8 gTftpScratch[KTftpBlockCap] __attribute__((aligned(4)));
	TUint32 gNextTftpPort = 0x100;
	TUint32 gTftpReadsDone = 0, gTftpBlocksSent = 0, gTftpTxRefused = 0, gTftpWritesDone = 0;

	TInt FindRamFile(const char* aPath)
		{
		for (TInt i = 0; i < KMaxWriters; ++i)
			if (gWriters[i].iSaved && !gWriters[i].iUsed && AsciiCmp(gWriters[i].iName, aPath) == 0)
				return i;
		return -1;
		}

	void TftpError(TUint8* aBuf, TInt& aOutLen, TUint16 aCode, const char* aMsg)
		{
		WrBe16(aBuf, 5);
		WrBe16(aBuf + 2, aCode);
		TInt n = (TInt)StrLenK(aMsg);
		memcpy(aBuf + 4, aMsg, n);
		aBuf[4 + n] = 0;
		aOutLen = 4 + n + 1;
		}

	// Reads block `index` of reader `r` into gTftpScratch[0..] (payload is 4+bytes). Returns payload length or -1 on read error.
	TInt BuildReaderBlock(const SReader& r, TUint64 aIndex)
		{
		TUint8* out = gTftpScratch;
		WrBe16(out, 3);
		WrBe16(out + 2, (TUint16)((aIndex + 1) & 0xffff));
		TUint64 at = r.iSeek + aIndex * (TUint64)r.iBlksize;
		TUint64 avail = (at < r.iFileSize) ? (r.iFileSize - at) : 0;
		TUint32 want = (avail < (TUint64)r.iBlksize) ? (TUint32)avail : r.iBlksize;
		TUint32 got = 0;
		if (want > 0)
			{
			if (r.iFwIdx == -2)
				{
				TUint64 fAt = (TUint64)r.iPackOff + at;
				if (fAt > 0xffffffffull || fAt + want > gPackSize ||
					!McfgPackReadRaw((TUint32)fAt, want, out + 4))
					return -1;
				got = want;
				}
			else if (r.iFwIdx >= 0)
				{
				TInt rr = WcnFw_ReadAt((TUint32)r.iFwIdx, at, want, out + 4);
				if (rr != KErrNone)
					return -1;
				got = want;		// WcnFw_ReadAt is all-or-error inside [0, fileSize)
				}
			else
				{
				const TUint8* ram = gWriters[r.iRamSlot].iData;
				memcpy(out + 4, ram + at, want);
				got = want;
				}
			}
		TUint64 limit = ((aIndex + 1) * (TUint64)r.iBlksize > r.iRsize) ? (r.iRsize % r.iBlksize) : 0;
		if (limit != 0 && limit > got)
			return -1;	// tqftpserv: fewer bytes than modem's rsize remainder -> "Read error"
		TUint32 n = (limit != 0) ? (TUint32)limit : got;
		return 4 + (TInt)n;
		}

	// Pumps unsent window blocks via non-blocking aTry. `maxBlocksPerReader` bounds each reader per call.
	void PumpTftp(TWcnQrtrSendFn aSend, TWcnQrtrTryFn aTry, TUint32 aMaxPerReader)
		{
		for (TInt i = 0; i < KMaxReaders; ++i)
			{
			SReader& r = gReaders[i];
			if (!r.iUsed)
				continue;
			TUint32 budget = aMaxPerReader;
			while (r.iUsed && r.iWinNext < r.iWinEnd && budget > 0)
				{
				TUint64 index = r.iWinNext;
				TInt plen = BuildReaderBlock(r, index);
				if (plen < 0)
					{
					Kern::Printf("[tftp] READ ERROR %s block %u (offset %u)", r.iName,
						(unsigned)(index + 1), (unsigned)(r.iSeek + index * r.iBlksize));
					TUint8 errb[64]; TInt elen = 0;
					TftpError(errb, elen, 0, "Read error");
					aSend(KQrtrTypeData, r.iPort, r.iPeerNode, r.iPeerPort, errb, elen);
					r.iUsed = EFalse;
					break;
					}
				TInt sr = aTry(KQrtrTypeData, r.iPort, r.iPeerNode, r.iPeerPort, gTftpScratch, plen);
				if (sr != KErrNone)
					{
					++gTftpTxRefused;
					break;	// keep iWinNext; retried on the next Tick (TrySend throttles RX_INTENT_REQ at 50 ms)
					}
				++gTftpBlocksSent;
				--budget;
				++r.iWinNext;
				// tftp.rs reader(): the window stops right after the block covering rsize
				if ((index + 1) * (TUint64)r.iBlksize > r.iRsize)
					r.iWinNext = r.iWinEnd;
				}
			}
		}

	void HandleTftp(const TUint8* aData, TInt aSize, TUint32 aSrcNode, TUint32 aSrcPort, TUint32 aDstPort,
		TWcnQrtrSendFn aSend, TWcnQrtrTryFn aTry)
		{
		if (!aData || aSize < 2)
			return;

		// 1) packet on an active reader's transfer port (neohw matches r.port == dstPort && r.peer == from)
		for (TInt i = 0; i < KMaxReaders; ++i)
			{
			SReader& r = gReaders[i];
			if (r.iUsed && r.iPort == aDstPort && r.iPeerNode == aSrcNode && r.iPeerPort == aSrcPort)
				{
				if (aSize < 4)
					return;
				TUint16 op = Be16(aData);
				if (op == 5)		// ERROR (incl. ERROR(8, "End of Transfer") after a size query)
					{
					Kern::Printf("[tftp] read of %s finished by modem ERROR(%u) blocksSent=%u",
						r.iName, Be16(aData + 2), (unsigned)r.iWindowCount);
					r.iUsed = EFalse;
					++gTftpReadsDone;
					return;
					}
				if (op != 4)		// not ACK
					{
					TUint8 errb[64]; TInt elen = 0;
					TftpError(errb, elen, 4, "Expected ACK opcode");
					aSend(KQrtrTypeData, r.iPort, aSrcNode, aSrcPort, errb, elen);
					r.iUsed = EFalse;
					return;
					}
				TUint32 last = Be16(aData + 2);
				if ((TUint64)last * r.iBlksize > r.iRsize)
					{
					Kern::Printf("[tftp] read of %s complete (last=%u)", r.iName, (unsigned)last);
					r.iUsed = EFalse;
					++gTftpReadsDone;
					return;
					}
				r.iWinNext = last;
				r.iWinEnd = (TUint64)last + r.iWsize;
				Kern::Printf("[tftp] ACK %u for %s -> window [%u..%u) blksize=%u", (unsigned)last,
					r.iName, (unsigned)r.iWinNext, (unsigned)r.iWinEnd, (unsigned)r.iBlksize);
				// window replaces whatever was still unsent from an older window; pump as intents allow
				PumpTftp(aSend, aTry, 16);
				return;
				}
			}

		// 2) packet on a WRQ transfer port (neohw matches t.port == dstPort)
		for (TInt i = 0; i < KMaxWriters; ++i)
			{
			SWriter& t = gWriters[i];
			if (t.iUsed && t.iPort == aDstPort)
				{
				if (aSize < 4)
					return;
				TUint16 op = Be16(aData), blk = Be16(aData + 2);
				TUint8 rep[4];
				if (op == 3 && blk == t.iNext)
					{
					TUint32 n = (TUint32)(aSize - 4);
					TUint32 c = Min(n, (TUint32)(KRamFileCap - t.iLen));
					if (c)
						memcpy(t.iData + t.iLen, aData + 4, c);
					t.iLen += c;
					t.iNext = (TUint16)(t.iNext + 1);
					WrBe16(rep, 4); WrBe16(rep + 2, blk);
					aSend(KQrtrTypeData, t.iPort, aSrcNode, aSrcPort, rep, 4);
					if (n < t.iBlksize)
						{
						t.iUsed = EFalse;
						t.iSaved = ETrue;
						++gTftpWritesDone;
						Kern::Printf("[tftp] write of %s done: %u bytes kept in RAM", t.iName, t.iLen);
						}
					}
				else if (op == 3)
					{
					WrBe16(rep, 4); WrBe16(rep + 2, (TUint16)(t.iNext - 1));
					aSend(KQrtrTypeData, t.iPort, aSrcNode, aSrcPort, rep, 4);
					}
				else if (op == 5)
					{
					Kern::Printf("[tftp] WRQ on %s cancelled by modem ERROR(%u)", t.iName, Be16(aData + 2));
					t.iUsed = EFalse;
					}
				return;
				}
			}

		// 3) request on the TFTP service port 0x12
		if (aDstPort != KPortTftp)
			return;
		TUint16 op = Be16(aData);
		if (op != 1 && op != 2)		// neither RRQ nor WRQ
			{
			if (op == 3 || op == 4 || op == 5 || op == 6)
				{
				// late/duplicate packet for a finished transfer: ignore quietly
				return;
				}
			TUint8 errb[64]; TInt elen = 0;
			TftpError(errb, elen, 4, "Illegal TFTP operation");
			aSend(KQrtrTypeData, KPortTftp, aSrcNode, aSrcPort, errb, elen);
			return;
			}

		SStrIter it = { aData + 2, aSize - 2, 0 };
		const TUint8 *segs[24];
		TInt lens[24];
		TInt nseg = 0;
		const TUint8* s; TInt sn;
		while (nseg < 24 && NextStr(it, s, sn))
			{ segs[nseg] = s; lens[nseg] = sn; ++nseg; }

		char nameStr[96];
		SafeLogStr(nameStr, sizeof(nameStr), nseg > 0 ? segs[0] : (const TUint8*)"", nseg > 0 ? lens[0] : 0, EFalse);

		if (op == 1)	// RRQ
			{
			TBool isOctet = (nseg > 1 && SpanEqNoCase(segs[1], lens[1], "octet"));
			TInt fwIdx = -1, ramSlot = -1;
			TUint32 packOffFound = 0, packSizeFound = 0;
			TUint64 fileSize = 0;
			char base[64], pathKey[96];
			pathKey[0] = 0;
			base[0] = 0;
			TBool pathOk = EFalse;

			if (isOctet && nseg >= 1)
				{
				const TUint8* nm = segs[0]; TInt nl = lens[0];
				const char* rwP = "/readwrite/";
				const char* vP = "/readonly/vendor/firmware/";
				const char* fP = "/readonly/firmware/image/";
				const char* mP = "/readonly/vendor/firmware_mnt/image/";
				TInt rwl = (TInt)StrLenK(rwP);
				if (nl > rwl && SpanCmp(nm, rwl, rwP) == 0)
					{
					// RAM file written earlier by the modem: reject ".." anywhere and keep the full key
					TBool hasDots = EFalse;
					for (TInt k = 0; k + 1 < nl; ++k)
						if (nm[k] == '.' && nm[k + 1] == '.') hasDots = ETrue;
					if (!hasDots && nl < (TInt)sizeof(pathKey))
						{
						memcpy(pathKey, nm, nl); pathKey[nl] = 0;
						ramSlot = FindRamFile(pathKey);
						if (ramSlot >= 0)
							{
							fileSize = gWriters[ramSlot].iLen;
							pathOk = ETrue;
							}
						}
					}
				else
					{
					const char* pre = NULL;
					TInt pl = 0;
					if (nl >= (TInt)StrLenK(vP) && SpanCmp(nm, (TInt)StrLenK(vP), vP) == 0) { pre = vP; pl = (TInt)StrLenK(vP); }
					else if (nl >= (TInt)StrLenK(mP) && SpanCmp(nm, (TInt)StrLenK(mP), mP) == 0) { pre = mP; pl = (TInt)StrLenK(mP); }
					else if (nl >= (TInt)StrLenK(fP) && SpanCmp(nm, (TInt)StrLenK(fP), fP) == 0) { pre = fP; pl = (TInt)StrLenK(fP); }
					if (pre && SpanPlainFile(nm + pl, nl - pl, base, sizeof(base)))
						{
						fwIdx = WcnFw_Find(base, fileSize);
						if (fwIdx >= 0 && fileSize <= 0xffffffffull)
							{
							pathOk = ETrue;
							AsciiCopy(nameStr, sizeof(nameStr), base);
							}
						}
					else if (pre == fP && FindMcfgPackFile(nm + pl, nl - pl, packOffFound, packSizeFound))
						{
						// MCFG subdirectory file (modem_pr/mcfg/...) served from the preloaded RAM pack.
						fwIdx = -2;
						fileSize = packSizeFound;
						pathOk = ETrue;
						SafeLogStr(nameStr, sizeof(nameStr), nm + pl, nl - pl, EFalse);
						}
					}
				}

			// Option name/value pairs (index 2 onward, stopping at an empty key string)
			TUint32 blksize = 512, wsize = 1;
			TUint64 rsize = 0, seek = 0;
			TBool hasSeek = EFalse, tsize = EFalse, hasTimeout = EFalse, options = EFalse, optOk = ETrue;
			TUint32 timeoutms = 0;
			for (TInt i = 2; i + 1 < nseg && lens[i] > 0; i += 2)
				{
				options = ETrue;
				const TUint8* k = segs[i]; TInt kl = lens[i];
				const TUint8* v = segs[i + 1]; TInt vl = lens[i + 1];
				TBool numOk = EFalse;
				if (SpanCmp(k, kl, "blksize") == 0)
					{
					TUint64 n = SpanDec(v, vl, numOk);
					if (!numOk || n < 8 || n > 65464) { optOk = EFalse; break; }
					blksize = (TUint32)(n > KMaxBlksize ? KMaxBlksize : n);
					}
				else if (SpanCmp(k, kl, "wsize") == 0)
					{
					TUint64 n = SpanDec(v, vl, numOk);
					if (!numOk || n < 1 || n > 65535) { optOk = EFalse; break; }
					wsize = (TUint32)n;
					}
				else if (SpanCmp(k, kl, "rsize") == 0)
					{
					TUint64 n = SpanDec(v, vl, numOk);
					if (!numOk || n == 0) { optOk = EFalse; break; }
					rsize = n;
					}
				else if (SpanCmp(k, kl, "seek") == 0)
					{
					TUint64 n = SpanDec(v, vl, numOk);
					if (!numOk) { optOk = EFalse; break; }
					seek = n; hasSeek = ETrue;
					}
				else if (SpanCmp(k, kl, "timeoutms") == 0)
					{
					TUint64 n = SpanDec(v, vl, numOk);
					if (!numOk) { optOk = EFalse; break; }
					timeoutms = (TUint32)n; hasTimeout = ETrue;
					}
				else if (SpanCmp(k, kl, "tsize") == 0)
					tsize = ETrue;
				}

			if (!pathOk || !optOk)
				{
				Kern::Printf("[tftp] REFUSED RRQ \"%s\" (pathOk=%d optOk=%d)", nameStr, (TInt)pathOk, (TInt)optOk);
				TUint8 errb[64]; TInt elen = 0;
				TftpError(errb, elen, 1, "File not found");
				aSend(KQrtrTypeData, KPortTftp, aSrcNode, aSrcPort, errb, elen);
				return;
				}

			TInt slot = -1;
			for (TInt k = 0; k < KMaxReaders; ++k)
				if (!gReaders[k].iUsed) { slot = k; break; }
			static TInt sReaderRR = 0;
			if (slot < 0)
				slot = (sReaderRR++) % KMaxReaders;
			SReader& r = gReaders[slot];
			memclr(&r, sizeof(r));
			TUint32 port = gNextTftpPort++;
			if (port < 0x100u || port == 0xfffffffeu) port = gNextTftpPort = 0x100;
			r.iUsed = ETrue;
			r.iPort = port;
			r.iPeerNode = aSrcNode;
			r.iPeerPort = aSrcPort;
			r.iFwIdx = fwIdx;
			r.iRamSlot = ramSlot;
			r.iPackOff = packOffFound;
			r.iFileSize = fileSize;
			r.iRsize = rsize;
			r.iSeek = seek;
			r.iBlksize = blksize;
			r.iWsize = wsize;
			if (pathKey[0]) CopyStr(r.iName, sizeof(r.iName), pathKey);
			else CopyStr(r.iName, sizeof(r.iName), nameStr);

			Kern::Printf("[tftp] RRQ \"%s\" size=%u blksize=%u wsize=%u rsize=%u port=%x",
				r.iName, (unsigned)fileSize, (unsigned)blksize, (unsigned)wsize, (unsigned)rsize, (unsigned)port);

			if (!options)
				{
				TInt plen = BuildReaderBlock(r, 0);
				if (plen < 0)
					{
					r.iUsed = EFalse;
					TUint8 errb[64]; TInt elen = 0;
					TftpError(errb, elen, 0, "Read error");
					aSend(KQrtrTypeData, port, aSrcNode, aSrcPort, errb, elen);
					}
				else
					aSend(KQrtrTypeData, port, aSrcNode, aSrcPort, gTftpScratch, plen);
				return;
				}

			// OACK in tqftpserv's order: blksize, timeoutms, tsize, wsize, rsize, seek
			TUint8 oack[512];
			TInt on = 2;
			WrBe16(oack, 6);
			struct { const char* k; TUint64 v; } opts[6];
			TInt nopts = 0;
			opts[nopts].k = "blksize"; opts[nopts++].v = blksize;
			if (hasTimeout) { opts[nopts].k = "timeoutms"; opts[nopts++].v = timeoutms; }
			if (tsize) { opts[nopts].k = "tsize"; opts[nopts++].v = fileSize; }
			opts[nopts].k = "wsize"; opts[nopts++].v = wsize;
			if (rsize != 0) { opts[nopts].k = "rsize"; opts[nopts++].v = rsize; }
			if (hasSeek) { opts[nopts].k = "seek"; opts[nopts++].v = seek; }
			for (TInt o = 0; o < nopts; ++o)
				{
				TInt kl = (TInt)StrLenK(opts[o].k);
				memcpy(oack + on, opts[o].k, kl); on += kl;
				oack[on++] = 0;
				on += AppendDec(oack + on, opts[o].v);
				oack[on++] = 0;
				}
			aSend(KQrtrTypeData, port, aSrcNode, aSrcPort, oack, on);
			return;
			}

		// op == 2: WRQ (kept in a RAM file slot, never written to SD/eMMC)
		{
		static TUint8 first[1024];
		TInt on = 2;
		WrBe16(first, 6);		// tentatively OACK; replaced by ACK(0) if no options were echoed
		TUint32 blksize = 512;
		TBool hasUnlink = EFalse, unlinkBad = EFalse;
		for (TInt i = 2; i + 1 < nseg && lens[i] > 0; i += 2)
			{
			const TUint8* k = segs[i]; TInt kl = lens[i];
			const TUint8* v = segs[i + 1]; TInt vl = lens[i + 1];
			char kbuf[24];
			SafeLogStr(kbuf, sizeof(kbuf), k, kl, EFalse);
			Kern::Printf("[tftp] WRQ opt \"%s\" len=%d (vlen=%d)", kbuf, kl, vl);
			if (SpanCmp(k, kl, "blksize") == 0)
				{
				TBool ok = EFalse;
				TUint64 n = SpanDec(v, vl, ok);
				blksize = (ok && n >= 8 && n <= KMaxBlksize) ? (TUint32)n : 512;
				memcpy(first + on, k, kl); on += kl; first[on++] = 0;
				on += AppendDec(first + on, blksize); first[on++] = 0;
				}
			else if (SpanCmp(k, kl, "wsize") == 0)
				{
				const char* w1 = "wsize"; const char* one = "1";
				memcpy(first + on, w1, 5); on += 5; first[on++] = 0;
				memcpy(first + on, one, 1); on += 1; first[on++] = 0;
				}
			else if (SpanCmp(k, kl, "tsize") == 0 || SpanCmp(k, kl, "timeoutms") == 0)
				{
				if (on + kl + vl + 2 < (TInt)sizeof(first))
					{
					memcpy(first + on, k, kl); on += kl; first[on++] = 0;
					memcpy(first + on, v, vl); on += vl; first[on++] = 0;
					}
				}
			else if (SpanCmp(k, kl, "unlink") == 0)
				{
				TBool ok = EFalse;
				(void)SpanDec(v, vl, ok);
				hasUnlink = ETrue;
				if (!ok) unlinkBad = ETrue;
				}
			}

		// Qualcomm tftp_server.c unlink option (0x17d80): WRQ-only, deletes file (ENOENT counts as success)
		// and replies with OACK containing "unlink" = 0 (never bare ACK(0)), without opening a writer stream.
		if (hasUnlink)
			{
			const TUint8* nm = segs[0]; TInt nl = lens[0];
			const char* rwP = "/readwrite/";
			TInt rwl = (TInt)StrLenK(rwP);
			char upath[96];
			upath[0] = 0;
			TBool okPath = !unlinkBad && nl > rwl && nl < (TInt)sizeof(upath) && SpanCmp(nm, rwl, rwP) == 0;
			for (TInt k = 0; okPath && k + 1 < nl; ++k)
				if (nm[k] == '.' && nm[k + 1] == '.') okPath = EFalse;
			if (!okPath)
				{
				Kern::Printf("[tftp] refused invalid unlink WRQ \"%s\" (unlinkBad=%d)", nameStr, (TInt)unlinkBad);
				TUint8 errb[64]; TInt elen = 0;
				TftpError(errb, elen, 4, "Invalid unlink request");
				aSend(KQrtrTypeData, KPortTftp, aSrcNode, aSrcPort, errb, elen);
				return;
				}
			memcpy(upath, nm, nl); upath[nl] = 0;
			TInt removed = 0;
			for (TInt k = 0; k < KMaxWriters; ++k)
				if (AsciiCmp(gWriters[k].iName, upath) == 0)
					{
					gWriters[k].iUsed = EFalse;
					gWriters[k].iSaved = EFalse;
					gWriters[k].iLen = 0;
					++removed;
					}
			if (on + 11 < (TInt)sizeof(first))
				{
				const char* uk = "unlink";
				memcpy(first + on, uk, 7); on += 7;
				first[on++] = '0'; first[on++] = 0;
				}
			TUint32 port = gNextTftpPort++;
			if (port < 0x100u || port == 0xfffffffeu) port = gNextTftpPort = 0x100;
			Kern::Printf("[tftp] unlink \"%s\" removedSlots=%d -> OACK (%d bytes) port=%x", upath, removed, on, (unsigned)port);
			aSend(KQrtrTypeData, port, aSrcNode, aSrcPort, first, on);
			return;
			}

		if (on == 2)
			{ WrBe16(first, 4); WrBe16(first + 2, 0); on = 4; }

		TInt wslot = -1;
		for (TInt k = 0; k < KMaxWriters; ++k)
			if (!gWriters[k].iUsed) { wslot = k; break; }
		static TInt sWriterRR = 0;
		if (wslot < 0)
			wslot = (sWriterRR++) % KMaxWriters;
		SWriter& t = gWriters[wslot];
		t.iUsed = ETrue;
		t.iSaved = EFalse;
		t.iLen = 0;
		t.iNext = 1;
		t.iBlksize = blksize;
		TUint32 port = gNextTftpPort++;
		if (port < 0x100u || port == 0xfffffffeu) port = gNextTftpPort = 0x100;
		t.iPort = port;
		t.iPeerNode = aSrcNode;
		t.iPeerPort = aSrcPort;
		CopyStr(t.iName, sizeof(t.iName), nameStr);
		Kern::Printf("[tftp] WRQ \"%s\" blksize=%u port=%x", t.iName, (unsigned)blksize, (unsigned)port);
		aSend(KQrtrTypeData, port, aSrcNode, aSrcPort, first, on);
		}
	}

	// ------------------------------------------------------------------ WLFW client #1: icnss role (QMI service 69, local QRTR port KPortWlfw)
	enum EWlfwState
		{
		ESWIdle = 0, ESWIndReg, ESWMsaInfo, ESWMsaReady, ESWCap, ESWDynFeatureMask, ESWWaitMsaInd,
		ESWBdf, ESWCalReport, ESWWaitFwReady, ESWIni, ESWCfg, ESWMode, ESWReady, ESWFailed,
		ESWWaitCnssReg
		};

	TUint8 gWlfwState = ESWIdle;
	TUint16 gWlfwNextTxn = 0, gWlfwCurTxn = 0;
	TUint32 gWlfwNode = 0, gWlfwPort = 0;
	TBool gWlfwServerUp = EFalse, gWlfwMsaInd = EFalse, gWlfwFwInd = EFalse;
	TBool gWlfwAIndRegDone = EFalse, gWlfwBIndRegDone = EFalse;
	TUint8 gWlfwLastReq[KQmiBufCap];
	TInt gWlfwLastReqLen = 0;
	TUint32 gWlfwReqTick = 0, gWlfwRetryCount = 0, gWlfwFwWaitTick = 0;
	TBool gWlfwProbeSent = EFalse;
	TUint32 gWlfwBoardId = 0, gWlfwChipId = 0, gWlfwFwVer = 0;
	TUint8 gBdfBuf[KBdfBufCap] __attribute__((aligned(4)));
	TUint32 gBdfSize = 0, gBdfNextSeg = 0;

	const char* WlfwStateName(TUint8 s)
		{
		switch (s)
			{
			case ESWIdle: return "Idle";
			case ESWIndReg: return "IndReg";
			case ESWMsaInfo: return "MsaInfo";
			case ESWMsaReady: return "MsaReady";
			case ESWCap: return "Cap";
			case ESWDynFeatureMask: return "DynFeatureMask";
			case ESWWaitMsaInd: return "WaitMsaInd";
			case ESWBdf: return "Bdf";
			case ESWCalReport: return "CalReport";
			case ESWWaitFwReady: return "WaitFwReady";
			case ESWIni: return "Ini";
			case ESWCfg: return "Cfg";
			case ESWMode: return "Mode";
			case ESWReady: return "Ready";
			case ESWWaitCnssReg: return "WaitCnssReg";
			default: return "Failed";
			}
		}

	// Builder is initialised over gWlfwLastReq; finish it and send from KPortWlfw to the WLFW server.
	void WlfwSendBuilder(TWcnQrtrSendFn aSend, SQmiB& aB, const char* aTag)
		{
		TInt n = aB.Finish();
		if (aB.b != gWlfwLastReq && n > 0 && n <= KQmiBufCap)
			memcpy(gWlfwLastReq, aB.b, n);
		if (n <= 0 || n > KQmiBufCap)
			{
			Kern::Printf("[wlfw] BUILD FAILED %s", aTag);
			gWlfwState = ESWFailed;
			return;
			}
		gWlfwCurTxn = Rd16(gWlfwLastReq + 1);
		gWlfwLastReqLen = n;
		gWlfwReqTick = NKern::TickCount();
		gWlfwRetryCount = 0;
		aSend(KQrtrTypeData, KPortWlfw, gWlfwNode, gWlfwPort, gWlfwLastReq, n);
		Kern::Printf("[wlfw] TX %s id=0x%x txn=%u state=%s",
			aTag, (unsigned)Rd16(gWlfwLastReq + 3), (unsigned)gWlfwCurTxn, WlfwStateName(gWlfwState));
		}

	void WlfwStartIndRegister(TWcnQrtrSendFn aSend)
		{
		gWlfwState = ESWIndReg;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWIndRegister, gWlfwLastReq, KQmiBufCap);
		b.U8(0x10, 1);					// fw_ready_enable
		b.U8(0x13, 1);					// msa_ready_enable
		b.U8(0x14, 1);					// pin_connect_result_enable (KEY2 icnss)
		b.U32(0x15, KWlfwClientId);		// client_id = "KNEL"
		b.U32(0x19, 1);					// rejuvenate_enable = 1 (u32; KEY2 4.19 icnss FW_REJUVENATE_ENABLE default quirk)
		WlfwSendBuilder(aSend, b, "IND_REGISTER");
		}

	void WlfwSendMsaInfo(TWcnQrtrSendFn aSend)
		{
		gWlfwState = ESWMsaInfo;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWMsaInfo, gWlfwLastReq, KQmiBufCap);
		b.U64(0x01, (TUint64)KMsaPhys);
		b.U32(0x02, KMsaSize);
		WlfwSendBuilder(aSend, b, "MSA_INFO");
		}

	void WlfwSendMsaReady(TWcnQrtrSendFn aSend)
		{
		gWlfwState = ESWMsaReady;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWMsaReady, gWlfwLastReq, KQmiBufCap);
		WlfwSendBuilder(aSend, b, "MSA_READY");
		}

	void WlfwSendCap(TWcnQrtrSendFn aSend)
		{
		gWlfwState = ESWCap;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWCap, gWlfwLastReq, KQmiBufCap);
		WlfwSendBuilder(aSend, b, "CAP");
		}

	void WlfwSendDynamicFeatureMask(TWcnQrtrSendFn aSend)
		{
		gWlfwState = ESWDynFeatureMask;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWDynamicFeatureMask, gWlfwLastReq, KQmiBufCap);
		b.U64(0x10, 1);					// mask = QMI_WLFW_FW_REJUVENATE_V01 (1)
		WlfwSendBuilder(aSend, b, "DYNAMIC_FEATURE_MASK");
		}

	// ------------------------------------------------------------------ WLFW client #2: cnss-daemon role (local QRTR port KPortWlfw2)
	// Firmware ground truth (wlanmdsp.mbn msg_handler @0xb0121b40 + IND_REGISTER body @0xb0122528):
	//  - Every fresh IND_REGISTER slot increments global count byte 0xb033c001 (0xb012356c: memb(r7)+=1 where r7=0xb033c001).
	//  - MSA_READY (0x2e) first runs qmi_plat_check_state (state 1->2); body at 0xb012295c then checks count>=2 AND
	//    qmi_state==2 -> sets qmi_state=3 and broadcasts MSA_READY_IND (0x2b) to slots with msa_ready_enable.
	//  - Slots use different client_id ("KNEL" vs 0x444d4f4e from cnss-daemon) so slots are never merged (0xb0122548..).
	//  - Slot "already registered" flag (fw_status bit0 = 0x1) is set AFTER first response (0xb0123578), so a second
	//    IND_REGISTER on the SAME port returns ALREADY_REGISTERED; separate ports give separate slots/handles.
	enum EW2State
		{
		EW2Idle = 0, EW2IndReg, EW2WaitMsaInd, EW2Cap, EW2Bdf, EW2CalReport, EW2Done, EW2Failed
		};

	TUint8 gW2State = EW2Idle;
	TUint16 gW2NextTxn = 0, gW2CurTxn = 0;
	TBool gW2MsaInd = EFalse;
	TUint8 gW2LastReq[KQmiBufCap];
	TInt gW2LastReqLen = 0;
	TUint32 gW2ReqTick = 0, gW2RetryCount = 0, gW2SegRetry = 0;
	TUint32 gW2BoardId = 0xffu;

	const char* W2StateName(TUint8 s)
		{
		switch (s)
			{
			case EW2Idle: return "Idle";
			case EW2IndReg: return "IndReg";
			case EW2WaitMsaInd: return "WaitMsaInd";
			case EW2Cap: return "Cap";
			case EW2Bdf: return "Bdf";
			case EW2CalReport: return "CalReport";
			case EW2Done: return "Done";
			default: return "Failed";
			}
		}

	void W2SendBuilder(TWcnQrtrSendFn aSend, SQmiB& aB, const char* aTag)
		{
		TInt n = aB.Finish();
		if (aB.b != gW2LastReq && n > 0 && n <= KQmiBufCap)
			memcpy(gW2LastReq, aB.b, n);
		if (n <= 0 || n > KQmiBufCap)
			{
			Kern::Printf("[wlfw2] BUILD FAILED %s", aTag);
			gW2State = EW2Failed;
			return;
			}
		gW2CurTxn = Rd16(gW2LastReq + 1);
		gW2LastReqLen = n;
		gW2ReqTick = NKern::TickCount();
		gW2RetryCount = 0;
		aSend(KQrtrTypeData, KPortWlfw2, gWlfwNode, gWlfwPort, gW2LastReq, n);
		Kern::Printf("[wlfw2] TX %s id=0x%x txn=%u state=%s",
			aTag, (unsigned)Rd16(gW2LastReq + 3), (unsigned)gW2CurTxn, W2StateName(gW2State));
		}

	void W2StartIndRegister(TWcnQrtrSendFn aSend)
		{
		// Stock KEY2 cnss-daemon (logcat ground truth 2026-12-29 + wlfw_send_ind_register_req @0x8b58):
		//  TLV 0x10 fw_ready=1, 0x11 initiate_cal_download=1, 0x12 initiate_cal_update=1, 0x13 msa_ready=1,
		//      0x15 client_id=0x444d4f4e (distinct from icnss "KNEL"). fw_status=0x0 -> MSA_READY_IND -> CAP.
		//  Deliberately NO 0x1A/0x1B (xo_cal/cal_done) and NO 0x1C/0x1D (QDSS trace): stock KEY2 omits them and
		//  still reaches FW_READY_IND, so we avoid introducing XO_CAL/CAL_DONE interactions stock never has.
		gW2State = EW2IndReg;
		gW2NextTxn = (TUint16)(gW2NextTxn + 1); if (!gW2NextTxn) gW2NextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gW2NextTxn, KWIndRegister, gW2LastReq, KQmiBufCap);
		b.U8(0x10, 1);
		b.U8(0x11, 1);
		b.U8(0x12, 1);
		b.U8(0x13, 1);
		b.U32(0x15, KWlfwCnssClientId);
		W2SendBuilder(aSend, b, "IND_REGISTER(NODM)");
		}

	void W2SendCap(TWcnQrtrSendFn aSend)
		{
		gW2State = EW2Cap;
		gW2NextTxn = (TUint16)(gW2NextTxn + 1); if (!gW2NextTxn) gW2NextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gW2NextTxn, KWCap, gW2LastReq, KQmiBufCap);
		W2SendBuilder(aSend, b, "CAP");
		}

	void W2SendBdfSegment(TWcnQrtrSendFn aSend)
		{
		TUint32 seg = gBdfNextSeg;
		TUint32 off = seg * KBdfSegBytes;
		if (off >= gBdfSize)
			{
			Kern::Printf("[wlfw2] BDF offset overrun off=%u size=%u -> CAL_REPORT", off, gBdfSize);
			return;
			}
		TUint32 n = (gBdfSize - off < KBdfSegBytes) ? (gBdfSize - off) : KBdfSegBytes;
		TUint8 end = (off + n >= gBdfSize) ? 1 : 0;
		gW2State = EW2Bdf;
		gW2NextTxn = (TUint16)(gW2NextTxn + 1); if (!gW2NextTxn) gW2NextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gW2NextTxn, KWBdfDownload, gW2LastReq, KQmiBufCap);
		static TUint8 w2TlvData[KBdfSegBytes + 2] __attribute__((aligned(4)));
		Wr16(w2TlvData, (TUint16)n);			// TLV 0x13 = u16 LE data_len + raw data bytes (QMI_DATA_LEN + VAR_LEN_ARRAY)
		memcpy(w2TlvData + 2, gBdfBuf + off, n);
		b.U8(0x01, 1);						// valid = 1 (mandatory TLV 0x01)
		b.U32(0x10, 0);						// file_id = 0
		b.U32(0x11, gBdfSize);				// total_size
		b.U32(0x12, seg);					// segment_id
		b.Tlv(0x13, w2TlvData, (TInt)n + 2);
		b.U8(0x14, end);					// end (firmware checks end_valid != 0 on EVERY segment -> send TLV every time)
		Kern::Printf("[wlfw2] BDF seg %u/%u off=%u len=%u end=%u board=0x%x",
			seg + 1, (unsigned)((gBdfSize + KBdfSegBytes - 1) / KBdfSegBytes), off, n, (TUint32)end, gW2BoardId);
		W2SendBuilder(aSend, b, "BDF_DOWNLOAD");
		}

	void W2StartBoardData(TWcnQrtrSendFn aSend)
		{
		// Stock cnss-daemon wlfw_service_request @0x77e4..0x782c naming priority:
		//   board_id == 0xff -> bdwlan.bin; board_id < 0x100 -> bdwlan.b%02x; board_id >= 0x100 -> bdwlan.%03x.
		char name[24];
		TUint32 bid = gW2BoardId;
		if (bid == 0xffu)
			{
			CopyStr(name, sizeof(name), "bdwlan.bin");
			}
		else
			{
			TInt k = 0;
			const char* p = "bdwlan.";
			while (*p) name[k++] = *p++;
			const char* hex = "0123456789abcdef";
			if (bid < 0x100u)
				{
				name[k++] = 'b';
				name[k++] = hex[(bid >> 4) & 0xf];
				name[k++] = hex[bid & 0xf];
				name[k] = 0;
				}
			else
				{
				TUint32 v = bid & 0xfffu;
				name[k++] = hex[(v >> 8) & 0xf];
				name[k++] = hex[(v >> 4) & 0xf];
				name[k++] = hex[v & 0xf];
				name[k] = 0;
				}
			}

		TUint64 size = 0;
		TInt idx = WcnFw_Find(name, size);
		if (idx < 0)
			{
			Kern::Printf("[wlfw2] %s not found on /fw -> fallback bdwlan.bin", name);
			CopyStr(name, sizeof(name), "bdwlan.bin");
			idx = WcnFw_Find(name, size);
			}
		if (idx < 0 || size == 0 || size > KBdfBufCap || (TUint64)(TUint32)gBdfBuf + size > 0x100000000ull)
			{
			Kern::Printf("[wlfw2] board data load failed idx=%d size=%u -> Failed", idx, (unsigned)size);
			gW2State = EW2Failed;
			return;
			}
		TInt r = WcnFw_ReadAt((TUint32)idx, 0, (TUint32)size, gBdfBuf);
		if (r != KErrNone)
			{
			Kern::Printf("[wlfw2] board data read err=%d -> Failed", r);
			gW2State = EW2Failed;
			return;
			}
		gBdfSize = (TUint32)size;
		gBdfNextSeg = 0;
		gW2SegRetry = 0;
		Kern::Printf("[wlfw2] loaded board data %s (%u bytes, %u segments) -> BDF_DOWNLOAD",
			name, (unsigned)gBdfSize, (unsigned)((gBdfSize + KBdfSegBytes - 1) / KBdfSegBytes));
		W2SendBdfSegment(aSend);
		}

	void W2SendCalReport(TWcnQrtrSendFn aSend)
		{
		// Stock KEY2 /data/vendor/wifi has NO wlfw_cal_*.bin files (verified via adb shell) -> meta_data_len = 0.
		// On-wire TLV 0x01 = u8 meta_data_len(0) + u32[] meta_data -> single byte 0x00 (QMI_WLFW_CAL_REPORT_REQ_V01=0x26).
		gW2State = EW2CalReport;
		gW2NextTxn = (TUint16)(gW2NextTxn + 1); if (!gW2NextTxn) gW2NextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gW2NextTxn, KWCalReport, gW2LastReq, KQmiBufCap);
		const TUint8 z = 0;
		b.Tlv(0x01, &z, 1);
		W2SendBuilder(aSend, b, "CAL_REPORT(meta=0)");
		}

	// WCN3990 copy-engine tables (ath10k snoc.c, mirrored verbatim in neohw wlfw::WCN3990_*)
	const TUint32 KCePipes[12][5] =
		{
		{ 0, 2, 32,   2048,  0 }, { 1, 1, 32,   2048,  0 }, { 2, 1, 64,   2048,  0 },
		{ 3, 2, 32,   2048,  0 }, { 4, 2, 256,  256,   8 }, { 5, 2, 1024, 64,    8 },
		{ 6, 3, 32,   16384, 0 }, { 7, 4, 0,    0,     8 }, { 8, 1, 32,   2048,  0 },
		{ 9, 1, 32,   2048,  0 }, { 10, 1, 32,  2048,  0 }, { 11, 1, 32,  2048,  0 }
		};
	const TUint32 KCeServices[21][3] =
		{
		{ 0x0104, 2, 3 }, { 0x0104, 1, 2 }, { 0x0102, 2, 3 }, { 0x0102, 1, 2 },
		{ 0x0101, 2, 3 }, { 0x0101, 1, 2 }, { 0x0103, 2, 3 }, { 0x0103, 1, 2 },
		{ 0x0100, 2, 3 }, { 0x0100, 1, 2 }, { 0x0001, 2, 0 }, { 0x0001, 1, 2 },
		{ 0xfe00, 2, 0 }, { 0xfe00, 1, 2 }, { 0x0300, 2, 4 }, { 0x0300, 1, 1 },
		{ 0xfe00, 2, 5 }, { 0x0301, 1, 9 }, { 0x0302, 1, 10 }, { 0x0600, 1, 11 },
		{ 0, 0, 0 }
		};
	const TUint16 KShadowReg[12][2] =
		{
		{ 0, 0x3c }, { 3, 0x3c }, { 4, 0x3c }, { 5, 0x3c }, { 7, 0x3c }, { 1, 0x40 },
		{ 2, 0x40 }, { 7, 0x40 }, { 8, 0x40 }, { 9, 0x40 }, { 10, 0x40 }, { 11, 0x40 }
		};

	void WlfwSendWlanCfg(TWcnQrtrSendFn aSend)
		{
		TUint8 t[1 + 12 * 20], s[1 + 21 * 12], r[1 + 12 * 4];
		t[0] = 12;
		for (TInt i = 0; i < 12; ++i)
			for (TInt j = 0; j < 5; ++j)
				Wr32(t + 1 + i * 20 + j * 4, KCePipes[i][j]);
		s[0] = 21;
		for (TInt i = 0; i < 21; ++i)
			for (TInt j = 0; j < 3; ++j)
				Wr32(s + 1 + i * 12 + j * 4, KCeServices[i][j]);
		r[0] = 12;
		for (TInt i = 0; i < 12; ++i)
			{ Wr16(r + 1 + i * 4, KShadowReg[i][0]); Wr16(r + 3 + i * 4, KShadowReg[i][1]); }

		gWlfwState = ESWCfg;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWlanCfg, gWlfwLastReq, KQmiBufCap);
		TUint8 hv[2 + 10];				// TLV 0x10 QMI_STRING = u16 LE len + chars (icnss host_version)
		Wr16(hv, 10);
		memcpy(hv + 2, "5.2.05.23C", 10);	// match stock CLD host_version exactly
		b.Tlv(0x10, hv, sizeof(hv));
		b.Tlv(0x11, t, sizeof(t));
		b.Tlv(0x12, s, sizeof(s));
		b.Tlv(0x13, r, sizeof(r));
		Kern::Printf("[wlfw] *** FW READY (W1): sending WLAN_CFG ***");
		WlfwSendBuilder(aSend, b, "WLAN_CFG");
		}

	void WlfwSendIni(TWcnQrtrSendFn aSend)
		{
		// Stock KEY2 icnss (icnss.log @29.304143, icnss-stats.ini_req=1): INI sync req (0x2f) with fw_log_mode=1
		// is sent AFTER FW_READY_IND and BEFORE WLAN_CFG (0x23). TLV 0x10 u8 enablefwlog=1.
		gWlfwState = ESWIni;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWIni, gWlfwLastReq, KQmiBufCap);
		b.U8(0x10, 1);					// enablefwlog = 1
		Kern::Printf("[wlfw] FW_READY path: sending INI (enablefwlog=1) before WLAN_CFG");
		WlfwSendBuilder(aSend, b, "INI");
		}

	void WlfwMaybeReady(TWcnQrtrSendFn aSend)
		{
		if (gWlfwState == ESWWaitFwReady && gWlfwFwInd)
			WlfwSendIni(aSend);
		}

	void WlfwSendMode(TWcnQrtrSendFn aSend)
		{
		gWlfwState = ESWMode;
		gWlfwNextTxn = (TUint16)(gWlfwNextTxn + 1); if (!gWlfwNextTxn) gWlfwNextTxn = 1;
		SQmiB b; b.Init(KQmiRequest, gWlfwNextTxn, KWlanMode, gWlfwLastReq, KQmiBufCap);
		b.U32(0x01, 0);					// mode = 0 (mission mode)
		b.U8(0x10, 0);					// hw_debug = 0
		WlfwSendBuilder(aSend, b, "WLAN_MODE(mission)");
		}

	// Assign MSA regions from MSA_INFO TLV 0x03 to {MSS_MSA, WLAN, (WLAN_CE)} (KEY2 icnss_perm tables).
	TBool WlfwAssignMsa(const TUint8* aT, TInt aLen)
		{
		if (!aT || aLen < 1)
			return EFalse;
		TInt n = aT[0];
		if (n > 2 || aLen < 1 + 13 * n)
			return EFalse;
		TBool ok = ETrue;
		for (TInt i = 0; i < n; ++i)
			{
			const TUint8* e = aT + 1 + 13 * i;
			TUint64 addr = Rd64(e);
			TUint32 size = Rd32(e + 8);
			TBool secure = (e[12] != 0);
			if (addr < KMsaPhys || size == 0 || size > KMsaSize || addr + (TUint64)size > (TUint64)KMsaPhys + KMsaSize)
				{
				Kern::Printf("[wlfw] MSA region %d OUT OF RANGE addr=%x size=%x", i, (unsigned)addr, size);
				ok = EFalse;
				break;
				}
			SScmVmPerm dstSec[2] = { { KScmVmidMssMsa, KScmPermRw }, { KVmWlan, KScmPermRw } };
			SScmVmPerm dstNonSec[3] = { { KScmVmidMssMsa, KScmPermRw }, { KVmWlan, KScmPermRw }, { KVmWlanCe, KScmPermRw } };
			// Pixel WlanMsa-style: check (addr | size) page alignment warning, then hand from HLOS to firmware VMIDs
			if ((addr | size) & 0xfffull)
				Kern::Printf("[wlfw] WARN MSA region not 4K-aligned addr=%x size=%x", (unsigned)addr, size);
			TUint64 src = 1ull << KScmVmidHlos;
			TInt r = Scm_AssignMem((TUint32)addr, size, src, secure ? dstSec : dstNonSec, secure ? 2 : 3);
			Kern::Printf("[wlfw] MSA region %d addr=%x size=%x secure=%d SCM assign r=%d srcAfter=%x tz=%d",
				i, (unsigned)addr, size, (TInt)secure, r, (unsigned)src, (int)Scm_LastError);
			if (r != KErrNone)
				ok = EFalse;
			}
		return ok;
		}

	void WlfwEnterWaitFwReady(const char* aWhy)
		{
		gWlfwState = ESWWaitFwReady;
		gWlfwFwWaitTick = NKern::TickCount();
		gWlfwProbeSent = EFalse;
		Kern::Printf("[wlfw] %s -> waiting for FW_READY_IND (fwIndAlready=%d msaInd=%d)",
			aWhy, (TInt)gWlfwFwInd, (TInt)gWlfwMsaInd);
		}

	void WlfwHexDump(const char* aTag, const TUint8* aP, TInt aLen)
		{
		static const char kHex[] = "0123456789abcdef";
		char hx[3 * 32 + 1];
		TInt n = (aLen > 32) ? 32 : (aLen > 0 ? aLen : 0);
		for (TInt i = 0; i < n; ++i)
			{
			hx[i * 3] = kHex[(aP[i] >> 4) & 0xf];
			hx[i * 3 + 1] = kHex[aP[i] & 0xf];
			hx[i * 3 + 2] = ' ';
			}
		hx[n * 3] = 0;
		Kern::Printf("[wlfw] %s body hex[%d/%d]: %s", aTag, n, aLen, n > 0 ? hx : "-");
		}

	void HandleWlfwMessage(const TUint8* aData, TInt aSize, TUint32 aSrcNode, TUint32 aSrcPort,
		TWcnQrtrSendFn aSend)
		{
		SQmi m;
		if (!QmiParse(aData, aSize, m))
			{
			Kern::Printf("[wlfw] RX unparsed DATA len=%d from %u:%u state=%s bytes=%02x %02x %02x %02x",
				aSize, aSrcNode, aSrcPort, WlfwStateName(gWlfwState),
				aSize > 0 ? aData[0] : 0, aSize > 1 ? aData[1] : 0, aSize > 2 ? aData[2] : 0, aSize > 3 ? aData[3] : 0);
			return;
			}
		Kern::Printf("[wlfw] RX ty=%u id=0x%x txn=%u bodyLen=%d from %u:%u state=%s curTxn=%u",
			(TUint32)m.iTy, (TUint32)m.iId, (TUint32)m.iTxn, m.iBodyLen, aSrcNode, aSrcPort,
			WlfwStateName(gWlfwState), (TUint32)gWlfwCurTxn);
		if (m.iTy == KQmiResponse)
			WlfwHexDump("resp", m.iBody, m.iBodyLen);
		else if (m.iTy == KQmiIndication)
			WlfwHexDump("ind", m.iBody, m.iBodyLen);
		if (gWlfwState == ESWIdle)
			return;

		if (m.iTy == KQmiIndication)
			{
			if (m.iId == KWMsaReadyInd)
				{
				// KEY2 icnss (both 4.4 and 4.19 LOS) only counts MSA_READY_IND -- it is NEVER a gate for FW_READY_IND.
				gWlfwMsaInd = ETrue;
				Kern::Printf("[wlfw] RX MSA_READY_IND (informational, state=%s)", WlfwStateName(gWlfwState));
				}
			else if (m.iId == KWfwReadyInd)
				{
				Kern::Printf("[wlfw] RX *** FW_READY_IND *** from %u:%u (state=%s)", aSrcNode, aSrcPort, WlfwStateName(gWlfwState));
				gWlfwFwInd = ETrue;
				WlfwMaybeReady(aSend);
				}
			else if (m.iId == 0x2c)	// QMI_WLFW_PIN_CONNECT_RESULT_IND_V01 (icnss cb only logs results, no host action)
				{
				Kern::Printf("[wlfw] RX PIN_CONNECT_RESULT_IND pwr=0x%x phy_io=0x%x rf=0x%x",
					QmiU32(m, 0x10, 0), QmiU32(m, 0x11, 0), QmiU32(m, 0x12, 0));
				}
			else
				{
				Kern::Printf("[wlfw] RX other indication id=0x%x bodyLen=%d (visible, ignored)", m.iId, m.iBodyLen);
				}
			return;
			}

		if (m.iTy != KQmiResponse || m.iTxn != gWlfwCurTxn)
			{
			Kern::Printf("[wlfw] non-current response dropped ty=%u id=0x%x txn=%u (curTxn=%u state=%s)",
				(TUint32)m.iTy, (TUint32)m.iId, (TUint32)m.iTxn, (TUint32)gWlfwCurTxn, WlfwStateName(gWlfwState));
			return;
			}

		TInt rl = 0;
		const TUint8* rp = QmiTlv(m, 2, rl);
		if (rp && rl >= 4)
			{
			TUint16 res = Rd16(rp), err = Rd16(rp + 2);
			if (res != 0)
				{
				if (gWlfwState == ESWDynFeatureMask)
					{
					WlfwEnterWaitFwReady("WARN DYNAMIC_FEATURE_MASK rejected (continuing like non-quirk host)");
					WlfwMaybeReady(aSend);
					return;
					}
				if (gWlfwState == ESWIni)
					{
					Kern::Printf("[wlfw] WARN INI rejected result=%u error=%u -> continue to WLAN_CFG", (unsigned)res, (unsigned)err);
					WlfwSendWlanCfg(aSend);
					return;
					}
				Kern::Printf("[wlfw] FAIL response id=0x%x (%s) result=%u error=%u -> Failed",
					m.iId, WlfwStateName(gWlfwState), (unsigned)res, (unsigned)err);
				gWlfwState = ESWFailed;
				return;
				}
			}

		switch (gWlfwState)
			{
			case ESWIndReg:
				if (m.iId == KWIndRegister)
					{
					// TLV 0x10: u64 fw_status (QMI_WLFW_*_V01 bitmask). ALREADY_REGISTERED(0x01) only happens on
					// a re-registration of an already-registered slot; FW_READY(0x02)/MSA_READY(0x04) bits tell
					// which stages firmware already completed.
					TUint64 st = 0;
					TInt fsl = 0;
					const TUint8* fs = QmiTlv(m, 0x10, fsl);
					if (fs && fsl >= 8)
						{
						st = Rd64(fs);
						Kern::Printf("[wlfw] IND_REGISTER fw_status=0x%x%08x (ALREADY=%d FW_READY=%d MSA_READY=%d MEM=%d INIT=%d)",
							(TUint32)(st >> 32), (TUint32)st,
							(TInt)(st & 0x01u) != 0, (TInt)(st & 0x02u) != 0, (TInt)(st & 0x04u) != 0,
							(TInt)(st & 0x08u) != 0, (TInt)(st & 0x10u) != 0);
						if (st & 0x04u) gWlfwMsaInd = ETrue;
						if (st & 0x02u) gWlfwFwInd = ETrue;
						}
					else
						{
						Kern::Printf("[wlfw] IND_REGISTER no TLV 0x10 fw_status (fsl=%d)", fsl);
						}
					gWlfwAIndRegDone = ETrue;
					if (st & 0x02u)
						{
						WlfwEnterWaitFwReady("IND_REGISTER fw_status already FW_READY");
						WlfwMaybeReady(aSend);
						break;
						}
					if ((st & 0x01u) && (st & 0x04u))
						{
						// Already-registered slot where MSA_READY also completed earlier -> skip straight to CAP.
						Kern::Printf("[wlfw] ALREADY_REGISTERED + MSA_READY bit set -> CAP (skip duplicate MSA)");
						WlfwSendCap(aSend);
						break;
						}
					// Firmware MSA_READY only broadcasts MSA_READY_IND and advances qmi_state 2->3 when
					// global client count >= 2. Client #2 (NODM) registers concurrently; wait for its
					// IND_REGISTER response before MSA_INFO/MSA_READY so count is deterministically 2.
					if (gWlfwBIndRegDone)
						WlfwSendMsaInfo(aSend);
					else
						{
						gWlfwState = ESWWaitCnssReg;
						gWlfwReqTick = NKern::TickCount();
						Kern::Printf("[wlfw] client #1 IND_REGISTER ok; waiting for client #2 (NODM) IND_REGISTER before MSA_INFO");
						}
					}
				break;
			case ESWMsaInfo:
				if (m.iId == KWMsaInfo)
					{
					TInt tl = 0;
					const TUint8* t = QmiTlv(m, 3, tl);
					if (WlfwAssignMsa(t, tl))
						WlfwSendMsaReady(aSend);
					else
						{
						Kern::Printf("[wlfw] FAIL MSA_INFO region check/assign");
						gWlfwState = ESWFailed;
						}
					}
				break;
			case ESWMsaReady:
				if (m.iId == KWMsaReady)
					WlfwSendCap(aSend);
				break;
			case ESWCap:
				if (m.iId == KWCap)
					{
					TInt tl = 0;
					TUint32 chipFamily = 0;
					const TUint8* t10 = QmiTlv(m, 0x10, tl);
					if (t10 && tl >= 8) { gWlfwChipId = Rd32(t10); chipFamily = Rd32(t10 + 4); }
					const TUint8* t11 = QmiTlv(m, 0x11, tl);
					gWlfwBoardId = (t11 && tl >= 4) ? Rd32(t11) : 0xff;	// stock default when board_info absent
					const TUint8* t13 = QmiTlv(m, 0x13, tl);
					if (t13 && tl >= 4) gWlfwFwVer = Rd32(t13);
					TUint32 socId = QmiU32(m, 0x12, 0);
					Kern::Printf("[wlfw] CAP ok: chip=0x%x fam=0x%x board_id=0x%x soc=0x%x fwver=0x%x (msaInd=%d)",
						gWlfwChipId, chipFamily, gWlfwBoardId, socId, gWlfwFwVer, (TInt)gWlfwMsaInd);
					// KEY2 LOS 4.19 icnss (drivers/soc/qcom/icnss.c:1102-1135): CAP -> icnss_hw_power_on ->
					// DYNAMIC_FEATURE_MASK(mask=1) -> wait FW_READY_IND. No HOST_CAP, no WLFW BDF/CAL.
					TInt pr = AthenaRpm_WifiPowerVote();
					Kern::Printf("[wlfw] icnss_hw_power_on equiv (Wi-Fi RPM votes held) r=%d", pr);
					WlfwSendDynamicFeatureMask(aSend);
					}
				break;
			case ESWDynFeatureMask:
				if (m.iId == KWDynamicFeatureMask)
					{
					WlfwEnterWaitFwReady("DYNAMIC_FEATURE_MASK ok");
					WlfwMaybeReady(aSend);
					}
				break;
			case ESWIni:
				if (m.iId == KWIni)
					WlfwSendWlanCfg(aSend);
				break;
			case ESWCfg:
				if (m.iId == KWlanCfg)
					WlfwSendMode(aSend);
				break;
			case ESWMode:
				if (m.iId == KWlanMode)
					{
					gWlfwState = ESWReady;
					Kern::Printf("[wlfw] ******************************************************");
					Kern::Printf("[wlfw] *** WLAN_MODE mission ACCEPTED -- W1 COMPLETE! ***");
					Kern::Printf("[wlfw] ******************************************************");
					// W2: firmware is in mission mode -> start CE/HTC/WMI/HTT bring-up and first passive scan on
					// the driver's own WlanCe DFC thread (athena_wcn3990.cpp, polled only, SMMU streams 0x1a00/0x1a01).
					TInt wr = Wcn3990_Start();
					Kern::Printf("[wlfw] Wcn3990_Start (W2 data path bring-up) -> %d", (int)wr);
					}
				break;
			default:
				break;
			}
		}

	void TickWlfw(TWcnQrtrSendFn aSend)
		{
		TUint32 now = NKern::TickCount();
		if (gWlfwState == ESWWaitCnssReg)
			{
			// Bounded gate: normally client #2 IND_REGISTER completes within milliseconds and kicks MSA_INFO.
			// After 5 s proceed anyway (with a clear log) so a client #2 failure cannot stall client #1 forever.
			if (!gWlfwBIndRegDone && (TUint32)(now - gWlfwReqTick) >= (TUint32)NKern::TimerTicks(5000))
				{
				Kern::Printf("[wlfw] WARN client #2 IND_REGISTER not confirmed after 5s -> proceeding to MSA_INFO anyway (count may be 1)");
				WlfwSendMsaInfo(aSend);
				}
			return;
			}
		if (gWlfwState == ESWWaitFwReady)
			{
			// One-shot liveness probe 20 s after entering FW_READY wait: a read-only CAP with an out-of-band
			// txn (0x7ffe) so we never overwrite the state machine's last-request bookkeeping. Its response
			// (if any) is logged by HandleWlfwMessage as non-current and ignored -- pure liveness telemetry.
			if (!gWlfwFwInd && !gWlfwProbeSent && (TUint32)(now - gWlfwFwWaitTick) >= (TUint32)NKern::TimerTicks(20000))
				{
				gWlfwProbeSent = ETrue;
				TUint8 buf[32];
				SQmiB b; b.Init(KQmiRequest, 0x7ffe, KWCap, buf, sizeof(buf));
				TInt n = b.Finish();
				if (n > 0 && n <= (TInt)sizeof(buf))
					{
					aSend(KQrtrTypeData, KPortWlfw, gWlfwNode, gWlfwPort, buf, n);
					Kern::Printf("[wlfw] still waiting for FW_READY_IND after 20s: sent liveness CAP probe txn=0x7ffe");
					}
				}
			return;
			}

		// Bounded retry of an unanswered WLFW request (identical txn) every 15 s, up to 3 retries.
		switch (gWlfwState)
			{
			case ESWIndReg: case ESWMsaInfo: case ESWMsaReady: case ESWCap: case ESWDynFeatureMask:
			case ESWIni: case ESWCfg: case ESWMode:
				break;
			default:
				return;
			}
		if ((TUint32)(now - gWlfwReqTick) < (TUint32)NKern::TimerTicks(15000))
			return;
		if (gWlfwRetryCount >= 3)
			{
			if (gWlfwState == ESWDynFeatureMask)
				{
				WlfwEnterWaitFwReady("WARN DYNAMIC_FEATURE_MASK timeout (continuing)");
				WlfwMaybeReady(aSend);
				return;
				}
			if (gWlfwState == ESWIni)
				{
				Kern::Printf("[wlfw] WARN INI timeout after 3 retries -> continue to WLAN_CFG");
				WlfwSendWlanCfg(aSend);
				return;
				}
			Kern::Printf("[wlfw] timeout in %s after 3 retries -> Failed", WlfwStateName(gWlfwState));
			gWlfwState = ESWFailed;
			return;
			}
		gWlfwRetryCount++;
		gWlfwReqTick = now;
		Kern::Printf("[wlfw] timeout in %s -> retry #%u id=0x%x txn=%u",
			WlfwStateName(gWlfwState), gWlfwRetryCount,
			gWlfwLastReqLen >= 5 ? (unsigned)Rd16(gWlfwLastReq + 3) : 0, (unsigned)gWlfwCurTxn);
		if (gWlfwLastReqLen > 0)
			aSend(KQrtrTypeData, KPortWlfw, gWlfwNode, gWlfwPort, gWlfwLastReq, gWlfwLastReqLen);
		}

	// Client #2 (cnss-daemon role) message handler: runs on the same supervisor thread, uses only W2*/gW2* state
	// plus the shared gBdfBuf and KPortWlfw2 source port, so responses can never interleave with client #1's txn.
	void HandleW2Message(const TUint8* aData, TInt aSize, TUint32 aSrcNode, TUint32 aSrcPort,
		TWcnQrtrSendFn aSend)
		{
		SQmi m;
		if (!QmiParse(aData, aSize, m))
			{
			Kern::Printf("[wlfw2] RX unparsed DATA len=%d from %u:%u state=%s",
				aSize, aSrcNode, aSrcPort, W2StateName(gW2State));
			return;
			}
		Kern::Printf("[wlfw2] RX ty=%u id=0x%x txn=%u bodyLen=%d from %u:%u state=%s curTxn=%u",
			(TUint32)m.iTy, (TUint32)m.iId, (TUint32)m.iTxn, m.iBodyLen, aSrcNode, aSrcPort,
			W2StateName(gW2State), (TUint32)gW2CurTxn);
		if (m.iTy == KQmiResponse)
			WlfwHexDump("w2 resp", m.iBody, m.iBodyLen);

		if (m.iTy == KQmiIndication)
			{
			if (m.iId == KWMsaReadyInd)
				{
				gW2MsaInd = ETrue;
				Kern::Printf("[wlfw2] RX MSA_READY_IND (state=%s)", W2StateName(gW2State));
				if (gW2State == EW2WaitMsaInd)
					W2SendCap(aSend);
				}
			else if (m.iId == KWfwReadyInd)
				{
				Kern::Printf("[wlfw2] RX *** FW_READY_IND *** also delivered to client #2 (no action needed on #2)");
				}
			else
				{
				Kern::Printf("[wlfw2] RX indication id=0x%x bodyLen=%d (logged, ignored)", m.iId, m.iBodyLen);
				}
			return;
			}

		if (gW2State == EW2Idle || gW2State == EW2Done || gW2State == EW2Failed)
			return;

		if (m.iTy != KQmiResponse || m.iTxn != gW2CurTxn)
			{
			Kern::Printf("[wlfw2] non-current response dropped ty=%u id=0x%x txn=%u (curTxn=%u state=%s)",
				(TUint32)m.iTy, (TUint32)m.iId, (TUint32)m.iTxn, (TUint32)gW2CurTxn, W2StateName(gW2State));
			return;
			}

		TInt rl = 0;
		const TUint8* rp = QmiTlv(m, 2, rl);
		if (rp && rl >= 4)
			{
			TUint16 res = Rd16(rp), err = Rd16(rp + 2);
			if (res != 0)
				{
				if (gW2State == EW2Bdf)
					{
					// Stock KEY2 cnss-daemon ground truth (logcat on real KEY2 + wlfw_service_request @0x79f4..0x7b24):
					//  - qmi_client_send_msg_sync rc==0: per-segment `result` is IGNORED inside the BDF loop; ALL segments
					//    are sent and the flow proceeds straight to CAL_REPORT (which returns result=0 and triggers
					//    FW_READY_IND ~1.4 s later).
					//  - Even stock receives result=1, error=1 on the final BDF segment: firmware loads board data via
					//    MCFG/TFTP (mcfg_hw/mbn_hw.dig, mcfg_sw/mbn_sw.dig), so QMI BDF validation failing is expected.
					//  - Stock treats ONLY error==0x30 as BDF failure, and retries by resending the WHOLE file from
					//    seg_id=0 (never the failed segment id, because firmware resets its segment state). We allow
					//    at most one full restart on 0x30; any other error (incl. error=1) just advances to next segment.
					if (err == 0x30u)
						{
						if (gW2SegRetry < 1)
							{
							TUint32 failedSeg = gBdfNextSeg;
							++gW2SegRetry;
							gBdfNextSeg = 0;
							Kern::Printf("[wlfw2] BDF seg %u result=%u error=0x30 -> full restart from seg 0 (attempt %u/1)",
								(unsigned)failedSeg, (unsigned)res, (unsigned)gW2SegRetry);
							W2SendBdfSegment(aSend);
							return;
							}
						Kern::Printf("[wlfw2] BDF seg %u error=0x30 persists after 1 full restart -> client #2 Failed",
							(unsigned)gBdfNextSeg);
						gW2State = EW2Failed;
						return;
						}
					Kern::Printf("[wlfw2] BDF seg %u result=%u error=%u (benign !=0x30 like stock) -> continue",
						(unsigned)gBdfNextSeg, (unsigned)res, (unsigned)err);
					// fall through to the EW2Bdf switch case below to advance to the next segment / CAL_REPORT
					}
				else
					{
					Kern::Printf("[wlfw2] FAIL response id=0x%x (%s) result=%u error=%u -> client #2 Failed",
						m.iId, W2StateName(gW2State), (unsigned)res, (unsigned)err);
					gW2State = EW2Failed;
					return;
					}
				}
			}

		switch (gW2State)
			{
			case EW2IndReg:
				if (m.iId == KWIndRegister)
					{
					TUint64 st = 0;
					TInt fsl = 0;
					const TUint8* fs = QmiTlv(m, 0x10, fsl);
					if (fs && fsl >= 8)
						st = Rd64(fs);
					Kern::Printf("[wlfw2] IND_REGISTER ok fw_status=0x%x%08x (ALREADY=%d FW_READY=%d MSA_READY=%d)",
						(TUint32)(st >> 32), (TUint32)st,
						(TInt)(st & 0x01u) != 0, (TInt)(st & 0x02u) != 0, (TInt)(st & 0x04u) != 0);
					if (st & 0x04u) gW2MsaInd = ETrue;
					gWlfwBIndRegDone = ETrue;
					// Unblock client #1's MSA gate now that count >= 2 is guaranteed on the firmware side.
					if (gWlfwState == ESWWaitCnssReg)
						{
						Kern::Printf("[wlfw2] both IND_REGISTER done -> kick client #1 MSA_INFO");
						WlfwSendMsaInfo(aSend);
						}
					if (gW2MsaInd)
						W2SendCap(aSend);
					else
						{
						gW2State = EW2WaitMsaInd;
						gW2ReqTick = NKern::TickCount();
						Kern::Printf("[wlfw2] waiting for MSA_READY_IND before CAP (like stock cnss-daemon)");
						}
					}
				break;
			case EW2Cap:
				if (m.iId == KWCap)
					{
					TInt tl = 0;
					TUint32 chipId = QmiU32(m, 0x10, 0);
					const TUint8* t11 = QmiTlv(m, 0x11, tl);
					gW2BoardId = (t11 && tl >= 4) ? Rd32(t11) : 0xff;
					Kern::Printf("[wlfw2] CAP ok chip_id=0x%x board_id=0x%x (msaInd=%d)",
						chipId, gW2BoardId, (TInt)gW2MsaInd);
					W2StartBoardData(aSend);
					}
				break;
			case EW2Bdf:
				if (m.iId == KWBdfDownload)
					{
					// Do NOT reset gW2SegRetry here: it is the full-file restart budget for this whole BDF attempt.
					++gBdfNextSeg;
					if (gBdfNextSeg * KBdfSegBytes < gBdfSize)
						W2SendBdfSegment(aSend);
					else
						{
						Kern::Printf("[wlfw2] all BDF segments accepted (%u bytes) -> CAL_REPORT", gBdfSize);
						W2SendCalReport(aSend);
						}
					}
				break;
			case EW2CalReport:
				if (m.iId == KWCalReport)
					{
					gW2State = EW2Done;
					Kern::Printf("[wlfw2] ******************************************************");
					Kern::Printf("[wlfw2] *** CLIENT #2 CAL_REPORT OK -- BDF+CAL DONE (qmi_state=6) ***");
					Kern::Printf("[wlfw2] ******************************************************");
					}
				break;
			default:
				break;
			}
		}

	void TickW2(TWcnQrtrSendFn aSend)
		{
		TUint32 now = NKern::TickCount();
		if (gW2State == EW2WaitMsaInd)
			{
			// Safety fallback: CAP from state 2/3 also reaches state 4 so BDF (4->5) can still proceed.
			if ((TUint32)(now - gW2ReqTick) >= (TUint32)NKern::TimerTicks(30000))
				{
				Kern::Printf("[wlfw2] WARN no MSA_READY_IND within 30s -> CAP anyway (fallback)");
				W2SendCap(aSend);
				}
			return;
			}
		switch (gW2State)
			{
			case EW2IndReg: case EW2Cap: case EW2Bdf: case EW2CalReport:
				break;
			default:
				return;
			}
		if ((TUint32)(now - gW2ReqTick) < (TUint32)NKern::TimerTicks(15000))
			return;
		if (gW2RetryCount >= 3)
			{
			Kern::Printf("[wlfw2] timeout in %s after 3 retries -> client #2 Failed", W2StateName(gW2State));
			gW2State = EW2Failed;
			return;
			}
		++gW2RetryCount;
		gW2ReqTick = now;
		Kern::Printf("[wlfw2] timeout in %s -> retry #%u (same bytes txn=%u)",
			W2StateName(gW2State), (unsigned)gW2RetryCount, (unsigned)gW2CurTxn);
		if (gW2LastReqLen > 0)
			aSend(KQrtrTypeData, KPortWlfw2, gWlfwNode, gWlfwPort, gW2LastReq, gW2LastReqLen);
		}
	}	// namespace

// ---------------- QMI_DHMS / memshare server (service 0x34=52, v1, i1, port 0x13) ----------------
// Ground truth from KEY2 DT /soc/qcom,memshare/qcom,client_3 & BlackberryOpenSource msm_memshare.{c,h} + heap_mem_ext_v01.{c,h}:
//   client_id=1 (memshare_DIAG) allocate-on-request, peripheral-size = 0x00f00000 (15 MiB).
//   In LOS dmesg, modem queries & allocates client_id=1 at +0.36 s post-boot; 5.7 ms after alloc succeeds, diag p:0 opens.
const TUint32 KMemshareDiagSize = 0x00f00000u;		// 15 MiB
const TUint32 KMemshareGuardBytes = 0x00001000u;	// MEMSHARE_GUARD_BYTES (4 KiB) per KEY2 msm_memshare.c
const TUint32 KMemshareAllocSize = KMemshareDiagSize + KMemshareGuardBytes;
const TUint32 KMemshareMaxSize = 0x01000000u;		// 16 MiB cap
const TUint32 KMemshareCmaPhys = 0xf7400000u;		// KEY2 DT linux,cma (128 MiB pool, above EKA2 base RAM)
DPlatChunkHw* gMemshareChunk = NULL;
TUint32 gMemsharePhys = 0, gMemshareSize = 0;

TInt InitMemshare()
	{
	if (gMemsharePhys)
		return KErrNone;
	// diag15: place memshare_DIAG inside KEY2's linux,cma pool (0xf7400000..0xf8301000), exact pool LOS uses,
	// completely outside EKA2's base RAM/kernel/WCN3990 allocations.
	TPhysAddr phys = KMemshareCmaPhys;
	DPlatChunkHw* tmpChunk = NULL;
	NKern::ThreadEnterCS();
	TInt mr = DPlatChunkHw::New(tmpChunk, phys, KMemshareAllocSize, EMapAttrSupRw | EMapAttrCachedMax);
	NKern::ThreadLeaveCS();
	if (mr == KErrNone && tmpChunk)
		{
		TUint8* lin = (TUint8*)tmpChunk->LinearAddress();
		memclr(lin, KMemshareAllocSize);
		Cache::SyncMemoryBeforeDmaWrite((TLinAddr)lin, KMemshareAllocSize);
		Dmb();
		NKern::ThreadEnterCS();
		tmpChunk->Close(NULL);
		NKern::ThreadLeaveCS();
		}
	else
		Kern::Printf("[memshare] temp cached map failed mr=%d", mr);
	SScmVmPerm dst[2] = { { KScmVmidHlos, KScmPermRw }, { KScmVmidMssMsa, KScmPermRw } };
	TUint64 srcMask = 1ull << KScmVmidHlos;
	TInt sr = Scm_AssignMem((TUint32)phys, KMemshareAllocSize, srcMask, dst, 2);
	Kern::Printf("[memshare] pre-assigned CMA %08x+%x HLOS->HLOS+MSS_MSA(2vm) r=%d tz=%d",
		(unsigned)phys, (unsigned)KMemshareAllocSize, sr, (int)Scm_LastError);
	if (sr != KErrNone)
		return sr;
	gMemsharePhys = (TUint32)phys;
	gMemshareSize = KMemshareDiagSize;
	return KErrNone;
	}

void HandleMemshare(const SQmi& aM, TUint32 aSrcNode, TUint32 aSrcPort, TUint32 aDstPort, TWcnQrtrSendFn aSend)
	{
	static TUint8 buf[256];
	SQmiB r;
	r.Init(KQmiResponse, aM.iTxn, aM.iId, buf, sizeof(buf));
	switch (aM.iId)
		{
		case 0x0024:				// MEM_QUERY_SIZE_REQ_MSG_V01
			{
			TUint32 clientId = QmiU32(aM, 0x01, 0xffffffffu);
			TUint32 procId = QmiU32(aM, 0x10, 0);
			TUint32 sz = (clientId == 1 && procId == 0) ? KMemshareDiagSize : 0;
			Kern::Printf("[memshare] QUERY_SIZE client=%u proc=%u -> size=%u (0x%x)", clientId, procId, sz, sz);
			r.Result(0).U32(0x10, sz);
			break;
			}
		case 0x0022:				// MEM_ALLOC_GENERIC_REQ_MSG_V01
			{
			TUint32 numBytes = QmiU32(aM, 0x01, 0);
			TUint32 clientId = QmiU32(aM, 0x02, 0xffffffffu);
			TUint32 procId = QmiU32(aM, 0x03, 0);
			TUint32 seqId = QmiU32(aM, 0x04, 0);
			Kern::Printf("[memshare] ALLOC_GENERIC req client=%u proc=%u seq=%u bytes=%u (0x%x)",
				clientId, procId, seqId, numBytes, numBytes);
			if (clientId != 1 || procId != 0 || numBytes == 0 || numBytes > KMemshareMaxSize)
				{
				r.Result(1);
				break;
				}
			if (!gMemsharePhys && InitMemshare() != KErrNone)
				{
				r.Result(1);
				break;
				}
			TUint8 arr[13];
			arr[0] = 1;				// dhms_mem_alloc_addr_info_len = 1
			Wr64(arr + 1, (TUint64)gMemsharePhys);
			Wr32(arr + 9, gMemshareSize);
			r.Result(0).U32(0x10, seqId).Tlv(0x11, arr, sizeof(arr));
			Kern::Printf("[memshare] ALLOC_GENERIC ok phys=%08x size=%u seq=%u",
				(unsigned)gMemsharePhys, (unsigned)gMemshareSize, seqId);
			break;
			}
		case 0x0023:				// MEM_FREE_GENERIC_REQ_MSG_V01
			Kern::Printf("[memshare] FREE_GENERIC client=%u -> ok (buffer retained)", QmiU32(aM, 0x10, 0xffffffffu));
			r.Result(0);
			break;
		default:
			Kern::Printf("[memshare] unhandled msg id=0x%x txn=%u", (unsigned)aM.iId, (unsigned)aM.iTxn);
			r.Result(1);
			break;
		}
	aSend(KQrtrTypeData, aDstPort, aSrcNode, aSrcPort, buf, r.Finish());
	}

// ------------------------------------------------------------------ Phase T4a: IPA v2.6L (14780000.qcom,ipa)
// Clocks (RPM_IPA_CLK + AGGR2_NOC_SMMU_CLK), core init, SRAM canaries (ipa_ram_mmap.h), and QMI service 0x31 handshake.
TInt AthenaRpm_IpaVote();
extern TInt Smmu_IdentityMap(TUint32 aId, TUint32 aMask);	// athena_wlan_smmu.cpp: anoc2_smmu S1-bypass (IOVA == PA)
TBool gDiagPostStartNet = EFalse;

namespace IpaV26
	{
	const TUint32 KIpaBase = 0x147c0000u, KIpaMapSize = 0x10000u;	// 0x14780000 + IPA_REG_BASE_OFST_v2_6L (0x40000)
	const TUint32 KBamBase = 0x14784000u, KBamMapSize = 0x27000u;	// DTB bam-base <0x14784000 0x26934>
	const TUint32 KOffVersion = 0x34, KOffCompCfg = 0x38, KOffSwReset = 0x3c, KOffBamCnfg = 0x7c, KOffBcr = 0x5b0;
	const TUint32 KOffSramFirst = 0x5000u;
	const TUint32 KCanary = 0xdeadbeefu;
	// ipa_ram_mmap.h IPA_MEM_v2_6L_* (smem_restricted_bytes = 0)
	const TUint32 KV4Flt = 0x288u, KV6Flt = 0x2e8u, KV4Rt = 0x348u, KV6Rt = 0x388u;
	const TUint32 KModemHdr = 0x3c8u, KModemHdrSz = 320u;
	const TUint32 KCompDecomp = 0x510u, KCompDecompSz = 512u;
	const TUint32 KModemMem = 0x714u, KModemMemSz = 6376u;
	const TUint32 KEndOfst = 0x1ffcu;
	// ipa_utils.c IPA_2_6L endpoint mapping
	const TUint32 KLanConsEp = 2u, KCmdProdEp = 3u, KWanProdEp = 4u, KWanConsEp = 5u;
	const TUint32 KOffRoute = 0x44u;	// IPA_ROUTE_OFST_v1_1 (used by _ipa_cfg_route_v2_0)

	// BAM v1.7.0 register offsets (Linux drivers/dma/qcom/bam_dma.c bam_v1_7_reg_info)
	const TUint32 KBamCtrl = 0x00000u, KBamRev = 0x01000u, KBamNumPipes = 0x01008u, KBamCnfg = 0x0007cu;
	inline TUint32 BamPCtrl(TUint32 p) { return 0x13000u + 0x1000u * p; }
	inline TUint32 BamPRst(TUint32 p) { return 0x13004u + 0x1000u * p; }
	inline TUint32 BamPIrqStts(TUint32 p) { return 0x13010u + 0x1000u * p; }
	inline TUint32 BamPIrqClr(TUint32 p) { return 0x13014u + 0x1000u * p; }
	inline TUint32 BamPIrqEn(TUint32 p) { return 0x13018u + 0x1000u * p; }
	inline TUint32 BamPSwOfsts(TUint32 p) { return 0x13800u + 0x1000u * p; }
	inline TUint32 BamPEvntReg(TUint32 p) { return 0x13818u + 0x1000u * p; }
	inline TUint32 BamPDescAddr(TUint32 p) { return 0x1381cu + 0x1000u * p; }
	inline TUint32 BamPFifoSizes(TUint32 p) { return 0x13820u + 0x1000u * p; }
	const TUint32 KP_En = 0x02u, KP_DirRx = 0x08u, KP_SysMode = 0x20u;
	const TUint16 KDescEot = 0x4000u, KDescImme = 0x0100u;	// msm-sps.h: SPS_IOVEC_FLAG_EOT=0x4000, SPS_IOVEC_FLAG_IMME=0x0100

	// IPA v2.0/v2.6L endpoint init registers (ipa_reg.h, relative to 0x147c0000)
	inline TUint32 EpCtrl(TUint32 n) { return 0x070u + 4u * n; }
	inline TUint32 EpCfg(TUint32 n) { return 0x0c0u + 4u * n; }
	inline TUint32 EpNat(TUint32 n) { return 0x120u + 4u * n; }
	inline TUint32 EpHdr(TUint32 n) { return 0x170u + 4u * n; }
	inline TUint32 EpHdrExt(TUint32 n) { return 0x1c0u + 4u * n; }
	inline TUint32 EpHdrMetaMask(TUint32 n) { return 0x220u + 4u * n; }
	inline TUint32 EpMode(TUint32 n) { return 0x2c0u + 4u * n; }
	inline TUint32 EpAggr(TUint32 n) { return 0x320u + 4u * n; }
	inline TUint32 EpRoute(TUint32 n) { return 0x370u + 4u * n; }	// IPA_ENDP_INIT_ROUTE_n
	inline TUint32 EpHolEn(TUint32 n) { return 0x3c0u + 4u * n; }
	inline TUint32 EpDeaggr(TUint32 n) { return 0x470u + 4u * n; }
	inline TUint32 EpStatus(TUint32 n) { return 0x4c0u + 4u * n; }

	// Immediate command opcodes (ipa_hw_defs.h)
	const TUint16 KCmdV4FltInit = 3, KCmdV6FltInit = 4, KCmdV4RtInit = 7, KCmdV6RtInit = 8, KCmdHdrInitLocal = 9;
	const TUint16 KCmdDmaSharedMem = 19;

	struct SBamDesc { TUint32 iAddr; TUint16 iSize; TUint16 iFlags; };	// 8 bytes hardware descriptor

	struct SDmaBuf
		{
		DPlatChunkHw* iChunk;
		TUint8* iLin;
		TUint32 iPhys;
		TUint32 iSize;
		};

	TBool AllocDma(SDmaBuf& aBuf, TUint32 aSize)
		{
		TPhysAddr phys = 0;
		NKern::ThreadEnterCS();
		TInt r = Epoc::AllocPhysicalRam((TInt)aSize, phys, 12);
		NKern::ThreadLeaveCS();
		if (r != KErrNone || !phys || (TUint64)phys + aSize > 0x100000000ull)
			return EFalse;
		aBuf.iPhys = (TUint32)phys;
		aBuf.iSize = aSize;
		aBuf.iLin = MapPersistent(aBuf.iPhys, aSize, aBuf.iChunk);
		if (!aBuf.iLin)
			return EFalse;
		memclr(aBuf.iLin, aSize);
		return ETrue;
		}

	const TInt KDescCount = 64;		// 64 * 8 = 512 B per pipe
	const TInt KDescFifoBytes = KDescCount * 8;
	const TInt KTxSlots = 32, KTxSlotSz = 2048;
	const TInt KLanBufs = 16, KLanBufSz = 4096;
	const TInt KRxBufs = 32, KRxBufSz = 8192;	// match live LOS dl_agg_size=8192 (rx_buff_sz=7808)
	const TInt KIpMax = 1500, KRxPkts = 64, KTxPkts = 32;

	struct SBamPipe
		{
		TUint32 iEp;
		TBool iIsRx;
		SDmaBuf iRing;
		TUint32 iWriteOff;		// byte offset of next free descriptor slot (0..KDescFifoBytes-8)
		TUint32 iReadOff;		// last processed HW consumer offset
		};

	TBool gHwUp = EFalse;
	TBool gBamUp = EFalse;
	TBool gDataReady = EFalse;
	TBool gModemUp = EFalse, gInitDriverAck = EFalse, gModemReadyInd = EFalse, gIndReg = EFalse, gCompleteSent = EFalse;
	TUint32 gModemNode = 0, gModemPort = 0, gIndNode = 0, gIndPort = 0;
	TUint16 gTxn = 0;
	DPlatChunkHw* gChunk = NULL;
	DPlatChunkHw* gBamChunk = NULL;
	TUint8* gIpaBase = NULL;
	TUint8* gBamBase = NULL;

	SBamPipe gLanPipe = { KLanConsEp, ETrue,  { NULL, NULL, 0, 0 }, 0, 0 };
	SBamPipe gCmdPipe = { KCmdProdEp, EFalse, { NULL, NULL, 0, 0 }, 0, 0 };
	SBamPipe gTxPipe  = { KWanProdEp, EFalse, { NULL, NULL, 0, 0 }, 0, 0 };
	SBamPipe gRxPipe  = { KWanConsEp, ETrue,  { NULL, NULL, 0, 0 }, 0, 0 };
	SDmaBuf gTblDma = { NULL, NULL, 0, 0 };
	SDmaBuf gZeroDma = { NULL, NULL, 0, 0 };
	SDmaBuf gLanDma = { NULL, NULL, 0, 0 };
	SDmaBuf gTxDma  = { NULL, NULL, 0, 0 };
	SDmaBuf gRxDma  = { NULL, NULL, 0, 0 };
	TUint32 gLanEvents = 0;

	// CellLink (0x4e2b) state and packet queues (matching sdm670_assp/qcom_ipa.cpp)
	NFastMutex gCellLock;
	TBool gStarted = EFalse;
	TUint8 gMux = 0;
	TUint32 gTeardowns = 0, gRxPkts = 0, gTxPkts = 0, gRxDrops = 0, gTxDrops = 0;
	TUint8 gRxQ[KRxPkts][KIpMax], gTxQ[KTxPkts][KIpMax];
	TUint16 gRxQLen[KRxPkts], gTxQLen[KTxPkts];
	TInt gRxQHead = 0, gRxQCount = 0, gTxQHead = 0, gTxQCount = 0;
	TUint32 gTxInFlight = 0;
	DThread* gNotifyThread = NULL;
	TRequestStatus* gNotifyStatus = NULL;
	TBool gNotifyDue = EFalse;

	inline volatile TUint32& Reg(TUint8* aBase, TUint32 aOff) { return *(volatile TUint32*)(aBase + aOff); }

	TBool PipeInit(SBamPipe& aPipe)
		{
		if (!gBamBase || !AllocDma(aPipe.iRing, 4096))
			return EFalse;
		TUint32 p = aPipe.iEp;
		Kern::Printf("[ipa26-bam] PipeInit EP%u: desc=0x%08x sz=%d isRx=%d",
			(unsigned)p, (unsigned)aPipe.iRing.iPhys, KDescFifoBytes, (int)aPipe.iIsRx);
		// Disable + reset pipe
		Reg(gBamBase, BamPCtrl(p)) = 0;
		Dmb();
		Reg(gBamBase, BamPRst(p)) = 1;
		Dmb();
		Reg(gBamBase, BamPRst(p)) = 0;
		Dmb();
		// Clear and mask all pipe IRQs (pure polling mode)
		Reg(gBamBase, BamPIrqEn(p)) = 0;
		Reg(gBamBase, BamPIrqClr(p)) = 0xffffffffu;
		// Program descriptor FIFO base and size (in bytes)
		Reg(gBamBase, BamPDescAddr(p)) = aPipe.iRing.iPhys;
		Reg(gBamBase, BamPFifoSizes(p)) = (TUint32)KDescFifoBytes;
		aPipe.iWriteOff = 0;
		aPipe.iReadOff = 0;
		Dmb();
		// Enable pipe in system mode
		TUint32 ctrl = KP_En | KP_SysMode | (aPipe.iIsRx ? KP_DirRx : 0u);
		Reg(gBamBase, BamPCtrl(p)) = ctrl;
		Dmb();
		Kern::Printf("[ipa26-bam] PipeInit EP%u OK (p_ctrl=0x%08x)", (unsigned)p, (unsigned)Reg(gBamBase, BamPCtrl(p)));
		return ETrue;
		}

	inline void PipePush(SBamPipe& aPipe, TUint32 aAddr, TUint16 aSize, TUint16 aFlags)
		{
		SBamDesc* ring = (SBamDesc*)aPipe.iRing.iLin;
		TUint32 idx = aPipe.iWriteOff / sizeof(SBamDesc);
		ring[idx].iAddr = aAddr;
		ring[idx].iSize = aSize;
		ring[idx].iFlags = aFlags;
		aPipe.iWriteOff = (aPipe.iWriteOff + sizeof(SBamDesc)) % (TUint32)KDescFifoBytes;
		}

	inline void PipeDoorbell(SBamPipe& aPipe)
		{
		Dmb();
		Reg(gBamBase, BamPEvntReg(aPipe.iEp)) = aPipe.iWriteOff;
		}

	TBool RunTableInitCmds()
		{
		if (!AllocDma(gTblDma, 4096) || !AllocDma(gZeroDma, 8192))
			return EFalse;
		// Zero-filled header/routing/filter/SRAM init payloads in DMA RAM (matching bb-kernel-sdm660 ipa_v2/ipa.c)
		// IPA_MEM_v2_6L_RAM_V4/V6_FLT_SIZE = 88 (22 u32: pipe bitmap + 21 empty_rt ptrs)
		// IPA_MEM_v2_6L_RAM_V4/V6_RT_SIZE  = 60 (15 u32: 15 empty_rt ptrs)
		TUint32 p = gTblDma.iPhys;
		TUint32 z = gZeroDma.iPhys;
		const TUint32 KRtSize = 15u * 4u;	// 60 bytes
		const TUint32 KFltSize = 22u * 4u;	// 88 bytes (num_pipes = 20 -> bitmap + 21 ptrs)
		TUint32* rtTbl = (TUint32*)(gTblDma.iLin + 0x000);
		for (TInt i = 0; i < 15; ++i)
			rtTbl[i] = z;
		// Match-all UL routing rule for AP rt_tbl[7] -> EP9 (Q6_WAN_CONS), ipa_hw_defs.h:84
		// (en_rule=0, pipe_dest_idx=9, system=0, hdr_offset=0, proc_ctx=0)
		Wr32(gZeroDma.iLin + 0x100, (9u << 16));
		Wr32(gZeroDma.iLin + 0x104, 0);
		rtTbl[7] = z + 0x100u;
		TUint32* fltTbl = (TUint32*)(gTblDma.iLin + 0x080);
		fltTbl[0] = (0xFFFFFu << 1) | 0x1u;	// match bb-kernel ipa.c:2608
		for (TInt i = 1; i < 22; ++i)
			fltTbl[i] = z;
		// Offset 0x100: cmd payloads (each 16B aligned, ipa_hw_defs.h)
		TUint8* c = gTblDma.iLin + 0x100;
		// [0] IPA_HDR_INIT_LOCAL (9): src_addr=z, size=KModemHdrSz (320), dst_addr=KModemHdr
		Wr32(c + 0, z);
		Wr32(c + 4, KModemHdrSz | (KModemHdr << 12));
		// [1] IPA_IP_V4_ROUTING_INIT (7): addr=p+0x000, size=60, sram=KV4Rt
		Wr32(c + 16, p + 0x000u);
		Wr32(c + 20, KRtSize | (KV4Rt << 12));
		// [2] IPA_IP_V6_ROUTING_INIT (8): addr=p+0x000, size=60, sram=KV6Rt
		Wr32(c + 32, p + 0x000u);
		Wr32(c + 36, KRtSize | (KV6Rt << 16));
		// [3] IPA_IP_V4_FILTER_INIT (3): addr=p+0x080, size=88, sram=KV4Flt
		Wr32(c + 48, p + 0x080u);
		Wr32(c + 52, KFltSize | (KV4Flt << 12));
		// [4] IPA_IP_V6_FILTER_INIT (4): addr=p+0x080, size=88, sram=KV6Flt
		Wr32(c + 64, p + 0x080u);
		Wr32(c + 68, KFltSize | (KV6Flt << 16));
		// [5] IPA_DMA_SHARED_MEM (19): zero KCompDecomp (0x510, 512B)
		Wr32(c + 80, KCompDecompSz << 16);
		Wr32(c + 84, z);
		Wr32(c + 88, KCompDecomp);
		Wr32(c + 92, 0);
		// [6] IPA_DMA_SHARED_MEM (19): zero KModemMem (0x714, 6376B)
		Wr32(c + 96, KModemMemSz << 16);
		Wr32(c + 100, z);
		Wr32(c + 104, KModemMem);
		Wr32(c + 108, 0);
		Dmb();

		const TUint16 ops[7] = {
			KCmdHdrInitLocal, KCmdV4RtInit, KCmdV6RtInit, KCmdV4FltInit, KCmdV6FltInit,
			KCmdDmaSharedMem, KCmdDmaSharedMem
		};
		for (TInt i = 0; i < 7; ++i)
			PipePush(gCmdPipe, p + 0x100u + (TUint32)i * 16u, ops[i], KDescImme | ((i == 6) ? KDescEot : 0));
		TUint32 target = gCmdPipe.iWriteOff;
		Kern::Printf("[ipa26-bam] EP3 ringing doorbell target=0x%x cmd_dma=0x%08x zero_dma=0x%08x (7 cmds)",
			(unsigned)target, (unsigned)p, (unsigned)z);
		PipeDoorbell(gCmdPipe);

		TUint32 sw = 0;
		for (TInt t = 0; t < 50; ++t)
			{
			sw = Reg(gBamBase, BamPSwOfsts(KCmdProdEp)) & 0xffffu;
			if (sw == target)
				{
				Kern::Printf("[ipa26-bam] EP3 table+SRAM init cmds DONE (sw=0x%x == target=0x%x)", (unsigned)sw, (unsigned)target);
				return ETrue;
				}
			NKern::Sleep(Max(1, NKern::TimerTicks(1)));
			}
		Kern::Printf("[ipa26-bam] EP3 table init TIMEOUT (sw=0x%x target=0x%x irq=0x%08x p_ctrl=0x%08x)",
			(unsigned)sw, (unsigned)target,
			(unsigned)Reg(gBamBase, BamPIrqStts(KCmdProdEp)),
			(unsigned)Reg(gBamBase, BamPCtrl(KCmdProdEp)));
		return EFalse;
		}

	void ProgramDataEndpoints()
		{
		// Exact register values verified from live working KEY2 LOS (/sys/kernel/debug/ipa/ep_reg & gen_reg):
		//   EP2 (APPS_LAN_CONS, exception/status RX pipe)
		Reg(gIpaBase, EpCtrl(KLanConsEp)) &= ~1u;
		Reg(gIpaBase, EpCfg(KLanConsEp)) = 0;				// no checksum offload
		Reg(gIpaBase, EpHdr(KLanConsEp)) = 0x2u;			// live KEY2: 0x2
		Reg(gIpaBase, EpHdrExt(KLanConsEp)) = 0x803u;		// live KEY2: 0x803 (pad to 4B, BE, pad valid)
		Reg(gIpaBase, EpAggr(KLanConsEp)) = 0x4d1u;			// live KEY2: 0x4d1 (generic, 6KB / 500us)
		Reg(gIpaBase, EpHolEn(KLanConsEp)) = 0;
		Reg(gIpaBase, EpStatus(KLanConsEp)) = 1u;			// STATUS_EN for exception/status packets

		//   EP3 (APPS_CMD_PROD): live KEY2 HDR_EXT_3 = 0x1
		Reg(gIpaBase, EpHdrExt(KCmdProdEp)) = 0x1u;

		//   EP4 (APPS_LAN_WAN_PROD, TX): 4B QMAP header (no checksum offload -> HDR=0x44, CFG=0)
		Reg(gIpaBase, EpCtrl(KWanProdEp)) &= ~2u;
		Reg(gIpaBase, EpCfg(KWanProdEp)) = 0;
		Reg(gIpaBase, EpNat(KWanProdEp)) = 0;
		Reg(gIpaBase, EpHdr(KWanProdEp)) = 0x44u;			// 4B hdr, metadata at off 0
		Reg(gIpaBase, EpHdrExt(KWanProdEp)) = 1u;			// live KEY2: 0x1 (BE)
		Reg(gIpaBase, EpMode(KWanProdEp)) = 0x20u;			// live KEY2: 0x20 (basic, dst = EP2)
		Reg(gIpaBase, EpAggr(KWanProdEp)) = 0;				// live KEY2: 0x0 (bypass)
		Reg(gIpaBase, EpRoute(KWanProdEp)) = 0x7u;			// live KEY2: 0x7 (AP RT table index 7)
		Reg(gIpaBase, EpDeaggr(KWanProdEp)) = 0;
		// Per ref-k2-kernel ipa_dp.c:3118: APPS_LAN_WAN_PROD status goes to APPS_LAN_CONS (EP2).
		Reg(gIpaBase, EpStatus(KWanProdEp)) = 1u | (KLanConsEp << 1);

		//   EP5 (APPS_WAN_CONS, RX): live KEY2 HDR=0x2800c4, HDR_EXT=0xb, AGGR=0x2504d1
		Reg(gIpaBase, EpCtrl(KWanConsEp)) &= ~1u;
		Reg(gIpaBase, EpCfg(KWanConsEp)) = 0;				// no checksum offload
		Reg(gIpaBase, EpHdr(KWanConsEp)) = 0x002800c4u;		// live KEY2: 0x2800c4
		Reg(gIpaBase, EpHdrExt(KWanConsEp)) = 0x0bu;		// live KEY2: 0xb
		Reg(gIpaBase, EpHdrMetaMask(KWanConsEp)) = 0xff000000u;
		Reg(gIpaBase, EpAggr(KWanConsEp)) = 0x2504d1u;		// live KEY2: 0x2504d1 (close_on_eof, pkt=10, 6KB/500us)
		Reg(gIpaBase, EpHolEn(KWanConsEp)) = 0;
		Reg(gIpaBase, EpStatus(KWanConsEp)) = 0;

		//   IPA_ROUTE (0x44): live KEY2 = 0x40044 (default + frag pipe = EP2, def_hdr_table = 1)
		Reg(gIpaBase, KOffRoute) = 0x00040044u;
		Dmb();
		}

	void InitDataPipes()
		{
		if (!gBamBase || !gIpaBase)
			return;
		TInt sr0 = Smmu_IdentityMap(0x19c0u, 0);
		TInt sr1 = Smmu_IdentityMap(0x19c2u, 0);
		Kern::Printf("[ipa26-bam] anoc2_smmu S1-bypass 0x19c0->%d 0x19c2->%d", sr0, sr1);
		if (!PipeInit(gCmdPipe))
			{
			Kern::Printf("[ipa26-bam] PipeInit(EP3) failed");
			return;
			}
		TBool cmdOk = RunTableInitCmds();
		if (!cmdOk)
			{
			Kern::Printf("[ipa26-bam] keeping DataReady=0 until EP3 completes");
			return;
			}
		if (!AllocDma(gLanDma, (TUint32)(KLanBufs * KLanBufSz)) ||
			!AllocDma(gTxDma, (TUint32)(KTxSlots * KTxSlotSz)) ||
			!AllocDma(gRxDma, (TUint32)(KRxBufs * KRxBufSz)))
			{
			Kern::Printf("[ipa26-bam] AllocDma for LAN/TX/RX failed");
			return;
			}
		if (!PipeInit(gLanPipe) || !PipeInit(gTxPipe) || !PipeInit(gRxPipe))
			{
			Kern::Printf("[ipa26-bam] PipeInit(EP2/EP4/EP5) failed");
			return;
			}
		ProgramDataEndpoints();
		// Pre-post KLanBufs exception/status RX descriptors onto EP2 (APPS_LAN_CONS)
		for (TInt i = 0; i < KLanBufs; ++i)
			PipePush(gLanPipe, gLanDma.iPhys + (TUint32)(i * KLanBufSz), (TUint16)KLanBufSz, KDescEot);
		PipeDoorbell(gLanPipe);
		// Pre-post all KRxBufs RX descriptors onto EP5
		for (TInt i = 0; i < KRxBufs; ++i)
			PipePush(gRxPipe, gRxDma.iPhys + (TUint32)(i * KRxBufSz), (TUint16)KRxBufSz, KDescEot);
		PipeDoorbell(gRxPipe);
		gDataReady = ETrue;
		Kern::Printf("[ipa26-bam] *** DATA PATH UP! EP2(%d)/EP3/EP4/EP5(%d) armed, IPA_ROUTE=0x%08x, DataReady=1 ***",
			KLanBufs, KRxBufs, (unsigned)Reg(gIpaBase, KOffRoute));
		}

	void NotifyComplete(DThread* aThread, TRequestStatus* aStatus, TInt aReason)
		{
		Kern::RequestComplete(aThread, aStatus, aReason);
		NKern::ThreadEnterCS();
		aThread->Close(NULL);
		NKern::ThreadLeaveCS();
		}

	void Notify()
		{
		NKern::FMWait(&gCellLock);
		DThread* t = gNotifyDue ? gNotifyThread : NULL;
		TRequestStatus* s = gNotifyStatus;
		if (t)
			gNotifyThread = NULL, gNotifyStatus = NULL, gNotifyDue = EFalse;
		NKern::FMSignal(&gCellLock);
		if (t)
			NotifyComplete(t, s, KErrNone);
		}

	TInt Notice(TBool aArm, DThread* aThread, TRequestStatus* aStatus)
		{
		if (aArm)
			{
			if (!aStatus)
				return KErrArgument;
			NKern::ThreadEnterCS();
			aThread->Open();
			NKern::ThreadLeaveCS();
			NKern::FMWait(&gCellLock);
			DThread* dead = gNotifyThread && gNotifyThread->iExitType != EExitPending ? gNotifyThread : NULL;
			if (dead)
				gNotifyThread = NULL;
			TBool busy = gNotifyThread != NULL;
			if (!busy)
				gNotifyThread = aThread, gNotifyStatus = aStatus, gNotifyDue |= gRxQCount != 0;
			NKern::FMSignal(&gCellLock);
			if (dead)
				{
				NKern::ThreadEnterCS();
				dead->Close(NULL);
				NKern::ThreadLeaveCS();
				}
			if (busy)
				{
				NKern::ThreadEnterCS();
				aThread->Close(NULL);
				NKern::ThreadLeaveCS();
				return KErrInUse;
				}
			Notify();
			return KErrNone;
			}
		NKern::FMWait(&gCellLock);
		TBool mine = gNotifyThread == aThread;
		TRequestStatus* s = gNotifyStatus;
		if (mine)
			gNotifyThread = NULL, gNotifyStatus = NULL;
		NKern::FMSignal(&gCellLock);
		if (mine)
			NotifyComplete(aThread, s, KErrCancel);
		return KErrNone;
		}

	void DeaggregateQmap(const TUint8* aP, TUint32 aLen)
		{
		TUint32 off = 0;
		while (off + 4 <= aLen)
			{
			const TUint8* h = aP + off;
			TUint32 len = ((TUint32)h[2] << 8) | h[3];
			TUint32 pad = h[0] & 0x3fu;
			NKern::FMWait(&gCellLock);
			if (!len || off + 4 + len > aLen)
				{
				++gRxDrops;
				NKern::FMSignal(&gCellLock);
				break;
				}
			if (h[0] & 0x80u)
				{}		// QMAP command
			else if (h[1] != gMux || len <= pad || len - pad > (TUint32)KIpMax || gRxQCount == KRxPkts)
				++gRxDrops;
			else
				{
				TInt slot = (gRxQHead + gRxQCount++) % KRxPkts;
				memcpy(gRxQ[slot], h + 4, len - pad);
				gRxQLen[slot] = (TUint16)(len - pad);
				++gRxPkts;
				gNotifyDue = ETrue;
				}
			NKern::FMSignal(&gCellLock);
			off += 4 + len;
			}
		}

	void PollData()
		{
		if (!gDataReady || !gBamBase)
			return;
		// 0. Always recycle EP2 (APPS_LAN_CONS) exception/status RX descriptors (matches sdm670_assp)
		TUint32 lanSw = Reg(gBamBase, BamPSwOfsts(KLanConsEp)) & 0xfff8u;
		TBool lanDoorbell = EFalse;
		for (TInt guard = 0; guard < KDescCount && gLanPipe.iReadOff != lanSw && lanSw < (TUint32)KDescFifoBytes; ++guard)
			{
			TUint32 idx = gLanPipe.iReadOff / sizeof(SBamDesc);
			SBamDesc* ring = (SBamDesc*)gLanPipe.iRing.iLin;
			Dmb();
			TUint32 bufIdx = (ring[idx].iAddr - gLanDma.iPhys) / (TUint32)KLanBufSz;
			if (bufIdx < (TUint32)KLanBufs)
				{
				if (gLanEvents < 4)
					{
					const TUint8* d = gLanDma.iLin + bufIdx * (TUint32)KLanBufSz;
					TUint16 l = ring[idx].iSize;
					Kern::Printf("[ipa26-ep2#%u] len=%u %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x | %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x %02x%02x%02x%02x",
						(unsigned)gLanEvents, (unsigned)l,
						d[0],d[1],d[2],d[3],d[4],d[5],d[6],d[7],d[8],d[9],d[10],d[11],d[12],d[13],d[14],d[15],
						d[16],d[17],d[18],d[19],d[20],d[21],d[22],d[23],d[24],d[25],d[26],d[27],d[28],d[29],d[30],d[31]);
					}
				PipePush(gLanPipe, gLanDma.iPhys + bufIdx * (TUint32)KLanBufSz, (TUint16)KLanBufSz, KDescEot);
				lanDoorbell = ETrue;
				++gLanEvents;
				}
			gLanPipe.iReadOff = (gLanPipe.iReadOff + sizeof(SBamDesc)) % (TUint32)KDescFifoBytes;
			}
		if (lanDoorbell)
			{
			PipeDoorbell(gLanPipe);
			Kern::Printf("[ipa26-bam] EP2 LAN_RX event! total=%u", (unsigned)gLanEvents);
			}

		// Visibility: monitor EP2/EP4/EP5 HW offsets even before DataStart(mux) so we see any modem RX/status traffic
		// during WDS START_NETWORK (12.4s IPv6 RA window / 10.5s IPv4 assert window).
		static TUint32 sPrevSw2 = 0, sPrevSw4 = 0, sPrevSw5 = 0;
		TUint32 sw2Now = Reg(gBamBase, BamPSwOfsts(KLanConsEp)) & 0xfff8u;
		TUint32 sw4Now = Reg(gBamBase, BamPSwOfsts(KWanProdEp)) & 0xfff8u;
		TUint32 sw5Now = Reg(gBamBase, BamPSwOfsts(KWanConsEp)) & 0xfff8u;
		if (sw2Now != sPrevSw2 || sw4Now != sPrevSw4 || sw5Now != sPrevSw5)
			{
			Kern::Printf("[ipa26-bam] SW_OFST changed: EP2=%x->%x EP4=%x->%x EP5=%x->%x (started=%d)",
				(unsigned)sPrevSw2, (unsigned)sw2Now,
				(unsigned)sPrevSw4, (unsigned)sw4Now,
				(unsigned)sPrevSw5, (unsigned)sw5Now,
				(int)gStarted);
			sPrevSw2 = sw2Now; sPrevSw4 = sw4Now; sPrevSw5 = sw5Now;
			}

		// One-shot post-START_NETWORK hardware status snapshot (at +2s and +8s)
		static TUint32 sSnStartTick = 0;
		static TInt sSnSnap = 0;
		if (gDiagPostStartNet && sSnSnap < 2)
			{
			TUint32 now = NKern::TickCount();
			if (!sSnStartTick) sSnStartTick = now;
			TUint32 thresh = (sSnSnap == 0) ? (TUint32)NKern::TimerTicks(2000) : (TUint32)NKern::TimerTicks(8000);
			if ((TUint32)(now - sSnStartTick) >= thresh)
				{
				++sSnSnap;
				Kern::Printf("[ipa26-snap#%d] EP2 c=%08x ev=%08x sw=%08x irq=%08x | EP4 c=%08x ev=%08x sw=%08x | EP5 c=%08x ev=%08x sw=%08x irq=%08x",
					sSnSnap,
					(unsigned)Reg(gBamBase, BamPCtrl(2)), (unsigned)Reg(gBamBase, BamPEvntReg(2)),
					(unsigned)Reg(gBamBase, BamPSwOfsts(2)), (unsigned)Reg(gBamBase, BamPIrqStts(2)),
					(unsigned)Reg(gBamBase, BamPCtrl(4)), (unsigned)Reg(gBamBase, BamPEvntReg(4)),
					(unsigned)Reg(gBamBase, BamPSwOfsts(4)),
					(unsigned)Reg(gBamBase, BamPCtrl(5)), (unsigned)Reg(gBamBase, BamPEvntReg(5)),
					(unsigned)Reg(gBamBase, BamPSwOfsts(5)), (unsigned)Reg(gBamBase, BamPIrqStts(5)));
				Kern::Printf("[ipa26-snap#%d] IPA ver=%08x route=%08x comp=%08x bam_cnfg=%08x",
					sSnSnap,
					(unsigned)Reg(gIpaBase, KOffVersion), (unsigned)Reg(gIpaBase, KOffRoute),
					(unsigned)Reg(gIpaBase, KOffCompCfg), (unsigned)Reg(gBamBase, KBamCnfg));
				Kern::Printf("[ipa26-snap#%d] EP4 mode=%08x rt=%08x hdr=%08x st=%08x | EP5 hdr=%08x hext=%08x aggr=%08x",
					sSnSnap,
					(unsigned)Reg(gIpaBase, EpMode(4)), (unsigned)Reg(gIpaBase, EpRoute(4)),
					(unsigned)Reg(gIpaBase, EpHdr(4)), (unsigned)Reg(gIpaBase, EpStatus(4)),
					(unsigned)Reg(gIpaBase, EpHdr(5)), (unsigned)Reg(gIpaBase, EpHdrExt(5)),
					(unsigned)Reg(gIpaBase, EpAggr(5)));
				TUint32 ipaSmp = 0;
				TInt ipaSmpR = Smp2p_InRaw(KSmemHostModem, "ipa", ipaSmp);
				Kern::Printf("[ipa26-snap#%d] ep_ctrl[2,4,5]=%08x %08x %08x | shmem=%08x/%08x en_pipes=%08x ee0_irq=%08x | smp2p_ipa=(r=%d v=%08x)",
					sSnSnap,
					(unsigned)Reg(gIpaBase, EpCtrl(2)), (unsigned)Reg(gIpaBase, EpCtrl(4)), (unsigned)Reg(gIpaBase, EpCtrl(5)),
					(unsigned)Reg(gIpaBase, 0x50), (unsigned)Reg(gIpaBase, 0x54),
					(unsigned)Reg(gIpaBase, 0x5dc), (unsigned)Reg(gIpaBase, 0x1008),
					ipaSmpR, (unsigned)ipaSmp);
				Kern::Printf("[ipa26-snap#%d] uc_sram[0..5]=%08x %08x %08x %08x %08x %08x | tbl=[v4f:%08x v6f:%08x v4r:%08x v6r:%08x]",
					sSnSnap,
					(unsigned)Reg(gIpaBase, KOffSramFirst + 0x00), (unsigned)Reg(gIpaBase, KOffSramFirst + 0x04),
					(unsigned)Reg(gIpaBase, KOffSramFirst + 0x08), (unsigned)Reg(gIpaBase, KOffSramFirst + 0x0c),
					(unsigned)Reg(gIpaBase, KOffSramFirst + 0x10), (unsigned)Reg(gIpaBase, KOffSramFirst + 0x14),
					(unsigned)Reg(gIpaBase, KOffSramFirst + KV4Flt), (unsigned)Reg(gIpaBase, KOffSramFirst + KV6Flt),
					(unsigned)Reg(gIpaBase, KOffSramFirst + KV4Rt), (unsigned)Reg(gIpaBase, KOffSramFirst + KV6Rt));
				}
			}
		// Answer modem SMP2P "ipa" clock query if present (matching sdm670_assp/qcom_ipa.cpp:950)
		static TUint32 sIpaClkGen = ~0u;
		TUint32 ipaReq = 0, ipaGen = Smp2p_Generation(KSmemHostModem);
		if (ipaGen != sIpaClkGen && Smp2p_InRaw(KSmemHostModem, "ipa", ipaReq) == KErrNone)
			{
			TInt sr = Smp2p_Set(KSmemHostModem, "ipa", 2, 2, ipaGen);
			if (sr == KErrNone) sr = Smp2p_Set(KSmemHostModem, "ipa", 1, 1, ipaGen);
			if (sr == KErrNone)
				{
				sIpaClkGen = ipaGen;
				Kern::Printf("[ipa26] answered SMP2P \"ipa\" clock query req=0x%x gen=%u", (unsigned)ipaReq, (unsigned)ipaGen);
				}
			}

		NKern::FMWait(&gCellLock);
		TBool started = gStarted;
		TUint8 mux = gMux;
		NKern::FMSignal(&gCellLock);
		if (!started)
			return;

		// 1. Reclaim completed TX descriptors on EP4 (masked & bounded so HW garbage can never hang)
		TUint32 txSw = Reg(gBamBase, BamPSwOfsts(KWanProdEp)) & 0xfff8u;
		for (TInt guard = 0; guard < KDescCount && gTxPipe.iReadOff != txSw && txSw < (TUint32)KDescFifoBytes; ++guard)
			{
			gTxPipe.iReadOff = (gTxPipe.iReadOff + sizeof(SBamDesc)) % (TUint32)KDescFifoBytes;
			if (gTxInFlight)
				--gTxInFlight;
			}

		// 2. Drain completed RX descriptors on EP5 (masked & bounded)
		TUint32 rxSw = Reg(gBamBase, BamPSwOfsts(KWanConsEp)) & 0xfff8u;
		TBool rxDoorbell = EFalse;
		static TUint8 sRxCopy[KRxBufSz] __attribute__((aligned(16)));
		for (TInt guard = 0; guard < KDescCount && gRxPipe.iReadOff != rxSw && rxSw < (TUint32)KDescFifoBytes; ++guard)
			{
			TUint32 idx = gRxPipe.iReadOff / sizeof(SBamDesc);
			SBamDesc* ring = (SBamDesc*)gRxPipe.iRing.iLin;
			Dmb();
			TUint16 n = ring[idx].iSize;
			TUint32 bufIdx = (ring[idx].iAddr - gRxDma.iPhys) / (TUint32)KRxBufSz;
			if (bufIdx < (TUint32)KRxBufs && n >= 4 && n <= (TUint16)KRxBufSz)
				{
				static TInt sRxLog = 0;
				if (sRxLog < 4)
					{
					const TUint8* d = gRxDma.iLin + bufIdx * (TUint32)KRxBufSz;
					Kern::Printf("[ipa26-ep5#%d] len=%u %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x",
						sRxLog++, (unsigned)n,
						d[0],d[1],d[2],d[3],d[4],d[5],d[6],d[7],d[8],d[9],d[10],d[11]);
					}
				memcpy(sRxCopy, gRxDma.iLin + bufIdx * KRxBufSz, (n + 15u) & ~15u);
				DeaggregateQmap(sRxCopy, n);
				}
			if (bufIdx < (TUint32)KRxBufs)
				{
				PipePush(gRxPipe, gRxDma.iPhys + bufIdx * (TUint32)KRxBufSz, (TUint16)KRxBufSz, KDescEot);
				rxDoorbell = ETrue;
				}
			gRxPipe.iReadOff = (gRxPipe.iReadOff + sizeof(SBamDesc)) % (TUint32)KDescFifoBytes;
			}
		if (rxDoorbell)
			PipeDoorbell(gRxPipe);

		// 3. Submit queued uplink IP packets on EP4 with 4-byte QMAP header
		TBool txDoorbell = EFalse;
		while (gTxInFlight < (TUint32)KTxSlots)
			{
			TUint32 slotIdx = gTxPipe.iWriteOff / sizeof(SBamDesc);
			TUint8* slot = gTxDma.iLin + (slotIdx % (TUint32)KTxSlots) * KTxSlotSz;
			NKern::FMWait(&gCellLock);
			TInt n = gTxQCount ? gTxQLen[gTxQHead] : 0;
			if (n)
				{
				slot[0] = 0;
				slot[1] = mux;
				slot[2] = (TUint8)(n >> 8);
				slot[3] = (TUint8)n;
				memcpy(slot + 4, gTxQ[gTxQHead], n);
				gTxQHead = (gTxQHead + 1) % KTxPkts;
				--gTxQCount;
				++gTxPkts;
				}
			NKern::FMSignal(&gCellLock);
			if (!n)
				break;
			PipePush(gTxPipe, gTxDma.iPhys + (slotIdx % (TUint32)KTxSlots) * (TUint32)KTxSlotSz,
				(TUint16)(n + 4), KDescEot);
			++gTxInFlight;
			txDoorbell = ETrue;
			}
		if (txDoorbell)
			PipeDoorbell(gTxPipe);
		Notify();
		}

	void InitHw()
		{
		TInt r = AthenaRpm_IpaVote();
		Kern::Printf("[ipa26] AthenaRpm_IpaVote -> %d", r);
		if (r != KErrNone)
			return;
		NKern::ThreadEnterCS();
		r = DPlatChunkHw::New(gChunk, KIpaBase, KIpaMapSize, EMapAttrSupRw | EMapAttrFullyBlocking);
		NKern::ThreadLeaveCS();
		if (r != KErrNone || !gChunk)
			{
			Kern::Printf("[ipa26] DPlatChunkHw map 0x%x+%x failed r=%d", (unsigned)KIpaBase, (unsigned)KIpaMapSize, r);
			return;
			}
		TUint8* base = (TUint8*)gChunk->LinearAddress();
		gIpaBase = base;
		Kern::Printf("[ipa26] mapped 0x%x+%x -> va=%08x, reading VERSION (read-only first)...",
			(unsigned)KIpaBase, (unsigned)KIpaMapSize, (unsigned)base);
		TUint32 verPre = Reg(base, KOffVersion);
		Kern::Printf("[ipa26] VERSION(pre-reset)=0x%08x COMP_CFG=0x%08x BCR=0x%08x BAM_CNFG=0x%08x",
			(unsigned)verPre, (unsigned)Reg(base, KOffCompCfg), (unsigned)Reg(base, KOffBcr), (unsigned)Reg(base, KOffBamCnfg));
		if (!verPre)
			{
			Kern::Printf("[ipa26] IPA_VERSION read 0 before reset; skipping writes");
			return;
			}
		// Skip SW_RESET if already live/clocked (avoid bus hang); only enable COMP_CFG + BCR + SRAM canaries.
		// NOTE: IPA_BAM_CNFG_BITS (0x7c) belongs to BAM MMIO (0x14784000), NOT IPA core (0x147c007c == EpCtrl(3))!
		Reg(base, KOffCompCfg) = 0x11;			// enable IPA (bit0) + 2x fast clock (bit4)
		__asm__ __volatile__("dmb sy" ::: "memory");
		Reg(base, KOffBcr) = 0x001fff7fu;		// exact bb-kernel-sdm660 IPA_BCR_REG_VAL (ipa_utils.c:41)
		// _ipa_init_sram_v2_6L() canaries from ipa.c:2296..2309
		const TUint32 canaries[] = {
			KV4Flt - 4, KV4Flt, KV6Flt - 4, KV6Flt, KV4Rt - 4, KV4Rt, KV6Rt,
			KModemHdr, KCompDecomp - 4, KCompDecomp, KModemMem, KEndOfst
		};
		for (TInt i = 0; i < (TInt)(sizeof(canaries) / sizeof(canaries[0])); ++i)
			Reg(base, KOffSramFirst + canaries[i]) = KCanary;
		__asm__ __volatile__("dmb sy" ::: "memory");
		gHwUp = ETrue;
		TInt smr = Smem_Alloc(KSmemHostModem, 497, 0x2000);	// SMEM_IPA_FILTER_TABLE, matching sdm670_assp/qcom_ipa.cpp:981
		Kern::Printf("[ipa26] IPA v2.6L UP! ver=0x%08x bam_cnfg=0x%08x bcr=0x%08x smem497=%d (12 SRAM canaries written)",
			(unsigned)verPre, (unsigned)Reg(base, KOffBamCnfg), (unsigned)Reg(base, KOffBcr), smr);

		// T4b-2: BAM v1.7 probe using exact bam_v1_7_reg_info offsets (rev=0x1000, num_pipes=0x1008)
		NKern::ThreadEnterCS();
		TInt br = DPlatChunkHw::New(gBamChunk, KBamBase, KBamMapSize, EMapAttrSupRw | EMapAttrFullyBlocking);
		NKern::ThreadLeaveCS();
		if (br == KErrNone && gBamChunk)
			{
			TUint8* bam = (TUint8*)gBamChunk->LinearAddress();
			gBamBase = bam;
			// ipa.c:3494: write IPA_BAM_CNFG_BITS_VALv2_0 (0xffffe004) to BAM_BASE + 0x7c
			Reg(bam, KBamCnfg) = 0xffffe004u;
			Dmb();
			TUint32 bCtrl = Reg(bam, KBamCtrl), bRev = Reg(bam, KBamRev);
			TUint32 bNp = Reg(bam, KBamNumPipes), bCnfg = Reg(bam, KBamCnfg);
			TUint32 p2 = Reg(bam, BamPCtrl(2)), p3 = Reg(bam, BamPCtrl(3));
			TUint32 p4 = Reg(bam, BamPCtrl(4)), p5 = Reg(bam, BamPCtrl(5));
			gBamUp = (bRev != 0 && bRev != 0xffffffffu && (bNp & 0xffu) >= 6u);
			Kern::Printf("[ipa26-bam] ctrl=0x%08x rev=0x%08x num_pipes=0x%08x cnfg=0x%08x (up=%d)",
				(unsigned)bCtrl, (unsigned)bRev, (unsigned)bNp, (unsigned)bCnfg, (int)gBamUp);
			Kern::Printf("[ipa26-bam] p_ctrl[2..5]=%08x %08x %08x %08x",
				(unsigned)p2, (unsigned)p3, (unsigned)p4, (unsigned)p5);
			// Only arm pipes after verifying EE0 owns >= 6 pipes and BAM_REVISION looks valid.
			if (gBamUp)
				InitDataPipes();
			}
		else
			Kern::Printf("[ipa26-bam] map 0x%x+%x failed r=%d", (unsigned)KBamBase, (unsigned)KBamMapSize, br);
		}

	void SendInitDriver(TWcnQrtrSendFn aSend)
		{
		if (!aSend || !gHwUp || !gModemUp)
			return;
		TUint8 hdr[8], v4rt[8], v6rt[8], mmem[8], zip[8];
		Wr32(hdr, KModemHdr); Wr32(hdr + 4, KModemHdr + KModemHdrSz - 1);
		Wr32(v4rt, KV4Rt); Wr32(v4rt + 4, 6);
		Wr32(v6rt, KV6Rt); Wr32(v6rt + 4, 6);
		Wr32(mmem, KModemMem); Wr32(mmem + 4, KModemMemSz);
		Wr32(zip, KCompDecomp); Wr32(zip + 4, KCompDecomp + KCompDecompSz - 1);
		TUint8 buf[160];
		SQmiB b;
		b.Init(KQmiRequest, ++gTxn, 0x21, buf, sizeof(buf));
		b.U32(0x10, 3)							// platform_type = MSM_ANDROID
		 .Tlv(0x11, hdr, 8)
		 .Tlv(0x12, v4rt, 8)
		 .Tlv(0x13, v6rt, 8)
		 .U32(0x14, KV4Flt)
		 .U32(0x15, KV6Flt)
		 .Tlv(0x16, mmem, 8)
		 .U32(0x17, KWanConsEp)
		 .Tlv(0x1b, zip, 8);
		Kern::Printf("[ipa26] TX INIT_DRIVER (0x21) -> %u:%u", (unsigned)gModemNode, (unsigned)gModemPort);
		aSend(KQrtrTypeData, KPortIpa, gModemNode, gModemPort, buf, b.Finish());
		}

	void MaybeSendComplete(TWcnQrtrSendFn aSend)
		{
		// KEY2 ipa_qmi_service.c:123 & 884: QMI_IPA_MASTER_DRIVER_INIT_COMPLETE_IND_V01 (0x22)
		// is an INDICATION (type=4) carrying TLV 0x02 {0,0,0,0}, sent to curr_conn (gIndNode:gIndPort,
		// the modem client that sent INDICATION_REGISTER_REQ 0x20), NOT gModemPort (0x31:2 server).
		if (!gCompleteSent && gInitDriverAck && gIndReg && gIndPort && aSend && gModemUp)
			{
			gCompleteSent = ETrue;
			TUint8 buf[32], ok4[4] = { 0, 0, 0, 0 };
			SQmiB b;
			b.Init(KQmiIndication, ++gTxn, 0x22, buf, sizeof(buf));
			b.Tlv(0x02, ok4, 4);
			Kern::Printf("[ipa26] *** TX MASTER_DRIVER_INIT_COMPLETE_IND (0x22, ty=4) -> %u:%u ***",
				(unsigned)gIndNode, (unsigned)gIndPort);
			aSend(KQrtrTypeData, KPortIpa, gIndNode, gIndPort, buf, b.Finish());
			}
		}

	void HandleMsg(const SQmi& aM, TUint32 aSrcNode, TUint32 aSrcPort, TWcnQrtrSendFn aSend)
		{
		if (aM.iTy == KQmiResponse && aM.iId == 0x21)
			{
			TInt rn = 0;
			const TUint8* r = QmiTlv(aM, 0x02, rn);
			TUint16 res = (r && rn >= 4) ? Rd16(r) : 0xffff;
			TUint16 err = (r && rn >= 4) ? Rd16(r + 2) : 0xffff;
			Kern::Printf("[ipa26] RX INIT_DRIVER resp res=%u err=%u", res, err);
			if (res == 0) { gInitDriverAck = ETrue; MaybeSendComplete(aSend); }
			}
		else if (aM.iTy == KQmiResponse && aM.iId == 0x22)
			{
			TInt rn = 0;
			const TUint8* r = QmiTlv(aM, 0x02, rn);
			Kern::Printf("[ipa26] *** RX INIT_COMPLETE resp res=%u err=%u ***",
				(r && rn >= 4) ? Rd16(r) : 0xffff, (r && rn >= 4) ? Rd16(r + 2) : 0xffff);
			}
		else if (aM.iTy == KQmiResponse && aM.iId == 0x24)
			{
			TInt rn = 0;
			const TUint8* r = QmiTlv(aM, 0x02, rn);
			Kern::Printf("[ipa26] *** RX FILTER_INSTALLED_NOTIF (0x24) resp res=%u err=%u ***",
				(r && rn >= 4) ? Rd16(r) : 0xffff, (r && rn >= 4) ? Rd16(r + 2) : 0xffff);
			}
		else if (aM.iTy == KQmiRequest)
			{
			if (aM.iId == 0x35 || aM.iId == 0x20 || aM.iId == 0x23 || aM.iId == 0x27)
				{
				// Single-threaded bring-up supervisor: keep large QMI reply buffers static to avoid stack pressure.
				static TUint8 sBuf[384];
				static TUint8 sHlist[1 + 32 * 8];
				static TUint8 sNbuf[320];
				static TUint8 sIlist[1 + 32 * 8];
				static TUint32 sNotifHdl[32];
				static TUint32 sNotifIdx[32];
				TUint8 notifCnt = 0;
				TUint8 ok4[4] = { 0, 0, 0, 0 };
				SQmiB b;
				b.Init(KQmiResponse, aM.iTxn, aM.iId, sBuf, sizeof(sBuf));
				b.Tlv(0x02, ok4, 4);
				// KEY2 ipa_qmi_service_v01.c:
				//   0x23 = QMI_IPA_INSTALL_FILTER_RULE_REQ_V01 (TLV 0x10 = filter_spec_list)
				//   0x27 = QMI_IPA_CONFIG_REQ_V01              (TLV 0x10 = peripheral_type u32)
				if (aM.iId == 0x23)
					{
					TInt fn = 0;
					const TUint8* fl = QmiTlv(aM, 0x10, fn);
					if (fl && fn >= 1)
						{
						TUint8 cnt = fl[0];
						TInt stride = cnt ? (fn - 1) / (TInt)cnt : 0;
						TInt rem = cnt ? (fn - 1) % (TInt)cnt : 0;
						Kern::Printf("[ipa26] 0x23 INSTALL_FILTER_RULE tlv10 fn=%d cnt=%u stride=%d rem=%d",
							fn, (unsigned)cnt, stride, rem);
						if (cnt > 0 && cnt <= 32 && stride >= 8 && rem == 0)
							{
							sHlist[0] = cnt;
							TUint32 v4Idx = 0, v6Idx = 0;
							for (TUint8 i = 0; i < cnt; ++i)
								{
								const TUint8* entry = fl + 1 + (TInt)i * stride;
								TUint32 specId = Rd32(entry);
								TUint32 ipType = Rd32(entry + 4);
								TUint32 hdl = 0x69u + i;	// UL_FILTER_RULE_HANDLE_START + i
								Wr32(sHlist + 1 + (TInt)i * 8, specId);
								Wr32(sHlist + 1 + (TInt)i * 8 + 4, hdl);
								sNotifHdl[i] = hdl;
								sNotifIdx[i] = (ipType == 1) ? v6Idx++ : v4Idx++;
								if (i < 4)
									Kern::Printf("[ipa26]   rule[%u] specId=%u ip=%u -> hdl=0x%x idx=%u",
										(unsigned)i, (unsigned)specId, (unsigned)ipType, (unsigned)hdl, (unsigned)sNotifIdx[i]);
								}
							notifCnt = cnt;
							b.Tlv(0x10, sHlist, 1 + (TInt)cnt * 8);
							Kern::Printf("[ipa26] 0x23 reply TLV 0x10 cnt=%u (handles 0x69..0x%x)", (unsigned)cnt, (unsigned)(0x69u + cnt - 1));
							}
						}
					}
				if (aM.iId == 0x27)
					{
					TInt pn = 0;
					const TUint8* pv = QmiTlv(aM, 0x10, pn);
					Kern::Printf("[ipa26] RX CONFIG_REQ (0x27) from %u:%u periph=%u (pn=%d) -> OK",
						(unsigned)aSrcNode, (unsigned)aSrcPort, (pv && pn >= 4) ? (unsigned)Rd32(pv) : 0u, pn);
					}
				aSend(KQrtrTypeData, KPortIpa, aSrcNode, aSrcPort, sBuf, b.Finish());
				if (aM.iId == 0x23 && notifCnt > 0 && gModemUp)
					{
					TUint8 st2[2] = { 0, 0 };
					sIlist[0] = notifCnt;
					for (TUint8 i = 0; i < notifCnt; ++i)
						{
						Wr32(sIlist + 1 + (TInt)i * 8, sNotifHdl[i]);
						Wr32(sIlist + 1 + (TInt)i * 8 + 4, sNotifIdx[i]);
						}
					SQmiB nb;
					nb.Init(KQmiRequest, ++gTxn, 0x24, sNbuf, sizeof(sNbuf));
					nb.U32(0x01, KWanProdEp)
					  .Tlv(0x02, st2, 2)
					  .Tlv(0x03, sIlist, 1 + (TInt)notifCnt * 8);
					Kern::Printf("[ipa26] TX FILTER_INSTALLED_NOTIF (0x24) -> %u:%u ep=%u cnt=%u",
						(unsigned)gModemNode, (unsigned)gModemPort, (unsigned)KWanProdEp, (unsigned)notifCnt);
					aSend(KQrtrTypeData, KPortIpa, gModemNode, gModemPort, sNbuf, nb.Finish());
					}
				if (aM.iId == 0x35) { gModemReadyInd = ETrue; Kern::Printf("[ipa26] RX DRIVER_INIT_COMPLETE (0x35) from %u:%u -> OK", (unsigned)aSrcNode, (unsigned)aSrcPort); }
				if (aM.iId == 0x20) { gIndReg = ETrue; gIndNode = aSrcNode; gIndPort = aSrcPort; Kern::Printf("[ipa26] RX INDICATION_REGISTER (0x20) from %u:%u -> OK", (unsigned)aSrcNode, (unsigned)aSrcPort); }
				if (aM.iId == 0x23) { Kern::Printf("[ipa26] RX INSTALL_FILTER_RULE (0x23) from %u:%u -> OK", (unsigned)aSrcNode, (unsigned)aSrcPort); }
				MaybeSendComplete(aSend);
				}
			else
				{
				Kern::Printf("[ipa26] RX modem IPA req id=0x%x txn=%u (ignored per Linux)", (unsigned)aM.iId, (unsigned)aM.iTxn);
				}
			}
		}
	}

void AthenaIpa_HwInit() { IpaV26::InitHw(); }
TBool Ipa_IsDataReady() { return IpaV26::gDataReady; }

// T4b-2: Complete 0x4e2b CellLink ABI (matching sdm670_assp/qcom_ipa.cpp Ipa_CellLinkHal verbatim).
TInt Ipa_CellLinkHal(TAny* a1, TAny* a2)
	{
	TInt op = (TInt)(TLinAddr)a1;
	DThread* t = &Kern::CurrentThread();
	if (op == 1)
		{
		TUint8 b[24];
		NKern::FMWait(&IpaV26::gCellLock);
		b[0] = (TUint8)IpaV26::gDataReady;
		b[1] = (TUint8)IpaV26::gStarted;
		b[2] = IpaV26::gMux;
		b[3] = 1;
		TUint32 w[5] = { IpaV26::gTeardowns, IpaV26::gRxPkts, IpaV26::gTxPkts, IpaV26::gRxDrops, IpaV26::gTxDrops };
		NKern::FMSignal(&IpaV26::gCellLock);
		memcpy(b + 4, w, sizeof(w));
		TInt max = Kern::ThreadGetDesMaxLength(t, a2);
		if (max < 4)
			return KErrArgument;
		return Kern::ThreadDesWrite(t, a2, TPtrC8(b, Min(max, (TInt)sizeof(b))), 0, KChunkShiftBy0, NULL);
		}
	if (!IpaV26::gDataReady)
		return KErrNotReady;
	if (op == 10 || op == 11)
		return IpaV26::Notice(op == 10, t, (TRequestStatus*)a2);
	if (op == 2 || op == 3)
		{
		TInt mux = (TInt)(TLinAddr)a2;
		if (op == 2 && (mux < 1 || mux > 254))
			return KErrArgument;
		NKern::FMWait(&IpaV26::gCellLock);
		TInt r = KErrNone;
		if (op == 2)
			{
			if (IpaV26::gStarted)
				r = (IpaV26::gMux == (TUint8)mux) ? KErrNone : KErrInUse;
			else
				{
				IpaV26::gStarted = ETrue;
				IpaV26::gMux = (TUint8)mux;
				IpaV26::gNotifyDue = ETrue;
				Kern::Printf("[ipa26-bam] CellLink started, mux=%d", mux);
				}
			}
		else
			{
			IpaV26::gStarted = EFalse;
			IpaV26::gMux = 0;
			IpaV26::gRxQCount = 0;
			IpaV26::gTxDrops += (TUint32)IpaV26::gTxQCount;
			IpaV26::gTxQCount = 0;
			IpaV26::gNotifyDue = ETrue;
			}
		NKern::FMSignal(&IpaV26::gCellLock);
		IpaV26::Notify();
		return r;
		}
	if (op != 8 && op != 9)
		return KErrArgument;
	NKern::ThreadEnterCS();
	TUint8* buf = (TUint8*)Kern::Alloc(IpaV26::KIpMax);
	NKern::ThreadLeaveCS();
	if (!buf)
		return KErrNoMemory;
	TInt r = KErrNone, n = 0;
	if (op == 8)
		{
		NKern::FMWait(&IpaV26::gCellLock);
		if (IpaV26::gRxQCount)
			{
			n = IpaV26::gRxQLen[IpaV26::gRxQHead];
			memcpy(buf, IpaV26::gRxQ[IpaV26::gRxQHead], n);
			IpaV26::gRxQHead = (IpaV26::gRxQHead + 1) % IpaV26::KRxPkts;
			--IpaV26::gRxQCount;
			}
		NKern::FMSignal(&IpaV26::gCellLock);
		r = !n ? KErrNotReady : Kern::ThreadDesWrite(t, a2, TPtrC8(buf, n), 0, KChunkShiftBy0, NULL);
		}
	else
		{
		n = a2 ? Kern::ThreadGetDesLength(t, a2) : 0;
		TPtr8 des(buf, IpaV26::KIpMax);
		if (n < 20 || n > IpaV26::KIpMax || Kern::ThreadDesRead(t, a2, des, 0, KChunkShiftBy0) != KErrNone ||
			((buf[0] >> 4) != 4 && (buf[0] >> 4) != 6))
			r = KErrArgument;
		else
			{
			NKern::FMWait(&IpaV26::gCellLock);
			if (!IpaV26::gStarted)
				r = KErrNotReady;
			else if (IpaV26::gTxQCount == IpaV26::KTxPkts)
				{
				r = KErrOverflow;
				++IpaV26::gTxDrops;
				}
			else
				{
				TInt slot = (IpaV26::gTxQHead + IpaV26::gTxQCount++) % IpaV26::KTxPkts;
				memcpy(IpaV26::gTxQ[slot], buf, n);
				IpaV26::gTxQLen[slot] = (TUint16)n;
				}
			NKern::FMSignal(&IpaV26::gCellLock);
			}
		}
	NKern::ThreadEnterCS();
	Kern::Free(buf);
	NKern::ThreadLeaveCS();
	return r;
	}

// ------------------------------------------------------------------ Phase T1: Read-only Telephony QMI probe (DMS/UIM/NAS/PDC)
// Reuses reference/neohw crates/modem QMI service IDs/ports and KEY2 VoLTE PDC doc (service 0x24 GET_SELECTED).
// Strictly read-only: no NV/EFS writes, no PDC SET_SELECTED/ACTIVATE yet.
struct STelSvc { TBool iUp; TUint32 iNode, iPort; TUint16 iTxn; TBool iQueried; };
STelSvc gDms = { EFalse, 0, 0, 0, EFalse };
STelSvc gUim = { EFalse, 0, 0, 0, EFalse };
STelSvc gNas = { EFalse, 0, 0, 0, EFalse };
STelSvc gPdc = { EFalse, 0, 0, 0, EFalse };
TBool gPdcRegSent = EFalse;
TBool gSim1Ready = EFalse;
TBool gPdcSwitchSent = EFalse;
TBool gPdcTriedSub1 = EFalse;

void TelPdcSendSetSelected(TWcnQrtrSendFn aSend, TUint32 aSub)
	{
	static const TUint8 KVolte8ae9[20] = {
		0x8a, 0xe9, 0xd9, 0xe3, 0xdf, 0xc2, 0xb1, 0x39, 0x02, 0x4b,
		0xc8, 0xca, 0xe9, 0x10, 0x60, 0xca, 0xbd, 0x29, 0x24, 0x81
	};
	TUint8 cfg[25];
	Wr32(cfg, 1);					// config_type = 1 (SW)
	cfg[4] = 20;					// id_len = 20
	memcpy(cfg + 5, KVolte8ae9, 20);
	TUint8 buf[96];
	SQmiB b;
	b.Init(KQmiRequest, ++gPdc.iTxn, 0x23, buf, sizeof(buf));
	b.Tlv(0x01, cfg, sizeof(cfg)).U32(0x10, 0xfffeu).U32(0x13, aSub);
	Kern::Printf("[tel-pdc] sending SET_SELECTED 8ae9 (sub=%u)", (unsigned)aSub);
	aSend(KQrtrTypeData, KPortPdc, gPdc.iNode, gPdc.iPort, buf, b.Finish());
	}

void TelPdcSendActivate(TWcnQrtrSendFn aSend, TUint32 aSub)
	{
	TUint8 buf[64];
	SQmiB b;
	b.Init(KQmiRequest, ++gPdc.iTxn, 0x27, buf, sizeof(buf));
	b.U32(0x01, 1).U32(0x10, 0xfffeu).U32(0x13, aSub);
	Kern::Printf("[tel-pdc] sending ACTIVATE (SW, sub=%u)", (unsigned)aSub);
	aSend(KQrtrTypeData, KPortPdc, gPdc.iNode, gPdc.iPort, buf, b.Finish());
	}

void TelSendReq(TWcnQrtrSendFn aSend, TUint32 aSrcPort, STelSvc& aSvc, TUint16 aMsgId, const TUint8* aTlv1 = NULL, TInt aTlv1Len = 0)
	{
	if (!aSend || !aSvc.iUp)
		return;
	TUint8 buf[128];
	SQmiB b;
	b.Init(KQmiRequest, ++aSvc.iTxn, aMsgId, buf, sizeof(buf));
	if (aTlv1 && aTlv1Len > 0)
		b.Tlv(0x01, aTlv1, aTlv1Len);
	aSend(KQrtrTypeData, aSrcPort, aSvc.iNode, aSvc.iPort, buf, b.Finish());
	}

void HandleTelDms(const SQmi& aM)
	{
	if (aM.iId == 0x2d)				// GET_OPERATING_MODE
		{
		TInt n = 0;
		const TUint8* v = QmiTlv(aM, 0x01, n);
		Kern::Printf("[tel-dms] op_mode=%u (0=online, 1=LPM, 4=FTM, 5=offline) len=%d", (v && n >= 1) ? v[0] : 255, n);
		}
	else if (aM.iId == 0x2e)		// SET_OPERATING_MODE resp
		{
		TInt rn = 0;
		const TUint8* r = QmiTlv(aM, 0x02, rn);
		Kern::Printf("[tel-dms] SET_OP_MODE(ONLINE) resp res=%u err=%u",
			(r && rn >= 4) ? Rd16(r) : 0xffff, (r && rn >= 4) ? Rd16(r + 2) : 0xffff);
		}
	}

void HandleTelUim(const SQmi& aM)
	{
	if (aM.iId == 0x2f || aM.iId == 0x32)	// GET_CARD_STATUS (0x2f) / STATUS_IND (0x32)
		{
		TInt n = 0;
		const TUint8* v = QmiTlv(aM, 0x10, n);
		if (!v || n < 10)
			{
			Kern::Printf("[tel-uim] id=0x%x ty=%u short/missing tlv 0x10 len=%d", (unsigned)aM.iId, (unsigned)aM.iTy, n);
			return;
			}
		TUint16 primary = Rd16(v);
		TUint8 count = v[8];
		Kern::Printf("[tel-uim] id=0x%x ty=%u primary=0x%04x cards=%u tlvLen=%d",
			(unsigned)aM.iId, (unsigned)aM.iTy, primary, count, n);
		TInt pos = 9;
		for (TUint8 c = 0; c < count && pos + 6 <= n; ++c)
			{
			TUint8 state = v[pos];		// 0=absent, 1=present, 2=error
			TUint8 upinState = v[pos + 1];
			TUint8 errCode = v[pos + 4];
			TUint8 numApps = v[pos + 5];
			Kern::Printf("[tel-uim]   slot%u: state=%u (0=abs 1=pres 2=err) upin=%u err=%u apps=%u",
				(unsigned)(c + 1), state, upinState, errCode, numApps);
			pos += 6;
			for (TUint8 a = 0; a < numApps && pos + 7 <= n; ++a)
				{
				TUint8 appType = v[pos];	// 1=SIM, 2=USIM, 3=RUIM, 4=CSIM, 5=ISIM
				TUint8 aidLen = v[pos + 6];
				if (pos + 7 + aidLen + 7 > n)
					break;
				const TUint8* info = v + pos + 7 + aidLen;
				Kern::Printf("[tel-uim]     app%u: type=%u aidLen=%u pin1_state=%u retries=%u",
					(unsigned)a, appType, aidLen, info[2], info[3]);
				if (c == 0 && state == 1 && info[2] == 3 && !gSim1Ready)
					{
					gSim1Ready = ETrue;
					Kern::Printf("[tel-uim] *** SIM1 USIM READY (pin1 disabled) ***");
					}
				pos += 7 + aidLen + 7;
				}
			}
		}
	}

void HandleTelNas(const SQmi& aM)
	{
	if (aM.iId == 0x24)				// GET_SERVING_SYSTEM (resp or ind)
		{
		TInt n = 0;
		const TUint8* v = QmiTlv(aM, 0x01, n);
		if (v && n >= 6)
			{
			TUint8 reg = v[0], cs = v[1], ps = v[2], nIf = v[4], rat = v[5];
			TInt pn = 0;
			const TUint8* plmn = QmiTlv(aM, 0x12, pn);
			if (plmn && pn >= 4)
				{
				TUint16 mcc = Rd16(plmn), mnc = Rd16(plmn + 2);
				char desc[32];
				TInt dl = (pn > 4) ? Min((TInt)plmn[4], Min(pn - 5, 31)) : 0;
				SafeLogStr(desc, sizeof(desc), plmn + 5, dl, EFalse);
				Kern::Printf("[tel-nas] *** serving reg=%u cs=%u ps=%u if=%u rat=%u plmn=%u-%02u \"%s\" ***",
					reg, cs, ps, nIf, rat, mcc, mnc, desc);
				}
			else
				Kern::Printf("[tel-nas] serving reg=%u cs=%u ps=%u if=%u rat=%u", reg, cs, ps, nIf, rat);
			}
		}
	else if (aM.iId == 0x34)		// GET_SYSTEM_SELECTION_PREFERENCE
		{
		TInt mn = 0, dn = 0, nn = 0;
		const TUint8* mp = QmiTlv(aM, 0x11, mn);
		const TUint8* dp = QmiTlv(aM, 0x18, dn);
		const TUint8* np = QmiTlv(aM, 0x13, nn);
		Kern::Printf("[tel-nas] sys_sel mode_pref=0x%x domain=%u net_sel=%u",
			(mp && mn >= 2) ? Rd16(mp) : 0xffff,
			(dp && dn >= 4) ? Rd32(dp) : 255,
			(np && nn >= 1) ? np[0] : 255);
		}
	else if (aM.iId == 0x33)		// SET_SYSTEM_SELECTION_PREFERENCE resp
		{
		TInt rn = 0;
		const TUint8* r = QmiTlv(aM, 0x02, rn);
		Kern::Printf("[tel-nas] SET_SYS_SEL resp res=%u err=%u",
			(r && rn >= 4) ? Rd16(r) : 0xffff, (r && rn >= 4) ? Rd16(r + 2) : 0xffff);
		}
	else if (aM.iId == 0x21)		// PERFORM_NETWORK_SCAN resp
		{
		TInt rn = 0, nn = 0, tn = 0;
		const TUint8* r = QmiTlv(aM, 0x02, rn);
		TUint16 qRes = (r && rn >= 4) ? Rd16(r) : 0xffff;
		TUint16 qErr = (r && rn >= 4) ? Rd16(r + 2) : 0xffff;
		const TUint8* list = QmiTlv(aM, 0x10, nn);
		const TUint8* rats = QmiTlv(aM, 0x12, tn);
		Kern::Printf("[tel-nas] *** NET_SCAN resp res=%u err=%u listLen=%d ratLen=%d ***", qRes, qErr, nn, tn);
		if (list && nn >= 2)
			{
			TUint16 cnt = Rd16(list);
			Kern::Printf("[tel-nas] NET_SCAN found %u PLMNs:", cnt);
			TInt pos = 2;
			for (TUint16 i = 0; i < cnt && pos + 6 <= nn; ++i)
				{
				TUint16 mcc = Rd16(list + pos), mnc = Rd16(list + pos + 2);
				TUint8 st = list[pos + 4], dl = list[pos + 5];
				if (pos + 6 + dl > nn) break;
				char desc[32];
				SafeLogStr(desc, sizeof(desc), list + pos + 6, dl, EFalse);
				Kern::Printf("[tel-nas]   plmn[%u]=%u-%02u status=0x%x \"%s\"", i, mcc, mnc, st, desc);
				pos += 6 + dl;
				}
			}
		if (rats && tn >= 2)
			Kern::Printf("[tel-nas] NET_SCAN rat entries=%u", Rd16(rats));
		}
	else if (aM.iId == 0x4f || aM.iId == 0x51)	// GET_SIGNAL_INFO / SIGNAL_INFO_IND
		{
		TInt ln = 0, gn = 0, wn = 0;
		const TUint8* lte = QmiTlv(aM, 0x14, ln);
		const TUint8* gsm = QmiTlv(aM, 0x10, gn);
		const TUint8* wcdma = QmiTlv(aM, 0x12, wn);
		if (lte && ln >= 6)
			Kern::Printf("[tel-nas] signal LTE rssi=%d rsrq=%d rsrp=%d snr=%d",
				(TInt)(TInt8)lte[0], (TInt)(TInt8)lte[1], (TInt)(TInt16)Rd16(lte + 2), (TInt)(TInt16)Rd16(lte + 4));
		else if (wcdma && wn >= 4)
			Kern::Printf("[tel-nas] signal WCDMA rssi=%d ecio=%d", (TInt)(TInt8)wcdma[0], (TInt)(TInt16)Rd16(wcdma + 1));
		else if (gsm && gn >= 1)
			Kern::Printf("[tel-nas] signal GSM rssi=%d", (TInt)(TInt8)gsm[0]);
		}
	}

void HandleTelPdc(const SQmi& aM, TWcnQrtrSendFn aSend)
	{
	// QMI PDC (service 0x24 = 36), exact wire format from KEY2_联通VoLTE修复修改点记录.md §21.3 + 12-22 sub=0 fix.
	// Deferred until SIM1 USIM is ready (gSim1Ready) so ACTIVATE is not rejected with err=26 (OP_NOT_ALLOWED).
	TInt rn = 0;
	const TUint8* res = QmiTlv(aM, 0x02, rn);
	TUint16 qRes = (res && rn >= 4) ? Rd16(res) : 0xffff;
	TUint16 qErr = (res && rn >= 4) ? Rd16(res + 2) : 0xffff;
	Kern::Printf("[tel-pdc] msg id=0x%x ty=%u body=%d res=%u err=%u",
		(unsigned)aM.iId, (unsigned)aM.iTy, aM.iBodyLen, qRes, qErr);
	if (aM.iId == 0x20 && aM.iTy == KQmiResponse && qRes == 0)
		{
		TUint8 buf[64];
		SQmiB b;
		b.Init(KQmiRequest, ++gPdc.iTxn, 0x22, buf, sizeof(buf));
		b.U32(0x01, 1).U32(0x10, 0xfffeu);
		Kern::Printf("[tel-pdc] REGISTER ok -> querying GET_SELECTED (SW, u32=1)");
		aSend(KQrtrTypeData, KPortPdc, gPdc.iNode, gPdc.iPort, buf, b.Finish());
		}
	else if (aM.iId == 0x22 && aM.iTy == KQmiIndication)
		{
		TInt an = 0, pn = 0;
		const TUint8* active = QmiTlv(aM, 0x10, an);
		const TUint8* pending = QmiTlv(aM, 0x11, pn);
		if (active && an >= 5)
			Kern::Printf("[tel-pdc] GET_SELECTED active len=%u id=%02x%02x%02x%02x... (8ae9=VoLTE, a986=CU-openmkt)",
				active[0], active[1], active[2], active[3], active[4]);
		if (pending && pn >= 5)
			Kern::Printf("[tel-pdc] GET_SELECTED pending len=%u id=%02x%02x%02x%02x...",
				pending[0], pending[1], pending[2], pending[3], pending[4]);
		}
	else if (aM.iId == 0x23 && aM.iTy == KQmiIndication)
		{
		TInt n = 0;
		const TUint8* errTlv = QmiTlv(aM, 0x01, n);
		TUint16 indErr = (errTlv && n >= 2) ? Rd16(errTlv) : 0xffff;
		Kern::Printf("[tel-pdc] SET_SELECTED ind err=%u", indErr);
		if (indErr == 0)
			TelPdcSendActivate(aSend, gPdcTriedSub1 ? 1 : 0);
		}
	else if (aM.iId == 0x27 && aM.iTy == KQmiIndication)
		{
		TInt n = 0;
		const TUint8* errTlv = QmiTlv(aM, 0x01, n);
		TUint16 indErr = (errTlv && n >= 2) ? Rd16(errTlv) : 0xffff;
		Kern::Printf("[tel-pdc] *** ACTIVATE ind err=%u (sub=%u, 0=SUCCESS -> 8ae9 VoLTE active!) ***",
			indErr, gPdcTriedSub1 ? 1u : 0u);
		if (indErr == 26 && !gPdcTriedSub1)
			{
			gPdcTriedSub1 = ETrue;
			TelPdcSendSetSelected(aSend, 1);
			}
		else if (indErr == 0)
			{
			// Confirm active PDC config AND apply NAS auto mode selection (LTE+UMTS+GSM, CS+PS, non-persistent)
			TUint8 buf[64];
			SQmiB b;
			b.Init(KQmiRequest, ++gPdc.iTxn, 0x22, buf, sizeof(buf));
			b.U32(0x01, 1).U32(0x10, 0xfffeu);
			aSend(KQrtrTypeData, KPortPdc, gPdc.iNode, gPdc.iPort, buf, b.Finish());
			if (gNas.iUp)
				{
				// Let modem NV / MODEMD own SET_SYS_SEL (forcing mode=0x1f interrupted LTE attach and caused reg=2).
				TelSendReq(aSend, KPortNas, gNas, 0x34);
				}
			}
		}
	}

// ------------------------------------------------------------------ public entry points (supervisor thread only)
TInt WcnServices_Init()
	{
	TInt r = InitRmtfs();
	if (r != KErrNone)
		Kern::Printf("[wcn-svc] InitRmtfs FAILED r=%d (RMTFS disabled -> modem storage fails)", r);
	(void)InitMemshare();	// pre-allocate 15 MiB + 4 KiB DIAG memshare buffer before modem boots
	(void)LoadMcfgPack();	// optional: soft-fail leaves subdir MCFG disabled without blocking boot
	gWlfwState = ESWIdle;
	gW2State = EW2Idle;
	gW2MsaInd = EFalse;
	gWlfwAIndRegDone = EFalse;
	gWlfwBIndRegDone = EFalse;
	return r;
	}

void WcnServices_OnData(TWcnQrtrSendFn aSend, TWcnQrtrTryFn aTry, TUint32 aSrcNode, TUint32 aSrcPort,
	TUint32 aDstPort, const TUint8* aData, TInt aSize)
	{
	if (!aSend || !aTry || !aData || aSize <= 0)
		return;
	switch (aDstPort)
		{
		case KPortLocator:
			{
			SQmi m;
			if (QmiParse(aData, aSize, m))
				HandleLocator(m, aSrcNode, aSrcPort, aDstPort, aSend);
			}
			break;
		case KPortRmtfs:
			{
			SQmi m;
			if (QmiParse(aData, aSize, m))
				HandleRmtfs(m, aSrcNode, aSrcPort, aDstPort, aSend);
			}
			break;
		case KPortMemshare:
			{
			SQmi m;
			if (QmiParse(aData, aSize, m))
				HandleMemshare(m, aSrcNode, aSrcPort, aDstPort, aSend);
			}
			break;
		case KPortDiagCntl:
		case KPortDiagData:
		case KPortDiagDci:
			{
			static TUint32 sDiagLogCnt[3] = { 0, 0, 0 };
			static TUint32 sDiagPostCnt = 0;
			static TBool sDiagFeatSent = EFalse;
			TInt idx = (TInt)(aDstPort - KPortDiagCntl);
			++sDiagLogCnt[idx];
			TBool logPost = (gDiagPostStartNet && ++sDiagPostCnt <= 24);
			if (sDiagLogCnt[idx] <= 8 || logPost)
				{
				TUint32 w0 = aSize >= 4 ? Rd32(aData) : 0;
				TUint32 w1 = aSize >= 8 ? Rd32(aData + 4) : 0;
				TUint32 w2 = aSize >= 12 ? Rd32(aData + 8) : 0;
				TUint32 w3 = aSize >= 16 ? Rd32(aData + 12) : 0;
				Kern::Printf("[diag-qrtr] %sport=0x%x #%u t=%ums from %u:%u sz=%d w=%08x %08x %08x %08x",
					logPost ? "POST " : "", (unsigned)aDstPort, (unsigned)sDiagLogCnt[idx],
					(unsigned)NKern::TickCount(), aSrcNode, aSrcPort, aSize, w0, w1, w2, w3);
				}
			// Reply to DIAG_CTRL_MSG_FEATURE (8) once per boot per diag_masks.c:537-573
			// (FEATURE_MASK_LEN=4, F_DIAG_FEATURE_MASK_SUPPORT=bit0, F_DIAG_SOCKETS_ENABLED=bit13)
			if (aDstPort == KPortDiagCntl && !sDiagFeatSent && aSize >= 12 && Rd32(aData) == 8u)
				{
				sDiagFeatSent = ETrue;
				TUint8 fm[16];
				Wr32(fm + 0, 8u);		// ctrl_pkt_id = DIAG_CTRL_MSG_FEATURE
				Wr32(fm + 4, 8u);		// ctrl_pkt_data_len = 4 + FEATURE_MASK_LEN(4)
				Wr32(fm + 8, 4u);		// feature_mask_len = 4
				fm[12] = 0x01u;			// F_DIAG_FEATURE_MASK_SUPPORT
				fm[13] = 0x20u;			// F_DIAG_SOCKETS_ENABLED
				fm[14] = 0x00u;
				fm[15] = 0x00u;
				Kern::Printf("[diag-qrtr] TX DIAG_CTRL_MSG_FEATURE (8) -> %u:%u (mask=01 20 00 00)",
					(unsigned)aSrcNode, (unsigned)aSrcPort);
				aSend(KQrtrTypeData, KPortDiagCntl, aSrcNode, aSrcPort, fm, sizeof(fm));
				}
			}
			break;
		case KPortIpa:
			{
			SQmi m;
			if (QmiParse(aData, aSize, m))
				IpaV26::HandleMsg(m, aSrcNode, aSrcPort, aSend);
			}
			break;
		case KPortDms:
		case KPortUim:
		case KPortNas:
		case KPortPdc:
			{
			SQmi m;
			if (QmiParse(aData, aSize, m))
				{
				if (aDstPort == KPortDms) HandleTelDms(m);
				else if (aDstPort == KPortUim) HandleTelUim(m);
				else if (aDstPort == KPortNas) HandleTelNas(m);
				else if (aDstPort == KPortPdc) HandleTelPdc(m, aSend);
				}
			}
			break;
		case KPortWlfw:
			HandleWlfwMessage(aData, aSize, aSrcNode, aSrcPort, aSend);
			break;
		case KPortWlfw2:
			HandleW2Message(aData, aSize, aSrcNode, aSrcPort, aSend);
			break;
		default:
			// Visibility: TFTP uses ephemeral local ports too, so never divert packets away from HandleTftp;
			// only log any QMI-looking payload arriving outside the known fixed ports (Locator/RMTFS/WLFW/TFTP).
			if (aDstPort != KPortTftp && aSize >= 7 &&
				(aData[0] == KQmiRequest || aData[0] == KQmiResponse || aData[0] == KQmiIndication) &&
				(TInt)Rd16(aData + 5) + 7 <= aSize)
				{
				Kern::Printf("[wcn-svc] QMI-like DATA on non-fixed port dst=%x ty=%u id=0x%x txn=%u from %u:%u size=%d",
					(unsigned)aDstPort, (unsigned)aData[0], (unsigned)Rd16(aData + 3),
					(unsigned)Rd16(aData + 1), aSrcNode, aSrcPort, aSize);
				}
			HandleTftp(aData, aSize, aSrcNode, aSrcPort, aDstPort, aSend, aTry);
			break;
		}
	}

void WcnServices_OnServer(TWcnQrtrSendFn aSend, TBool aAdded, TUint32 aService, TUint32 aIw, TUint32 aNode, TUint32 aPort)
	{
	(void)aIw;
	if (!aSend)
		return;
	// Track Phase T4a IPA service (49 = 0x31)
	if (aService == 49)
		{
		if (!aAdded)
			{
			IpaV26::gModemUp = EFalse;
			IpaV26::gInitDriverAck = IpaV26::gModemReadyInd = IpaV26::gIndReg = IpaV26::gCompleteSent = EFalse;
			}
		else if (!IpaV26::gModemUp || IpaV26::gModemNode != aNode || IpaV26::gModemPort != aPort)
			{
			IpaV26::gModemUp = ETrue;
			IpaV26::gModemNode = aNode;
			IpaV26::gModemPort = aPort;
			Kern::Printf("[ipa26] modem IPA service 0x31 online at %u:%u", aNode, aPort);
			IpaV26::SendInitDriver(aSend);
			}
		return;
		}
	// Track Phase T1 read-only telephony services (DMS=2, NAS=3, UIM=11, PDC=36)
	if (aService == 18 || aService == 33)
		{
		Kern::Printf("[tel-ims] service 0x%x (%u) %s at %u:%u",
			(unsigned)aService, (unsigned)aService, aAdded ? "ONLINE" : "DOWN", aNode, aPort);
		return;
		}
	if (aService == 2 || aService == 3 || aService == 11 || aService == 36)
		{
		STelSvc* svc = (aService == 2) ? &gDms : (aService == 3) ? &gNas : (aService == 11) ? &gUim : &gPdc;
		if (!aAdded)
			{
			svc->iUp = EFalse;
			svc->iQueried = EFalse;
			if (aService == 36) gPdcRegSent = EFalse;
			}
		else if (!svc->iUp || svc->iNode != aNode || svc->iPort != aPort)
			{
			svc->iUp = ETrue;
			svc->iNode = aNode;
			svc->iPort = aPort;
			svc->iQueried = EFalse;
			if (aService == 36) gPdcRegSent = EFalse;
			if (aService == 2)
				{
				Kern::Printf("[tel-dms] online at %u:%u -> query GET_OPERATING_MODE", aNode, aPort);
				TelSendReq(aSend, KPortDms, gDms, 0x2d);
				}
			else if (aService == 11)
				{
				Kern::Printf("[tel-uim] online at %u:%u -> REGISTER + GET_CARD_STATUS", aNode, aPort);
				TUint8 mask[4] = { 1, 0, 0, 0 };	// card status indication
				TelSendReq(aSend, KPortUim, gUim, 0x2e, mask, 4);
				TelSendReq(aSend, KPortUim, gUim, 0x2f);
				}
			else if (aService == 3)
				{
				Kern::Printf("[tel-nas] online at %u:%u -> REGISTER + SERVING_SYSTEM + SIGNAL_INFO", aNode, aPort);
				TUint8 one = 1;
				TUint8 buf[64];
				SQmiB b;
				b.Init(KQmiRequest, ++gNas.iTxn, 0x03, buf, sizeof(buf));
				b.Tlv(0x13, &one, 1).Tlv(0x19, &one, 1);	// serving system + signal info indications
				aSend(KQrtrTypeData, KPortNas, aNode, aPort, buf, b.Finish());
				TelSendReq(aSend, KPortNas, gNas, 0x34);	// GET_SYSTEM_SELECTION_PREFERENCE
				TelSendReq(aSend, KPortNas, gNas, 0x24);
				TelSendReq(aSend, KPortNas, gNas, 0x4f);
				}
			else if (aService == 36 && !gPdcRegSent)
				{
				gPdcRegSent = ETrue;
				// QMI_PDC_INDICATION_REGISTER_REQ (0x20): TLV 0x10 reg_config_change=1, 0x11 reg_selected=1
				TUint8 one = 1;
				TUint8 buf[64];
				SQmiB b;
				b.Init(KQmiRequest, ++gPdc.iTxn, 0x20, buf, sizeof(buf));
				b.Tlv(0x10, &one, 1).Tlv(0x11, &one, 1);
				Kern::Printf("[tel-pdc] online at %u:%u -> REGISTER indications", aNode, aPort);
				aSend(KQrtrTypeData, KPortPdc, aNode, aPort, buf, b.Finish());
				}
			}
		return;
		}
	if (aService != 69)
		return;
	if (!aAdded)
		{
		if (gWlfwServerUp && aNode == gWlfwNode && aPort == gWlfwPort)
			{
			Kern::Printf("[wlfw] WLFW server %u:%u went DOWN -> reset WLFW clients to Idle", aNode, aPort);
			gWlfwServerUp = EFalse;
			gWlfwState = ESWIdle;
			gW2State = EW2Idle;
			gW2MsaInd = EFalse;
			gWlfwAIndRegDone = EFalse;
			gWlfwBIndRegDone = EFalse;
			}
		return;
		}
	if (!gWlfwServerUp || aNode != gWlfwNode || aPort != gWlfwPort)
		{
		Kern::Printf("[wlfw] WLFW server up at %u:%u -> start dual WLFW clients (#1 KNEL @%x, #2 NODM @%x; MSA %x+%x)",
			aNode, aPort, (unsigned)KPortWlfw, (unsigned)KPortWlfw2, (unsigned)KMsaPhys, (unsigned)KMsaSize);
		gWlfwServerUp = ETrue;
		gWlfwNode = aNode;
		gWlfwPort = aPort;
		gWlfwMsaInd = EFalse;
		gWlfwFwInd = EFalse;
		gWlfwAIndRegDone = EFalse;
		gWlfwBIndRegDone = EFalse;
		gW2MsaInd = EFalse;
		gW2BoardId = 0xffu;
		gWlfwRetryCount = 0;
		gW2RetryCount = 0;
		WlfwStartIndRegister(aSend);
		W2StartIndRegister(aSend);
		}
	}

void WcnServices_Tick(TWcnQrtrSendFn aSend, TWcnQrtrTryFn aTry)
	{
	if (!aSend || !aTry)
		return;
	IpaV26::PollData();
	PumpTftp(aSend, aTry, 16);
	TickWlfw(aSend);
	TickW2(aSend);
	static TUint32 sTelPollTick = 0;
	static TInt sTelPollCount = 0;
	if (gSim1Ready && gPdc.iUp && gPdcRegSent && !gPdcSwitchSent)
		{
		gPdcSwitchSent = ETrue;
		Kern::Printf("[tel-pdc] SIM1 ready -> starting deferred SET_SELECTED 8ae9 + ACTIVATE (sub=0)");
		TelPdcSendSetSelected(aSend, 0);
		}
	if (gUim.iUp && gNas.iUp && sTelPollCount < 5)
		{
		TUint32 now = NKern::TickCount();
		if (sTelPollTick == 0)
			sTelPollTick = now;
		else if ((TUint32)(now - sTelPollTick) >= (TUint32)NKern::TimerTicks(8000))
			{
			sTelPollTick = now;
			++sTelPollCount;
			TelSendReq(aSend, KPortUim, gUim, 0x2f);
			TelSendReq(aSend, KPortNas, gNas, 0x24);
			TelSendReq(aSend, KPortNas, gNas, 0x4f);
			if (sTelPollCount == 1 && gDms.iUp)
				{
				TUint8 online = 0;	// QMI_DMS_OPERATING_MODE_ONLINE
				Kern::Printf("[tel-dms] sending SET_OPERATING_MODE (0=ONLINE)");
				TelSendReq(aSend, KPortDms, gDms, 0x2e, &online, 1);
				}
			if (sTelPollCount == 2)
				{
				TelSendReq(aSend, KPortDms, gDms, 0x2d);
				TelSendReq(aSend, KPortNas, gNas, 0x34);
				// Do NOT fire PERFORM_NETWORK_SCAN (0x21) unconditionally: it drops active LTE registration into reg=2.
				}
			}
		}
	}

void WcnServices_GetRmtfsInfo(TUint32& aPhys, TUint32& aSize)
	{
	aPhys = gSharedPhys;
	aSize = gSharedPhys ? KRmtfsSize : 0;
	}
