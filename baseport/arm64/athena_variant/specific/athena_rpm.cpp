// SPDX-License-Identifier: Apache-2.0
//
// athena_rpm.cpp -- RPM GLINK client on KEY2 (athena) over qcom,rpm-msg-ram for microSD rail votes.
//
// Transport identification (source + LOS + R8 hardware read-only probe all agree):
//  - KEY2 DTB: /soc/rpm-glink compatible "qcom,glink-rpm", qcom,rpm-msg-ram = /soc/memory@0x778000 (0x778000, 0x7000),
//    mboxes = <&apcs_glb 0>. R8 RO probe on hardware: TOC at 0x77ef00 magic 'grt0' (0x67727430), 10 entries:
//      TX 'ap2r' (0x61703272) desc off 0x200 sz 0x6f8 (tail@+0, head@+4, ring@+8)
//      RX 'r2ap' (0x72326170) desc off 0x900 sz 0x6f8; both rings empty (head=tail=0) at k2fb handover.
//  - LOS binds "qcom_glink_rpm" (mainline drivers/rpmsg/qcom_glink_rpm.c layout) with rpmsg channel "rpm_requests".
//  - Protocol sources followed line-by-line:
//      mainline drivers/rpmsg/qcom_glink_rpm.c     (TOC, pipe avail/peek/write/advance, kick via mbox)
//      mainline drivers/rpmsg/qcom_glink_native.c  (VERSION/VERSION_ACK/OPEN/OPEN_ACK/TX_DATA/CLOSE_ACK, intentless)
//      mainline drivers/soc/qcom/smd-rpm.c         (qcom_rpm_header + qcom_rpm_request + KVP wire format)
//      mainline drivers/regulator/qcom_smd-regulator.c (swen then uv KVP order, QCOM_SMD_RPM_ACTIVE_STATE=0)
//      mainline drivers/mailbox/qcom-apcs-ipc-mailbox.c (qcom,sdm660-apcs-hmss-global: offset 8, BIT(chan=0))
//
// Hard safety boundaries:
//  - NO SPMI accesses of any kind (PMIC registers never written by this file). RPM votes go to RPM over GLINK only.
//  - Writes ONLY: our TX ring words inside [txFifo, txFifo+txSize), tx.head word, rx.tail word after consuming RX bytes,
//    and APCS kick register (0x17911008 = BIT(0)). Never writes tx.tail, rx.head, TOC, or any other SMEM/MSG RAM byte.
//  - Only two regulator resources ever requested: ldob5 (pm660l_l5, SD vdd) and ldob2 (pm660l_l2, SD vdd-io), both at
//    2960000 uV from DTB qcom,vdd-voltage-level / qcom,vdd-io-voltage-level, with Linux SD HPM load KVP "ma"
//    (800 mA for L5, 325 mA pre-card for L2; sdhci-msm.c SD_VMMC_MAX_LOAD_UA and msm_config_vqmmc_regulator).
//    Active set only (flags=0); no 1.8 V switch.
//  - Pure polling (no interrupts enabled/unmasked, no Group 0 GIC access, no FIQ change). Bounded timeouts everywhere;
//    all probe bodies wrapped in XTRAP. Internal eMMC 0x0c0c4000 is never referenced here.

#include <kernel/kern_priv.h>
#include <mmboot.h>
#include "board.h"
#include "a64_device.h"

namespace
	{
	const TUint32 KRpmMsgRamBase = 0x00778000;					// DTB qcom,rpm-msg-ram physical base
	const TUint32 KRpmMsgRamSize = 0x00007000;					// DTB size (0x77f000 is end, never accessed)
	const TUint32 KRpmTocSize = 256;
	const TUint32 KRpmTocMagic = 0x67727430;					// 'grt0'
	const TUint32 KRpmTxFifoId = 0x61703272;					// 'ap2r'
	const TUint32 KRpmRxFifoId = 0x72326170;					// 'r2ap'
	const TUint32 KApcsBase = 0x17911000;
	const TUint32 KApcsIpcOff = 8;

	// GLINK native command IDs (verified identical in mainline qcom_glink_native.c and 4.4 glink_smem_native_xprt.c)
	enum
		{
		GCmdVersion = 0, GCmdVersionAck = 1, GCmdOpen = 2, GCmdClose = 3, GCmdOpenAck = 4,
		GCmdIntent = 5, GCmdRxDone = 6, GCmdRxIntentReq = 7, GCmdTxData = 9,
		GCmdCloseAck = 11, GCmdTxDataCont = 12, GCmdReadNotif = 13, GCmdRxDoneWReuse = 14, GCmdSignals = 15
		};

	const TUint32 KLdobType = 0x626f646c;						// "ldob" LE
	const TUint32 KKeySwen = 0x6e657773;						// "swen"
	const TUint32 KKeyUv = 0x00007675;						// "uv"
	const TUint32 KKeyMa = 0x0000616d;						// "ma" (RPM_KEY_MA, load vote in mA)
	const TUint32 KRpmServiceReq = 0x00716572;					// "req\0"
	const TUint32 KRpmMsgTypeErr = 0x00727265;					// "err\0"
	const TUint32 KRpmMsgTypeMsgId = 0x2367736d;				// "msg#"
	const TUint32 KUvSd = 2960000;							// DTB 0x2d0370 = 2960000 uV

	void Dmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	TUint32 R32(TUint32 aPhys) { return *(volatile TUint32*)A64_Io(aPhys); }
	void W32(TUint32 aPhys, TUint32 aVal) { *(volatile TUint32*)A64_Io(aPhys) = aVal; }

	void Say(const char* aFmt, ...)
		{
		VA_LIST list;
		VA_START(list, aFmt);
		TBuf8<200> b;
		Kern::AppendFormat(b, aFmt, list);
		VA_END(list);
		Kern::Printf("[rpmg] %S", &b);
		}

	char RpmSummary[96] = "not run";
	TInt RpmLastErr = 0;
	TUint32 MyLcid = 1, Rcid = 0;
	TBool HaveRcid = EFalse, OpenAckRx = EFalse, OpenReqRx = EFalse;
	TBool FragActive = EFalse;
	TUint8 FragBuf[512];
	TUint32 FragLen = 0;

	// Last complete RPM response payload (from TX_DATA when left_size == 0)
	TBool RspReady = EFalse;
	TUint8 RspBuf[512];
	TUint32 RspLen = 0;

	// TX pipe geometry (set from TOC; validated before any use)
	TUint32 TxDescBase = 0, TxFifoPhys = 0, TxSize = 0;
	TUint32 RxDescBase = 0, RxFifoPhys = 0, RxSize = 0;

	TUint32 RxTailNow() { return R32(RxDescBase); }
	TUint32 RxHeadNow() { return R32(RxDescBase + 4); }

	TUint32 RxAvail()
		{
		TUint32 head = RxHeadNow(), tail = RxTailNow();
		if (head >= RxSize || tail >= RxSize)
			return 0;
		return head >= tail ? (head - tail) : (RxSize - tail + head);
		}

	TUint32 TxFree()
		{
		TUint32 head = R32(TxDescBase + 4), tail = R32(TxDescBase);
		if (head >= TxSize || tail >= TxSize)
			return 0;
		return tail <= head ? (TxSize - head + tail) : (tail - head);
		}

	// Copy ring bytes starting at ring byte offset (4-byte aligned) for aCount (multiple of 4) into dst u32 array.
	void RingReadWords(TUint32 aFifoPhys, TUint32 aRingSize, TUint32 aByteOffset, TUint32* aDst, TUint32 aByteCount)
		{
		TUint32 pos = aByteOffset;
		for (TUint32 i = 0; i < aByteCount / 4; ++i)
			{
			if (pos >= aRingSize)
				pos -= aRingSize;					// all offsets/counts and ring size are multiples of 4
			aDst[i] = R32(aFifoPhys + pos);
			pos += 4;
			}
		}

	void RxAdvance(TUint32 aCount)
		{
		if (!aCount || aCount > RxSize)
			return;
		Dmb();
		TUint32 tail = R32(RxDescBase);
		tail += aCount;
		if (tail >= RxSize)
			tail -= RxSize;
		W32(RxDescBase, tail);							// write rx.tail ONLY (never rx.head)
		Dmb();
		}

	void KickRpm()
		{
		Dmb();
		W32(KApcsBase + KApcsIpcOff, 0x1u);				// APCS offset 8, channel 0 -> BIT(0)
		Dmb();
		}

	// Low-level ring write of an already prepared u32 array of aTotalAlignedBytes (multiple of 8, <= ring size).
	TInt TxWriteWords(const TUint32* aWords, TUint32 aTotalAlignedBytes)
		{
		if (aTotalAlignedBytes == 0 || aTotalAlignedBytes > TxSize || (aTotalAlignedBytes & 7u))
			return KErrArgument;
		if (TxFree() < aTotalAlignedBytes)
			return KErrNoMemory;						// caller bounds retries via time budget
		TUint32 head = R32(TxDescBase + 4);
		if (head >= TxSize)
			return KErrCorrupt;
		for (TUint32 off = 0; off < aTotalAlignedBytes; off += 4)
			{
			W32(TxFifoPhys + head, aWords[off / 4]);		// u32 aligned because head, off, TxSize are multiples of 4
			head += 4;
			if (head >= TxSize)
				head = 0;
			}
		Dmb();
		W32(TxDescBase + 4, head);						// write tx.head ONLY (never tx.tail)
		Dmb();
		KickRpm();
		return KErrNone;
		}

	// Generic GLINK TX: header (hlen multiple of 4) + data (dlen bytes), zero padded to ALIGN(hlen+dlen, 8).
	TInt GlinkTx(const TUint32* aHdrWords, TUint32 aHlen, const TUint8* aData, TUint32 aDlen)
		{
		TUint32 tlen = aHlen + aDlen;
		TUint32 alignedTotal = (tlen + 7u) & ~7u;
		if (alignedTotal > 256)
			return KErrTooBig;
		TUint32 words[64];
		for (TUint32 i = 0; i < 64; ++i)
			words[i] = 0;
		for (TUint32 i = 0; i < aHlen / 4; ++i)
			words[i] = aHdrWords[i];
		TUint8* dst = (TUint8*)words + aHlen;
		if (aData)
			for (TUint32 i = 0; i < aDlen; ++i)
				dst[i] = aData[i];
		return TxWriteWords(words, alignedTotal);
		}

	TBool NameIsRpmRequests(const TUint8* aName, TUint32 aLen)
		{
		const char want[] = "rpm_requests";			// 12 chars + NUL -> name_len = 13
		if (aLen < 13)
			return EFalse;
		for (int i = 0; i < 12; ++i)
			if (aName[i] != (TUint8)want[i])
				return EFalse;
		return ETrue;
		}

	void SendVersionAck(TUint32 aFeatures)
		{
		TUint32 hdr[2] = { (1u) | (1u << 16), aFeatures };	// cmd=1 (VERSION_ACK), param1=1 (GLINK_VERSION_1)
		GlinkTx(hdr, 8, NULL, 0);
		}

	void SendOpenAck(TUint32 aRemoteLcid)
		{
		TUint32 hdr[2] = { (4u) | (aRemoteLcid << 16), 0u };	// cmd=4 (OPEN_ACK), param1=rcid, param2=0
		GlinkTx(hdr, 8, NULL, 0);
		}

	void SendOurOpen()
		{
		// cmd=2, param1=our lcid, param2=name_len (13); data name padded by GlinkTx to ALIGN(8+13,8)=24 bytes.
		TUint32 hdr[6] = { (2u) | (MyLcid << 16), 13u, 0u, 0u, 0u, 0u };
		const char nm[] = "rpm_requests";
		TUint8 data[16];
		for (int i = 0; i < 16; ++i) data[i] = 0;
		for (int i = 0; i < 12; ++i) data[i] = (TUint8)nm[i];
		GlinkTx(hdr, 8, data, 13);
		}

	// Consume one RX record if complete; returns ETrue if a record was consumed. Never blocks.
	TBool PumpOne()
		{
		TUint32 avail = RxAvail();
		if (avail < 8)
			return EFalse;

		TUint32 h[2];
		RingReadWords(RxFifoPhys, RxSize, RxTailNow(), h, 8);
		TUint32 cmd = (h[0] & 0xffffu), p1 = ((h[0] >> 16) & 0xffffu), p2 = h[1];

		switch (cmd)
			{
			case GCmdVersion:
				{
				RxAdvance(8);
				Say("rx VERSION p1=%d p2=%x -> VERSION_ACK", (int)p1, (unsigned)p2);
				if (p1 != 0)
					SendVersionAck(p1 == 1 ? (0u & p2) : 0u);
				return ETrue;
				}
			case GCmdVersionAck:
				RxAdvance(8);
				Say("rx VERSION_ACK p1=%d p2=%x", (int)p1, (unsigned)p2);
				return ETrue;

			case GCmdOpen:
				{
				TUint32 nameLen = p2 & 0xffffu;
				if (nameLen == 0 || nameLen > 32)
					{
					Say("rx OPEN invalid name_len=%d (stopping pump)", (int)nameLen);
					return EFalse;						// never advance on malformed frame
					}
				TUint32 extra = (nameLen + 7u) & ~7u;
				if (avail < 8 + extra)
					return EFalse;						// wait for more bytes
				TUint32 nameWords[8];
				for (int i = 0; i < 8; ++i) nameWords[i] = 0;
				RingReadWords(RxFifoPhys, RxSize, RxTailNow() + 8, nameWords, extra < 32 ? extra : 32);
				((TUint8*)nameWords)[extra < 32 ? extra - 1 : 31] = 0;
				TBool isRpm = NameIsRpmRequests((const TUint8*)nameWords, extra);
				RxAdvance(8 + extra);					// ml_glink_native rx_defer: 8 + ALIGN(name_len,8)
				Say("rx OPEN p1(rcid)=%d nlen=%d isRpm=%d", (int)p1, (int)nameLen, (int)isRpm);
				if (isRpm)
					{
					Rcid = p1;
					HaveRcid = ETrue;
					OpenReqRx = ETrue;
					SendOpenAck(Rcid);					// OPEN_ACK param1 = rcid (remote's lcid)
					}
				return ETrue;
				}

			case GCmdOpenAck:
				RxAdvance(8);
				Say("rx OPEN_ACK p1=%d (our lcid=%d)", (int)p1, (int)MyLcid);
				if (p1 == MyLcid)
					OpenAckRx = ETrue;
				return ETrue;

			case GCmdTxData:
			case GCmdTxDataCont:
				{
				if (avail < 16)
					return EFalse;
				TUint32 b[4];
				RingReadWords(RxFifoPhys, RxSize, RxTailNow(), b, 16);
				TUint32 chunk = b[2], left = b[3];
				if (chunk > 1024u)
					{
					Say("rx DATA insane chunk=%d (stop)", (int)chunk);
					return EFalse;
					}
				TUint32 ringStep = (16 + chunk + 7u) & ~7u;
				if (avail < ringStep)
					return EFalse;						// full payload not in FIFO yet

				// Copy payload into local buffer (rounded up to 4 bytes for word ring reads)
				TUint32 tmp[256];
				if (chunk <= sizeof(tmp))
					RingReadWords(RxFifoPhys, RxSize, RxTailNow() + 16, tmp, (chunk + 3u) & ~3u);
				RxAdvance(ringStep);					// advance rx.tail before fragment handling

				if (!FragActive)
					{
					FragActive = ETrue;
					FragLen = 0;
					}
				if (chunk <= sizeof(FragBuf) - FragLen && chunk <= sizeof(tmp))
					{
					const TUint8* src = (const TUint8*)tmp;
					for (TUint32 i = 0; i < chunk; ++i)
						FragBuf[FragLen++] = src[i];
					}
				if (left == 0 && FragActive)
					{
					// intentless=true: mainline qcom_glink_rx_done sends NO RX_DONE back to RPM.
					FragActive = EFalse;
					if (!RspReady && FragLen <= sizeof(RspBuf))
						{
						for (TUint32 i = 0; i < FragLen; ++i)
							RspBuf[i] = FragBuf[i];
						RspLen = FragLen;
						RspReady = ETrue;
						}
					}
				return ETrue;
				}

			case GCmdReadNotif:
				RxAdvance(8);
				KickRpm();							// mainline rx_read_notif: advance + tx_kick
				return ETrue;

			case GCmdClose:
				RxAdvance(8);
				Say("rx CLOSE p1=%d -> CLOSE_ACK", (int)p1);
				{
					TUint32 hdr[2] = { (11u) | (p1 << 16), 0u };	// CLOSE_ACK param1 = rcid (= incoming param1)
					GlinkTx(hdr, 8, NULL, 0);
				}
				OpenReqRx = EFalse;
				return ETrue;

			case GCmdCloseAck:
				RxAdvance(8);
				Say("rx CLOSE_ACK p1=%d", (int)p1);
				return ETrue;

			case GCmdSignals:
				RxAdvance(8);
				return ETrue;

			default:
				Say("rx unhandled cmd=%d p1=%d p2=%x (ring left untouched)", (int)cmd, (int)p1, (unsigned)p2);
				return EFalse;
			}
		}

	void PumpFor(TUint32 aMs)
		{
		TInt rem = (TInt)aMs;
		while (rem > 0)
			{
			while (PumpOne()) {}
			NKern::Sleep(NKern::TimerTicks(2));			// sleep 2 ms between passes so system stays responsive
			rem -= 2;
			}
		while (PumpOne()) {}
		}

	TBool ParseAndMatchAck(TUint32 aWantId, TInt& aResult)
		{
		aResult = KErrTimedOut;
		if (!RspReady || RspLen < 12)
			return EFalse;

		TUint32 w[12];
		for (TUint32 i = 0; i < 12; ++i)
			w[i] = 0;
		TUint32 limit = RspLen / 4 < 12 ? RspLen / 4 : 12;
		const TUint32* src = (const TUint32*)RspBuf;
		for (TUint32 i = 0; i < limit; ++i)
			w[i] = src[i];
		Say("rsp[%d] %08x %08x %08x %08x", (int)RspLen, (unsigned)w[0], (unsigned)w[1], (unsigned)w[2], (unsigned)w[3]);
		if (RspLen >= 32)
			Say("rsp+16 %08x %08x %08x %08x", (unsigned)w[4], (unsigned)w[5], (unsigned)w[6], (unsigned)w[7]);

		// Scan raw payload for "err\0" (0x00727265) or "resource does not exist" marker.
		TBool hasErrWord = (w[0] == KRpmMsgTypeErr) || (w[0] == 4u);		// 4 = NACK in v0 header
		for (TUint32 off = 0; off + 4 <= RspLen; off += 4)
			{
			TUint32 v = *(const TUint32*)(RspBuf + off);
			if (v == KRpmMsgTypeErr)
				hasErrWord = ETrue;
			}
		if (hasErrWord)
			{
			aResult = KErrGeneral;
			Say("RPM NACK/err in response -> vote FAILED");
			return ETrue;
			}

		// Format A: mainline qcom_rpm_header (service_type == 'req\0') + blocks -> success if no 'err\0' block.
		if (w[0] == KRpmServiceReq)
			{
			aResult = KErrNone;
			Say("ACK (service_type req, no err block) id_want=%d", (int)aWantId);
			return ETrue;
			}

		// Format B: 4.4 msm_rpm_ack_msg_v0 {req(3=ACK), req_len, rsc_id, msg_len, id_ack}: match id_ack.
		if (w[0] == 3u && w[4] == aWantId)
			{
			aResult = KErrNone;
			Say("ACK (v0 ack hdr) msg_id=%d matched", (int)aWantId);
			return ETrue;
			}
		// Fallback: any response block carrying our msg_id at word[4] (e.g. msg# block with id at offset 16).
		if (w[4] == aWantId)
			{
			aResult = KErrNone;
			Say("ACK matched id_ack=%d (hdr word0=%08x)", (int)w[4], (unsigned)w[0]);
			return ETrue;
			}
		aResult = KErrTimedOut;
		return EFalse;
		}

	TInt SendRailVote(TUint32 aResId, TUint32 aUv, TUint32 aMa, const char* aTag)
		{
		// 3 KVPs in exact ml_qcom_reg.c rpm_reg_write_active order: swen, uv, ma (SD init HPM load per sdhci-msm.c).
		TUint32 pkt[16];
		for (int i = 0; i < 16; ++i)
			pkt[i] = 0;
		static TUint32 nextMsgId = 1;
		TUint32 msgId = nextMsgId++;
		if (msgId == 0 || msgId == 1)
			msgId = nextMsgId++;

		pkt[0] = KRpmServiceReq;						// service_type 'req\0'
		pkt[1] = 20 + 36;								// hdr.length = sizeof(qcom_rpm_request)=20 + count=36
		pkt[2] = msgId;									// msg_id
		pkt[3] = 0;										// flags = QCOM_SMD_RPM_ACTIVE_STATE (0)
		pkt[4] = KLdobType;								// type = "ldob" (0x626f646c)
		pkt[5] = aResId;								// id = resource id (5 or 2)
		pkt[6] = 36;									// data_len = KVP bytes (3 * 12)
		pkt[7] = KKeySwen;								// KVP0 key "swen"
		pkt[8] = 4;										// KVP0 nbytes = 4
		pkt[9] = 1;										// KVP0 value = 1 (enable)
		pkt[10] = KKeyUv;								// KVP1 key "uv"
		pkt[11] = 4;									// KVP1 nbytes = 4
		pkt[12] = aUv;									// KVP1 value = 2960000 uV
		pkt[13] = KKeyMa;								// KVP2 key "ma" (0x0000616d)
		pkt[14] = 4;									// KVP2 nbytes = 4
		pkt[15] = aMa;									// KVP2 value = load in mA (800 for L5, 325 for L2)

		// GLINK TX_DATA header (16 bytes): cmd=9, param1=my lcid, param2=iid=0, chunk_size=64, left_size=0.
		TUint32 thdr[4] = { (TUint32)GCmdTxData | (MyLcid << 16), 0u, 64u, 0u };
		RspReady = EFalse;
		RspLen = 0;
		FragActive = EFalse;
		FragLen = 0;

		TInt r = GlinkTx(thdr, 16, (const TUint8*)pkt, 64);
		if (r != KErrNone)
			{
			Say("vote %s ldob%d TX failed r=%d", aTag, (int)aResId, r);
			return r;
			}
		Say("sent vote %s ldob%d uv=%d ma=%d msg_id=%d", aTag, (int)aResId, (int)aUv, (int)aMa, (int)msgId);

		TInt deadline = 3000;							// 3 s max per vote
		while (deadline > 0)
			{
			while (PumpOne()) {}
			if (RspReady)
				{
				TInt vr = KErrGeneral;
				if (ParseAndMatchAck(msgId, vr))
					return vr;
				RspReady = EFalse;						// unrelated/stale packet; keep waiting for matching ack
				}
			NKern::Sleep(NKern::TimerTicks(2));
			deadline -= 2;
			}
		Say("vote %s ldob%d TIMEOUT waiting ACK (3s)", aTag, (int)aResId);
		return KErrTimedOut;
		}

	TInt PowerBody()
		{
		// Parse TOC (read-only)
		const TUint32 tocPhys = KRpmMsgRamBase + KRpmMsgRamSize - KRpmTocSize;	// 0x77ef00
		TUint32 magic = R32(tocPhys), count = R32(tocPhys + 4);
		if (magic != KRpmTocMagic || count > (KRpmTocSize - 8) / 12)
			{
			Say("bad TOC magic=%08x count=%d", (unsigned)magic, (int)count);
			return KErrCorrupt;
			}
		TBool haveTx = EFalse, haveRx = EFalse;
		TUint32 txOff = 0, txSz = 0, rxOff = 0, rxSz = 0;
		for (TUint32 i = 0; i < count; ++i)
			{
			TUint32 ep = tocPhys + 8 + 12 * i;
			TUint32 id = R32(ep), off = R32(ep + 4), sz = R32(ep + 8);
			if (off > KRpmMsgRamSize || sz > KRpmMsgRamSize - off)
				continue;
			if (id == KRpmTxFifoId) { txOff = off; txSz = sz; haveTx = ETrue; }
			else if (id == KRpmRxFifoId) { rxOff = off; rxSz = sz; haveRx = ETrue; }
			}
		if (!haveTx || !haveRx || txSz < 256 || rxSz < 256 || (txSz & 3u) || (rxSz & 3u))
			{
			Say("TOC fifo descriptors invalid");
			return KErrNotFound;
			}
		TxDescBase = KRpmMsgRamBase + txOff; TxFifoPhys = TxDescBase + 8; TxSize = txSz;
		RxDescBase = KRpmMsgRamBase + rxOff; RxFifoPhys = RxDescBase + 8; RxSize = rxSz;

		// Verify head/tail indices are within ring bounds before touching anything. Never reset pointers.
		TUint32 th = R32(TxDescBase + 4), tt = R32(TxDescBase);
		TUint32 rh = RxHeadNow(), rt = RxTailNow();
		Say("init rings tx h=%x t=%x, rx h=%x t=%x (sz=%x)", (unsigned)th, (unsigned)tt, (unsigned)rh, (unsigned)rt, (unsigned)TxSize);
		if (th >= TxSize || tt >= TxSize || rh >= RxSize || rt >= RxSize)
			{
			Say("ring pointers out of range - refuse to touch");
			return KErrCorrupt;
			}

		// Drain any already-present RX records (without losing state) before VERSION handshake.
		while (PumpOne()) {}

		// Step 1: send GLINK VERSION (cmd=0, param1=1, param2=features=0) and allow RPM to start its OPEN.
		TUint32 verHdr[2] = { (TUint32)GCmdVersion | (1u << 16), 0u };
		GlinkTx(verHdr, 8, NULL, 0);
		Say("sent VERSION v1 feat=0");

		// Wait briefly for RPM-initiated VERSION / OPEN, then send our OPEN for "rpm_requests".
		PumpFor(300);
		SendOurOpen();
		Say("sent our OPEN lcid=%d name=rpm_requests", (int)MyLcid);

		// Pump until channel fully open (both directions acked), up to ~4 s.
		TInt rem = 4000;
		while (rem > 0 && !(OpenReqRx && OpenAckRx))
			{
			while (PumpOne()) {}
			NKern::Sleep(NKern::TimerTicks(5));
			rem -= 5;
			}
		Say("open state: reqRx=%d ackRx=%d haveRcid=%d (rcid=%d lcid=%d)",
			(int)OpenReqRx, (int)OpenAckRx, (int)HaveRcid, (int)Rcid, (int)MyLcid);
		if (!OpenReqRx && !OpenAckRx)
			{
			Say("channel open failed (no RPM OPEN/OPEN_ACK) - no votes sent");
			return KErrTimedOut;
			}
		if (!OpenReqRx)
			{
			// If only OPEN_ACK arrived, use RPM's OPEN to learn rcid before TX_DATA responses.
			Say("note: no RPM-initiated OPEN yet (tx uses lcid=%d)", (int)MyLcid);
			}

		// Step 2: vote VDD (ldob5) and VDD-IO (ldob2) to DTB 2960000 uV on active set, with Linux HPM load (ma) KVP.
		TInt r5 = SendRailVote(5, KUvSd, 800, "vdd(l5)");		// SD_VMMC_MAX_LOAD_UA = 800000 uA -> 800 mA
		NKern::Sleep(NKern::TimerTicks(20));
		if (r5 != KErrNone)
			{
			Say("ldob5 vote failed r=%d -> stop before ldob2", r5);
			return r5;
			}
		TInt r2 = SendRailVote(2, KUvSd, 325, "vddio(l2)");		// pre-card load = max(325000, 22000) uA = 325 mA
		if (r2 != KErrNone)
			{
			Say("ldob2 vote failed r=%d", r2);
			return r2;
			}

		Say("both ldob5 & ldob2 active votes ACKed (2960000 uV) - 0 SPMI writes");
		return KErrNone;
		}

	void SetSummary(const char* aFmt, ...)
		{
		VA_LIST list;
		VA_START(list, aFmt);
		TBuf8<128> b;
		Kern::AppendFormat(b, aFmt, list);
		VA_END(list);
		TInt n = b.Length() < (TInt)sizeof(RpmSummary) - 1 ? b.Length() : (TInt)sizeof(RpmSummary) - 1;
		const TUint8* p = b.Ptr();
		for (TInt i = 0; i < n; ++i)
			RpmSummary[i] = (char)p[i];
		RpmSummary[n] = 0;
		}

	void RpmTrapHandler(TExcTrap* aTrap, DThread*, TAny*)
		{
		aTrap->Exception(-9500);
		}

	TA64DevState RpmStatus(TDes8& aDetail)
		{
		A64Device_Format(aDetail, "%s", RpmSummary);
		return RpmLastErr ? EA64DevError : (OpenAckRx || OpenReqRx ? EA64DevOk : EA64DevPartial);
		}
	A64_DEVICE("rpmg", "RPM GLINK SD rail votes", "athena_rpm", RpmStatus);
	}

TInt AthenaRpm_SdPowerVote()
	{
	RpmSummary[0] = 0;
	OpenAckRx = EFalse; OpenReqRx = EFalse; HaveRcid = EFalse;
	TInt r = KErrNone;
	XTRAP(r, RpmTrapHandler, r = PowerBody());
	if (r != KErrNone)
		{
		RpmLastErr = r;
		SetSummary("vote failed r=%d (no SPMI)", r);
		Say("SdPowerVote result r=%d (contained)", r);
		}
	else
		{
		RpmLastErr = 0;
		SetSummary("ldob5/2 ACK 2.96V lcid=%d", (int)MyLcid);
		}
	return r;
	}
