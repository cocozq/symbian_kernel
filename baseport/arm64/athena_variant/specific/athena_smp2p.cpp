// SPDX-License-Identifier: Apache-2.0
//
// athena_smp2p.cpp -- KEY2 (athena / SDM660) SMP2P modem edge, ported directly from sdm670_assp/qcom_smp2p.cpp.
// Verified against KEY2 live DTB /proc/device-tree/soc/qcom,smp2p-modem:
//   qcom,smem = <435, 428> (inbound 435, outbound 428)
//   qcom,local-pid = 0, qcom,remote-pid = 1 (KSmemHostModem)
//   mboxes = <0x91, 14> (APCS doorbell 0x17911008 bit 14)
//   entries: "master-kernel", "slave-kernel", "ipa", "wlan"
// Polled only (no GIC IRQ).
#include <kernel/kern_priv.h>
#include "board.h"
#include "../../sdm670_assp/qcom_smem.h"
#include "../../sdm670_assp/qcom_smp2p.h"

const TUint32 KApcsSend = 0x17911008;						// APCS IPC doorbell (mapped in athena.cpp)
const TUint32 KMagic = 0x504d5324;							// "$SMP"
const TInt KEntries = 16, KName = 16;
const TUint32 KFeatureSsrAck = 1, KFlagRestartDone = 1, KFlagRestartAck = 2;

static inline void AthenaSmp2pKick(TInt aBit)
	{
	__e32_memory_barrier();
	*(volatile TUint32*)A64_Io(KApcsSend) = 1u << aBit;
	}

struct SItem
	{
	TUint32 iMagic;
	TUint32 iVersionFeatures;								// version in bits 0..7, features 8..31
	TUint16 iLocalPid, iRemotePid, iTotal, iValid;
	TUint32 iFlags;
	struct { TUint8 iName[KName]; TUint32 iValue; } iEntry[KEntries];
	};

struct SEdge
	{
	TInt iRemote, iInItem, iOutItem, iBit;
	const char* iOutNames[2];
	SItem* iOut;
	TBool iNegotiated, iSsrAck, iAckState;
	TUint32 iGeneration;
	TUint32 iStale[KEntries];
	TUint32 iStaleMask;
	};
static NFastMutex StateLock;
static SEdge Edges[] = {
	{ KSmemHostModem, 435, 428, 14, { "master-kernel", "ipa" }, NULL, EFalse, EFalse, EFalse, 0, { 0 }, 0 },
	{ KSmemHostAdsp,  443, 429, 10, { "master-kernel", "ssr" }, NULL, EFalse, EFalse, EFalse, 0, { 0 }, 0 },
	};

static SEdge* Edge(TInt aRemote)
	{
	for (TUint i = 0; i < sizeof(Edges) / sizeof(Edges[0]); ++i)
		if (Edges[i].iRemote == aRemote)
			return &Edges[i];
	return NULL;
	}

static SItem* In(const SEdge& aE)
	{
	SItem* in = (SItem*)Smem_Get(aE.iRemote, aE.iInItem);
	return in && in->iMagic == KMagic && (in->iVersionFeatures & 0xff) ? in : NULL;
	}

static void SetName(TUint8* aDst, const char* aSrc)
	{
	TInt i = 0;
	for (; i < KName && aSrc[i]; ++i)
		aDst[i] = (TUint8)aSrc[i];
	for (; i < KName; ++i)
		aDst[i] = 0;
	}

static TBool NameIs(const TUint8* aName, const char* aS)
	{
	for (TInt i = 0; i < KName; ++i)
		{
		if (aName[i] != (TUint8)aS[i])
			return EFalse;
		if (!aS[i])
			return ETrue;
		}
	return ETrue;
	}

TInt Smp2p_Start(TInt aRemote)
	{
	SEdge* e = Edge(aRemote);
	if (!e)
		return KErrArgument;
	NKern::FMWait(&StateLock);
	TBool up = e->iOut != NULL;
	TUint32 generation = e->iGeneration;
	NKern::FMSignal(&StateLock);
	if (up)
		return KErrNone;
	TInt r = Smem_Alloc(aRemote, e->iOutItem, sizeof(SItem));
	if (r != KErrNone && r != KErrAlreadyExists)
		return r;
	SItem* out = (SItem*)Smem_Get(aRemote, e->iOutItem);
	if (!out)
		return KErrNotFound;
	SItem* in = In(*e);
	TUint32 inVersion = in ? in->iVersionFeatures & 0xff : 0;
	NKern::FMWait(&StateLock);
	if (generation != e->iGeneration)
		{
		NKern::FMSignal(&StateLock);
		return KErrDied;
		}
	if (e->iOut)
		{
		NKern::FMSignal(&StateLock);
		return KErrNone;
		}
	memclr(out, sizeof(SItem));
	out->iMagic = KMagic;
	out->iLocalPid = 0;
	out->iRemotePid = (TUint16)aRemote;
	out->iTotal = KEntries;
	for (TInt i = 0; i < 2; ++i)
		SetName(out->iEntry[out->iValid++].iName, e->iOutNames[i]);
	__e32_memory_barrier();
	out->iVersionFeatures = (KFeatureSsrAck << 8) | (inVersion && inVersion <= 2 ? inVersion : 2);
	e->iOut = out;
	AthenaSmp2pKick(e->iBit);
	NKern::FMSignal(&StateLock);
	return KErrNone;
	}

TInt Smp2p_In(TInt aRemote, const char* aEntry, TUint32& aValue)
	{
	SEdge* e = Edge(aRemote);
	SItem* in = e ? In(*e) : NULL;
	if (!in)
		return KErrNotReady;
	for (TInt i = 0; i < in->iValid && i < KEntries; ++i)
		if (NameIs(in->iEntry[i].iName, aEntry))
			{
			aValue = in->iEntry[i].iValue;
			if (e->iStaleMask & (1u << i))
				{
				if (aValue == e->iStale[i])
					aValue = 0;
				else
					e->iStaleMask &= ~(1u << i);
				}
			return KErrNone;
			}
	return KErrNotReady;
	}

TInt Smp2p_InRaw(TInt aRemote, const char* aEntry, TUint32& aValue)
	{
	SEdge* e = Edge(aRemote);
	SItem* in = e ? In(*e) : NULL;
	if (!in)
		return KErrNotReady;
	for (TInt i = 0; i < in->iValid && i < KEntries; ++i)
		if (NameIs(in->iEntry[i].iName, aEntry))
			{
			aValue = in->iEntry[i].iValue;
			return KErrNone;
			}
	return KErrNotReady;
	}

TUint32 Smp2p_Generation(TInt aRemote)
	{
	SEdge* e = Edge(aRemote);
	NKern::FMWait(&StateLock);
	TUint32 generation = e ? e->iGeneration : ~0u;
	NKern::FMSignal(&StateLock);
	return generation;
	}

TInt Smp2p_Set(TInt aRemote, const char* aEntry, TUint32 aMask, TUint32 aValue, TUint32 aGeneration)
	{
	SEdge* e = Edge(aRemote);
	if (!e)
		return KErrArgument;
	NKern::FMWait(&StateLock);
	SItem* out = e->iOut;
	TInt r = KErrNotReady;
	if (out && (aGeneration == ~0u || aGeneration == e->iGeneration))
		{
		r = KErrNotFound;
		for (TInt i = 0; i < out->iValid && i < KEntries; ++i)
			if (NameIs(out->iEntry[i].iName, aEntry))
				{
				volatile TUint32& v = out->iEntry[i].iValue;
				TUint32 old = v, now = (old & ~aMask) | (aValue & aMask);
				v = now;
				if (now != old)
					AthenaSmp2pKick(e->iBit);
				r = KErrNone;
				break;
				}
		}
	NKern::FMSignal(&StateLock);
	return r;
	}

void Smp2p_Poll(TInt aRemote)
	{
	SEdge* e = Edge(aRemote);
	SItem* in = e ? In(*e) : NULL;
	if (!in)
		return;
	NKern::FMWait(&StateLock);
	if (!e->iOut)
		{
		NKern::FMSignal(&StateLock);
		return;
		}
	TUint32 inV = in->iVersionFeatures & 0xff, outV = e->iOut->iVersionFeatures & 0xff;
	if (!e->iNegotiated)
		{
		if (inV == outV)
			{
			TUint32 features = (e->iOut->iVersionFeatures >> 8) & (in->iVersionFeatures >> 8);
			e->iOut->iVersionFeatures = outV | features << 8;
			e->iSsrAck = (features & KFeatureSsrAck) != 0;
			e->iNegotiated = ETrue;
			Kern::Printf("[smp2p] negotiated v%u feat=0x%x (ssr_ack=%d)", outV, features, e->iSsrAck ? 1 : 0);
			}
		else if (inV && inV < outV)
			{
			e->iOut->iVersionFeatures = (e->iOut->iVersionFeatures & ~0xffu) | inV;
			AthenaSmp2pKick(e->iBit);
			}
		}
	if (e->iSsrAck && ((in->iFlags & KFlagRestartDone) != 0) != e->iAckState)
		{
		e->iAckState = !e->iAckState;
		e->iOut->iFlags = (e->iOut->iFlags & ~KFlagRestartAck) | (e->iAckState ? KFlagRestartAck : 0);
		AthenaSmp2pKick(e->iBit);
		}
	NKern::FMSignal(&StateLock);
	}

void Smp2p_Dump(TInt aRemote, void (*aSay)(const char*, ...))
	{
	SEdge* e = Edge(aRemote);
	if (!e)
		return;
	SItem snapshot;
	NKern::FMWait(&StateLock);
	TBool haveOut = e->iOut != NULL;
	if (haveOut)
		memcpy(&snapshot, e->iOut, sizeof(snapshot));
	TBool negotiated = e->iNegotiated;
	NKern::FMSignal(&StateLock);
	const SItem* items[2] = { haveOut ? &snapshot : NULL, In(*e) };
	for (TInt k = 0; k < 2; ++k)
		{
		const SItem* p = items[k];
		if (!p)
			{
			aSay("smp2p %d %s: none", aRemote, k ? "in" : "out");
			continue;
			}
		aSay("smp2p %d %s: version %d features %x pids %d->%d entries %d flags %x%s", aRemote, k ? "in" : "out",
			p->iVersionFeatures & 0xff, p->iVersionFeatures >> 8, p->iLocalPid, p->iRemotePid, p->iValid, p->iFlags,
			!k && negotiated ? " (negotiated)" : "");
		}
	}

TInt Smp2p_Reset(TInt aRemote)
	{
	SEdge* e = Edge(aRemote);
	if (!e)
		return KErrArgument;
	NKern::FMWait(&StateLock);
	e->iOut = NULL;
	e->iNegotiated = EFalse;
	e->iSsrAck = EFalse;
	e->iAckState = EFalse;
	e->iStaleMask = 0;
	++e->iGeneration;
	NKern::FMSignal(&StateLock);
	return KErrNone;
	}
