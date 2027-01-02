// SPDX-License-Identifier: Apache-2.0
// athena_glink.h -- modem GLINK over SMEM (items 478/479/480), doorbell APCS 0x17911008 bit 15, 1 ms poll.
#ifndef ATHENA_GLINK_H
#define ATHENA_GLINK_H

typedef void (*TGlinkRx)(TAny* aPtr, const TUint8* aData, TInt aLen);	// whole message, on the GLINK poll context

TInt Glink_Start(TInt aRemote);								// KSmemHostModem = 1
TInt Glink_Open(TInt aRemote, const char* aName, TGlinkRx aRx, TAny* aPtr);
TInt Glink_Send(TInt aChannel, const TAny* aData, TInt aLen);
TInt Glink_TrySend(TInt aChannel, const TAny* aData, TInt aLen);
TInt Glink_SetSignals(TInt aChannel, TUint32 aSigs);
TInt Glink_Stop(TInt aRemote);
TBool Glink_IsVersionAcked(TInt aRemote);
void Glink_Dump(void (*aSay)(const char*, ...));

#endif
