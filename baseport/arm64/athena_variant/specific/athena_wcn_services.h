// SPDX-License-Identifier: Apache-2.0
// Minimal QRTR firmware support services for KEY2 WCN3990 bring-up (R19):
//   Locator (service 64, port 0x11), RMTFS (service 14, port 0x10), TFTP (service 4096, port 0x12),
//   and the WLFW client (service 69, local port 0x26).
// All entry points run on the single bring-up supervisor thread (never in the GLINK DFC callback).

#ifndef ATHENA_WCN_SERVICES_H
#define ATHENA_WCN_SERVICES_H

#include <e32def.h>

// Enqueue a QRTR packet (reliable ordered retry queue owned by the router).
typedef void (*TWcnQrtrSendFn)(TUint32 aTy, TUint32 aSrcPort, TUint32 aDstNode, TUint32 aDstPort,
	const TUint8* aData, TInt aSize);

// One non-blocking send attempt; returns KErrNone on success or an error code (KErrNotReady / KErrOverflow).
typedef TInt (*TWcnQrtrTryFn)(TUint32 aTy, TUint32 aSrcPort, TUint32 aDstNode, TUint32 aDstPort,
	const TUint8* aData, TInt aSize);

// Loads RMTFS partition images from microSD /fw into RAM and maps/assigns the rmtfs shared carve-out.
// Must be called before the modem boots (after Smem_Init and WcnFw_Mount).
TInt WcnServices_Init();

void WcnServices_OnData(TWcnQrtrSendFn aSend, TWcnQrtrTryFn aTry, TUint32 aSrcNode, TUint32 aSrcPort,
	TUint32 aDstPort, const TUint8* aData, TInt aSize);
void WcnServices_OnServer(TWcnQrtrSendFn aSend, TBool aAdded, TUint32 aService, TUint32 aIw, TUint32 aNode, TUint32 aPort);
void WcnServices_Tick(TWcnQrtrSendFn aSend, TWcnQrtrTryFn aTry);

#endif
