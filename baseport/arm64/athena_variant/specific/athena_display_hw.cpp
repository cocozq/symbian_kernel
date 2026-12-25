// SPDX-License-Identifier: Apache-2.0
// athena_display_hw.cpp -- KEY2 P2 bring-up display hook (NeoDisplay LDD's neo_display_hw.h): no DPU/DSI driver yet.
// ABL's continuous-splash pipeline is already scanning cont_splash_mem @ 0x9d400000 (1080x1620, stride 4320 B, XR24).
// a64_display.cpp maps A64_FbPhys (0x9d400000) into TheFbChunk, so:
//  - Present() copies a damage rect from the LDD buffer into that framebuffer and cleans CPU cache to PoC (MDSS on
//    SDM660 is not guaranteed to snoop CPU cache);
//  - a 60 Hz timer acts as the frame boundary while Vsync is on (and also cleans the full visible frame so direct
//    writes through TheFbChunk/iVideoAddress by legacy window server paths reach DRAM).
// Later (P4+ display stage) this is replaced by SDM660 MDSS/DSI panel control; nothing here touches DSI or panel regs.
#include <kernel/kern_priv.h>
#include <kernel/cache.h>
#include "board.h"
#include "neo_display_hw.h"

TLinAddr A64_FbLinear();						// a64_display.cpp: TheFbChunk->LinearAddress() (maps A64_FbPhys)

static void FrameTimerFn(TAny*);
static NTimer FrameTimer(FrameTimerFn, NULL);
static TInt VsyncUsers;
static TUint64 FrameNext;						// next 60 Hz boundary in NKern timestamps

static TInt TicksUntil(TUint64 aWhen)
	{
	TUint64 now = NKern::Timestamp();
	TUint64 us = aWhen > now ? (aWhen - now) * 1000000 / NKern::TimestampFrequency() : 0;
	TInt t = (TInt)(us / NKern::TickPeriod());
	return t > 0 ? t : 1;
	}

static void FrameTimerFn(TAny*)
	{
	TUint8* fb = (TUint8*)A64_FbLinear();
	if (fb)
		Cache::SyncMemoryBeforeDmaWrite((TLinAddr)fb, A64_FbStride * A64_FbHeight);
	NeoDisplay_Frame(NKern::Timestamp(), ETrue);
	FrameNext += NKern::TimestampFrequency() / 60;
	if (VsyncUsers)
		FrameTimer.Again(TicksUntil(FrameNext));
	}

TInt NeoDisplayHw_Info(TNeoDisplayHwInfo& aInfo)
	{
	if (!A64_FbLinear())
		return KErrNotReady;
	aInfo.iWidth = A64_FbWidth, aInfo.iHeight = A64_FbHeight, aInfo.iRefreshMilliHz = 60000;
	aInfo.iCaps = 0;							// CPU-copied Present only (no DPU planes/vsync IRQ/scanout flip)
	return KErrNone;
	}

TInt NeoDisplayHw_Vsync(TBool aOn)				// thread context, counted like a64_ramfb.cpp
	{
	if (aOn && VsyncUsers++ == 0)
		{
		FrameNext = NKern::Timestamp() + NKern::TimestampFrequency() / 60;
		FrameTimer.OneShot(TicksUntil(FrameNext));
		}
	else if (!aOn && VsyncUsers > 0 && --VsyncUsers == 0)
		FrameTimer.Cancel();
	return KErrNone;
	}

void NeoDisplayHw_Present(TPhysAddr, TLinAddr aKern, TUint32 aStride, const TNeoDisplayRect& aD)
	{
	TUint8* fb = (TUint8*)A64_FbLinear();
	if (!fb || !aKern)
		return;
	TInt x0 = aD.iX < 0 ? 0 : aD.iX, y0 = aD.iY < 0 ? 0 : aD.iY;
	TInt x1 = aD.iX + aD.iWidth, y1 = aD.iY + aD.iHeight;
	if (x1 > A64_FbWidth) x1 = A64_FbWidth;
	if (y1 > A64_FbHeight) y1 = A64_FbHeight;
	if (x1 <= x0 || y1 <= y0)
		return;
	TInt w = x1 - x0;
	if ((TLinAddr)fb != aKern)
		for (TInt y = y0; y < y1; ++y)
			memcpy(fb + (TUint32)y * A64_FbStride + x0 * 4,
				   (const TUint8*)aKern + (TUint32)y * aStride + x0 * 4, w * 4);
	// Clean the damaged rows (not just the source buffer) because the panel scans 0x9d400000 from DRAM.
	for (TInt y = y0; y < y1; ++y)
		Cache::SyncMemoryBeforeDmaWrite((TLinAddr)(fb + (TUint32)y * A64_FbStride + x0 * 4), w * 4);
	}

TInt NeoDisplayHw_Restore() { return KErrNone; }	// continuous splash keeps scanning 0x9d400000

TInt NeoDisplayHw_Check(const TNeoDisplayHwPlane*, TInt aCount)
	{
	// iCaps has no KNeoDisplayCapPlanes: only an empty stack is vacuously valid, hardware planes are unsupported.
	return aCount == 0 ? KErrNone : KErrArgument;
	}
