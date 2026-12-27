// Portions Copyright The Phorepoc Authors
// SPDX-License-Identifier: Apache-2.0
//
// a64_media.cpp -- the local-media stack of the AArch64 kernel image (Phorepoc's xk_media.cpp): the unmodified ELOCD
// (drivers/locmedia) and local drive 0 -- the persistent block drive (a64_medblk.cpp: QEMU virtio-blk, Pixel eMMC
// userdata) when the board has one, else the internal RAM drive (drivers/medint/iram.cpp) -- are linked in as
// built-in extensions, their entry points renamed by build-ekern.sh. In a real ROM each is its own DLL; the user side's loader (the
// NeoSymbian/build efile.exe) answers KErrAlreadyExists when F32 asks for them.
#include <kernel/kern_priv.h>
#include "a64_blk.h"

TInt InitExtension_locmedia();
DLogicalDevice* CreateLogicalDevice_locmedia();
TInt InitExtension_medint();
DPhysicalDevice* CreatePhysicalDevice_medint();
TInt InitExtension_medblk();
DPhysicalDevice* CreatePhysicalDevice_medblk();
TInt InitExtension_medrofs();
DPhysicalDevice* CreatePhysicalDevice_medrofs();
TInt InitExtension_medverity();
DPhysicalDevice* CreatePhysicalDevice_medverity();
extern "C" TUint8 __urofs_base[], __urofs_end[];		// ekern.lds: the ROFS image, empty without ROFS=1

// Board hook for kernel-only (USERSIDE=0) RAM drive checks, after ELOCD + the local drives are registered.
// Weak default does nothing, so boards that do not override it see no behaviour change.
extern "C" __attribute__((weak)) void A64_RamDriveSelfTest() {}
// Board hook BEFORE the IRAM physical/media driver is created (DMediaDriverIRam::DoCreate reads
// TInternalRamDrive::Size() once, so an Adjust after install would leave caps/partition length at 0).
// Called only when local drive 0 is the RAM drive (no persistent block device). Weak default does nothing.
extern "C" __attribute__((weak)) void A64_RamDrivePreInit() {}

void A64StartMedia()
	{
	TInt r = InitExtension_locmedia();				// EHalGroupMedia: estart stops at ESTART_7 without it
	Kern::Printf("[media] locmedia (ELOCD) InitExtension -> %d", r);
	DLogicalDevice* ld = CreateLogicalDevice_locmedia();
	r = ld ? Kern::InstallLogicalDevice(ld) : KErrNoMemory;
	Kern::Printf("[media] InstallLogicalDevice(LocDrv) -> %d", r);
	TBool blk = A64Blk_Start() == KErrNone;				// a persistent disk: it is local drive 0, else the RAM drive
	if (!blk)										// RAM drive C:: size the flexible chunk before Media.IRam reads Size()
		{
		A64_RamDrivePreInit();						// board override first (weak default does nothing)
		if (TInternalRamDrive::Size() < 4 * 1024 * 1024)
			{
			TInt ar = TInternalRamDrive::Adjust(4 * 1024 * 1024);
			Kern::Printf("[iram] default pre-init Adjust(4MB) r=%d size=%d", ar, TInternalRamDrive::Size());
			}
		}
	DPhysicalDevice* pd = blk ? CreatePhysicalDevice_medblk() : CreatePhysicalDevice_medint();
	r = pd ? Kern::InstallPhysicalDevice(pd) : KErrNoMemory;
	Kern::Printf("[media] InstallPhysicalDevice(%s) -> %d", blk ? "Media.Blk" : "Media.IRam", r);
	r = blk ? InitExtension_medblk() : InitExtension_medint();
	Kern::Printf("[media] %s = local drive 0 -> %d", blk ? "block drive" : "IRAM", r);
	if (__urofs_end != __urofs_base)						// Z:'s ROFS part (docs/filesystem.md FS4a): local drive 2
		{
		pd = CreatePhysicalDevice_medrofs();
		r = pd ? Kern::InstallPhysicalDevice(pd) : KErrNoMemory;
		if (r == KErrNone)
			r = InitExtension_medrofs();
		Kern::Printf("[media] ROFS image (%d KB) = local drive 2 -> %d", (TInt)((__urofs_end - __urofs_base) >> 10), r);
		pd = CreatePhysicalDevice_medverity();			// FS5a: every ROFS read checked against boot.img's hashes
		r = pd ? Kern::InstallPhysicalDevice(pd) : KErrNoMemory;
		if (r == KErrNone)
			r = InitExtension_medverity();
		Kern::Printf("[media] ROFS hash check on local drive 2 -> %d", r);
		}
	A64_RamDriveSelfTest();							// board RAM drive self-check (athena USERSIDE=0: IRAM R/W)
	}
