// SPDX-License-Identifier: Apache-2.0
// athena_ektest.cpp -- board hooks for KEY2 (athena) full-kernel (ekern) bring-up tests. Built via variant_drivers()
// with the kernel's flags (-std=gnu++03, full kernel includes), so: no lambdas, no C++11 `auto` in function bodies.
// a64_media.cpp calls A64_RamDriveSelfTest() after ELOCD + Media.IRam (local drive 0) are registered. Without the
// user ROM (USERSIDE=0) there is no F32/estart to format/mount C: as FAT, and flexible memory model starts the RAM
// drive chunk at size 0 (K::InitNvRam). Prove the RAM drive storage backend itself in kernel context: enlarge the
// chunk to 4 MB, verify Size/Base/MaxSize, write+read-check every word of the 4 MB, then zero it back so Media.IRam
// is left clean for a later FAT mount. on-screen summary pinning is done by athena.cpp's console line mirror.
#include <kernel/kern_priv.h>
#include "board.h"

extern "C" void A64_RamDrivePreInit()
	{
	// Flexible memory model starts the RAM drive chunk at size 0 (K::InitNvRam). DMediaDriverIRam::DoCreate reads
	// Size() at driver creation to set iTotalSizeInBytes / Caps().iSize, so size it BEFORE Media.IRam is created.
	if (TInternalRamDrive::Size() < 4 * 1024 * 1024)
		{
		TInt r = TInternalRamDrive::Adjust(4 * 1024 * 1024);
		Kern::Printf("[iram] pre-init Adjust(4MB) r=%d size=%d max=%d", r, TInternalRamDrive::Size(), TInternalRamDrive::MaxSize());
		}
	}

extern "C" void A64_RamDriveSelfTest()
	{
	const TInt kBytes = 4 * 1024 * 1024;
	TInt r = TInternalRamDrive::Adjust(kBytes);
	TInt size = TInternalRamDrive::Size();
	TInt max = TInternalRamDrive::MaxSize();
	if (r != KErrNone || size != kBytes || max < kBytes)
		{
		Kern::Printf("[iram] RAM drive Adjust(4MB) FAIL: r=%d size=%d max=%d", r, size, max);
		return;
		}
	TLinAddr base = TInternalRamDrive::Base();
	if (!base)
		{
		Kern::Printf("[iram] RAM drive FAIL: Base() returned 0 after Adjust(4MB)");
		return;
		}
	TUint32* p = (TUint32*)base;
	const TInt words = kBytes / 4;
	TUint32 seed = 0x6d2b79f5u;
	for (TInt i = 0; i < words; ++i)
		{
		seed = seed * 1664525u + 1013904223u;
		p[i] = seed;
		}
	__asm__ __volatile__("dsb sy" ::: "memory");
	seed = 0x6d2b79f5u;
	TInt bad = -1;
	for (TInt i = 0; i < words; ++i)
		{
		seed = seed * 1664525u + 1013904223u;
		if (p[i] != seed) { bad = i; break; }
		}
	for (TInt j = 0; j < words; ++j)
		p[j] = 0;
	__asm__ __volatile__("dsb sy" ::: "memory");
	if (bad >= 0)
		Kern::Printf("[iram] RAM drive FAIL: R/W mismatch at word %d (offset %x)", bad, bad * 4);
	else
		Kern::Printf("[iram] RAM drive (Media.IRam local drive 0) 4MB Adjust+R/W PASS base=%08x size=%d", base, size);
	}
