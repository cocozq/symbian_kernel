// SPDX-License-Identifier: Apache-2.0
// cfattest.cpp -- user-side (EL0, USERSIDE=1) FAT file-system test on C: (the IRAM RAM drive on boards without a
// persistent block device). Built by tools/build-cfattest.py as a small E32 EXE named SYSSTART.EXE in a minimal
// XIP core ROM, so estart launches it automatically after efile.exe has formatted/mounted C: per estart.txt.
// Prints [cfat] progress via RDebug::Printf (kernel debug console: athena framebuffer screen + 64 KB ring, QEMU
// PL011 serial). Ends with one decisive line:
//   [cfat] PASS FAT C: mount 512KB R/W seek ow LFN rename del
// or on failure:
//   [cfat] FAIL step=<n> r=<err>
// Step legend (also printed at start): 1=connect/vol 2=mkdir 3=write 4=flush/size 5=read 6=seek 7=overwrite
// 8=rename 9=dirlist 10=delete/rmdir.
// Plain Symbian C++03: no C++11, no C++ exceptions/RTTI, no floating point, no global objects with constructors.

#include <e32std.h>
#include <e32base.h>
#include <f32file.h>

namespace
	{
	const TInt KWriteBytes = 524288;			// 512 KB: spans many FAT clusters on a 4 MB volume
	const TInt KRawCap = 4096;
	TUint8 gRaw[KRawCap];						// plain BSS array (zero-init, no ctor)

	inline TUint8 ByteAt(TUint32 aPos)
		{
		TUint32 x = aPos * 2654435761u;
		x ^= (x >> 13);
		x += 0x9e3779b9u;
		return (TUint8)((x >> 16) ^ (x & 0xffu));
		}

	void FillPat(TInt aPos, TInt aLen, TUint8 aSeedXor)
		{
		for (TInt i = 0; i < aLen; ++i)
			gRaw[i] = (TUint8)(ByteAt((TUint32)(aPos + i)) ^ aSeedXor);
		}

	TInt VerifyPat(TInt aPos, TInt aLen, TUint8 aSeedXor, TInt& aBadOff)
		{
		for (TInt i = 0; i < aLen; ++i)
			{
			if (gRaw[i] != (TUint8)(ByteAt((TUint32)(aPos + i)) ^ aSeedXor))
				{
				aBadOff = aPos + i;
				return KErrGeneral;
				}
			}
		return KErrNone;
		}

	// Synchronous Volume() via the async request overload (avoids FAT32 iVolSizeAsync partial free-space snapshot).
	TInt GetVol(RFs& aFs, TVolumeInfo& aVol)
		{
		TRequestStatus st;
		aFs.Volume(aVol, EDriveC, st);
		User::WaitForRequest(st);
		return st.Int();
		}

	TInt Fail(RFs& aFs, TInt aStep, TInt aErr)
		{
		RDebug::Printf("[cfat] FAIL step=%d r=%d", aStep, aErr);
		aFs.Close();
		return aErr ? aErr : KErrGeneral;
		}

	_LIT(KDirPath, "C:\\NeoTest\\Sub\\");
	_LIT(KDirRoot, "C:\\NeoTest\\");
	_LIT(KFile1, "C:\\NeoTest\\Sub\\Hello NeoSymbian FAT32 LongName Test.bin");
	_LIT(KFile2, "C:\\NeoTest\\Sub\\Renamed NeoSymbian FAT Test Data.bin");
	}

GLDEF_C TInt E32Main()
	{
	// dev_exe_startup RunThread does NOT install CTrapCleanup; RFs::GetDir / internal TRAPs push to the
	// cleanup stack and panic E32USER-CBase 69 (EClnNoTrapHandlerInstalled) without one.
	CTrapCleanup* cleanup = CTrapCleanup::New();
	if (!cleanup)
		{
		RDebug::Printf("[cfat] FAIL step=1 r=-4");
		return KErrNoMemory;
		}
	RDebug::Printf("[cfat] start USERSIDE=1 user-mode FAT test (steps 1..10)");
	RFs fs;
	TInt r = fs.Connect();
	if (r != KErrNone)
		{
		RDebug::Printf("[cfat] FAIL step=1 r=%d", r);
		return r;
		}

	// Step 1: C: mounted on IRAM and sized > 0 (estart.txt FS_FORMAT_CORRUPT formats the blank RAM drive).
	TDriveList dl;
	r = fs.DriveList(dl);
	if (r != KErrNone)
		return Fail(fs, 1, r);
	RDebug::Printf("[cfat] drives mask bytes:");
	for (TInt d = 0; d < KMaxDrives && d < dl.Length(); ++d)
		{
		if (dl[d])
			{
			TDriveInfo di;
			if (fs.Drive(di, d) == KErrNone)
				RDebug::Printf("[cfat]   drive %c present media=%d att=%x mediaAtt=%x", 'A' + d, (TInt)di.iType, di.iDriveAtt, di.iMediaAtt);
			}
		}

	TVolumeInfo v0;
	r = GetVol(fs, v0);
	if (r != KErrNone || v0.iSize <= 0 || v0.iFree <= 0)
		return Fail(fs, 1, r != KErrNone ? r : -99);
	TInt totalKB = (TInt)(v0.iSize >> 10);
	TInt free0KB = (TInt)(v0.iFree >> 10);
	RDebug::Printf("[cfat] C: mounted media=%d sizeKB=%d free0KB=%d mediaAtt=%x", (TInt)v0.iDrive.iType, totalKB, free0KB, v0.iDrive.iMediaAtt);

	// Info only: mounting FAT again on an already mounted drive typically returns KErrAlreadyExists (-25).
	TInt mr = fs.MountFileSystem(_L("FAT"), EDriveC);
	RDebug::Printf("[cfat] MountFileSystem(FAT,C:) info r=%d", mr);

	// Step 2: nested directories.
	r = fs.MkDirAll(KDirPath);
	if (r != KErrNone && r != KErrAlreadyExists)
		return Fail(fs, 2, r);

	// Step 3: create long-name file and write 512 KB deterministic pattern.
	{
	RFile f;
	r = f.Create(fs, KFile1, EFileWrite | EFileShareExclusive);
	if (r != KErrNone)
		return Fail(fs, 3, r);
	for (TInt pos = 0; pos < KWriteBytes; pos += 1024)
		{
		FillPat(pos, 1024, 0xA5);
		TPtr8 p(gRaw, 1024);	// 2-arg TPtr8 ctor sets MaxLength=1024, initial Length()=0 in this ABI!
		p.SetLength(1024);
		r = f.Write(p);
		if (r != KErrNone)
			{
			f.Close();
			return Fail(fs, 3, r);
			}
		}
	// Step 4: flush and size check, then close.
	r = f.Flush();
	TInt sz = 0;
	TInt sr = f.Size(sz);
	f.Close();
	if (r != KErrNone)
		return Fail(fs, 4, r);
	if (sr != KErrNone || sz != KWriteBytes)
		{
		RDebug::Printf("[cfat] size mismatch sr=%d sz=%d expected=%d", sr, sz, KWriteBytes);
		return Fail(fs, 4, sr != KErrNone ? sr : -sz);
		}
	}
	RDebug::Printf("[cfat] wrote+flushed 512KB OK");

	TInt freeWKB = 0;
	{
	TVolumeInfo vw;
	if (GetVol(fs, vw) == KErrNone) freeWKB = (TInt)(vw.iFree >> 10);
	}

	// Step 5: reopen and verify every byte in irregular chunks (cluster/sector-boundary crossings).
	{
	RFile f;
	r = f.Open(fs, KFile1, EFileRead | EFileShareAny);
	if (r != KErrNone)
		return Fail(fs, 5, r);
	const TInt kChunks[6] = {997, 4093, 513, 1024, 2047, 31};
	TInt ci = 0, pos = 0;
	while (pos < KWriteBytes)
		{
		TInt n = kChunks[ci++ % 6];
		if (pos + n > KWriteBytes) n = KWriteBytes - pos;
		TPtr8 p(gRaw, n);
		p.SetLength(n);
		r = f.Read(p);
		if (r != KErrNone || p.Length() != n)
			{
			f.Close();
			return Fail(fs, 5, r != KErrNone ? r : -p.Length());
			}
		TInt badOff = -1;
		if (VerifyPat(pos, n, 0xA5, badOff) != KErrNone)
			{
			f.Close();
			RDebug::Printf("[cfat] mismatch at offset %d", badOff);
			return Fail(fs, 5, -77);
			}
		pos += n;
		}
	f.Close();
	}
	RDebug::Printf("[cfat] full 512KB readback verified OK");

	// Step 6: random-access Seek + Read at non-aligned offsets.
	{
	RFile f;
	r = f.Open(fs, KFile1, EFileRead | EFileShareAny);
	if (r != KErrNone)
		return Fail(fs, 6, r);
	const TInt kSeeks[8] = {0, 1, 4095, 65535, 131072, 262144, 500000, 524032};
	for (TInt i = 0; i < 8; ++i)
		{
		TInt sp = kSeeks[i];
		r = f.Seek(ESeekStart, sp);
		if (r != KErrNone || sp != kSeeks[i])
			{
			f.Close();
			return Fail(fs, 6, r != KErrNone ? r : -i - 1);
			}
		TPtr8 p(gRaw, 256);
		p.SetLength(256);
		r = f.Read(p);
		TInt badOff = -1;
		if (r != KErrNone || p.Length() != 256 || VerifyPat(kSeeks[i], 256, 0xA5, badOff) != KErrNone)
			{
			f.Close();
			return Fail(fs, 6, r != KErrNone ? r : -70 - i);
			}
		}
	f.Close();
	}

	// Step 7: overwrite an interior range with a different pattern, verify both the new range and neighbours.
	{
	RFile f;
	r = f.Open(fs, KFile1, EFileWrite | EFileShareAny);
	if (r != KErrNone)
		return Fail(fs, 7, r);
	TInt sp = 102400;
	r = f.Seek(ESeekStart, sp);
	for (TInt off = 0; r == KErrNone && off < 8192; off += 1024)
		{
		FillPat(102400 + off, 1024, 0x5A);
		TPtr8 p(gRaw, 1024);
		p.SetLength(1024);
		r = f.Write(p);
		}
	if (r == KErrNone) r = f.Flush();
	f.Close();
	if (r != KErrNone)
		return Fail(fs, 7, r);

	r = f.Open(fs, KFile1, EFileRead | EFileShareAny);
	if (r != KErrNone)
		return Fail(fs, 7, r);
	sp = 102400;
	f.Seek(ESeekStart, sp);
	for (TInt off = 0; off < 8192; off += 512)
		{
		TPtr8 p(gRaw, 512);
		p.SetLength(512);
		r = f.Read(p);
		TInt badOff = -1;
		if (r != KErrNone || VerifyPat(102400 + off, 512, 0x5A, badOff) != KErrNone)
			{
			f.Close();
			return Fail(fs, 7, -71);
			}
		}
	// Neighbour check at 0..1024 (untouched by overwrite) and at 110592..111616 (right after overwrite).
	const TInt kChkOff[2] = {0, 110592};
	for (TInt c = 0; c < 2; ++c)
		{
		sp = kChkOff[c];
		f.Seek(ESeekStart, sp);
		TPtr8 p(gRaw, 1024);
		p.SetLength(1024);
		r = f.Read(p);
		TInt badOff = -1;
		if (r != KErrNone || VerifyPat(kChkOff[c], 1024, 0xA5, badOff) != KErrNone)
			{
			f.Close();
			return Fail(fs, 7, -72 - c);
			}
		}
	f.Close();
	}
	RDebug::Printf("[cfat] seek + overwrite boundary checks OK");

	// Step 8: rename long name -> long name; old name gone, new name has intact 524288 bytes.
	RDebug::Printf("[cfat] step8 rename begin");
	r = fs.Rename(KFile1, KFile2);
	if (r != KErrNone)
		return Fail(fs, 8, r);
	{
	RFile f;
	TInt oldR = f.Open(fs, KFile1, EFileRead);
	if (oldR == KErrNone) f.Close();
	if (oldR == KErrNone)
		return Fail(fs, 8, -81);
	r = f.Open(fs, KFile2, EFileRead | EFileShareAny);
	if (r != KErrNone)
		return Fail(fs, 8, r);
	TInt sz = 0;
	r = f.Size(sz);
	f.Close();
	if (r != KErrNone || sz != KWriteBytes)
		return Fail(fs, 8, r != KErrNone ? r : -82);
	}

	// Step 9: directory listing sees the file.
	RDebug::Printf("[cfat] step9 getdir begin");
	{
	CDir* dir = NULL;
	r = fs.GetDir(KDirPath, 0, ESortByName, dir);
	TInt cnt = (dir ? dir->Count() : -1);
	if (r == KErrNone && dir && cnt >= 1)
		{
		TInt entrySize = (*dir)[0].iSize;
		delete dir;
		if (entrySize != KWriteBytes)
			return Fail(fs, 9, entrySize);
		}
	else
		{
		if (dir) delete dir;
		return Fail(fs, 9, r != KErrNone ? r : -91);
		}
	}

	// Step 10: delete file and remove directories; verify file is gone.
	r = fs.Delete(KFile2);
	if (r != KErrNone)
		return Fail(fs, 10, r);
	{
	RFile f;
	TInt openR = f.Open(fs, KFile2, EFileRead);
	if (openR == KErrNone) f.Close();
	if (openR == KErrNone)
		return Fail(fs, 10, -101);
	}
	r = fs.RmDir(KDirPath);
	if (r != KErrNone)
		return Fail(fs, 10, r);
	r = fs.RmDir(KDirRoot);
	if (r != KErrNone)
		return Fail(fs, 10, r);

	TInt freeEndKB = 0;
	{
	TVolumeInfo ve;
	if (GetVol(fs, ve) == KErrNone) freeEndKB = (TInt)(ve.iFree >> 10);
	}
	RDebug::Printf("[cfat] stats volKB=%d free0KB=%d freeWKB=%d freeEndKB=%d", totalKB, free0KB, freeWKB, freeEndKB);
	RDebug::Printf("[cfat] PASS FAT C: mount 512KB R/W seek ow LFN rename del");
	fs.Close();
	delete cleanup;
	return KErrNone;
	}
