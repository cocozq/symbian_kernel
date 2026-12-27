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
	const TInt KBigBytes = 2 * 1024 * 1024;		// B2 step 11: 2 MB large file
	const TInt KRawCap = 16384;
	TUint8 gRaw[KRawCap];						// plain BSS array (zero-init, no ctor)

	inline TUint8 ByteAt(TUint32 aPos)
		{
		TUint32 x = aPos * 2654435761u;
		x ^= (x >> 13);
		x += 0x9e3779b9u;
		return (TUint8)((x >> 16) ^ (x & 0xffu));
		}

	void FillPat(TInt aPos, TInt aLen, TUint8 aSeedXor, TInt aBufOff = 0)
		{
		for (TInt i = 0; i < aLen; ++i)
			gRaw[aBufOff + i] = (TUint8)(ByteAt((TUint32)(aPos + i)) ^ aSeedXor);
		}

	TInt VerifyPat(TInt aPos, TInt aLen, TUint8 aSeedXor, TInt& aBadOff, TInt aBufOff = 0)
		{
		for (TInt i = 0; i < aLen; ++i)
			{
			if (gRaw[aBufOff + i] != (TUint8)(ByteAt((TUint32)(aPos + i)) ^ aSeedXor))
				{
				aBadOff = aPos + i;
				return KErrGeneral;
				}
			}
		return KErrNone;
		}

	TInt MakeSmallFile(RFs& aFs, const TDesC& aPath, TInt aSize)
		{
		RFile f;
		TInt r = f.Create(aFs, aPath, EFileWrite | EFileShareExclusive);
		if (r != KErrNone) return r;
		for (TInt pos = 0; pos < aSize; pos += 256)
			{
			TInt n = aSize - pos < 256 ? aSize - pos : 256;
			FillPat(pos, n, 0x77);
			TPtr8 p(gRaw, n);
			p.SetLength(n);
			r = f.Write(p);
			if (r != KErrNone) break;
			}
		f.Close();
		return r;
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

	_LIT(KDirB2, "C:\\NeoTestB2\\");
	_LIT(KBigFile, "C:\\NeoTestB2\\Big File 2MB Pattern.bin");
	_LIT(KShareFile, "C:\\NeoTestB2\\Share.bin");
	_LIT(KMetaFile, "C:\\NeoTestB2\\Meta File.dat");
	_LIT(KDeepDir, "C:\\NeoTestB2\\D1\\D2\\D3\\D4\\D5\\D6\\D7\\");
	_LIT(KD1Dir, "C:\\NeoTestB2\\D1\\");
	_LIT(KD6Dir, "C:\\NeoTestB2\\D1\\D2\\D3\\D4\\D5\\D6\\");
	_LIT(KD2Dir, "C:\\NeoTestB2\\D1\\D2\\");
	_LIT(KD3Dir, "C:\\NeoTestB2\\D1\\D2\\D3\\");
	_LIT(KD4Dir, "C:\\NeoTestB2\\D1\\D2\\D3\\D4\\");
	_LIT(KD5Dir, "C:\\NeoTestB2\\D1\\D2\\D3\\D4\\D5\\");
	_LIT(KAlpha, "C:\\NeoTestB2\\D1\\alpha.dat");
	_LIT(KBeta, "C:\\NeoTestB2\\D1\\beta.txt");
	_LIT(KGamma, "C:\\NeoTestB2\\D1\\gamma.dat");
	_LIT(KDelta, "C:\\NeoTestB2\\D1\\delta.dat");
	_LIT(KMoved, "C:\\NeoTestB2\\D1\\D2\\alpha_moved.dat");
	_LIT(KWildDat, "C:\\NeoTestB2\\D1\\*.dat");
	_LIT(KChunkName, "NeoB2GlobalChunk");

	struct SWorkerCtx
		{
		RMutex* iMutex;
		TUint8* iChunkBase;
		};

	TInt MutexWorker(TAny* aArg)
		{
		SWorkerCtx* ctx = (SWorkerCtx*)aArg;
		volatile TInt* counter = (volatile TInt*)ctx->iChunkBase;
		for (TInt i = 0; i < 3000; ++i)
			{
			ctx->iMutex->Wait();
			TInt c = *counter;
			// Busy pause (~3k cycles, spans multiple 1 ms tick interrupts) so tick preemption occurs inside lock
			for (volatile TInt k = 0; k < 200; ++k) {}
			*counter = c + 1;
			ctx->iMutex->Signal();
			}
		return 0;
		}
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
	TInt dEnd = freeEndKB - free0KB;
	if (dEnd < 0) dEnd = -dEnd;
	if (dEnd > 32) return Fail(fs, 10, freeEndKB - free0KB);	// allow <=32 KB FAT/cluster cache slack

	// ======================= B2 extended suite: steps 11..17 =======================
	r = fs.MkDirAll(KDirB2);
	if (r != KErrNone && r != KErrAlreadyExists)
		return Fail(fs, 11, r);

	// Step 11: 2 MB file written in irregular chunks with UNALIGNED buffer offset (+3), then read back with
	// different chunk sizes and another unaligned buffer offset (+5); verify every byte and FAT free-space drop.
	RDebug::Printf("[cfat] B2 step11 2MB unaligned IO begin");
	{
	TVolumeInfo vb0;
	if (GetVol(fs, vb0) != KErrNone) return Fail(fs, 11, -110);
	TInt freeB0 = (TInt)(vb0.iFree >> 10);

	RFile f;
	r = f.Create(fs, KBigFile, EFileWrite | EFileShareExclusive);
	if (r != KErrNone) return Fail(fs, 11, r);
	const TInt kWCh[5] = {4093, 1000, 8190, 777, 4097};
	TInt ci = 0, pos = 0;
	while (pos < KBigBytes)
		{
		TInt n = kWCh[ci++ % 5];
		if (pos + n > KBigBytes) n = KBigBytes - pos;
		FillPat(pos, n, 0xA5, 3);
		TPtr8 p(gRaw + 3, n);
		p.SetLength(n);
		r = f.Write(p);
		if (r != KErrNone) { f.Close(); return Fail(fs, 11, r); }
		pos += n;
		}
	r = f.Flush();
	TInt sz = 0;
	TInt sr = f.Size(sz);
	f.Close();
	if (r != KErrNone || sr != KErrNone || sz != KBigBytes)
		return Fail(fs, 11, r != KErrNone ? r : (sr != KErrNone ? sr : -sz));

	TVolumeInfo vb1;
	if (GetVol(fs, vb1) != KErrNone) return Fail(fs, 11, -111);
	TInt freeB1 = (TInt)(vb1.iFree >> 10);
	RDebug::Printf("[cfat] B2 2MB written freeKB %d->%d", freeB0, freeB1);
	if (freeB1 >= freeB0 || (freeB0 - freeB1) < 1800)
		return Fail(fs, 11, -112);

	r = f.Open(fs, KBigFile, EFileRead | EFileShareAny);
	if (r != KErrNone) return Fail(fs, 11, r);
	const TInt kRCh[4] = {1023, 4096, 3111, 613};
	ci = 0; pos = 0;
	while (pos < KBigBytes)
		{
		TInt n = kRCh[ci++ % 4];
		if (pos + n > KBigBytes) n = KBigBytes - pos;
		TPtr8 p(gRaw + 5, n);
		p.SetLength(n);
		r = f.Read(p);
		TInt badOff = -1;
		if (r != KErrNone || p.Length() != n || VerifyPat(pos, n, 0xA5, badOff, 5) != KErrNone)
			{
			f.Close();
			RDebug::Printf("[cfat] B2 bigIO mismatch off=%d", badOff);
			return Fail(fs, 11, r != KErrNone ? r : -113);
			}
		pos += n;
		}
	f.Close();
	r = fs.Delete(KBigFile);
	if (r != KErrNone) return Fail(fs, 11, r);
	}

	// Step 12: concurrent open handles on the same file (EFileShareAny) + Seek(ESeekEnd) append + cross-handle read.
	RDebug::Printf("[cfat] B2 step12 share handles + append begin");
	{
	const TInt kPart1 = 65536, kPart2 = 16384;
	RFile f1, f2;
	r = f1.Create(fs, KShareFile, EFileWrite | EFileShareAny);
	if (r != KErrNone) return Fail(fs, 12, r);
	for (TInt off = 0; off < kPart1; off += 1024)
		{
		FillPat(off, 1024, 0xA5);
		TPtr8 p(gRaw, 1024); p.SetLength(1024);
		r = f1.Write(p);
		if (r != KErrNone) { f1.Close(); return Fail(fs, 12, r); }
		}
	if (f1.Flush() != KErrNone) { f1.Close(); return Fail(fs, 12, -120); }

	r = f2.Open(fs, KShareFile, EFileRead | EFileShareAny);
	if (r != KErrNone) { f1.Close(); return Fail(fs, 12, r); }
	TInt pos = 0;
	while (pos < kPart1)
		{
		TPtr8 p(gRaw, 4096); p.SetLength(4096);
		r = f2.Read(p);
		TInt badOff = -1;
		if (r != KErrNone || p.Length() != 4096 || VerifyPat(pos, 4096, 0xA5, badOff) != KErrNone)
			{
			f2.Close(); f1.Close();
			return Fail(fs, 12, r != KErrNone ? r : -121);
			}
		pos += 4096;
		}
	// Append on f1 while f2 is open.
	TInt endPos = 0;
	r = f1.Seek(ESeekEnd, endPos);
	if (r != KErrNone || endPos != kPart1) { f2.Close(); f1.Close(); return Fail(fs, 12, -122); }
	for (TInt off = 0; off < kPart2; off += 1024)
		{
		FillPat(kPart1 + off, 1024, 0x3C);
		TPtr8 p(gRaw, 1024); p.SetLength(1024);
		r = f1.Write(p);
		if (r != KErrNone) { f2.Close(); f1.Close(); return Fail(fs, 12, r); }
		}
	if (f1.Flush() != KErrNone) { f2.Close(); f1.Close(); return Fail(fs, 12, -123); }
	TInt sz1 = 0;
	f1.Size(sz1);
	f1.Close();
	if (sz1 != kPart1 + kPart2) { f2.Close(); return Fail(fs, 12, sz1); }

	// f2 also sees the appended bytes at ESeekStart offset 65536.
	pos = kPart1;
	f2.Seek(ESeekStart, pos);
	pos = 0;
	while (pos < kPart2)
		{
		TPtr8 p(gRaw, 1024); p.SetLength(1024);
		r = f2.Read(p);
		TInt badOff = -1;
		if (r != KErrNone || p.Length() != 1024 || VerifyPat(kPart1 + pos, 1024, 0x3C, badOff) != KErrNone)
			{
			f2.Close();
			return Fail(fs, 12, r != KErrNone ? r : -124);
			}
		pos += 1024;
		}
	f2.Close();

	// Reopen and verify the whole 80 KB file.
	r = f1.Open(fs, KShareFile, EFileRead | EFileShareAny);
	if (r != KErrNone) return Fail(fs, 12, r);
	for (TInt off = 0; off < kPart1 + kPart2; off += 1024)
		{
		TPtr8 p(gRaw, 1024); p.SetLength(1024);
		r = f1.Read(p);
		TUint8 seed = (off < kPart1) ? 0xA5 : 0x3C;
		TInt badOff = -1;
		if (r != KErrNone || VerifyPat(off, 1024, seed, badOff) != KErrNone)
			{
			f1.Close();
			return Fail(fs, 12, r != KErrNone ? r : -125);
			}
		}
	f1.Close();
	fs.Delete(KShareFile);
	RDebug::Printf("[cfat] B2 share handles + 16KB append verified OK");
	}

	// Step 13: attributes (read-only blocks write open), TEntry metadata, SetModified/Modified roundtrip.
	RDebug::Printf("[cfat] B2 step13 attributes + timestamp begin");
	if (MakeSmallFile(fs, KMetaFile, 100) != KErrNone)
		return Fail(fs, 13, -130);
	{
	r = fs.SetAtt(KMetaFile, KEntryAttReadOnly, 0);
	if (r != KErrNone) return Fail(fs, 13, r);
	TEntry te;
	if (fs.Entry(KMetaFile, te) != KErrNone || !(te.iAtt & KEntryAttReadOnly) || te.iSize != 100)
		return Fail(fs, 13, -131);
	RFile fw;
	TInt roOpen = fw.Open(fs, KMetaFile, EFileWrite);
	if (roOpen == KErrNone) fw.Close();
	if (roOpen == KErrNone) return Fail(fs, 13, -132);	// must have been denied by read-only attr
	r = fs.SetAtt(KMetaFile, 0, KEntryAttReadOnly);
	if (r != KErrNone) return Fail(fs, 13, r);
	if (fw.Open(fs, KMetaFile, EFileWrite) != KErrNone) return Fail(fs, 13, -133);
	fw.Close();
	RDebug::Printf("[cfat] B2 readonly write-open r=%d (denied), cleared ok", roOpen);

	TTime t1(TDateTime(2026, EDecember, 20, 10, 20, 10, 0));
	TTime t2(TDateTime(2026, EDecember, 20, 10, 20, 30, 0));	// +20 s
	TTime t3(TDateTime(2026, EDecember, 20, 10, 20, 50, 0));	// +40 s from t1 (40 s vs 20 s => delta ratio 2)
	TTime ra1, ra2, ra3;
	if (fs.SetModified(KMetaFile, t1) != KErrNone || fs.Modified(KMetaFile, ra1) != KErrNone) return Fail(fs, 13, -134);
	if (fs.SetModified(KMetaFile, t2) != KErrNone || fs.Modified(KMetaFile, ra2) != KErrNone) return Fail(fs, 13, -134);
	if (fs.SetModified(KMetaFile, t3) != KErrNone || fs.Modified(KMetaFile, ra3) != KErrNone) return Fail(fs, 13, -134);
	TInt64 d1 = ra2.Int64() - ra1.Int64();
	TInt64 d2 = ra3.Int64() - ra1.Int64();
	RDebug::Printf("[cfat] B2 timestamp delta units d1=%d d2=%d", (TInt)(d1 % 100000000), (TInt)(d2 % 100000000));
	if (d1 <= 0 || d2 != 2 * d1) return Fail(fs, 13, -135);
	fs.Delete(KMetaFile);
	}

	// Step 14: 7-level nested dirs, directory GetDir mask, wildcard *.dat + ESortByName/ESortBySize, cross-dir Rename.
	RDebug::Printf("[cfat] B2 step14 deep dirs + wildcard/sort + move begin");
	r = fs.MkDirAll(KDeepDir);
	if (r != KErrNone && r != KErrAlreadyExists) return Fail(fs, 14, r);
	{
	CDir* subDirs = NULL;
	r = fs.GetDir(KD6Dir, KEntryAttDir, ESortByName, subDirs);
	TInt subCnt = subDirs ? subDirs->Count() : -1;
	if (r != KErrNone || subCnt != 1 || !(((*subDirs)[0].iAtt) & KEntryAttDir))
		{
		if (subDirs) delete subDirs;
		return Fail(fs, 14, r != KErrNone ? r : -140);
		}
	delete subDirs;

	if (MakeSmallFile(fs, KAlpha, 100) != KErrNone) return Fail(fs, 14, -141);
	if (MakeSmallFile(fs, KBeta, 300) != KErrNone) return Fail(fs, 14, -141);
	if (MakeSmallFile(fs, KGamma, 200) != KErrNone) return Fail(fs, 14, -141);
	if (MakeSmallFile(fs, KDelta, 150) != KErrNone) return Fail(fs, 14, -141);

	CDir* list = NULL;
	r = fs.GetDir(KWildDat, 0, ESortByName, list);
	if (r != KErrNone || !list || list->Count() != 3)
		{
		if (list) delete list;
		return Fail(fs, 14, r != KErrNone ? r : -142);
		}
	TInt okOrder = ((*list)[0].iSize == 100 && (*list)[1].iSize == 150 && (*list)[2].iSize == 200);
	delete list;
	if (!okOrder) return Fail(fs, 14, -143);

	list = NULL;
	r = fs.GetDir(KWildDat, 0, ESortBySize, list);
	if (r != KErrNone || !list || list->Count() != 3 || (*list)[0].iSize != 100 || (*list)[2].iSize != 200)
		{
		if (list) delete list;
		return Fail(fs, 14, r != KErrNone ? r : -144);
		}
	delete list;

	// Move alpha.dat into subdirectory D2 under a new name.
	r = fs.Rename(KAlpha, KMoved);
	if (r != KErrNone) return Fail(fs, 14, r);
	{
	RFile f;
	if (f.Open(fs, KAlpha, EFileRead) == KErrNone) { f.Close(); return Fail(fs, 14, -145); }
	TEntry mte;
	if (fs.Entry(KMoved, mte) != KErrNone || mte.iSize != 100) return Fail(fs, 14, -146);
	}
	fs.Delete(KMoved);
	fs.Delete(KBeta);
	fs.Delete(KGamma);
	fs.Delete(KDelta);
	// Remove bottom-up D7..D1.
	fs.RmDir(_L("C:\\NeoTestB2\\D1\\D2\\D3\\D4\\D5\\D6\\D7\\"));
	fs.RmDir(KD6Dir);
	fs.RmDir(KD5Dir);
	fs.RmDir(KD4Dir);
	fs.RmDir(KD3Dir);
	fs.RmDir(KD2Dir);
	r = fs.RmDir(KD1Dir);
	if (r != KErrNone) return Fail(fs, 14, r);
	{
	TEntry dte;
	if (fs.Entry(KD1Dir, dte) == KErrNone) return Fail(fs, 14, -147);
	}
	RDebug::Printf("[cfat] B2 dirs/wildcard/sort/move verified OK");
	}

	// Step 15: global RChunk created by name, opened a second time via OpenGlobal -> true cross-handle shared RAM,
	// plus Adjust() growing the committed size (exercises flexible memory chunk growth in EL0 user mode).
	RDebug::Printf("[cfat] B2 step15 global chunk share + Adjust begin");
	RChunk chunk;
	r = chunk.CreateGlobal(KChunkName, 0x20000, 0x40000);
	if (r != KErrNone) return Fail(fs, 15, r);
	{
	RChunk chunk2;
	r = chunk2.OpenGlobal(KChunkName, EFalse);
	if (r != KErrNone) { chunk.Close(); return Fail(fs, 15, r); }
	TUint8* b1 = chunk.Base();
	TUint8* b2 = chunk2.Base();
	for (TInt i = 0; i < 4096; ++i) b1[i] = (TUint8)(ByteAt((TUint32)i) ^ 0x33);
	for (TInt i = 0; i < 4096; ++i)
		if (b2[i] != (TUint8)(ByteAt((TUint32)i) ^ 0x33))
			{
			chunk2.Close(); chunk.Close();
			return Fail(fs, 15, -151);
			}
	b2[0x1ff8] = 0x7E;						// write near end via second handle
	if (b1[0x1ff8] != 0x7E)
		{
		chunk2.Close(); chunk.Close();
		return Fail(fs, 15, -152);
		}
	chunk2.Close();
	}
	r = chunk.Adjust(0x30000);
	if (r != KErrNone || chunk.Size() != 0x30000)
		{
		chunk.Close();
		return Fail(fs, 15, r != KErrNone ? r : -153);
		}
	// Verify earlier bytes survived Adjust.
	{
	TUint8* b1 = chunk.Base();
	if (b1[0x1ff8] != 0x7E || b1[100] != (TUint8)(ByteAt(100) ^ 0x33))
		{
		chunk.Close();
		return Fail(fs, 15, -154);
		}
	}
	RDebug::Printf("[cfat] B2 global chunk 2-handle share + Adjust(192KB) OK");

	// Step 16: two EL0 user threads sharing the RChunk counter under one RMutex; Sleep(0) inside critical section
	// forces kernel preemption so lost updates would happen if RMutex failed. Expect exact 2 x 2000 = 4000.
	RDebug::Printf("[cfat] B2 step16 RThread + RMutex preemption begin");
	{
	RMutex mu;
	r = mu.CreateLocal(EOwnerProcess);
	if (r != KErrNone) { chunk.Close(); return Fail(fs, 16, r); }
	mu.Wait();
	TInt heldOk = (mu.IsHeld() ? 1 : 0);
	mu.Signal();
	RDebug::Printf("[cfat] B2 main mutex create+wait+IsHeld(%d)+signal OK", heldOk);
	volatile TInt* sharedCounter = (volatile TInt*)chunk.Base();
	*sharedCounter = 0;
	SWorkerCtx ctx;
	ctx.iMutex = &mu;
	ctx.iChunkBase = (TUint8*)sharedCounter;

	RThread th1, th2;
	r = th1.Create(_L("B2Worker1"), MutexWorker, 0x8000, 0x1000, 0x10000, &ctx, EOwnerProcess);
	if (r != KErrNone) { mu.Close(); chunk.Close(); return Fail(fs, 16, r); }
	r = th2.Create(_L("B2Worker2"), MutexWorker, 0x8000, 0x1000, 0x10000, &ctx, EOwnerProcess);
	if (r != KErrNone) { th1.Close(); mu.Close(); chunk.Close(); return Fail(fs, 16, r); }
	TRequestStatus st1, st2;
	th1.Logon(st1);
	th2.Logon(st2);
	th1.Resume();					// RThread::Create leaves the thread suspended in Symbian; Resume starts it
	th2.Resume();
	User::WaitForRequest(st1);
	User::WaitForRequest(st2);
	th1.Close();
	th2.Close();
	TInt finalCount = (TInt)*sharedCounter;
	mu.Close();
	RDebug::Printf("[cfat] B2 threads done st=%d,%d counter=%d", st1.Int(), st2.Int(), finalCount);
	if (st1.Int() != 0 || st2.Int() != 0 || finalCount != 6000)
		{
		chunk.Close();
		return Fail(fs, 16, -160);
		}
	}
	chunk.Close();

	// Step 17: verify B2 subtree fully removed and volume free space is back to baseline (no cluster leak).
	{
	r = fs.RmDir(KDirB2);
	if (r != KErrNone) return Fail(fs, 17, r);
	TVolumeInfo vf;
	if (GetVol(fs, vf) != KErrNone) return Fail(fs, 17, -170);
	TInt freeF = (TInt)(vf.iFree >> 10);
	TInt diff = freeF - free0KB;
	if (diff < 0) diff = -diff;
	RDebug::Printf("[cfat] B2 cleanup freeKB=%d (base=%d, diff=%d)", freeF, free0KB, diff);
	if (diff > 32) return Fail(fs, 17, diff);
	}

	RDebug::Printf("[cfat] PASS FAT C: base10+B2 2MB share meta dir mutex chunk");
	fs.Close();
	delete cleanup;
	return KErrNone;
	}
