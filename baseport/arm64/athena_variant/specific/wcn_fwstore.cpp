// SPDX-License-Identifier: Apache-2.0
// wcn_fwstore.cpp -- bounded, read-only exFAT reader for KEY2 microSD /fw firmware files.
// This driver only calls the external-card AthenaSd_ReadSectors API; it has no block-write path.

#include <kernel/kern_priv.h>
#include "board.h"

TBool AthenaSd_IsReady();
TUint64 AthenaSd_Sectors();
TInt AthenaSd_ReadSectors(TUint32 aLba, TUint32 aCount, TUint8* aBuf);

namespace
	{
	enum { KSectorBytes = 512, KMaxFiles = 128, KNameBytes = 65, KMaxReadSectors = 32 };
	enum { KDirEnd = 1 };

	struct TFileRec
		{
		char iName[KNameBytes];
		TUint32 iFirstCluster;
		TUint64 iSize;
		TUint8 iFlags;
		};

	struct TDirIter
		{
		TUint32 iCluster;
		TUint32 iSlot;
		TUint32 iSlotsPerCluster;
		TUint32 iSeenClusters;
		TBool iEnded;
		};

	struct TDirEntry
		{
		TUint16 iAttributes;
		TUint8 iFlags;
		TUint32 iFirstCluster;
		TUint64 iSize;
		char iName[KNameBytes];
		};

	TUint32 gPartLba = 0;
	TUint32 gVolumeSectors = 0;
	TUint32 gFatOffset = 0;
	TUint32 gFatLength = 0;
	TUint32 gHeapOffset = 0;
	TUint32 gClusterCount = 0;
	TUint32 gRootCluster = 0;
	TUint32 gSectorsPerCluster = 0;
	TFileRec gFiles[KMaxFiles];
	TUint32 gFileCount = 0;
	TBool gMounted = EFalse;
	TUint8 gMbr[KSectorBytes] __attribute__((aligned(512)));
	TUint8 gBpb[KSectorBytes] __attribute__((aligned(512)));
	TUint8 gFatSector[KSectorBytes] __attribute__((aligned(512)));
	TUint8 gDirSector[KSectorBytes] __attribute__((aligned(512)));
	TUint8 gReadBuffer[KMaxReadSectors * KSectorBytes] __attribute__((aligned(512)));
	TUint32 gDirCachedLba = 0xffffffffu;
	TBool gDirCacheValid = EFalse;

	TUint16 Le16(const TUint8* aP)
		{
		return (TUint16)((TUint16)aP[0] | ((TUint16)aP[1] << 8));
		}

	TUint32 Le32(const TUint8* aP)
		{
		return (TUint32)aP[0] | ((TUint32)aP[1] << 8) | ((TUint32)aP[2] << 16) | ((TUint32)aP[3] << 24);
		}

	TUint64 Le64(const TUint8* aP)
		{
		return (TUint64)Le32(aP) | ((TUint64)Le32(aP + 4) << 32);
		}

	TBool EqualBytes(const TUint8* aA, const TUint8* aB, TUint32 aLen)
		{
		for (TUint32 i = 0; i < aLen; ++i)
			if (aA[i] != aB[i])
				return EFalse;
		return ETrue;
		}

	TInt ReadSector(TUint32 aLba, TUint8* aBuf)
		{
		return AthenaSd_ReadSectors(aLba, 1, aBuf);
		}

	TBool ClusterValid(TUint32 aCluster)
		{
		return aCluster >= 2 && aCluster <= gClusterCount + 1;
		}

	TInt ClusterFirstSector(TUint32 aCluster, TUint32& aLba)
		{
		if (!ClusterValid(aCluster))
			return KErrCorrupt;
		TUint64 rel = (TUint64)gHeapOffset + (TUint64)(aCluster - 2) * gSectorsPerCluster;
		TUint64 abs = (TUint64)gPartLba + rel;
		if (rel + gSectorsPerCluster > gVolumeSectors || abs >= 0x100000000ull)
			return KErrCorrupt;
		aLba = (TUint32)abs;
		return KErrNone;
		}

	TInt FatNext(TUint32 aCluster, TUint32& aNext)
		{
		if (!ClusterValid(aCluster))
			return KErrCorrupt;
		TUint64 byteOff = (TUint64)aCluster * 4;
		TUint64 fatSector = byteOff / KSectorBytes;
		TUint32 inSector = (TUint32)(byteOff % KSectorBytes);
		if ((fatSector + 1) * KSectorBytes > (TUint64)gFatLength * KSectorBytes)
			return KErrCorrupt;
		TUint64 abs = (TUint64)gPartLba + gFatOffset + fatSector;
		if (abs >= (TUint64)gPartLba + gVolumeSectors || abs >= 0x100000000ull)
			return KErrCorrupt;
		TInt r = ReadSector((TUint32)abs, gFatSector);
		if (r != KErrNone)
			return r;
		aNext = Le32(gFatSector + inSector);
		if (aNext >= 0xfffffff8u)
			return KDirEnd;
		if (aNext == 0 || aNext == 1 || aNext == 0xfffffff7u || !ClusterValid(aNext))
			return KErrCorrupt;
		return KErrNone;
		}

	void DirInit(TDirIter& aIt, TUint32 aFirstCluster)
		{
		aIt.iCluster = aFirstCluster;
		aIt.iSlot = 0;
		aIt.iSlotsPerCluster = gSectorsPerCluster * (KSectorBytes / 32);
		aIt.iSeenClusters = 0;
		aIt.iEnded = EFalse;
		}

	TInt DirNextSlot(TDirIter& aIt, TUint8 aOut[32])
		{
		if (aIt.iEnded || !aIt.iCluster)
			return KDirEnd;
		if (!ClusterValid(aIt.iCluster) || aIt.iSlot >= aIt.iSlotsPerCluster)
			return KErrCorrupt;
		TUint32 first = 0;
		TInt r = ClusterFirstSector(aIt.iCluster, first);
		if (r != KErrNone)
			return r;
		TUint32 byteInCluster = aIt.iSlot * 32;
		TUint32 sectorLba = first + byteInCluster / KSectorBytes;
		if (!gDirCacheValid || gDirCachedLba != sectorLba)
			{
			r = ReadSector(sectorLba, gDirSector);
			if (r != KErrNone)
				return r;
			gDirCachedLba = sectorLba;
			gDirCacheValid = ETrue;
			}
		memcpy(aOut, gDirSector + (byteInCluster % KSectorBytes), 32);

		++aIt.iSlot;
		if (aIt.iSlot == aIt.iSlotsPerCluster)
			{
			TUint32 next = 0;
			r = FatNext(aIt.iCluster, next);
			if (r == KDirEnd)
				{
				aIt.iCluster = 0;
				aIt.iEnded = ETrue;
				}
			else if (r != KErrNone)
				return r;
			else
				{
				aIt.iCluster = next;
				aIt.iSlot = 0;
				if (++aIt.iSeenClusters > gClusterCount)
					return KErrCorrupt;
				}
			}
		return KErrNone;
		}

	TBool EqualAsciiNoCase(const char* aA, const char* aB)
		{
		while (*aA && *aB)
			{
			char a = *aA++, b = *aB++;
			if (a >= 'A' && a <= 'Z') a = (char)(a + ('a' - 'A'));
			if (b >= 'A' && b <= 'Z') b = (char)(b + ('a' - 'A'));
			if (a != b) return EFalse;
			}
		return *aA == 0 && *aB == 0;
		}

	TInt DirNextEntry(TDirIter& aIt, TDirEntry& aOut)
		{
		TUint8 primary[32];
		TInt r = DirNextSlot(aIt, primary);
		if (r != KErrNone)
			return r;
		if (primary[0] == 0)
			return KDirEnd;
		if (primary[0] != 0x85)
			return KErrNotFound; // caller skips a non-file-primary slot

		TUint32 secondaryCount = primary[1];
		if (secondaryCount > 32)
			return KErrCorrupt;
		memset(&aOut, 0, sizeof(aOut));
		aOut.iAttributes = Le16(primary + 4);
		TUint8 streamFlags = 0;
		TUint32 nameLen = 0;
		TUint32 namePos = 0;
		for (TUint32 i = 0; i < secondaryCount; ++i)
			{
			TUint8 sec[32];
			r = DirNextSlot(aIt, sec);
			if (r != KErrNone)
				return KErrCorrupt;
			if (sec[0] == 0xc0)
				{
				streamFlags = sec[1];
				nameLen = sec[3];
				aOut.iFirstCluster = Le32(sec + 20);
				aOut.iSize = Le64(sec + 24);
				}
			else if (sec[0] == 0xc1)
				{
				for (TUint32 n = 0; n < 15 && namePos < nameLen && namePos < KNameBytes - 1; ++n)
					{
					TUint16 ch = Le16(sec + 2 + n * 2);
					if (ch > 0x7f)
						{
						aOut.iName[0] = 0;
						namePos = KNameBytes;
						break;
						}
					aOut.iName[namePos++] = (char)ch;
					}
				}
			}
		aOut.iFlags = streamFlags;
		if (namePos < KNameBytes)
			aOut.iName[namePos] = 0;
		if (!nameLen || nameLen >= KNameBytes || !aOut.iName[0] || !ClusterValid(aOut.iFirstCluster))
			return KErrNotFound;
		return KErrNone;
		}

	TInt FindDirectory(TUint32 aFirstCluster, const char* aName, TUint32& aCluster)
		{
		TDirIter it;
		DirInit(it, aFirstCluster);
		for (TUint32 i = 0; i < 100000; ++i)
			{
			TDirEntry e;
			TInt r = DirNextEntry(it, e);
			if (r == KDirEnd)
				break;
			if (r == KErrNotFound)
				continue;
			if (r != KErrNone)
				return r;
			if ((e.iAttributes & 0x10) && EqualAsciiNoCase(e.iName, aName))
				{
				aCluster = e.iFirstCluster;
				return KErrNone;
				}
			}
		return KErrNotFound;
		}

	TBool SafeBaseName(const char* aName)
		{
		TInt n = 0;
		if (!aName || !*aName)
			return EFalse;
		for (; aName[n]; ++n)
			{
			char c = aName[n];
			if (n >= KNameBytes - 1 || !((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
				(c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.') ||
				(c == '.' && aName[n + 1] == '.'))
				return EFalse;
			}
		if (n == 0 || (n == 1 && aName[0] == '.') || (n == 2 && aName[0] == '.' && aName[1] == '.'))
			return EFalse;
		return ETrue;
		}

	TInt FindClusterAt(TUint32 aFirst, TUint64 aIndex, TUint8 aFlags, TUint32& aCluster)
		{
		TUint32 c = aFirst;
		if (aFlags & 0x02)
			{
			TUint64 sequential = (TUint64)c + aIndex;
			if (sequential > 0xffffffffull || !ClusterValid((TUint32)sequential))
				return KErrCorrupt;
			aCluster = (TUint32)sequential;
			return KErrNone;
			}
		if (!ClusterValid(c))
			return KErrCorrupt;
		for (TUint64 i = 0; i < aIndex; ++i)
			{
			TUint32 next = 0;
			TInt r = FatNext(c, next);
			if (r != KErrNone)
				return KErrCorrupt;
			c = next;
			}
		aCluster = c;
		return KErrNone;
		}

	TInt MountBody()
		{
		if (!AthenaSd_IsReady())
			return KErrNotReady;
		TUint64 cardSectors = AthenaSd_Sectors();
		if (!cardSectors || cardSectors > 0xffffffffull)
			return KErrNotSupported;
		TInt r = ReadSector(0, gMbr);
		if (r != KErrNone)
			return r;
		if (Le16(gMbr + 510) != 0xaa55)
			return KErrCorrupt;
		const TUint8* p1 = gMbr + 446;
		TUint32 partLba = Le32(p1 + 8);
		TUint32 partSectors = Le32(p1 + 12);
		if (p1[4] != 0x07 || !partLba || !partSectors || (TUint64)partLba + partSectors > cardSectors)
			return KErrNotSupported;
		r = ReadSector(partLba, gBpb);
		if (r != KErrNone)
			return r;
		static const char kExfat[8] = { 'E', 'X', 'F', 'A', 'T', ' ', ' ', ' ' };
		if (!EqualBytes(gBpb + 3, (const TUint8*)kExfat, sizeof(kExfat)) || gBpb[0x6c] != 9 || gBpb[0x6d] > 16)
			return KErrCorrupt;
		TUint32 sectorsPerCluster = 1u << gBpb[0x6d];
		TUint64 volumeSectors64 = Le64(gBpb + 0x48);
		TUint32 fatOffset = Le32(gBpb + 0x50);
		TUint32 fatLength = Le32(gBpb + 0x54);
		TUint32 heapOffset = Le32(gBpb + 0x58);
		TUint32 clusterCount = Le32(gBpb + 0x5c);
		TUint32 rootCluster = Le32(gBpb + 0x60);
		if (!volumeSectors64 || volumeSectors64 > partSectors || volumeSectors64 > 0xffffffffull ||
			!fatOffset || !fatLength || !clusterCount || clusterCount >= 0xfffffffdu || heapOffset <= fatOffset ||
			(TUint64)fatOffset + fatLength > heapOffset ||
			(TUint64)heapOffset + (TUint64)clusterCount * sectorsPerCluster > volumeSectors64 ||
			(TUint64)clusterCount * 4 > (TUint64)fatLength * KSectorBytes ||
			rootCluster < 2 || rootCluster > clusterCount + 1)
			return KErrCorrupt;

		gPartLba = partLba;
		gVolumeSectors = (TUint32)volumeSectors64;
		gFatOffset = fatOffset;
		gFatLength = fatLength;
		gHeapOffset = heapOffset;
		gClusterCount = clusterCount;
		gRootCluster = rootCluster;
		gSectorsPerCluster = sectorsPerCluster;
		gDirCacheValid = EFalse;

		TUint32 fwCluster = 0;
		r = FindDirectory(gRootCluster, "fw", fwCluster);
		if (r != KErrNone)
			return r;
		TDirIter it;
		DirInit(it, fwCluster);
		gFileCount = 0;
		for (TUint32 i = 0; i < 100000; ++i)
			{
			TDirEntry e;
			r = DirNextEntry(it, e);
			if (r == KDirEnd)
				break;
			if (r == KErrNotFound)
				continue;
			if (r != KErrNone)
				return r;
			if (e.iAttributes & 0x10)
				continue;
			if (gFileCount >= KMaxFiles)
				return KErrOverflow;
			TFileRec& f = gFiles[gFileCount++];
			memcpy(f.iName, e.iName, KNameBytes);
			f.iFirstCluster = e.iFirstCluster;
			f.iSize = e.iSize;
			f.iFlags = e.iFlags;
			}
		if (!gFileCount)
			return KErrNotFound;
		gMounted = ETrue;
		Kern::Printf("[wcn] fwstore mounted part=%u fat=%u heap=%u spc=%u files=%u",
			partLba, fatOffset, heapOffset, sectorsPerCluster, gFileCount);
		return KErrNone;
		}
	}

TInt WcnFw_Mount()
	{
	if (gMounted)
		return KErrNone;
	TInt r = MountBody();
	if (r != KErrNone)
		{
		gMounted = EFalse;
		gFileCount = 0;
		Kern::Printf("[wcn] fwstore mount failed: %d", r);
		}
	return r;
	}

TInt WcnFw_Find(const char* aName, TUint64& aSize)
	{
	TInt r = WcnFw_Mount();
	if (r != KErrNone)
		return r;
	if (!SafeBaseName(aName))
		return KErrArgument;
	for (TUint32 i = 0; i < gFileCount; ++i)
		if (EqualAsciiNoCase(gFiles[i].iName, aName))
			{
			aSize = gFiles[i].iSize;
			return (TInt)i;
			}
	return KErrNotFound;
	}

TInt WcnFw_ReadAt(TUint32 aIdx, TUint64 aOffset, TUint32 aLen, TUint8* aBuf)
	{
	TInt r = WcnFw_Mount();
	if (r != KErrNone)
		return r;
	if (aIdx >= gFileCount || (!aBuf && aLen))
		return KErrArgument;
	if (!aLen)
		return KErrNone;
	TFileRec& f = gFiles[aIdx];
	if (aOffset > f.iSize || (TUint64)aLen > f.iSize - aOffset)
		return KErrArgument;
	if ((TUint64)(TUint32)aBuf + aLen > 0x100000000ull)
		return KErrArgument;

	TUint64 clusterBytes = (TUint64)gSectorsPerCluster * KSectorBytes;
	TUint64 clusterIndex = aOffset / clusterBytes;
	TUint32 cluster = 0;
	r = FindClusterAt(f.iFirstCluster, clusterIndex, f.iFlags, cluster);
	if (r != KErrNone)
		return r;
	TUint64 inCluster = aOffset % clusterBytes;
	TUint32 done = 0;
	while (done < aLen)
		{
		TUint64 remainInCluster = clusterBytes - inCluster;
		TUint32 clusterChunk = (TUint64)(aLen - done) < remainInCluster ? (aLen - done) : (TUint32)remainInCluster;
		TUint32 clusterDone = 0;
		TUint32 firstSector = 0;
		r = ClusterFirstSector(cluster, firstSector);
		if (r != KErrNone)
			return r;
		while (clusterDone < clusterChunk)
			{
			TUint64 curOff = inCluster + clusterDone;
			TUint32 sectorByte = (TUint32)(curOff % KSectorBytes);
			TUint32 maxBytes = KMaxReadSectors * KSectorBytes - sectorByte;
			TUint32 nBytes = clusterChunk - clusterDone;
			if (nBytes > maxBytes) nBytes = maxBytes;
			TUint32 nSectors = (sectorByte + nBytes + KSectorBytes - 1) / KSectorBytes;
			TUint32 lba = firstSector + (TUint32)(curOff / KSectorBytes);
			r = AthenaSd_ReadSectors(lba, nSectors, gReadBuffer);
			if (r != KErrNone)
				return r;
			memcpy(aBuf + done + clusterDone, gReadBuffer + sectorByte, nBytes);
			clusterDone += nBytes;
			}
		done += clusterChunk;
		inCluster = 0;
		if (done < aLen)
			{
			if (f.iFlags & 0x02)
				{
				if (!ClusterValid(cluster + 1))
					return KErrCorrupt;
				++cluster;
				}
			else
				{
				TUint32 next = 0;
				r = FatNext(cluster, next);
				if (r != KErrNone)
					return KErrCorrupt;
				cluster = next;
				}
			}
		}
	return KErrNone;
	}
