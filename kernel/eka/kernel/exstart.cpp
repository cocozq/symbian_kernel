// Copyright (c) 1996-2009 Nokia Corporation and/or its subsidiary(-ies).
// All rights reserved.
// This component and the accompanying materials are made available
// under the terms of the License "Eclipse Public License v1.0"
// which accompanies this distribution, and is available
// at the URL "http://www.eclipse.org/legal/epl-v10.html".
//
// Initial Contributors:
// Nokia Corporation - initial contribution.
//
// Contributors:
//
// Description:
// e32\kernel\exstart.cpp
// 
//

#include "plat_priv.h"
#include <e32uid.h>

enum TStartFault
	{
	EIniCreateSecondary1=0,
	EIniCreateSecondary2=1,
	EIniCreateSecondary3=2,
	};

void Fault(TStartFault aFault)
	{
	Kern::Fault("EXSTART",aFault);
	}

void StartSecondary(TAny*);
GLDEF_D TDfc StartSecondaryDfc(&StartSecondary, NULL, Kern::SvMsgQue(), 0);

#ifdef __EPOC32__

_LIT(KSecondaryFullPathName,"z:\\sys\\bin\\efile.exe");

TInt SecondaryInfo(TProcessCreateInfo& aInfo)
//
// Provide loader information for the secondary process from the ROM
//
	{
    TRomEntry *pE=(TRomEntry*)Epoc::RomHeader().iSecondaryFile;
	TRomImageHeader& secondary=*(TRomImageHeader*)pE->iAddressLin;
	Epoc::RomProcessInfo(aInfo, secondary);
	aInfo.iFileName=KSecondaryFullPathName;
	aInfo.iRootNameOffset=11;
	aInfo.iRootNameLength=9;
	aInfo.iExtOffset=16;
	return KErrNone;
	}

#else

#include <property.h>
#include <emulator.h>

_LIT(KSecondaryFullPathName,"EFile.exe");

TInt SecondaryInfo(TProcessCreateInfo& aInfo)
//
// Provide loader information for the secondary process
// We know this is efile.exe, so interrogate this image file
//
	{
	memclr(&aInfo.iUids, sizeof(TProcessCreateInfo)-sizeof(aInfo.iFileName));
	aInfo.iFileName=KSecondaryFullPathName;
	aInfo.iRootNameOffset=0;
	aInfo.iRootNameLength=9;
	aInfo.iExtOffset=5;

	//TFileName name;
	TUint16 wName[KMaxFileName];
	TUint16 wFileName[KMaxFileName];
	TUint8* ptr8=(TUint8*)aInfo.iFileName.Ptr();
	for(int i=0;i<aInfo.iFileName.Length();i++)
		wFileName[i] = (TUint16)*ptr8++;
	TPtrC ptrFile((TUint8*)wFileName,aInfo.iFileName.Length()<<1);
	TPtr ptrName((TUint8*)wName,KMaxFileName<<1);
	Property::MapFilename(ptrName, ptrFile);

	//Property::MapFilename(name, aInfo.iFileName);
	wName[ptrName.Length()>>1] = '\0';
	Emulator::RImageFile pefile;
	
	TInt r = pefile.Open((LPCTSTR)wName);
	if (r == KErrNone)
		{
		pefile.GetInfo(aInfo);
		pefile.Close();
		}
	return r;
	}

#endif

void StartSecondary(TAny*)
	{
//
// First we need to setup the creation info for the secondary process.
//
	__KTRACE_OPT(KBOOT,Kern::Printf("Starting secondary"));

	TProcessCreateInfo info;
	Kern::Printf("[exstart] SecondaryInfo begin");
	TInt r = SecondaryInfo(info);
	Kern::Printf("[exstart] SecondaryInfo r=%d ep=%08x run=%08x attr=%x", r, info.iEntryPtVeneer, info.iCodeRunAddress, info.iAttr);
	__ASSERT_ALWAYS(r==KErrNone,Fault(EIniCreateSecondary2));

	DProcess* pP=NULL;
	HBuf* cmd=NULL;
	r=Kern::ProcessCreate(pP, info, cmd, NULL);
	Kern::Printf("[exstart] ProcessCreate r=%d pP=%x", r, (TUint32)pP);
	__ASSERT_ALWAYS(r==KErrNone,Fault(EIniCreateSecondary3));

	TInt rLoaded = pP->Loaded(info);
	Kern::Printf("[exstart] Loaded r=%d veneer=%08x", rLoaded, (TUint32)pP->iCodeSeg->iEntryPtVeneer);

	pP->iFlags = KProcessFlagSystemPermanent|KProcessFlagSystemCritical;
	pP->FirstThread()->iFlags |= KThreadFlagSystemPermanent;

	// Start the secondary
	Kern::Printf("[exstart] Resume begin");
	NKern::LockSystem();
	pP->Resume();
	NKern::UnlockSystem();
	Kern::Printf("[exstart] Resume done");
	}

DECLARE_STANDARD_EXTENSION()
	{
	__KTRACE_OPT(KBOOT,Kern::Printf("Launching secondary"));
	StartSecondaryDfc.Enque();
	return KErrNone;
	}

