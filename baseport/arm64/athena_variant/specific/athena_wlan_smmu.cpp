// SPDX-License-Identifier: Apache-2.0
//
// athena_wlan_smmu.cpp -- KEY2 (athena) WLAN ANOC2 SMMUv2 at 0x016c0000 (DTB arm,smmu-anoc2@16c0000,
// compatible "qcom,smmu-v2", reg <0x016c0000 0x40000>, phandle 0xef, qcom,skip-init). The icnss node's
// iommus are <0xef 0x1a00, 0xef 0x1a01> (verified from fdt-0-221ca00.dtb).
//
// Address map and context-bank configuration cross-checked against KEY2's own kernel source
// (reference/bb-kernel-sdm660 branch ACW142, drivers/iommu/arm-smmu.c and drivers/soc/qcom/icnss.c):
//  - GR0 = base, GR1 = base + (1<<pgshift), SMR(n) = GR0+0x800+4n, S2CR(n) = GR0+0xc00+4n; n < IDR0[7:0]
//    (BB uses num_mapping_groups = IDR0.NUMSMRG directly as the SMR index bound).
//  - Context bank n = base + (smmu->size >> 1) + n * (1<<pgshift) = base + 0x20000 + n*iPage on KEY2
//    (ARM_SMMU_CB_BASE = base + (size>>1) where size is the DTB reg size 0x40000; measured iPage=0x1000,
//    iNumPage=32 so iNumPage*iPage also equals 0x20000 on this chip).
//  - icnss always requests DOMAIN_ATTR_S1_BYPASS (icnss_smmu_init: s1_bypass = 1 unconditionally).
//    BB arm_smmu_write_cb expresses S1 bypass via SCTLR.M == 0 (CBAR type = S1_TRANS_S2_BYPASS, BPSHCFG NSH,
//    MEMATTR WB); S2CR TYPE = TRANS (0) routes the stream to that CB. Physical addresses then pass straight
//    through (IOVA == PA), which is what WCN3990 CE descriptors carry. No page tables needed. No CFIE or any
//    SMMU fault interrupt is ever enabled; pure register/TLB-sync access only, all inside 0x016c0000..0x01700000.
// Only called from the WCN3990 driver thread (Wcn3990_Start).

#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "../../sdm670_assp/qcom_smmu.h"

namespace
	{
	const TUint32 KBase = 0x016c0000;
	const TUint32 KWindow = 0x00040000;							// DTB reg size

	enum
		{
	ECr0 = 0x000, EIdr0 = 0x020, EIdr1 = 0x024, EIdr2 = 0x028, EGfsr = 0x048,
	ESmr = 0x800, ES2cr = 0xc00, EMicroCtrl = 0x6000						// GR0 (EMicroCtrl = IMPL_DEF1 at base + 6*iPage)
		};
	enum
		{
		ECbar = 0x000, ECba2r = 0x800								// GR1
		};
	enum
		{
		ESctlr = 0x000, Eactlr = 0x004, EResume = 0x008, ETtbr0 = 0x020, ETtbr0Hi = 0x024,
		ETtb0AsidHi = 0x024, ETtbr1 = 0x028, ETtb1Hi = 0x02c, ETtbcr2 = 0x010, ETtbcr = 0x030,
		EMair0 = 0x038, EMair1 = 0x03c, EFsr = 0x058,
		ETlbiAll = 0x618, ETlbSync = 0x7f0, ETlbStatus = 0x7f4	// CB
		};
	// CBAR: TYPE S1_TRANS_S2_BYPASS (1<<16), BPSHCFG NSH (3<<8), S1 MEMATTR WB (0xf<<12), VMID 0
	const TUint32 KCbarBypass = (1u << 16) | (3u << 8) | (0xfu << 12);	// 0x00033f00

	// DTB /soc/arm,smmu-anoc2@16c0000 attach-impl-defs (225 offset/value pairs, offsets 0x6000..0x6dfc relative
	// to GR0/base 0x016c0000; BB arm_smmu_parse_impl_def_registers + arm_smmu_impl_def_programming). Extracted
	// verbatim from fdt-0-221ca00.dtb; required before routing streams/TLB ops on an uninitialised SMMU.
	const TUint32 KImplDef[225][2] =
		{
		{ 0x6000, 0x00002378 }, { 0x6060, 0x00001055 }, { 0x6070, 0x0000000f }, { 0x6074, 0x00000023 },
		{ 0x6078, 0x00000037 }, { 0x607c, 0x00000039 }, { 0x6080, 0x0000003f }, { 0x6084, 0x0000006f },
		{ 0x6088, 0x00000074 }, { 0x608c, 0x00000092 }, { 0x6090, 0x000000b0 }, { 0x6094, 0x000000f0 },
		{ 0x6098, 0x000000f0 }, { 0x609c, 0x000000f0 }, { 0x60f0, 0x00000000 }, { 0x60f4, 0x00000001 },
		{ 0x60f8, 0x00000003 }, { 0x60fc, 0x00000004 }, { 0x6100, 0x00000006 }, { 0x6104, 0x00000008 },
		{ 0x6108, 0x00000009 }, { 0x610c, 0x0000000b }, { 0x6110, 0x0000000d }, { 0x6114, 0x0000000f },
		{ 0x6118, 0x0000000f }, { 0x611c, 0x0000000f }, { 0x6170, 0x00000000 }, { 0x6174, 0x00000000 },
		{ 0x6178, 0x00000000 }, { 0x617c, 0x00000000 }, { 0x6180, 0x00000000 }, { 0x6184, 0x00000000 },
		{ 0x6188, 0x00000000 }, { 0x618c, 0x00000000 }, { 0x6190, 0x00000000 }, { 0x6194, 0x00000000 },
		{ 0x6198, 0x00000000 }, { 0x619c, 0x00000000 }, { 0x6270, 0x00000000 }, { 0x6274, 0x00000001 },
		{ 0x6278, 0x00000002 }, { 0x627c, 0x00000004 }, { 0x6280, 0x00000004 }, { 0x6284, 0x00000006 },
		{ 0x6288, 0x00000006 }, { 0x628c, 0x0000000a }, { 0x6290, 0x0000000c }, { 0x6294, 0x0000000c },
		{ 0x6298, 0x0000000c }, { 0x629c, 0x0000000c }, { 0x62f0, 0x0000000c }, { 0x62f4, 0x00000012 },
		{ 0x62f8, 0x00000018 }, { 0x62fc, 0x0000001a }, { 0x6300, 0x0000001d }, { 0x6304, 0x00000023 },
		{ 0x6308, 0x00000024 }, { 0x630c, 0x00000028 }, { 0x6310, 0x0000002c }, { 0x6314, 0x00000030 },
		{ 0x6318, 0x00000030 }, { 0x631c, 0x00000030 }, { 0x6370, 0x00000030 }, { 0x6374, 0x00000035 },
		{ 0x6378, 0x0000003a }, { 0x637c, 0x0000003e }, { 0x6380, 0x00000046 }, { 0x6384, 0x00000050 },
		{ 0x6388, 0x00000055 }, { 0x638c, 0x0000005d }, { 0x6390, 0x00000067 }, { 0x6394, 0x00000080 },
		{ 0x6398, 0x00000080 }, { 0x639c, 0x00000080 }, { 0x678c, 0x00000012 }, { 0x6794, 0x00000032 },
		{ 0x67a0, 0x00000000 }, { 0x67a4, 0x000000e1 }, { 0x67a8, 0x000000f0 }, { 0x67b0, 0x00000000 },
		{ 0x67b4, 0x0000000c }, { 0x67b8, 0x0000009c }, { 0x67d0, 0x00000000 }, { 0x67dc, 0x00000004 },
		{ 0x67e0, 0x00000008 }, { 0x6800, 0x00000006 }, { 0x6900, 0x000003ff }, { 0x6b48, 0x00330330 },
		{ 0x6b4c, 0x00000081 }, { 0x6b50, 0x00001313 }, { 0x6b64, 0x00121155 }, { 0x6b68, 0xcaa84920 },
		{ 0x6b70, 0x0c0c0000 }, { 0x6b74, 0x08080000 }, { 0x6b78, 0x08080000 }, { 0x6b80, 0x20002000 },
		{ 0x6b84, 0x20002000 }, { 0x6c00, 0x00000005 }, { 0x6c04, 0x00000000 }, { 0x6c08, 0x00000005 },
		{ 0x6c0c, 0x00000000 }, { 0x6c10, 0x00000005 }, { 0x6c14, 0x00000000 }, { 0x6c18, 0x00000005 },
		{ 0x6c1c, 0x00000000 }, { 0x6c20, 0x00000005 }, { 0x6c24, 0x00000000 }, { 0x6c28, 0x00000000 },
		{ 0x6c2c, 0x00000000 }, { 0x6c30, 0x00000000 }, { 0x6c34, 0x00000000 }, { 0x6c38, 0x00000000 },
		{ 0x6c3c, 0x00000000 }, { 0x6c40, 0x00000000 }, { 0x6c44, 0x00000000 }, { 0x6c48, 0x00000000 },
		{ 0x6c4c, 0x00000000 }, { 0x6c50, 0x00000000 }, { 0x6c54, 0x00000000 }, { 0x6c58, 0x00000000 },
		{ 0x6c5c, 0x00000000 }, { 0x6c60, 0x00000000 }, { 0x6c64, 0x00000000 }, { 0x6c68, 0x00000000 },
		{ 0x6c6c, 0x00000000 }, { 0x6c70, 0x00000000 }, { 0x6c74, 0x00000000 }, { 0x6c78, 0x00000000 },
		{ 0x6c7c, 0x00000000 }, { 0x6c80, 0x00000000 }, { 0x6c84, 0x00000000 }, { 0x6c88, 0x00000000 },
		{ 0x6c8c, 0x00000000 }, { 0x6c90, 0x00000000 }, { 0x6c94, 0x00000000 }, { 0x6c98, 0x00000000 },
		{ 0x6c9c, 0x00000000 }, { 0x6ca0, 0x00000000 }, { 0x6ca4, 0x00000000 }, { 0x6ca8, 0x00000000 },
		{ 0x6cac, 0x00000000 }, { 0x6cb0, 0x00000000 }, { 0x6cb4, 0x00000000 }, { 0x6cb8, 0x00000000 },
		{ 0x6cbc, 0x00000000 }, { 0x6cc0, 0x00000000 }, { 0x6cc4, 0x00000000 }, { 0x6cc8, 0x00000000 },
		{ 0x6ccc, 0x00000000 }, { 0x6cd0, 0x00000000 }, { 0x6cd4, 0x00000000 }, { 0x6cd8, 0x00000000 },
		{ 0x6cdc, 0x00000000 }, { 0x6ce0, 0x00000000 }, { 0x6ce4, 0x00000000 }, { 0x6ce8, 0x00000000 },
		{ 0x6cec, 0x00000000 }, { 0x6cf0, 0x00000000 }, { 0x6cf4, 0x00000000 }, { 0x6cf8, 0x00000000 },
		{ 0x6cfc, 0x00000000 }, { 0x6d00, 0x00000003 }, { 0x6d04, 0x00000004 }, { 0x6d08, 0x00000004 },
		{ 0x6d0c, 0x00000000 }, { 0x6d10, 0x00000008 }, { 0x6d14, 0x00000008 }, { 0x6d18, 0x00000003 },
		{ 0x6d1c, 0x00000002 }, { 0x6d20, 0x00000004 }, { 0x6d24, 0x00000000 }, { 0x6d28, 0x00000004 },
		{ 0x6d2c, 0x00000000 }, { 0x6d30, 0x00000007 }, { 0x6d34, 0x00000000 }, { 0x6d38, 0x00000006 },
		{ 0x6d3c, 0x00000000 }, { 0x6d40, 0x00000000 }, { 0x6d44, 0x00000001 }, { 0x6d48, 0x00000004 },
		{ 0x6d4c, 0x00000000 }, { 0x6d50, 0x00000004 }, { 0x6d54, 0x00000000 }, { 0x6d58, 0x00000004 },
		{ 0x6d5c, 0x00000000 }, { 0x6d60, 0x00000000 }, { 0x6d64, 0x00000000 }, { 0x6d68, 0x00000000 },
		{ 0x6d6c, 0x00000000 }, { 0x6d70, 0x00000000 }, { 0x6d74, 0x00000000 }, { 0x6d78, 0x00000000 },
		{ 0x6d7c, 0x00000000 }, { 0x6d80, 0x00000000 }, { 0x6d84, 0x00000000 }, { 0x6d88, 0x00000000 },
		{ 0x6d8c, 0x00000000 }, { 0x6d90, 0x00000000 }, { 0x6d94, 0x00000000 }, { 0x6d98, 0x00000000 },
		{ 0x6d9c, 0x00000000 }, { 0x6da0, 0x00000000 }, { 0x6da4, 0x00000000 }, { 0x6da8, 0x00000000 },
		{ 0x6dac, 0x00000000 }, { 0x6db0, 0x00000000 }, { 0x6db4, 0x00000000 }, { 0x6db8, 0x00000000 },
		{ 0x6dbc, 0x00000000 }, { 0x6dc0, 0x00000000 }, { 0x6dc4, 0x00000000 }, { 0x6dc8, 0x00000000 },
		{ 0x6dcc, 0x00000000 }, { 0x6dd0, 0x00000000 }, { 0x6dd4, 0x00000000 }, { 0x6dd8, 0x00000000 },
		{ 0x6ddc, 0x00000000 }, { 0x6de0, 0x00000000 }, { 0x6de4, 0x00000000 }, { 0x6de8, 0x00000000 },
		{ 0x6dec, 0x00000000 }, { 0x6df0, 0x00000000 }, { 0x6df4, 0x00000000 }, { 0x6df8, 0x00000000 },
		{ 0x6dfc, 0x00000000 },
		};

	struct SGeom { TUint32 iPage, iNumPage; TInt iSmrs, iCbs; };
	SGeom G = { 0, 0, 0, 0 };
	TBool GInit = EFalse;
	TInt Cb = -1;												// shared S1-bypass context bank for our streams
	NFastMutex SmrLock;

	volatile TUint32& G0(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KBase + aOff); }
	volatile TUint32& G1(TUint32 aOff) { return *(volatile TUint32*)A64_Io(KBase + G.iPage + aOff); }
	volatile TUint32& CB(TInt aCb, TUint32 aOff)
		{
		return *(volatile TUint32*)A64_Io(KBase + (KWindow >> 1) + aCb * G.iPage + aOff);
		}

	// Breadcrumb before touching MMIO: goes into the (persistent) log ring AND directly to a screen pin row
	// (SetPinSlot draws even when gConsoleOn == 0). Never pass freshly-read MMIO values into a pre-step message.
	void Trace(int aSlot, const char* aMsg)
		{
		Kern::Printf("[wsmu] %s", aMsg);
		A64_ConsolePin(aSlot, aMsg);
		__asm__ __volatile__("dmb sy" ::: "memory");
		}

	TUint32 TrapEsr, TrapFar, TrapElr;
	void SmmuTrapHandler(TExcTrap* aTrap, DThread*, TAny*)
		{
		TUint64 esr = 0, far = 0, elr = 0;
		__asm__ __volatile__("mrs %0, esr_el1" : "=r"(esr));
		__asm__ __volatile__("mrs %0, far_el1" : "=r"(far));
		__asm__ __volatile__("mrs %0, elr_el1" : "=r"(elr));
		TrapEsr = (TUint32)esr;
		TrapFar = (TUint32)far;
		TrapElr = (TUint32)elr;
		aTrap->Exception(-9501);
		}
	TInt LogTrap(const char* aWhere, TInt aErr)
		{
		Kern::Printf("[wsmu] TRAP %s: esr=%08x far=%08x elr=%08x", aWhere, TrapEsr, TrapFar, TrapElr);
		A64_ConsolePin(0, aWhere);
		return aErr;
		}

	void Wait(volatile TUint32& aStatus)
		{
		for (TInt i = 0; (aStatus & 1) && i < 100000; ++i)
			Kern::NanoWait(1000);
		}

	TInt GeometryReads()
		{
		Trace(0, "wsmu: pre IDR0 read @016c0020");
		TUint32 idr0 = G0(EIdr0);
		Trace(0, "wsmu: IDR0 ok, pre IDR1");
		TUint32 idr1 = G0(EIdr1);
		Trace(0, "wsmu: IDR1 ok");
		G.iPage = (idr1 >> 31) ? 0x10000 : 0x1000;
		G.iNumPage = 1u << (((idr1 >> 28) & 7) + 1);
		G.iSmrs = idr0 & 0xff;
		G.iCbs = idr1 & 0xff;
		Kern::Printf("[wsmu] SMMU @%x: cr0=%08x idr0=%08x idr1=%08x idr2=%08x page=%x numPage=%u smrs=%d cbs=%d cbBaseOff=%x",
			KBase, G0(ECr0), idr0, idr1, G0(EIdr2), G.iPage, G.iNumPage, G.iSmrs, G.iCbs, KWindow >> 1);
		if (!idr0 || !idr1 || G.iPage < 0x1000 || G.iSmrs <= 0 || G.iCbs <= 0)
			return KErrNotReady;
		// GR1 page and CB banks (base + (KWindow>>1) + n*iPage) must all stay inside the DTB 0x40000 window
		if (2 * G.iPage > (KWindow >> 1) ||
			(TUint64)(KWindow >> 1) + (TUint64)G.iCbs * G.iPage > KWindow)
			return KErrNotSupported;
		GInit = ETrue;
		return KErrNone;
		}

	TInt Geometry()
		{
		if (GInit)
			return KErrNone;
		TInt r = 0;
		XTRAP(r, SmmuTrapHandler, r = GeometryReads());
		if (r == -9501)
			return LogTrap("wsmu TRAP in Geometry", KErrNotReady);
		return r;
		}

	void ProgramBypassBody(TInt aCb)
		{
		Trace(0, "wsmu: pre CB SCTLR=0");
		CB(aCb, ESctlr) = 0;									// disable CB before reconfiguring (BB order)
		G1(ECba2r + 4 * aCb) = 1;								// CBA2R RW64 = 1 (must precede CBAR)
		// BB cfg->vmid = cbndx + 2 (CBAR_VMID_SHIFT = 0); ASID = cbndx + 1 (TTBRn_ASID_SHIFT = 48 -> hi word bit16)
		G1(ECbar + 4 * aCb) = KCbarBypass | (TUint32)(aCb + 2);	// CBAR S1_TRANS_S2_BYPASS, NSH, WB, VMID
		CB(aCb, ETtbr0) = 0;
		CB(aCb, ETtbr0Hi) = (TUint32)(aCb + 1) << 16;
		CB(aCb, ETtbr1) = 0;
		CB(aCb, ETtb1Hi) = (TUint32)(aCb + 1) << 16;
		CB(aCb, ETtbcr) = 0;
		CB(aCb, ETtbcr2) = 0;
		CB(aCb, EMair0) = 0;
		CB(aCb, EMair1) = 0;
		CB(aCb, Eactlr) = 0x70000000;							// ACTLR_QCOM OSH|ISH|NSH = 1
		CB(aCb, EResume) = 1;									// RESUME_TERMINATE any stale stalled fault
		CB(aCb, EFsr) = 0xffffffff;								// clear stale fault status
		CB(aCb, ETlbiAll) = 0;
		CB(aCb, ETlbSync) = 0;
		Wait(CB(aCb, ETlbStatus));
		// SCTLR last, matching BB arm_smmu_init_context_bank: M=0 (S1 bypass), S1_ASIDPNE(0x1000), CFRE(0x20, record FSR),
		// EAE_SBOP(0x6); CFCFG=0 so a faulting DMA is TERMINATED (never stalls the NoC); CFIE=0 (no fault IRQ ever).
		CB(aCb, ESctlr) = 0x1000 | 0x20 | 0x6;
		__e32_memory_barrier();
		}

	TInt ProgramBypass(TInt aCb)
		{
		TInt pr = 0;
		XTRAP(pr, SmmuTrapHandler, ProgramBypassBody(aCb));
		if (pr == -9501)
			return LogTrap("wsmu TRAP in ProgramBypass", KErrGeneral);
		Trace(0, "wsmu: ProgramBypass CB done");
		return KErrNone;
		}

	TInt FreeBankBody()
		{
		Trace(0, "wsmu: pre FreeBank SMR/S2CR scan");
		TUint64 used = 0;
		for (TInt n = 0; n < G.iSmrs; ++n)
			{
			TUint32 s2cr = G0(ES2cr + 4 * n);
			if ((G0(ESmr + 4 * n) >> 31) && ((s2cr >> 16) & 3) == 0)
				used |= 1ull << (s2cr & 0x3f);
			}
		if (Cb >= 0)
			used |= 1ull << Cb;
		for (TInt cb = G.iCbs - 1; cb >= 0; --cb)
			{
			// in an S1-bypass bank SCTLR.M is 0 even when in use; exclude used/our banks above and banks with nonzero SCTLR only
			if (!(used >> cb & 1))
				return cb;
			}
		return -1;
		}

	TInt FreeBank()
		{
		TInt r = 0, cb = -1;
		XTRAP(r, SmmuTrapHandler, cb = FreeBankBody());
		if (r == -9501)
			return LogTrap("wsmu TRAP in FreeBank", -1);
		return cb;
		}

	// Print the whole SMR/S2CR table once (read-only) so we can see what ABL/PBL left behind.
	void DumpSmrs()
		{
		Kern::Printf("[wsmu] initial cr0=%08x smrs=%d: dump slots 0..%d", G0(ECr0), G.iSmrs, G.iSmrs - 1);
		for (TInt n = 0; n < G.iSmrs; ++n)
			Kern::Printf("[wsmu]   slot %d: smr=%08x s2cr=%08x", n, G0(ESmr + 4 * n), G0(ES2cr + 4 * n));
		}

	// ---- BB arm_smmu_device_reset (skip-init part) + arm_smmu_impl_def_programming --------------------------
	// impl-defs at base+0x6000 are MICRO_MMU_CTRL (IMPL_DEF1 = base + 6*iPage, iPage = 0x1000):
	// bit2 = LOCAL_HALT_REQ, bit3 = IDLE. Plain writel (qcom,enable-static-cb is NOT set on this DTB node).
	const TUint32 KMicroHaltReq = (1u << 2);
	const TUint32 KMicroIdle = (1u << 3);
	TUint32 HaltCtrl = 0;

	TInt ClearGfsrBody()
		{
		TUint32 g = G0(EGfsr);
		G0(EGfsr) = g;											// W1C clear global fault status (BB device_reset)
		__e32_memory_barrier();
		return (TInt)g;
		}
	TInt ClearGlobalFaults()
		{
		TInt old = 0;
		TInt r = 0;
		XTRAP(r, SmmuTrapHandler, old = ClearGfsrBody());
		if (r == -9501)
			return LogTrap("wsmu TRAP in sGFSR clear", KErrGeneral);
		Kern::Printf("[wsmu] initial sGFSR=%08x cleared -> %08x", (TUint32)old, G0(EGfsr));
		return KErrNone;
		}

	void HaltBody()
		{
		TUint32 ctrl = G0(EMicroCtrl);
		G0(EMicroCtrl) = ctrl | KMicroHaltReq;
		__asm__ __volatile__("dsb sy" ::: "memory");
		for (TInt i = 0; i < 50000 && !(G0(EMicroCtrl) & KMicroIdle); ++i)
			Kern::NanoWait(1000);
		HaltCtrl = G0(EMicroCtrl);
		}
	void ImplDefWriteBody()
		{
		for (TInt i = 0; i < 225; ++i)
			G0(KImplDef[i][0]) = KImplDef[i][1];				// ARM_SMMU_GR0(smmu) + regs[i].offset (BB impl_def_programming)
		__asm__ __volatile__("dsb sy" ::: "memory");
		}
	void ResumeBody()
		{
		TUint32 ctrl = G0(EMicroCtrl);
		G0(EMicroCtrl) = ctrl & ~KMicroHaltReq;
		__asm__ __volatile__("dsb sy" ::: "memory");
		}

	TInt ImplDefSetup()
		{
		TInt r = 0;
		Trace(0, "wsmu: pre SMMU micro-halt");
		XTRAP(r, SmmuTrapHandler, HaltBody());
		if (r == -9501)
			return LogTrap("wsmu TRAP in SMMU halt", KErrGeneral);
		Kern::Printf("[wsmu] halt poll micro_ctrl=%08x (idle=%d, halt_req=%d)",
			HaltCtrl, (HaltCtrl & KMicroIdle) ? 1 : 0, (HaltCtrl & KMicroHaltReq) ? 1 : 0);
		if (!(HaltCtrl & KMicroIdle))
			{
			TInt rr = 0;
			XTRAP(rr, SmmuTrapHandler, ResumeBody());
			Kern::Printf("[wsmu] SMMU halt TIMEOUT -- resumed and aborting cleanly");
			return KErrTimedOut;
			}
		Trace(0, "wsmu: SMMU halted OK, pre 225 impl-def writes");
		XTRAP(r, SmmuTrapHandler, ImplDefWriteBody());
		if (r == -9501)
			return LogTrap("wsmu TRAP in impl-def writes", KErrGeneral);
		Trace(0, "wsmu: 225 impl-def writes done, pre resume");
		XTRAP(r, SmmuTrapHandler, ResumeBody());
		if (r == -9501)
			return LogTrap("wsmu TRAP in SMMU resume", KErrGeneral);
		Kern::Printf("[wsmu] SMMU resumed OK; micro_ctrl=%08x", G0(EMicroCtrl));
		return KErrNone;
		}

	// MMIO body inside XTRAP (no locks held inside). BB order: SMR (configure_smrs) then S2CR (add_master),
	// and NO global TLB invalidate/sync (add_master does none); only CB-local S1_TLBIALL + TLBSYNC (proven in ProgramBypass).
	void RouteWriteBody(TInt aSlot, TUint32 aSmrVal, TInt aCb)
		{
		Trace(0, "wsmu: writing SMR");
		G0(ESmr + 4 * aSlot) = aSmrVal;
		__asm__ __volatile__("dsb sy" ::: "memory");
		Trace(0, "wsmu: SMR written, pre S2CR write");
		G0(ES2cr + 4 * aSlot) = (TUint32)aCb;					// S2CR_TYPE_TRANS (0) | CBNDX = aCb
		__asm__ __volatile__("dsb sy" ::: "memory");
		Trace(0, "wsmu: S2CR written, pre CB-local TLBI+sync");
		CB(aCb, ETlbiAll) = 0;
		CB(aCb, ETlbSync) = 0;
		Wait(CB(aCb, ETlbStatus));
		__asm__ __volatile__("dsb sy" ::: "memory");
		}

	// Find-or-allocate exact (aId, aMask) -> S1-bypass CB aCb. Returns SMR slot index (>=0) or negative KErr code.
	// Never returns a free slot index as a status code (that short-circuit bug made diag1 keep SMR 5 without routing).
	TInt RouteExact(TUint32 aId, TUint32 aMask, TInt aCb)
		{
		if (aCb < 0)
			return KErrArgument;
		NKern::FMWait(&SmrLock);
		TInt slot = -1, freeSlot = -1;
		for (TInt n = 0; n < G.iSmrs; ++n)
			{
			TUint32 smr = G0(ESmr + 4 * n);
			if (!(smr >> 31))
				{
				if (freeSlot < 0)
					freeSlot = n;								// first invalid (free) SMR slot
				continue;
				}
			if ((smr & 0x7fff) == (aId & 0x7fff) && ((smr >> 16) & 0x7fff) == (aMask & 0x7fff))
				slot = n;										// exact match: reuse this slot (never leave duplicate SMRs)
			}
		TInt chosen = slot >= 0 ? slot : freeSlot;
		NKern::FMSignal(&SmrLock);								// release before XTRAP so a trap can never leak SmrLock
		if (chosen < 0)
			return KErrOverflow;

		TUint32 wantSmr = (1u << 31) | ((aMask & 0x7fff) << 16) | (aId & 0x7fff);
		Trace(0, "wsmu: pre RouteExact MMIO writes (slot chosen)");
		TInt tr = 0;
		XTRAP(tr, SmmuTrapHandler, RouteWriteBody(chosen, wantSmr, aCb));
		Trace(0, "wsmu: RouteExact write block exited");
		if (tr == -9501)
			return LogTrap("wsmu TRAP in RouteExact", KErrGeneral);
		TUint32 rbSmr = G0(ESmr + 4 * chosen), rbS2cr = G0(ES2cr + 4 * chosen);
		Kern::Printf("[wsmu] route stream %x (reused=%d) -> SMR %d cb %d: smr=%08x s2cr=%08x",
			aId, slot >= 0 ? 1 : 0, chosen, aCb, rbSmr, rbS2cr);
		if (rbSmr != wantSmr || (rbS2cr & 0xff) != (TUint32)aCb || ((rbS2cr >> 16) & 3) != 0)
			return KErrGeneral;									// write refused or shadowed by hardware
		return chosen;
		}
	}	// namespace

// SMMUv2 at 0x016c0000 only: S1-bypass route for streams aId/aMask so WCN3990 CE physical addresses pass through.
TInt Smmu_IdentityMap(TUint32 aId, TUint32 aMask)
	{
	static TBool dumped = EFalse, implDone = EFalse;
	TInt r = Geometry();
	if (r != KErrNone)
		return r;
	if (!dumped)
		{
		XTRAP(r, SmmuTrapHandler, DumpSmrs());
		if (r == -9501)
			return LogTrap("wsmu TRAP in DumpSmrs", KErrNotReady);
		dumped = ETrue;
		}
	if (!implDone)
		{
		// BB arm_smmu_attach first-attach sequence (clocks already voted by WifiPowerBody): device_reset + impl_def_programming.
		if ((r = ClearGlobalFaults()) != KErrNone)
			return r;
		if ((r = ImplDefSetup()) != KErrNone)
			{
			Kern::Printf("[wsmu] ImplDefSetup failed r=%d -- refusing SMR writes", r);
			return r;
			}
		implDone = ETrue;
		}
	if (Cb < 0)
		{
		TInt cb = FreeBank();
		if (cb < 0)
			return KErrOverflow;
		Kern::Printf("[wsmu] chosen bypass Cb=%d (MMIO %x), pre ProgramBypass", (int)cb, KBase + (KWindow >> 1) + cb * G.iPage);
		if ((r = ProgramBypass(cb)) != KErrNone)
			return r;
		Cb = cb;											// publish only after ProgramBypass succeeded
		}
	Trace(0, "wsmu: pre RouteExact SMR");
	TInt smr = RouteExact(aId, aMask, Cb);
	Trace(0, "wsmu: RouteExact SMR done");
	if (smr < 0)
		{
		Kern::Printf("[wsmu] RouteExact failed stream %x: %d", aId, smr);
		return smr;
		}
	Kern::Printf("[wsmu] stream %x OK on SMR %d cb %d: smr=%08x s2cr=%08x cbar=%08x actlr=%08x sctlr=%08x cr0=%08x",
		aId, smr, Cb, G0(ESmr + 4 * smr), G0(ES2cr + 4 * smr), G1(ECbar + 4 * Cb), CB(Cb, Eactlr),
		CB(Cb, ESctlr), G0(ECr0));
	return KErrNone;											// contract: KErrNone on success (Run accepts KErrNone/KErrInUse)
	}
