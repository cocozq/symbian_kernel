// SPDX-License-Identifier: Apache-2.0
//
// athena_mss.cpp -- KEY2 (athena / SDM660) modem MSS self-auth boot via RMB + MBA, written directly from OEM
// BlackberryOpenSource/android_kernel_blackberry_sdm660 (ACW142) and CAF sources:
//   drivers/soc/qcom/peripheral-loader.c  (pil_boot, pil_setup_region, pil_load_seg, assign helpers)
//   drivers/soc/qcom/pil-msa.c            (pil_mss_make_proxy_votes, pil_mss_reset_load_mba, pil_mss_reset,
//                                          pil_msa_auth_modem_mdt, pil_msa_mba_verify_blob, pil_msa_mba_auth)
//   drivers/soc/qcom/pil-q6v5.c           (__pil_q6v55_reset for qdsp6v62_1_5, QDSP6 offsets/bits)
// DTB ground truth (los-runtime.dtb /soc/qcom,mss@4080000):
//   compatible "qcom,pil-q6v55-mss", qcom,pil-self-auth, qcom,qdsp6v62-1-5, qcom,mem-protect-id = 15 (VMID_MSS_MSA)
//   qdsp6_base 0x04080000, rmb_base 0x04180000, restart_reg 0x00179000 (non-secure MMIO, restart_reg_sec absent)
//   pil_mba_region 0x94800000 (mba_dp_size = 1 MB, no msadp file), modem segment span [0x8ac00000, 0x92400000).
// Hard board rules:
//   - Never touch internal eMMC (0x0c0c4000). All firmware comes read-only from microSD exFAT /fw via WcnFw_*.
//   - Never touch SMEM item 134 on KEY2: it is SMEM_ID_VENDOR0 holding an XBL/IMEI record (80 bytes on KEY2), NOT
//     Pixel's google,modemsmem BoardInfo. OEM kernel has no MSS/PIL consumer of item 134.
//   - No SPMI writes; RPM proxy and Wi-Fi rail votes go through the existing RPM GLINK channel (athena_rpm.cpp).
//   - Pure MMIO register polling with bounded timeouts; zero SPI/SGI/CE IRQs.
//   - After pil_reclaim_mem hands [0x8ac00000,0x92400000) solely to MSS_MSA (15), never touch that range again.

#include <kernel/kern_priv.h>
#include <platform.h>
#include "board.h"
#include "../../sdm670_assp/qcom_scm.h"

TInt AthenaRpm_MssProxyVote();
TInt WcnFw_Find(const char* aName, TUint64& aSize);
TInt WcnFw_ReadAt(TUint32 aIdx, TUint64 aOffset, TUint32 aLen, TUint8* aBuf);

namespace
	{
	const TUint32 KQdsp6 = 0x04080000, KRmb = 0x04180000;
	const TUint32 KRestartReg = 0x00179000;					// inside existing GCC A64_IoRegion (0x100000..0x194000)
	const TUint32 KMbaPhys = 0x94800000, KMbaDpSize = 0x00100000;
	const TUint32 KMssRegionStart = 0x8ac00000, KMssRegionEnd = 0x92400000;	// span 0x7800000 (verified from modem.mdt)
	const TUint32 KVmMssMsa = 15, KVmHlos = 3;				// qcom,mem-protect-id=15; HLOS=3
	const TUint32 KPermRw = 6, KPermRwx = 7;				// PERM_READ|PERM_WRITE = 6, RWX = 7

	enum
		{
		ERmbMbaImage = 0x00, ERmbPblStatus = 0x04, ERmbCommand = 0x08, ERmbStatus = 0x0c,
		ERmbMetaData = 0x10, ERmbCodeStart = 0x14, ERmbCodeLength = 0x18,
		ERmbProtocolVer = 0x1c, ERmbDebugInfo = 0x20
		};
	const TUint32 KCmdMetaDataReady = 1, KCmdLoadReady = 2;
	const TInt32 KStatusMetaAuthOk = 3, KStatusAuthComplete = 4;

	// QDSP6 offsets / bits (OEM pil-q6v5.c)
	const TUint32 QQ6Reset = 0x014, QGfmuxCtl = 0x020, QPwRctl = 0x030, QMemPwrCtl = 0x034;
	const TUint32 QXoCbcr = 0x038, QBhsStatus62 = 0x0c4;
	const TUint32 QBhsOn = 1u << 24, QLdoByp = 1u << 25, QClampWl = 1u << 21, QClampIo = 1u << 20;
	const TUint32 QClampQmcMem = 1u << 22, QL2DataStbyN = 1u << 18, QSlpRetN = 1u << 19;

	struct SPhdr { TUint32 iType, iOffset, iVaddr, iPaddr, iFilesz, iMemsz, iFlags, iAlign; };
	struct SGccClk { const char* iName; TUint32 iEnable, iMask, iHalt; };

	// OEM pil_mss_enable_clks active clocks (DTB qcom,active-clock-names), verified in gcc-sdm660.c.
	// CRITICAL: gcc-sdm660.c offsets are relative to the GCC MMIO base 0x00100000; A64_IoRegions maps physical
	// 0x00100000..0x00194000, so every address below MUST be full physical (base + offset):
	//   iface_clk=gcc_mss_cfg_ahb_clk (0x8a000), bus_clk=gcc_bimc_mss_q6_axi_clk (0x4401c),
	//   mem_clk=gcc_boot_rom_ahb_clk (enable 0x52004 bit10, halt 0x38004 bit31),
	//   gpll0_mss_clk=gpll0_out_msscc (0x5200c bit2, clk_gate2: udelay 1, no halt poll),
	//   snoc_axi_clk=0x8a03c, mnoc_axi_clk=gcc_mss_mnoc_bimc_axi_clk (0x8a004).
	const SGccClk KActiveClks[] =
		{
		{ "iface_clk", 0x0018a000, 1u << 0,  0x0018a000 },
		{ "bus_clk",   0x0014401c, 1u << 0,  0x0014401c },
		{ "mem_clk",   0x00152004, 1u << 10, 0x00138004 },
		{ "gpll0_mss", 0x0015200c, 1u << 2,  0 },			// clk_gate2_ops: enable + udelay(1), no CBCR halt poll
		{ "snoc_axi",  0x0018a03c, 1u << 0,  0x0018a03c },
		{ "mnoc_axi",  0x0018a004, 1u << 0,  0x0018a004 },
		{ "prng_ahb",  0x00152004, 1u << 13, 0x00134004 },	// sdm670/sdm845 KProxyClks: gcc_prng_ahb_clk (gcc-sdm660.c)
		};
	const TInt KActiveClkCount = sizeof(KActiveClks) / sizeof(KActiveClks[0]);
	const TUint32 KMapWindow = 0x00400000;					// 4 MB non-cacheable destination mapping window

	TUint8 gMdtBuf[0x2200] __attribute__((aligned(64)));	// kernel RAM staging for modem.mdt (8412 B max)

	TUint32 gDummyReg = 0;									// never NULL-deref if an address is outside A64_IoRegions
	volatile TUint32& Reg(TUint32 aPhys)
		{
		TUint32 va = A64_Io(aPhys);
		if (!va)
			{
			Kern::Printf("[mss] FATAL: A64_Io(%08x) is not mapped!", (unsigned)aPhys);
			gDummyReg = 0;
			return *(volatile TUint32*)&gDummyReg;
			}
		return *(volatile TUint32*)va;
		}
	void Dmb() { __asm__ __volatile__("dmb sy" ::: "memory"); }

	void DumpRmb(const char* aWhy)
		{
		Kern::Printf("[mss] RMB dump (%s): image=%08x pbl=%08x cmd=%08x status=%d (%08x)",
			aWhy, Reg(KRmb + ERmbMbaImage), Reg(KRmb + ERmbPblStatus), Reg(KRmb + ERmbCommand),
			(TInt32)Reg(KRmb + ERmbStatus), Reg(KRmb + ERmbStatus));
		Kern::Printf("[mss] RMB dump2: meta=%08x code_start=%08x len=%08x proto=%08x dbg=%08x",
			Reg(KRmb + ERmbMetaData), Reg(KRmb + ERmbCodeStart), Reg(KRmb + ERmbCodeLength),
			Reg(KRmb + ERmbProtocolVer), Reg(KRmb + ERmbDebugInfo));
		}

	TInt Assign(TUint32 aPhys, TUint32 aSize, TUint64 aSrcMask, const SScmVmPerm* aDst, TInt aCount, const char* aTag)
		{
		SScmVmPerm dst[4];
		for (TInt i = 0; i < aCount; ++i)
			dst[i] = aDst[i];
		// Scm_AssignMem takes aSrc by reference and overwrites it on success; always pass a fresh local mask.
		TUint64 src = aSrcMask;
		TInt r = Scm_AssignMem(aPhys, aSize, src, dst, aCount);
		Kern::Printf("[mss] assign %s %08x+%08x srcmask=%x -> dst0=%u/%u r=%d lastTzErr=%d",
			aTag, (unsigned)aPhys, (unsigned)aSize, (unsigned)aSrcMask,
			(unsigned)dst[0].iVmid, (unsigned)dst[0].iPerm, r, (int)Scm_LastError);
		return r;
		}

	TInt AssignToSubsys(TUint32 aPhys, TUint32 aSize, const char* aTag)		// CAF pil_assign_mem_to_subsys: src HLOS -> {15,RW}
		{
		SScmVmPerm dst[1] = { { KVmMssMsa, KPermRw } };
		return Assign(aPhys, aSize, 1ull << KVmHlos, dst, 1, aTag);
		}

	TInt AssignToLinux(TUint32 aPhys, TUint32 aSize, const char* aTag)		// CAF pil_assign_mem_to_linux: src 15 -> {3,RWX}
		{
		SScmVmPerm dst[1] = { { KVmHlos, KPermRwx } };
		return Assign(aPhys, aSize, 1ull << KVmMssMsa, dst, 1, aTag);
		}

	TUint8* MapWindow(TUint32 aPhys, TUint32 aSize, DPlatChunkHw*& aChunk)
		{
		aChunk = NULL;
		// HARD RULE: DPlatChunkHw maps whole 4K pages and LinearAddress() is the page-base address.
		// Never map an unaligned physical base (mapping 0x...b030 then writing at LinearAddress() overwrites page start).
		if ((aPhys & 0xfffu) != 0 || !aSize)
			{
			Kern::Printf("[mss] MapWindow rejected unaligned phys=%08x size=%x", (unsigned)aPhys, (unsigned)aSize);
			return NULL;
			}
		NKern::ThreadEnterCS();
		TInt r = DPlatChunkHw::New(aChunk, aPhys, (aSize + 0xfff) & ~0xfffu, EMapAttrSupRw | EMapAttrBufferedNC);
		NKern::ThreadLeaveCS();
		return r == KErrNone ? (TUint8*)aChunk->LinearAddress() : NULL;
		}

	void UnmapWindow(DPlatChunkHw* aChunk)
		{
		Dmb();
		NKern::ThreadEnterCS();
		if (aChunk)
			aChunk->Close(NULL);
		NKern::ThreadLeaveCS();
		}

	TInt WritePhys(TUint32 aPhys, TUint32 aSrcIdx, TUint32 aLen, const TUint8* aMem, TBool aFromRam)
		{
		// Write [0, aLen) from either WcnFw segment aSrcIdx or RAM buffer aMem into physical [aPhys, aPhys+aLen).
		// aPhys must be 4K aligned; chunk steps are multiples of 4K so every window base stays 4K aligned.
		if ((aPhys & 0xfffu) != 0)
			return KErrArgument;
		for (TUint32 done = 0; done < aLen; )
			{
			TUint32 n = aLen - done;
			if (n > KMapWindow)
				n = KMapWindow;
			DPlatChunkHw* chunk = NULL;
			TUint8* p = MapWindow(aPhys + done, n, chunk);
			if (!p)
				{
				Kern::Printf("[mss] map dst %08x+%x failed", (unsigned)(aPhys + done), n);
				return KErrNoMemory;
				}
			TInt r = KErrNone;
			if (aFromRam)
				memcpy(p, aMem + done, n);
			else
				r = WcnFw_ReadAt(aSrcIdx, done, n, p);
			Dmb();
			UnmapWindow(chunk);
			if (r != KErrNone)
				{
				Kern::Printf("[mss] read segment data idx=%u done=%x len=%x failed r=%d", aSrcIdx, done, n, r);
				return r;
				}
			done += n;
			}
		return KErrNone;
		}

	// Pixel LoadSegment equivalent: single aligned window covering [phys, phys+memsz) (rounded to 4K pages);
	// write filesz bytes of segment file segFidx and zero the [filesz, memsz) tail in the SAME mapping.
	// Never call ZeroPhys at unaligned (phys + filesz).
	TInt LoadSegmentAligned(TUint32 aPhys, TUint32 aFidx, TUint32 aFilesz, TUint32 aMemsz)
		{
		if ((aPhys & 0xfffu) != 0 || aFilesz > aMemsz)
			return KErrArgument;
		for (TUint32 done = 0; done < aMemsz; )
			{
			TUint32 n = aMemsz - done;
			if (n > KMapWindow)
				n = KMapWindow;
			DPlatChunkHw* chunk = NULL;
			TUint8* p = MapWindow(aPhys + done, n, chunk);
			if (!p)
				{
				Kern::Printf("[mss] seg map failed at %08x n=%x", (unsigned)(aPhys + done), n);
				return KErrNoMemory;
				}
			TUint32 file = (done < aFilesz) ? Min(n, aFilesz - done) : 0;
			TInt r = file ? WcnFw_ReadAt(aFidx, done, file, p) : KErrNone;
			if (r == KErrNone && file < n)
				memclr(p + file, n - file);
			Dmb();
			UnmapWindow(chunk);
			if (r != KErrNone)
				{
				Kern::Printf("[mss] seg data read fail idx=%u off=%x n=%x r=%d", aFidx, done, file, r);
				return r;
				}
			done += n;
			}
		return KErrNone;
		}

	TInt ZeroPhys(TUint32 aPhys, TUint32 aSize)
		{
		for (TUint32 done = 0; done < aSize; )
			{
			TUint32 n = aSize - done;
			if (n > KMapWindow)
				n = KMapWindow;
			DPlatChunkHw* chunk = NULL;
			TUint8* p = MapWindow(aPhys + done, n, chunk);
			if (!p)
				return KErrNoMemory;
			memclr(p, n);
			Dmb();
			UnmapWindow(chunk);
			done += n;
			}
		return KErrNone;
		}

	TInt EnableActiveClocks()
		{
		for (TInt i = 0; i < KActiveClkCount; ++i)
			{
			const SGccClk& c = KActiveClks[i];
			Reg(c.iEnable) |= c.iMask;
			Dmb();
			if (!c.iHalt)
				{
				Kern::NanoWait(1000);
				Kern::Printf("[mss] clock %s gate2 on (reg=%08x)", c.iName, Reg(c.iEnable));
				continue;
				}
			TBool ok = EFalse;
			for (TInt n = 0; n < 200; ++n)
				{
				if (!(Reg(c.iHalt) & (1u << 31)))
					{
					ok = ETrue;
					break;
					}
				Kern::NanoWait(1000);
				}
			Kern::Printf("[mss] clock %s reg=%08x halt=%08x ok=%d", c.iName, Reg(c.iEnable), Reg(c.iHalt), (TInt)ok);
			if (!ok)
				return KErrTimedOut;
			}
		return KErrNone;
		}

	TInt Q6v55Reset()
		{
		// Exact OEM __pil_q6v55_reset for qdsp6v62_1_5 (no override-acc, no override-acc-1 in DTB).
		Reg(KQdsp6 + QQ6Reset) |= 0x07;						// Q6SS_STOP_CORE|CORE_ARES|BUS_ARES_ENA
		Dmb();

		// q6v55_branch_clk_enable: XO_CBCR (0x038) |= 1, poll bit31 clear within 200 x 1 us.
		Reg(KQdsp6 + QXoCbcr) |= 1;
		Dmb();
		TBool xoOk = EFalse;
		for (TInt i = 0; i < 200; ++i)
			{
			if (!(Reg(KQdsp6 + QXoCbcr) & (1u << 31)))
				{
				xoOk = ETrue;
				break;
				}
			Kern::NanoWait(1000);
			}
		if (!xoOk)
			{
			Kern::Printf("[mss] q6v55 XO_CBCR enable timeout: %08x", Reg(KQdsp6 + QXoCbcr));
			return KErrTimedOut;
			}

		// BHS on + LDO bypass
		TUint32 val = Reg(KQdsp6 + QPwRctl);
		val |= QBhsOn;
		Reg(KQdsp6 + QPwRctl) = val;
		Dmb();
		Kern::NanoWait(1000);

		TBool bhsOk = EFalse;
		for (TInt i = 0; i < 200; ++i)
			{
			if (Reg(KQdsp6 + QBhsStatus62) & 1)
				{
				bhsOk = ETrue;
				break;
				}
			Kern::NanoWait(1000);
			}
		Kern::Printf("[mss] BHS status=%08x ok=%d PWR_CTL=%08x", Reg(KQdsp6 + QBhsStatus62), (TInt)bhsOk, Reg(KQdsp6 + QPwRctl));
		if (!bhsOk)
			return KErrTimedOut;

		val |= QLdoByp;
		Reg(KQdsp6 + QPwRctl) = val;

		// qdsp6v62_1_5 memory clamp/sleep release + L1/L2/ETB/JU banks 29..0 one by one
		val = Reg(KQdsp6 + QPwRctl) & ~QClampQmcMem;
		Reg(KQdsp6 + QPwRctl) = val;
		val |= (QL2DataStbyN | QSlpRetN);
		Reg(KQdsp6 + QPwRctl) = val;
		val = Reg(KQdsp6 + QMemPwrCtl);
		for (TInt i = 29; i >= 0; --i)
			{
			val |= (1u << i);
			Reg(KQdsp6 + QMemPwrCtl) = val;
			val = Reg(KQdsp6 + QMemPwrCtl);
			Kern::NanoWait(1000);
			}

		val = Reg(KQdsp6 + QPwRctl) & ~QClampWl;
		Reg(KQdsp6 + QPwRctl) = val;
		val &= ~QClampIo;
		Reg(KQdsp6 + QPwRctl) = val;

		// Bring core out of reset + core clock on
		Reg(KQdsp6 + QQ6Reset) = Reg(KQdsp6 + QQ6Reset) & ~3u;
		Reg(KQdsp6 + QGfmuxCtl) = Reg(KQdsp6 + QGfmuxCtl) | (1u << 1);
		Dmb();
		Kern::Printf("[mss] q6v55 reset released: reset=%08x gfmux=%08x", Reg(KQdsp6 + QQ6Reset), Reg(KQdsp6 + QGfmuxCtl));
		return KErrNone;
		}

	TUint32 ElapsedMs(TUint32 aStartTick)
		{
		return (TUint32)((TUint64)(NKern::TickCount() - aStartTick) * 1000 / (TUint32)NKern::TimerTicks(1000));
		}

	TInt WaitMbaReady()
		{
		// pil_msa_wait_for_mba_ready: PBL status != 0 and == 1, then MBA status != 0 and (1 or 2), bounded 10 s.
		TUint32 start = NKern::TickCount(), lim = (TUint32)NKern::TimerTicks(10000);
		TUint32 s = 0;
		for (;;)
			{
			s = Reg(KRmb + ERmbPblStatus);
			if (s != 0)
				break;
			if ((TUint32)(NKern::TickCount() - start) >= lim)
				{
				DumpRmb("PBL status timeout");
				return KErrTimedOut;
				}
			NKern::Sleep(NKern::TimerTicks(1));
			}
		Kern::Printf("[mss] PBL status=%08x after %u ms", s, (unsigned)ElapsedMs(start));
		if (s != 1)
			{
			DumpRmb("PBL status != 1");
			return KErrGeneral;
			}

		for (;;)
			{
			s = Reg(KRmb + ERmbStatus);
			if (s != 0)
				break;
			if ((TUint32)(NKern::TickCount() - start) >= lim)
				{
				DumpRmb("MBA status timeout");
				return KErrTimedOut;
				}
			NKern::Sleep(NKern::TimerTicks(1));
			}
		Kern::Printf("[mss] MBA ready status=%08x after %u ms", s, (unsigned)ElapsedMs(start));
		if (s != 1 && s != 2)
			{
			DumpRmb("MBA status not XPU_UNLOCKED(1/2)");
			return KErrGeneral;
			}
		return KErrNone;
		}

	TBool Loadable(const SPhdr& aP)
		{
		// segment_is_loadable + segment_is_hash: PT_LOAD(1) && (flags & 0x07000000) != 0x02000000 && memsz != 0
		return aP.iType == 1 && (aP.iFlags & 0x07000000u) != 0x02000000u && aP.iMemsz != 0;
		}

	static TPhysAddr gReservedMdtPhys = 0;

	TInt AuthMdtAndLoadSegments(const TUint8* aMdt, TUint32 aMdtLen)
		{
		// ---- pil_msa_auth_modem_mdt: 4 KB-aligned physically contiguous metadata, assigned to MSS_MSA, RMB handshake
		TPhysAddr mdataPhys = gReservedMdtPhys;
		DPlatChunkHw* mdataChunk = NULL;
		TInt r = KErrNone;
		if (!mdataPhys)
			{
			NKern::ThreadEnterCS();
			r = Epoc::AllocPhysicalRam(0x3000, mdataPhys);
			NKern::ThreadLeaveCS();
			}
		if (r != KErrNone || !mdataPhys)
			{
			Kern::Printf("[mss] metadata AllocPhysicalRam failed r=%d", r);
			return r != KErrNone ? r : KErrNoMemory;
			}
		if ((mdataPhys & 0xfff) != 0 || (TUint64)mdataPhys > 0xffffffffull - 0x3000)
			{
			Kern::Printf("[mss] metadata buffer bad phys=%lx", (unsigned long)mdataPhys);
			return KErrCorrupt;
			}
		NKern::ThreadEnterCS();
		r = DPlatChunkHw::New(mdataChunk, mdataPhys, 0x3000, EMapAttrSupRw | EMapAttrFullyBlocking);
		NKern::ThreadLeaveCS();
		if (r != KErrNone || !mdataChunk)
			{
			Kern::Printf("[mss] metadata chunk map failed r=%d", r);
			return KErrNoMemory;
			}
		TUint8* mdataVa = (TUint8*)mdataChunk->LinearAddress();
		memclr(mdataVa, 0x3000);
		memcpy(mdataVa, aMdt, aMdtLen);
		for (TInt off = 0; off < 0x3000; off += 64)
			__asm__ __volatile__("dc civac, %0" :: "r"(mdataVa + off) : "memory");
		__asm__ __volatile__("dsb sy" ::: "memory");
		Kern::Printf("[mss] metadata buffer phys=%08x len=%u", (unsigned)mdataPhys, (unsigned)aMdtLen);

		r = AssignToSubsys((TUint32)mdataPhys, 0x3000, "mdt-to-msa");
		if (r != KErrNone)
			{
			UnmapWindow(mdataChunk);
			return r;
			}

		Reg(KRmb + ERmbCodeLength) = 0;
		Reg(KRmb + ERmbMetaData) = (TUint32)mdataPhys;
		Dmb();
		Reg(KRmb + ERmbCommand) = KCmdMetaDataReady;
		Dmb();

		TUint32 start = NKern::TickCount();
		TInt32 status = 0;
		for (;;)
			{
			status = (TInt32)Reg(KRmb + ERmbStatus);
			if (status == KStatusMetaAuthOk || status < 0)
				break;
			if ((TUint32)(NKern::TickCount() - start) >= (TUint32)NKern::TimerTicks(10000))
				{
				status = -1000;
				break;
				}
			Kern::NanoWait(50 * 1000);
			}
		Kern::Printf("[mss] MDT auth MBA_STATUS=%d in %u ms", (int)status, (unsigned)ElapsedMs(start));

		// Always hand metadata back to HLOS before releasing it.
		// Hand metadata ownership back to HLOS, but keep the mapping and physical pages allocated (never freed
		// into EKA2's page pool) until final MBA image auth completes -- avoids any page-table reuse of this buffer.
		TInt rel = AssignToLinux((TUint32)mdataPhys, 0x3000, "mdt-to-hlos");
		if (status != KStatusMetaAuthOk || rel != KErrNone)
			UnmapWindow(mdataChunk);
		if (status != KStatusMetaAuthOk || rel != KErrNone)
			{
			DumpRmb("MDT auth failed");
			return status != KStatusMetaAuthOk ? KErrGeneral : rel;
			}

		// ---- Region assignment (pil_assign_mem_to_subsys_and_linux): src {HLOS} -> dst {3,RW}+{15,RW}
		SScmVmPerm both[2] = { { KVmHlos, KPermRw }, { KVmMssMsa, KPermRw } };
		r = Assign(KMssRegionStart, KMssRegionEnd - KMssRegionStart, 1ull << KVmHlos, both, 2, "region-both");
		if (r != KErrNone)
			return r;

		// ---- Load and verify every loadable phdr in order (pil_load_seg + pil_msa_mba_verify_blob).
		// Only while {HLOS,RW} ownership is held; never touch the region again after pil_reclaim_mem below.
		TUint32 phoff = *(const TUint32*)(aMdt + 28);
		TUint16 phnum = *(const TUint16*)(aMdt + 44);
		const SPhdr* ph = (const SPhdr*)(aMdt + phoff);
		Kern::Printf("[mss] loading segments: phnum=%u phoff=%u region=[%08x,%08x)", phnum, phoff, KMssRegionStart, KMssRegionEnd);
		TInt loaded = 0;
		for (TInt i = 0; i < phnum; ++i)
			{
			const SPhdr& p = ph[i];
			if (!Loadable(p))
				continue;
			if (p.iFilesz > p.iMemsz || p.iPaddr < KMssRegionStart || p.iPaddr + p.iMemsz > KMssRegionEnd)
				{
				Kern::Printf("[mss] phdr %d out of bounds paddr=%08x filesz=%x memsz=%x", i, p.iPaddr, p.iFilesz, p.iMemsz);
				return KErrCorrupt;
				}
			TUint32 phys = p.iPaddr;						// all relocatable, base_addr == region_start -> identity
			TUint32 segFidx = 0;
			if (p.iFilesz)
				{
				char name[16];
				// Exact OEM format "%s.b%02d" with fw_name "modem": "modem.b" (7 chars) + 2 digits + NUL.
				const char* prefix = "modem.b";
				for (TInt k = 0; k < 16; ++k) name[k] = 0;
				for (TInt k = 0; k < 7; ++k) name[k] = prefix[k];
				name[7] = (char)('0' + (i / 10) % 10);
				name[8] = (char)('0' + i % 10);
				TUint64 fsz = 0;
				TInt fidx = WcnFw_Find(name, fsz);
				if (fidx < 0 || fsz != p.iFilesz)
					{
					Kern::Printf("[mss] file %s lookup/size fail idx=%d fsz=%u exp=%u", name, fidx, (unsigned)fsz, (unsigned)p.iFilesz);
					return KErrNotFound;
					}
				segFidx = (TUint32)fidx;
				}
			// Write data + zero tail together inside one page-aligned mapping (never map phys+filesz unaligned).
			r = LoadSegmentAligned(phys, segFidx, p.iFilesz, p.iMemsz);
			if (r != KErrNone)
				return r;

#if 0		// Disabled in normal builds: re-reads all ~60 MB from 25 MHz microSD + NC DDR (MBA cryptographically verifies every segment).
			// Diagnostic read-back check: FNV-1a of source bytes vs DDR bytes read back through NC mapping.
			TUint32 srcFnv = 0x811c9dc5u, dstFnv = 0x811c9dc5u;
			if (p.iFilesz)
				{
				DPlatChunkHw* vc = NULL;
				TUint8* vp = MapWindow(phys, p.iFilesz, vc);
				if (vp)
					{
					for (TUint32 k = 0; k < p.iFilesz; ++k)
						{ dstFnv ^= vp[k]; dstFnv *= 16777619u; }
					Dmb();
					UnmapWindow(vc);
					}
				// Re-read source through WcnFw into small chunks via a mapped RAM-free scratch: use mdata-free heap buffer.
				TUint8* srcBuf = (TUint8*)Kern::Alloc(0x4000);
				if (srcBuf)
					{
					for (TUint32 off = 0; off < p.iFilesz; )
						{
						TUint32 n = p.iFilesz - off;
						if (n > 0x4000) n = 0x4000;
						if (WcnFw_ReadAt(segFidx, off, n, srcBuf) == KErrNone)
							{
							for (TUint32 k = 0; k < n; ++k)
								{ srcFnv ^= srcBuf[k]; srcFnv *= 16777619u; }
							}
						off += n;
						}
					Kern::Free(srcBuf);
					}
				Kern::Printf("[mss] phdr %d readback FNV src=%08x ddr=%08x %s", i, srcFnv, dstFnv, srcFnv == dstFnv ? "MATCH" : "MISMATCH");
				}
#endif

			// pil_msa_mba_verify_blob: first blob (code length == 0) also sets code_start and CMD_LOAD_READY.
			TUint32 preLen = Reg(KRmb + ERmbCodeLength);
			TInt32 preSt = (TInt32)Reg(KRmb + ERmbStatus);
			TUint32 imgLen = preLen;
			if (imgLen == 0)
				{
				Reg(KRmb + ERmbCodeStart) = phys;
				Reg(KRmb + ERmbCommand) = KCmdLoadReady;
				Dmb();
				}
			imgLen += p.iMemsz;
			Reg(KRmb + ERmbCodeLength) = imgLen;
			Dmb();
			// Give MBA a moment to hash this segment so a failure status belongs to THIS phdr (status stays 3 on success).
			Kern::NanoWait(3 * 1000);
			TInt32 mst = (TInt32)Reg(KRmb + ERmbStatus);
			Kern::Printf("[mss] verify phdr %d: preLen=%x preSt=%d newLen=%x st=%d phys=%08x", i, preLen, preSt, imgLen, mst, phys);
			if (mst < 0)
				{
				Kern::Printf("[mss] verify_blob phdr %d failed MBA_STATUS=%d", i, (int)mst);
				DumpRmb("verify_blob error");
				return KErrGeneral;
				}
			++loaded;
			Kern::Printf("[mss] seg phdr %2d loaded: paddr=%08x filesz=%x memsz=%x total_len=%x st=%d", i, phys, p.iFilesz, p.iMemsz, imgLen, mst);
			}
		Kern::Printf("[mss] all %d loadable segments written and verify_blob clean", loaded);

		// ---- pil_reclaim_mem: src {HLOS, 15} -> dst {15, RW} ONLY. Never touch modem segment RAM after this point!
		SScmVmPerm msaOnly[1] = { { KVmMssMsa, KPermRw } };
		r = Assign(KMssRegionStart, KMssRegionEnd - KMssRegionStart, (1ull << KVmHlos) | (1ull << KVmMssMsa),
			msaOnly, 1, "reclaim-msa");
		if (r != KErrNone)
			return r;

		// ---- pil_msa_mba_auth: wait MBA_STATUS == 4 (STATUS_AUTH_COMPLETE) or negative error, 10 s.
		start = NKern::TickCount();
		TInt32 finalSt = 0;
		for (;;)
			{
			finalSt = (TInt32)Reg(KRmb + ERmbStatus);
			if (finalSt == KStatusAuthComplete || finalSt < 0)
				break;
			if ((TUint32)(NKern::TickCount() - start) >= (TUint32)NKern::TimerTicks(10000))
				{
				finalSt = -1001;
				break;
				}
			Kern::NanoWait(50 * 1000);
			}
		Kern::Printf("[mss] MBA final auth status=%d in %u ms", (int)finalSt, (unsigned)ElapsedMs(start));

		// Reclaim MBA to HLOS regardless (pil_msa_mba_auth always reclaims MBA/DP buffer after poll).
		AssignToLinux(KMbaPhys, KMbaDpSize, "mba-reclaim-hlos");
		// DTB qcom,ahb-clk-vote absent -> keep all 6 active clocks enabled (do not vote them off).
		if (finalSt != KStatusAuthComplete)
			{
			DumpRmb("final image auth failed");
			return KErrGeneral;
			}
		Kern::Printf("[mss] MSS SELF-AUTH PIL BOOT COMPLETE (MBA status=4, modem running)");
		return KErrNone;
		}

	TInt BootBody()
		{
		Kern::Printf("[mss] R18 MSS PIL self-auth bring-up begin (item134 untouched, no SPMI/eMMC)");

		// 1. RPM proxy votes (rwmx/rwcx/xo active+sleep) + Wi-Fi LDOs and ref clock; all latched.
		TInt r = AthenaRpm_MssProxyVote();
		if (r != KErrNone)
			{
			Kern::Printf("[mss] MSS proxy vote failed r=%d; abort before touching MSS", r);
			return r;
			}

		// 2. Firmware files from read-only microSD /fw.
		TUint64 mbaSize = 0, mdtSize = 0;
		TInt mbaIdx = WcnFw_Find("mba.mbn", mbaSize);
		TInt mdtIdx = WcnFw_Find("modem.mdt", mdtSize);
		if (mbaIdx < 0 || mdtIdx < 0 || mbaSize == 0 || mbaSize > KMbaDpSize || mdtSize < 52 || mdtSize > sizeof(gMdtBuf))
			{
			Kern::Printf("[mss] fw size lookup bad: mba=%d/%u mdt=%d/%u", mbaIdx, (unsigned)mbaSize, mdtIdx, (unsigned)mdtSize);
			return KErrCorrupt;
			}
		r = WcnFw_ReadAt((TUint32)mdtIdx, 0, (TUint32)mdtSize, gMdtBuf);
		if (r != KErrNone || gMdtBuf[0] != 0x7f || gMdtBuf[1] != 'E' || gMdtBuf[2] != 'L' || gMdtBuf[3] != 'F')
			{
			Kern::Printf("[mss] modem.mdt read/ELF magic fail r=%d", r);
			return r != KErrNone ? r : KErrCorrupt;
			}
		TUint32 phoff = *(const TUint32*)(gMdtBuf + 28);
		TUint16 phnum = *(const TUint16*)(gMdtBuf + 44);
		if (phoff + (TUint32)phnum * 32 > (TUint32)mdtSize || *(const TUint16*)(gMdtBuf + 42) != 32 || phnum > 64)
			return KErrCorrupt;

		// 3. Copy raw MBA into 0x94800000 (mba_dp_size = 1 MB, dp absent) BEFORE assigning MBA to MSS_MSA.
		r = ZeroPhys(KMbaPhys, KMbaDpSize);
		if (r != KErrNone)
			return r;
		r = WritePhys(KMbaPhys, (TUint32)mbaIdx, (TUint32)mbaSize, NULL, EFalse);
		if (r != KErrNone)
			return r;
		Kern::Printf("[mss] MBA copied to %08x size=%u", KMbaPhys, (unsigned)mbaSize);

		// 4. Assign MBA to MSS_MSA (src HLOS -> {15, RW}), CAF pil_mss_reset_load_mba.
		r = AssignToSubsys(KMbaPhys, KMbaDpSize, "mba-to-msa");
		if (r != KErrNone)
			return r;

		// 5. pil_mss_power_up (no vreg/cxrail_bhs -> no-op) + restart_reg = 0 (MMIO, mb(), udelay(2)).
		Reg(KRestartReg) = 0;
		Dmb();
		Kern::NanoWait(2000);

		// 6. Enable 6 active GCC clocks.
		r = EnableActiveClocks();
		if (r != KErrNone)
			return r;

		// 7. Program RMB MBA_IMAGE + PMI_CODE_START/LENGTH (dp_size = 0) before releasing reset.
		Reg(KRmb + ERmbMbaImage) = KMbaPhys;
		Dmb();
		Reg(KRmb + ERmbCodeStart) = 0;
		Reg(KRmb + ERmbCodeLength) = 0;
		Dmb();

		// 8. __pil_q6v55_reset.
		r = Q6v55Reset();
		if (r != KErrNone)
			{
			DumpRmb("q6v55 reset failed");
			return r;
			}

		// 9. Wait PBL and MBA ready.
		r = WaitMbaReady();
		if (r != KErrNone)
			return r;

		// 10. Authenticate MDT, assign modem region, load/verify segments, reclaim, final MBA auth.
		return AuthMdtAndLoadSegments(gMdtBuf, (TUint32)mdtSize);
		}
	}

// Runs on our own supervisor thread context. Exception trapping is done ONCE by the caller's outer XTRAP in
// athena_wcn_bringup.cpp (XTRAP must never be nested: nested TTrap frames interfere and let faults escape).
void AthenaMss_ReserveMdt()
	{
	if (gReservedMdtPhys)
		return;
	TPhysAddr p = 0;
	NKern::ThreadEnterCS();
	TInt r = Epoc::AllocPhysicalRam(0x3000, p);
	NKern::ThreadLeaveCS();
	if (r == KErrNone && p)
		{
		gReservedMdtPhys = p;
		Kern::Printf("[mss] early-reserved MDT metadata buffer phys=%08x (+0x3000)", (unsigned)p);
		}
	else
		Kern::Printf("[mss] early-reserve MDT buffer failed r=%d", r);
	}

TInt AthenaMss_BootModem()
	{
	return BootBody();
	}
