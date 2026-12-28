// SPDX-License-Identifier: Apache-2.0
// a64_platform.cpp -- the AArch64 platform layer shared by the nkernsa test image and the full kernel (see
// a64_platform.h). Moved unchanged from nksa/a64_nksa.cpp, where the nanokernel bring-up proved it on QEMU and the
// Pixel; the IRQ path follows Phorepoc adaptation-x86-64 ekern/xk_irq.cpp X64_Trap (EOI early, tick, IPIs,
// tied-event tail, preemption when leaving the outermost interrupt).
#include <nkern.h>
#include <nk_priv.h>
#include "a64_sysreg.h"
#include "gicv3.h"
#include "board.h"
#include "a64_platform.h"

extern "C" void generic_ipi_isr(TSubScheduler* aS);		// nkernsmp/nkern.cpp
extern "C" void run_event_handlers(TSubScheduler* aS);	// nkernsmp/nk_irq.cpp
extern "C" void resched_ipi_ack(TSubScheduler* aSS);		// a64s_ncsched.cpp
extern "C" void send_resched_ipis(TUint32 aMask);
extern "C" TUint32 A64_MpidrIndex(TUint32 aMpidr);
// the load balancer's per-CPU capacity (nk_bal.cpp); qcom_cpufreq.cpp gives the Pixel's, other boards: all alike
extern "C" __attribute__((weak)) unsigned int A64CpuCapacity(int) { return 1024; }
// Optional memory-mapped timer (arm,armv7-timer-mem) for the system tick when the EL1 virtual timer PPI is
// unreachable from the boot security state (KEY2 k2fb enters at NS EL1 with PPI 19 in Group 0 and GICR_IGROUPR0
// RAZ/WI). A64_MmioTimerBase = 0 (default) keeps the per-CPU CNTV sysreg timer; nonzero is the timer register base
// (physical timer TVAL +0x28 / CTL +0x2c, or with A64_MmioTimerIsVirt=1: TVAL +0x38 / CTL +0x3c). Relative TVAL is
// programmed from NKern::Timestamp() deltas so CNTVOFF never matters. The tick's GIC INTID (a Group 1 NS SPI on
// such boards) is reported through A64_TimerPpi and routed to logical CPU 0.
// NB: non-const weak defaults -- a weak `const` initialized in this TU gets constant-folded by GCC before linking
// overrides the symbol. Non-const weak variables are always read from the linked address.
extern "C" __attribute__((weak)) unsigned long A64_MmioTimerBase = 0;
extern "C" __attribute__((weak)) int A64_MmioTimerIsVirt = 0;
// SMP on boards where SGIs 0-7 are Secure Group 0 under NS EL1 (e.g. KEY2 k2fb, GIC-500 DS=0):
// A64_IpiDoorbellBase != 0 delivers the IPI vectors (0..2) as Group 1 NS SPI software doorbells via
// GICD_SETSPI_NSR / GICD_CLRSPI_NSR (requires GICD_TYPER.MBIS=1). One doorbell INTID per logical CPU
// (base + logicalCpu), IROUTER statically pinned to that CPU's packed MPIDR -- no per-send IROUTER race.
// A64_MmioTimerPerCpu != 0 gives each logical CPU its own arm,armv7-timer-mem frame (frame phys base from
// A64_MmioTimerFramePhys[logicalCpu], frame INTID A64_TimerPpi + logicalCpu for consecutive SPI frames 40..46),
// gated on NS physical-timer access in CNTACR (A64_CntCtlBase + 0x40 + 4*frame: RPCT|RWPT = 0x21). CPUs past the
// last hardware frame (or whose CNTACR denies NS) get their 1 ms tick / timeslice kick from CPU 0's tick over
// their doorbell (KDoorbellTickBit), so all CPUs still tick and timeslice-preempt. Non-const weak defaults (see above).
extern "C" __attribute__((weak)) unsigned long A64_IpiDoorbellBase = 0;
extern "C" __attribute__((weak)) unsigned long A64_MmioTimerPerCpu = 0;
extern "C" __attribute__((weak)) unsigned long A64_CntCtlBase = 0;
extern "C" __attribute__((weak)) unsigned long A64_MmioTimerFramePhys[8] = {0};
// Diagnostics (read by the nkernsa finish summary; zero when unused).
extern "C" volatile TUint32 A64_DoorbellIrqTotal = 0;
extern "C" TUint32 A64_MmioTimerNsMask = 0;
extern "C" TUint32 A64_CntAcrDump[8] = {0};
extern "C" volatile TUint32 A64_DoorbellIrqBySlot[64] = {0};
extern "C" volatile TUint32 A64_TimerIrqBySlot[64] = {0};

enum { KGicdSetSpiNsr = 0x40, KGicdClrSpiNsr = 0x48, KDoorbellTickBit = 1u << 3, KDoorbellSliceBit = 1u << 4, KCntAcrRpctRwpt = 0x21 };
static volatile TUint32 IpiDoorbellPending[64];		// indexed by A64_MpidrIndex(mpidr) & 63: bits 0..2 = IPI vectors, bit 3 = tick kick, bit 4 = slice deadline kick
static TUint32 DoorbellIdBySlot[64];				// MPIDR slot -> doorbell INTID (0 = none)
static signed char TimerFrameBySlot[64];			// MPIDR slot -> hardware frame index 0..6, -1 = no local MMIO frame
static TInt SmpOnlineCpus;							// online logical CPU count (0 until SetupSmpResources runs)

TSubScheduler& SubScheduler();

static void RingDoorbell(TUint32 aMpidr, TUint32 aBits)
	{
	if (!A64_IpiDoorbellBase)
		return;
	TUint32 slot = A64_MpidrIndex(aMpidr) & 63;
	TUint32 id = DoorbellIdBySlot[slot];
	if (!id)
		return;
	__atomic_fetch_or(&IpiDoorbellPending[slot], aBits, __ATOMIC_RELEASE);
	__asm__ __volatile__("dsb ishst" ::: "memory");		// pending bits + prior stores visible before the doorbell write
	*(volatile TUint32*)(A64_Io(A64_GicdBase) + KGicdSetSpiNsr) = id;
	}

// Called by send_ipi (a64s_ncsched.cpp); returns FALSE when doorbells are off / not for this MPIDR / non-IPI vector.
extern "C" TBool A64_SendIpiDoorbell(TUint32 aMpidr, TUint32 aVector)
	{
	if (!A64_IpiDoorbellBase || aVector >= 3)			// vectors 0..2 only; bit 3 stays platform-internal
		return FALSE;
	if (!DoorbellIdBySlot[A64_MpidrIndex(aMpidr) & 63])
		return FALSE;
	RingDoorbell(aMpidr, 1u << aVector);
	return TRUE;
	}

// Boot-CPU one-time setup in A64_InitGic, after Gicv3_InitDist and before APs start: static doorbell routing and
// per-CPU timer frame table. Doorbell INTIDs and frame INTIDs are Group 1 NS SPIs (never touch Group 0).
static void SetupSmpResources()
	{
	for (TInt i = 0; i < 64; ++i)
		TimerFrameBySlot[i] = -1;
	TInt ncpu = A64_CpuCount();
	if (ncpu > KMaxCpus)
		ncpu = KMaxCpus;
	SmpOnlineCpus = ncpu;
	for (TInt i = 0; i < 64; ++i)
		DoorbellIdBySlot[i] = 0;
	if (A64_IpiDoorbellBase)
		for (TInt cpu = 0; cpu < ncpu; ++cpu)
			{
			TUint32 m = A64_CpuMpidr(cpu);
			TUint32 slot = A64_MpidrIndex(m) & 63;
			TUint32 id = (TUint32)A64_IpiDoorbellBase + (TUint32)cpu;
			DoorbellIdBySlot[slot] = id;
			Gicv3_EnableSpi(A64_Io(A64_GicdBase), id, 0x80, m);
			}
	if (A64_MmioTimerPerCpu && A64_MmioTimerBase && A64_CntCtlBase)
		for (TInt cpu = 0; cpu < ncpu && cpu < 7; ++cpu)
			{
			// Frame i <-> logical CPU i. CNTTIDR (hardware 0x01111117 on SDM660) has frames 0..6 only.
			// CNTACR is read-only safe from NS EL1; only frames granting NS physical counter + timer (0x21)
			// get touched at all. Other CPUs (and CPU 7) fall back to CPU 0's doorbell tick kick.
			TUint32 acr = *(volatile TUint32*)(A64_Io(A64_CntCtlBase) + 0x40 + 4 * cpu);
			A64_CntAcrDump[cpu] = acr;
			if ((acr & KCntAcrRpctRwpt) == KCntAcrRpctRwpt && A64_MmioTimerFramePhys[cpu])
				{
				TimerFrameBySlot[A64_MpidrIndex(A64_CpuMpidr(cpu)) & 63] = (signed char)cpu;
				A64_MmioTimerNsMask |= (1u << cpu);
				}
			}
	__asm__ __volatile__("dsb ishst" ::: "memory");
	}

// This CPU's MMIO timer register base (0 = no local hardware frame: software-tick CPU).
static unsigned long ThisMmioTimerBase()
	{
	if (!A64_MmioTimerBase)
		return 0;
	if (!A64_MmioTimerPerCpu)
		return A64_MmioTimerBase;
	int f = TimerFrameBySlot[A64_MpidrIndex(A64_Mpidr()) & 63];
	if (f < 0 || !A64_MmioTimerFramePhys[f])
		return 0;
	return A64_MmioTimerFramePhys[f];
	}

// This CPU's tick INTID (0xFFFFFFFF when this CPU's tick arrives over its doorbell instead).
static TUint32 ThisCpuTickIntId()
	{
	if (A64_MmioTimerBase && A64_MmioTimerPerCpu)
		{
		int f = TimerFrameBySlot[A64_MpidrIndex(A64_Mpidr()) & 63];
		return f >= 0 ? A64_TimerPpi + (TUint32)f : 0xFFFFFFFFu;
		}
	return A64_TimerPpi;
	}

/* ---- GIC ----------------------------------------------------------------------------------------------- */
extern "C" void A64_InitThisCpuGic()		// this CPU's redistributor: IPIs (SGI 0-7) and its tick source
	{
	TLinAddr sgi = Gicv3_InitCpu(A64_Io(A64_GicrBase), A64_Mpidr());
	if (!sgi)
		{ A64_DebugPuts("*** GICv3: no redistributor for this CPU\n"); return; }
	for (TUint32 i = 0; i < 8; ++i)
		Gicv3_EnablePpiSgi(sgi, i, 0x80);
	if (A64_MmioTimerBase)
		{
		// per-CPU frame mode: route each CPU's own frame SPI (INTID 40..46) to THIS CPU's MPIDR, not CPU 0's
		TUint32 tickId = ThisCpuTickIntId();
		if (tickId != 0xFFFFFFFFu)
			Gicv3_EnableSpi(A64_Io(A64_GicdBase), tickId, 0xA0, A64_MmioTimerPerCpu ? A64_Mpidr() : A64_CpuMpidr(0));
		}
	else
		Gicv3_EnablePpiSgi(sgi, A64_TimerPpi, 0xA0);
	}

static TUint32 BootCpuMpidr;			// CPU 0's packed affinity: where bound SPIs and device SGIs run

extern "C" void A64_InitGic()
	{
	BootCpuMpidr = A64_Mpidr();
	Gicv3_InitDist(A64_Io(A64_GicdBase));
	SetupSmpResources();
	A64_InitThisCpuGic();
	}

/* ---- timer ----------------------------------------------------------------------------------------------
 * Each CPU's EL1 virtual timer serves two deadlines, programmed as an absolute CNTV_CVAL: the periodic system tick
 * and the current thread's timeslice. Indexed by MPIDR so a secondary CPU can start its tick before NKern::Init has
 * given it a TSubScheduler. */
static TUint64 TickPeriod;				// counter ticks per system tick
struct SCpuTimer { TUint64 iNextTick; TUint64 iSliceDeadline; TBool iSliceArmed; };
static SCpuTimer CpuTimer[256];
static inline SCpuTimer& ThisCpuTimer()	{ return CpuTimer[A64_MpidrIndex(A64_Mpidr()) & 0xFF]; }

static inline volatile TUint32* MmioTimerCtl(unsigned long aBase)
	{ return (volatile TUint32*)(A64_Io(aBase) + (A64_MmioTimerIsVirt ? 0x3c : 0x2c)); }
static inline volatile TUint32* MmioTimerTval(unsigned long aBase)
	{ return (volatile TUint32*)(A64_Io(aBase) + (A64_MmioTimerIsVirt ? 0x38 : 0x28)); }

static void TimerProgram(SCpuTimer& c)
	{
	TUint64 cval = c.iNextTick;
	if (c.iSliceArmed && c.iSliceDeadline < cval)
		cval = c.iSliceDeadline;
	if (A64_MmioTimerPerCpu && A64_IpiDoorbellBase && A64_Mpidr() == A64_CpuMpidr(0))
		{
		// CPU 0's hardware timer frame also serves exact timeslice deadlines of software-tick CPUs (no NS timer frame).
		// +TickPeriod/20 (~50 us) margin keeps the remote deadline already due when the doorbell lands and is handled.
		for (TInt i = 1; i < SmpOnlineCpus; ++i)
			if (TimerFrameBySlot[A64_MpidrIndex(A64_CpuMpidr(i)) & 63] < 0)
				{
				SCpuTimer& rc = CpuTimer[A64_MpidrIndex(A64_CpuMpidr(i)) & 0xFF];
				if (rc.iSliceArmed && rc.iSliceDeadline + TickPeriod / 20 < cval)
					cval = rc.iSliceDeadline + TickPeriod / 20;
				}
		}
	if (A64_MmioTimerBase)
		{
		// reload TVAL (clears IT_STAT and deasserts the level line) and re-enable unmasked
		unsigned long mb = ThisMmioTimerBase();
		if (!mb)
			return;							// software-tick CPU: next deadline is re-checked on the next doorbell tick
		TUint64 now = NKern::Timestamp();
		TUint64 delta = cval > now ? cval - now : 1;
		if (delta > 0x7fffffffull)
			delta = 0x7fffffffull;			// 32-bit TVAL range (~111 s at 19.2 MHz)
		*MmioTimerCtl(mb) = 0;
		*MmioTimerTval(mb) = (TUint32)delta;
		*MmioTimerCtl(mb) = 1;				// ENABLE, IT_MASK = 0
		__asm__ __volatile__("dsb sy" ::: "memory");
		return;
		}
	A64_SYSREG_WRITE(cntv_cval_el0, cval);
	A64_SYSREG_WRITE(cntv_ctl_el0, 1);
	__asm__ __volatile__("isb" ::: "memory");
	}

extern "C" void A64_TimerInit(TInt aTickUs)
	{
	TickPeriod = (TUint64)NKern::TimestampFrequency() * aTickUs / 1000000;
	}

extern "C" void A64_StartSystemTimer()		// this CPU: tick from now on, no timeslice deadline yet
	{
	SCpuTimer& c = ThisCpuTimer();
	c.iNextTick = NKern::Timestamp() + TickPeriod;
	c.iSliceArmed = FALSE;
	TimerProgram(c);
	}

extern "C" void A64_TimesliceSet(TInt aTicks)
	{
	TInt irq = NKern::DisableAllInterrupts();
	SCpuTimer& c = ThisCpuTimer();
	c.iSliceArmed = aTicks > 0;
	if (c.iSliceArmed)
		c.iSliceDeadline = NKern::Timestamp() + (TUint32)aTicks;
	TimerProgram(c);
	NKern::RestoreInterrupts(irq);
	}

extern "C" TInt A64_TimesliceRemaining()
	{
	TInt irq = NKern::DisableAllInterrupts();
	SCpuTimer& c = ThisCpuTimer();
	TUint64 now = NKern::Timestamp();
	TInt r = (c.iSliceArmed && c.iSliceDeadline > now) ? (TInt)(c.iSliceDeadline - now) : 0;
	NKern::RestoreInterrupts(irq);
	return r;
	}

extern "C" __attribute__((weak)) void A64_TickHeartbeat() {}

static void TimerIrq(TSubScheduler& aSS, TUint64 aElr)
	{
	__atomic_fetch_add(&A64_TimerIrqBySlot[A64_MpidrIndex(A64_Mpidr()) & 63], 1u, __ATOMIC_RELAXED);
	SCpuTimer& c = ThisCpuTimer();
	TUint64 now = NKern::Timestamp();
	if (now >= c.iNextTick)
		{
		do
			{
			c.iNextTick += TickPeriod;
			A64_TickHook(aSS, aElr);		// one tick hook per elapsed period: coalesced/doorbell-late ticks are not lost
			} while (c.iNextTick <= now);
		A64_TickHeartbeat();			// weak board hook (default empty): on-screen tick/IRQ liveness counter
		if (A64_MmioTimerPerCpu && A64_IpiDoorbellBase && A64_Mpidr() == A64_CpuMpidr(0))
			for (TInt cpu = 1; cpu < SmpOnlineCpus; ++cpu)	// online CPUs without a hardware frame tick via doorbell
				if (TimerFrameBySlot[A64_MpidrIndex(A64_CpuMpidr(cpu)) & 63] < 0)
					RingDoorbell(A64_CpuMpidr(cpu), KDoorbellTickBit);
		}
	if (A64_MmioTimerPerCpu && A64_IpiDoorbellBase && A64_Mpidr() == A64_CpuMpidr(0))
		for (TInt cpu = 1; cpu < SmpOnlineCpus; ++cpu)	// wake software-tick CPUs to test their timeslice deadlines now
			if (TimerFrameBySlot[A64_MpidrIndex(A64_CpuMpidr(cpu)) & 63] < 0 &&
				CpuTimer[A64_MpidrIndex(A64_CpuMpidr(cpu)) & 0xFF].iSliceArmed)
				RingDoorbell(A64_CpuMpidr(cpu), KDoorbellSliceBit);
	if (c.iSliceArmed && now >= c.iSliceDeadline)
		{
		c.iSliceArmed = FALSE;				// expired: SaveTimesliceTimer will read 0
		aSS.iRescheduleNeededFlag = TRUE;	// as the ARM do_timeslice_irq: just ask for a reschedule
		}
	TimerProgram(c);
	}

/* ---- device interrupts --------------------------------------------------------------------------------- */
struct SSpiBinding { TA64Isr iIsr; TAny* iPtr; };
const TUint32 KMaxIntId = 1020;			// 1020-1023 are special INTIDs; GICv3 SPIs end at 1019
static SSpiBinding SpiBindings[KMaxIntId];

extern "C" TInt A64_BindSpi(TUint32 aIntId, TA64Isr aIsr, TAny* aPtr)
	{
	if (aIntId < 32 || aIntId >= KMaxIntId || !aIsr)
		return KErrArgument;
	SpiBindings[aIntId].iPtr = aPtr;
	__e32_atomic_store_rel_ptr(&SpiBindings[aIntId].iIsr, (TAny*)aIsr);
	Gicv3_EnableSpi(A64_Io(A64_GicdBase), aIntId, 0xA0, A64_CpuMpidr(0));
	return KErrNone;
	}

/* a bound SPI off (an ISR keeping a level line quiet until its thread has served the device) or back on; any context */
extern "C" void A64_MaskSpi(TUint32 aIntId, TBool aMask)
	{
	if (aIntId >= 32 && aIntId < KMaxIntId)
		Gicv3_MaskSpi(A64_Io(A64_GicdBase), aIntId, aMask);
	}

/* a device's software doorbell: SGI 5-7 (the IPIs use 0-4; every CPU enables 0-7 at priority 0x80). A64_RaiseSgi
 * runs the bound ISR on CPU 0, in interrupt context -- what a polled driver needs to call code written for an ISR
 * (ECOMM's PDD callbacks). Nothing in hardware raises an SGI, unlike a borrowed SPI. */
extern "C" TInt A64_BindSgi(TUint32 aIntId, TA64Isr aIsr, TAny* aPtr)
	{
	if (aIntId < 5 || aIntId > 7 || !aIsr)
		return KErrArgument;
	SpiBindings[aIntId].iPtr = aPtr;
	__e32_atomic_store_rel_ptr(&SpiBindings[aIntId].iIsr, (TAny*)aIsr);
	return KErrNone;
	}

extern "C" void A64_RaiseSgi(TUint32 aIntId)
	{
	A64_SendSgi(BootCpuMpidr, aIntId);
	}

/* ---- IRQ ----------------------------------------------------------------------------------------------- */
// the full kernel feeds each interrupt's timing to the secure RNG (a64e_nkern.cpp); the nanokernel image has no RNG
extern "C" __attribute__((weak)) void A64_IrqEntropy() {}
extern "C" void A64_Irq(SThreadExcStack* aF)
	{
	TSubScheduler& ss = SubScheduler();
	// release: a CPU in send_resched_ipi_and_wait that sees us inside an ISR also sees the interrupted thread's stores
	__atomic_store_n(&ss.iSSX.iIrqNestCount, ss.iSSX.iIrqNestCount + 1, __ATOMIC_RELEASE);	// -1 = not in an ISR
	++ss.iSSX.iIrqCount;
	TUint32 tickId = ThisCpuTickIntId();
	for (;;)
		{
		TUint32 id = Gicv3_Ack();
		if (id >= 1020)
			break;							// nothing (more) pending
		if (A64_IpiDoorbellBase && id >= A64_IpiDoorbellBase && id < A64_IpiDoorbellBase + KMaxCpus)
			{
			// Group 1 NS SPI software doorbell addressed to this CPU (IROUTER pinned it here). Clear the GIC pending
			// latch before consuming the vector bitmask; if a sender re-set a vector between our clear and swap, the
			// post-dispatch check below re-rings the doorbell so a bit can never sit un-rung. Multiple vectors (and
			// coalesced generic IPIs, which generic_ipi_isr drains by list) are handled in one interrupt.
			TUint32 slot = A64_MpidrIndex(A64_Mpidr()) & 63;
			*(volatile TUint32*)(A64_Io(A64_GicdBase) + KGicdClrSpiNsr) = id;
			TUint32 bits = __atomic_exchange_n(&IpiDoorbellPending[slot], 0u, __ATOMIC_ACQ_REL);
			Gicv3_Eoi(id);					// EOI before handlers, same policy as every branch below
			__atomic_fetch_add(&A64_DoorbellIrqTotal, 1u, __ATOMIC_RELAXED);
			__atomic_fetch_add(&A64_DoorbellIrqBySlot[slot], 1u, __ATOMIC_RELAXED);
			if (bits & (1u << RESCHED_IPI_VECTOR))
				{
				ss.iRescheduleNeededFlag = TRUE;
				resched_ipi_ack(&ss);
				}
			if (bits & (1u << GENERIC_IPI_VECTOR))
				generic_ipi_isr(&ss);
			if (bits & (KDoorbellTickBit | KDoorbellSliceBit))
				TimerIrq(ss, aF->iElr);		// TimerIrq re-checks iNextTick and local iSliceDeadline independently
			// bit (1u << TRANSFERRED_IRQ_VECTOR): no direct action; the tail runs run_event_handlers
			if (__atomic_load_n(&IpiDoorbellPending[slot], __ATOMIC_ACQUIRE))
				{
				__asm__ __volatile__("dsb ishst" ::: "memory");
				*(volatile TUint32*)(A64_Io(A64_GicdBase) + KGicdSetSpiNsr) = id;
				}
			continue;
			}
		if (id == tickId && A64_MmioTimerBase)
			{ *MmioTimerCtl(ThisMmioTimerBase()) = 0; __asm__ __volatile__("dsb sy" ::: "memory"); }	// drop level line before EOI
		Gicv3_Eoi(id);						// EOI first: a reschedule below may not return for a long time
		if (id == tickId)
			TimerIrq(ss, aF->iElr);
		else if (id == RESCHED_IPI_VECTOR)
			{
			ss.iRescheduleNeededFlag = TRUE;
			resched_ipi_ack(&ss);			// after the flag: an acknowledged CPU reschedules on exit
			}
		else if (id == GENERIC_IPI_VECTOR)
			generic_ipi_isr(&ss);
		else if (id >= 5 && id < KMaxIntId && SpiBindings[id].iIsr)	// bound SPIs and device SGIs
			(*SpiBindings[id].iIsr)(SpiBindings[id].iPtr);
		// TRANSFERRED_IRQ_VECTOR: the tail below runs the events
		}
	A64_IrqEntropy();						// still in interrupt context (nest count >= 0)
	if (--ss.iSSX.iIrqNestCount >= 0)
		return;
	if (ss.iEventHandlersPending)
		{
		++ss.iSSX.iIrqNestCount;
		run_event_handlers(&ss);
		--ss.iSSX.iIrqNestCount;
		}
	if ((ss.iRescheduleNeededFlag || ss.iDfcPendingFlag || ss.iExIDfcPendingFlag) && ss.iKernLockCount == 0)
		{
		ss.iKernLockCount = 1;
		TScheduler::Reschedule();			// returns (perhaps much later, perhaps on another CPU) unlocked, IRQs off
		TUint32 ipis = __e32_atomic_swp_ord32(&SubScheduler().iReschedIPIs, 0);
		if (ipis)
			send_resched_ipis(ipis);
		}
	}

/* ---- PSCI ---------------------------------------------------------------------------------------------- */
extern "C" TInt A64_Psci(TUint64 aFn, TUint64 aA1, TUint64 aA2, TUint64 aA3)
	{
	register TUint64 x0 __asm__("x0") = aFn;
	register TUint64 x1 __asm__("x1") = aA1;
	register TUint64 x2 __asm__("x2") = aA2;
	register TUint64 x3 __asm__("x3") = aA3;
	if (A64_PsciSmc)
		__asm__ __volatile__("smc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "memory");
	else
		__asm__ __volatile__("hvc #0" : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3) :: "memory");
	return (TInt)x0;
	}

extern "C" TInt A64_PsciCpuOn(TUint64 aMpidr, TUint64 aEntry, TUint64 aContext)
	{
	return A64_Psci(0xC4000003, aMpidr, aEntry, aContext);
	}

// CPUs present: logical CPU i exists while PSCI AFFINITY_INFO(A64_CpuMpidr(i)) answers a state (ON, OFF, ON_PENDING)
// rather than an error (-2 INVALID_PARAMETERS: no such core). QEMU -smp N and the Pixel's 8 need no constant.
extern "C" int A64_CpuCount()
	{
	int n = 1;
	while (n < KMaxCpus && A64_Psci(0xC4000004, A64_CpuMpidr(n), 0, 0) >= 0)
		++n;
	return n;
	}
