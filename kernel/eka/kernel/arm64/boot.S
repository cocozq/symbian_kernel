/* SPDX-License-Identifier: Apache-2.0
 *
 * boot.S -- entry of the AArch64 EKA2 kernel image. An arm64 "Image" (the Linux boot protocol), so the same
 * file boots on QEMU virt (-kernel) and through the Pixel 3a XL's ABL (text_offset 0x80000 is what ABL wants).
 * In: x0 = DTB physical address, MMU off, caches off, at EL1 (ABL, QEMU virt) or EL2 (QEMU virtualization=on).
 * Step 1 runs at its link address (no MMU yet): QEMU virt loads it at 0x40080000.
 */
	.section .text.head, "ax"
	.global	_start
_start:
	b	entry				// code0
	.long	0				// code1
	.quad	0x80000				// text_offset
	.long	__image_size			// image_size incl. .bss, from the linker script (ILP32 objects have no 64-bit relocs)
	.long	0
	.quad	0xa				// flags: LE, 4K pages, load anywhere
	.quad	0, 0, 0
	.ascii	"ARM\x64"
	.long	0

entry:
	mov	x19, x0				// keep the DTB pointer
	mrs	x1, CurrentEL
	lsr	x1, x1, #2
	cmp	x1, #2
	b.ne	at_el1
	/* EL2: run EL1 in AArch64, no traps, EL1 gets the physical counter/timer, then drop to EL1h */
	mov	x1, #(1 << 31)			// HCR_EL2.RW: EL1 is AArch64
	msr	hcr_el2, x1
	mov	x1, #3
	msr	cnthctl_el2, x1
	msr	cntvoff_el2, xzr
	mov	x1, #0x33ff
	msr	cptr_el2, x1			// no FP/SIMD traps to EL2
	msr	hstr_el2, xzr
	mov	x1, #0x3c5			// EL1h, DAIF masked
	msr	spsr_el2, x1
	adr	x1, at_el1
	msr	elr_el2, x1
	eret
at_el1:
	msr	daifset, #0xf
	msr	tpidr_el1, xzr			// no TSubScheduler yet (UNKNOWN at reset on real CPUs)
	adr	x1, _start			// running where we were linked? (no relocation: absolute addresses in C++)
	ldr	w2, =_start
	cmp	x1, x2
	b.ne	load_mismatch
	adrp	x1, __boot_stack_top
	add	x1, x1, :lo12:__boot_stack_top
	mov	sp, x1
	adrp	x1, __bss_start			// zero .bss (PC-relative: no 64-bit literals under ILP32)
	add	x1, x1, :lo12:__bss_start
	adrp	x2, __bss_end
	add	x2, x2, :lo12:__bss_end
1:	cmp	x1, x2
	b.hs	2f
	str	xzr, [x1], #8
	b	1b
2:	/* Full kernel (ekern) MMU is still off: point VBAR at BootVectors in .boot (VMA == physical address, and inside
	 * the 2 MB identity window after MMU-on until a64e_entry.cpp installs linear A64_Vectors). Standalone nkernsa
	 * never goes through a64e_entry.cpp and is linked 1:1 (VMA == PA), so it uses A64_Vectors from the start (the
	 * boot_common brk #0x1234 self-test and all later IRQs require it; nkernsa regression from 90f32cb). */
#ifdef A64_EKERN
	adrp	x1, BootVectors
	add	x1, x1, :lo12:BootVectors
#else
	adrp	x1, A64_Vectors
	add	x1, x1, :lo12:A64_Vectors
#endif
	msr	vbar_el1, x1
	isb
	mov	x0, x19
	bl	A64_BootMain			// never returns
3:	wfe
	b	3b

load_mismatch:
#ifdef A64_BOOT_FB
	/* no console yet: paint the boot framebuffer magenta so a wrong load address is visible on the screen
	 * (the board's variant.conf: A64_BOOT_FB, 64 KB aligned, and A64_BOOT_FB_BYTES) */
	movz	x1, #(A64_BOOT_FB >> 16), lsl #16
	movz	w2, #0xff00
	movk	w2, #0xffff, lsl #16		// 0xffff00ff = magenta (a8r8g8b8)
	movz	x3, #(A64_BOOT_FB_BYTES & 0xffff)
	movk	x3, #(A64_BOOT_FB_BYTES >> 16), lsl #16
4:	str	w2, [x1], #4
	subs	x3, x3, #4
	b.ne	4b
	dsb	sy
#endif
5:	wfe
	b	5b
	.ltorg

#ifndef A64_EKERN
/* Secondary CPU entry (PSCI CPU_ON target). In: x0 = context = SAPBootInfo* (identity-mapped), MMU off, EL1.
 * Stack = iInitStackBase + iInitStackSize; same vectors and MMU map as the boot CPU; then A64_ApMain(info). */
	.text
	.global	A64_ApEntry
A64_ApEntry:
	msr	daifset, #0xf
	msr	tpidr_el1, xzr
	mov	x19, x0
	ldr	w1, [x19, #8]			// iInitStackBase
	ldr	w2, [x19, #4]			// iInitStackSize
	add	x1, x1, x2
	and	x1, x1, #~15
	mov	sp, x1
	adrp	x1, A64_Vectors		// nkernsa identity map keeps A64_Vectors valid before and after A64_MmuInitAp
	add	x1, x1, :lo12:A64_Vectors
	msr	vbar_el1, x1
	isb
	bl	A64_MmuInitAp
	mov	x0, x19
	bl	A64_ApMain			// never returns
1:	wfe
	b	1b
#else
/* Full kernel: secondary CPU entry (PSCI CPU_ON target, ekern/a64e_nkern.cpp NKern::BootAP). In: x0 = physical
 * address of the SA64ApBoot block {MAIR, TCR, TTBR0, SCTLR, sp, entry, info} (7 x 8 bytes), MMU and caches off, EL1.
 * TTBR0 is a private boot root that also maps this stub 1:1, so the instruction after the MMU switch is mapped; the
 * C++ entry (A64_ApStart, linear) moves to the kernel's own root at once. */
	.text
	.global	A64_ApEntry
A64_ApEntry:
	msr	daifset, #0xf
	msr	tpidr_el1, xzr			// no TSubScheduler until NKern::Init
	ldp	x1, x2, [x0, #0]		// MAIR, TCR
	ldp	x3, x4, [x0, #16]		// TTBR0 (private root), SCTLR
	ldp	x5, x6, [x0, #32]		// sp (linear), entry (linear)
	ldr	x7, [x0, #48]			// SAPBootInfo* (linear)
	msr	mair_el1, x1
	msr	tcr_el1, x2
	msr	ttbr0_el1, x3
	isb
	tlbi	vmalle1
	dsb	nsh
	isb
#ifndef A64_NO_PAN
	msr	pan, #0				// ARMv8.1 PAN (SDM660 Kryo 260 lacks it: -DA64_NO_PAN via BOOT_DEFS)
#endif
	msr	sctlr_el1, x4
	mov	x8, #(3 << 20)			// CPACR_EL1.FPEN: FP/SIMD for AArch32 EL0, as on the boot CPU (a64boot.cpp)
	msr	cpacr_el1, x8
	mov	x8, #(1 << 1)			// NeoSymbian WB2c: CNTKCTL_EL1.EL0VCTEN, EL0 reads CNTVCT/CNTFRQ, as on the boot CPU
	msr	cntkctl_el1, x8
	isb
	mov	sp, x5
	mov	x0, x7
	mov	x29, xzr
	mov	x30, xzr
	br	x6
#endif

	.section .bss.stack, "aw", %nobits
	.balign	16
	.space	16384
	.global	__boot_stack_top
__boot_stack_top:

/* Pre-MMU / identity-window exception trap: self-contained physical handler in .boot (VMA == LMA, inside the 2 MB
 * identity block kept until a64e_entry.cpp switches to linear A64_Vectors). Uses NO stack memory and calls NO C++,
 * so it cannot double-fault on an uninitialized stack or jump to an unmapped linear address. Paints:
 *   y=0..23 red header; y=64.. ESR_EL1[31:0]; y=192.. FAR_EL1[31:0]; y=320.. ELR_EL1[31:0]
 * each as 32 MSB-left blocks (x byte offset 96 + n*128, width 20 px, gap 12 px): white=1, dark=0. */
	.section .text, "ax"
	.balign	2048
	.global	BootVectors
BootVectors:
	.rept	16
	b	boot_exc_common
	.balign	128
	.endr

boot_exc_common:
	msr	daifset, #0xf
	mrs	x28, esr_el1
	mrs	x27, far_el1
	mrs	x29, elr_el1
	/* red header bar: rows 0..23, 1080 pixels wide */
	movz	x9, #0x9d40, lsl #16
	movz	w7, #0
	movk	w7, #0xffff, lsl #16		// 0xffff0000
	mov	w10, #24
1:	mov	w11, #1080
2:	str	w7, [x9], #4
	subs	w11, w11, #1
	b.ne	2b
	subs	w10, w10, #1
	b.ne	1b

	mov	x0, x28
	mov	w1, #64
	bl	boot_paint_word
	mov	x0, x27
	mov	w1, #192
	bl	boot_paint_word
	mov	x0, x29
	mov	w1, #320
	bl	boot_paint_word
	dsb	sy
3:	wfe
	b	3b

/* inputs: x0 = 32-bit value (MSB first), w1 = start y. Clobbers x0, x4..x13 only (x28/x27/x29/x30 preserved for ret). */
boot_paint_word:
	movz	x8, #0x9d40, lsl #16
	movz	w9, #4320
	mul	w9, w1, w9
	add	x8, x8, x9			// x8 = band start row ptr
	mov	w6, #96				// byte x offset of block 0 (24 px * 4)
	mov	w4, #32
1:	ands	x5, x0, #0x80000000
	b.ne	2f
	movz	w7, #0
	movk	w7, #0xff00, lsl #16		// dark: 0xff000000
	b	3f
2:	mov	w7, #-1				// white: 0xffffffff
3:	add	x12, x8, x6
	mov	w10, #64
4:	mov	w13, #10
	movz	w14, #4320
5:	stp	w7, w7, [x12], #8		// 2 px (8 B) x 10 = 80 B = 20 px per row
	subs	w13, w13, #1
	b.ne	5b
	sub	x12, x12, #80
	add	x12, x12, x14			// next row's block start (+4320 B)
	subs	w10, w10, #1
	b.ne	4b
	add	w6, w6, #128			// next block byte offset (+32 px)
	lsl	x0, x0, #1
	subs	w4, w4, #1
	b.ne	1b
	ret
