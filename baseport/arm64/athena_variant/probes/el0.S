// probe-el0 for BlackBerry KEY2 (athena): AArch64 EL1 stub that drops to AArch32 EL0 user code (el0_a32.S).
// Blue = 32-bit EL0 user code executed and painted the framebuffer (Symbian's 2010 user side can run unchanged).
// Red = an exception was taken to EL1 (AArch32 EL0 unsupported or faulting). Cyan = SMC to EL3 failed / wrong path.
#include "fb.h"
#define COLOR_FAIL 0xffff0000

	.if FB_BYTES <= 0
	.error "FB_BYTES must be positive"
	.endif
	.if (FB_BYTES & 3) != 0
	.error "FB_BYTES must be a multiple of 4"
	.endif
	.if FB_BYTES > FB_REGION_BYTES
	.error "FB_BYTES exceeds the splash framebuffer reserved region"
	.endif

	.text
	.globl _start
_start:
	b	code			// code0
	.long	0			// code1
	.quad	0x80000			// text_offset
	.quad	_end - _start		// image_size
	.quad	0xa			// flags
	.quad	0, 0, 0
	.ascii	"ARM\x64"
	.long	0

code:
	// Do not touch CPACR/FP: el0_a32 uses integer registers only. Mask interrupts and set vectors.
	msr	daifset, #0xf
	adr	x0, vectors
	msr	vbar_el1, x0
	isb
	// Paint a thin green strip at the very top first (row 0 only): visible proof EL1 ran before eret.
	movz	x1, #(FB_BASE & 0xffff)
	movk	x1, #((FB_BASE >> 16) & 0xffff), lsl #16
	movz	w2, #0xff00
	movk	w2, #0xff00, lsl #16		// 0xff00ff00 green
	movz	x3, #FB_STRIDE		// one line in bytes (4320, multiple of 4 and < 65536)
1:	str	w2, [x1], #4
	subs	x3, x3, #4
	b.ne	1b
	dsb	sy

	adr	x0, user32
	msr	elr_el1, x0
	mov	x0, #0x1d0			// SPSR: M[4]=1 (AArch32), M[3:0]=0000 (USR), T=0 (ARM state), A/I/F masked
	msr	spsr_el1, x0
	isb
	eret

fail:	// any synchronous IRQ/FIQ/SError taken to EL1: paint red and stop
	movz	x1, #(FB_BASE & 0xffff)
	movk	x1, #((FB_BASE >> 16) & 0xffff), lsl #16
	movz	w2, #(COLOR_FAIL & 0xffff)
	movk	w2, #((COLOR_FAIL >> 16) & 0xffff), lsl #16
	movz	x3, #(FB_BYTES & 0xffff)
	movk	x3, #((FB_BYTES >> 16) & 0xffff), lsl #16
2:	str	w2, [x1], #4
	subs	x3, x3, #4
	b.ne	2b
	dsb	sy
3:	wfe
	b	3b

	.balign	2048			// VBAR_EL1 alignment requirement: 2 KB
vectors:
	.rept	16
	b	fail
	.balign	128
	.endr

	.balign	4
user32:
	.incbin	"out/el0_a32.bin"
_end:
