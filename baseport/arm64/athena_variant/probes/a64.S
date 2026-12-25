// probe-a64 for BlackBerry KEY2 (athena): arm64 Image that paints the splash framebuffer green (EL1) or cyan (EL2),
// draws 16 binary indicator squares for MPIDR_EL1[15:0] (bits 0..7 Aff0, bits 8..15 Aff1: white = 1), then halts.
// Built with -DPROBE_RESET_SECS=N it also waits N seconds on the arch counter and calls PSCI SYSTEM_RESET
// (SMC #0, function 0x84000009): nothing was flashed and no boot reason was written, so ABL then boots normal boot
// (LineageOS). If SMC returns (failure), it paints red and halts.
#include "fb.h"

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
	.quad	0x80000			// text_offset: 0x80080000 - 0x80000000 (verified on this KEY2)
	.quad	_end - _start		// image_size
	.quad	0xa			// flags: LE, 4K pages, load anywhere
	.quad	0, 0, 0
	.ascii	"ARM\x64"
	.long	0

code:
	mrs	x9, CurrentEL
	lsr	x9, x9, #2
	cmp	x9, #1
	b.eq	at_el1
	cmp	x9, #2
	b.eq	at_el2
	movz	w2, #(COLOR_UNK & 0xffff)
	movk	w2, #((COLOR_UNK >> 16) & 0xffff), lsl #16
	b	fill
at_el1:
	movz	w2, #(COLOR_A64 & 0xffff)
	movk	w2, #((COLOR_A64 >> 16) & 0xffff), lsl #16
	b	fill
at_el2:
	movz	w2, #(COLOR_EL2 & 0xffff)
	movk	w2, #((COLOR_EL2 >> 16) & 0xffff), lsl #16

fill:	// full 64-bit address load: no 64 KiB alignment truncation
	movz	x1, #(FB_BASE & 0xffff)
	movk	x1, #((FB_BASE >> 16) & 0xffff), lsl #16
	movz	x3, #(FB_BYTES & 0xffff)
	movk	x3, #((FB_BYTES >> 16) & 0xffff), lsl #16
1:	str	w2, [x1], #4
	subs	x3, x3, #4
	b.ne	1b
	dsb	sy

	// MPIDR indicator squares: x19 = fb base, x20 = MPIDR_EL1, x21 = bit mask, x22 = bit index
	movz	x19, #(FB_BASE & 0xffff)
	movk	x19, #((FB_BASE >> 16) & 0xffff), lsl #16
	mrs	x20, mpidr_el1
	movz	x21, #1
	movz	x22, #0
sq_loop:
	tst	x20, x21
	movz	w23, #0x2040
	movk	w23, #0xff20, lsl #16		// slate = bit 0
	movz	w24, #0xffff
	movk	w24, #0xffff, lsl #16		// white = bit 1
	csel	w23, w24, w23, ne

	lsl	x27, x22, #4			// idx * 16
	lsl	x28, x22, #3			// idx * 8 -> idx * 24 px spacing
	add	x27, x27, x28
	lsl	x27, x27, #2			// horizontal byte offset = idx * 24 px * 4 B
	movz	x26, #(8 * FB_STRIDE + 64)	// row 8 in bytes + x=16 px * 4 B (34624 < 65536 at stride 4320)
	add	x26, x26, x27			// byte offset of square top-left
	add	x26, x19, x26			// byte address
	movz	w28, #FB_STRIDE			// row pitch in bytes (4320 < 65536)
	movz	x30, #16			// 16 rows
sq_row:
	mov	x14, x26
	movz	x15, #16
sq_px:	str	w23, [x14], #4
	subs	x15, x15, #1
	b.ne	sq_px
	add	x26, x26, x28
	subs	x30, x30, #1
	b.ne	sq_row

	lsl	x21, x21, #1
	add	x22, x22, #1
	cmp	x22, #16
	b.ne	sq_loop
	dsb	sy

#ifdef PROBE_RESET_SECS
	mrs	x24, cntfrq_el0
	movz	x25, #PROBE_RESET_SECS
	mul	x24, x24, x25			// counter ticks to wait
	mrs	x26, cntvct_el0
	add	x24, x24, x26			// deadline
2:	mrs	x26, cntvct_el0
	cmp	x26, x24
	b.hs	3f
	yield
	b	2b
3:	movz	x0, #9
	movk	x0, #0x8400, lsl #16		// PSCI SYSTEM_RESET
	smc	#0
	// SMC returned -> failed: repaint red so the failure is visible on screen
	movz	x1, #(FB_BASE & 0xffff)
	movk	x1, #((FB_BASE >> 16) & 0xffff), lsl #16
	movz	w2, #(COLOR_FAIL & 0xffff)
	movk	w2, #((COLOR_FAIL >> 16) & 0xffff), lsl #16
	movz	x3, #(FB_BYTES & 0xffff)
	movk	x3, #((FB_BYTES >> 16) & 0xffff), lsl #16
4:	str	w2, [x1], #4
	subs	x3, x3, #4
	b.ne	4b
	dsb	sy
#endif
halt:	wfe
	b	halt
_end:
