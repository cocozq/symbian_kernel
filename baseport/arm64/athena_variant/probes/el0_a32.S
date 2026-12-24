// AArch32 EL0 user-mode code for probe-el0: paint FB_BYTES of the framebuffer blue, then spin
// (no WFE at EL0: it could trap back to EL1 depending on CNTKCTL/HCR settings).
#include "fb.h"

	.if FB_BYTES <= 0
	.error "FB_BYTES must be positive"
	.endif
	.if (FB_BYTES & 3) != 0
	.error "FB_BYTES must be a multiple of 4"
	.endif

	.arm
	.text
	.globl _start
_start:
	movw	r1, #(FB_BASE & 0xffff)
	movt	r1, #((FB_BASE >> 16) & 0xffff)
	movw	r2, #(COLOR_A32 & 0xffff)
	movt	r2, #((COLOR_A32 >> 16) & 0xffff)
	movw	r3, #(FB_BYTES & 0xffff)
	movt	r3, #((FB_BYTES >> 16) & 0xffff)
1:	str	r2, [r1], #4
	subs	r3, r3, #4
	bne	1b
	dsb	sy
2:	b	2b
