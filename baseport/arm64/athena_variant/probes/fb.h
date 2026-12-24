// Continuous-splash framebuffer of this KEY2 (athena, Synaptics panel):
// runtime DTB /reserved-memory/splash_region@9d400000 (reg 0x9d400000, size 0x2300000 = 35 MiB),
// fb0 stride = 4352 B (1080 px row padded to 4352), 32 bpp a8r8g8b8, physical panel 1080x1620 (virtual 1080x3240).
#ifndef ATHENA_FB_H
#define ATHENA_FB_H
#ifndef FB_BASE
#define FB_BASE   0x9d400000
#endif
#ifndef FB_STRIDE
#define FB_STRIDE 4352
#endif
#ifndef FB_W
#define FB_W      1080
#endif
#ifndef FB_H
#define FB_H      1620
#endif
#ifndef FB_REGION_BYTES
#define FB_REGION_BYTES 0x2300000
#endif
#ifndef FB_BYTES
#define FB_BYTES  (FB_STRIDE * FB_H)	/* 7,050,240 B = 0x6b9400: exactly one visible frame, well inside the 35 MB region */
#endif
#define COLOR_A64  0xff00ff00		/* green: AArch64 code running, entered at EL1 */
#define COLOR_EL2  0xff00ffff		/* cyan:  AArch64 code running, entered at EL2 */
#define COLOR_UNK  0xffffff00		/* yellow: unexpected CurrentEL */
#define COLOR_FAIL 0xffff0000		/* red: exception came back to our EL1 vectors */
#define COLOR_A32  0xff0000ff		/* blue: AArch32 EL0 user code painted the screen */
#endif
