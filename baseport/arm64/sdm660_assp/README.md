# sdm660_assp -- Qualcomm SDM660 board support (NeoSymbian AArch64 port)

SDM660 (Kryo 260: 4x Cortex-A73 derivative + 4x Cortex-A53 derivative) is **ARMv8.0-A**, not ARMv8.2-A like
SDM670/SDM845. Builds for boards using this ASSP must pass `A64_ARCH=armv8-a` (set in `athena_variant/variant.conf`)
so GCC never emits ARMv8.1 LSE atomics (`ldadd`/`swp`/`casp`) or ARMv8.2 instructions. `a64_sha256.S` is assembled
with `+sha2` but only executed after `a64_medverity.cpp` checks `id_aa64isar0_el1`.

Unlike `sdm670_assp` / `sdm845_assp`, this folder intentionally starts **without copied Pixel drivers**. Each driver
must be added only after its hardware interface is verified on the target phone. Early `athena` builds link no
storage driver (`A64BlkDev_Init` keeps its weak `KErrNotSupported` default, so local drive 0 is the internal RAM drive
`Media.IRam`), no RPMh driver (SDM660 uses RPM SMD/GLINK `rpm_requests`), and no GENI I2C driver (SDM660 I2C is BLSP/QUP
v2 `qcom,i2c-msm-v2`).

## Verified constants (KEY2 `athena`, from runtime DTB `/sys/firmware/fdt` and `/proc/iomem`)

| Block | Value | Note |
|---|---|---|
| GICv3 distributor | `0x17a00000` (size `0x10000`) | `arm,gic-v3` |
| GICv3 redistributor | `0x17b00000` (size `0x100000`) | NOT `0x17a60000` of SDM845; `redistributor-stride = 0x20000` |
| EL1 virtual timer PPI | 3 -> INTID **19** | DTB `/soc/timer` `interrupts = <1 3 ...>`; `<1 1>` sec, `<1 2>` phys |
| PSCI conduit | `smc` (`A64_PsciSmc = 1`) | CPU MPIDRs: `0x0..0x3` and `0x100..0x103` (not `cpu << 8`) |
| APSS watchdog | `0x17817000` (4 KB) | `qcom,msm-watchdog` -- different register layout from Pixel KPSS `qcom-wdt` |
| SPMI arbiter | cfg `0x0800a000`, core `0x0800f000` | channels `0x08400000..0x093fffff`, observers `0x09400000..` |
| TLMM pinctrl | `0x03000000` | SDM660 pinctrl (`pinctrl-sdm660.c`) |
| BLSP I2C (QUP v2) | I2C1 `0x0c175000` (keyboard), I2C4 `0x0c178000` (touchscreen) | `qcom,i2c-msm-v2`, driver `drivers/i2c/busses/i2c-msm-v2.c` |
| Storage hosts | SDCC1 eMMC `0x0c0c4000`, SDCC2 microSD `0x0c084000` | `sdhci-msm-v5`; microSD CD GPIO54, vreg_l5b_2p95 / vreg_l2b_2p95 |
| USB | DWC3 `0x0a80c100`, QUSB2 PHY `0x0c012000` | `ssusb@a800000` |
| Debug UART (UARTDM) | `0x0c170000` | `serial0`, `qcom,msm-uartdm` -- NOT PL011 |
| Framebuffer (cont_splash) | `0x9d400000`, splash reserved `0x2300000` (35 MiB) | `fb0` 1080x1620 (virtual 1080x3240 double buffer), stride **4352**, 32 bpp |
