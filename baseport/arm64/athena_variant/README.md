# BlackBerry KEY2 (`athena`) variant

Qualcomm SDM660 (Kryo 260, **ARMv8.0-A without PAN or LSE**), GICv3, PSCI `smc`, splash framebuffer console.
详见工作区 `docs/sdm660-port-plan.md` 与 `reference/athena-hardware.json`。

## 当前状态（P0 完成，P1 已构建验证，P2 内核骨架可编译链接）

- `specific/athena.cpp`：GICD `0x17a00000` / GICR `0x17b00000`、定时器 INTID 19、PSCI SMC、CPU MPIDR 表
  `{0x0..0x3, 0x100..0x103}`（超出 `ATHENA_CPU_LIMIT` 返回不存在的 cluster 2 `0x200`，由 `A64_CpuCount()` 的
  `AFFINITY_INFO` 探测自然截断核数）；1080×1620、**stride 4352** 的字体控制台；`nkernsa` 2 MB 块恒等映射
  （RAM 只映射 `0x80000000..0x85600000`，在 modem/wlan carve-out 之前停止；splash fb 16 MB Normal NC）。
- `A64_Restart()` 使用 PSCI `SYSTEM_RESET` (`0x84000009`)，不写任何启动原因/槽位，重启后回到正常 `boot` 分区。
  崩溃路径保留弱默认 `wfi`（把故障文字留在屏幕上供人工读取）。
- **绝不碰看门狗寄存器**：本机看门狗在 `0x17817000`，compatible 为 `qcom,msm-watchdog`（不是 Pixel 的 KPSS `qcom-wdt`），
  仅在 `A64_IoRegions` 里映射用于只读识别。
- `specific/athena_display_hw.cpp`：`NeoDisplayHw_*` 最小实现，CPU 拷贝到 splash 物理缓冲 `0x9d400000` 并做 DCache clean，
  60 Hz `NTimer` 帧边界 + 全帧 cache clean；暂不包含 MDSS/DPU/DSI 驱动。因此 `ekern` 可以链接 NeoDisplay LDD。
- **存储**：`variant_drivers()` 不含 `qcom_sdhci`、不设 `DISK_C`/`EMMC_C`/`ROFS_INSTALL`/`ROFS_INSTALL` → 弱 `A64BlkDev_Init`
  返回 `KErrNotSupported` → **仅用 `Media.IRam` RAM C:**。不接基带/GLINK/PMIC 写操作。

## `variant.conf` 环境变量

| 变量 | 默认 | 说明 |
|---|---|---|
| `DTB`（或 `ATHENA_DTB`） | 空（`make_bootimg` 时必填） | 单棵 athena DTB（`msm-id=0x13d`、`board-id=0xde000008`），例如 `reference/stock/dtb/fdt-0-221ca00.dtb`。**禁止**传 KEY2 LE（`luna`）或 3-DTB 拼接尾 |
| `ATHENA_CPU_LIMIT` | `8` | 逻辑核数上限（P2 首轮用 `1` 单核验证 GIC/timer/调度，再改 `8`） |
| `CONSOLE` | `1` | 内核日志画在屏幕上（启动初期保留，便于无 UART 调试） |
| `MKBOOT_SECOND_ADDR` | `0` | `mkboot.py` 的 `second_addr`；KEY2 自定义镜像在 `second_size=0` 时也写 `second_addr=0` |
| `A64_ARCH` | `armv8-a` | Kryo 260 是 ARMv8.0-A；脚本另有 `A64_ASM_ARCH=armv8-a+sha2`（SHA256 前会查 `ID_AA64ISAR0_EL1`） |
| `BOOT_DEFS` | 含 `-DA64_NO_PAN ...` | `A64_NO_PAN` 让 `boot.S`/`a64boot.cpp` 不发 `msr pan, #0`、不设 `SCTLR_EL1.SPAN`（本机 `/proc/cpuinfo` 无 `pan`） |

## 在 Docker 中构建（工作区根目录执行 Git Bash）

```sh
WROOT=$(cygpath -w "$PWD")
IMG=ghcr.io/neosymbian/toolchain@sha256:087179608b0aeaea9ac9940c31de05d440f2c6b32ca3fe7ec7c1c22d24a4f04b

# P2 nanokernel 测试镜像（1 核或 8 核）
MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*' docker run --rm \
  -v "$WROOT\\src\\kernel:/kernel" -v "$WROOT\\reference\\stock\\dtb:/dtb:ro" \
  -v "$WROOT\\private\\athena\\builds:/out" -w /kernel/baseport/arm64 -e BOARD=athena \
  "$IMG" sh -c 'DTB=/dtb/fdt-0-221ca00.dtb ATHENA_CPU_LIMIT=1 OUT=/out/nk1 sh tools/build-kernel.sh &&
                DTB=/dtb/fdt-0-221ca00.dtb OUT=/out/nk8 sh tools/build-kernel.sh'

# P2 纯内核 ekern（RAM C:，无用户 ROM，secondary 为 AArch32 测试程序）
MSYS_NO_PATHCONV=1 MSYS2_ARG_CONV_EXCL='*' docker run --rm \
  -v "$WROOT\\src\\kernel:/kernel" -v "$WROOT\\reference\\stock\\dtb:/dtb:ro" \
  -v "$WROOT\\private\\athena\\builds:/out" -w /kernel/baseport/arm64 -e BOARD=athena \
  "$IMG" sh -c 'USERSIDE=0 DTB=/dtb/fdt-0-221ca00.dtb OUT=/out/ek-u0 sh tools/build-ekern.sh'
```

产物默认在挂载的 `/out/.../boot.img`（Android header v0，page 4096，`kernel_addr=0x8000`，`second_addr=0`）。

### 完整 UI（`USERSIDE=1 ROFS=ramdisk`）的容量注意

代码上 `USERSIDE=1 ROFS=ramdisk ATHENA_CPU_LIMIT=1` 已验证能编译链接，**但默认 2010 用户 ROM 的未压缩 `rofs.img`
约 97.3 MB**，打出的 `boot.img` 约 **99.2 MB，超过 KEY2 `recovery` 分区 67,104,768 B（64 MiB）上限**，不能直接刷入。
后续上 UI 前必须在 `build-userrom.sh` 的 ROFS 拆分里裁剪集合（例如去掉约 58 MB 的浏览器引擎及非必需大文件，把 ROFS
压到约 < 50 MB），或者走方案 6 的 SD 卡 ROFS 路线（先通过 S0/S1 只读测试）。

## 启动方式（重要）

KEY2 原厂 ABL **不支持 `fastboot boot`**。P1/P2 镜像进入真机的可行路径见 `probes/README.md` 与
`docs/sdm660-port-plan.md` §2.2：只通过 `recovery`（原厂 ABL + `reboot recovery`，或已验证的 k2fb RAM 补丁 ABL
`fastboot flash recovery` + `fastboot oem get-flash-status`）临时运行，**不写 `boot`（LineageOS 保持不动）**，
事后用 `private/athena/p0/backup/recovery.img` 恢复原 recovery。
