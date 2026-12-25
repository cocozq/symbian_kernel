# BlackBerry KEY2 (`athena`) variant

Qualcomm SDM660 (Kryo 260, **ARMv8.0-A without PAN or LSE**), GICv3, PSCI `smc`, splash framebuffer console.
详见工作区 `docs/sdm660-port-plan.md` 与 `reference/athena-hardware.json`。

## 当前状态（P0/P1 真机通过，P2 单核 `nkernsa` 冒烟真机通过）

- **P2 单核 `nkernsa` 真机通过（2026-12-25）**：`ATHENA_CPU_LIMIT=1`、`NKSA_MAIN=select NKSA_TESTS="sem dfcquick"`（`basic` 硬编码 CPU1/SMP 线程组、`ipi` 用 Group 0 SGI，故单核集不含这两项），结果 `Tests Completed`、`FAIL 0`、`nkernsa finished, failures: 0x0`。平台层通过 `A64_MmioTimerBase`（默认 0 不影响其他板）选 MMIO TVAL 定时器，tick 中断经 `Gicv3_EnableSpi` 路由到 CPU0。

- `specific/athena.cpp`：GICD `0x17a00000` / GICR `0x17b00000`、系统 tick 用内存映射定时器 `timer@17920000` 帧 0
  物理定时器（SPI INTID 40，`A64_MmioTimerBase=0x17921000`；k2fb 路径以 NS EL1 进入且 `DS=0`，PPI 19 与 SGI 属 Secure
  Group 0，`GICR_IGROUPR0` 对 NS RAZ/WI 无法开启；`Gicv3_InitDist` 先写 `ARE` 等 RWP 再写 `EnableGrp1NS`）、PSCI SMC、CPU MPIDR 表
  `{0x0..0x3, 0x100..0x103}`（超出 `ATHENA_CPU_LIMIT` 返回不存在的 cluster 2 `0x200`，由 `A64_CpuCount()` 的
  `AFFINITY_INFO` 探测自然截断核数）；1080×1620、**stride 4320 B**（1080 px×4，无填充；由几何校准探针实测 ABL splash 扫描行距）的字体控制台；`nkernsa` 2 MB 块恒等映射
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

## P2 单核 nkernsa 上机前静态审查结论（2026-12-25，通过）

- **装载地址**：`KERNEL_BASE=0x80080000` 与 `mkboot.py` 封装下 ABL 解压装载位置一致（P1 探针已验证同封装在 `0x1610` 正常起跳）。
  若地址不符，`boot.S` 的 `load_mismatch` 会涂**品红 `0xffff00ff`** 停机（可一眼区分，不会乱写内存）。
- **入口 EL**：`boot.S` 同时处理 EL1 直启与 EL2 入口（EL2 配置 `hcr_el2.RW`/`cnthctl_el2`/`cptr_el2` 后 `eret` 到 EL1h）。
- **MMU 映射与栈/堆**（`nkernsa` 恒等映射，`A64_IoWindow=0`）：
  - GIC `0x17a00000` 2 MB 映射为 MAIR[0]=Device-nGnRnE（`mair_el1=0x44FF00`），PPI/SPI 访问落在该区间；
  - RAM 只映射 `0x80000000..0x85600000`（WB + inner shareable，块描述符 bit0=1、bit1=0、AF 置位，代码区可执行），覆盖内核 `.text/.bss`、启动栈（16 KB）及 `0x84000000` 的 16 MB 测试堆，在 `0x85600000` modem/wlan carve-out 之前停止；
  - splash `0x9d400000` 映射 16 MB Normal NC（MAIR[2]=`0x44`），与字体控制台 `KFb` 一致；
  - 不读取 DTB 内容（只打印 x0 地址值），因此 DTB 落在低地址未映射页也不会解引用故障；`brk #0x1234` 向量自测在 MMU 开启前执行，`A64_ExceptionDispatch` 对 `esr` EC=`0x3C`、imm=`0x1234` 递增 ELR 4 正常返回。
- **GIC / Timer / PSCI**：`Gicv3_InitCpu` 从 `A64_Io(0x17b00000)` 按 `0x20000` 步长扫描 `GICR_TYPER[63:32]` 匹配 `A64_Mpidr()` 打包值
  （`Aff3:Aff2:Aff1:Aff0`，与 TYPER[63:32] 布局一致），并处理 `Last` 位防越界；开启 `GICR_WAKER` 唤醒、SGI 0–7（优先级 `0x80`）
  与 PPI `19`（优先级 `0xA0`）、`ICC_SRE_EL1.SRE`、`ICC_PMR_EL1=0xFF`、`ICC_IGRPEN1_EL1=1`。定时器用 CNTV（`cntv_cval_el0`/`cntv_ctl_el0`）；
  `Hw_Init3` 自带 20 ms 滴答自检（屏幕打印 `tick ok: N ticks in 20 ms` 或 `NO TICKS`）。PSCI 走 `A64_PsciSmc=1`（`smc #0`）。
- **单核限制确实生效**：`Hw_InitAPs()` 不查 `A64_CpuCount()`，而是对 `cpu=1..KMaxCpus` 直接调 PSCI `CPU_ON(A64_CpuMpidr(cpu))`；
  `ATHENA_CPU_LIMIT=1` 使 `A64_CpuMpidr(1)=0x200`（不存在的 cluster 2），ATF 回 `-2` 后循环立即退出并打印 `PSCI CPU_ON(1) = -2: 1 CPU(s)`，`NumberOfCpus()` 保持 1。
- **测试集选择**：避开硬编码多核配对（`DoRWTest(..., 0, 1)`）的 `skm`/`skmgrp`/`skmpar`，冒烟组用
  `NKSA_MAIN=select NKSA_TESTS="sem ipi basic dfcquick"`（`sem`/`basic`/`dfcquick` 均按 `NumberOfCpus()` 循环，`ipi` 的 CPU 掩码在 1 核时为 `1`）。
- **收尾与恢复**：`A64_HoldResults=1`，`__finish()` 汇总后 `wfi` 常驻屏幕（顶行状态栏显示 `秒数 lines 总数 FAIL 数 | 当前测试`），
  无看门狗写操作。看完屏幕后手动长按电源 12–15s 回 LineageOS；随后用 k2fb R2 把 `recovery.img` 备份写回并 `fastboot reboot`。
- **已验证冒烟镜像**：`ATHENA_CPU_LIMIT=1 NKSA_MAIN=select NKSA_TESTS="sem ipi basic dfcquick"` 构建的 `boot.img` 大小 446,464 B，
  代码段 LSE/PAN 为 0，SHA-256 `bf06ad76aa2cc14b9ba1c74145527425168207ed2a42029f4bb7f8ed768f1ff6`（副本存于 `private/athena/p2-images/`）。

## 显示几何真机标定（2026-12-25，修正 stride 4352 → 4320）

- **现象**：首版 stride 4352 的 `nkernsa` 经加固 k2fb 真正执行后，屏幕蓝条位置/颜色正确但文字呈斜向梳状花屏。
- **标定方法**：临时裸探针向 `[0x9d400000, +0x6b9400)` 写入全屏循环 8 色带（每条 `0x22000` B）+ 8 条按 4352 行距画的白色细竖条
  + 4 个不同高度的彩色方块，保持 120 s 后 PSCI `SYSTEM_RESET` 回 LineageOS，拍摄屏幕做透视校正分析。
- **结论**：像素格式 `0xAARRGGBB`（32 bpp）与基址 `0x9d400000` 正确；ABL `DisplayDxe` 的持续开屏扫描行距为 **4320 B（1080 px×4）**，
  不是 Linux fb0 对其自身表面报告的 4352 B。实测按 4352 写入的竖直元素斜率 `dX/dY = +8.00 px/行`（恰为 `(4352-4320)/4`），
  8 色带周期 `0x110000/4320 = 257.93` 行，4 个方块的斜移带位置全部吻合。
- **修改**：`A64_FbStride`/`KFbStride` 改为 `4320`，同步 `athena_display_hw.cpp`；P1 `probes/` 默认 `FB_STRIDE=4320`，
  并修复 `a64.S` MPIDR 方块偏移把字节行距又乘 4 的单位 bug（现方格为第 8 行、X=`16+i*24` px，QEMU 像素测试含边界断言通过）。
- **构建配置不变的安全要点**：k2fb 有概率因未失效的 L1 I-cache 未命中 `0x1aa8` 补丁（此时 ABL 走 Mission Mode 直接启动 LOS，
  不会执行我们的镜像），自动重试即可；探针/测试镜像未命中不会执行。上机后务必核对 `blog` 或启动计时/uptime 确认真的跑进了镜像。

## 启动方式（重要）

KEY2 原厂 ABL **不支持 `fastboot boot`**。P1/P2 镜像进入真机的可行路径见 `probes/README.md` 与
`docs/sdm660-port-plan.md` §2.2：只通过 `recovery`（原厂 ABL + `reboot recovery`，或已验证的 k2fb RAM 补丁 ABL
`fastboot flash recovery` + `fastboot oem get-flash-status`）临时运行，**不写 `boot`（LineageOS 保持不动）**，
事后用 `private/athena/p0/backup/recovery.img` 恢复原 recovery。
