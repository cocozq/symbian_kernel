# KEY2 (athena) P1 早期硬件探针

独立于 EKA2 内核的裸 AArch64 / AArch32 探针，用于在写任何完整内核前确认：BL 加载交接、`CurrentEL`、
cont_splash 显示输出、MPIDR、以及 64 位内核退到 32 位 EL0 用户代码（Symbian 2010 用户侧的执行前提）。

## 探针与颜色约定

| 镜像 | 屏幕颜色 | 含义 |
|---|---|---|
| `probe-a64.img` | 全屏**绿**（EL1）或**青**（EL2），其他 EL 为黄 | AArch64 代码运行且能写 `0x9d400000`；顶部 16 个 16×16 方格显示 `MPIDR_EL1[15:0]`（白=1，深蓝灰=0），bits 0..7 为 Aff0，bits 8..15 为 Aff1。本机 4 小核应看到第 0–3 格为白（bit0–3）或对应启动核 MPIDR |
| `probe-a64-reset.img` | 同上，约 10 秒后自动 PSCI `SYSTEM_RESET` (`0x84000009`) 重启 | 自复位版本：不写 boot reason，重启后 ABL 正常引导 `boot`（LineageOS）。若 SMC 失败返回则**全屏红**并停机 |
| `probe-el0.img` | 全屏**蓝**（顶部曾有 1 行绿的瞬间痕迹，随即被蓝色覆盖） | EL1 装好 `VBAR_EL1` 向量表后 `eret` 到 AArch32 EL0（`SPSR=0x1d0`），32 位 ARM 代码成功涂满蓝屏并死循环 |
| 任何探针异常 | **红** | 进入 EL1 异常向量（同步异常、IRQ、FIQ、SError）→ 说明该阶段发生异常；**黑屏不等于没跑**（例如 LCD 背光/持续刷新被关） |

所有像素填充都通过 `movz`+`movk` 完整加载 `FB_BASE=0x9d400000` 和 `FB_BYTES=4320*1620=0x6ac800`（不按 64 KiB 截断，
长度经过汇编期 `.if` 检查：`>0`、4 字节对齐、`<= 0x2300000` 保留区）。`FB_STRIDE` 默认 **4320 B**（ABL splash 实际扫描行距，
真机几何校准实测；Linux `fb0` 自身表面的 4352 行距不适用）。`probe-a64` 的 16 个 MPIDR 方格位于第 8 行起、
X=`16 + idx*24` px（每个 16×16 px），行距严格按 `FB_STRIDE` 字节步进（单位 bug 已修复并通过 QEMU 像素断言）。

## 构建（Docker 内，传入单棵 athena DTB）

```sh
DTB=/path/to/fdt-0-221ca00.dtb sh build.sh
```

脚本使用 `aarch64-linux-gnu-gcc-14` + `aarch64-linux-gnu-ld -Ttext=0` + `objcopy -O binary`，以及
`arm-none-eabi-as -march=armv7-a` 汇编 32 位部分；再调用 `mkboot.py` 生成 header v0 镜像并运行
`verify_probes.py`（检查 `ANDROID!`、page 4096、`kaddr=0x8000`、`taddr=0x100`、`second_size=second_addr=0`、
gzip `Image` 头 `ARMd`/`text_offset=0x80000`/`image_size`、追加未压缩 DTB 的 `totalsize` 恰好等于 gzip 尾余量、
`msm-id` 含 `317`、`board-id[0] == 0xde000008`）。

输出在 `out/`（已 gitignore）：
- `probe-a64.img`、`probe-a64-reset.img`、`probe-el0.img`（默认 `RESET_SECS=10`，可改环境变量）。
- 本批次已验证产物与 SHA-256 另存于工作区 `private/athena/p1-images/`（不入库）。

## QEMU 像素级验证（已通过）

`python3 test_qemu.py` 在容器内用 `/opt/neoqemu/bin/qemu-system-aarch64`（QEMU 11.1.2）以 `FB_BASE=0x41000000`
重编同一份 `a64.S` / `el0.S` / `el0_a32.S`，通过 QMP 单连接 `stop` + `pmemsave` 抓帧缓冲并断言像素：
- `-cpu cortex-a53`（默认 EL1）：绿色 + 方格 0 为深蓝灰（bit0=0）；
- `virtualization=on`（EL2）：青色；
- `probe-el0`：第 100 行、末像素和 (0,0) 均为蓝色（证明 AArch32 EL0 确实运行完整个帧，未落入红色异常分支）。

## 上真机规则（严格遵守 §2.2）

1. 原厂 ABL **没有 `fastboot boot`**（静态核对 + **2026-12-25 本机实测**：下载 `OKAY` 后返回
   `FAILED (remote: unknown command)`，零写入）。本机实测 `getvar`：`product=bbf100cnchina`、
   `max-download-size=536870912`、`unlocked=no`、`secure=yes`（与 `devinfo[0x90]=1` 不同，原生 `flash` 可能被拒）。
   **禁止因为 `fastboot boot` 失败就去刷 `boot` 或切槽。**
2. 可选非 `boot` 路径（都需用户明确确认并联网/USB 稳定）：
   - **路径 R1（原厂恢复入口，无解锁 exploit）**：把 `probe-a64-reset.img` 写入 `recovery`
     （`fastboot flash recovery probe-a64-reset.img` 或 root 下 `dd`，`recovery` 实际容量 67,104,768 B），
     然后 `fastboot reboot` / `adb reboot recovery` 进入 recovery 引导 → 绿屏 10 秒 → 自动 PSCI 重启回 LineageOS。
     本机 `devinfo` 已解锁、`recoverysig` 与 `bootsig` 全零，原厂校验大概率允许；若失败再走路径 R2。
   - **路径 R2（已验证的 k2fb 临时补丁 ABL）**：用 k2fb / `bb_key2_unlocker.py` 把打过补丁的 ABL 载入 RAM
     （不写 ABL 分区），`fastboot flash recovery <img>` 后 `fastboot oem get-flash-status`（跳到 `0x1610`
     `LinuxLoaderEntry`）立即从 recovery 启动探针。k2fb 现成脚本均验证过该流程能启动刷到 `recovery` 的镜像。
3. **绝不写 `boot` 分区**（`mmcblk0p23` 上的 LineageOS 不动），**绝不碰 `bootsig`/`recoverysig`/`devinfo`/`vbmeta`**。
   试验完成后，用 `private/athena/p0/backup/recovery.img`（SHA-256 `3b6e9e03...8176`）写回 `recovery` 恢复原恢复模式。
   建议顺序：`probe-a64.img`（人工看绿屏/MPIDR 后手动长按电源）或 `probe-a64-reset.img`（10 秒自动回系统）→
   `probe-el0.img`（蓝屏验证 32 位 EL0）。若 10 秒自动复位版本不稳定，优先用非 reset 版本配合肉眼确认。

## 真机验证记录（2026-12-25，本机 KEY2 已通过 P1）

1. **零写入探测**：`adb reboot bootloader` 进原厂 ABL，`fastboot boot probe-a64-reset.img` 下载 `OKAY` 后返回
   `FAILED (remote: unknown command)`，零写入。实测 `getvar product` = `bbf100cnchina`，`unlocked=no`、`secure=yes`，
   `max-download-size=536870912`；k2fb stage1 显示 `Insecure: false`、固件 `ACQ160`、硬件 `bbf100 cn/china`。
2. **`probe-a64-reset.img`（路径 R2）**：
   - 在本地工作目录（含 `k2fb.exe`、其自带 `fastboot.exe`、`160`、`575`）依次执行：
     `k2fb`（退出码 `ver=160`）→ `fastboot reboot-bootloader` → 等 8s → `k2fb 160` →
     `fastboot -s <serial> flash recovery probe-a64-reset.img`（`OKAY`）→ `fastboot -s <serial> oem get-flash-status`。
   - `oem get-flash-status` 报 `status read failed (Too many links)` 属正常（跳转到 `0x1610` 时 USB 断开）。
   - **结果**：用户肉眼确认绿/青屏画面并自动重启；约 35–40 秒后 ADB 回来，随后 `sys.boot_completed=1`，正常进入原 `boot` 分区的 LineageOS。
3. **`probe-el0.img`（路径 R2）**：
   - 同样流程刷 `probe-el0.img` 到 `recovery` 并触发。触发后 10s 手机不在 ADB/fastboot（裸机自旋，无 USB）。
   - **结果**：用户确认全屏**纯蓝**——32 位 AArch32 EL0 代码成功执行并涂满 `0x6b9400` 字节屏幕，无异常。
   - 蓝屏为死循环自旋（`b .`），需**长按电源 12–15s** 强制关机/重启（若彻底断电关机，再短按一下电源开机）；手动重启后正常回到 LineageOS ADB（`athena`）。
4. **收尾恢复**：两个 P1 探针验证后，再次走 k2fb R2 将 `private/athena/p0/backup/recovery.img`（67,104,768 B，SHA-256
   `3b6e9e03d941098f9bff4c51a497ce32be0324a69ffbb40934188e6286048176`）`flash recovery` 写回（**不运行 `get-flash-status`**，
   改用 `fastboot reboot` 回正常 `boot`）。手机 40 秒内重启完成并 `sys.boot_completed=1`。`boot` 分区全程未写。
