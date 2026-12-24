#!/bin/sh
# build.sh -- build KEY2 (athena) P1 probes inside the NeoSymbian Docker toolchain image (GCC cross tools, no clang).
# Usage (inside container, with kernel repo mounted at /kernel and athena DTB at /athena.dtb):
#   DTB=/athena.dtb sh /kernel/baseport/arm64/athena_variant/probes/build.sh
# Env: DTB (required: single athena DTB, board-id 0xde000008), FB_BASE/FB_BYTES optional overrides,
#      RESET_SECS default 10 (for probe-a64-reset.img).
set -eu
cd "$(dirname "$0")"
HERE=$(pwd)
BSP=$(cd "$HERE/../.." && pwd)
DTB=${DTB:?set DTB to the single athena DTB (reference/stock/dtb/fdt-0-221ca00.dtb)}

X64=${CROSS64:-aarch64-linux-gnu-}
GCC64=$(command -v "${X64}gcc-14" || command -v "${X64}gcc")
LD64=${X64}ld
OBJCOPY64=${X64}objcopy
AS32=$(command -v arm-none-eabi-as)
LD32=$(command -v arm-none-eabi-ld)
command -v "$LD64" >/dev/null 2>&1 && command -v "$LD32" >/dev/null 2>&1 && [ -n "$AS32" ] \
	|| { echo "cross tools missing (LD64=$LD64 LD32=$LD32 AS32=$AS32)"; exit 2; }

export MKBOOT_SECOND_ADDR=${MKBOOT_SECOND_ADDR:-0}
FB_BASE=${FB_BASE:-0x9d400000}
FB_STRIDE=${FB_STRIDE:-4352}
FB_H=${FB_H:-1620}
FB_BYTES=${FB_BYTES:-$((FB_STRIDE * FB_H))}
FB_FLAGS="-DFB_BASE=$FB_BASE -DFB_STRIDE=$FB_STRIDE -DFB_H=$FB_H -DFB_BYTES=$FB_BYTES"

# Fail fast on invalid framebuffer parameters before assembling anything.
python3 - "$FB_BASE" "$FB_STRIDE" "$FB_BYTES" <<'PY'
import sys
base, stride, size = (int(x, 0) for x in sys.argv[1:4])
assert size > 0 and size % 4 == 0, "FB_BYTES must be positive and a multiple of 4"
assert size <= 0x2300000, "FB_BYTES exceeds the 35 MiB splash region"
PY

mkdir -p out

asm64() { # src, obj, binary, extra defs...
	src=$1; obj=$2; bin=$3; shift 3
	elf="$obj.elf"
	"$GCC64" -c -x assembler-with-cpp -I. $FB_FLAGS "$@" "$src" -o "$obj"
	"$LD64" -Ttext=0 -e _start -o "$elf" "$obj"
	"$OBJCOPY64" -O binary "$elf" "$bin"
}

# 1. probe-a64 (green at EL1 / cyan at EL2, MPIDR squares, halt)
asm64 a64.S out/a64.o out/a64.Image
gzip -9nc out/a64.Image > out/a64.Image.gz
python3 -I "$BSP/tools/mkboot.py" out/a64.Image.gz "$DTB" out/probe-a64.img

# 2. probe-a64-reset: same image, then after RESET_SECS seconds PSCI SYSTEM_RESET back to normal boot (nothing flashed)
RESET_SECS=${RESET_SECS:-10}
asm64 a64.S out/a64-reset.o out/a64-reset.Image "-DPROBE_RESET_SECS=$RESET_SECS"
gzip -9nc out/a64-reset.Image > out/a64-reset.Image.gz
python3 -I "$BSP/tools/mkboot.py" out/a64-reset.Image.gz "$DTB" out/probe-a64-reset.img

# 3. probe-el0 (EL1 AArch64 stub erets into AArch32 EL0 user code; blue pass / red exception)
"$GCC64" -E -x assembler-with-cpp -P -I. $FB_FLAGS el0_a32.S > out/el0_a32.s
"$AS32" -march=armv7-a out/el0_a32.s -o out/el0_a32.o
"$LD32" -Ttext=0 -e _start out/el0_a32.o -o out/el0_a32.elf
arm-none-eabi-objcopy -O binary out/el0_a32.elf out/el0_a32.bin
asm64 el0.S out/el0.o out/el0.Image
gzip -9nc out/el0.Image > out/el0.Image.gz
python3 -I "$BSP/tools/mkboot.py" out/el0.Image.gz "$DTB" out/probe-el0.img

# Host-side package + ISA verification (pure python; objdump run only if available)
python3 -I verify_probes.py out/probe-a64.img out/probe-a64-reset.img out/probe-el0.img

echo "Built KEY2 P1 probes in $HERE/out (FB_BASE=$FB_BASE FB_BYTES=$FB_BYTES, DTB=$(basename "$DTB"))"
