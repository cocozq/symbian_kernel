#!/usr/bin/env python3
"""test_qemu.py -- execute the REAL probe assembly (a64.S, el0.S + el0_a32.S) under QEMU aarch64 and verify pixels.

Runs inside the NeoSymbian toolchain image (/opt/neoqemu/bin/qemu-system-aarch64).
Each probe is assembled with FB_BASE=0x41000000 (plain RAM inside QEMU virt's 512 MB @ 0x40000000), booted via
-kernel (raw Image with Linux header, NOT gzip, since QEMU -kernel takes uncompressed arm64 Image), run briefly,
stopped via QMP (single persistent socket), and its framebuffer region dumped with pmemsave. Assertions check both
the fill color and the MPIDR indicator squares (white vs slate) for a64.S, and blue fill for el0.S (AArch32 EL0 code).
"""
import json
import shlex
import socket
import struct
import subprocess
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
QEMU = "/opt/neoqemu/bin/qemu-system-aarch64"
OUT = HERE / "out" / "qemu-test"
GCC64 = "aarch64-linux-gnu-gcc-14"
LD64 = "aarch64-linux-gnu-ld"
OBJCOPY64 = "aarch64-linux-gnu-objcopy"
FB_BASE = 0x41000000
FB_STRIDE = 4320
FB_BYTES = FB_STRIDE * 1620


def run(cmd, cwd=HERE):
    r = subprocess.run(cmd, cwd=str(cwd), capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"{' '.join(cmd)}\n{r.stdout}\n{r.stderr}")
    return r.stdout


def qmp_expect(f):
    while True:
        line = f.readline()
        if not line:
            raise RuntimeError("QMP socket closed before response")
        msg = json.loads(line)
        if "return" in msg or "error" in msg:
            if "error" in msg:
                raise RuntimeError(f"QMP error: {msg}")
            return msg


def boot_and_dump(name: str, image: Path, fb_dump: Path, machine: str, cpu: str, port: int) -> None:
    err_path = str(image) + f".{name}.qemu.stderr"
    with open(err_path, "w") as ef:
        proc = subprocess.Popen(
            [QEMU, "-machine", machine, "-cpu", cpu, "-m", "512M", "-smp", "2", "-display", "none",
             "-serial", "null", "-monitor", "none", "-qmp", f"tcp:127.0.0.1:{port},server=on,wait=off",
             "-kernel", str(image)],
            stdout=subprocess.DEVNULL, stderr=ef,
        )
        try:
            deadline = time.time() + 15
            s = None
            while s is None:
                if proc.poll() is not None:
                    raise RuntimeError(f"QEMU exited early rc={proc.returncode}: {Path(err_path).read_text()}")
                try:
                    s = socket.create_connection(("127.0.0.1", port), timeout=5)
                except (ConnectionRefusedError, socket.timeout):
                    if time.time() > deadline:
                        raise
                    time.sleep(0.1)
            try:
                f = s.makefile("rw")
                json.loads(f.readline())  # QMP greeting
                s.sendall(b'{"execute":"qmp_capabilities"}\n')
                qmp_expect(f)
                time.sleep(1.5)  # guest runs freely to completion while QMP socket stays open
                for c in ({"execute": "stop"},
                          {"execute": "pmemsave", "arguments": {
                              "val": FB_BASE, "size": FB_BYTES, "filename": str(fb_dump)}}):
                    s.sendall((json.dumps(c) + "\n").encode())
                    qmp_expect(f)
                try:
                    s.sendall(b'{"execute":"quit"}\n')
                except OSError:
                    pass
            finally:
                s.close()
            proc.wait(timeout=10)
        except Exception as e:
            proc.kill()
            proc.wait(timeout=5)
            raise RuntimeError(
                f"boot_and_dump({name}) failed: {e}; qemu stderr: {Path(err_path).read_text()}"
            ) from None


def word(buf: bytes, byte_off: int) -> int:
    return struct.unpack_from("<I", buf, byte_off)[0]


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    fb_args = shlex.split(f"-DFB_BASE=0x{FB_BASE:x} -DFB_STRIDE={FB_STRIDE} -DFB_BYTES={FB_BYTES}")

    # Build probe-a64 (plain)
    run([GCC64, "-c", "-x", "assembler-with-cpp", "-I" + str(HERE), *fb_args,
         str(HERE / "a64.S"), "-o", str(OUT / "a64.o")])
    run([LD64, "-Ttext=0", "-e", "_start", str(OUT / "a64.o"), "-o", str(OUT / "a64.elf")])
    run([OBJCOPY64, "-O", "binary", str(OUT / "a64.elf"), str(OUT / "a64.Image")])

    # Build el0.S + el0_a32.S; el0.S uses .incbin "out/el0_a32.bin" relative to cwd (HERE)
    with open(OUT / "el0_a32.s", "w") as f:
        subprocess.run([GCC64, "-E", "-x", "assembler-with-cpp", "-P", "-I" + str(HERE), *fb_args,
                        str(HERE / "el0_a32.S")], check=True, cwd=str(HERE), stdout=f)
    run(["arm-none-eabi-as", "-march=armv7-a", str(OUT / "el0_a32.s"), "-o", str(OUT / "el0_a32.o")])
    run(["arm-none-eabi-ld", "-Ttext=0", "-e", "_start",
         str(OUT / "el0_a32.o"), "-o", str(OUT / "el0_a32.elf")])
    run(["arm-none-eabi-objcopy", "-O", "binary", str(OUT / "el0_a32.elf"), str(OUT / "el0_a32.bin")])
    (HERE / "out").mkdir(parents=True, exist_ok=True)
    (HERE / "out" / "el0_a32.bin").write_bytes((OUT / "el0_a32.bin").read_bytes())
    run([GCC64, "-c", "-x", "assembler-with-cpp", "-I" + str(HERE), *fb_args,
         str(HERE / "el0.S"), "-o", str(OUT / "el0.o")])
    run([LD64, "-Ttext=0", "-e", "_start", str(OUT / "el0.o"), "-o", str(OUT / "el0.elf")])
    run([OBJCOPY64, "-O", "binary", str(OUT / "el0.elf"), str(OUT / "el0.Image")])

    # Case 1: QEMU virt default boots -kernel at EL1 -> green (COLOR_A64 = 0xff00ff00)
    dump1 = OUT / "fb-el1.bin"
    boot_and_dump("el1", OUT / "a64.Image", dump1, "virt,gic-version=3", "cortex-a53", 24511)
    fb = dump1.read_bytes()
    assert len(fb) == FB_BYTES
    assert word(fb, FB_STRIDE * 100) == 0xFF00FF00, f"EL1 row100 expected green, got {word(fb, FB_STRIDE*100):#x}"
    assert word(fb, FB_BYTES - 4) == 0xFF00FF00, f"EL1 last pixel expected green, got {word(fb, FB_BYTES-4):#x}"
    # Square 0 (bit 0 of boot CPU MPIDR on QEMU -smp 2 is 0 -> slate 0xff202040): pixel (16,8), center (20,12)
    sq0_center = 12 * FB_STRIDE + 20 * 4
    assert word(fb, sq0_center) == 0xFF202040, f"square0 expected slate (bit0=0), got {word(fb, sq0_center):#x}"
    sq0_top_left = 8 * FB_STRIDE + 16 * 4
    assert word(fb, sq0_top_left) == 0xFF202040, f"square0 top-left (16,8) expected slate, got {word(fb, sq0_top_left):#x}"
    sq0_outside = 8 * FB_STRIDE + 15 * 4
    assert word(fb, sq0_outside) == 0xFF00FF00, f"pixel left of square0 (15,8) expected green, got {word(fb, sq0_outside):#x}"

    # Case 2: virtualization=on boots at EL2 -> cyan (COLOR_EL2 = 0xff00ffff)
    dump2 = OUT / "fb-el2.bin"
    boot_and_dump("el2", OUT / "a64.Image", dump2, "virt,gic-version=3,virtualization=on", "cortex-a53", 24512)
    fb2 = dump2.read_bytes()
    assert len(fb2) == FB_BYTES
    assert word(fb2, FB_STRIDE * 100) == 0xFF00FFFF, f"EL2 row100 expected cyan, got {word(fb2, FB_STRIDE*100):#x}"

    # Case 3: probe-el0 drops to AArch32 EL0 which paints BLUE (0xff0000ff)
    dump3 = OUT / "fb-el0.bin"
    boot_and_dump("el0", OUT / "el0.Image", dump3, "virt,gic-version=3", "cortex-a53", 24513)
    fb3 = dump3.read_bytes()
    assert len(fb3) == FB_BYTES
    assert word(fb3, FB_STRIDE * 100) == 0xFF0000FF, f"EL0 row100 expected blue, got {word(fb3, FB_STRIDE*100):#x}"
    assert word(fb3, FB_BYTES - 4) == 0xFF0000FF, f"EL0 last pixel expected blue, got {word(fb3, FB_BYTES-4):#x}"
    # Row 0 was painted green by EL1 before eret, and el0_a32 paints full frame blue, so row 0 must also be blue.
    assert word(fb3, 0) == 0xFF0000FF, f"EL0 pixel(0,0) expected blue (overwrote EL1 strip), got {word(fb3, 0):#x}"

    print("PASS test_qemu: probe-a64 EL1->green + MPIDR squares, probe-a64 EL2->cyan, probe-el0 AArch32 EL0->blue")


if __name__ == "__main__":
    main()
