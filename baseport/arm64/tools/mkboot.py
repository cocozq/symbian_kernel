# SPDX-License-Identifier: Apache-2.0
"""Write an Android boot.img (header v0) for the Pixel 3a XL ABL: kernel with the DTB appended, and an optional
ramdisk (ROFS=ramdisk: Z:'s ROFS image, which ABL copies raw and names in the DTB's /chosen linux,initrd-*).

Usage: python3 mkboot.py KERNEL DTB OUT [RAMDISK]
Addresses match the working ztOS boot.img for bonito.
"""

import hashlib
import os
import struct
import sys
from pathlib import Path

PAGE = 4096


def pad(b: bytes) -> bytes:
    return b + b"\0" * (-len(b) % PAGE)


def _u32_env(name: str, default: int) -> int:
    v = os.environ.get(name)
    if not v:
        return default
    n = int(v, 0)
    if not 0 <= n < (1 << 32):
        raise SystemExit(f"{name} out of u32 range: {v}")
    return n


def mkboot(kernel: bytes, ramdisk: bytes = b"") -> bytes:
    sha = hashlib.sha1()
    for part in (
        kernel,
        ramdisk,
        b"",
    ):  # kernel, ramdisk, second, as mkbootimg hashes them
        sha.update(part)
        sha.update(struct.pack("<I", len(part)))
    # Defaults are bonito's; KEY2 ABL custom images use second_addr=0 when second_size=0 (MKBOOT_SECOND_ADDR=0).
    cmdline = os.environ.get("MKBOOT_CMDLINE", "").encode()[:511]
    hdr = b"ANDROID!" + struct.pack(
        "<10I16s512s32s1024s",
        len(kernel),
        _u32_env("MKBOOT_KERNEL_ADDR", 0x8000),  # kernel size, addr
        len(ramdisk),
        _u32_env("MKBOOT_RAMDISK_ADDR", 0x1000000),  # ramdisk size, addr
        0,
        _u32_env("MKBOOT_SECOND_ADDR", 0xF00000),  # second size, addr
        _u32_env("MKBOOT_TAGS_ADDR", 0x100),
        PAGE,
        0,
        0,  # tags addr, page size, header version, os version
        b"",
        cmdline,
        sha.digest(),
        b"",  # name, cmdline, id, extra cmdline
    )
    return pad(hdr) + pad(kernel) + pad(ramdisk)


def main() -> None:
    kernel_path, dtb_path, out_path = sys.argv[1:4]
    kernel = Path(kernel_path).read_bytes() + Path(dtb_path).read_bytes()
    ramdisk = Path(sys.argv[4]).read_bytes() if len(sys.argv) > 4 else b""
    img = mkboot(kernel, ramdisk)
    # self-check: header parses back to what we wrote
    assert img[:8] == b"ANDROID!"
    ksize, _, rsize = struct.unpack_from("<3I", img, 8)
    assert ksize == len(kernel) and rsize == len(ramdisk)
    assert img[PAGE : PAGE + ksize] == kernel
    rat = PAGE + len(pad(kernel))
    assert img[rat : rat + rsize] == ramdisk
    Path(out_path).write_bytes(img)
    print(f"{out_path}: {len(img)} bytes, kernel+dtb {ksize}, ramdisk {rsize}")


if __name__ == "__main__":
    main()
