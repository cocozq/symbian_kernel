#!/usr/bin/env python3
"""verify_probes.py -- host-side checks of KEY2 P1 boot.img packages.

Checks for each image:
  - ANDROID! magic, header v0, page size 4096, kernel_addr 0x8000, tags_addr 0x100,
    second_size == 0 and second_addr == 0, ramdisk_size == 0 (pure RAM probe, no initrd to overlap).
  - kernel section = exactly one gzip member (Image) + exactly one valid uncompressed FDT (no trailing junk).
  - Linux arm64 header in decompressed Image: magic 'ARMd', text_offset 0x80000, image_size == decompressed size,
    flags 0xa (LE, 4K pages).
  - FDT properties: qcom,msm-id contains 317 (0x13d, SDM660), qcom,board-id = 0xde000008 (KEY2 athena, not KEY2 LE).
"""
import struct
import sys
import zlib
from pathlib import Path


def parse_fdt_props(buf: bytes) -> dict[str, bytes]:
    """Minimal root-property reader (props of root node come first in FDT_BEGIN_NODE root)."""
    magic, total, off_struct, off_str = struct.unpack_from(">4I", buf, 0)
    assert magic == 0xD00DFEED and total <= len(buf), "bad FDT magic/totalsize"
    end = total
    p = off_struct
    tok = struct.unpack_from(">I", buf, p)[0]
    assert tok == 1, "expected FDT_BEGIN_NODE"
    p += 4
    z = buf.index(b"\0", p, end)
    assert z == p, "expected root node (empty name)"
    p = (z + 4) & ~3
    props: dict[str, bytes] = {}
    while p < end:
        tok = struct.unpack_from(">I", buf, p)[0]
        p += 4
        if tok == 3:
            length, nameoff = struct.unpack_from(">2I", buf, p)
            p += 8
            s0 = off_str + nameoff
            pname = buf[s0 : buf.index(b"\0", s0, end)].decode()
            props[pname] = buf[p : p + length]
            p = (p + length + 3) & ~3
        elif tok == 4:
            continue
        else:
            break  # FDT_END_NODE / next node: root props are done
    return props


def check(path: Path) -> None:
    img = path.read_bytes()
    assert img[:8] == b"ANDROID!", f"{path}: bad ANDROID! magic"
    (ksize, kaddr, rsize, raddr, ssize, saddr, taddr, page, hver, osv) = struct.unpack_from("<10I", img, 8)
    assert page == 4096 and hver == 0, f"{path}: page={page} hdr_ver={hver}"
    assert kaddr == 0x8000 and taddr == 0x100, f"{path}: kaddr={kaddr:#x} taddr={taddr:#x}"
    assert ssize == 0 and saddr == 0, f"{path}: second_size={ssize:#x} second_addr={saddr:#x}"
    assert rsize == 0, f"{path}: probe should have no ramdisk, got {rsize}"
    assert len(img) >= page + ksize, f"{path}: truncated kernel section"

    ksec = img[page : page + ksize]
    d = zlib.decompressobj(16 + zlib.MAX_WBITS)
    dec = d.decompress(ksec) + d.flush()
    tail = d.unused_data
    assert dec[56:60] == b"ARMd", f"{path}: decompressed kernel lacks ARMd magic"
    text_offset = struct.unpack_from("<Q", dec, 8)[0]
    image_size = struct.unpack_from("<I", dec, 16)[0]
    flags = struct.unpack_from("<Q", dec, 24)[0]
    assert text_offset == 0x80000, f"{path}: text_offset={text_offset:#x}"
    assert image_size == len(dec), f"{path}: header image_size={image_size} != gz member size {len(dec)}"
    assert flags == 0xA, f"{path}: flags={flags:#x}"

    assert len(tail) >= 40, f"{path}: missing appended DTB"
    fdt_total = struct.unpack_from(">I", tail, 4)[0]
    assert fdt_total == len(tail), f"{path}: appended DTB totalsize {fdt_total} != tail {len(tail)} (padding/extra DTB?)"
    props = parse_fdt_props(tail)
    msm = props.get("qcom,msm-id", b"")
    board = props.get("qcom,board-id", b"")
    msms = [struct.unpack_from(">I", msm, i)[0] for i in range(0, len(msm) - 3, 4)]
    bids = [struct.unpack_from(">I", board, i)[0] for i in range(0, len(board) - 3, 4)]
    assert 317 in msms, f"{path}: qcom,msm-id {msms} does not contain 317 (SDM660)"
    assert bids and bids[0] == 0xDE000008, f"{path}: qcom,board-id {[hex(b) for b in bids]} != 0xde000008 (KEY2 athena)"

    print(f"OK {path.name}: file={len(img)} B, Image={len(dec)} B, text_offset=0x{text_offset:x}, "
          f"DTB={fdt_total} B board-id={bids[0]:#x}, second_addr=0, ramdisk=0")


if __name__ == "__main__":
    for arg in sys.argv[1:]:
        check(Path(arg))
