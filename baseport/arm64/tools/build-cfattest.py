#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Build cfattest.cpp as a prelinkable E32 EXE (placed at Z:\\Sys\\Bin\\SYSSTART.EXE via USERROM_EXTRA_XIP).

Runs inside the toolchain image with the NeoSymbian/build volume mounted at /s2010 (neosymbian-build) and this
file's directory mounted (e.g. /ktools). Reuses /s2010/emitter's SYMCC + devlink (ordinal imports from euser.dll /
efsrv.dll / hal.dll) + e32image.build_dll + refcheck. User code is compiled with -march=armv8-a (no CRC32/crypto
mandatory; hard red line on KEY2 Kryo 260: no LSE, no PAN). Capabilities: 0x000FFFFF (all 20 defined caps) so PlatSec
allows DiskAdmin / AllFiles / TCB during mount/format/delete checks.

Usage: python3 /ktools/build-cfattest.py <out-sysstart.exe>
"""
import os
import sys

S2010 = os.environ.get("S2010", "/s2010")
sys.path.insert(0, os.path.join(S2010, "emitter"))
os.chdir(S2010)

import build_euser_dll as BE          # noqa: E402
import devlink                        # noqa: E402
from e32image import build_dll        # noqa: E402
from elf import extract               # noqa: E402
from refcheck import check_image, format_result  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "cfattest.cpp")
LD_SCRIPT = os.path.join(S2010, "emitter", "efile.ld")
FS = os.path.join(S2010, "src", "oss.FCL.sf.os.kernelhwsrv", "userlibandfileserver", "fileserver")
FS_INC = os.path.join(FS, "inc")
EE = os.path.join(S2010, "toolchain", "efile_exe")

ENTRY_NAME = "_E32Startup"
UID2, UID3 = 0, 0x1000007A          # standard EXE UID3 default
STACK_SIZE, HEAP_MIN, HEAP_MAX = 0x10000, 0x10000, 0x800000

RUNTIME_SOURCES = [
    os.path.join(BE.B, "euser", "epoc", "arm", "uc_exe.cia"),
    os.path.join(EE, "dev_exe_startup.cpp"),
    os.path.join(BE.B, "common", "gcchelp.cpp"),
    os.path.join(EE, "crt_shim.cpp"),
]

EXTRA_TEST_FLAGS = [
    f"-I{FS_INC}",
    "-fno-access-control",
    "-fno-asynchronous-unwind-tables",
    "-march=armv8-a",           # appended last by symcc -> overrides its default armv8-a+crc+crypto
]


def _compile_one(workdir, src, tag, extra):
    obj = os.path.join(workdir, f"{tag}_{os.path.basename(src)}.o")
    env = dict(os.environ, SYMCC_ARM="1")
    subprocess_run = __import__("subprocess").run
    subprocess_run(["bash", BE.SYMCC, src, "-O2", *extra, "-o", obj],
                   check=True, env=env, cwd=S2010)
    return obj


def _link(objs, out_elf, ignore_unresolved):
    import subprocess
    args = [BE.GCC, "-nostdlib", "-Wl,-q", "-Wl,--gc-sections",
            "-Wl,--no-demangle", f"-Wl,-u,{ENTRY_NAME}", f"-Wl,-T,{LD_SCRIPT}",
            *BE.GNU_ARCH, *objs, BE._libgcc(), "-o", out_elf]
    if ignore_unresolved:
        args.insert(1, "-Wl,--unresolved-symbols=ignore-all")
    subprocess.run(args, check=True)


def main():
    if len(sys.argv) < 2:
        sys.exit("usage: build-cfattest.py <out-sysstart.exe>")
    out_path = sys.argv[1]
    workdir = BE.workdir("cfattest")

    objs = [_compile_one(workdir, SRC, "test", EXTRA_TEST_FLAGS)]
    for rt in RUNTIME_SOURCES:
        objs.append(_compile_one(workdir, rt, "rt", ["-march=armv8-a"]))

    elf1 = os.path.join(workdir, "cfattest.pass1.elf")
    _link(objs, elf1, ignore_unresolved=True)
    undefined = sorted(BE._nm("--undefined-only", elf1) - {""})

    imports, unmapped = devlink.split_missing(undefined, own_dll="sysstart.exe")
    if unmapped:
        sys.exit("imports with NO ordinal provider:\n  " + "\n  ".join(unmapped))

    veneer_obj = devlink.make_veneers(workdir, imports, "cfattest")
    elf2 = os.path.join(workdir, "cfattest.elf")
    _link(objs + [veneer_obj], elf2, ignore_unresolved=False)
    with open(elf2, "rb") as fh:
        ext = extract(fh.read())

    if ENTRY_NAME not in ext.symbols:
        sys.exit(f"required symbol {ENTRY_NAME!r} not in ELF")

    import_list = devlink.import_blocks(ext, imports)
    n_imp = sum(len(e) for _, e in import_list)
    print(f"SYSSTART.EXE (cfattest, user-mode FAT test): code={len(ext.code)}B data={len(ext.data)}B bss={ext.bss_size}B")
    print(f"imports: {n_imp} across {len(import_list)} DLLs: "
          + ", ".join(f"{dll} {len(e)}" for dll, e in import_list))

    img = build_dll(ext.code, [], exe=True, uid2=UID2, uid3=UID3,
                    entry_point=ext.symbols[ENTRY_NAME] - ext.code_base,
                    stack_size=STACK_SIZE, heap_min=HEAP_MIN, heap_max=HEAP_MAX,
                    cap1=0x000FFFFF, cap2=0,
                    imports=import_list,
                    code_relocs=ext.code_relocs, code_base=ext.code_base,
                    data=ext.data, data_base=ext.data_base, bss_size=ext.bss_size,
                    data_relocs=ext.data_relocs,
                    code_reloc_types=ext.code_reloc_types,
                    data_reloc_types=ext.data_reloc_types)
    with open(out_path, "wb") as fh:
        fh.write(img)
    print(f"Wrote {out_path} ({len(img)} bytes)")
    result = check_image(img)
    print(format_result(result))
    return 0 if result.ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
