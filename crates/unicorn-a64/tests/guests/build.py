#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
"""Assemble the tests' AArch64 guests into the .bin files beside this script,
which are checked in so that the tests run on a computer of any processor.
Needs a clang with the AArch64 target.

build.py          writes the .bin files
build.py --check  writes nothing and fails if one is not what its source gives,
                  as tests/machine.rs asks on a Mac
"""
import pathlib
import struct
import subprocess
import sys
import tempfile

HERE = pathlib.Path(__file__).resolve().parent
HYPERVISOR = HERE / "../../../hypervisor-worker/tests"
SOURCES = {
    "bare": HYPERVISOR / "guest/bare.S",
    "rk3308": HYPERVISOR / "rk3308_guest.S",
    "pages": HERE / "pages.S",
    "poll": HERE / "poll.S",
    "spin": HERE / "spin.S",
}


def text_section(elf):
    """The .text of a 64-bit little-endian object with nothing left to link."""
    at, size, count, names = struct.unpack_from("<Q10xHHH", elf, 0x28)
    sections = [struct.unpack_from("<IIQQQQ", elf, at + n * size) for n in range(count)]
    strings = sections[names][4]
    found = None
    for name, _, _, _, offset, length in sections:
        label = elf[strings + name : elf.index(b"\0", strings + name)]
        if label == b".rela.text":
            raise SystemExit("a relocation is left")
        if label == b".text":
            found = elf[offset : offset + length]
    return found




def assembled(source, scratch):
    made = pathlib.Path(scratch) / "guest.o"
    command = ["clang", "-target", "aarch64-linux-gnu", "-c", "-x", "assembler", source, "-o", made]
    subprocess.run(command, check=True)
    return text_section(made.read_bytes())


check = sys.argv[1:] == ["--check"]
with tempfile.TemporaryDirectory() as scratch:
    for name, source in SOURCES.items():
        binary = HERE / f"{name}.bin"
        code = assembled(source, scratch)
        if not check:
            binary.write_bytes(code)
        elif binary.read_bytes() != code:
            raise SystemExit(f"{binary.name} is stale: run {HERE / 'build.py'}")
