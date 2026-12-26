#!/usr/bin/python3
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

"""Looks in riscv64 ELF files for compressed instructions, which the harts of
Moonphaser SoC v1 do not have.

    no-compressed.py ELF...

A file fails when its e_flags have the RVC bit, or when a word of an
executable section is not a 32-bit instruction.  A word of zeros is the
padding the linker puts between its input sections.  The executable sections
must hold instructions only.  The status is 1 when a file fails or cannot be
judged.
"""

import struct
import sys

EM_RISCV = 243
EF_RISCV_RVC = 0x1
SHT_PROGBITS = 1
SHF_EXECINSTR = 0x4
HEADER_BYTES = 64
SECTION_BYTES = 64


def problem(data):
    """Returns what is wrong with an ELF file, or None."""
    if len(data) < HEADER_BYTES or data[:6] != b"\x7fELF\x02\x01":
        return "not a little-endian ELF64 file"
    if struct.unpack_from("<H", data, 18)[0] != EM_RISCV:
        return "not a RISC-V file"
    if struct.unpack_from("<I", data, 48)[0] & EF_RISCV_RVC:
        return "e_flags has the RVC bit"
    table = struct.unpack_from("<Q", data, 40)[0]
    entry_size, count = struct.unpack_from("<HH", data, 58)
    if count == 0 or entry_size < SECTION_BYTES or table + count * entry_size > len(data):
        return "no section table"

    words = 0
    for index in range(count):
        _, kind, flags, address, offset, size = struct.unpack_from("<IIQQQQ", data, table + index * entry_size)
        if kind != SHT_PROGBITS or not flags & SHF_EXECINSTR:
            continue
        if offset + size > len(data):
            return "a section lies outside the file"
        if address % 4 != 0 or size % 4 != 0:
            return "the section at %#x is not made of whole words" % address
        for position in range(0, size, 4):
            word = struct.unpack_from("<I", data, offset + position)[0]
            if word != 0 and word & 3 != 3:
                return "a compressed instruction at %#x" % (address + position)
        words += size // 4
    if words == 0:
        return "no instructions"
    return None


def main(paths):
    """Checks every file and returns the exit status."""
    if not paths:
        print("usage: no-compressed.py ELF...", file=sys.stderr)
        return 1
    status = 0
    for path in paths:
        try:
            with open(path, "rb") as stream:
                found = problem(stream.read())
        except OSError as error:
            found = str(error)
        if found is not None:
            print("no-compressed.py: %s: %s" % (path, found), file=sys.stderr)
            status = 1
    return status


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
