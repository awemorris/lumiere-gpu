#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Extracts embedded SPIR-V uint32_t arrays from zedBSD shader headers
# (mview and compositor) into standalone .spv files for compile-time testing.

import argparse
import re
import struct
import sys
from pathlib import Path

ARRAY_RE = re.compile(
    r"static\s+const\s+uint32_t\s+([A-Za-z0-9_]+)\s*\[\s*\]\s*=\s*\{([^}]*)\};",
    re.S,
)
WORD_RE = re.compile(r"0x[0-9a-fA-F]+|[0-9]+")


def extract_header(header_path, prefix, out_dir):
    """Extracts every SPIR-V uint32_t array from header_path into .spv files."""
    text = Path(header_path).read_text(encoding="utf-8")
    extracted = []
    for name, body in ARRAY_RE.findall(text):
        words = [int(tok.rstrip("uUlL"), 0) for tok in WORD_RE.findall(body)]
        if not words or words[0] != 0x07230203:
            continue
        out_path = out_dir / ("%s_%s.spv" % (prefix, name))
        out_path.write_bytes(struct.pack("<%dI" % len(words), *words))
        extracted.append(out_path)
    return extracted


def main():
    parser = argparse.ArgumentParser(
        description="Extract mview and compositor SPIR-V shaders from zedBSD."
    )
    parser.add_argument(
        "--zedbsd",
        required=True,
        help="Path to zedBSD checkout",
    )
    parser.add_argument(
        "--out",
        required=True,
        help="Output directory for extracted .spv files",
    )
    args = parser.parse_args()

    zedbsd = Path(args.zedbsd)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    sources = (
        ("mview", zedbsd / "userland/tests/mview/shaders.h"),
        ("compositor", zedbsd / "userland/desktop/wayland/shaders.h"),
    )

    total = []
    for prefix, header in sources:
        if not header.is_file():
            print("extract-shaders: missing %s" % header, file=sys.stderr)
            return 1
        items = extract_header(header, prefix, out_dir)
        if not items:
            print("extract-shaders: no SPIR-V arrays in %s" % header, file=sys.stderr)
            return 1
        total.extend(items)

    print("extract-shaders: extracted %d shaders to %s" % (len(total), out_dir))
    return 0


if __name__ == "__main__":
    sys.exit(main())
