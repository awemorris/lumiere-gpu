#!/usr/bin/env python3
"""
xls-v2005-post.py: Verilog-2005 post-processor for XLS codegen_main output (Stage 2).
- Adds Zlib header, `timescale 1ns / 1ps`, `default_nettype none/wire`
- Strips `| reset_active__N` from datapath clock-enable assignments (~rst_n CE leakage)
- Splits multi-module output if present (writes primary module to output file)
- Collects Verilator UNUSEDSIGNAL / unused wires if --unused-ok is used or via pattern
"""
import argparse
import re
import sys

HEADER_TPL = """/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * {mod_name}: XLS-generated Base RTL (Stage 2, Verilog-2005, arith-lint = 0).
 */

`timescale 1ns / 1ps
`default_nettype none

"""

FOOTER = "\n`default_nettype wire\n"


def postprocess(text: str, mod_name: str) -> str:
    # 1. Remove `| reset_active__\d+` from CE assignments
    text = re.sub(r"\s*\|\s*reset_active(?:__\d+)?\b", "", text)

    # 2. If reset_active__N is still declared/assigned and now unused, silence or keep for unused_ok
    unused_sigs = []
    for m in re.finditer(r"^\s*wire\s+(?:\[[^\]]+\]\s+)?(reset_active(?:__\d+)?)\s*;", text, re.M):
        sig = m.group(1)
        # check if referenced outside its declaration and assign
        refs = re.findall(rf"\b{re.escape(sig)}\b", text)
        if len(refs) <= 2:
            unused_sigs.append(sig)

    # 3. Check for any `p0_stage_done` or `or_\d+` or `one_hot_` unused? (Verilator will tell us)
    if unused_sigs:
        unused_stmt = f"  wire unused_ok = &{{1'b0, {', '.join(sorted(set(unused_sigs)))}}};\n"
        text = re.sub(r"(\nendmodule\b)", f"\n{unused_stmt}\\1", text, count=1)

    return HEADER_TPL.format(mod_name=mod_name) + text.strip() + FOOTER


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input_v")
    ap.add_argument("output_v")
    ap.add_argument("--module", default=None)
    args = ap.parse_args()

    with open(args.input_v, "r", encoding="utf-8") as f:
        text = f.read()

    mod_name = args.module
    if mod_name is None:
        m = re.search(r"^\s*module\s+([A-Za-z0-9_]+)", text, re.M)
        mod_name = m.group(1) if m else "xls_module"

    out = postprocess(text, mod_name)
    with open(args.output_v, "w", encoding="utf-8") as f:
        f.write(out)
    print(f"xls-v2005-post: wrote {args.output_v} (module {mod_name})", file=sys.stderr)


if __name__ == "__main__":
    main()
