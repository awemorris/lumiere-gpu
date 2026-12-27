#!/usr/bin/env python3
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
#
# Extracts atg_top Verilog parameters from boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v
# and include/atg_config.vh and prints Verilator -G flags. Exits non-zero if
# the board top instantiation or generated config does not match expected form.

import math
import os
import re
import sys

BOARD_TOP = "boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v"
CONFIG_VH = "include/atg_config.vh"
EXPECTED_CFG = "config/atg3-gfx-vk10-fpga-xcku5p.mk"

BOARD_PARAMS = [
    "LINE_BYTES", "LINE_SHIFT", "DATA_W",
    "CPU_IMEM_WORDS", "CPU_DMEM_WORDS",
    "NSU", "USE_NOC_FABRIC",
    "HAS_VF", "HAS_RX", "HAS_TU", "HAS_ROP", "HAS_BLT", "HAS_L2",
    "ROP_STENCIL", "RX_ENABLE_CPOLY", "TU_NEAREST_ONLY", "TU_ONE_TAP",
    "SU_NPHYS", "SU_NWARPS", "SU_WARP_W", "SU_GRP_W", "SU_NREGS",
    "SU_SB_ENTRIES", "SU_SBE_W", "SU_PACKED", "SU_SUBGROUP",
    "SU_FRAG_RESERVE", "SU_LDS_BYTES", "SU_VARY_WORDS",
]

# Parameters of the board that the test does not take over: the bus, the host
# window, the firmware image and the display belong to the harness, and it runs
# without memory protection and the L2 cache.
OTHER_PARAMS = [
    "GCLK_HZ", "S_ID_W", "S_LEN_W", "LOCAL_BASE", "LOCAL_BYTES",
    "WINDOW_BYTES", "HOST_LIMIT", "SUBSYSTEM_VENDOR", "SUBSYSTEM_DEVICE",
    "HAS_CPU", "CPU_IMEM_INIT", "CPU_DMEM_INIT",
    "CPU_DMEM_INIT_B0", "CPU_DMEM_INIT_B1", "CPU_DMEM_INIT_B2", "CPU_DMEM_INIT_B3",
    "HAS_JTAG", "HAS_DISP", "DC_HAS_I2C", "DC_HAS_CURSOR", "DC_FIFO_LOG2",
    "DC_PX_FMT", "DC_FIXED_VGA", "DC_VGA_PCLK_KHZ",
    "HAS_PROT", "PROT_SLOTS", "PROT_GRANTS", "PROT_GIDX_W", "PROT_PLB", "PROT_PLB_W",
    "L2_WAYS", "L2_SET_W",
]


def parse_config_vh(path):
    if not os.path.isfile(path):
        sys.exit(f"atg_xcku5p_params: missing {path}")
    with open(path, "r", encoding="utf-8") as f:
        text = f.read()
    first = text.splitlines()[0] if text else ""
    if EXPECTED_CFG not in first:
        sys.exit(
            f"atg_xcku5p_params: {path} header mismatch (got {first!r}, want {EXPECTED_CFG})"
        )
    defs = {}
    for m in re.finditer(r"^\s*`define\s+(\w+)(?:\s+([^\r\n/]+))?", text, re.M):
        name = m.group(1)
        val = m.group(2).strip() if m.group(2) else "1"
        defs[name] = val
    if defs.get("CFG_HAS_BLT") != "1":
        sys.exit(f"atg_xcku5p_params: CFG_HAS_BLT must be 1 (got {defs.get('CFG_HAS_BLT')!r})")
    return defs


def parse_board_defaults(text):
    defaults = {}
    for m in re.finditer(r"\bparameter\s+(?:\[[^\]]+\]\s+)?(\w+)\s*=\s*([^,;\r\n/]+)", text):
        defaults[m.group(1)] = m.group(2).strip()
    return defaults


def eval_expr(expr, defs, board_defs):
    s = expr.strip()
    # Handle single-line `ifdef X A `else B `endif
    m = re.match(r"^`ifdef\s+(\w+)\s+(.+?)\s+`else\s+(.+?)\s+`endif$", s)
    if m:
        s = m.group(2).strip() if m.group(1) in defs else m.group(3).strip()
    # Substitute `MACRO references
    def repl_macro(mo):
        k = mo.group(1)
        if k not in defs:
            sys.exit(f"atg_xcku5p_params: undefined macro `{k}` in {expr!r}")
        return defs[k]
    s = re.sub(r"`(\w+)", repl_macro, s)
    # Substitute board parameter names (e.g. HAS_BLT, HAS_L2)
    for k, v in board_defs.items():
        if re.search(rf"\b{k}\b", s):
            if k == "HAS_BLT" and "CFG_HAS_BLT" in defs:
                s = re.sub(rf"\b{k}\b", defs["CFG_HAS_BLT"], s)
            elif k == "HAS_L2" and "CFG_MC_L2_CACHE_KB" in defs:
                l2v = "1" if int(defs["CFG_MC_L2_CACHE_KB"]) != 0 else "0"
                s = re.sub(rf"\b{k}\b", l2v, s)
            else:
                s = re.sub(rf"\b{k}\b", v, s)
    # Handle Verilog $clog2(...)
    while "$clog2(" in s:
        s = re.sub(
            r"\$clog2\(([^()]+)\)",
            lambda mo: str(int(math.ceil(math.log2(max(1, int(eval(mo.group(1), {"__builtins__": None}, {}))))))),
            s,
        )
    # Strip Verilog sized literals like 4'd1
    s = re.sub(r"\b\d+'d(\d+)\b", r"\1", s)
    s = s.replace("!=", " != ").replace("==", " == ")
    val = eval(s, {"__builtins__": None}, {})
    return int(val)


def extract_atg_top_params(board_path, defs):
    if not os.path.isfile(board_path):
        sys.exit(f"atg_xcku5p_params: missing {board_path}")
    with open(board_path, "r", encoding="utf-8") as f:
        text = f.read()
    board_defs = parse_board_defaults(text)

    # Isolate the atg_top #(...) parameter block
    m = re.search(r"\batg_top\s*#\s*\((.*?)\)\s*u_gpu\s*\(", text, re.S)
    if not m:
        m = re.search(r"\batg_top\s*#\s*\((.*?)\)\s*\w+\s*\(", text, re.S)
    if not m:
        sys.exit(f"atg_xcku5p_params: cannot locate atg_top instantiation in {board_path}")
    block = m.group(1)

    # Resolve multi-line `ifdef ... `else ... `endif blocks against defs
    lines = block.splitlines()
    resolved_lines = []
    stack = []
    for ln in lines:
        s = ln.strip()
        m_if = re.match(r"^`ifdef\s+(\w+)$", s)
        m_el = re.match(r"^`else$", s)
        m_en = re.match(r"^`endif$", s)
        if m_if:
            cond = m_if.group(1) in defs
            parent_on = all(st[0] for st in stack)
            stack.append([parent_on and cond, cond, parent_on])
            continue
        if m_el:
            if not stack:
                sys.exit("atg_xcku5p_params: unmatched `else")
            _, cond, parent_on = stack[-1]
            stack[-1][0] = parent_on and (not cond)
            continue
        if m_en:
            if not stack:
                sys.exit("atg_xcku5p_params: unmatched `endif")
            stack.pop()
            continue
        if all(st[0] for st in stack):
            resolved_lines.append(ln)
    resolved = "\n".join(resolved_lines)

    raw_params = {}
    for m_p in re.finditer(r"\.(\w+)\s*\(([^\r\n]+)\)", resolved):
        pname = m_p.group(1)
        pexpr = m_p.group(2).strip()
        # Trim trailing comment or comma
        pexpr = re.sub(r"/\*.*?\*/", "", pexpr).strip()
        if pexpr.endswith(","):
            pexpr = pexpr[:-1].strip()
        if pexpr.endswith(")"):
            # Balance parentheses if outer closing paren was captured
            while pexpr.count(")") > pexpr.count("("):
                pexpr = pexpr[:-1].strip()
        raw_params[pname] = pexpr

    unknown = sorted(set(raw_params) - set(BOARD_PARAMS) - set(OTHER_PARAMS))
    if unknown:
        sys.exit(f"atg_xcku5p_params: {board_path} sets parameters this test does not know: {unknown}")

    out = {}
    for pname in BOARD_PARAMS:
        if pname not in raw_params:
            sys.exit(f"atg_xcku5p_params: parameter .{pname}(...) missing in {board_path}")
        out[pname] = eval_expr(raw_params[pname], defs, board_defs)

    if out["HAS_L2"] != 0:
        sys.exit("atg_xcku5p_params: the board has an L2 cache, which this test does not model")

    # Sanity checks on coupled SU parameters
    if out["SU_FRAG_RESERVE"] >= out["SU_NWARPS"]:
        sys.exit(
            f"atg_xcku5p_params: invalid SU_FRAG_RESERVE={out['SU_FRAG_RESERVE']} >= SU_NWARPS={out['SU_NWARPS']}"
        )
    if (1 << out["SU_WARP_W"]) != out["SU_NWARPS"]:
        sys.exit(
            f"atg_xcku5p_params: SU_WARP_W={out['SU_WARP_W']} does not match SU_NWARPS={out['SU_NWARPS']}"
        )
    if (1 << out["SU_SBE_W"]) != out["SU_SB_ENTRIES"]:
        sys.exit(
            f"atg_xcku5p_params: SU_SBE_W={out['SU_SBE_W']} does not match SU_SB_ENTRIES={out['SU_SB_ENTRIES']}"
        )
    return out


def main():
    defs = parse_config_vh(CONFIG_VH)
    params = extract_atg_top_params(BOARD_TOP, defs)
    flags = [f"-G{k}={v}" for k, v in params.items()]
    print(" ".join(flags))


if __name__ == "__main__":
    main()
