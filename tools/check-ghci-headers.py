#!/usr/bin/python3
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

"""Cross-check include/ghci_regs.h and include/ghci_cmd.h against spec/ghci-1.1.md.

Parses the normative tables and field definitions directly from spec/ghci-1.1.md,
generates a C11 verification probe compiled against the actual headers, and runs
it in both 32-bit and 64-bit modes.
"""

import argparse
import os
import re
import subprocess
import sys


def read_text(path):
    with open(path, "r", encoding="utf-8") as f:
        return f.read()


def slice_between(text, start_pat, end_pat=None):
    m = re.search(start_pat, text, re.MULTILINE)
    if not m:
        raise RuntimeError(f"Spec section start not found: {start_pat!r}")
    start = m.start()
    if end_pat is None:
        return text[start:]
    m2 = re.search(end_pat, text[m.end():], re.MULTILINE)
    if not m2:
        raise RuntimeError(f"Spec section end not found: {end_pat!r}")
    return text[start : m.end() + m2.start()]


def parse_word18_bits(spec):
    sec = slice_between(
        spec,
        r"^\*\*EXT_CAP_FEATURE2 \(Capability Block Word 18",
        r"^\*\*EXT_CAP_FMT0 \(Capability Block Word 4",
    )
    bits = []
    for m in re.finditer(r"^- `\[(\d+)\]\s+(CAP_[A-Z0-9_]+)`", sec, re.MULTILINE):
        bits.append((int(m.group(1)), m.group(2)))
    if len(bits) < 30:
        raise RuntimeError(f"Expected >= 30 Word 18 bits in spec, parsed {len(bits)}")
    return bits


def parse_cap_words_table(spec):
    sec = slice_between(
        spec,
        r"^#### 3\.2\.5 Capability Block Layout",
        r"^### 3\.3 CTRL and STATUS",
    )
    words = []
    for line in sec.splitlines():
        m = re.match(r"^\|\s*`(\d+)`\s*\|\s*`(GHCI_CAP_WORD_[A-Z0-9_]+)`\s*\|", line)
        if m:
            words.append((int(m.group(1)), m.group(2)))
    if len(words) < 32:
        raise RuntimeError(f"Expected 32 cap words in §3.2.5 table, parsed {len(words)}")
    return words


def parse_opcode_table(spec):
    sec = slice_between(
        spec,
        r"^### 7\.2 Structured Command Opcodes",
        r"^#### Command Scoping Matrix",
    )
    opcodes = []
    for line in sec.splitlines():
        m = re.match(
            r"^\|\s*`(0x[0-9A-Fa-f]+)`\s*\|\s*`(CMD_[A-Z0-9_]+)`\s*\|\s*([^|]+?)\s*\|",
            line,
        )
        if m:
            op = int(m.group(1), 16)
            name = m.group(2)
            size_str = m.group(3).strip()
            fixed_dw = int(size_str) if re.fullmatch(r"\d+", size_str) else None
            opcodes.append((op, name, fixed_dw))
    if len(opcodes) < 40:
        raise RuntimeError(f"Expected >= 40 opcodes in §7.2 table, parsed {len(opcodes)}")
    return opcodes


def parse_cmd_disp_commit(spec):
    sec = slice_between(
        spec,
        r"^##### `CMD_DISP_COMMIT` \(0x58\)",
        r"^##### `CMD_DISP_QUERY_PLANES` \(0x59\)",
    )
    m_hdr = re.search(r"\((\d+)\s+dwords,\s+(\d+)\s+bytes", sec)
    if not m_hdr:
        raise RuntimeError("Failed to parse CMD_DISP_COMMIT size from §7.3")
    dwords = int(m_hdr.group(1))
    nbytes = int(m_hdr.group(2))

    # Parse dword layout
    dw_fields = []
    for m in re.finditer(
        r"^- `dword (\d+)(?:-(\d+))?`:\s+([^(\n]+)", sec, re.MULTILINE
    ):
        dw_lo = int(m.group(1))
        dw_hi = int(m.group(2)) if m.group(2) else dw_lo
        raw_name = m.group(3).strip().rstrip(":")
        m_bt = re.search(r"`([a-z0-9_]+)(?:\[63:0\])?`", raw_name)
        if m_bt:
            fname = m_bt.group(1)
        elif raw_name.startswith("Header"):
            fname = "header"
        elif raw_name.startswith("Reserved"):
            fname = "reserved"
        else:
            raise RuntimeError(f"Unrecognized CMD_DISP_COMMIT dword field: {raw_name!r}")
        dw_fields.append((dw_lo, dw_hi, fname))
    if len(dw_fields) < 15:
        raise RuntimeError(f"Parsed too few CMD_DISP_COMMIT dword entries: {len(dw_fields)}")

    # Parse flags (dword 2)
    flags_sec = slice_between(sec, r"^- `dword 2`: `flags`:", r"^- `dword 3`:")
    commit_flags = []
    for m in re.finditer(
        r"^\s*-\s*`\[(\d+)\]`: `(GHCI_COMMIT_[A-Z0-9_]+)` \((0x[0-9A-Fa-f]+)\)",
        flags_sec,
        re.MULTILINE,
    ):
        commit_flags.append((int(m.group(1)), m.group(2), int(m.group(3), 16)))
    if len(commit_flags) < 7:
        raise RuntimeError(f"Expected 7 CMD_DISP_COMMIT flags, parsed {len(commit_flags)}")

    # Parse primary_format (dword 9)
    m_pf = re.search(
        r"^- `dword 9`: `primary_format` \(`\[(\d+):(\d+)\]`[^;]+;\s*`\[(\d+)\]` `ALPHA_PREMULTIPLIED`",
        sec,
        re.MULTILINE,
    )
    if not m_pf:
        raise RuntimeError("Failed to parse CMD_DISP_COMMIT primary_format bitfields")
    pf_info = {
        "fmt_hi": int(m_pf.group(1)),
        "fmt_lo": int(m_pf.group(2)),
        "alpha_bit": int(m_pf.group(3)),
    }

    # Parse video_format (dword 16)
    vf_sec = slice_between(sec, r"^- `dword 16`: `video_format`:", r"^- `dword 17`:")
    m_vf_id = re.search(
        r"`\[(\d+):(\d+)\]`: `GhciFormat` ID.*`(0x[0-9A-Fa-f]+)` `([A-Z0-9_]+)`",
        vf_sec,
    )
    m_vf_mat = re.search(
        r"`\[(\d+):(\d+)\]`: `matrix` \(`(\d+)` = BT\.601, `(\d+)` = BT\.709",
        vf_sec,
    )
    m_vf_fr = re.search(r"`\[(\d+)\]`: `FULL_RANGE`", vf_sec)
    m_vf_cx = re.search(r"`\[(\d+)\]`: `CHROMA_X_CENTRE`", vf_sec)
    m_vf_cy = re.search(r"`\[(\d+)\]`: `CHROMA_Y_TOP`", vf_sec)
    m_vf_lay = re.search(r"`\[(\d+):(\d+)\]`: `layout`.*`(\d+)` = linear", vf_sec)
    if not all([m_vf_id, m_vf_mat, m_vf_fr, m_vf_cx, m_vf_cy, m_vf_lay]):
        raise RuntimeError("Failed to parse CMD_DISP_COMMIT video_format bitfields")
    vf_info = {
        "id_hi": int(m_vf_id.group(1)),
        "id_lo": int(m_vf_id.group(2)),
        "nv12_val": int(m_vf_id.group(3), 16),
        "nv12_name": "GHCI_FMT_" + m_vf_id.group(4),
        "mat_hi": int(m_vf_mat.group(1)),
        "mat_lo": int(m_vf_mat.group(2)),
        "bt601": int(m_vf_mat.group(3)),
        "bt709": int(m_vf_mat.group(4)),
        "full_range_bit": int(m_vf_fr.group(1)),
        "chroma_x_bit": int(m_vf_cx.group(1)),
        "chroma_y_bit": int(m_vf_cy.group(1)),
        "layout_hi": int(m_vf_lay.group(1)),
        "layout_lo": int(m_vf_lay.group(2)),
        "layout_linear": int(m_vf_lay.group(3)),
    }

    # Parse src_pos/src_size/dst_pos/dst_size packed 16-bit ranges
    xy_ranges = {}
    for dw_num, name in ((17, "src_pos"), (18, "src_size"), (19, "dst_pos"), (20, "dst_size")):
        m_xy = re.search(
            rf"^- `dword {dw_num}`: `{name}` \(`\[(\d+):(\d+)\]`[^,]+,\s*`\[(\d+):(\d+)\]`",
            sec,
            re.MULTILINE,
        )
        if not m_xy:
            raise RuntimeError(f"Failed to parse {name} bit ranges in CMD_DISP_COMMIT")
        xy_ranges[name] = (
            int(m_xy.group(1)),
            int(m_xy.group(2)),
            int(m_xy.group(3)),
            int(m_xy.group(4)),
        )

    return {
        "dwords": dwords,
        "bytes": nbytes,
        "dw_fields": dw_fields,
        "flags": commit_flags,
        "primary_format": pf_info,
        "video_format": vf_info,
        "xy_ranges": xy_ranges,
    }


def parse_cmd_disp_query_planes(spec):
    sec = slice_between(
        spec,
        r"^##### `CMD_DISP_QUERY_PLANES` \(0x59\)",
        r"^### 7\.4 Unallocated",
    )
    m_hdr = re.search(r"\((\d+)\s+dwords,\s+(\d+)\s+bytes", sec)
    if not m_hdr:
        raise RuntimeError("Failed to parse CMD_DISP_QUERY_PLANES size from §7.3")
    dwords = int(m_hdr.group(1))
    nbytes = int(m_hdr.group(2))

    m_fl = re.search(r"`\[(\d+)\]` `COMP_WRITE`, `\[(\d+)\]` `COMP_IRQ`", sec)
    if not m_fl:
        raise RuntimeError("Failed to parse CMD_DISP_QUERY_PLANES completion flags")
    comp_write_bit = int(m_fl.group(1))
    comp_irq_bit = int(m_fl.group(2))

    m_min = re.search(r"`dst_bytes` \(`>=\s*(\d+)`", sec)
    if not m_min:
        raise RuntimeError("Failed to parse CMD_DISP_QUERY_PLANES min dst_bytes")
    min_bytes = int(m_min.group(1))

    dw_fields = []
    for m in re.finditer(
        r"^- `dword (\d+)(?:-(\d+))?`:\s+([^(\n]+)", sec, re.MULTILINE
    ):
        dw_lo = int(m.group(1))
        dw_hi = int(m.group(2)) if m.group(2) else dw_lo
        raw_name = m.group(3).strip().rstrip(":")
        m_bt = re.search(r"`([a-z0-9_]+)(?:\[63:0\])?`", raw_name)
        if m_bt:
            fname = m_bt.group(1)
        elif raw_name.startswith("Header"):
            fname = "header"
        else:
            raise RuntimeError(f"Unrecognized CMD_DISP_QUERY_PLANES field: {raw_name!r}")
        dw_fields.append((dw_lo, dw_hi, fname))

    return {
        "dwords": dwords,
        "bytes": nbytes,
        "comp_write_bit": comp_write_bit,
        "comp_irq_bit": comp_irq_bit,
        "min_bytes": min_bytes,
        "dw_fields": dw_fields,
    }


def parse_cursor_2bpp(spec):
    flip_sec = slice_between(
        spec,
        r"^##### `CMD_FLIP` \(0x51\)",
        r"^##### `CMD_DISP_SET_MODE` \(0x52\)",
    )
    m_cur = re.search(
        r"for Plane 1 Cursor:\s*`(\d+)`\s*=\s*64x64 BGRA8[^;]+;\s*`(\d+)`\s*=\s*64x64,\s*2 bits per pixel[^;]+multiple of ([0-9,]+)",
        flip_sec,
    )
    if not m_cur:
        raise RuntimeError("Failed to parse Plane 1 cursor scanout_format from CMD_FLIP")
    fmt_bgra8 = int(m_cur.group(1))
    fmt_2bpp = int(m_cur.group(2))
    align_2bpp = int(m_cur.group(3).replace(",", ""))

    c135 = slice_between(
        spec,
        r"^### 13\.5 The 2 Bits per Pixel Cursor",
        r"^14\. Bring-up and Timestamping",
    )
    m_geom = re.search(
        r"(\d+)x(\d+)\s+pixels,\s+(\d+)\s+bytes per row and ([0-9,]+)\s+bytes in all",
        c135,
    )
    if not m_geom:
        raise RuntimeError("Failed to parse 2-bpp cursor geometry from §13.5")
    size_px = int(m_geom.group(1))
    row_bytes = int(m_geom.group(3))
    total_bytes = int(m_geom.group(4).replace(",", ""))

    px_vals = {}
    for line in c135.splitlines():
        m = re.match(r"^\|\s*`(\d+)`\s*\|\s*(Transparent|Inverted|Black|White)\b", line)
        if m:
            px_vals[m.group(2)] = int(m.group(1))
    if len(px_vals) != 4:
        raise RuntimeError(f"Expected 4 cursor pixel values in §13.5 table, parsed {px_vals}")

    return {
        "fmt_bgra8": fmt_bgra8,
        "fmt_2bpp": fmt_2bpp,
        "align_2bpp": align_2bpp,
        "size_px": size_px,
        "row_bytes": row_bytes,
        "total_bytes": total_bytes,
        "px_vals": px_vals,
    }


def parse_display_state(spec):
    sec = slice_between(
        spec,
        r"^- \*\*`GhciDisplayState`",
        r"^- \*\*`CMD_DISP_QUERY_STATE\.dst_bytes`",
    )
    m_sz = re.search(r"\((\d+)\s+bytes,\s+or\s+(\d+)\s+bytes", sec)
    if not m_sz:
        raise RuntimeError("Failed to parse GhciDisplayState sizes from §13.2")
    base_bytes = int(m_sz.group(1))
    full_bytes = int(m_sz.group(2))

    # Parse state_flags
    m_sf = re.search(r"`state_flags`\s*\(`u16`:\s*([^)]+)\)", sec)
    if not m_sf:
        raise RuntimeError("Failed to parse GhciDisplayState.state_flags from §13.2")
    state_flags = []
    for m in re.finditer(r"`\[(\d+)\]`\s+`([A-Z0-9_]+)`", m_sf.group(1)):
        state_flags.append((int(m.group(1)), m.group(2)))
    if len(state_flags) < 15:
        raise RuntimeError(f"Expected 15 state_flags bits, parsed {len(state_flags)}")

    # Parse offsets: `0xNN` `field` or `0xNN..0xMM` `field` or `0xNN..0xMM` reserved
    fields = []
    for m in re.finditer(
        r"`(0x[0-9A-Fa-f]+)(?:\.\.(0x[0-9A-Fa-f]+))?`\s+(?:`([a-z0-9_]+)`|(reserved)\b)",
        sec,
    ):
        off = int(m.group(1), 16)
        end_off = int(m.group(2), 16) if m.group(2) else None
        name = m.group(3) if m.group(3) else "reserved2"
        fields.append((off, end_off, name))
    if len(fields) < 28:
        raise RuntimeError(f"Expected 28 GhciDisplayState fields, parsed {len(fields)}: {fields}")

    return {
        "base_bytes": base_bytes,
        "full_bytes": full_bytes,
        "state_flags": state_flags,
        "fields": fields,
    }


def parse_display_plane_caps(spec):
    sec = slice_between(
        spec,
        r"^- \*\*`GhciDisplayPlaneCaps`",
        r"^- \*\*`GhciDisplayEventRecord`",
    )
    m_sz = re.search(r"\((\d+)\s+bytes", sec)
    if not m_sz:
        raise RuntimeError("Failed to parse GhciDisplayPlaneCaps size from §13.2")
    nbytes = int(m_sz.group(1))

    # Parse plane_flags
    m_pf = re.search(r"`plane_flags`\s*\(([^)]+)\)", sec)
    if not m_pf:
        raise RuntimeError("Failed to parse GhciDisplayPlaneCaps.plane_flags from §13.2")
    plane_flags = []
    for m in re.finditer(r"`\[(\d+)\]`\s+`([A-Z0-9_]+)`", m_pf.group(1)):
        plane_flags.append((int(m.group(1)), m.group(2)))
    if len(plane_flags) < 8:
        raise RuntimeError(f"Expected 8 plane_flags bits, parsed {len(plane_flags)}")

    # Parse colour_flags
    m_cf = re.search(r"`colour_flags`\s*\(([^)]+)\)", sec)
    if not m_cf:
        raise RuntimeError("Failed to parse GhciDisplayPlaneCaps.colour_flags from §13.2")
    colour_flags = []
    for m in re.finditer(r"`\[(\d+)\]`\s+(BT\.\d+\s+(?:limited|full))", m_cf.group(1)):
        colour_flags.append((int(m.group(1)), m.group(2)))
    if len(colour_flags) != 4:
        raise RuntimeError(f"Expected 4 colour_flags bits, parsed {colour_flags}")

    # Parse layout_flags[0] linear
    m_lf = re.search(r"`layout_flags`[^)]*`\[(\d+)\]`\s*=\s*linear", sec)
    if not m_lf:
        raise RuntimeError("Failed to parse GhciDisplayPlaneCaps.layout_flags linear bit")
    layout_linear_bit = int(m_lf.group(1))

    # Parse 1:1 scale constant
    m_sc = re.search(r"`max_up_q8 == max_down_q8 == (0x[0-9A-Fa-f]+)`", sec)
    if not m_sc:
        raise RuntimeError("Failed to parse GhciDisplayPlaneCaps 1:1 q8 constant")
    scale_one_q8 = int(m_sc.group(1), 16)

    # Parse formats array count
    m_fmts = re.search(r"`formats\[(\d+)\]`", sec)
    if not m_fmts:
        raise RuntimeError("Failed to parse GhciDisplayPlaneCaps.formats length")
    max_formats = int(m_fmts.group(1))

    # Parse field offsets
    fields = []
    for m in re.finditer(
        r"`(0x[0-9A-Fa-f]+)(?:\.\.(0x[0-9A-Fa-f]+))?`\s+(?:`([a-z0-9_]+)(?:\[\d+\])?`|(reserved)\b)",
        sec,
    ):
        off = int(m.group(1), 16)
        end_off = int(m.group(2), 16) if m.group(2) else None
        name = m.group(3) if m.group(3) else "reserved"
        fields.append((off, end_off, name))
    if len(fields) < 15:
        raise RuntimeError(f"Expected 15 GhciDisplayPlaneCaps fields, parsed {len(fields)}: {fields}")

    return {
        "bytes": nbytes,
        "plane_flags": plane_flags,
        "colour_flags": colour_flags,
        "layout_linear_bit": layout_linear_bit,
        "scale_one_q8": scale_one_q8,
        "max_formats": max_formats,
        "fields": fields,
    }


def parse_display_events_and_errors(spec):
    sec = slice_between(
        spec,
        r"^- \*\*`GhciDisplayEventRecord`",
        r"^### 13\.3 Handing Over",
    )
    m_ev = re.search(r"`event_type`\s*\(([^)]+)\)", sec)
    if not m_ev:
        raise RuntimeError("Failed to parse event_type values from §13.2")
    events = []
    for m in re.finditer(r"`(\d+)`\s+([A-Z0-9_]+)", m_ev.group(1)):
        events.append((int(m.group(1)), m.group(2)))
    if len(events) < 4:
        raise RuntimeError(f"Expected 4 event_type codes, parsed {events}")

    m_err = re.search(r"`DISP_ERROR`:\s*([^)]+)\)", sec)
    if not m_err:
        raise RuntimeError("Failed to parse DISP_ERROR payload codes from §13.2")
    errors = []
    for m in re.finditer(r"`(\d+)`\s+([A-Z0-9_]+)", m_err.group(1)):
        errors.append((int(m.group(1)), m.group(2)))
    if len(errors) < 7:
        raise RuntimeError(f"Expected 7 DISP_ERROR codes, parsed {errors}")

    return {"events": events, "errors": errors}


def parse_minor0_passthrough(spec):
    sec = slice_between(
        spec,
        r"GHCI 1\.1 Driver on a GHCI 1\.0 Device",
        r"^### 16\.2 Vulkan 1\.3 Compliance Profile",
    )
    m = re.search(
        r"Bits `\[(\d+)\]` `(CAP_[A-Z0-9_]+)`, `\[(\d+)\]` `(CAP_[A-Z0-9_]+)`, `\[(\d+)\]` `(CAP_[A-Z0-9_]+)`, `\[(\d+)\]` `(CAP_[A-Z0-9_]+)` and `\[(\d+)\]` `(CAP_[A-Z0-9_]+)`",
        sec,
    )
    if not m:
        raise RuntimeError("Failed to parse minor-0 passthrough bits from §16.1")
    return [
        (int(m.group(1)), m.group(2)),
        (int(m.group(3)), m.group(4)),
        (int(m.group(5)), m.group(6)),
        (int(m.group(7)), m.group(8)),
        (int(m.group(9)), m.group(10)),
    ]


def generate_probe_c(parsed):
    lines = [
        "#include <stddef.h>",
        "#include <stdint.h>",
        "#include <stdio.h>",
        '#include "ghci_regs.h"',
        '#include "ghci_cmd.h"',
        "",
        "static unsigned checks = 0u;",
        "static unsigned failures = 0u;",
        "",
        "#define CHECK_EQ(expr, expected, label) do { \\",
        "    unsigned long long _a = (unsigned long long)(expr); \\",
        "    unsigned long long _e = (unsigned long long)(expected); \\",
        "    checks++; \\",
        "    if (_a != _e) { \\",
        '        fprintf(stderr, "FAIL %s: got 0x%llx, spec 0x%llx\\n", (label), _a, _e); \\',
        "        failures++; \\",
        "    } \\",
        "} while (0)",
        "",
        "int main(void) {",
    ]

    # 1. Word 18 bits
    for bit, cap_name in parsed["word18_bits"]:
        macro = "GHCI_CAP2_" + cap_name[len("CAP_"):]
        lines.append(f'    CHECK_EQ({macro}, (1u << {bit}), "Word18[{bit}] {macro}");')

    # 2. Minor-0 passthrough mask
    pt_mask = 0
    for bit, cap_name in parsed["minor0_pt"]:
        pt_mask |= 1 << bit
        macro = "GHCI_CAP2_" + cap_name[len("CAP_"):]
        lines.append(
            f'    CHECK_EQ({macro}, (1u << {bit}), "§16.1 passthrough {macro}");'
        )
    lines.append(
        f'    CHECK_EQ(GHCI_CAP2_MINOR0_PASSTHROUGH_MASK, 0x{pt_mask:08x}u, "GHCI_CAP2_MINOR0_PASSTHROUGH_MASK");'
    )

    # 3. Capability block word indices
    for idx, sym in parsed["cap_words"]:
        lines.append(f'    CHECK_EQ({sym}, {idx}u, "CapWord {sym}");')

    # 4. Opcodes and fixed packet struct sizes
    cmd_struct_map = {
        "CMD_VM_MAP": "GhciCmdVmMap",
        "CMD_VM_UNMAP": "GhciCmdVmUnmap",
        "CMD_SESSION_OPEN": "GhciCmdSessionOpen",
        "CMD_SESSION_CLOSE": "GhciCmdSessionClose",
        "CMD_BIND_SESSION": "GhciCmdBindSession",
        "CMD_QUERY_CAPS": "GhciCmdQueryCaps",
        "CMD_FAULT_LOG_SETUP": "GhciCmdFaultLogSetup",
        "CMD_VM_QUERY_PT_MEM": "GhciCmdVmQueryPtMem",
        "CMD_MMU_ENABLE": "GhciCmdMmuEnable",
        "CMD_BIND_PIPELINE": "GhciCmdBindPipeline",
        "CMD_BIND_INDEX_BUFFER": "GhciCmdBindIndexBuffer",
        "CMD_BIND_DESCRIPTOR_TABLE": "GhciCmdBindDescriptorTable",
        "CMD_SET_DYNAMIC_STATE": "GhciCmdSetDynamicState",
        "CMD_DRAW": "GhciCmdDraw",
        "CMD_DRAW_INDEXED": "GhciCmdDrawIndexed",
        "CMD_DRAW_MESH_TASKS": "GhciCmdDrawMeshTasks",
        "CMD_BEGIN_RENDER_PASS": "GhciCmdBeginRenderPass",
        "CMD_END_RENDER_PASS": "GhciCmdEndRenderPass",
        "CMD_DISPATCH_INDIRECT": "GhciCmdDispatchIndirect",
        "CMD_DISPATCH_BASE": "GhciCmdDispatchBase",
        "CMD_DISPATCH": "GhciCmdDispatch",
        "CMD_BARRIER": "GhciCmdBarrier",
        "CMD_EXECUTE_COMMANDS": "GhciCmdExecuteCommands",
        "CMD_FENCE": "GhciCmdFence",
        "CMD_WAIT_FENCE": "GhciCmdWaitFence",
        "CMD_WRITE_TIMESTAMP": "GhciCmdWriteTimestamp",
        "CMD_BEGIN_QUERY": "GhciCmdQuery",
        "CMD_END_QUERY": "GhciCmdQuery",
        "CMD_BARRIER2": "GhciCmdBarrier2",
        "CMD_WRITE_MEM": "GhciCmdWriteMem",
        "CMD_COPY_BUFFER": "GhciCmdCopyBuffer",
        "CMD_COPY_IMAGE": "GhciCmdCopyImage",
        "CMD_BLIT": "GhciCmdBlit",
        "CMD_FILL_BUFFER": "GhciCmdFillBuffer",
        "CMD_RESOLVE_IMAGE": "GhciCmdResolveImage",
        "CMD_COPY_BUFFER_TO_IMAGE": "GhciCmdCopyBufferToImage",
        "CMD_COPY_IMAGE_TO_BUFFER": "GhciCmdCopyImageToBuffer",
        "CMD_DISP_SET": "GhciCmdDispSet",
        "CMD_FLIP": "GhciCmdFlip",
        "CMD_DISP_SET_MODE": "GhciCmdDispSetMode",
        "CMD_DISP_QUERY_STATE": "GhciCmdDispQueryState",
        "CMD_DISP_SET_CURSOR": "GhciCmdDispSetCursor",
        "CMD_DISP_QUERY_MODES": "GhciCmdDispQueryModes",
        "CMD_DISP_EVENT_SETUP": "GhciCmdDispEventSetup",
        "CMD_DISP_I2C_XFER": "GhciCmdDispI2cXfer",
        "CMD_DISP_COMMIT": "GhciCmdDispCommit",
        "CMD_DISP_QUERY_PLANES": "GhciCmdDispQueryPlanes",
    }
    for op, name, fixed_dw in parsed["opcodes"]:
        if name == "CMD_LOAD_CONST_BUFFER":
            # Out of scope for display header task; only check if defined.
            lines.append(f"#ifdef GHCI_{name}")
            lines.append(f'    CHECK_EQ(GHCI_{name}, 0x{op:02x}u, "Opcode GHCI_{name}");')
            lines.append("#endif")
            continue
        lines.append(f'    CHECK_EQ(GHCI_{name}, 0x{op:02x}u, "Opcode GHCI_{name}");')
        if fixed_dw is not None and name in cmd_struct_map:
            st = cmd_struct_map[name]
            lines.append(
                f'    CHECK_EQ(sizeof({st}), {fixed_dw * 4}u, "sizeof({st}) == {fixed_dw}*4");'
            )

    # 5. CMD_DISP_COMMIT (0x58) details
    cc = parsed["commit"]
    lines.append(f'    CHECK_EQ(sizeof(GhciCmdDispCommit), {cc["bytes"]}u, "GhciCmdDispCommit bytes");')
    lines.append(f'    CHECK_EQ(sizeof(GhciCmdDispCommit) / 4u, {cc["dwords"]}u, "GhciCmdDispCommit dwords");')
    for dw_lo, dw_hi, fname in cc["dw_fields"]:
        if dw_hi == dw_lo + 1 and fname != "reserved":
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispCommit, {fname}_lo), {dw_lo * 4}u, "GhciCmdDispCommit.{fname}_lo");'
            )
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispCommit, {fname}_hi), {dw_hi * 4}u, "GhciCmdDispCommit.{fname}_hi");'
            )
        elif fname == "reserved":
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispCommit, reserved), {dw_lo * 4}u, "GhciCmdDispCommit.reserved");'
            )
            lines.append(
                f'    CHECK_EQ(sizeof(((GhciCmdDispCommit *)0)->reserved), {(dw_hi - dw_lo + 1) * 4}u, "GhciCmdDispCommit.reserved size");'
            )
        else:
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispCommit, {fname}), {dw_lo * 4}u, "GhciCmdDispCommit.{fname}");'
            )

    flag_union = 0
    for bit, name, hexv in cc["flags"]:
        flag_union |= 1 << bit
        lines.append(f'    CHECK_EQ({name}, (1u << {bit}), "{name} bit");')
        lines.append(f'    CHECK_EQ({name}, 0x{hexv:x}u, "{name} hex");')
    lines.append(
        f'    CHECK_EQ(GHCI_COMMIT_FLAGS_VALID_MASK, 0x{flag_union:x}u, "GHCI_COMMIT_FLAGS_VALID_MASK");'
    )

    pf = cc["primary_format"]
    pf_w = pf["fmt_hi"] - pf["fmt_lo"] + 1
    pf_mask = ((1 << pf_w) - 1) << pf["fmt_lo"]
    pf_valid = pf_mask | (1 << pf["alpha_bit"])
    lines.extend([
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_FMT_SHIFT, {pf["fmt_lo"]}u, "GHCI_COMMIT_PRIMARY_FMT_SHIFT");',
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_FMT_WIDTH, {pf_w}u, "GHCI_COMMIT_PRIMARY_FMT_WIDTH");',
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_FMT_MASK, 0x{pf_mask:x}u, "GHCI_COMMIT_PRIMARY_FMT_MASK");',
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_ALPHA_SHIFT, {pf["alpha_bit"]}u, "GHCI_COMMIT_PRIMARY_ALPHA_SHIFT");',
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_ALPHA_WIDTH, 1u, "GHCI_COMMIT_PRIMARY_ALPHA_WIDTH");',
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_ALPHA_PREMULTIPLIED, (1u << {pf["alpha_bit"]}), "GHCI_COMMIT_PRIMARY_ALPHA_PREMULTIPLIED");',
        f'    CHECK_EQ(GHCI_COMMIT_PRIMARY_FORMAT_VALID_MASK, 0x{pf_valid:x}u, "GHCI_COMMIT_PRIMARY_FORMAT_VALID_MASK");',
    ])

    vf = cc["video_format"]
    vf_id_w = vf["id_hi"] - vf["id_lo"] + 1
    vf_id_m = ((1 << vf_id_w) - 1) << vf["id_lo"]
    vf_mat_w = vf["mat_hi"] - vf["mat_lo"] + 1
    vf_mat_m = ((1 << vf_mat_w) - 1) << vf["mat_lo"]
    vf_lay_w = vf["layout_hi"] - vf["layout_lo"] + 1
    vf_lay_m = ((1 << vf_lay_w) - 1) << vf["layout_lo"]
    vf_valid = (
        vf_id_m
        | vf_mat_m
        | (1 << vf["full_range_bit"])
        | (1 << vf["chroma_x_bit"])
        | (1 << vf["chroma_y_bit"])
        | vf_lay_m
    )
    lines.extend([
        f'    CHECK_EQ({vf["nv12_name"]}, 0x{vf["nv12_val"]:02x}u, "{vf["nv12_name"]}");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_ID_SHIFT, {vf["id_lo"]}u, "GHCI_VIDEO_FMT_ID_SHIFT");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_ID_WIDTH, {vf_id_w}u, "GHCI_VIDEO_FMT_ID_WIDTH");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_ID_MASK, 0x{vf_id_m:x}u, "GHCI_VIDEO_FMT_ID_MASK");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_MATRIX_SHIFT, {vf["mat_lo"]}u, "GHCI_VIDEO_FMT_MATRIX_SHIFT");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_MATRIX_WIDTH, {vf_mat_w}u, "GHCI_VIDEO_FMT_MATRIX_WIDTH");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_MATRIX_MASK, 0x{vf_mat_m:x}u, "GHCI_VIDEO_FMT_MATRIX_MASK");',
        f'    CHECK_EQ(GHCI_VIDEO_MATRIX_BT601, {vf["bt601"]}u, "GHCI_VIDEO_MATRIX_BT601");',
        f'    CHECK_EQ(GHCI_VIDEO_MATRIX_BT709, {vf["bt709"]}u, "GHCI_VIDEO_MATRIX_BT709");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_FULL_RANGE_SHIFT, {vf["full_range_bit"]}u, "GHCI_VIDEO_FMT_FULL_RANGE_SHIFT");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_FULL_RANGE, (1u << {vf["full_range_bit"]}), "GHCI_VIDEO_FMT_FULL_RANGE");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_CHROMA_X_CENTRE_SHIFT, {vf["chroma_x_bit"]}u, "GHCI_VIDEO_FMT_CHROMA_X_CENTRE_SHIFT");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_CHROMA_X_CENTRE, (1u << {vf["chroma_x_bit"]}), "GHCI_VIDEO_FMT_CHROMA_X_CENTRE");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_CHROMA_Y_TOP_SHIFT, {vf["chroma_y_bit"]}u, "GHCI_VIDEO_FMT_CHROMA_Y_TOP_SHIFT");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_CHROMA_Y_TOP, (1u << {vf["chroma_y_bit"]}), "GHCI_VIDEO_FMT_CHROMA_Y_TOP");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_LAYOUT_SHIFT, {vf["layout_lo"]}u, "GHCI_VIDEO_FMT_LAYOUT_SHIFT");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_LAYOUT_WIDTH, {vf_lay_w}u, "GHCI_VIDEO_FMT_LAYOUT_WIDTH");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_LAYOUT_MASK, 0x{vf_lay_m:x}u, "GHCI_VIDEO_FMT_LAYOUT_MASK");',
        f'    CHECK_EQ(GHCI_VIDEO_LAYOUT_LINEAR, {vf["layout_linear"]}u, "GHCI_VIDEO_LAYOUT_LINEAR");',
        f'    CHECK_EQ(GHCI_VIDEO_FMT_VALID_MASK, 0x{vf_valid:x}u, "GHCI_VIDEO_FMT_VALID_MASK");',
    ])

    for name, (lo_hi, lo_lo, hi_hi, hi_lo) in cc["xy_ranges"].items():
        lo_w = lo_hi - lo_lo + 1
        hi_w = hi_hi - hi_lo + 1
        lo_m = ((1 << lo_w) - 1) << lo_lo
        hi_m = ((1 << hi_w) - 1) << hi_lo
        lines.extend([
            f'    CHECK_EQ(GHCI_DISP_XY_LO_SHIFT, {lo_lo}u, "{name} lo shift");',
            f'    CHECK_EQ(GHCI_DISP_XY_LO_WIDTH, {lo_w}u, "{name} lo width");',
            f'    CHECK_EQ(GHCI_DISP_XY_LO_MASK, 0x{lo_m:08x}u, "{name} lo mask");',
            f'    CHECK_EQ(GHCI_DISP_XY_HI_SHIFT, {hi_lo}u, "{name} hi shift");',
            f'    CHECK_EQ(GHCI_DISP_XY_HI_WIDTH, {hi_w}u, "{name} hi width");',
            f'    CHECK_EQ(GHCI_DISP_XY_HI_MASK, 0x{hi_m:08x}u, "{name} hi mask");',
        ])

    # 6. CMD_DISP_QUERY_PLANES (0x59) details
    qp = parsed["query_planes"]
    lines.extend([
        f'    CHECK_EQ(sizeof(GhciCmdDispQueryPlanes), {qp["bytes"]}u, "GhciCmdDispQueryPlanes bytes");',
        f'    CHECK_EQ(sizeof(GhciCmdDispQueryPlanes) / 4u, {qp["dwords"]}u, "GhciCmdDispQueryPlanes dwords");',
        f'    CHECK_EQ(GHCI_DISP_FLAG_COMP_WRITE, (1u << {qp["comp_write_bit"]}), "GHCI_DISP_FLAG_COMP_WRITE");',
        f'    CHECK_EQ(GHCI_DISP_FLAG_COMP_IRQ, (1u << {qp["comp_irq_bit"]}), "GHCI_DISP_FLAG_COMP_IRQ");',
        f'    CHECK_EQ(GHCI_DISP_QUERY_PLANES_MIN_BYTES, {qp["min_bytes"]}u, "GHCI_DISP_QUERY_PLANES_MIN_BYTES");',
    ])
    for dw_lo, dw_hi, fname in qp["dw_fields"]:
        if dw_hi == dw_lo + 1:
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispQueryPlanes, {fname}_lo), {dw_lo * 4}u, "GhciCmdDispQueryPlanes.{fname}_lo");'
            )
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispQueryPlanes, {fname}_hi), {dw_hi * 4}u, "GhciCmdDispQueryPlanes.{fname}_hi");'
            )
        else:
            lines.append(
                f'    CHECK_EQ(offsetof(GhciCmdDispQueryPlanes, {fname}), {dw_lo * 4}u, "GhciCmdDispQueryPlanes.{fname}");'
            )

    # 7. Cursor 2-bpp format values (§7.3, §13.5)
    cur = parsed["cursor"]
    lines.extend([
        f'    CHECK_EQ(GHCI_DISP_CURSOR_SIZE, {cur["size_px"]}u, "GHCI_DISP_CURSOR_SIZE");',
        f'    CHECK_EQ(GHCI_CURSOR_FMT_BGRA8, {cur["fmt_bgra8"]}u, "GHCI_CURSOR_FMT_BGRA8");',
        f'    CHECK_EQ(GHCI_CURSOR_FMT_2BPP, {cur["fmt_2bpp"]}u, "GHCI_CURSOR_FMT_2BPP");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_ROW_BYTES, {cur["row_bytes"]}u, "GHCI_CURSOR_2BPP_ROW_BYTES");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_BYTES, {cur["total_bytes"]}u, "GHCI_CURSOR_2BPP_BYTES");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_ALIGN, {cur["align_2bpp"]}u, "GHCI_CURSOR_2BPP_ALIGN");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_TRANSPARENT, {cur["px_vals"]["Transparent"]}u, "GHCI_CURSOR_2BPP_TRANSPARENT");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_INVERT, {cur["px_vals"]["Inverted"]}u, "GHCI_CURSOR_2BPP_INVERT");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_BLACK, {cur["px_vals"]["Black"]}u, "GHCI_CURSOR_2BPP_BLACK");',
        f'    CHECK_EQ(GHCI_CURSOR_2BPP_WHITE, {cur["px_vals"]["White"]}u, "GHCI_CURSOR_2BPP_WHITE");',
    ])

    # 8. GhciDisplayState (§13.2)
    ds = parsed["display_state"]
    lines.extend([
        f'    CHECK_EQ(GHCI_DISP_STATE_BASE_BYTES, {ds["base_bytes"]}u, "GHCI_DISP_STATE_BASE_BYTES");',
        f'    CHECK_EQ(GHCI_DISP_STATE_UNDERLAY_BYTES, {ds["full_bytes"]}u, "GHCI_DISP_STATE_UNDERLAY_BYTES");',
        f'    CHECK_EQ(sizeof(GhciDisplayState), {ds["full_bytes"]}u, "sizeof(GhciDisplayState)");',
    ])
    for bit, name in ds["state_flags"]:
        lines.append(
            f'    CHECK_EQ(GHCI_DISP_STATE_{name}, (1u << {bit}), "GHCI_DISP_STATE_{name}");'
        )
    for off, end_off, name in ds["fields"]:
        lines.append(
            f'    CHECK_EQ(offsetof(GhciDisplayState, {name}), 0x{off:02x}u, "GhciDisplayState.{name} offset");'
        )
        if end_off is not None:
            lines.append(
                f'    CHECK_EQ(sizeof(((GhciDisplayState *)0)->{name}), {end_off - off + 1}u, "GhciDisplayState.{name} size");'
            )

    # 9. GhciDisplayPlaneCaps (§13.2)
    pc = parsed["plane_caps"]
    lines.extend([
        f'    CHECK_EQ(sizeof(GhciDisplayPlaneCaps), {pc["bytes"]}u, "sizeof(GhciDisplayPlaneCaps)");',
        f'    CHECK_EQ(GHCI_DISP_PLANE_MAX_FORMATS, {pc["max_formats"]}u, "GHCI_DISP_PLANE_MAX_FORMATS");',
        f'    CHECK_EQ(GHCI_DISP_PLANE_SCALE_ONE_Q8, 0x{pc["scale_one_q8"]:x}u, "GHCI_DISP_PLANE_SCALE_ONE_Q8");',
        f'    CHECK_EQ(GHCI_DISP_LAYOUT_FLAG_LINEAR, (1u << {pc["layout_linear_bit"]}), "GHCI_DISP_LAYOUT_FLAG_LINEAR");',
    ])
    pf_union = 0
    for bit, name in pc["plane_flags"]:
        pf_union |= 1 << bit
        lines.append(
            f'    CHECK_EQ(GHCI_DISP_PLANE_FLAG_{name}, (1u << {bit}), "GHCI_DISP_PLANE_FLAG_{name}");'
        )
    lines.append(
        f'    CHECK_EQ(GHCI_DISP_PLANE_FLAGS_VALID_MASK, 0x{pf_union:x}u, "GHCI_DISP_PLANE_FLAGS_VALID_MASK");'
    )
    colour_macro_map = {
        "BT.601 limited": "GHCI_DISP_COLOUR_BT601_LIMITED",
        "BT.709 limited": "GHCI_DISP_COLOUR_BT709_LIMITED",
        "BT.601 full": "GHCI_DISP_COLOUR_BT601_FULL",
        "BT.709 full": "GHCI_DISP_COLOUR_BT709_FULL",
    }
    cf_union = 0
    for bit, label in pc["colour_flags"]:
        cf_union |= 1 << bit
        macro = colour_macro_map[label]
        lines.append(f'    CHECK_EQ({macro}, (1u << {bit}), "{macro}");')
    lines.append(
        f'    CHECK_EQ(GHCI_DISP_COLOUR_FLAGS_VALID_MASK, 0x{cf_union:x}u, "GHCI_DISP_COLOUR_FLAGS_VALID_MASK");'
    )
    for off, end_off, name in pc["fields"]:
        lines.append(
            f'    CHECK_EQ(offsetof(GhciDisplayPlaneCaps, {name}), 0x{off:02x}u, "GhciDisplayPlaneCaps.{name} offset");'
        )
        if end_off is not None:
            lines.append(
                f'    CHECK_EQ(sizeof(((GhciDisplayPlaneCaps *)0)->{name}), {end_off - off + 1}u, "GhciDisplayPlaneCaps.{name} size");'
            )

    # 10. Events and DISP_ERROR codes (§13.2)
    ev = parsed["events_errors"]
    for code, name in ev["events"]:
        lines.append(f'    CHECK_EQ(GHCI_DISP_EVENT_{name}, {code}u, "GHCI_DISP_EVENT_{name}");')
    for code, name in ev["errors"]:
        lines.append(f'    CHECK_EQ(GHCI_DISP_ERR_{name}, {code}u, "GHCI_DISP_ERR_{name}");')

    lines.extend([
        '    if (failures != 0u) {',
        '        fprintf(stderr, "FAIL spec-vs-header: %u/%u checks failed\\n", failures, checks);',
        "        return 1;",
        "    }",
        '    printf("PASS spec-vs-header: %u checks\\n", checks);',
        "    return 0;",
        "}",
        "",
    ])
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--spec", default="spec/ghci-1.1.md")
    ap.add_argument("--include-dir", default="include")
    ap.add_argument("--build-dir", default="build/area/hdrcheck")
    ap.add_argument("--cc", default="gcc")
    ap.add_argument("--cxx", default="g++")
    ap.add_argument("--arches", default="-m64,-m32", help="Comma-separated arch flags")
    args = ap.parse_args()

    spec = read_text(args.spec)
    parsed = {
        "word18_bits": parse_word18_bits(spec),
        "cap_words": parse_cap_words_table(spec),
        "opcodes": parse_opcode_table(spec),
        "commit": parse_cmd_disp_commit(spec),
        "query_planes": parse_cmd_disp_query_planes(spec),
        "cursor": parse_cursor_2bpp(spec),
        "display_state": parse_display_state(spec),
        "plane_caps": parse_display_plane_caps(spec),
        "events_errors": parse_display_events_and_errors(spec),
        "minor0_pt": parse_minor0_passthrough(spec),
    }

    os.makedirs(args.build_dir, exist_ok=True)
    probe_c = os.path.join(args.build_dir, "spec_probe.c")
    with open(probe_c, "w", encoding="utf-8") as f:
        f.write(generate_probe_c(parsed))

    arches = [a.strip() for a in args.arches.split(",") if a.strip()]
    for arch in arches:
        tag = arch.lstrip("-")
        # Header-only compile checks (C11 and C++11, each header standalone)
        for hdr in ("ghci_regs.h", "ghci_cmd.h"):
            stub = os.path.join(args.build_dir, f"only_{hdr.replace('.', '_')}.c")
            with open(stub, "w", encoding="utf-8") as sf:
                sf.write(f'#include "{hdr}"\n')
            for lang, comp, std in (("c", args.cc, "-std=c11"), ("c++", args.cxx, "-std=c++11")):
                obj = os.path.join(args.build_dir, f"only_{hdr}_{lang.replace('+', 'p')}_{tag}.o")
                cmd_only = [
                    comp, arch, std, "-Wall", "-Wextra", "-Werror",
                    f"-I{args.include_dir}", "-x", lang, "-c", stub, "-o", obj,
                ]
                r_only = subprocess.run(cmd_only, capture_output=True, text=True)
                if r_only.returncode != 0:
                    sys.stderr.write(f"FAIL header-only ({lang} {arch} {hdr}):\n{r_only.stderr}")
                    return 1

        # Spec-parsed probe in C11 and C++11
        for lang, comp, std in (("c", args.cc, "-std=c11"), ("c++", args.cxx, "-std=c++11")):
            ltag = lang.replace("+", "p")
            obj = os.path.join(args.build_dir, f"spec_probe_{ltag}_{tag}.o")
            exe = os.path.join(args.build_dir, f"spec_probe_{ltag}_{tag}")
            cmd_c = [
                comp, arch, std, "-Wall", "-Wextra", "-Werror",
                f"-I{args.include_dir}", "-x", lang, "-c", probe_c, "-o", obj,
            ]
            rc = subprocess.run(cmd_c, capture_output=True, text=True)
            if rc.returncode != 0:
                sys.stderr.write(f"FAIL compile ({lang} {arch}): {' '.join(cmd_c)}\n{rc.stderr}")
                return 1
            cmd_l = [args.cc, arch, obj, "-o", exe]
            rl = subprocess.run(cmd_l, capture_output=True, text=True)
            if rl.returncode != 0:
                sys.stderr.write(f"FAIL link ({lang} {arch}): {' '.join(cmd_l)}\n{rl.stderr}")
                return 1
            r2 = subprocess.run([exe], capture_output=True, text=True)
            sys.stdout.write(f"[{lang} {arch}] {r2.stdout}")
            if r2.stderr:
                sys.stderr.write(f"[{lang} {arch}] {r2.stderr}")
            if r2.returncode != 0:
                return r2.returncode
    return 0


if __name__ == "__main__":
    sys.exit(main())
