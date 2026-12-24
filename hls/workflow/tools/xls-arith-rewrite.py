#!/usr/bin/env python3
"""
xls-arith-rewrite.py: Post-opt_main IR-to-FFI rewriter (Stage 2).
Replaces combinational integer arithmetic ops (add, sub, neg, shll, shrl, shra,
umul, smul) in .opt.ir with #[ffi_proto] helper functions invoking library arith
modules (default: hw_add, hw_sub, hw_shift, hw_mul; configurable via --prefix)
so codegen_main emits arith-lint=0 RTL.
"""
import argparse
import re
import sys

FORBIDDEN_OPS = {"udiv", "sdiv", "umod", "smod", "umulp", "smulp"}
TARGET_OPS = {"add", "sub", "neg", "shll", "shrl", "shra", "umul", "smul"}

NODE_RE = re.compile(
    r"^(\s*)([A-Za-z0-9_.$]+)\s*:\s*([^=]+?)\s*=\s*([a-zA-Z0-9_]+)\((.*)\)\s*$"
)
PROC_HDR_RE = re.compile(r"^(?:top\s+)?proc\s+([^(<]+)(?:<([^>]*)>)?\((.*)\)\s*\{\s*$")
FN_HDR_RE = re.compile(r"^(?:top\s+)?fn\s+([^(]+)\((.*)\)\s*->\s*([^{]+)\{\s*$")


def split_top_level(text: str, sep: str = ","):
    parts = []
    cur = []
    depth_p = depth_b = depth_c = 0
    for ch in text:
        if ch == "(":
            depth_p += 1
        elif ch == ")":
            depth_p -= 1
        elif ch == "[":
            depth_b += 1
        elif ch == "]":
            depth_b -= 1
        elif ch == "{":
            depth_c += 1
        elif ch == "}":
            depth_c -= 1
        if ch == sep and depth_p == 0 and depth_b == 0 and depth_c == 0:
            parts.append("".join(cur).strip())
            cur = []
        else:
            cur.append(ch)
    tail = "".join(cur).strip()
    if tail:
        parts.append(tail)
    return parts


def parse_bits_width(type_str: str):
    m = re.fullmatch(r"bits\[(\d+)\]", type_str.strip())
    return int(m.group(1)) if m else None


def delay_ps_for(op: str, out_w: int, a_w: int, b_w: int) -> int:
    if op in ("add", "sub", "neg"):
        return 50 + 5 * out_w
    if op in ("shll", "shrl", "shra"):
        return 80 + 4 * out_w
    if op in ("umul", "smul"):
        return 200 + 8 * max(a_w, b_w)
    return 100


def make_ffi_func(
    op: str, out_w: int, a_w: int, b_w: int, next_id: list[int], prefix: str = "hw_"
) -> tuple[str, str]:
    def alloc_id() -> int:
        val = next_id[0]
        next_id[0] += 1
        return val

    dly = delay_ps_for(op, out_w, a_w, b_w)
    if op == "add":
        fn = f"__{prefix}add_{out_w}"
        id1, id2, id3 = alloc_id(), alloc_id(), alloc_id()
        tpl = (
            f"{prefix}add #(.W({out_w})) {{fn}} "
            f"(.a({{a}}), .b({{b}}), .ci(1\\'b0), .s({{return}}), .co())"
        )
        body = (
            f'#[ffi_proto("""code_template: "{tpl}"\ndelay_ps: {dly}\n""")]\n'
            f"fn {fn}(a: bits[{a_w}] id={id1}, b: bits[{b_w}] id={id2}) -> bits[{out_w}] {{\n"
            f"  ret add.{id3}: bits[{out_w}] = add(a, b, id={id3})\n"
            f"}}\n"
        )
        return fn, body

    if op == "sub":
        fn = f"__{prefix}sub_{out_w}"
        id1, id2, id3 = alloc_id(), alloc_id(), alloc_id()
        tpl = (
            f"{prefix}sub #(.W({out_w})) {{fn}} "
            f"(.a({{a}}), .b({{b}}), .bi(1\\'b0), .d({{return}}), .bo())"
        )
        body = (
            f'#[ffi_proto("""code_template: "{tpl}"\ndelay_ps: {dly}\n""")]\n'
            f"fn {fn}(a: bits[{a_w}] id={id1}, b: bits[{b_w}] id={id2}) -> bits[{out_w}] {{\n"
            f"  ret sub.{id3}: bits[{out_w}] = sub(a, b, id={id3})\n"
            f"}}\n"
        )
        return fn, body

    if op == "neg":
        fn = f"__{prefix}neg_{out_w}"
        id1, id2 = alloc_id(), alloc_id()
        tpl = (
            f"{prefix}sub #(.W({out_w})) {{fn}} "
            f"(.a({out_w}\\'d0), .b({{a}}), .bi(1\\'b0), .d({{return}}), .bo())"
        )
        body = (
            f'#[ffi_proto("""code_template: "{tpl}"\ndelay_ps: {dly}\n""")]\n'
            f"fn {fn}(a: bits[{a_w}] id={id1}) -> bits[{out_w}] {{\n"
            f"  ret neg.{id2}: bits[{out_w}] = neg(a, id={id2})\n"
            f"}}\n"
        )
        return fn, body

    if op in ("shll", "shrl", "shra"):
        fn = f"__{prefix}{op}_{out_w}_{b_w}"
        id1, id2, id3 = alloc_id(), alloc_id(), alloc_id()
        dir_val = 2 if op == "shll" else 1
        left_val = "1\\'b1" if op == "shll" else "1\\'b0"
        arith_val = "1\\'b1" if op == "shra" else "1\\'b0"
        tpl = (
            f"{prefix}shift #(.W({out_w}), .SW({b_w}), .DIR({dir_val})) {{fn}} "
            f"(.a({{a}}), .amt({{b}}), .left({left_val}), .arith({arith_val}), .y({{return}}))"
        )
        body = (
            f'#[ffi_proto("""code_template: "{tpl}"\ndelay_ps: {dly}\n""")]\n'
            f"fn {fn}(a: bits[{a_w}] id={id1}, b: bits[{b_w}] id={id2}) -> bits[{out_w}] {{\n"
            f"  ret {op}.{id3}: bits[{out_w}] = {op}(a, b, id={id3})\n"
            f"}}\n"
        )
        return fn, body

    if op in ("umul", "smul"):
        fn = f"__{prefix}{op}_{out_w}_{a_w}_{b_w}"
        id1, id2, id3 = alloc_id(), alloc_id(), alloc_id()
        is_signed = 1 if op == "smul" else 0
        full_w = a_w + b_w
        if full_w == out_w:
            tpl = (
                f"{prefix}mul #(.AW({a_w}), .BW({b_w}), .SIGNED({is_signed}), .LAT(0)) {{fn}} "
                f"(.clk(1\\'b0), .en(1\\'b1), .a({{a}}), .b({{b}}), .p({{return}}))"
            )
        elif full_w > out_w:
            tpl = (
                f"wire [{full_w-1}:0] {{fn}}_full; "
                f"{prefix}mul #(.AW({a_w}), .BW({b_w}), .SIGNED({is_signed}), .LAT(0)) {{fn}} "
                f"(.clk(1\\'b0), .en(1\\'b1), .a({{a}}), .b({{b}}), .p({{fn}}_full)); "
                f"assign {{return}} = {{fn}}_full[{out_w-1}:0]; "
                f"wire {{fn}}_unused_ok = &{{{{1\\'b0, {{fn}}_full[{full_w-1}:{out_w}]}}}}"
            )
        else:
            raise ValueError(f"Unsupported {op} with out_w={out_w} > a_w+b_w={full_w}")
        body = (
            f'#[ffi_proto("""code_template: "{tpl}"\ndelay_ps: {dly}\n""")]\n'
            f"fn {fn}(a: bits[{a_w}] id={id1}, b: bits[{b_w}] id={id2}) -> bits[{out_w}] {{\n"
            f"  ret {op}.{id3}: bits[{out_w}] = {op}(a, b, id={id3})\n"
            f"}}\n"
        )
        return fn, body

    raise ValueError(f"Unhandled op {op}")


def rewrite_ir(lines: list[str], prefix: str = "hw_") -> tuple[list[str], dict[str, int]]:
    # Pass 1: collect node types inside the top proc/fn and max id across file.
    types: dict[str, str] = {}
    top_idx = None
    max_id = 0
    for m_id in re.finditer(r"\bid=(\d+)", "".join(lines)):
        max_id = max(max_id, int(m_id.group(1)))
    next_id = [max_id + 100]
    for idx, line in enumerate(lines):
        s = line.strip()
        if s.startswith("top proc ") or s.startswith("top fn "):
            top_idx = idx
            m_p = PROC_HDR_RE.match(s)
            m_f = FN_HDR_RE.match(s)
            if m_p:
                for p in split_top_level(m_p.group(3)):
                    if ":" in p:
                        pname, pty = p.split(":", 1)
                        # strip pos=[...] or init=...
                        pty = re.sub(r"\s+pos=.*", "", pty).strip()
                        types[pname.strip()] = pty
            elif m_f:
                for p in split_top_level(m_f.group(2)):
                    if ":" in p:
                        pname, pty = p.split(":", 1)
                        pty = re.sub(r"\s+id=\d+.*", "", pty).strip()
                        types[pname.strip()] = pty
            continue
        m = NODE_RE.match(line)
        if m:
            types[m.group(2)] = m.group(3).strip()

    if top_idx is None:
        raise RuntimeError("No 'top proc' or 'top fn' found in IR")

    # Pass 2: rewrite target ops
    ffi_defs: dict[str, str] = {}
    counts: dict[str, int] = {}
    out_lines: list[str] = []
    in_top = False

    for idx, line in enumerate(lines):
        if idx == top_idx:
            in_top = True
        if not in_top:
            out_lines.append(line)
            continue

        m = NODE_RE.match(line)
        if not m:
            out_lines.append(line)
            continue

        indent, name, ty_str, op, args_str = m.groups()
        if op in FORBIDDEN_OPS:
            raise RuntimeError(f"Forbidden arithmetic op '{op}' remained in opt.ir: {line.strip()}")

        if op not in TARGET_OPS:
            out_lines.append(line)
            continue

        out_w = parse_bits_width(ty_str)
        if out_w is None:
            raise RuntimeError(f"Non-bits output type for {op}: {ty_str}")
        if op in ("add", "sub") and out_w >= 64:
            raise RuntimeError(f"Wide {op} ({out_w}-bit) remained in opt.ir: {line.strip()}")

        args = split_top_level(args_str)
        pos_args = [a for a in args if "=" not in a]
        kw_args = [a for a in args if "=" in a]

        if op == "neg":
            assert len(pos_args) == 1
            a_name = pos_args[0]
            a_w = parse_bits_width(types[a_name])
            b_w = a_w
        else:
            assert len(pos_args) == 2
            a_name, b_name = pos_args
            a_w = parse_bits_width(types[a_name])
            b_w = parse_bits_width(types[b_name])

        if a_w is None or b_w is None:
            raise RuntimeError(f"Missing operand width for {line.strip()}")

        fn_name, fn_body = make_ffi_func(op, out_w, a_w, b_w, next_id, prefix=prefix)
        if fn_name not in ffi_defs:
            ffi_defs[fn_name] = fn_body
        counts[fn_name] = counts.get(fn_name, 0) + 1

        new_name = name
        if name.startswith(f"{op}."):
            new_name = f"ffi_{op}_{name[len(op)+1:]}"

        new_args = ", ".join(pos_args + [f"to_apply={fn_name}"] + kw_args)
        out_lines.append((indent, name, new_name, ty_str, new_args))

    # Apply any node renames across all lines in top
    renames = {}
    for item in out_lines:
        if isinstance(item, tuple):
            _, old_n, new_n, _, _ = item
            if old_n != new_n:
                renames[old_n] = new_n

    rename_re = None
    if renames:
        # Sort longest first to avoid partial matches
        alts = "|".join(re.escape(k) for k in sorted(renames, key=len, reverse=True))
        rename_re = re.compile(rf"(?<![A-Za-z0-9_.$])({alts})(?![A-Za-z0-9_.$])")

    rewritten_lines: list[str] = []
    for idx, item in enumerate(out_lines):
        if isinstance(item, tuple):
            indent, _, new_name, ty_str, new_args = item
            if rename_re is not None:
                new_args = rename_re.sub(lambda m: renames[m.group(1)], new_args)
            rewritten_lines.append(f"{indent}{new_name}: {ty_str} = invoke({new_args})\n")
        else:
            if idx >= top_idx and rename_re is not None:
                item = rename_re.sub(lambda m: renames[m.group(1)], item)
            rewritten_lines.append(item)

    # Insert ffi_defs right before top_idx
    final_lines = rewritten_lines[:top_idx] + [ffi_defs[k] + "\n" for k in sorted(ffi_defs)] + rewritten_lines[top_idx:]
    return final_lines, counts


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("input_ir")
    ap.add_argument("output_ir")
    ap.add_argument("--prefix", default="hw_", help="Library module prefix (default: hw_, or am_)")
    args = ap.parse_args()

    with open(args.input_ir, "r", encoding="utf-8") as f:
        lines = f.readlines()

    new_lines, counts = rewrite_ir(lines, prefix=args.prefix)
    with open(args.output_ir, "w", encoding="utf-8") as f:
        f.writelines(new_lines)

    total = sum(counts.values())
    print(f"xls-arith-rewrite: replaced {total} op(s): {counts}", file=sys.stderr)


if __name__ == "__main__":
    main()
