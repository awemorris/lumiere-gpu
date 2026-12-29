#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Audits zed/src/drivers/gpu/gpu.c lexically to confirm that every ioctl path
# reaching handle_fd_install() originates strictly from the four allowed ioctl
# commands:
#   GPU_RESOURCE_EXPORT
#   GPU_ALLOCATION_EXPORT
#   GPU_FENCE_CREATE
#   GPU_DISPLAY_FENCE
#
# Fails if any new call site, unresolvable function chain, or unexpected ioctl
# command reaches handle_fd_install().

import re
import sys
from pathlib import Path

ALLOWED_IOCTLS = {
    "GPU_RESOURCE_EXPORT",
    "GPU_ALLOCATION_EXPORT",
    "GPU_FENCE_CREATE",
    "GPU_DISPLAY_FENCE",
}

FUNC_HEADER_RE = re.compile(
    r"^(?:static\s+)?[A-Za-z_][A-Za-z0-9_\s\*]*\n([A-Za-z_][A-Za-z0-9_]*)\s*\([^;]*?\)\s*\n\{",
    re.M,
)

CALL_RE = re.compile(r"\b([A-Za-z_][A-Za-z0-9_]*)\s*\(")
IOCTL_CASE_RE = re.compile(r"\bcase\s+(GPU_[A-Z0-9_]+)\s*:")
IOCTL_EQ_RE = re.compile(r"\bcommand\s*==\s*(GPU_[A-Z0-9_]+)\b")


def strip_comments_and_strings(text):
    """Replaces C comments and string literals with spaces while keeping newlines."""
    out = []
    i = 0
    n = len(text)
    while i < n:
        ch = text[i]
        if ch == "/" and i + 1 < n and text[i + 1] == "*":
            out.append("  ")
            i += 2
            while i + 1 < n and not (text[i] == "*" and text[i + 1] == "/"):
                out.append("\n" if text[i] == "\n" else " ")
                i += 1
            if i + 1 < n:
                out.append("  ")
                i += 2
            continue
        if ch == "/" and i + 1 < n and text[i + 1] == "/":
            while i < n and text[i] != "\n":
                out.append(" ")
                i += 1
            continue
        if ch in ('"', "'"):
            quote = ch
            out.append(" ")
            i += 1
            while i < n:
                if text[i] == "\\" and i + 1 < n:
                    out.append("  ")
                    i += 2
                    continue
                if text[i] == quote:
                    out.append(" ")
                    i += 1
                    break
                out.append("\n" if text[i] == "\n" else " ")
                i += 1
            continue
        out.append(ch)
        i += 1
    return "".join(out)


def parse_functions(clean_text):
    """Returns dict mapping function_name -> body_text (without outer braces)."""
    funcs = {}
    for match in FUNC_HEADER_RE.finditer(clean_text):
        name = match.group(1)
        brace_pos = match.end() - 1
        depth = 0
        pos = brace_pos
        n = len(clean_text)
        while pos < n:
            if clean_text[pos] == "{":
                depth += 1
            elif clean_text[pos] == "}":
                depth -= 1
                if depth == 0:
                    funcs[name] = clean_text[brace_pos + 1 : pos]
                    break
            pos += 1
    return funcs


def extract_dispatch_map(func_body, callee_names):
    """
    Maps each callee function called inside a dispatcher (gpu_ioctl_route or
    gpu_fence_ioctl) to the set of GPU_* ioctl commands gating that call.
    """
    mapping = {}

    # 1. Handle switch(command) case GPU_...: ... callee(...); ... break;
    case_matches = list(IOCTL_CASE_RE.finditer(func_body))
    for idx, m in enumerate(case_matches):
        cmd = m.group(1)
        start = m.end()
        end = case_matches[idx + 1].start() if idx + 1 < len(case_matches) else len(func_body)
        # Collect consecutive fallthrough case labels up to the first break/return.
        chunk = func_body[start:end]
        break_pos = chunk.find("break;")
        if break_pos != -1:
            chunk = chunk[:break_pos]
        for call in CALL_RE.finditer(chunk):
            callee = call.group(1)
            if callee in callee_names:
                mapping.setdefault(callee, set()).add(cmd)

    # 2. Handle if (command == GPU_... || ...) { ... callee(...); ... }
    #    and single-statement if (command == GPU_...) callee(...);
    pos = 0
    while True:
        if_idx = func_body.find("if", pos)
        if if_idx == -1:
            break
        if if_idx > 0 and (func_body[if_idx - 1].isalnum() or func_body[if_idx - 1] == "_"):
            pos = if_idx + 2
            continue
        paren_start = func_body.find("(", if_idx + 2)
        if paren_start == -1:
            break
        if func_body[if_idx + 2 : paren_start].strip() != "":
            pos = if_idx + 2
            continue
        depth = 0
        p = paren_start
        while p < len(func_body):
            if func_body[p] == "(":
                depth += 1
            elif func_body[p] == ")":
                depth -= 1
                if depth == 0:
                    break
            p += 1
        cond = func_body[paren_start + 1 : p]
        cmds = set(IOCTL_EQ_RE.findall(cond))
        if cmds:
            rest_start = p + 1
            while rest_start < len(func_body) and func_body[rest_start].isspace():
                rest_start += 1
            if rest_start < len(func_body) and func_body[rest_start] == "{":
                bdepth = 0
                b = rest_start
                while b < len(func_body):
                    if func_body[b] == "{":
                        bdepth += 1
                    elif func_body[b] == "}":
                        bdepth -= 1
                        if bdepth == 0:
                            break
                    b += 1
                stmt = func_body[rest_start + 1 : b]
            else:
                semi = func_body.find(";", rest_start)
                stmt = func_body[rest_start : semi if semi != -1 else len(func_body)]
            for call in CALL_RE.finditer(stmt):
                callee = call.group(1)
                if callee in callee_names:
                    mapping.setdefault(callee, set()).update(cmds)
        pos = p + 1

    return mapping


def main():
    vendor_dir = Path(__file__).resolve().parent.parent.parent
    gpu_dir = vendor_dir / "zed" / "src" / "drivers" / "gpu"
    gpu_c = gpu_dir / "gpu.c"

    if not gpu_c.is_file():
        print("reply-ioctls: missing %s" % gpu_c, file=sys.stderr)
        return 1

    # Verify no other mirrored source file under zed/src/drivers/gpu/ calls handle_fd_install.
    for path in sorted(gpu_dir.rglob("*.c")):
        text = strip_comments_and_strings(path.read_text(encoding="utf-8", errors="replace"))
        if re.search(r"\bhandle_fd_install\s*\(", text) and path != gpu_c:
            print("reply-ioctls: unexpected handle_fd_install() outside gpu.c: %s" % path, file=sys.stderr)
            return 1

    clean = strip_comments_and_strings(gpu_c.read_text(encoding="utf-8", errors="replace"))
    funcs = parse_functions(clean)
    if "gpu_ioctl_route" not in funcs:
        print("reply-ioctls: could not locate gpu_ioctl_route() in gpu.c", file=sys.stderr)
        return 1

    # Build reverse call graph across all functions in gpu.c.
    callers_of = {}
    for fname, body in funcs.items():
        for m in CALL_RE.finditer(body):
            callee = m.group(1)
            if callee == "handle_fd_install" or callee in funcs:
                callers_of.setdefault(callee, set()).add(fname)

    # Verify there is at least one call to handle_fd_install().
    direct_callers = callers_of.get("handle_fd_install", set())
    if not direct_callers:
        print("reply-ioctls: no handle_fd_install() call found in gpu.c", file=sys.stderr)
        return 1

    # Traverse backwards from handle_fd_install() up to dispatchers.
    route_map = extract_dispatch_map(funcs["gpu_ioctl_route"], set(funcs.keys()))
    fence_map = (
        extract_dispatch_map(funcs["gpu_fence_ioctl"], set(funcs.keys()))
        if "gpu_fence_ioctl" in funcs
        else {}
    )

    found_ioctls = set()
    unresolved = []

    def walk_up(func_name, trail):
        if func_name in trail:
            unresolved.append("cycle involving %s" % func_name)
            return
        if func_name == "gpu_ioctl_route":
            unresolved.append("handle_fd_install called directly from gpu_ioctl_route")
            return
        parents = callers_of.get(func_name, set())
        if not parents:
            unresolved.append("no caller found for %s (trail=%s)" % (func_name, " -> ".join(trail)))
            return
        for parent in sorted(parents):
            if parent == "gpu_ioctl_route":
                cmds = route_map.get(func_name)
                if not cmds:
                    unresolved.append("unmapped gpu_ioctl_route callee: %s" % func_name)
                else:
                    found_ioctls.update(cmds)
            elif parent == "gpu_fence_ioctl":
                cmds = fence_map.get(func_name)
                if not cmds:
                    unresolved.append("unmapped gpu_fence_ioctl callee: %s" % func_name)
                else:
                    found_ioctls.update(cmds)
            else:
                walk_up(parent, trail + [func_name])

    for caller in sorted(direct_callers):
        walk_up(caller, ["handle_fd_install"])

    if unresolved:
        for msg in unresolved:
            print("reply-ioctls: FAIL: %s" % msg, file=sys.stderr)
        return 1

    if found_ioctls != ALLOWED_IOCTLS:
        print(
            "reply-ioctls: FAIL: found=%s expected=%s"
            % (sorted(found_ioctls), sorted(ALLOWED_IOCTLS)),
            file=sys.stderr,
        )
        return 1

    print(
        "reply-ioctls: check_calls ok (direct=%s ioctls=%s)"
        % (sorted(direct_callers), sorted(found_ioctls))
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
