#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Collects all source and header dependencies from Kbuild .o.cmd files and
# verifies that none of them carry an Apache-2.0 SPDX license identifier.

import argparse
import re
import sys
from pathlib import Path

SPDX_RE = re.compile(r"SPDX-License-Identifier:\s*([^\r\n]+)")
APACHE_SPDX_RE = re.compile(r"\bapache-2\.0\b", re.IGNORECASE)
APACHE_PROSE_RE = re.compile(r"\bapache-2\.0\b|\bapache\s+license\b", re.IGNORECASE)
COMMENT_END_RE = re.compile(r"\s*\*/.*$")


def parse_cmd_file(cmd_path):
    """Returns (has_source, list_of_dep_paths) parsed from a Kbuild .o.cmd file."""
    has_source = False
    deps = []
    in_deps = False

    for line in cmd_path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("source_"):
            has_source = True
            in_deps = False
            rest = line.split(":=", 1)[1].strip()
            if rest:
                deps.append(rest)
            continue

        if line.startswith("deps_"):
            in_deps = True
            rest = line.split(":=", 1)[1].strip()
            continued = rest.endswith("\\")
            body = rest[:-1].strip() if continued else rest
            if body and not (body.startswith("$(wildcard ") and body.endswith(")")):
                deps.extend(body.split())
            if not continued:
                in_deps = False
            continue

        if in_deps:
            if not line or not line[0].isspace():
                in_deps = False
                continue
            stripped = line.strip()
            continued = stripped.endswith("\\")
            body = stripped[:-1].strip() if continued else stripped
            if body and not (body.startswith("$(wildcard ") and body.endswith(")")):
                deps.extend(body.split())
            if not continued:
                in_deps = False

    return has_source, deps


def resolve_dep(raw_path, search_roots):
    """Resolves a dependency path against search_roots; returns Path or None."""
    candidate = Path(raw_path)
    if candidate.is_absolute():
        return candidate.resolve() if candidate.is_file() else None

    for base in search_roots:
        full = base / candidate
        if full.is_file():
            return full.resolve()
    return None


def extract_spdx(text):
    """Returns all normalized SPDX-License-Identifier strings found in text."""
    found = []
    for match in SPDX_RE.finditer(text):
        expr = COMMENT_END_RE.sub("", match.group(1)).strip()
        if expr:
            found.append(expr)
    return found


def main():
    default_build_dir = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(
        description="Audit SPDX license identifiers across Kbuild .o.cmd dependencies."
    )
    parser.add_argument(
        "--build-dir",
        default=str(default_build_dir),
        help="Directory containing built module .o.cmd files (default: driver root)",
    )
    parser.add_argument(
        "--kdir",
        help="Kernel build directory used to resolve relative dependency paths",
    )
    parser.add_argument(
        "--ksrc",
        help="Kernel source directory fallback for resolving relative dependency paths",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Print counts for every SPDX identifier seen",
    )
    args = parser.parse_args()

    build_dir = Path(args.build_dir).resolve()
    if not build_dir.is_dir():
        print("check-spdx: build directory does not exist: %s" % build_dir, file=sys.stderr)
        return 1

    search_roots = [build_dir]
    if args.kdir:
        search_roots.append(Path(args.kdir).resolve())
    if args.ksrc:
        search_roots.append(Path(args.ksrc).resolve())

    cmd_files = sorted(build_dir.rglob(".*.o.cmd"))
    if not cmd_files:
        print("check-spdx: no .o.cmd files found under %s" % build_dir, file=sys.stderr)
        return 1

    compiled_objs = 0
    raw_deps = set()
    for cmd_file in cmd_files:
        has_source, deps = parse_cmd_file(cmd_file)
        if has_source:
            compiled_objs += 1
        raw_deps.update(deps)

    if compiled_objs == 0 or not raw_deps:
        print("check-spdx: no compiled object dependencies found under %s" % build_dir, file=sys.stderr)
        return 1

    resolved = set()
    unresolved = []
    for dep in sorted(raw_deps):
        path = resolve_dep(dep, search_roots)
        if path is None:
            unresolved.append(dep)
        else:
            resolved.add(path)

    if unresolved:
        for dep in unresolved:
            print("check-spdx: unresolved dependency: %s" % dep, file=sys.stderr)
        return 1

    spdx_counts = {}
    with_spdx = 0
    no_spdx = 0
    violations = []

    for path in sorted(resolved):
        text = path.read_text(encoding="utf-8", errors="replace")
        tags = extract_spdx(text)
        if tags:
            with_spdx += 1
            for expr in tags:
                spdx_counts[expr] = spdx_counts.get(expr, 0) + 1
                if APACHE_SPDX_RE.search(expr):
                    violations.append("%s: SPDX-License-Identifier: %s" % (path, expr))
        else:
            no_spdx += 1
            if APACHE_PROSE_RE.search(text):
                violations.append("%s: Apache license reference without SPDX tag" % path)

    if args.verbose:
        for expr, count in sorted(spdx_counts.items(), key=lambda kv: (-kv[1], kv[0])):
            print("  %4d  %s" % (count, expr))

    if violations:
        for line in violations:
            print("check-spdx: forbidden license: %s" % line, file=sys.stderr)
        return 1

    print(
        "check-spdx: ok (cmd_files=%d compiled_objs=%d deps=%d with_spdx=%d no_spdx=%d apache2=0)"
        % (len(cmd_files), compiled_objs, len(resolved), with_spdx, no_spdx)
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
