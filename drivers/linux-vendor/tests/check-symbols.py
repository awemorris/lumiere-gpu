#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Verifies symbol resolution across ikvf.ko, ikvf_ghci.ko, and the kernel
# Module.symvers, including weak undefined symbols (U, w, v) and explicit
# checks for the weak-referenced uncached pmem hooks.

import argparse
import subprocess
import sys
from pathlib import Path

REQUIRED_CORE_EXPORTS = (
    "ikvf_kern_pmem_map_uncached",
    "ikvf_kern_pmem_unmap_uncached",
)


def read_symvers(path):
    """Returns a dict mapping exported symbol name -> provider column."""
    exports = {}
    for raw in Path(path).read_text(encoding="utf-8").splitlines():
        parts = raw.split()
        if len(parts) < 3:
            continue
        exports[parts[1]] = parts[2]
    return exports


def read_undefined_symbols(nm_bin, obj_path):
    """Returns sorted list of (sym_type, sym_name) for all U, w, and v symbols."""
    proc = subprocess.run(
        [nm_bin, "-u", str(obj_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError("%s -u %s failed: %s" % (nm_bin, obj_path, proc.stderr.strip()))

    symbols = []
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] in ("U", "w", "v"):
            symbols.append((parts[0], parts[1]))
    return sorted(symbols)


def read_ksymtab_exports(nm_bin, obj_path):
    """Returns set of symbol names exported via __ksymtab_* in obj_path."""
    proc = subprocess.run(
        [nm_bin, str(obj_path)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    if proc.returncode != 0:
        raise RuntimeError("%s %s failed: %s" % (nm_bin, obj_path, proc.stderr.strip()))

    exported = set()
    prefix = "__ksymtab_"
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) >= 3 and parts[2].startswith(prefix):
            exported.add(parts[2][len(prefix):])
    return exported


def main():
    parser = argparse.ArgumentParser(
        description="Check all U/w/v symbol imports of ikvf.ko and ikvf_ghci.ko."
    )
    parser.add_argument("--nm", required=True, help="Path to target nm binary")
    parser.add_argument("--kdir-symvers", required=True, help="Path to kernel Module.symvers")
    parser.add_argument("--mod-symvers", required=True, help="Path to built module Module.symvers")
    parser.add_argument("--core", required=True, help="Path to ikvf.ko")
    parser.add_argument("--ghci", required=True, help="Path to ikvf_ghci.ko")
    parser.add_argument(
        "--extra",
        action="append",
        default=[],
        help="Optional additional backend/test .ko module(s) to verify",
    )
    args = parser.parse_args()

    kdir_exports = read_symvers(args.kdir_symvers)
    mod_exports = read_symvers(args.mod_symvers)
    ksymtab_core = read_ksymtab_exports(args.nm, args.core)
    core_exports = {name for name, mod in mod_exports.items() if mod.endswith("/ikvf") or mod == "ikvf"}
    core_exports &= ksymtab_core

    problems = []

    for required in REQUIRED_CORE_EXPORTS:
        if required not in core_exports:
            problems.append("missing required ikvf.ko export: %s" % required)

    core_undef = read_undefined_symbols(args.nm, args.core)
    for kind, name in core_undef:
        if name not in kdir_exports:
            problems.append("ikvf.ko unresolved (%s): %s" % (kind, name))

    ghci_undef = read_undefined_symbols(args.nm, args.ghci)
    ghci_from_core = 0
    ghci_from_kdir = 0
    for kind, name in ghci_undef:
        if name in core_exports:
            ghci_from_core += 1
        elif name in kdir_exports:
            ghci_from_kdir += 1
        else:
            problems.append("ikvf_ghci.ko unresolved (%s): %s" % (kind, name))

    extra_summary = []
    for extra_path in args.extra:
        extra_undef = read_undefined_symbols(args.nm, extra_path)
        ex_core = 0
        ex_kdir = 0
        for kind, name in extra_undef:
            if name in core_exports:
                ex_core += 1
            elif name in kdir_exports:
                ex_kdir += 1
            else:
                problems.append("%s unresolved (%s): %s" % (extra_path, kind, name))
        extra_summary.append("%s=%d[core=%d,kdir=%d]" % (
            Path(extra_path).name,
            len(extra_undef),
            ex_core,
            ex_kdir,
        ))

    if problems:
        for line in problems:
            print(line, file=sys.stderr)
        return 1

    extra_text = (" extra=" + ",".join(extra_summary)) if extra_summary else ""
    print("check-symbols: ok (core_exports=%d core_undef=%d ghci_undef=%d [core=%d kdir=%d]%s)" % (
        len(core_exports),
        len(core_undef),
        len(ghci_undef),
        ghci_from_core,
        ghci_from_kdir,
        extra_text,
    ))
    return 0


if __name__ == "__main__":
    sys.exit(main())
