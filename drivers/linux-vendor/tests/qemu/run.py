#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Builds an overlay initramfs containing /ikvf-init, ikvf.ko, and ikvf_ghci.ko
# and optionally boots QEMU (virt, RV64G without compressed instructions) to
# execute the module load, self-test, and 20-cycle unload test.

import argparse
import os
import re
import select
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
INIT_SCRIPT = HERE / "init.sh"

CPU = ",".join(
    ["rv64", "sv39=on"]
    + [
        name + "=false"
        for name in (
            "c",
            "v",
            "h",
            "zba",
            "zbb",
            "zbc",
            "zbs",
            "sstc",
            "zicboz",
            "zicbop",
            "zicond",
            "zfa",
            "zawrs",
            "svadu",
        )
    ]
)

RESULT_RE = re.compile(r"^IKVF-RESULT\s+(PASS|FAIL)(?:\s+(.*))?$", re.M)


def make_ramdisk(args, work):
    """Appends an overlay cpio with /ikvf-init and test modules to the base ramdisk."""
    listing = work / "initramfs.list"
    lines = [
        "file /ikvf-init %s 0755 0 0" % os.path.abspath(str(INIT_SCRIPT)),
        "dir /ikvf 0755 0 0",
        "file /ikvf/ikvf.ko %s 0644 0 0" % os.path.abspath(args.core_ko),
        "file /ikvf/ikvf_ghci.ko %s 0644 0 0" % os.path.abspath(args.ghci_ko),
    ]
    if args.thread_ko:
        lines.append(
            "file /ikvf/ikvf_test_thread.ko %s 0644 0 0"
            % os.path.abspath(args.thread_ko)
        )
    if args.test_ko:
        lines.append(
            "file /ikvf/ikvf_test.ko %s 0644 0 0"
            % os.path.abspath(args.test_ko)
        )
    if args.user_bin:
        lines.append(
            "file /ikvf/ikvf-test %s 0755 0 0"
            % os.path.abspath(args.user_bin)
        )
    listing.write_text("\n".join(lines) + "\n", encoding="utf-8")

    proc = subprocess.run(
        [args.cpio_tool, str(listing)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError("gen_init_cpio failed: %s" % err)

    base = Path(args.ramdisk).read_bytes()
    pad = bytes((-len(base)) % 4)
    combined = work / "ramdisk.img"
    combined.write_bytes(base + pad + proc.stdout)
    return combined


def build_qemu_cmd(args, ramdisk):
    """Constructs the exact QEMU command line for RV64G virt testing."""
    return [
        "qemu-system-riscv64",
        "-machine",
        "virt",
        "-smp",
        "2",
        "-m",
        "1G",
        "-cpu",
        CPU,
        "-display",
        "none",
        "-monitor",
        "none",
        "-serial",
        "stdio",
        "-no-reboot",
        "-bios",
        os.path.abspath(args.sbi),
        "-kernel",
        os.path.abspath(args.image),
        "-initrd",
        str(ramdisk),
        "-append",
        "console=ttyS0,115200 earlycon=sbi rdinit=/ikvf-init"
        + (" ikvf_suite=" + args.user_suite if args.user_bin else "")
        + (" ikvf_skip_base=1" if args.skip_selftest else ""),
    ]


def run_qemu(cmd, log_path, timeout_sec):
    """Runs QEMU, captures console output to log_path, and enforces timeout_sec."""
    deadline = time.monotonic() + timeout_sec
    collected = bytearray()
    timed_out = False

    process = subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    try:
        with log_path.open("wb") as log_file:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    timed_out = True
                    break
                ready, _, _ = select.select([process.stdout], [], [], min(remaining, 1.0))
                if ready:
                    chunk = os.read(process.stdout.fileno(), 65536)
                    if not chunk:
                        break
                    log_file.write(chunk)
                    log_file.flush()
                    collected.extend(chunk)
                elif process.poll() is not None:
                    break
    finally:
        if process.poll() is None:
            process.kill()
        process.wait()

    text = collected.decode("utf-8", errors="replace").replace("\r", "")
    if timed_out:
        return 1, "timeout after %d seconds" % timeout_sec

    matches = list(RESULT_RE.finditer(text))
    if not matches:
        return 1, "missing IKVF-RESULT line (qemu rc=%d)" % process.returncode
    for match in matches:
        if match.group(1) != "PASS":
            detail = match.group(2) or "unknown reason"
            return 1, "FAIL: %s" % detail
    return 0, "PASS"


def main():
    parser = argparse.ArgumentParser(
        description="Assemble QEMU initramfs and run ikvf load/self-test check."
    )
    parser.add_argument("--sbi", required=True, help="Path to SBI firmware binary (-bios)")
    parser.add_argument("--image", required=True, help="Path to RISC-V kernel Image")
    parser.add_argument("--ramdisk", required=True, help="Path to base rootfs.cpio.gz")
    parser.add_argument("--cpio-tool", required=True, help="Path to gen_init_cpio binary")
    parser.add_argument("--core-ko", required=True, help="Path to ikvf.ko")
    parser.add_argument("--ghci-ko", required=True, help="Path to ikvf_ghci.ko")
    parser.add_argument(
        "--thread-ko",
        default=None,
        help="Optional path to ikvf_test_thread.ko (built with IKVF_TESTS=1)",
    )
    parser.add_argument(
        "--test-ko",
        default=None,
        help="Optional path to ikvf_test.ko (built with IKVF_TESTS=1)",
    )
    parser.add_argument(
        "--user-bin",
        default=None,
        help="Optional path to static guest user test binary",
    )
    parser.add_argument(
        "--user-suite",
        default="all",
        help="Guest user test suite selector passed to /ikvf/ikvf-test (default all)",
    )
    parser.add_argument(
        "--skip-selftest",
        action="store_true",
        help="Skip earlier selftest/thread loops and run only the guest /dev/gpu0 test binary",
    )
    parser.add_argument("--work", required=True, help="Working directory for ramdisk and log")
    parser.add_argument("--timeout", type=int, default=300, help="QEMU timeout in seconds (default 300)")
    parser.add_argument(
        "--prepare-only",
        action="store_true",
        help="Assemble ramdisk and print QEMU command without starting QEMU",
    )
    args = parser.parse_args()

    required_files = [
        ("init.sh", str(INIT_SCRIPT)),
        ("sbi", args.sbi),
        ("image", args.image),
        ("ramdisk", args.ramdisk),
        ("cpio-tool", args.cpio_tool),
        ("core-ko", args.core_ko),
        ("ghci-ko", args.ghci_ko),
    ]
    if args.thread_ko:
        required_files.append(("thread-ko", args.thread_ko))
    if args.test_ko:
        required_files.append(("test-ko", args.test_ko))
    if args.user_bin:
        required_files.append(("user-bin", args.user_bin))

    for label, path in required_files:
        if not Path(path).is_file():
            print("qemu-run: missing %s: %s" % (label, path), file=sys.stderr)
            return 1

    work = Path(args.work)
    work.mkdir(parents=True, exist_ok=True)
    ramdisk = make_ramdisk(args, work)
    cmd = build_qemu_cmd(args, ramdisk)

    if args.prepare_only:
        print("ramdisk: %s (%d bytes)" % (ramdisk, ramdisk.stat().st_size))
        print("command: %s" % " ".join(cmd))
        return 0

    log_path = work / "console.txt"
    rc, verdict = run_qemu(cmd, log_path, args.timeout)
    print("qemu-run: %s (log: %s)" % (verdict, log_path))
    return rc


if __name__ == "__main__":
    sys.exit(main())
