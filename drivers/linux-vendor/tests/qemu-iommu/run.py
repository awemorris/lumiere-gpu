#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Assembles a minimal shell-less initramfs and boots x86_64 QEMU with
# q35 + intel-iommu + edu to verify IOMMU_DOMAIN_DMA vmalloc subrange mmap,
# split munmap, and image export for ikvf.ko + ikvf_test.ko.

import argparse
import os
import re
import select
import subprocess
import sys
import time
from pathlib import Path

RESULT_RE = re.compile(r"^IKVF-RESULT\s+(PASS|FAIL)(?:\s+(.*))?$", re.M)


def make_initramfs(args, work):
    """Builds a standalone cpio initramfs with /init, /ikvf/ikvf-test, and both .ko files."""
    listing = work / "initramfs.list"
    lines = [
        "dir /dev 0755 0 0",
        "dir /proc 0755 0 0",
        "dir /sys 0755 0 0",
        "dir /ikvf 0755 0 0",
        "file /init %s 0755 0 0" % os.path.abspath(args.init_bin),
        "file /ikvf/ikvf-test %s 0755 0 0" % os.path.abspath(args.user_bin),
        "file /ikvf/ikvf.ko %s 0644 0 0" % os.path.abspath(args.core_ko),
        "file /ikvf/ikvf_test.ko %s 0644 0 0" % os.path.abspath(args.test_ko),
    ]
    listing.write_text("\n".join(lines) + "\n", encoding="utf-8")

    proc = subprocess.run(
        [args.cpio_tool, str(listing)],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    if proc.returncode != 0:
        err = proc.stderr.decode("utf-8", errors="replace").strip()
        raise RuntimeError("gen_init_cpio failed: %s" % err)

    ramdisk = work / "initramfs.cpio"
    ramdisk.write_bytes(proc.stdout)
    return ramdisk


def build_qemu_cmd(args, ramdisk, intremap):
    """Constructs the x86_64 TCG QEMU command with Intel IOMMU and virtual edu PCI device."""
    return [
        "qemu-system-x86_64",
        "-M",
        "q35,kernel-irqchip=split",
        "-cpu",
        "qemu64",
        "-smp",
        "2",
        "-m",
        "1G",
        "-device",
        "intel-iommu,intremap=%s" % intremap,
        "-device",
        "edu",
        "-display",
        "none",
        "-monitor",
        "none",
        "-serial",
        "stdio",
        "-no-reboot",
        "-kernel",
        os.path.abspath(args.kernel),
        "-initrd",
        str(ramdisk),
        "-append",
        "console=ttyS0,115200 intel_iommu=on iommu.passthrough=0 iommu.strict=1 panic=-1",
    ]


def run_qemu(cmd, log_path, timeout_sec):
    """Runs QEMU, streams serial console into log_path, and checks IKVF-RESULT."""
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
        return 1, "timeout after %d seconds" % timeout_sec, text

    matches = list(RESULT_RE.finditer(text))
    if not matches:
        return 1, "missing IKVF-RESULT line (qemu rc=%d)" % process.returncode, text

    # The final IKVF-RESULT line comes from /init after checking user suite + klog.
    last = matches[-1]
    if last.group(1) == "PASS" and all(m.group(1) == "PASS" for m in matches):
        return 0, "PASS", text
    detail = last.group(2) or "test item failed"
    return 1, "FAIL: %s" % detail, text


def main():
    parser = argparse.ArgumentParser(
        description="Run x86_64 Intel IOMMU QEMU verification for ikvf.ko + ikvf_test.ko."
    )
    parser.add_argument("--kernel", required=True, help="Path to x86_64 bzImage")
    parser.add_argument("--cpio-tool", required=True, help="Path to gen_init_cpio")
    parser.add_argument("--init-bin", required=True, help="Path to static x86_64 /init binary")
    parser.add_argument("--user-bin", required=True, help="Path to static x86_64 ikvf-test binary")
    parser.add_argument("--core-ko", required=True, help="Path to x86_64 ikvf.ko")
    parser.add_argument("--test-ko", required=True, help="Path to x86_64 ikvf_test.ko")
    parser.add_argument("--work", required=True, help="Working directory for initramfs and logs")
    parser.add_argument("--timeout", type=int, default=180, help="QEMU timeout seconds (default 180)")
    args = parser.parse_args()

    for label, path in (
        ("kernel", args.kernel),
        ("cpio-tool", args.cpio_tool),
        ("init-bin", args.init_bin),
        ("user-bin", args.user_bin),
        ("core-ko", args.core_ko),
        ("test-ko", args.test_ko),
    ):
        if not Path(path).is_file():
            print("qemu-iommu: missing %s: %s" % (label, path), file=sys.stderr)
            return 1

    work = Path(args.work)
    work.mkdir(parents=True, exist_ok=True)
    ramdisk = make_initramfs(args, work)
    log_path = work / "console.txt"

    # Try intremap=on first; fall back to intremap=off if QEMU rejects the combination.
    cmd = build_qemu_cmd(args, ramdisk, "on")
    rc, verdict, text = run_qemu(cmd, log_path, args.timeout)
    if rc != 0 and ("intremap" in text or "kernel-irqchip" in text) and "IKVF-RESULT" not in text:
        print("qemu-iommu: retrying with intremap=off", file=sys.stderr)
        cmd = build_qemu_cmd(args, ramdisk, "off")
        rc, verdict, text = run_qemu(cmd, log_path, args.timeout)

    print("qemu-iommu: %s (log: %s)" % (verdict, log_path))
    return rc


if __name__ == "__main__":
    sys.exit(main())
