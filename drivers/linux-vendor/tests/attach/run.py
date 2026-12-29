#!/usr/bin/python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Assembles a patched QEMU virt DTB with a fake syscon and lumiere,mp1-gpu
# outside the 1 GiB memory node, loads initial register images via -device
# loader, verifies non-overlap with the placed DTB and final RESET_CTRL value
# via QMP, and runs the 20-cycle probe-failure and sysfs checks.

import argparse
import json
import os
import re
import select
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
INIT_SCRIPT = HERE / "init.sh"

GPU_BASE = 0xC0000000
GPU_SIZE = 0x00100000
SYSCON_BASE = 0xC0200000
SYSCON_SIZE = 0x00010000
RESET_CTRL_OFF = 0x14
GPU_RESET_BIT = 0
GPU_IRQ = 30

GHCI_MAGIC = 0x47484349
GHCI_VERSION_1_0 = 0x00010000
GHCI_BOOT_CP = 0x00000001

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

RESULT_RE = re.compile(r"^IKVF-RESULT\s+(PASS|FAIL)(?:\s+([^\n]*))?$", re.M)


def make_ramdisk(args, work):
    """Appends an overlay cpio with /ikvf-init and both modules to the base ramdisk."""
    listing = work / "initramfs.list"
    lines = [
        "file /ikvf-init %s 0755 0 0" % os.path.abspath(str(INIT_SCRIPT)),
        "dir /ikvf 0755 0 0",
        "file /ikvf/ikvf.ko %s 0644 0 0" % os.path.abspath(args.core_ko),
        "file /ikvf/ikvf_ghci.ko %s 0644 0 0" % os.path.abspath(args.ghci_ko),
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

    base = Path(args.ramdisk).read_bytes()
    pad = bytes((-len(base)) % 4)
    combined = work / "ramdisk.img"
    combined.write_bytes(base + pad + proc.stdout)
    return combined


def make_patched_dtb(work):
    """Dumps QEMU virt DTB, caps memory@80000000 to 1 GiB, and adds syscon + GPU."""
    raw_dtb = work / "virt-raw.dtb"
    raw_dts = work / "virt-raw.dts"
    patched_dts = work / "virt-patched.dts"
    patched_dtb = work / "virt-patched.dtb"

    dump_cmd = [
        "qemu-system-riscv64",
        "-machine",
        "virt,dumpdtb=%s" % raw_dtb,
        "-smp",
        "2",
        "-m",
        "1088M",
        "-cpu",
        CPU,
        "-display",
        "none",
        "-monitor",
        "none",
        "-serial",
        "none",
    ]
    subprocess.run(dump_cmd, check=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    subprocess.run(
        ["dtc", "-q", "-I", "dtb", "-O", "dts", str(raw_dtb), "-o", str(raw_dts)],
        check=True,
    )

    dts = raw_dts.read_text(encoding="utf-8")

    mem_pat = re.compile(
        r"(memory@80000000\s*\{\s*device_type\s*=\s*\"memory\";\s*reg\s*=\s*<)[^>]+(>;)"
    )
    dts_new, mem_subs = mem_pat.subn(r"\g<1>0x00 0x80000000 0x00 0x40000000\2", dts, count=1)
    if mem_subs != 1:
        raise RuntimeError("failed to patch memory@80000000 reg in dumped DTS")

    plic_match = re.search(r"plic@c000000\s*\{[^}]*phandle\s*=\s*<(0x[0-9a-fA-F]+|[0-9]+)>", dts_new)
    if not plic_match:
        raise RuntimeError("failed to find plic phandle in dumped DTS")
    plic_phandle = plic_match.group(1)

    used_phandles = {int(x, 0) for x in re.findall(r"phandle\s*=\s*<(0x[0-9a-fA-F]+|[0-9]+)>", dts_new)}
    syscon_phandle = max(used_phandles | {0x100}) + 1

    extra_nodes = """
\t\tsyscon@%x {
\t\t\tcompatible = "syscon";
\t\t\treg = <0x00 0x%x 0x00 0x%x>;
\t\t\tphandle = <0x%x>;
\t\t};

\t\tgpu@%x {
\t\t\tcompatible = "lumiere,mp1-gpu";
\t\t\treg = <0x00 0x%x 0x00 0x%x>;
\t\t\tinterrupt-parent = <%s>;
\t\t\tinterrupts = <0x%x>;
\t\t\tlumiere,sysregs = <0x%x 0x%x>;
\t\t\tstatus = "okay";
\t\t};
""" % (
        SYSCON_BASE,
        SYSCON_BASE,
        SYSCON_SIZE,
        syscon_phandle,
        GPU_BASE,
        GPU_BASE,
        GPU_SIZE,
        plic_phandle,
        GPU_IRQ,
        syscon_phandle,
        GPU_RESET_BIT,
    )

    soc_end = dts_new.rfind("\t};")
    if soc_end < 0:
        raise RuntimeError("failed to locate end of /soc in dumped DTS")
    dts_final = dts_new[:soc_end] + extra_nodes + dts_new[soc_end:]
    patched_dts.write_text(dts_final, encoding="utf-8")

    subprocess.run(
        ["dtc", "-q", "-I", "dts", "-O", "dtb", str(patched_dts), "-o", str(patched_dtb)],
        check=True,
    )
    return patched_dtb


def make_register_images(work, mode):
    """Creates initial syscon and GPU register images for -device loader."""
    syscon_img = work / "syscon.bin"
    syscon_img.write_bytes(b"\xff" * 0x100)

    gpu_buf = bytearray(0x1000)
    if mode == "magic-bootcaps":
        struct.pack_into("<III", gpu_buf, 0x00, GHCI_MAGIC, GHCI_VERSION_1_0, GHCI_BOOT_CP)
    gpu_img = work / ("gpu-%s.bin" % mode)
    gpu_img.write_bytes(gpu_buf)
    return syscon_img, gpu_img


class QmpClient:
    """Minimal synchronous QMP client over a Unix domain socket."""

    def __init__(self, sock_path):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        deadline = time.monotonic() + 10.0
        while True:
            try:
                self.sock.connect(str(sock_path))
                break
            except OSError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.05)
        self.file = self.sock.makefile("r", encoding="utf-8")
        self.events = []
        self._read_msg()
        self.cmd("qmp_capabilities")

    def _read_msg(self):
        line = self.file.readline()
        if not line:
            raise RuntimeError("QMP closed unexpectedly")
        return json.loads(line)

    def cmd(self, name, arguments=None):
        payload = {"execute": name}
        if arguments is not None:
            payload["arguments"] = arguments
        self.sock.sendall((json.dumps(payload) + "\n").encode("utf-8"))
        while True:
            msg = self._read_msg()
            if "event" in msg:
                self.events.append(msg)
                continue
            if "error" in msg:
                raise RuntimeError("QMP error on %s: %s" % (name, msg["error"]))
            return msg.get("return")

    def hmp(self, command):
        return self.cmd("human-monitor-command", {"command-line": command})

    def wait_shutdown(self, timeout_sec):
        for ev in self.events:
            if ev.get("event") == "SHUTDOWN":
                return True
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            ready, _, _ = select.select([self.sock], [], [], 0.2)
            if ready:
                msg = self._read_msg()
                if msg.get("event") == "SHUTDOWN":
                    return True
                self.events.append(msg)
        return False

    def close(self):
        try:
            self.file.close()
        finally:
            self.sock.close()


def check_dtb_nonoverlap(qmp, dtb_size):
    """Checks placed FDT address via QMP info roms to ensure no overlap with fake windows."""
    roms = qmp.hmp("info roms")
    for line in roms.splitlines():
        if "fdt" in line.lower() or "dtb" in line.lower() or "addr=" in line:
            m = re.search(r"addr=([0-9a-fA-Fx]+)\s+size=(0x[0-9a-fA-F]+|[0-9]+)", line)
            if not m:
                continue
            addr = int(m.group(1), 16) if not m.group(1).startswith("0x") else int(m.group(1), 16)
            size = int(m.group(2), 0)
            if size == dtb_size or "fdt" in line.lower() or "dtb" in line.lower():
                end = addr + size
                for name, wbase, wsize in (
                    ("gpu", GPU_BASE, GPU_SIZE),
                    ("syscon", SYSCON_BASE, SYSCON_SIZE),
                ):
                    if not (end <= wbase or addr >= wbase + wsize):
                        raise RuntimeError(
                            "DTB [0x%x, 0x%x) overlaps %s [0x%x, 0x%x)" % (addr, end, name, wbase, wbase + wsize)
                        )
                return addr, size
    return None, None


def run_case(args, mode):
    """Runs one QEMU attach test scenario and checks console, DTB placement, and RESET_CTRL."""
    work = Path(args.work) / mode
    work.mkdir(parents=True, exist_ok=True)
    ramdisk = make_ramdisk(args, work)
    dtb = make_patched_dtb(work)
    syscon_img, gpu_img = make_register_images(work, mode)
    qmp_sock = work / "qmp.sock"
    if qmp_sock.exists():
        qmp_sock.unlink()

    cmd = [
        "qemu-system-riscv64",
        "-machine",
        "virt",
        "-smp",
        "2",
        "-m",
        "1088M",
        "-cpu",
        CPU,
        "-display",
        "none",
        "-monitor",
        "none",
        "-serial",
        "stdio",
        "-no-reboot",
        "-no-shutdown",
        "-S",
        "-qmp",
        "unix:%s,server,nowait" % qmp_sock,
        "-bios",
        os.path.abspath(args.sbi),
        "-kernel",
        os.path.abspath(args.image),
        "-dtb",
        str(dtb),
        "-initrd",
        str(ramdisk),
        "-device",
        "loader,file=%s,addr=0x%x" % (syscon_img, SYSCON_BASE),
        "-device",
        "loader,file=%s,addr=0x%x" % (gpu_img, GPU_BASE),
        "-append",
        "console=ttyS0,115200 earlycon=sbi rdinit=/ikvf-init ikvf_attach_mode=%s" % mode,
    ]

    log_path = work / "console.txt"
    t0 = time.monotonic()
    deadline = t0 + args.timeout
    collected = bytearray()
    timed_out = False
    dtb_info = (None, None)
    reset_ctrl = None

    process = subprocess.Popen(
        cmd,
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
    )
    qmp = None
    try:
        qmp = QmpClient(qmp_sock)
        dtb_info = check_dtb_nonoverlap(qmp, dtb.stat().st_size)
        qmp.cmd("cont")

        with log_path.open("wb") as log_file:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    timed_out = True
                    break
                ready, _, _ = select.select([process.stdout], [], [], min(remaining, 0.5))
                if ready:
                    chunk = os.read(process.stdout.fileno(), 65536)
                    if not chunk:
                        break
                    log_file.write(chunk)
                    log_file.flush()
                    collected.extend(chunk)
                    if re.search(r"^IKVF-RESULT\s+(PASS|FAIL)[^\n]*\n", collected.decode("utf-8", errors="replace"), re.M):
                        break
                elif process.poll() is not None:
                    break

        if not timed_out:
            try:
                qmp.cmd("stop")
            except Exception:
                pass
            xp_out = qmp.hmp("xp /1wx 0x%x" % (SYSCON_BASE + RESET_CTRL_OFF))
            m = re.search(r":\s*(0x[0-9a-fA-F]+|[0-9a-fA-F]+)", xp_out)
            if m:
                reset_ctrl = int(m.group(1), 16)
            else:
                print("attach-test debug xp_out: %r" % xp_out, file=sys.stderr)
        try:
            qmp.cmd("quit")
        except Exception:
            pass
    finally:
        if qmp is not None:
            qmp.close()
        if process.poll() is None:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    elapsed = time.monotonic() - t0
    text = collected.decode("utf-8", errors="replace").replace("\r", "")
    if timed_out:
        return 1, "mode=%s timeout after %d s" % (mode, args.timeout)

    match = RESULT_RE.search(text)
    if not match:
        return 1, "mode=%s missing IKVF-RESULT (elapsed=%.1fs)" % (mode, elapsed)
    if match.group(1) != "PASS":
        return 1, "mode=%s FAIL: %s" % (mode, match.group(2) or "unknown")

    if reset_ctrl != 0xFFFFFFFE:
        return 1, "mode=%s RESET_CTRL=%s expected 0xfffffffe" % (
            mode,
            "none" if reset_ctrl is None else ("0x%08x" % reset_ctrl),
        )

    dtb_note = "dtb=none" if dtb_info[0] is None else ("dtb=0x%x+%#x" % dtb_info)
    return 0, "mode=%s PASS (elapsed=%.1fs reset_ctrl=0x%08x %s log=%s)" % (
        mode,
        elapsed,
        reset_ctrl,
        dtb_note,
        log_path,
    )


def main():
    parser = argparse.ArgumentParser(description="Run QEMU attach/probe-failure tests.")
    parser.add_argument("--sbi", required=True)
    parser.add_argument("--image", required=True)
    parser.add_argument("--ramdisk", required=True)
    parser.add_argument("--cpio-tool", required=True)
    parser.add_argument("--core-ko", required=True)
    parser.add_argument("--ghci-ko", required=True)
    parser.add_argument("--work", required=True)
    parser.add_argument("--timeout", type=int, default=300)
    parser.add_argument(
        "--mode",
        choices=("no-magic", "magic-bootcaps", "all"),
        default="all",
    )
    args = parser.parse_args()

    modes = ("no-magic", "magic-bootcaps") if args.mode == "all" else (args.mode,)
    rc_all = 0
    for mode in modes:
        rc, msg = run_case(args, mode)
        print("attach-test: %s" % msg)
        if rc != 0:
            rc_all = 1
    return rc_all


if __name__ == "__main__":
    sys.exit(main())
