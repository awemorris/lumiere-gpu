#!/usr/bin/env python3

# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

"""Tests tools/mp1-card.py on the host.

    /usr/bin/python3 -I tests/mp1-card-host-test.py WORKDIR

WORKDIR is made if it is missing and nothing is removed from it: each run
makes a directory of its own in it.  The test makes every input itself and
checks the images against block numbers and values written here by hand.  Most
of its cards have the two partitions zedBSD puts on its card, a root and a
swap.  It also loads the card with the loader's own plan (tests/mp1-place.c),
and lets sgdisk and sfdisk change a card that has grown; those parts are
skipped when sgdisk is not there.  The last line is PASS or FAIL; the status is
77 when a tool is missing.  It needs gcc, dtc, mtools, sfdisk and
/usr/bin/python3.
"""

import contextlib
import hashlib
import importlib.util
import io
import os
import random
import resource
import shutil
import stat
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

LOADER = Path(__file__).resolve().parents[1]
COMMON = LOADER.parent / "mp1-common"
TOOL = LOADER / "tools/mp1-card.py"
STAGE_TOOL = LOADER / "tools/mp1-stage.py"
PYTHON = "/usr/bin/python3"
SFDISK = "/usr/sbin/sfdisk"
SGDISK = "/usr/sbin/sgdisk"
MIB = 1048576

# No file that the test or a tool it runs makes may pass this, so that a tool
# that copies without end cannot fill the disk.  The largest the test makes is
# a card of about 1 GiB, most of it a hole.
FILE_LIMIT = 2 << 30

# GUIDs as their 16 bytes lie in a GPT: the first three fields little-endian.
TYPE_BASIC_DATA = "a2a0d0ebe5b9334487c068b6b72699c7"
TYPE_UFS = "b67c6e51cf6ed6118ff800022d09712b"
TYPE_SWAP = "b57c6e51cf6ed6118ff800022d09712b"
TYPE_LINUX = "af3dc60f838472478e793d69d8477de4"
CARD_DISK = "4264657a4452764ba1726d7031646973"
CARD_BOOT = "4264657a4452764ba1726d7031707431"
CARD_ROOT = "4264657a4452764ba1726d7031707432"
CARD_SWAP = "4264657a4452764ba1726d7031707433"

# The two partitions zedBSD puts on its card, as --partition takes them.
ROOT_PARTITION = "zedBSD-root-sd,516e7cb6-6ecf-11d6-8ff8-00022d09712b"
SWAP_PARTITION = "zedBSD-swap,516e7cb5-6ecf-11d6-8ff8-00022d09712b"

# The ROM's header of the card: magic, start block 64, 32 blocks, the load
# address and the entry, each 64 bits wide.
MPBT_HEADER = struct.pack("<4sIIIIII", b"MPBT", 64, 32, 0xBF000000, 0, 0xBF000200, 0)

FAILURES = []
CHECKS = [0]


def check(condition, what):
    """Counts one check and notes it when it fails."""
    CHECKS[0] += 1
    if not condition:
        FAILURES.append(what)
        print("FAIL: %s" % what)


def run(command, timeout=600):
    """Runs a command and returns its result."""
    return subprocess.run([str(part) for part in command], capture_output=True, timeout=timeout)


def tool(*arguments):
    """Runs the card tool."""
    return run([PYTHON, "-I", TOOL, *arguments])


def expect_status(result, status, what):
    """Checks a command's exit status."""
    check(result.returncode == status,
          "%s: status %d, not %d: %s" % (what, result.returncode, status,
                                        result.stderr.decode(errors="replace").strip()))


def write(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


def sparse(path, size):
    with path.open("wb") as stream:
        stream.truncate(size)
    return path


def digest(path):
    hasher = hashlib.sha256()
    with path.open("rb") as stream:
        while chunk := stream.read(MIB):
            hasher.update(chunk)
    return hasher.hexdigest()


def read_at(path, offset, count):
    with path.open("rb") as stream:
        stream.seek(offset)
        return stream.read(count)


def crc32(data):
    """The CRC-32 of a GPT, bit by bit."""
    crc = 0xFFFFFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xEDB88320 if crc & 1 else 0)
    return crc ^ 0xFFFFFFFF


def expected_gpt(total, disk, first_usable, partitions):
    """Returns blocks 0 to 33 and the last 33 blocks of a disk of total blocks,
    as the UEFI specification lays them out.  partitions are (type, GUID,
    first block, last block, name)."""
    mbr = bytearray(512)
    mbr[446:462] = b"\x00\x00\x02\x00\xee\xff\xff\xff" + struct.pack("<II", 1, total - 1)
    mbr[510:512] = b"\x55\xaa"

    entries = bytearray(128 * 128)
    for index, (kind, guid, first, last, name) in enumerate(partitions):
        entries[128 * index:128 * index + 128] = (
            bytes.fromhex(kind) + bytes.fromhex(guid) + struct.pack("<QQQ", first, last, 0)
            + name.encode("utf-16-le").ljust(72, b"\0"))

    def header(current, alternate, table):
        block = bytearray(b"EFI PART" + b"\x00\x00\x01\x00" + struct.pack("<IIIQQQQ", 92, 0, 0, current,
                                                                           alternate, first_usable, total - 34)
                          + bytes.fromhex(disk) + struct.pack("<QIII", table, 128, 128, crc32(entries)))
        block[16:20] = struct.pack("<I", crc32(block))
        return bytes(block).ljust(512, b"\0")

    primary = bytes(mbr) + header(1, total - 1, 2) + bytes(entries)
    backup = bytes(entries) + header(total - 1, 1, total - 33)
    return primary, backup


def check_card_gpt(image, total, partitions, name):
    """Checks the card's two ends and the copy of the ROM's header."""
    primary, backup = expected_gpt(total, CARD_DISK, 2048, partitions)
    check(image.stat().st_size == total * 512, "%s: %d blocks, not %d" % (name, image.stat().st_size // 512, total))
    block = read_at(image, 0, 512)
    check(block[:28] == MPBT_HEADER, "%s: the ROM's header %r" % (name, block[:28]))
    check(block[28:] == primary[28:512], "%s: the protective MBR" % name)
    check(read_at(image, 512, 33 * 512) == primary[512:], "%s: the primary GPT" % name)
    check(read_at(image, (total - 33) * 512, 33 * 512) == backup, "%s: the backup GPT" % name)
    check(read_at(image, 64 * 512, 512) == MPBT_HEADER + bytes(512 - 28), "%s: the header's copy" % name)


def verify_with_tools(image, name):
    """Checks that sfdisk and, when it is there, sgdisk find no fault."""
    result = run([SFDISK, "--verify", image], 60)
    check(result.returncode == 0 and b"No errors detected" in result.stdout,
          "%s: sfdisk --verify: %r" % (name, result.stdout))
    if shutil.which(SGDISK) is None:
        print("skipped: %s: no sgdisk" % name)
        return
    result = run([SGDISK, "-v", image], 60)
    check(result.returncode == 0 and b"No problems found" in result.stdout,
          "%s: sgdisk -v: %r" % (name, result.stdout))


def find_in(path, needle, start, end):
    """Returns the offset of needle in the file between start and end."""
    with path.open("rb") as stream:
        stream.seek(start)
        data = stream.read(end - start)
    at = data.find(needle)
    return start + at if at >= 0 else -1


# The inputs.


def make_dtb(work, name, bootargs, start, end):
    """Compiles a small tree with the given command line and ramdisk range."""
    lines = ["/dts-v1/;", "/ {", "\t#address-cells = <2>;", "\t#size-cells = <2>;", "\tchosen {",
             "\t\tbootargs = [%s];" % " ".join("%02x" % byte for byte in bootargs),
             "\t\tlinux,initrd-start = <0x%x 0x%x>;" % (start >> 32, start & 0xffffffff),
             "\t\tlinux,initrd-end = <0x%x 0x%x>;" % (end >> 32, end & 0xffffffff),
             "\t};", "\tmemory@80000000 {", "\t\tdevice_type = \"memory\";",
             "\t\treg = <0x0 0x80000000 0x0 0x40000000>;", "\t};", "};", ""]
    source = write(work / (name + ".dts"), "\n".join(lines).encode())
    target = work / (name + ".dtb")
    result = run(["dtc", "-q", "-I", "dts", "-O", "dtb", "-o", target, source], 60)
    if result.returncode != 0:
        raise SystemExit("dtc failed: %s" % result.stderr.decode())
    return target


def make_kernel(work, generator):
    """Writes a 1,000,000 byte ELF kernel with one segment at 0x80200000."""
    base = 0xffffffff80000000
    image = bytearray(generator.randbytes(1000000))
    header = struct.pack("<4sBBBB8xHHIQQQIHHHHHH", b"\x7fELF", 2, 1, 1, 0, 2, 243, 1,
                         base, 64, 0, 0, 64, 56, 1, 0, 0, 0)
    table = struct.pack("<IIQQQQQQ", 1, 5, 0x1000, base, 0x80200000, 0x5000, 0x5000, 0x1000)
    image[:len(header + table)] = header + table
    return write(work / "vmunix", bytes(image))


def make_inputs(work):
    """Makes the files of a card: a 4 MiB ramdisk, a 3 MiB root and a 1.5 MiB swap."""
    generator = random.Random(1)
    files = work / "inputs"
    inputs = {}
    inputs["stage1"] = write(files / "stage1.bin", struct.pack("<I", 0x30401073) + generator.randbytes(5000))
    raw = write(files / "stage2.raw", bytes(64) + generator.randbytes(20000))
    inputs["stage2"] = files / "stage2.bin"
    result = run([PYTHON, "-I", STAGE_TOOL, "seal", raw, inputs["stage2"]], 60)
    if result.returncode != 0:
        raise SystemExit("seal failed: %s" % result.stderr.decode())
    inputs["sbi"] = write(files / "sbi.bin", generator.randbytes(4096))
    inputs["dtb"] = make_dtb(files, "mp1", bytes(3072), 0, 0)
    inputs["kernel"] = make_kernel(files, generator)
    inputs["config"] = write(files / "zedbsd.cfg",
                             b"kernel=vmunix\nrootpart=PARTLABEL=zedBSD-root\ncpus=1\n")
    inputs["config-card"] = write(files / "zedbsd-card.cfg",
                                  b"kernel=vmunix\nrootpart=PARTLABEL=zedBSD-root-sd\ncpus=1\n")
    inputs["root"] = write(files / "root.img", generator.randbytes(3 * MIB))
    inputs["ramdisk"] = write(files / "ramdisk.img", generator.randbytes(4 * MIB))
    inputs["swap"] = write(files / "swap.img", generator.randbytes(3 * MIB // 2))
    return inputs


# disk and check


def card_arguments(inputs, ramdisk=None, swap=True, boot_mib=129, **replaced):
    values = dict(inputs, **replaced)
    arguments = []
    for option in ("stage1", "stage2", "sbi", "dtb", "kernel", "config"):
        arguments += ["--" + option, values[option]]
    if ramdisk is not None:
        arguments += ["--ramdisk", ramdisk]
    arguments += ["--partition", "%s,%s" % (ROOT_PARTITION, values["root"])]
    if swap:
        arguments += ["--partition", "%s,%s" % (SWAP_PARTITION, values["swap"])]
    arguments += ["--volume-label", "ZEDBSD"]
    if boot_mib is not None:
        arguments += ["--boot-mib", boot_mib]
    return arguments


def extract(image, name, target):
    result = run(["mcopy", "-n", "-i", "%s@@%d" % (image, MIB), "::/" + name, target], 600)
    return target.read_bytes() if result.returncode == 0 else None


def test_layout(work, inputs, image, ramdisk):
    """Checks the card with the ramdisk, the swap and a 129 MiB boot partition."""
    # 129 MiB of boot partition from block 2048, the 3 MiB root, the 2 MiB for
    # the 1.5 MiB swap, then 1 MiB that ends with the backup GPT.
    partitions = [(TYPE_BASIC_DATA, CARD_BOOT, 2048, 266239, "mp1-boot"),
                  (TYPE_UFS, CARD_ROOT, 266240, 272383, "zedBSD-root-sd"),
                  (TYPE_SWAP, CARD_SWAP, 272384, 276479, "zedBSD-swap")]
    check_card_gpt(image, 278528, partitions, "disk")
    verify_with_tools(image, "disk")

    # The stages between the table and block 2048, and nothing in the gaps.
    for what, block, source, length in (("stage 1", 65, "stage1", 31 * 512), ("stage 2", 96, "stage2", None),
                                        ("the stage 2 copy", 1056, "stage2", None)):
        data = inputs[source].read_bytes()
        length = length or len(data)
        check(read_at(image, block * 512, length) == data.ljust(length, b"\0"), "disk: %s" % what)
    for first, after in ((34, 64), (2016, 2048)):
        check(read_at(image, first * 512, (after - first) * 512) == bytes((after - first) * 512),
              "disk: blocks %d to %d are empty" % (first, after - 1))

    # The FAT32 volume: 2 KiB clusters, 65783 of them, the serial and the label.
    bpb = read_at(image, MIB, 512)
    reserved = struct.unpack_from("<H", bpb, 14)[0]
    total, fat_sectors = struct.unpack_from("<I", bpb, 32)[0], struct.unpack_from("<I", bpb, 36)[0]
    check(bpb[13] == 4, "disk: 4 sectors a cluster")
    check(struct.unpack_from("<I", bpb, 28)[0] == 2048, "disk: the hidden sectors")
    check(total == 264192, "disk: the volume's sectors")
    check(bpb[66] == 0x29 and bpb[67:71] == b"\x46\x31\x50\x4d", "disk: the serial")
    check((total - reserved - bpb[16] * fat_sectors) // 4 == 65783, "disk: the cluster count")
    check(bpb[71:82] == b"ZEDBSD     ", "disk: the volume label %r" % bpb[71:82])

    out = work / "extracted"
    out.mkdir()
    for name, source in (("sbi.bin", inputs["sbi"]), ("mp1.dtb", inputs["dtb"]), ("vmunix", inputs["kernel"]),
                         ("zedbsd.cfg", inputs["config"]), ("ramdisk.img", ramdisk)):
        check(extract(image, name, out / name) == source.read_bytes(), "disk: %s on the boot partition" % name)
    check(read_at(image, 266240 * 512, 3 * MIB) == inputs["root"].read_bytes(), "disk: the root")
    check(read_at(image, 272384 * 512, 3 * MIB // 2) == inputs["swap"].read_bytes(), "disk: the swap")


def build_place(work):
    """Builds tests/mp1-place.c with the loader's plan."""
    sources = [LOADER / name for name in ("tests/mp1-place.c", "boot-plan.c", "fdt-fill.c", "fat32-read.c",
                                          "gpt-read.c", "fat-directory.c", "zedbsd-config.c", "elf64.c")]
    sources.append(COMMON / "fdt-walk.c")
    program = work / "mp1-place"
    result = run(["gcc", "-std=gnu11", "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                  "-fno-sanitize-recover=all", "-I", LOADER, *sources, "-o", program], 600)
    check(result.returncode == 0, "mp1-place builds: %s" % result.stderr.decode(errors="replace"))
    return program


def test_place(work, program, inputs, image, ramdisk, command_line, name):
    """Loads the card as stage 2 does and compares what it puts in memory."""
    out = work / name
    out.mkdir()
    result = run([program, image, out], 600)
    expect_status(result, 0, name)
    if result.returncode != 0:
        return
    start = end = 0
    if ramdisk is not None:
        # 4 MiB of ramdisk at 0x88000000.
        start, end = 0x88000000, 0x88400000
    room = command_line + bytes(3072 - len(command_line))
    expected = make_dtb(work / name, "expected", room, start, end)
    check((out / "sbi.bin").read_bytes() == inputs["sbi"].read_bytes(), "%s: the SBI firmware" % name)
    check((out / "dtb.bin").read_bytes() == expected.read_bytes(), "%s: the device tree" % name)
    if ramdisk is not None:
        check((out / "ramdisk.bin").read_bytes() == ramdisk.read_bytes(), "%s: the ramdisk" % name)
    else:
        check(not (out / "ramdisk.bin").exists(), "%s: no ramdisk" % name)


def test_variants(work, inputs, ramdisk):
    """Builds and checks the card with and without the ramdisk and the swap."""
    images = {}
    for use_ramdisk in (True, False):
        for use_swap in (True, False):
            name = "card-%s-%s" % ("ramdisk" if use_ramdisk else "noramdisk", "swap" if use_swap else "noswap")
            image = work / (name + ".img")
            replaced = {} if use_ramdisk else {"config": inputs["config-card"]}
            arguments = card_arguments(inputs, ramdisk if use_ramdisk else None, use_swap, **replaced)
            expect_status(tool("disk", *arguments, image), 0, "disk " + name)
            result = tool("check", *arguments, image)
            expect_status(result, 0, "check " + name)
            text = result.stdout.decode()
            check(("ok zedBSD-swap" in text) == use_swap, "%s: swap reported %s" % (name, text))
            check(("ok ramdisk.img" in text) == use_ramdisk, "%s: ramdisk reported %s" % (name, text))
            if not use_swap:
                check_card_gpt(image, 274432, [(TYPE_BASIC_DATA, CARD_BOOT, 2048, 266239, "mp1-boot"),
                                               (TYPE_UFS, CARD_ROOT, 266240, 272383, "zedBSD-root-sd")], name)
            check(run([PYTHON, "-I", STAGE_TOOL, "check", image], 60).returncode == 0, "%s: mp1-stage.py check" % name)
            images[(use_ramdisk, use_swap)] = image

    # The same inputs make the same image.
    again = work / "card-again.img"
    expect_status(tool("disk", *card_arguments(inputs, ramdisk), again), 0, "disk again")
    check(digest(again) == digest(images[(True, True)]), "disk: the same inputs make the same image")

    # A ramdisk that was not given is reported.
    result = tool("check", *card_arguments(inputs, None, True), images[(True, True)])
    expect_status(result, 1, "check without the card's ramdisk")
    return images


def test_default_size(work, inputs):
    """A card without --boot-mib has a 256 MiB boot partition."""
    image = work / "card-default.img"
    arguments = card_arguments(inputs, None, True, None, config=inputs["config-card"])
    expect_status(tool("disk", *arguments, image), 0, "disk with the default size")
    check_card_gpt(image, 538624, [(TYPE_BASIC_DATA, CARD_BOOT, 2048, 526335, "mp1-boot"),
                                   (TYPE_UFS, CARD_ROOT, 526336, 532479, "zedBSD-root-sd"),
                                   (TYPE_SWAP, CARD_SWAP, 532480, 536575, "zedBSD-swap")], "default")


def test_limits(work, inputs, ramdisk):
    """Refuses inputs over the loader's limits and leaves OUT as it was."""
    files = work / "limits"
    files.mkdir()
    refused = {
        "sbi": write(files / "sbi.bin", bytes(1048577)),
        "dtb": write(files / "mp1.dtb", bytes(520193)),
        "config": write(files / "long.cfg", b"kernel=vmunix\n" + b"a=" + b"b" * (4097 - 16)),
        "kernel": write(files / "flat.bin", b"\x13\x00\x00\x00" * 1000),
    }
    check(refused["config"].stat().st_size == 4097, "limits: a configuration of 4097 bytes")
    words = write(files / "word.cfg", b"kernel=vmunix\nrootpart\n")
    cases = [(key, {key: path}, ramdisk) for key, path in refused.items()]
    cases.append(("a word without a value", {"config": words}, ramdisk))
    cases.append(("a kernel for another machine",
                  {"kernel": write(files / "other", inputs["kernel"].read_bytes()[:18] + b"\x3e\x00" +
                                   bytes(100))}, ramdisk))
    cases.append(("ramdisk", {}, sparse(files / "ramdisk.img", 880 * MIB + 1)))
    for number, (what, replaced, disk_ramdisk) in enumerate(cases):
        output = write(files / ("out%d.img" % number), b"untouched")
        result = tool("disk", *card_arguments(inputs, disk_ramdisk, True, 1024, **replaced), output)
        expect_status(result, 1, "disk with %s" % what)
        check(output.read_bytes() == b"untouched", "limits: OUT is unchanged with %s" % what)
        check(len(result.stderr.decode().splitlines()) == 1, "limits: one line with %s" % what)

    # The limits themselves are allowed.
    exact = {"sbi": write(files / "sbi-exact.bin", bytes(1048576)),
             "dtb": write(files / "exact.dtb", b"\xd0\x0d\xfe\xed" + bytes(520192 - 4))}
    expect_status(tool("disk", *card_arguments(inputs, ramdisk, True, **exact), files / "exact.img"), 0,
                  "disk at the limits")

    # FAT32 needs 129 MiB.
    result = tool("disk", *card_arguments(inputs, ramdisk, True, 128), files / "small.img")
    expect_status(result, 1, "disk with 128 MiB")
    check(not (files / "small.img").exists(), "limits: no image of 128 MiB")


def test_fit(work, inputs):
    """Refuses a boot partition that cannot hold the files, before writing."""
    files = work / "fit"
    files.mkdir()
    # Clusters of 2 KiB: 2 for the firmware, 2 for the tree, 489 for the
    # kernel, 1 for the configuration, 71680 for 140 MiB of ramdisk and 1 for
    # the directory: 72175.  141 MiB has 71903 clusters and 142 MiB 72413.
    check(inputs["dtb"].stat().st_size <= 4096, "fit: the tree takes two clusters")
    ramdisk = sparse(files / "ramdisk.img", 140 * MIB)
    output = write(files / "out.img", b"untouched")
    result = tool("disk", *card_arguments(inputs, ramdisk), output)
    expect_status(result, 1, "disk with a full boot partition")
    message = "the boot partition is 129 MiB, but its files need 142 MiB; use --boot-mib"
    check(message in result.stderr.decode(), "fit: %s" % result.stderr.decode())
    check(output.read_bytes() == b"untouched", "fit: OUT is unchanged")
    check(not (files / "out.img.partial").exists(), "fit: nothing was written")
    expect_status(tool("disk", *card_arguments(inputs, ramdisk, True, 141), files / "141.img"), 1, "disk with 141 MiB")
    expect_status(tool("disk", *card_arguments(inputs, ramdisk, True, 142), files / "142.img"), 0, "disk with 142 MiB")


CONFIG_PROGRAM = r"""
#include <stdio.h>

#include "zedbsd-config.h"

int main(int argc, char **argv)
{
	static struct zbl_uefi_kern_config config;
	static unsigned char data[8192];
	enum zbl_uefi_kern_config_result result;
	unsigned line;
	size_t size;
	FILE *file;

	if (argc != 2)
		return 2;
	file = fopen(argv[1], "rb");
	if (file == NULL)
		return 1;
	size = fread(data, 1U, sizeof(data), file);
	fclose(file);
	result = zbl_uefi_kern_config_parse(&config, data, size, "4D50-3146", 10U, &line);
	printf("%s\n%s\n%u\n", zbl_uefi_kern_config_result_name(result), config.kernel_path,
	       (unsigned)config.parameter_record.length);
	return 0;
}
"""


def config_cases():
    """Returns (name, contents, what the loader's parser says, whether the
    image tool takes it)."""
    kernel = b"kernel=vmunix\n"
    long_line = b"a=" + b"b" * 509 + b"\n"
    cases = [
        ("one line", kernel, "ok", True),
        ("CR LF and a slash", b"kernel=/vmunix\r\n\r\ncpus=1\r\n", "ok", True),
        ("capitals", b"kernel=VMUNIX", "ok", True),
        ("64 lines", kernel + b"\n" * 63, "ok", True),
        ("65 lines", kernel + b"\n" * 64, "too-many-lines", False),
        ("a line of 511", kernel + long_line, "ok", True),
        ("a line of 512", kernel + b"a=" + b"b" * 510 + b"\n", "line-too-long", False),
        ("raw swaps and boot0:", kernel + b"swap0=PARTUUID=7a656442-5244-4b76-a172-6d7031707433\nswap1=/dev/sd0c\n"
         b"overlay-root=boot0:../x\nswap2=swap.bin\n", "ok", True),
        # 20 bytes of boot0=UUID=4D50-3146, five times a space and 511, and a
        # space and 490: 3071.
        ("a command line of 3071", kernel + long_line * 5 + b"a=" + b"b" * 488 + b"\n", "ok", True),
        ("a command line of 3072", kernel + long_line * 5 + b"a=" + b"b" * 489 + b"\n",
         "parameters-too-long", False),
        # The same with swap0=f last, which becomes the 13 bytes swap0=boot0:f:
        # 20 + 2560 + (1 + 476) + (1 + 13) = 3071.
        ("3071 with boot0:", kernel + long_line * 5 + b"a=" + b"b" * 474 + b"\nswap0=f\n", "ok", True),
        ("3072 with boot0:", kernel + long_line * 5 + b"a=" + b"b" * 475 + b"\nswap0=f\n",
         "parameters-too-long", False),
        ("a blank", kernel + b"a=b c\n", "invalid-character", False),
        ("a byte outside ASCII", kernel + b"a=\xc3\xa9\n", "invalid-character", False),
        ("a CR at the very end", kernel + b"a=b\r", "invalid-line-ending", False),
        ("a CR inside a line", kernel + b"a=b\rc\n", "invalid-line-ending", False),
        ("no kernel=", b"cpus=1\n", "missing-kernel", False),
        ("two kernel=", kernel + kernel, "duplicate-kernel", False),
        ("another kernel", b"kernel=other\n", "ok", False),
        ("a kernel in a directory", b"kernel=a/vmunix\n", "ok", False),
        ("two slashes", b"kernel=//vmunix\n", "invalid-kernel-path", False),
        ("an overlay with ..", kernel + b"overlay-root=a/../b\n", "invalid-parameter-path", False),
        ("an overlay of /", kernel + b"overlay-data=/\n", "invalid-parameter-path", False),
        ("a swap with //", kernel + b"swap3=a//b\n", "invalid-parameter-path", False),
        ("no name", kernel + b"=x\n", "malformed-line", False),
        ("no value", kernel + b"x=\n", "malformed-line", False),
    ]
    for character in b"\"'#;\\":
        cases.append(("the character %c" % character, kernel + b"a=b%cc\n" % character,
                      "unsupported-syntax", False))
    return cases


def test_config(work, inputs):
    """The tool refuses what the loader's parser refuses, and another kernel."""
    files = work / "config"
    files.mkdir()
    source = write(files / "parse.c", CONFIG_PROGRAM.encode())
    program = files / "parse"
    result = run(["gcc", "-std=gnu11", "-g", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                  "-fno-sanitize-recover=all", "-I", LOADER, source,
                  LOADER / "zedbsd-config.c", "-o", program], 600)
    check(result.returncode == 0, "config: the parser builds: %s" % result.stderr.decode(errors="replace"))
    if result.returncode != 0:
        return

    for number, (name, contents, loader, taken) in enumerate(config_cases()):
        config = write(files / ("%d.cfg" % number), contents)

        # The loader's own parser agrees with what the case says of it.
        result = run([program, config], 60)
        found = result.stdout.decode().splitlines()
        check(found[0] == loader, "config, %s: the parser says %s" % (name, found[0]))
        if taken:
            check(found[1].lower() == "vmunix", "config, %s: the parser's kernel %r" % (name, found[1]))
        if name.startswith("a command line of 3071") or name.startswith("3071 with"):
            check(found[2] == "3071", "config, %s: a command line of %s" % (name, found[2]))

        output = files / ("%d.img" % number)
        result = tool("disk", *card_arguments(inputs, None, True, config=config), output)
        expect_status(result, 0 if taken else 1, "disk with %s" % name)
        check(output.exists() == taken, "config, %s: the output" % name)
        check(not (files / ("%d.img.partial" % number)).exists(), "config, %s: no partial file" % name)
        if taken:
            os.truncate(output, 0)


def test_refusals(work, inputs, ramdisk):
    """Refuses bad stages, trees and names before or while writing, and leaves
    no partial file."""
    files = work / "refusals"
    files.mkdir()
    cases = [
        ("a stage 1 of 15873 bytes", {"stage1": write(files / "stage1.big", bytes(15873))}, "at most 15872"),
        ("a stage 2 of 491521 bytes", {"stage2": write(files / "stage2.big", bytes(491521))},
         "stage 2 is 491521 bytes, at most 491520"),
        ("a stage 2 of 64 bytes", {"stage2": write(files / "stage2.head", bytes(64))}, "64 byte header"),
        ("a stage 2 without its header", {"stage2": write(files / "stage2.bad", bytes(100))}, "mp1-stage.py install failed"),
        ("a device tree without its mark", {"dtb": write(files / "zero.dtb", bytes(100))}, "not a device tree"),
    ]
    locked = write(files / "locked.img", bytes(MIB))
    os.chmod(locked, 0)
    if os.geteuid() != 0:
        cases.append(("a root that cannot be read", {"root": locked}, "locked.img"))
    cases.append(("a partition of part of a sector", {"root": write(files / "odd.img", bytes(1000))},
                  "not a whole number of sectors"))
    for number, (what, replaced, message) in enumerate(cases):
        output = write(files / ("out%d.img" % number), b"untouched")
        result = tool("disk", *card_arguments(inputs, ramdisk, True, **replaced), output)
        expect_status(result, 1, "disk with %s" % what)
        check(message in result.stderr.decode(), "%s: %s" % (what, result.stderr.decode()))
        check(output.read_bytes() == b"untouched", "refusals: OUT is unchanged with %s" % what)
        check(not (files / ("out%d.img.partial" % number)).exists(), "refusals: no partial file with %s" % what)

    part = inputs["root"]
    options = [
        ("a type that is not a GUID", ["--partition", "a,ext4,%s" % part], "not a GUID or linux"),
        ("a partition without a file", ["--partition", "a,linux"], "is not NAME,TYPE,FILE"),
        ("a type of zeros", ["--partition", "a,%s,%s" % ("0" * 32, part)], "unused entry"),
        ("an empty name", ["--partition", ",linux,%s" % part], "1 to 36 characters"),
        ("a name of 37 characters", ["--partition", "%s,linux,%s" % ("n" * 37, part)], "1 to 36 characters"),
        ("a name of two lines", ["--partition", "a\nb,linux,%s" % part], "cannot be printed"),
        ("16 partitions after the boot partition", ["--partition", "a,linux,%s" % part] * 14, "at most 15 --partition"),
        ("a label of 12 characters", ["--volume-label", "ABCDEFGHIJKL"], "1 to 11"),
        ("a label with a blank", ["--volume-label", "A B"], "1 to 11"),
    ]
    for number, (what, extra, message) in enumerate(options):
        output = write(files / ("option%d.img" % number), b"untouched")
        result = tool("disk", *card_arguments(inputs), *extra, output)
        expect_status(result, 1, "disk with %s" % what)
        check(message in result.stderr.decode(), "%s: %s" % (what, result.stderr.decode()))
        check(output.read_bytes() == b"untouched", "refusals: OUT is unchanged with %s" % what)
        check(len(result.stderr.decode().splitlines()) == 1, "refusals: one line with %s" % what)

    output = files / "a@@1.img"
    result = tool("disk", *card_arguments(inputs, ramdisk), output)
    expect_status(result, 1, "disk into a name with @@")
    check("@@" in result.stderr.decode(), "refusals: %s" % result.stderr.decode())
    check(not output.exists() and not (files / "a@@1.img.partial").exists(), "refusals: nothing with @@")


def test_same_file(work, inputs):
    """Refuses an output, or its .partial file, that is one of the inputs, and
    leaves the input as it was."""
    files = work / "same"
    files.mkdir()

    def refused(what, key, given, output):
        """Runs disk with the input key at given and expects it to stay."""
        before = digest(given)
        result = tool("disk", *card_arguments(inputs, **{key: given}), output)
        expect_status(result, 1, "disk with %s" % what)
        check("same file" in result.stderr.decode(), "%s: %s" % (what, result.stderr.decode()))
        check(len(result.stderr.decode().splitlines()) == 1, "same: one line with %s" % what)
        check(given.exists() and digest(given) == before, "same: the input is unchanged with %s" % what)

    def copy(name, key):
        """Returns a copy of the input key of its own."""
        return write(files / name, inputs[key].read_bytes())

    kernel = copy("kernel.elf", "kernel")
    refused("the kernel as the output", "kernel", kernel, kernel)

    given = copy("made.img.partial", "kernel")
    refused("an input at the output's .partial", "kernel", given, files / "made.img")
    check(not (files / "made.img").exists(), "same: no image beside the .partial input")

    # A partition is copied by the tool itself, which would read for ever what
    # it writes, so the hard link at .partial is of the kernel.
    for number, (key, suffix) in enumerate((("root", ""), ("kernel", ".partial"))):
        given = copy("linked%d" % number, key)
        output = files / ("out%d.img" % number)
        os.link(given, files / (output.name + suffix))
        refused("a hard link of an input at OUT%s" % suffix, key, given, output)

    target = copy("target.bin", "sbi")
    link = files / "link.bin"
    link.symlink_to(target)
    refused("a link to the output as an input", "sbi", link, target)


def load_tool():
    """Returns the tool as a module, to change what it sees."""
    spec = importlib.util.spec_from_file_location("mp1_card", TOOL)
    module = importlib.util.module_from_spec(spec)
    sys.dont_write_bytecode = True
    spec.loader.exec_module(module)
    return module


def test_changed_input(work, inputs):
    """Refuses an input that has grown or shrunk since the tool measured it,
    also while it is read.  The tool runs in this process, and a file is changed
    as soon as it has been measured."""
    files = work / "changed"
    files.mkdir()
    module = load_tool()
    real = module.input_size
    cases = (("stage1", 4), ("sbi", 100), ("dtb", -100), ("kernel", 100), ("kernel", -100), ("config", 8),
             ("ramdisk", MIB), ("ramdisk", -512), ("root", MIB), ("root", -512))
    for number, (key, change) in enumerate(cases):
        given = write(files / ("input%d" % number), inputs[key].read_bytes())
        size = given.stat().st_size

        def input_size(path, *rest):
            measured = real(path, *rest)
            if path == given:
                os.truncate(given, size + change)
            return measured

        output = write(files / ("out%d.img" % number), b"untouched")
        ramdisk = given if key == "ramdisk" else None
        arguments = card_arguments(inputs, ramdisk, **({} if key == "ramdisk" else {key: given}))
        message = io.StringIO()
        module.input_size = input_size
        try:
            with contextlib.redirect_stderr(message):
                status = module.main([str(value) for value in ["disk", *arguments, output]])
        finally:
            module.input_size = real
        what = "%s changed by %d bytes" % (key, change)
        check(status == 1, "disk with %s: status %d" % (what, status))
        check("changed its size" in message.getvalue(), "%s: %s" % (what, message.getvalue()))
        check(len(message.getvalue().splitlines()) == 1, "changed: one line with %s" % what)
        check(output.read_bytes() == b"untouched", "changed: OUT is unchanged with %s" % what)
        check(not output.with_name(output.name + ".partial").exists(), "changed: no .partial with %s" % what)

    # Changed after the first part has been read.
    reader = getattr(module, "input_chunks", None)
    check(reader is not None, "changed: the tool reads no input by its measured size")
    for what, size in (("grows", 3 * MIB), ("shrinks", MIB)) if reader else ():
        given = write(files / what, bytes(2 * MIB))
        chunks = reader(given, 2 * MIB)
        taken = len(next(chunks))
        os.truncate(given, size)
        try:
            taken += sum(len(chunk) for chunk in chunks)
            check(False, "changed: a file that %s while it is read is taken" % what)
        except module.ToolError as error:
            check("changed its size" in str(error), "changed: %s" % error)
        check(taken <= 2 * MIB, "changed: %d bytes read of a file that %s" % (taken, what))


def test_device(work, inputs):
    """Refuses an output, or its .partial file, that is a block device.  No
    device is opened: the tool runs in this process, and lstat is made to say
    that a plain file is one."""
    files = work / "device"
    files.mkdir()
    module = load_tool()
    real = os.lstat
    block = os.stat_result((stat.S_IFBLK | 0o660, 0, 0, 1, 0, 0, 0, 0, 0, 0))

    for number, suffix in enumerate(("", ".partial")):
        output = files / ("out%d.img" % number)
        device = write(files / (output.name + suffix), b"untouched")

        def lstat(path, *rest, **named):
            return block if os.fspath(path) == str(device) else real(path, *rest, **named)

        message = io.StringIO()
        os.lstat = lstat
        try:
            with contextlib.redirect_stderr(message):
                status = module.main([str(value) for value in ["disk", *card_arguments(inputs), output]])
        finally:
            os.lstat = real
        what = "a block device at OUT%s" % suffix
        check(status == 1, "disk with %s: status %d" % (what, status))
        check("not a regular file, not written" in message.getvalue(), "%s: %s" % (what, message.getvalue()))
        check(device.read_bytes() == b"untouched", "device: nothing is written with %s" % what)


def test_damage(inputs, image, ramdisk):
    """Damages one byte at a time and expects check to see each."""
    arguments = card_arguments(inputs, ramdisk)
    boot_end = 266240 * 512
    total = 278528
    places = {
        "the ROM's header": 0, "the ROM's sector count": 8, "block 0 before the protective MBR": 100,
        "the old disk signature's place": 440, "the protective MBR": 446 + 12,
        "the GPT's first usable block": 512 + 40, "the GPT's entries": 2 * 512 + 56,
        "the header's copy": 64 * 512 + 4, "the rest of the header's copy": 64 * 512 + 100,
        "stage 1": 65 * 512 + 100, "stage 2": 96 * 512 + 70, "the stage 2 copy": 1056 * 512 + 70,
        "the root": 266240 * 512 + 100, "the swap": 272384 * 512 + 100,
        "the backup entries": (total - 33) * 512 + 56, "the backup header": (total - 1) * 512 + 8,
    }
    for name, source in (("sbi.bin", inputs["sbi"]), ("mp1.dtb", inputs["dtb"]), ("vmunix", inputs["kernel"]),
                         ("zedbsd.cfg", inputs["config"]), ("ramdisk.img", ramdisk)):
        data = source.read_bytes()
        # A run of bytes that only this file's copy on the volume has: the
        # middle of the random data, and of the text for the small files.
        if name == "ramdisk.img":
            needle = data[MIB + 1000:MIB + 1064]
        elif name == "zedbsd.cfg":
            needle = data
        elif name == "mp1.dtb":
            needle = data[:48]
        else:
            needle = data[2000:2064]
        at = find_in(image, needle, MIB, boot_end)
        check(at >= 0, "damage: %s found on the volume" % name)
        places[name] = at + len(needle) // 2

    # The boot sector's fields, and what the directory and the FAT say of
    # sbi.bin: 4096 bytes in two clusters.
    bpb = read_at(image, MIB, 512)
    fat_sectors = struct.unpack_from("<I", bpb, 36)[0]
    fat = MIB + 32 * 512
    root_directory = fat + 2 * fat_sectors * 512
    for name, offset in (("signature", 510), ("cluster size", 13), ("size", 32), ("FAT size", 36),
                         ("FAT flags", 40), ("version", 42), ("serial's mark", 66), ("serial", 67)):
        places["the boot sector's %s" % name] = MIB + offset
    entry = find_in(image, b"SBI     BIN", root_directory, root_directory + 2048)
    check(entry >= 0, "damage: the entry of sbi.bin")
    places["the size of sbi.bin"] = entry + 28
    high, low = struct.unpack_from("<H", read_at(image, entry + 20, 2))[0], \
        struct.unpack_from("<H", read_at(image, entry + 26, 2))[0]
    places["the end of sbi.bin's chain"] = fat + 4 * ((high << 16 | low) + 1)

    for what, offset in places.items():
        with image.open("r+b") as stream:
            stream.seek(offset)
            byte = stream.read(1)
            stream.seek(offset)
            stream.write(bytes([byte[0] ^ 0xff]))
        result = tool("check", *arguments, image)
        expect_status(result, 1, "check of a damaged %s" % what)
        with image.open("r+b") as stream:
            stream.seek(offset)
            stream.write(byte)
    expect_status(tool("check", *arguments, image), 0, "check after the damage is undone")


def check_same_load(work, place, image, reference, name):
    """Checks that the loader puts the same things in memory from image as it
    put into the directory reference."""
    out = work / name
    out.mkdir()
    result = run([place, image, out], 600)
    expect_status(result, 0, name)
    if result.returncode != 0:
        return
    names = sorted(path.name for path in reference.iterdir() if path.suffix != ".dtb" and path.suffix != ".dts")
    check(sorted(path.name for path in out.iterdir()) == names, "%s: the same files" % name)
    for entry in names:
        check((out / entry).read_bytes() == (reference / entry).read_bytes(), "%s: %s" % (name, entry))


def copy_card(image, target, extra=0):
    """Copies the card and grows it by extra bytes, as writing the image to a
    larger card does.  The copy stays sparse."""
    with image.open("rb") as source, target.open("wb") as stream:
        offset = 0
        while chunk := source.read(MIB):
            if chunk.count(0) != len(chunk):
                stream.seek(offset)
                stream.write(chunk)
            offset += len(chunk)
        stream.truncate(offset + extra)
    return target


def damage(image, offset):
    with image.open("r+b") as stream:
        stream.seek(offset)
        byte = stream.read(1)
        stream.seek(offset)
        stream.write(bytes([byte[0] ^ 0xff]))


def test_partitions(work, place, image, reference):
    """Loads a card with a broken primary GPT and one that has grown."""
    files = work / "partitions-test"
    files.mkdir()
    broken = copy_card(image, files / "broken.img")
    damage(broken, 512 + 40)
    grown = copy_card(image, files / "grown.img", 100 * MIB)
    for name, card in (("broken-primary", broken), ("grown", grown)):
        check_same_load(files, place, card, reference, "place-%s" % name)


def test_options(work, place, inputs):
    """Cards of other partitions, another label and no configuration."""
    files = work / "options"
    files.mkdir()

    # The boot partition alone: 129 MiB from block 2048 and 1 MiB that ends
    # with the backup GPT.
    alone = files / "alone.img"
    arguments = ["--" + option for option in ("stage1", "stage2", "sbi", "dtb", "kernel")]
    basics = [value for option in arguments for value in (option, inputs[option[2:]])]
    basics += ["--boot-mib", 129]
    expect_status(tool("disk", *basics, alone), 0, "disk alone")
    check_card_gpt(alone, 268288, [(TYPE_BASIC_DATA, CARD_BOOT, 2048, 266239, "mp1-boot")], "alone")
    check(read_at(alone, MIB + 71, 11) == b"MP1BOOT    ", "alone: the default volume label")
    result = tool("check", *basics, alone)
    expect_status(result, 0, "check alone")
    verify_with_tools(alone, "alone")

    # Without --config the configuration is the one line kernel=vmunix, so the
    # card is that of a file that holds it.
    check(extract(alone, "zedbsd.cfg", files / "default.cfg") == b"kernel=vmunix\n", "alone: zedbsd.cfg")
    given = write(files / "given.cfg", b"kernel=vmunix\n")
    same = files / "given.img"
    expect_status(tool("disk", *basics, "--config", given, same), 0, "disk with the line")
    check(digest(same) == digest(alone), "alone: the default configuration is the line kernel=vmunix")
    other = write(files / "other.cfg", b"kernel=vmunix\ncpus=1\n")
    expect_status(tool("check", *basics, "--config", other, alone), 1, "check with another configuration")
    test_place(work / "options", place, inputs, alone, None, b"boot0=UUID=4D50-3146", "place-alone")

    # A Linux partition of 1 MiB and one of a part of a MiB, which takes 2: the
    # second and third partitions, 2048 and 4096 blocks.
    first = write(files / "first.img", random.Random(2).randbytes(MIB))
    second = write(files / "second.img", random.Random(3).randbytes(MIB + 512))
    linux = files / "linux.img"
    extra = ["--partition", "rootfs,linux,%s" % first,
             "--partition", "data,0fc63daf-8483-4772-8e79-3d69d8477de4,%s" % second]
    expect_status(tool("disk", *basics, *extra, linux), 0, "disk with linux partitions")
    check_card_gpt(linux, 274432, [(TYPE_BASIC_DATA, CARD_BOOT, 2048, 266239, "mp1-boot"),
                                   (TYPE_LINUX, CARD_ROOT, 266240, 268287, "rootfs"),
                                   (TYPE_LINUX, CARD_SWAP, 268288, 272383, "data")], "linux")
    result = tool("check", *basics, *extra, linux)
    expect_status(result, 0, "check with linux partitions")
    check("ok rootfs" in result.stdout.decode() and "ok data" in result.stdout.decode(),
          "linux: check names the partitions: %s" % result.stdout.decode())
    check(read_at(linux, 266240 * 512, MIB) == first.read_bytes(), "linux: the first partition")
    check(read_at(linux, 268288 * 512, MIB + 512) == second.read_bytes(), "linux: the second partition")
    verify_with_tools(linux, "linux")

    # Fifteen partitions are as many as may follow the boot partition.
    many = files / "many.img"
    expect_status(tool("disk", *basics, *["--partition", "p,linux,%s" % first] * 15, many), 0,
                  "disk with 15 partitions")


def test_tools(work, place, image, reference):
    """Lets sgdisk and sfdisk change a card that has grown, with and without
    moving the backup GPT first, and loads it."""
    if shutil.which(SGDISK) is None:
        print("skipped: the changes by sgdisk and sfdisk: no sgdisk")
        return
    files = work / "tools"
    files.mkdir()
    for moved in (True, False):
        name = "moved" if moved else "unmoved"
        card = copy_card(image, files / (name + ".img"), 100 * MIB)
        if moved:
            result = run([SGDISK, "-e", card], 60)
            expect_status(result, 0, "tools, %s: sgdisk -e" % name)
        result = run([SGDISK, "-c", "3:renamed", card], 60)
        expect_status(result, 0, "tools, %s: sgdisk -c" % name)
        result = subprocess.run([SFDISK, "--append", str(card)], input=b",,L\n", capture_output=True, timeout=60)
        expect_status(result, 0, "tools, %s: sfdisk --append" % name)
        result = run([PYTHON, "-I", STAGE_TOOL, "check", card], 60)
        expect_status(result, 0, "tools, %s: mp1-stage.py check" % name)
        print("tools, %s: %s" % (name, " / ".join(line for line in result.stdout.decode().splitlines()
                                                  if line.startswith("partition table"))))
        check_same_load(files, place, card, reference, "place-%s" % name)


def main():
    if len(sys.argv) != 2:
        print("usage: %s WORKDIR" % sys.argv[0], file=sys.stderr)
        return 2
    for name in ("gcc", "dtc", "mformat", "mcopy", "mdir", SFDISK, PYTHON):
        if shutil.which(name) is None:
            print("SKIP: no %s" % name)
            return 77

    top = Path(sys.argv[1]).resolve()
    top.mkdir(parents=True, exist_ok=True)
    work = Path(tempfile.mkdtemp(prefix="run-", dir=top))
    os.environ["TMPDIR"] = str(work)
    os.umask(0o022)
    soft, hard = resource.getrlimit(resource.RLIMIT_FSIZE)
    if soft == resource.RLIM_INFINITY or soft > FILE_LIMIT:
        resource.setrlimit(resource.RLIMIT_FSIZE, (FILE_LIMIT, hard))

    inputs = make_inputs(work)
    ramdisk = inputs["ramdisk"]
    images = test_variants(work, inputs, ramdisk)
    test_layout(work, inputs, images[(True, True)], ramdisk)
    test_default_size(work, inputs)

    program = build_place(work)
    test_place(work, program, inputs, images[(True, True)], ramdisk,
               b"boot0=UUID=4D50-3146 rootpart=PARTLABEL=zedBSD-root cpus=1", "place-ramdisk")
    test_place(work, program, inputs, images[(False, True)], None,
               b"boot0=UUID=4D50-3146 rootpart=PARTLABEL=zedBSD-root-sd cpus=1", "place-noramdisk")

    test_config(work, inputs)
    test_refusals(work, inputs, ramdisk)
    test_limits(work, inputs, ramdisk)
    test_fit(work, inputs)
    test_same_file(work, inputs)
    test_device(work, inputs)
    test_changed_input(work, inputs)
    test_damage(inputs, images[(True, True)], ramdisk)
    test_partitions(work, program, images[(True, True)], work / "place-ramdisk")
    test_options(work, program, inputs)
    test_tools(work, program, images[(True, True)], work / "place-ramdisk")

    print("%d checks in %s" % (CHECKS[0], work))
    if FAILURES:
        print("FAIL: %d checks failed" % len(FAILURES))
        return 1
    print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
