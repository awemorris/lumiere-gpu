#!/usr/bin/env python3

# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

"""Builds and checks a Moonphaser SoC v1 SD card image.

  mp1-card.py disk --stage1 F --stage2 F --sbi F --dtb F --kernel F
      [--config F] [--ramdisk F] [--partition NAME,TYPE,FILE]...
      [--volume-label NAME] [--boot-mib N] OUT
      Writes the card image.
  mp1-card.py check (the same options as disk) IMAGE
      Reads IMAGE back in the order the machine starts from it and compares
      every part with the input files.

The kernel is written as vmunix, the SBI firmware as sbi.bin, the device tree
as mp1.dtb and the configuration as zedbsd.cfg.  Without --config the
configuration is the one line kernel=vmunix.

--partition adds a partition after the boot partition, in the order given; it
may be given at most 15 times.  NAME is the partition's GPT name, TYPE a GPT
type GUID or the word linux (a Linux file system), and FILE the partition's
contents, in whole sectors.

The card, in 512-byte blocks:

  block 0             the boot ROM's header and the protective MBR
  blocks 1 to 33      the GPT's header and entries
  block 64            a copy of the ROM's header
  blocks 65 to 2015   the loader's stages (mp1-stage.py writes them and the
                      two headers)
  partition 1         mp1-boot, FAT32 from block 2048: sbi.bin, mp1.dtb,
                      vmunix, zedbsd.cfg and, if there is one, ramdisk.img
  partitions 2 on     what --partition gives, each from the MiB after the
                      one before
  the last 33 blocks  the backup GPT, 1 MiB or more after the last partition

An OUT, or the OUT.partial it is written to first, that is one of the input
files is refused.  Each input is read as far as the size it had when it was
looked at, and one that has grown or shrunk since is refused.  Errors are one
line on the standard error and exit status 1, the output is left as it was and
no half-written file stays.
"""

from __future__ import annotations

import argparse
import os
import re
import shutil
import stat
import struct
import subprocess
import sys
import uuid
import zlib
from pathlib import Path
from typing import NamedTuple

SECTOR = 512
MIB = 1024 * 1024
SECTORS_PER_MIB = MIB // SECTOR

# The tool that writes the boot ROM's header and the loader's stages.
STAGE_TOOL = Path(__file__).resolve().with_name("mp1-stage.py")

# The most bytes of each file the loader takes (mp1.h).
SBI_MAX = 1048576
DTB_MAX = 520192
RAMDISK_MAX = 922746880
CONFIG_MAX = 4096

# The stage 2 loader has a 64 byte header and at most this much in all.
STAGE2_HEADER_BYTES = 64
STAGE2_MAX = 491520

# What the loader takes in zedbsd.cfg (zedbsd-config.h) and the most text the
# kernel's command line holds (boot-parameters.h).
CONFIG_LINE_MAX = 511
CONFIG_LINES_MAX = 64
CONFIG_PATH_MAX = 255
PARAMETERS_MAX = 3071

# The configuration of a card made without --config.
DEFAULT_CONFIG = b"kernel=vmunix\n"

# The kernel is a little-endian ELF64 file for RISC-V.
ELF_RISCV = 243

# A device tree starts with this mark.
DTB_MAGIC = b"\xd0\x0d\xfe\xed"

# The card's layout.  The loader's part lies between the GPT's table and
# partition 1; the sizes of the stages are those of mp1.h.
PARTITION_LBA = 2048
HEADER_BYTES = 28
HEADER_COPY_LBA = 64
STAGE1_LBA = 65
STAGE1_BYTES = 31 * SECTOR
STAGE2_LBA = 96
STAGE2_COPY_LBA = 1056

# The loader addresses the card with 32-bit block numbers.
DISK_MAX_SECTORS = 0xFFFFFFFF

# FAT32 of the boot partition: 2 KiB clusters, 32 reserved sectors, two FATs.
# The loader takes a volume of 65525 clusters or more, which needs 129 MiB.
FAT_SERIAL = "0x4D503146"
FAT_SECTORS_PER_CLUSTER = 4
FAT_CLUSTER = FAT_SECTORS_PER_CLUSTER * SECTOR
FAT_RESERVED = 32
FAT_MINIMUM_MIB = 129

# The boot partition's volume label.
DEFAULT_VOLUME_LABEL = "MP1BOOT"

# mtools writes this time into the directory entries, so that the same inputs
# make the same image.
MTOOLS_TIME = "315532800"

# The GPT of the card.  The card's first usable block is 2048, so that other
# tools put no partition over the loader.
GPT_ENTRY_COUNT = 128
GPT_ENTRY_SIZE = 128
GPT_ENTRY_SECTORS = GPT_ENTRY_COUNT * GPT_ENTRY_SIZE // SECTOR
GPT_PRIMARY_SECTORS = 2 + GPT_ENTRY_SECTORS
GPT_BACKUP_SECTORS = GPT_ENTRY_SECTORS + 1
GPT_NAME_UNITS = 36
BASIC_DATA_TYPE = uuid.UUID("ebd0a0a2-b9e5-4433-87c0-68b6b72699c7")
LINUX_TYPE = uuid.UUID("0fc63daf-8483-4772-8e79-3d69d8477de4")
CARD_GUID = uuid.UUID("7a656442-5244-4b76-a172-6d7031646973")
CARD_BOOT_GUID = uuid.UUID("7a656442-5244-4b76-a172-6d7031707431")
BOOT_LABEL = "mp1-boot"

# The most partitions of a GPT the loader takes (gpt-read.h); the boot
# partition is one of them.
PARTITIONS_MAX = 16


class ToolError(Exception):
    """A failure that is reported as one line."""


class Partition(NamedTuple):
    """One partition of a GPT."""

    type: uuid.UUID
    guid: uuid.UUID
    label: str
    first: int
    sectors: int


class Extra(NamedTuple):
    """One --partition: what it is and where its contents come from."""

    label: str
    type: uuid.UUID
    file: Path


def input_size(path: Path, what: str, limit: int | None = None) -> int:
    """Returns the size of an input file, refusing an empty or a too large one."""
    try:
        status = os.stat(path)
    except OSError as error:
        raise ToolError("%s: %s: %s" % (path, what, error.strerror))
    if not stat.S_ISREG(status.st_mode):
        raise ToolError("%s: %s is not a regular file" % (path, what))
    if status.st_size == 0:
        raise ToolError("%s: %s is empty" % (path, what))
    if limit is not None and status.st_size > limit:
        raise ToolError("%s: %s is %d bytes, at most %d" % (path, what, status.st_size, limit))
    return status.st_size


def changed_size(path: Path) -> ToolError:
    """Returns the failure of an input that no longer has its measured size."""
    return ToolError("%s: the file changed its size while it was read" % path)


def input_chunks(path: Path, size: int):
    """Yields, a part at a time, the size bytes of an input file that was
    measured to have them, refusing one that has grown or shrunk since."""
    with path.open("rb") as stream:
        left = size
        while left and os.fstat(stream.fileno()).st_size == size:
            chunk = stream.read(min(MIB, left))
            if not chunk:
                break
            left -= len(chunk)
            yield chunk
        if left or os.fstat(stream.fileno()).st_size != size:
            raise changed_size(path)


def whole_sectors(path: Path, what: str) -> int:
    """Returns the size of a partition's image, which is in whole sectors."""
    size = input_size(path, what)
    if size % SECTOR:
        raise ToolError("%s: %s is not a whole number of sectors" % (path, what))
    return size


def mib_up(size: int) -> int:
    """Rounds a size in bytes up to whole MiB."""
    return (size + MIB - 1) // MIB * MIB


def replace_output(output: Path) -> Path:
    """Returns the file an output is written to before it takes its name."""
    if os.path.lexists(output) and not stat.S_ISREG(os.lstat(output).st_mode):
        raise ToolError("%s: not a regular file, not written" % output)
    output.parent.mkdir(parents=True, exist_ok=True)
    partial = output.with_name(output.name + ".partial")
    if os.path.lexists(partial) and not stat.S_ISREG(os.lstat(partial).st_mode):
        raise ToolError("%s: not a regular file, not written" % partial)
    return partial


def copy_into(image, chunks, offset: int) -> None:
    """Writes the chunks into the open image from offset."""
    image.seek(offset)
    for chunk in chunks:
        image.write(chunk)


# The GPT of the card.


def gpt_header(disk_guid: uuid.UUID, current: int, backup: int, first: int, last: int,
               entries_lba: int, entries_crc: int) -> bytes:
    """Returns a GPT header block."""

    def pack(crc: int) -> bytes:
        return struct.pack("<8sIIIIQQQQ16sQIII", b"EFI PART", 0x00010000, 92,
                           crc, 0, current, backup, first, last,
                           disk_guid.bytes_le, entries_lba, GPT_ENTRY_COUNT,
                           GPT_ENTRY_SIZE, entries_crc)

    return pack(zlib.crc32(pack(0))).ljust(SECTOR, b"\0")


def gpt_blocks(total: int, disk_guid: uuid.UUID, first_usable: int,
               partitions: list[Partition]) -> tuple[bytes, bytes]:
    """Returns the two ends of a disk of total blocks with these partitions:
    blocks 0 to 33 (the protective MBR, the primary header and its entries) and
    the last 33 blocks (the backup entries and header)."""
    backup_header = total - 1
    backup_entries = backup_header - GPT_ENTRY_SECTORS
    last_usable = backup_entries - 1

    entries = bytearray(GPT_ENTRY_COUNT * GPT_ENTRY_SIZE)
    for index, partition in enumerate(partitions):
        struct.pack_into("<16s16sQQQ72s", entries, index * GPT_ENTRY_SIZE,
                         partition.type.bytes_le, partition.guid.bytes_le, partition.first,
                         partition.first + partition.sectors - 1, 0,
                         partition.label.encode("utf-16-le"))
    entries_crc = zlib.crc32(bytes(entries))

    # The protective MBR covers the disk after block 0, as far as 32 bits go.
    mbr = bytearray(SECTOR)
    mbr[0x1BE:0x1CE] = struct.pack("<B3sB3sII", 0, b"\x00\x02\x00", 0xEE, b"\xff\xff\xff",
                                   1, min(total - 1, 0xFFFFFFFF))
    mbr[510:512] = b"\x55\xaa"

    primary = bytes(mbr) + gpt_header(disk_guid, 1, backup_header, first_usable, last_usable,
                                      2, entries_crc) + bytes(entries)
    backup = bytes(entries) + gpt_header(disk_guid, backup_header, 1, first_usable, last_usable,
                                         backup_entries, entries_crc)
    return primary, backup


# disk and check: the card.


def check_kernel(path: Path) -> int:
    """Returns the kernel's size, refusing a file that is not the machine's ELF."""
    size = input_size(path, "the kernel")
    with path.open("rb") as stream:
        head = stream.read(20)
    if len(head) < 20 or head[:4] != b"\x7fELF" or head[4] != 2 or head[5] != 1:
        raise ToolError("%s: the kernel is not a little-endian ELF64 file" % path)
    if struct.unpack_from("<H", head, 18)[0] != ELF_RISCV:
        raise ToolError("%s: the kernel is not for RISC-V" % path)
    return size


def config_path_ok(path: bytes) -> bool:
    """Reports whether the loader takes path as a file of the boot partition."""
    path = path.removeprefix(b"/")
    if not path or len(path) > CONFIG_PATH_MAX:
        return False
    return all(part not in (b"", b".", b"..") for part in path.split(b"/"))


def check_config(path: Path) -> int:
    """Returns the configuration's size, refusing what the loader would stop at.

    The rules are those of zedbsd-config.c.  The kernel must also be the one
    this tool writes, vmunix.
    """
    size = input_size(path, "the configuration", CONFIG_MAX)
    content = b"".join(input_chunks(path, size))
    lines = content.split(b"\n")
    if content.endswith(b"\n"):
        lines.pop()
    if len(lines) > CONFIG_LINES_MAX:
        raise ToolError("%s: more than %d lines" % (path, CONFIG_LINES_MAX))

    kernels = []
    parameters = []
    boot0 = False
    for number, line in enumerate(lines, 1):
        # A CR is dropped only where a newline follows it.
        if number < len(lines) or content.endswith(b"\n"):
            line = line.removesuffix(b"\r")
        if len(line) > CONFIG_LINE_MAX:
            raise ToolError("%s: line %d is longer than %d bytes" % (path, number, CONFIG_LINE_MAX))
        if any(not 0x21 <= byte <= 0x7E or byte in b"\"'#;\\" for byte in line):
            raise ToolError("%s: line %d has a blank, a quote, #, ;, \\, a CR or a byte outside ASCII"
                            % (path, number))
        if not line:
            continue
        name, equal, value = line.partition(b"=")
        if not (name and equal and value):
            raise ToolError("%s: line %d is not name=value" % (path, number))
        if name == b"kernel":
            kernels.append(value)
            continue
        boot0 = boot0 or name == b"boot0"

        # A relative overlay or swap file is put on the boot volume, boot0:.
        swap = name in (b"swap0", b"swap1", b"swap2", b"swap3")
        if ((swap or name in (b"overlay-root", b"overlay-data"))
                and not value.startswith((b"boot0:", b"boot1:", b"boot2:", b"boot3:"))
                and not (swap and value.startswith((b"/dev/", b"UUID=", b"LABEL=", b"PARTUUID=",
                                                    b"PARTLABEL=")))):
            if not config_path_ok(value):
                raise ToolError("%s: line %d does not name a file of the boot partition" % (path, number))
            line = name + b"=boot0:" + value
        parameters.append(line)

    if len(kernels) != 1:
        raise ToolError("%s: %d kernel= lines, the loader takes one" % (path, len(kernels)))
    if kernels[0].removeprefix(b"/").lower() != b"vmunix":
        raise ToolError("%s: kernel= must be vmunix, the kernel on the boot partition" % path)

    # The loader puts boot0= for the card's volume first when no line gives it.
    if not boot0:
        serial = int(FAT_SERIAL, 16)
        parameters.insert(0, b"boot0=UUID=%04X-%04X" % (serial >> 16, serial & 0xFFFF))
    length = len(b" ".join(parameters))
    if length > PARAMETERS_MAX:
        raise ToolError("%s: the command line is %d bytes, at most %d" % (path, length, PARAMETERS_MAX))
    return size


def check_device_tree(path: Path) -> int:
    """Returns the device tree's size, refusing a file that is none."""
    size = input_size(path, "the device tree", DTB_MAX)
    with path.open("rb") as stream:
        if stream.read(len(DTB_MAGIC)) != DTB_MAGIC:
            raise ToolError("%s: not a device tree" % path)
    return size


def check_volume_label(label: str) -> None:
    """Refuses a volume label that FAT does not hold as given."""
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,11}", label):
        raise ToolError("--volume-label %r is not 1 to 11 letters, digits, - or _" % label)


def parse_partition(text: str) -> Extra:
    """Reads NAME,TYPE,FILE of a --partition."""
    fields = text.split(",", 2)
    if len(fields) != 3 or not fields[2]:
        raise ToolError("--partition %s is not NAME,TYPE,FILE" % text)
    name, type_text, file = fields
    # The name is shown in messages, and a GPT holds 36 units of UTF-16.
    if not name.isprintable():
        raise ToolError("--partition %r: the name has a character that cannot be printed" % text)
    units = len(name.encode("utf-16-le")) // 2
    if not 1 <= units <= GPT_NAME_UNITS:
        raise ToolError("--partition %s: the name is not 1 to %d characters" % (text, GPT_NAME_UNITS))
    if type_text == "linux":
        kind = LINUX_TYPE
    else:
        try:
            kind = uuid.UUID(type_text)
        except ValueError:
            raise ToolError("--partition %s: the type is not a GUID or linux" % text)
    # A type of zeros marks an unused entry.
    if kind.int == 0:
        raise ToolError("--partition %s: the type of zeros marks an unused entry" % text)
    return Extra(name, kind, Path(file))


def fat_layout(mib: int) -> tuple[int, int]:
    """Returns the data clusters and the sectors of one FAT that mformat makes
    of a volume of this size."""
    total = mib * SECTORS_PER_MIB

    # The FATs grow until they hold an entry for every cluster left over.
    fat_sectors = 1
    while True:
        clusters = (total - FAT_RESERVED - 2 * fat_sectors) // FAT_SECTORS_PER_CLUSTER
        if (clusters + 2) * 4 <= fat_sectors * SECTOR:
            return clusters, fat_sectors
        fat_sectors += 1


def check_fit(mib: int, sizes: list[int]) -> None:
    """Refuses a boot partition that cannot hold the files."""
    # Each file in whole clusters, and the one cluster of the root directory.
    needed = sum((size + FAT_CLUSTER - 1) // FAT_CLUSTER for size in sizes) + 1
    if needed <= fat_layout(mib)[0]:
        return

    # The smallest partition that holds them, for the message.
    fitting = max(needed * FAT_CLUSTER // MIB, mib)
    while fat_layout(fitting)[0] < needed:
        fitting += 1
    raise ToolError("the boot partition is %d MiB, but its files need %d MiB; use --boot-mib" % (mib, fitting))


def boot_files(args: argparse.Namespace) -> list[tuple[str, Path | bytes]]:
    """Returns the files of the boot partition, by their names on it; each is a
    file or the bytes the tool makes."""
    config = DEFAULT_CONFIG if args.config is None else args.config
    files = [("sbi.bin", args.sbi), ("mp1.dtb", args.dtb), ("vmunix", args.kernel),
             ("zedbsd.cfg", config)]
    if args.ramdisk is not None:
        files.append(("ramdisk.img", args.ramdisk))
    return files


def source_chunks(source: Path | bytes, size: int):
    """Returns the size bytes of a file of the boot partition, in parts."""
    return [source] if isinstance(source, bytes) else input_chunks(source, size)


def source_name(source: Path | bytes) -> str:
    """Names a file of the boot partition in a message."""
    return "the default configuration" if isinstance(source, bytes) else str(source)


def plan(args: argparse.Namespace) -> dict:
    """Checks the inputs and returns where each partition goes."""
    if "@@" in str(args.output):
        raise ToolError("%s: mtools cannot take a name with @@ in it" % args.output)
    check_volume_label(args.volume_label)
    if len(args.partition) > PARTITIONS_MAX - 1:
        raise ToolError("at most %d --partition, as the loader takes %d partitions of a card"
                        % (PARTITIONS_MAX - 1, PARTITIONS_MAX))
    extras = [parse_partition(text) for text in args.partition]
    stage1_size = input_size(args.stage1, "stage 1", STAGE1_BYTES)
    stage2_size = input_size(args.stage2, "stage 2", STAGE2_MAX)
    if stage2_size <= STAGE2_HEADER_BYTES:
        raise ToolError("%s: stage 2 has nothing behind its %d byte header" % (args.stage2, STAGE2_HEADER_BYTES))
    # The size of each file of the boot partition, by its name on it.
    sizes = {"sbi.bin": input_size(args.sbi, "the SBI firmware", SBI_MAX),
             "mp1.dtb": check_device_tree(args.dtb),
             "vmunix": check_kernel(args.kernel),
             "zedbsd.cfg": len(DEFAULT_CONFIG) if args.config is None else check_config(args.config)}
    if args.ramdisk is not None:
        sizes["ramdisk.img"] = input_size(args.ramdisk, "the ramdisk", RAMDISK_MAX)
    extra_sizes = [whole_sectors(extra.file, "partition %s" % extra.label) for extra in extras]

    if args.boot_mib < FAT_MINIMUM_MIB:
        raise ToolError("the boot partition must be at least %d MiB for FAT32, not %d; use --boot-mib"
                        % (FAT_MINIMUM_MIB, args.boot_mib))
    check_fit(args.boot_mib, list(sizes.values()))

    # The partitions follow one another, each from a MiB boundary, and the
    # backup GPT ends the MiB after the last.  Partition n's GUID is the boot
    # partition's with its last byte the character of n.
    partitions = [Partition(BASIC_DATA_TYPE, CARD_BOOT_GUID, BOOT_LABEL, PARTITION_LBA,
                            args.boot_mib * SECTORS_PER_MIB)]
    for number, (extra, size) in enumerate(zip(extras, extra_sizes), 2):
        guid = uuid.UUID(bytes=CARD_BOOT_GUID.bytes[:-1] + bytes([ord("0") + number]))
        previous = partitions[-1]
        partitions.append(Partition(extra.type, guid, extra.label, previous.first + previous.sectors,
                                    mib_up(size) // SECTOR))
    total = partitions[-1].first + partitions[-1].sectors + SECTORS_PER_MIB
    if total > DISK_MAX_SECTORS:
        raise ToolError("the image is larger than the loader can read")
    return {"partitions": partitions, "extras": extras, "sectors": total, "sizes": sizes,
            "extra_sizes": extra_sizes, "stage_sizes": (stage1_size, stage2_size)}


def card_gpt(layout: dict) -> tuple[bytes, bytes]:
    """Returns the two ends of the card's GPT."""
    return gpt_blocks(layout["sectors"], CARD_GUID, PARTITION_LBA, layout["partitions"])


def tools_environment() -> dict:
    """Returns the environment mtools runs in, refusing a host without it."""
    for tool in ("mformat", "mcopy", "mdir"):
        if shutil.which(tool) is None:
            raise ToolError("mtools (mformat, mcopy and mdir) is needed to build the card image")
    return dict(os.environ, SOURCE_DATE_EPOCH=MTOOLS_TIME, TZ="UTC0")


def failed(what: str, status: int, errors: bytes) -> ToolError:
    """Returns the failure of a program, by the last line it wrote."""
    lines = errors.decode(errors="replace").strip().splitlines()
    reason = lines[-1] if lines else "status %d" % status
    return ToolError("%s failed: %s" % (what, reason.removeprefix("mp1-stage: ")))


def run_command(arguments: list[str], what: str, environment: dict) -> bytes:
    """Runs a program and returns its output, reporting a failure as one
    line."""
    result = subprocess.run(arguments, capture_output=True, env=environment)
    if result.returncode != 0:
        raise failed(what, result.returncode, result.stderr)
    return result.stdout


def volume(image: Path) -> str:
    """Names the boot partition of the image for mtools."""
    return "%s@@%d" % (image, PARTITION_LBA * SECTOR)


def copy_to_boot(image: Path, name: str, chunks, environment: dict) -> None:
    """Writes a file into the boot partition.  mcopy reads it from its standard
    input, so that it writes what this tool has read and no more."""
    command = ["mcopy", "-i", volume(image), "-", "::/" + name]
    with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                          stderr=subprocess.PIPE, env=environment) as process:
        taken = True
        try:
            for chunk in chunks:
                process.stdin.write(chunk)
        except BrokenPipeError:
            taken = False
        errors = process.communicate()[1]
    if process.returncode != 0 or not taken:
        raise failed("mcopy", process.returncode, errors)


def check_not_input(args: argparse.Namespace, layout: dict, partial: Path) -> None:
    """Refuses an output, or the file it is written to first, that is one of the
    inputs, also by another name: writing it would destroy the input, and a
    partition copied from itself grows without end."""
    inputs = [args.stage1, args.stage2, args.sbi, args.dtb, args.kernel, args.config, args.ramdisk]
    inputs += [extra.file for extra in layout["extras"]]
    for written in (args.output, partial):
        if not os.path.exists(written):
            continue
        for given in inputs:
            if given is not None and os.path.samefile(written, given):
                raise ToolError("%s: the same file as the input %s, not written" % (written, given))


def make_disk(args: argparse.Namespace) -> None:
    """Writes the card image."""
    layout = plan(args)
    environment = tools_environment()
    partial = replace_output(args.output)
    # Before the try, which removes partial.
    check_not_input(args, layout, partial)
    try:
        write_card(args, layout, environment, partial)
        # mp1-stage.py opens the stages by itself: they must still be those planned.
        for path, size in zip((args.stage1, args.stage2), layout["stage_sizes"]):
            if os.stat(path).st_size != size:
                raise changed_size(path)
        os.replace(partial, args.output)
    finally:
        partial.unlink(missing_ok=True)


def write_card(args: argparse.Namespace, layout: dict, environment: dict, partial: Path) -> None:
    """Writes the card into the new file partial."""
    primary, backup = card_gpt(layout)
    with partial.open("wb") as image:
        image.truncate(layout["sectors"] * SECTOR)
        image.write(primary)
        image.seek((layout["sectors"] - GPT_BACKUP_SECTORS) * SECTOR)
        image.write(backup)

    # The boot partition's file system and files.
    boot_sectors = layout["partitions"][0].sectors
    run_command(["mformat", "-i", volume(partial), "-F", "-T", str(boot_sectors),
                 "-H", str(PARTITION_LBA), "-h", "64", "-s", "32",
                 "-c", str(FAT_SECTORS_PER_CLUSTER), "-N", FAT_SERIAL, "-v", args.volume_label, "::"],
                "mformat", environment)
    for name, source in boot_files(args):
        copy_to_boot(partial, name, source_chunks(source, layout["sizes"][name]), environment)

    with partial.open("r+b") as image:
        for extra, partition, size in zip(layout["extras"], layout["partitions"][1:], layout["extra_sizes"]):
            copy_into(image, input_chunks(extra.file, size), partition.first * SECTOR)

    # The boot ROM's header and the loader, and a look at them.
    stage = [sys.executable, str(STAGE_TOOL)]
    run_command(stage + ["install", "--stage1", str(args.stage1), "--stage2", str(args.stage2), str(partial)],
                "mp1-stage.py install", environment)
    run_command(stage + ["check", str(partial)], "mp1-stage.py check", environment)


def padded(chunks, length: int):
    """Yields the chunks and then zeros, up to length bytes in all."""
    done = 0
    for chunk in chunks:
        done += len(chunk)
        yield chunk
    while done < length:
        chunk = bytes(min(MIB, length - done))
        done += len(chunk)
        yield chunk


def differ_at(image, offset: int, chunks, length: int) -> int | None:
    """Returns the first byte where the image from offset is not the chunks
    followed by zeros up to length, or None."""
    image.seek(offset)
    done = 0
    for expected in padded(chunks, length):
        found = image.read(len(expected))
        if found != expected:
            for index in range(len(expected)):
                if index >= len(found) or found[index] != expected[index]:
                    return offset + done + index
        done += len(expected)
    return None


def check_region(image, what: str, offset: int, source: Path, size: int, length: int) -> None:
    """Compares a part of the image with a file of size bytes and reports it."""
    at = differ_at(image, offset, input_chunks(source, size), length)
    if at is not None:
        raise ToolError("%s differs from %s at byte %d of the image" % (what, source, at))
    print("ok %s" % what)


def check_file(image: Path, name: str, source: Path | bytes, size: int, environment: dict) -> None:
    """Takes a file out of the boot partition and compares it with its input."""
    command = ["mcopy", "-n", "-i", volume(image), "::/" + name, "-"]
    with subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=environment) as process:
        at = None
        done = 0
        for expected in source_chunks(source, size):
            found = process.stdout.read(len(expected))
            if found != expected:
                matching = 0
                while matching < min(len(found), len(expected)) and found[matching] == expected[matching]:
                    matching += 1
                at = done + matching
                break
            done += len(expected)
        else:
            # mcopy must have no more than the input.
            if process.stdout.read(1):
                at = done

        # Takes the rest of the output, so that mcopy can end.
        while process.stdout.read(MIB):
            pass
        errors = process.stderr.read()
        status = process.wait()
    if status != 0:
        lines = errors.decode(errors="replace").strip().splitlines()
        raise ToolError("%s cannot be read from the boot partition: %s"
                        % (name, lines[-1] if lines else "status %d" % status))
    if at is not None:
        raise ToolError("%s differs from %s at byte %d" % (name, source_name(source), at))
    print("ok %s" % name)


def check_boot_sector(image, sectors: int) -> None:
    """Compares each field of the boot partition's boot sector that the loader
    reads (fat32-read.c)."""
    image.seek(PARTITION_LBA * SECTOR)
    sector = image.read(SECTOR)
    fields = [("signature", 510, b"\x55\xaa"),
              ("sector size", 11, struct.pack("<H", SECTOR)),
              ("cluster size", 13, bytes([FAT_SECTORS_PER_CLUSTER])),
              ("reserved sectors", 14, struct.pack("<H", FAT_RESERVED)),
              ("number of FATs", 16, b"\x02"),
              ("FAT16 root entries", 17, bytes(2)),
              ("FAT16 size", 19, bytes(2)),
              ("FAT16 FAT size", 22, bytes(2)),
              ("hidden sectors", 28, struct.pack("<I", PARTITION_LBA)),
              ("size", 32, struct.pack("<I", sectors)),
              ("FAT size", 36, struct.pack("<I", fat_layout(sectors // SECTORS_PER_MIB)[1])),
              ("FAT flags", 40, bytes(2)),
              ("version", 42, bytes(2)),
              ("root directory", 44, struct.pack("<I", 2)),
              ("serial's mark", 66, b"\x29"),
              ("serial", 67, struct.pack("<I", int(FAT_SERIAL, 16)))]
    for what, offset, expected in fields:
        if sector[offset:offset + len(expected)] != expected:
            raise ToolError("the boot partition's boot sector has a wrong %s" % what)
    print("ok boot sector")


def check_entries(image, sectors: int, sizes: dict) -> None:
    """Checks each file's size in the directory, and that its cluster chain
    ends where the size does, as the loader expects."""
    clusters, fat_sectors = fat_layout(sectors // SECTORS_PER_MIB)
    fat_offset = (PARTITION_LBA + FAT_RESERVED) * SECTOR
    image.seek(fat_offset)
    fat = image.read(fat_sectors * SECTOR)

    # The root directory is cluster 2, the first of the data area; these few
    # names fit in it.
    image.seek(fat_offset + 2 * fat_sectors * SECTOR)
    directory = image.read(FAT_CLUSTER)
    entries = {}
    for at in range(0, FAT_CLUSTER, 32):
        entry = directory[at:at + 32]
        if not entry[11] & 0x18:
            entries[entry[:11]] = entry

    for name, expected in sizes.items():
        base, _, extension = name.upper().partition(".")
        entry = entries.get((base.ljust(8) + extension.ljust(3)).encode("ascii"))
        if entry is None:
            raise ToolError("%s has no entry in the boot partition's directory" % name)
        size = struct.unpack_from("<I", entry, 28)[0]
        if size != expected:
            raise ToolError("%s is %d bytes in the directory, not %d" % (name, size, expected))
        cluster = struct.unpack_from("<H", entry, 20)[0] << 16 | struct.unpack_from("<H", entry, 26)[0]
        for _ in range((size + FAT_CLUSTER - 1) // FAT_CLUSTER):
            if not 2 <= cluster < clusters + 2:
                raise ToolError("%s has a bad cluster chain" % name)
            cluster = struct.unpack_from("<I", fat, 4 * cluster)[0] & 0x0FFFFFFF
        if cluster < 0x0FFFFFF8:
            raise ToolError("%s has a cluster chain that goes past its size" % name)
    print("ok directory")


def check_tables(image, layout: dict) -> None:
    """Compares the GPT and the copy of the ROM's header with what the card
    should hold.  Block 0's first bytes are the ROM's header, which
    mp1-stage.py checks; the gaps around the loader are not looked at."""
    primary, backup = card_gpt(layout)
    image.seek(0)
    block = image.read(SECTOR)
    if block[HEADER_BYTES:] != primary[HEADER_BYTES:SECTOR]:
        raise ToolError("block 0 does not hold the protective MBR")
    print("ok block 0")

    image.seek(SECTOR)
    if image.read(len(primary) - SECTOR) != primary[SECTOR:]:
        raise ToolError("the primary GPT is not the one expected")
    print("ok GPT")

    image.seek(HEADER_COPY_LBA * SECTOR)
    if image.read(SECTOR) != block[:HEADER_BYTES].ljust(SECTOR, b"\0"):
        raise ToolError("block %d does not hold a copy of the ROM's header" % HEADER_COPY_LBA)
    print("ok header copy")

    image.seek((layout["sectors"] - GPT_BACKUP_SECTORS) * SECTOR)
    if image.read(len(backup)) != backup:
        raise ToolError("the backup GPT is not the one expected")
    print("ok backup GPT")


def check_disk(args: argparse.Namespace) -> None:
    """Reads the image in the order the machine starts from it."""
    layout = plan(args)
    environment = tools_environment()
    size = input_size(args.output, "the image")
    if size < layout["sectors"] * SECTOR:
        raise ToolError("%s: the image is %d bytes, at least %d" % (args.output, size, layout["sectors"] * SECTOR))

    # The boot ROM's header and the stages, as mp1-stage.py reads them.
    report = run_command([sys.executable, str(STAGE_TOOL), "check", str(args.output)],
                         "mp1-stage.py check", environment)
    sys.stdout.write(report.decode(errors="replace"))

    stage1_size, stage2_size = layout["stage_sizes"]
    stage2_blocks = (stage2_size + SECTOR - 1) // SECTOR * SECTOR
    with args.output.open("rb") as image:
        check_tables(image, layout)

        check_region(image, "stage 1", STAGE1_LBA * SECTOR, args.stage1, stage1_size, STAGE1_BYTES)
        check_region(image, "stage 2", STAGE2_LBA * SECTOR, args.stage2, stage2_size, stage2_blocks)
        check_region(image, "stage 2 copy", STAGE2_COPY_LBA * SECTOR, args.stage2, stage2_size, stage2_blocks)

        files = dict(boot_files(args))
        check_boot_sector(image, layout["partitions"][0].sectors)
        check_entries(image, layout["partitions"][0].sectors, layout["sizes"])

    # The files the loader reads, in its order.
    sys.stdout.flush()
    order = ["zedbsd.cfg", "mp1.dtb", "sbi.bin", "vmunix", "ramdisk.img"]
    for name in order:
        if name in files:
            check_file(args.output, name, files[name], layout["sizes"][name], environment)
    if args.ramdisk is None:
        found = subprocess.run(["mdir", "-i", volume(args.output), "::/ramdisk.img"],
                               capture_output=True, env=environment)
        if found.returncode == 0:
            raise ToolError("the boot partition has a ramdisk.img, but none was given")

    with args.output.open("rb") as image:
        for extra, partition, size in zip(layout["extras"], layout["partitions"][1:], layout["extra_sizes"]):
            check_region(image, partition.label, partition.first * SECTOR, extra.file, size,
                         partition.sectors * SECTOR)


def main(arguments: list[str]) -> int:
    """Runs one command and returns the exit status."""
    parser = argparse.ArgumentParser(prog="mp1-card.py", description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)

    for name in ("disk", "check"):
        card = commands.add_parser(name)
        for option in ("stage1", "stage2", "sbi", "dtb", "kernel"):
            card.add_argument("--" + option, type=Path, required=True)
        card.add_argument("--config", type=Path)
        card.add_argument("--ramdisk", type=Path)
        card.add_argument("--partition", action="append", default=[], metavar="NAME,TYPE,FILE")
        card.add_argument("--volume-label", default=DEFAULT_VOLUME_LABEL, metavar="NAME")
        card.add_argument("--boot-mib", type=int, default=256)
        card.add_argument("output", type=Path)

    options = parser.parse_args(arguments)
    actions = {"disk": make_disk, "check": check_disk}
    try:
        actions[options.command](options)
    except (ToolError, OSError, UnicodeDecodeError) as error:
        print("mp1-card.py: %s: %s" % (options.command, error), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
