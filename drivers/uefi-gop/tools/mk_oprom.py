#!/usr/bin/env python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris

"""Package one or more UEFI PE32/PE32+ driver images into a PCI Expansion ROM."""

import argparse
from pathlib import Path
import struct
import sys

ROM_SIGNATURE = 0xAA55
EFI_ROM_SIGNATURE = 0x00000EF1
PCI_CODE_TYPE_EFI = 0x03
PCI_INDICATOR_LAST = 0x80
COMPRESSION_NONE = 0x0000

PCIR_OFFSET = 0x1C
EFI_IMAGE_OFFSET = 0x38

EFI_SUBSYSTEMS = {
    10: "EFI_APPLICATION",
    11: "EFI_BOOT_SERVICE_DRIVER",
    12: "EFI_RUNTIME_DRIVER",
}

EFI_MACHINES_PE32_PLUS = {
    0x8664: "x86_64",
    0xAA64: "aarch64",
    0x5064: "riscv64",
}

EFI_MACHINES_PE32 = {
    0x014C: "ia32",
}


def parse_int(text: str) -> int:
    """Parse a decimal or hexadecimal integer CLI argument."""
    return int(text, 0)


def parse_pe_metadata(data: bytes, path: Path) -> tuple[int, int]:
    """Validate an EFI PE/COFF image and return (machine, subsystem)."""
    if len(data) < 0x40:
        raise ValueError(f"{path}: file too small for DOS header ({len(data)} bytes)")
    if data[0:2] != b"MZ":
        raise ValueError(f"{path}: missing MZ signature")

    (pe_off,) = struct.unpack_from("<I", data, 0x3C)
    if pe_off + 24 > len(data):
        raise ValueError(f"{path}: invalid PE header offset {pe_off:#x}")
    if data[pe_off : pe_off + 4] != b"PE\x00\x00":
        raise ValueError(f"{path}: missing PE signature at {pe_off:#x}")

    machine, _num_sections, _ts, _sym_ptr, _sym_cnt, opt_size, _chars = (
        struct.unpack_from("<HHIIIHH", data, pe_off + 4)
    )
    opt_off = pe_off + 24
    if opt_size < 72 or opt_off + opt_size > len(data):
        raise ValueError(f"{path}: invalid PE optional header size {opt_size}")

    (opt_magic,) = struct.unpack_from("<H", data, opt_off)
    if machine in EFI_MACHINES_PE32_PLUS:
        if opt_magic != 0x020B:
            raise ValueError(
                f"{path}: machine {machine:#06x} requires PE32+ magic 0x020b, got {opt_magic:#06x}"
            )
    elif machine in EFI_MACHINES_PE32:
        if opt_magic != 0x010B:
            raise ValueError(
                f"{path}: machine {machine:#06x} requires PE32 magic 0x010b, got {opt_magic:#06x}"
            )
    else:
        raise ValueError(f"{path}: unsupported EFI machine type {machine:#06x}")

    (subsystem,) = struct.unpack_from("<H", data, opt_off + 68)
    if subsystem not in EFI_SUBSYSTEMS:
        raise ValueError(
            f"{path}: unsupported PE subsystem {subsystem} (expected EFI application or driver)"
        )

    return machine, subsystem


def build_single_rom_image(
    pe_data: bytes,
    machine: int,
    subsystem: int,
    vendor_id: int,
    device_id: int,
    class_code: int,
    code_revision: int,
    pci_rev: int,
    is_last: bool,
) -> bytes:
    """Wrap one uncompressed EFI PE image in a 512-byte-aligned PCI Option ROM image."""
    raw_len = EFI_IMAGE_OFFSET + len(pe_data)
    image_blocks = (raw_len + 511) // 512
    if image_blocks == 0 or image_blocks > 0xFFFF:
        raise ValueError(f"ROM image block count out of range: {image_blocks}")

    total_len = image_blocks * 512
    prog_if = class_code & 0xFF
    sub_class = (class_code >> 8) & 0xFF
    base_class = (class_code >> 16) & 0xFF
    indicator = PCI_INDICATOR_LAST if is_last else 0x00

    # EFI PCI Expansion ROM header (0x00..0x19) plus 2-byte alignment pad to 0x1C.
    efi_hdr = struct.pack(
        "<HHIHHH8sHHH",
        ROM_SIGNATURE,
        image_blocks,
        EFI_ROM_SIGNATURE,
        subsystem,
        machine,
        COMPRESSION_NONE,
        b"\x00" * 8,
        EFI_IMAGE_OFFSET,
        PCIR_OFFSET,
        0x0000,
    )
    assert len(efi_hdr) == PCIR_OFFSET

    # PCI Data Structure ("PCIR") at 0x1C: PCI 3.0 (28 bytes) or PCI 2.2 (24 bytes + 4 pad).
    if pci_rev == 3:
        pcir = struct.pack(
            "<4sHHHHBBBBHHBBHHH",
            b"PCIR",
            vendor_id,
            device_id,
            0x0000,
            28,
            3,
            prog_if,
            sub_class,
            base_class,
            image_blocks,
            code_revision,
            PCI_CODE_TYPE_EFI,
            indicator,
            0x0000,
            0x0000,
            0x0000,
        )
    elif pci_rev == 0:
        pcir = (
            struct.pack(
                "<4sHHHHBBBBHHBBH",
                b"PCIR",
                vendor_id,
                device_id,
                0x0000,
                24,
                0,
                prog_if,
                sub_class,
                base_class,
                image_blocks,
                code_revision,
                PCI_CODE_TYPE_EFI,
                indicator,
                0x0000,
            )
            + b"\x00\x00\x00\x00"
        )
    else:
        raise ValueError(f"unsupported PCIR revision {pci_rev}")

    assert len(efi_hdr) + len(pcir) == EFI_IMAGE_OFFSET

    pad_len = total_len - raw_len
    return efi_hdr + pcir + pe_data + (b"\x00" * pad_len)


def build_oprom(
    efi_paths: list[Path],
    vendor_id: int,
    device_id: int,
    class_code: int,
    code_revision: int,
    pci_rev: int,
    max_size: int,
    pad_size: int,
) -> bytes:
    """Build a complete PCI Expansion ROM binary from one or more EFI images."""
    if not efi_paths:
        raise ValueError("at least one EFI input image is required")
    if not (0 <= vendor_id <= 0xFFFF):
        raise ValueError(f"vendor ID out of range: {vendor_id:#x}")
    if not (0 <= device_id <= 0xFFFF):
        raise ValueError(f"device ID out of range: {device_id:#x}")
    if not (0 <= class_code <= 0xFFFFFF):
        raise ValueError(f"class code out of range: {class_code:#x}")
    if not (0 <= code_revision <= 0xFFFF):
        raise ValueError(f"code revision out of range: {code_revision:#x}")

    chunks: list[bytes] = []
    for idx, path in enumerate(efi_paths):
        pe_data = path.read_bytes()
        machine, subsystem = parse_pe_metadata(pe_data, path)
        chunk = build_single_rom_image(
            pe_data=pe_data,
            machine=machine,
            subsystem=subsystem,
            vendor_id=vendor_id,
            device_id=device_id,
            class_code=class_code,
            code_revision=code_revision,
            pci_rev=pci_rev,
            is_last=(idx == len(efi_paths) - 1),
        )
        chunks.append(chunk)

    rom = b"".join(chunks)

    if pad_size > 0:
        if pad_size % 512 != 0:
            raise ValueError(f"pad size {pad_size} is not a multiple of 512")
        if len(rom) > pad_size:
            raise ValueError(
                f"ROM image ({len(rom)} bytes) exceeds requested pad size ({pad_size} bytes)"
            )
        rom += b"\x00" * (pad_size - len(rom))

    if max_size > 0 and len(rom) > max_size:
        raise ValueError(
            f"ROM image ({len(rom)} bytes) exceeds max size limit ({max_size} bytes)"
        )

    return rom


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Build an uncompressed PCI Expansion ROM wrapping UEFI EFI driver images."
    )
    parser.add_argument(
        "--vendor",
        type=parse_int,
        default=0x10EE,
        help="PCI Vendor ID (default: 0x10ee)",
    )
    parser.add_argument(
        "--device",
        type=parse_int,
        default=0x9034,
        help="PCI Device ID (default: 0x9034)",
    )
    parser.add_argument(
        "--class",
        dest="class_code",
        type=parse_int,
        default=0x038000,
        help="24-bit PCI Class Code [Base:Sub:ProgIf] (default: 0x038000)",
    )
    parser.add_argument(
        "--revision",
        type=parse_int,
        default=0x0001,
        help="16-bit PCIR CodeRevision field (default: 0x0001)",
    )
    parser.add_argument(
        "--pci-rev",
        type=int,
        choices=[0, 3],
        default=3,
        help="PCIR structure revision: 3 (PCI 3.0, 28B) or 0 (PCI 2.2, 24B)",
    )
    parser.add_argument(
        "--max-size",
        type=parse_int,
        default=65536,
        help="Maximum allowed ROM size in bytes, 0 disables check (default: 65536)",
    )
    parser.add_argument(
        "--pad-size",
        type=parse_int,
        default=0,
        help="Optional final zero-padded ROM size in bytes (default: 0, no extra padding)",
    )
    parser.add_argument(
        "-o",
        "--output",
        type=Path,
        required=True,
        help="Output PCI Option ROM file path",
    )
    parser.add_argument(
        "inputs",
        nargs="+",
        type=Path,
        help="Input UEFI PE32/PE32+ .efi image file(s)",
    )

    args = parser.parse_args(argv)

    try:
        rom = build_oprom(
            efi_paths=args.inputs,
            vendor_id=args.vendor,
            device_id=args.device,
            class_code=args.class_code,
            code_revision=args.revision,
            pci_rev=args.pci_rev,
            max_size=args.max_size,
            pad_size=args.pad_size,
        )
    except (OSError, ValueError) as exc:
        print(f"mk_oprom.py: error: {exc}", file=sys.stderr)
        return 1

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(rom)
    print(
        f"wrote {args.output}: {len(rom)} bytes ({len(rom) // 512} blocks, "
        f"{len(args.inputs)} image(s))"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
