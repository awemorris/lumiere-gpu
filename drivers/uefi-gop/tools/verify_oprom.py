#!/usr/bin/env python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris

"""Validate PCI Expansion ROM headers, PCIR tables, and embedded UEFI PE images."""

import argparse
from pathlib import Path
import struct
import sys

ROM_SIGNATURE = 0xAA55
EFI_ROM_SIGNATURE = 0x00000EF1
PCI_CODE_TYPE_EFI = 0x03
PCI_INDICATOR_LAST = 0x80
COMPRESSION_NONE = 0x0000

VALID_PE32_PLUS_MACHINES = {0x8664, 0xAA64, 0x5064}
VALID_PE32_MACHINES = {0x014C}
VALID_EFI_SUBSYSTEMS = {10, 11, 12}


def parse_int(text: str) -> int:
    """Parse a decimal or hexadecimal integer CLI argument."""
    return int(text, 0)


def verify_pe_image(
    pe: bytes,
    expected_machine: int,
    expected_subsystem: int,
    label: str,
) -> dict[str, int]:
    """Validate an embedded PE32/PE32+ image against its ROM header fields."""
    if len(pe) < 0x40:
        raise ValueError(f"{label}: embedded PE truncated ({len(pe)} bytes)")
    if pe[0:2] != b"MZ":
        raise ValueError(f"{label}: missing MZ signature in embedded PE")

    (pe_off,) = struct.unpack_from("<I", pe, 0x3C)
    if pe_off + 24 > len(pe):
        raise ValueError(f"{label}: PE offset {pe_off:#x} outside image")
    if pe[pe_off : pe_off + 4] != b"PE\x00\x00":
        raise ValueError(f"{label}: missing PE\\0\\0 signature at {pe_off:#x}")

    machine, num_sections, _ts, _sym_ptr, _sym_cnt, opt_size, _chars = (
        struct.unpack_from("<HHIIIHH", pe, pe_off + 4)
    )
    if machine != expected_machine:
        raise ValueError(
            f"{label}: PE machine {machine:#06x} != ROM machine {expected_machine:#06x}"
        )

    opt_off = pe_off + 24
    if opt_size < 112 or opt_off + opt_size > len(pe):
        raise ValueError(f"{label}: invalid PE optional header size {opt_size}")

    (opt_magic,) = struct.unpack_from("<H", pe, opt_off)
    if machine in VALID_PE32_PLUS_MACHINES:
        if opt_magic != 0x020B:
            raise ValueError(f"{label}: expected PE32+ magic 0x020b, got {opt_magic:#06x}")
        data_dir_off = opt_off + 112
    elif machine in VALID_PE32_MACHINES:
        if opt_magic != 0x010B:
            raise ValueError(f"{label}: expected PE32 magic 0x010b, got {opt_magic:#06x}")
        data_dir_off = opt_off + 96
    else:
        raise ValueError(f"{label}: unsupported machine {machine:#06x}")

    (entry_rva,) = struct.unpack_from("<I", pe, opt_off + 16)
    if entry_rva == 0:
        raise ValueError(f"{label}: AddressOfEntryPoint is 0")

    (subsystem,) = struct.unpack_from("<H", pe, opt_off + 68)
    if subsystem != expected_subsystem:
        raise ValueError(
            f"{label}: PE subsystem {subsystem} != ROM subsystem {expected_subsystem}"
        )

    (num_rva_and_sizes,) = struct.unpack_from("<I", pe, data_dir_off - 4)
    if num_rva_and_sizes < 6 or data_dir_off + 6 * 8 > opt_off + opt_size:
        raise ValueError(f"{label}: PE data directory truncated")

    # Data directory entry 1 is Import Table; entry 5 is Base Relocation Table.
    _imp_rva, imp_size = struct.unpack_from("<II", pe, data_dir_off + 1 * 8)
    if imp_size != 0:
        raise ValueError(f"{label}: UEFI driver has non-empty Import Table ({imp_size} bytes)")

    reloc_rva, reloc_size = struct.unpack_from("<II", pe, data_dir_off + 5 * 8)

    # Validate section table bounds against embedded PE slice.
    sec_off = opt_off + opt_size
    if sec_off + num_sections * 40 > len(pe):
        raise ValueError(f"{label}: section table exceeds image bounds")

    max_raw_end = sec_off + num_sections * 40
    for sec_idx in range(num_sections):
        entry = sec_off + sec_idx * 40
        raw_size, raw_ptr = struct.unpack_from("<II", pe, entry + 16)
        if raw_size > 0 and raw_ptr + raw_size > len(pe):
            raise ValueError(
                f"{label}: section {sec_idx} raw data [{raw_ptr:#x}, {raw_ptr + raw_size:#x}) "
                f"exceeds image size {len(pe):#x}"
            )
        if raw_size > 0 and raw_ptr + raw_size > max_raw_end:
            max_raw_end = raw_ptr + raw_size

    return {
        "machine": machine,
        "subsystem": subsystem,
        "entry_rva": entry_rva,
        "sections": num_sections,
        "reloc_rva": reloc_rva,
        "reloc_size": reloc_size,
        "pe_raw_end": max_raw_end,
    }


def verify_oprom_bytes(
    data: bytes,
    expect_vendor: int | None = None,
    expect_device: int | None = None,
    expect_class: int | None = None,
    expect_machine: int | None = None,
    expect_subsystem: int | None = None,
    max_size: int = 0,
) -> list[dict[str, int]]:
    """Verify every PCI/UEFI ROM image in data and return per-image metadata."""
    if len(data) == 0:
        raise ValueError("ROM file is empty")
    if len(data) % 512 != 0:
        raise ValueError(f"ROM size {len(data)} is not a multiple of 512 bytes")
    if max_size > 0 and len(data) > max_size:
        raise ValueError(f"ROM size {len(data)} exceeds limit {max_size} bytes")

    results: list[dict[str, int]] = []
    offset = 0
    image_index = 0
    saw_last = False

    while offset < len(data):
        label = f"image[{image_index}]@{offset:#x}"
        if offset + 0x1A > len(data):
            raise ValueError(f"{label}: truncated ROM header")

        (
            rom_sig,
            init_blocks,
            efi_sig,
            efi_subsystem,
            efi_machine,
            comp_type,
            _reserved,
            efi_hdr_off,
            pcir_off,
        ) = struct.unpack_from("<HHIHHH8sHH", data, offset)

        if rom_sig != ROM_SIGNATURE:
            raise ValueError(f"{label}: bad ROM signature {rom_sig:#06x} (expected 0xaa55)")
        if efi_sig != EFI_ROM_SIGNATURE:
            raise ValueError(
                f"{label}: bad EFI signature {efi_sig:#010x} (expected 0x00000ef1)"
            )
        if efi_subsystem not in VALID_EFI_SUBSYSTEMS:
            raise ValueError(f"{label}: invalid EFI subsystem {efi_subsystem}")
        if efi_machine not in VALID_PE32_PLUS_MACHINES and efi_machine not in VALID_PE32_MACHINES:
            raise ValueError(f"{label}: unsupported EFI machine {efi_machine:#06x}")
        if comp_type != COMPRESSION_NONE:
            raise ValueError(f"{label}: unexpected compression type {comp_type} (expected 0)")
        if init_blocks == 0:
            raise ValueError(f"{label}: InitializationSize is 0")

        image_bytes = init_blocks * 512
        if offset + image_bytes > len(data):
            raise ValueError(
                f"{label}: InitializationSize {image_bytes} exceeds remaining ROM bytes "
                f"{len(data) - offset}"
            )

        if pcir_off < 0x1A or (pcir_off % 4) != 0 or pcir_off + 24 > image_bytes:
            raise ValueError(f"{label}: invalid PCIR offset {pcir_off:#x}")

        (
            pcir_sig,
            vendor_id,
            device_id,
            _dev_list,
            pcir_len,
            pcir_rev,
            prog_if,
            sub_class,
            base_class,
            image_blocks,
            code_rev,
            code_type,
            indicator,
            _max_rt_len,
        ) = struct.unpack_from("<4sHHHHBBBBHHBBH", data, offset + pcir_off)

        if pcir_sig != b"PCIR":
            raise ValueError(f"{label}: missing PCIR signature at +{pcir_off:#x}")
        if pcir_len < 24 or (pcir_rev == 3 and pcir_len < 28):
            raise ValueError(
                f"{label}: PCIR length {pcir_len} too small for revision {pcir_rev}"
            )
        if pcir_off + pcir_len > image_bytes:
            raise ValueError(f"{label}: PCIR structure extends past image end")
        if code_type != PCI_CODE_TYPE_EFI:
            raise ValueError(
                f"{label}: PCIR CodeType {code_type:#04x} != 0x03 (EFI image)"
            )
        if image_blocks != init_blocks:
            raise ValueError(
                f"{label}: PCIR ImageLength ({image_blocks}) != "
                f"InitializationSize ({init_blocks})"
            )

        class_code = (base_class << 16) | (sub_class << 8) | prog_if
        if expect_vendor is not None and vendor_id != expect_vendor:
            raise ValueError(
                f"{label}: VendorId {vendor_id:#06x} != expected {expect_vendor:#06x}"
            )
        if expect_device is not None and device_id != expect_device:
            raise ValueError(
                f"{label}: DeviceId {device_id:#06x} != expected {expect_device:#06x}"
            )
        if expect_class is not None and class_code != expect_class:
            raise ValueError(
                f"{label}: ClassCode {class_code:#08x} != expected {expect_class:#08x}"
            )
        if expect_machine is not None and efi_machine != expect_machine:
            raise ValueError(
                f"{label}: Machine {efi_machine:#06x} != expected {expect_machine:#06x}"
            )
        if expect_subsystem is not None and efi_subsystem != expect_subsystem:
            raise ValueError(
                f"{label}: Subsystem {efi_subsystem} != expected {expect_subsystem}"
            )

        if efi_hdr_off < pcir_off + pcir_len or efi_hdr_off >= image_bytes:
            raise ValueError(
                f"{label}: EfiImageHeaderOffset {efi_hdr_off:#x} invalid "
                f"(PCIR ends at {pcir_off + pcir_len:#x}, image size {image_bytes:#x})"
            )

        pe_slice = data[offset + efi_hdr_off : offset + image_bytes]
        pe_info = verify_pe_image(pe_slice, efi_machine, efi_subsystem, label)

        results.append(
            {
                "offset": offset,
                "image_bytes": image_bytes,
                "vendor_id": vendor_id,
                "device_id": device_id,
                "class_code": class_code,
                "pcir_rev": pcir_rev,
                "pcir_len": pcir_len,
                "code_rev": code_rev,
                "efi_hdr_off": efi_hdr_off,
                "indicator": indicator,
                **pe_info,
            }
        )

        offset += image_bytes
        image_index += 1

        if (indicator & PCI_INDICATOR_LAST) != 0:
            saw_last = True
            trailing = data[offset:]
            if any(b != 0 for b in trailing):
                raise ValueError(
                    f"non-zero trailing bytes after last ROM image at {offset:#x}"
                )
            break

    if not saw_last:
        raise ValueError("last ROM image indicator bit (0x80) was never set")

    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Verify a PCI Expansion ROM containing UEFI PE driver image(s)."
    )
    parser.add_argument("--vendor", type=parse_int, default=None)
    parser.add_argument("--device", type=parse_int, default=None)
    parser.add_argument("--class", dest="class_code", type=parse_int, default=None)
    parser.add_argument("--expect-machine", type=parse_int, default=None)
    parser.add_argument("--expect-subsystem", type=int, default=None)
    parser.add_argument("--max-size", type=parse_int, default=65536)
    parser.add_argument("rom", type=Path, help="PCI Option ROM file to verify")

    args = parser.parse_args(argv)

    try:
        data = args.rom.read_bytes()
        images = verify_oprom_bytes(
            data=data,
            expect_vendor=args.vendor,
            expect_device=args.device,
            expect_class=args.class_code,
            expect_machine=args.expect_machine,
            expect_subsystem=args.expect_subsystem,
            max_size=args.max_size,
        )
    except (OSError, ValueError) as exc:
        print(f"verify_oprom.py: FAIL: {exc}", file=sys.stderr)
        return 1

    print(f"verify_oprom.py: PASS: {args.rom} ({len(data)} bytes, {len(images)} image(s))")
    for idx, info in enumerate(images):
        print(
            f"  image[{idx}]: offset={info['offset']:#x} size={info['image_bytes']}B "
            f"pci={info['vendor_id']:04x}:{info['device_id']:04x} "
            f"class={info['class_code']:06x} pcir_rev={info['pcir_rev']} "
            f"machine={info['machine']:#06x} subsystem={info['subsystem']} "
            f"entry={info['entry_rva']:#x} reloc={info['reloc_size']}B"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
