#!/usr/bin/env python3
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris

"""Host unit tests for mk_oprom.py, verify_oprom.py, and the built PCI Option ROM."""

import argparse
from pathlib import Path
import struct
import subprocess
import sys

TOOLS_DIR = Path(__file__).resolve().parent.parent / "tools"
sys.path.insert(0, str(TOOLS_DIR))

import mk_oprom  # noqa: E402
import verify_oprom  # noqa: E402


class TestRunner:
    def __init__(self) -> None:
        self.passed = 0
        self.failed = 0

    def check(self, name: str, cond: bool, detail: str = "") -> None:
        if cond:
            self.passed += 1
            print(f"  PASS: {name}")
        else:
            self.failed += 1
            msg = f" ({detail})" if detail else ""
            print(f"  FAIL: {name}{msg}", file=sys.stderr)

    def expect_value_error(self, name: str, fn, *args, **kwargs) -> None:
        try:
            fn(*args, **kwargs)
        except ValueError:
            self.passed += 1
            print(f"  PASS: {name}")
            return
        self.failed += 1
        print(f"  FAIL: {name} (expected ValueError)", file=sys.stderr)


def run_tests(efi_path: Path, rom_path: Path, tmp_dir: Path) -> int:
    runner = TestRunner()
    out_dir = tmp_dir / "test-oprom"
    out_dir.mkdir(parents=True, exist_ok=True)

    efi_bytes = efi_path.read_bytes()
    rom_bytes = rom_path.read_bytes()

    # 1. Verify the built PCI Option ROM directly.
    images = verify_oprom.verify_oprom_bytes(
        rom_bytes,
        expect_vendor=0x10EE,
        expect_device=0x9034,
        expect_class=0x038000,
        expect_machine=0x8664,
        expect_subsystem=11,
        max_size=65536,
    )
    runner.check("built_rom_single_image", len(images) == 1)
    runner.check("built_rom_under_64k", len(rom_bytes) <= 65536, f"size={len(rom_bytes)}")
    runner.check("built_rom_512b_aligned", len(rom_bytes) % 512 == 0)
    runner.check("built_rom_pcir_rev3", images[0]["pcir_rev"] == 3 and images[0]["pcir_len"] == 28)
    runner.check("built_rom_reloc_present", images[0]["reloc_size"] > 0)

    # 2. Verify embedded PE32+ matches the source .efi byte for byte.
    efi_off = images[0]["efi_hdr_off"]
    extracted_pe = rom_bytes[efi_off : efi_off + len(efi_bytes)]
    runner.check("embedded_pe_exact_match", extracted_pe == efi_bytes)

    # 3. Verify independent host tools can parse the ROM and embedded PE32+.
    file_proc = subprocess.run(
        ["file", str(rom_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    file_out = file_proc.stdout.strip()
    runner.check(
        "file_tool_parses_rom",
        file_proc.returncode == 0
        and "0x10ee" in file_out
        and "0x9034" in file_out
        and "code type 0x3" in file_out
        and "last ROM" in file_out,
        file_out,
    )

    extracted_path = out_dir / "extracted.efi"
    extracted_path.write_bytes(extracted_pe)
    readobj_proc = subprocess.run(
        ["llvm-readobj", "--file-headers", str(extracted_path)],
        capture_output=True,
        text=True,
        check=False,
    )
    readobj_out = readobj_proc.stdout
    runner.check(
        "llvm_readobj_parses_extracted_pe",
        readobj_proc.returncode == 0
        and "IMAGE_FILE_MACHINE_AMD64 (0x8664)" in readobj_out
        and "IMAGE_SUBSYSTEM_EFI_BOOT_SERVICE_DRIVER (0xB)" in readobj_out
        and "ImportTableSize: 0x0" in readobj_out,
        readobj_proc.stderr.strip(),
    )

    # 4. Verify PCI 2.2 (rev 0, 24-byte PCIR) packaging.
    rom_rev0 = mk_oprom.build_oprom(
        efi_paths=[efi_path],
        vendor_id=0x10EE,
        device_id=0x7024,
        class_code=0x038000,
        code_revision=0x0002,
        pci_rev=0,
        max_size=65536,
        pad_size=0,
    )
    imgs_rev0 = verify_oprom.verify_oprom_bytes(
        rom_rev0,
        expect_vendor=0x10EE,
        expect_device=0x7024,
        expect_class=0x038000,
        expect_machine=0x8664,
        expect_subsystem=11,
        max_size=65536,
    )
    runner.check("pci_rev0_valid", imgs_rev0[0]["pcir_rev"] == 0 and imgs_rev0[0]["pcir_len"] == 24)

    # 5. Verify multi-image chaining (two images, indicator 0x00 then 0x80).
    rom_multi = mk_oprom.build_oprom(
        efi_paths=[efi_path, efi_path],
        vendor_id=0x10EE,
        device_id=0x9034,
        class_code=0x038000,
        code_revision=1,
        pci_rev=3,
        max_size=65536,
        pad_size=0,
    )
    imgs_multi = verify_oprom.verify_oprom_bytes(
        rom_multi,
        expect_vendor=0x10EE,
        expect_device=0x9034,
        expect_class=0x038000,
        max_size=65536,
    )
    runner.check(
        "multi_image_chain",
        len(imgs_multi) == 2
        and imgs_multi[0]["indicator"] == 0x00
        and imgs_multi[1]["indicator"] == 0x80
        and imgs_multi[1]["offset"] == imgs_multi[0]["image_bytes"],
    )

    # 6. Verify 64 KiB BRAM zero-padding option.
    rom_padded = mk_oprom.build_oprom(
        efi_paths=[efi_path],
        vendor_id=0x10EE,
        device_id=0x9034,
        class_code=0x038000,
        code_revision=1,
        pci_rev=3,
        max_size=65536,
        pad_size=65536,
    )
    imgs_padded = verify_oprom.verify_oprom_bytes(rom_padded, max_size=65536)
    runner.check("padded_64k_rom", len(rom_padded) == 65536 and len(imgs_padded) == 1)

    # 7. Negative tests for mk_oprom.py.
    runner.expect_value_error(
        "reject_oversize_rom",
        mk_oprom.build_oprom,
        [efi_path],
        0x10EE,
        0x9034,
        0x038000,
        1,
        3,
        4096,
        0,
    )

    bad_non_pe = out_dir / "not_a_pe.bin"
    bad_non_pe.write_bytes(b"\x00" * 256)
    runner.expect_value_error(
        "reject_non_pe_input",
        mk_oprom.build_oprom,
        [bad_non_pe],
        0x10EE,
        0x9034,
        0x038000,
        1,
        3,
        65536,
        0,
    )

    bad_subsys_bytes = bytearray(efi_bytes)
    (pe_off,) = struct.unpack_from("<I", bad_subsys_bytes, 0x3C)
    struct.pack_into("<H", bad_subsys_bytes, pe_off + 24 + 68, 3)  # Windows CUI
    bad_subsys = out_dir / "bad_subsys.efi"
    bad_subsys.write_bytes(bytes(bad_subsys_bytes))
    runner.expect_value_error(
        "reject_non_efi_subsystem",
        mk_oprom.build_oprom,
        [bad_subsys],
        0x10EE,
        0x9034,
        0x038000,
        1,
        3,
        65536,
        0,
    )

    # 8. Negative tests for verify_oprom.py (corrupted header fields).
    def corrupt_and_expect(name: str, mutator, **kwargs) -> None:
        buf = bytearray(rom_bytes)
        mutator(buf)
        runner.expect_value_error(name, verify_oprom.verify_oprom_bytes, bytes(buf), **kwargs)

    corrupt_and_expect("reject_bad_rom_sig", lambda b: b.__setitem__(0, 0x00))
    corrupt_and_expect("reject_bad_efi_sig", lambda b: b.__setitem__(4, 0xFF))
    corrupt_and_expect("reject_compressed_flag", lambda b: struct.pack_into("<H", b, 0x0C, 1))
    corrupt_and_expect("reject_bad_pcir_sig", lambda b: b.__setitem__(0x1C, ord("X")))
    corrupt_and_expect("reject_wrong_code_type", lambda b: b.__setitem__(0x1C + 0x14, 0x00))
    corrupt_and_expect("reject_missing_last_flag", lambda b: b.__setitem__(0x1C + 0x15, 0x00))
    corrupt_and_expect(
        "reject_length_mismatch",
        lambda b: struct.pack_into("<H", b, 0x1C + 0x10, images[0]["image_bytes"] // 512 - 1),
    )
    corrupt_and_expect("reject_corrupt_pe_mz", lambda b: b.__setitem__(efi_off, 0x00))
    runner.expect_value_error(
        "reject_unaligned_rom_size",
        verify_oprom.verify_oprom_bytes,
        rom_bytes + b"\x00",
    )
    runner.expect_value_error(
        "reject_vendor_mismatch",
        verify_oprom.verify_oprom_bytes,
        rom_bytes,
        expect_vendor=0x8086,
    )
    runner.expect_value_error(
        "reject_class_mismatch",
        verify_oprom.verify_oprom_bytes,
        rom_bytes,
        expect_class=0x020000,
    )

    # 9. Verify non-zero trailing byte after last image in padded ROM fails.
    bad_pad = bytearray(rom_padded)
    bad_pad[-1] = 0xAB
    runner.expect_value_error("reject_nonzero_trailing_pad", verify_oprom.verify_oprom_bytes, bytes(bad_pad))

    print(f"test_mk_oprom.py summary: {runner.passed} passed, {runner.failed} failed")
    return 0 if runner.failed == 0 else 1


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--efi", type=Path, required=True)
    parser.add_argument("--rom", type=Path, required=True)
    parser.add_argument("--tmp-dir", type=Path, required=True)
    args = parser.parse_args()
    return run_tests(args.efi, args.rom, args.tmp_dir)


if __name__ == "__main__":
    sys.exit(main())
