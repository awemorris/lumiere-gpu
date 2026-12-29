# GHCI UEFI GOP Driver and PCI Option ROM

Standalone x86_64 UEFI Graphics Output Protocol (GOP) driver and PCI Expansion
ROM packaging tools for discrete PCIe GPUs implementing the GHCI 1.1 `BOOT_DISP`
window (`spec/ghci-1.1.md`, Section 13.3 and Section 15.2).

## Contents

- `include/uefi.h`: Minimal UEFI 2.10 protocol and Boot Services declarations.
- `src/`: UEFI Driver Model implementation (`efi_main`, Driver Binding,
  Component Name 2, PCIe configuration matching, `BOOT_DISP` MMIO probing,
  shadow-backed `QueryMode` / `SetMode` / `Blt`, and freestanding memory
  helpers).
- `tools/mk_oprom.py`: Packages one or more PE32/PE32+ `.efi` images into an
  uncompressed PCI Expansion ROM (`.rom`).
- `tools/verify_oprom.py`: Validates PCI Expansion ROM headers, PCIR tables,
  size limits, and embedded PE32/PE32+ headers.
- `tools/ovmf_check.sh`: Headless QEMU/OVMF check script for verifying PCI
  Option ROM discovery and EFI driver loading.
- `tests/`: Mock UEFI host test harness (`test_ghci_gop.c`) and Option ROM
  packaging/verification tests (`test_mk_oprom.py`).

## Build and Host Tests

Build artifacts are written under `build/uefi-gop/` at the repository root.

```sh
# Build the x86_64 PE32+ EFI boot service driver (build/uefi-gop/ghci_gop_x64.efi)
make -j4 -C drivers/uefi-gop efi

# Package the PCI Expansion ROM (build/uefi-gop/ghci_gop_x64.rom)
make -j4 -C drivers/uefi-gop rom

# Verify ROM and PE32+ headers
make -j4 -C drivers/uefi-gop verify

# Run all host unit tests (C GOP mock harness and Python ROM suite)
make -j4 -C drivers/uefi-gop test
```

Override `PCI_VENDOR`, `PCI_DEVICE`, or `PCI_CLASS` on the `make` command line
to stamp the ROM for a different board identifier (defaults: `0x10ee`,
`0x9034`, `0x038000`).

## OVMF Load Check

`tools/ovmf_check.sh` requires QEMU (`qemu-system-x86_64`) and OVMF
(`/usr/share/OVMF/OVMF_CODE_4M.fd`, `/usr/share/OVMF/OVMF_VARS_4M.fd`):

```sh
./drivers/uefi-gop/tools/ovmf_check.sh
```
