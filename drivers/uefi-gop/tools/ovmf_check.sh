#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Headless QEMU/OVMF check script for verifying PCI Option ROM discovery and
# UEFI Driver Binding load of ghci_gop_x64.efi.

set -eu

SCRIPT_DIR="$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
TOP_DIR="$(CDPATH= cd -- "$SCRIPT_DIR/../../.." && pwd)"

EFI_IMAGE="$TOP_DIR/build/uefi-gop/ghci_gop_x64.efi"
ROM_IMAGE="$TOP_DIR/build/uefi-gop/ghci_gop_x64.rom"
OVMF_CODE="/usr/share/OVMF/OVMF_CODE_4M.fd"
OVMF_VARS="/usr/share/OVMF/OVMF_VARS_4M.fd"
WORK_DIR="$TOP_DIR/build/tmp/ovmf-check"
QEMU_BIN="${QEMU_BIN:-qemu-system-x86_64}"
PYTHON_BIN="${PYTHON:-/usr/bin/python3}"
TIMEOUT_SEC="${OVMF_TIMEOUT_SEC:-30}"

usage() {
	cat <<EOF
Usage: $0 [options]

Options:
  --efi PATH         Path to ghci_gop_x64.efi (default: $EFI_IMAGE)
  --rom PATH         Path to ghci_gop_x64.rom (default: $ROM_IMAGE)
  --ovmf-code PATH   Path to OVMF_CODE_4M.fd (default: $OVMF_CODE)
  --ovmf-vars PATH   Path to OVMF_VARS_4M.fd (default: $OVMF_VARS)
  --work-dir PATH    Working directory for temporary VARS/FAT/logs (default: $WORK_DIR)
  --help             Show this message
EOF
}

while [ "$#" -gt 0 ]; do
	case "$1" in
	--efi)
		EFI_IMAGE="$2"
		shift 2
		;;
	--rom)
		ROM_IMAGE="$2"
		shift 2
		;;
	--ovmf-code)
		OVMF_CODE="$2"
		shift 2
		;;
	--ovmf-vars)
		OVMF_VARS="$2"
		shift 2
		;;
	--work-dir)
		WORK_DIR="$2"
		shift 2
		;;
	--help)
		usage
		exit 0
		;;
	*)
		echo "ovmf_check.sh: unknown option: $1" >&2
		usage >&2
		exit 2
		;;
	esac
done

for req in "$EFI_IMAGE" "$ROM_IMAGE" "$OVMF_CODE" "$OVMF_VARS"; do
	if [ ! -f "$req" ]; then
		echo "ovmf_check.sh: missing required file: $req" >&2
		exit 1
	fi
done

if ! command -v "$QEMU_BIN" >/dev/null 2>&1; then
	echo "ovmf_check.sh: QEMU binary not found: $QEMU_BIN" >&2
	exit 1
fi

mkdir -p "$WORK_DIR/esp"

# Build a PCI Option ROM stamped for QEMU pci-testdev (1b36:0005) so OVMF
# PciBusDxe matches the ROM PCIR vendor/device IDs against the emulated device.
TESTDEV_ROM="$WORK_DIR/ghci_gop_pci_testdev.rom"
"$PYTHON_BIN" "$SCRIPT_DIR/mk_oprom.py" \
	--vendor 0x1b36 \
	--device 0x0005 \
	--class 0x038000 \
	--max-size 65536 \
	--output "$TESTDEV_ROM" \
	"$EFI_IMAGE"

"$PYTHON_BIN" "$SCRIPT_DIR/verify_oprom.py" \
	--vendor 0x1b36 \
	--device 0x0005 \
	--class 0x038000 \
	--expect-machine 0x8664 \
	--expect-subsystem 11 \
	"$TESTDEV_ROM"

cp "$OVMF_VARS" "$WORK_DIR/OVMF_VARS.fd"
cp "$EFI_IMAGE" "$WORK_DIR/esp/ghci_gop_x64.efi"

cat > "$WORK_DIR/esp/startup.nsh" <<'EOF'
@echo -off
echo === Lumiere GOP OVMF check ===
drivers
echo === Loading EFI driver directly ===
load fs0:\ghci_gop_x64.efi
drivers
reset -s
EOF

SERIAL_LOG="$WORK_DIR/serial.log"
DEBUG_LOG="$WORK_DIR/ovmf-debug.log"

timeout "$TIMEOUT_SEC" "$QEMU_BIN" \
	-machine q35 \
	-cpu qemu64 \
	-m 256M \
	-nographic \
	-display none \
	-no-reboot \
	-drive "if=pflash,format=raw,readonly=on,file=$OVMF_CODE" \
	-drive "if=pflash,format=raw,file=$WORK_DIR/OVMF_VARS.fd" \
	-drive "format=raw,file=fat:rw:$WORK_DIR/esp" \
	-device "pci-testdev,romfile=$TESTDEV_ROM" \
	-debugcon "file:$DEBUG_LOG" \
	-global isa-debugcon.iobase=0x402 \
	-serial "file:$SERIAL_LOG"

echo "ovmf_check.sh: logs written to $SERIAL_LOG and $DEBUG_LOG"
