#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Guest init script for platform attach, probe failure, sysfs bind-attribute,
# leak, and 20-cycle unload tests under QEMU.

mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
dmesg -n 4

MODE=no-magic
for arg in $(cat /proc/cmdline); do
	case "$arg" in
	ikvf_attach_mode=*)
		MODE=${arg#ikvf_attach_mode=}
		;;
	esac
done

fail() {
	echo "IKVF-RESULT FAIL $1"
	poweroff -f
	exit 1
}

module_loaded() {
	grep -q "^$1 " /proc/modules
}

count_iomem_gpu() {
	grep -c "ikvf_ghci" /proc/iomem || true
}

count_vmalloc_ioremap() {
	grep -c "ioremap" /proc/vmallocinfo || true
}

# Verify that neither platform nor PCI driver exposes sysfs bind/unbind once loaded.
if ! insmod /ikvf/ikvf.ko; then
	fail "initial insmod ikvf.ko failed"
fi
if ! insmod /ikvf/ikvf_ghci.ko; then
	fail "initial insmod ikvf_ghci.ko failed"
fi

if [ -e /sys/bus/platform/drivers/ikvf_ghci/bind ] || \
   [ -e /sys/bus/platform/drivers/ikvf_ghci/unbind ]; then
	fail "sysfs platform bind/unbind unexpectedly present"
fi
if [ -e /sys/bus/pci/drivers/ikvf_ghci/bind ] || \
   [ -e /sys/bus/pci/drivers/ikvf_ghci/unbind ]; then
	fail "sysfs pci bind/unbind unexpectedly present"
fi
if [ -e /sys/bus/platform/drivers/ikvf_ghci/c0000000.gpu ]; then
	fail "platform GPU node unexpectedly bound"
fi

if ! rmmod ikvf_ghci; then
	fail "initial rmmod ikvf_ghci failed"
fi
if ! rmmod ikvf; then
	fail "initial rmmod ikvf failed"
fi

base_iomem=$(count_iomem_gpu)
base_vmalloc=$(count_vmalloc_ioremap)

# Cycle load/probe-fail/unload 20 times and check resource counts remain stable.
cycle=1
while [ "$cycle" -le 20 ]; do
	if ! insmod /ikvf/ikvf.ko; then
		fail "cycle $cycle: insmod ikvf.ko failed"
	fi
	if ! insmod /ikvf/ikvf_ghci.ko; then
		fail "cycle $cycle: insmod ikvf_ghci.ko failed"
	fi
	if [ -e /sys/bus/platform/drivers/ikvf_ghci/c0000000.gpu ]; then
		fail "cycle $cycle: platform GPU unexpectedly bound"
	fi
	if [ "$(count_iomem_gpu)" -ne "$base_iomem" ]; then
		fail "cycle $cycle: /proc/iomem leak"
	fi
	if ! rmmod ikvf_ghci; then
		fail "cycle $cycle: rmmod ikvf_ghci failed"
	fi
	if module_loaded ikvf_ghci; then
		fail "cycle $cycle: ikvf_ghci still loaded after rmmod"
	fi
	if ! rmmod ikvf; then
		fail "cycle $cycle: rmmod ikvf failed"
	fi
	if module_loaded ikvf; then
		fail "cycle $cycle: ikvf still loaded after rmmod"
	fi
	if [ "$(count_vmalloc_ioremap)" -gt "$base_vmalloc" ]; then
		fail "cycle $cycle: /proc/vmallocinfo ioremap leak ($base_vmalloc -> $(count_vmalloc_ioremap))"
	fi
	cycle=$((cycle + 1))
done

# Inspect dmesg for unexpected kernel diagnostics.
if [ "$MODE" = "magic-bootcaps" ]; then
	bad=$(dmesg | grep -E "BUG|WARNING|Oops|taint" | \
		grep -v "loading out-of-tree module taints kernel" | \
		grep -v "at shim/todo-wait\.c:" || true)
else
	bad=$(dmesg | grep -E "BUG|WARNING|Oops|taint" | \
		grep -v "loading out-of-tree module taints kernel" || true)
fi

if [ -n "$bad" ]; then
	echo "$bad"
	fail "unexpected kernel diagnostic in dmesg"
fi

echo "IKVF-RESULT PASS mode=$MODE cycles=20 iomem=$base_iomem vmalloc=$base_vmalloc"
poweroff -f
exit 0
