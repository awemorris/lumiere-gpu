#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Guest init script executed as rdinit=/ikvf-init inside QEMU.
# Mounts virtual filesystems, runs the ikvf self-test, cycles ikvf and
# ikvf_ghci load/unload 20 times, checks dmesg for kernel faults or taints,
# emits one IKVF-RESULT line, and powers off cleanly.

mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
dmesg -n 4

fail() {
	echo "IKVF-RESULT FAIL $1"
	poweroff -f
	exit 1
}

# BusyBox rmmod (MODPROBE_SMALL) exits 0 even when kernel removal is refused,
# so verify module load and unload state directly against /proc/modules.
module_loaded() {
	grep -q "^$1 " "${2:-/proc/modules}"
}

# Step 1: Load ikvf.ko with selftest=1 and verify zero failures.
if ! insmod /ikvf/ikvf.ko selftest=1; then
	dmesg | grep ikvf
	fail "insmod ikvf.ko selftest=1 failed"
fi

if ! module_loaded ikvf; then
	dmesg | grep ikvf
	fail "ikvf not in /proc/modules after selftest insmod"
fi

if ! dmesg | grep -q "ikvf-selftest: total [0-9][0-9]* failed 0"; then
	dmesg | grep ikvf-selftest
	fail "selftest summary missing failed 0"
fi

if dmesg | grep -q "ikvf-selftest: .* FAILED"; then
	dmesg | grep ikvf-selftest
	fail "selftest reported a FAILED item"
fi

if ! rmmod ikvf; then
	fail "rmmod ikvf after selftest failed"
fi

if module_loaded ikvf; then
	fail "ikvf still in /proc/modules after selftest rmmod"
fi

# Step 2: Load ikvf -> ikvf_ghci, verify busy rmmod refusal, unload in reverse, 20 cycles.
cycle=1
while [ "$cycle" -le 20 ]; do
	if ! insmod /ikvf/ikvf.ko; then
		fail "cycle $cycle: insmod ikvf.ko failed"
	fi
	if ! module_loaded ikvf; then
		fail "cycle $cycle: ikvf not in /proc/modules after insmod"
	fi
	if ! insmod /ikvf/ikvf_ghci.ko; then
		fail "cycle $cycle: insmod ikvf_ghci.ko failed"
	fi
	if ! module_loaded ikvf_ghci; then
		fail "cycle $cycle: ikvf_ghci not in /proc/modules after insmod"
	fi
	rmmod ikvf 2>/dev/null || true
	if ! module_loaded ikvf; then
		fail "cycle $cycle: rmmod ikvf removed ikvf while ikvf_ghci loaded"
	fi
	if ! module_loaded ikvf_ghci; then
		fail "cycle $cycle: ikvf_ghci missing after busy rmmod ikvf"
	fi
	if ! rmmod ikvf_ghci; then
		fail "cycle $cycle: rmmod ikvf_ghci failed"
	fi
	if module_loaded ikvf_ghci; then
		fail "cycle $cycle: ikvf_ghci still in /proc/modules after rmmod"
	fi
	if ! rmmod ikvf; then
		fail "cycle $cycle: rmmod ikvf failed"
	fi
	if module_loaded ikvf; then
		fail "cycle $cycle: ikvf still in /proc/modules after rmmod"
	fi
	cycle=$((cycle + 1))
done

# Step 3: Check dmesg for BUG, WARNING, Oops, or unexpected taint.
bad=$(dmesg | grep -E "BUG|WARNING|Oops|taint" | grep -v "loading out-of-tree module taints kernel")
if [ -n "$bad" ]; then
	echo "$bad"
	fail "unexpected kernel diagnostic in dmesg"
fi

dmesg | grep "ikvf-selftest: total [0-9][0-9]* failed 0"
echo "IKVF-RESULT PASS"
poweroff -f
exit 0
