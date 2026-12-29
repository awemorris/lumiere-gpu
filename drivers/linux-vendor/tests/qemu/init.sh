#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Guest init script executed as rdinit=/ikvf-init inside QEMU.
# Exercises ikvf.ko selftest=1, 20-cycle ikvf/ikvf_ghci load/unload,
# ikvf_test_thread.ko detached-thread stress (when built with IKVF_TESTS=1),
# 20-cycle selftest_fail=1 -EIO teardown safety, and selftest=2 WARN count
# verification, then emits one IKVF-RESULT line and powers off cleanly.

mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t devtmpfs devtmpfs /dev
mkdir -p /sys/kernel/debug
mount -t debugfs none /sys/kernel/debug 2>/dev/null || true
dmesg -n 4

ikvf_suite="all"
ikvf_skip_base="0"
for arg in $(cat /proc/cmdline); do
	case "$arg" in
		ikvf_suite=*)
			ikvf_suite="${arg#ikvf_suite=}"
			;;
		ikvf_skip_base=*)
			ikvf_skip_base="${arg#ikvf_skip_base=}"
			;;
	esac
done

fail() {
	echo "IKVF-RESULT FAIL $1"
	poweroff -f
	exit 1
}

mark() {
	up=$(cut -d' ' -f1 /proc/uptime)
	echo "ikvf-qemu [${up}s]: $1"
}

# BusyBox rmmod (MODPROBE_SMALL) exits 0 even when kernel removal is refused,
# so verify module load and unload state directly against /proc/modules.
module_loaded() {
	grep -q "^$1 " "${2:-/proc/modules}"
}

if [ "$ikvf_skip_base" != "1" ]; then
# Step 1: Load ikvf.ko with selftest=1 and verify zero failures.
mark "step1 selftest=1 begin"
if ! insmod /ikvf/ikvf.ko selftest=1; then
	dmesg | grep ikvf
	fail "insmod ikvf.ko selftest=1 failed"
fi

if ! module_loaded ikvf; then
	dmesg | grep ikvf
	fail "ikvf not in /proc/modules after selftest=1 insmod"
fi

if ! dmesg | grep -q "ikvf-selftest: total [0-9][0-9]* failed 0"; then
	dmesg | grep ikvf-selftest
	fail "selftest=1 summary missing failed 0"
fi

if dmesg | grep -q "ikvf-selftest: .* FAILED"; then
	dmesg | grep ikvf-selftest
	fail "selftest=1 reported a FAILED item"
fi

dmesg | grep "ikvf-selftest: deadline "
dmesg | grep "ikvf-selftest: total "

if ! rmmod ikvf; then
	fail "rmmod ikvf after selftest=1 failed"
fi

if module_loaded ikvf; then
	fail "ikvf still in /proc/modules after selftest=1 rmmod"
fi

# Step 2: Load ikvf -> ikvf_ghci, verify busy rmmod refusal, unload in reverse, 20 cycles.
mark "step2 20x load/unload begin"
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

# Step 3: Extended thread-module and -EIO init-failure tests (IKVF_TESTS=1).
if [ -f /ikvf/ikvf_test_thread.ko ]; then
	if ! insmod /ikvf/ikvf.ko; then
		fail "thread-test: insmod ikvf.ko failed"
	fi

	# Step 3a: 1000 short-lived detached threads in one insmod, plus 8 persistent workers.
	mark "step3a thread count=1000 begin"
	if ! insmod /ikvf/ikvf_test_thread.ko count=1000; then
		dmesg | grep ikvf-test-thread
		fail "thread-test: insmod ikvf_test_thread.ko count=1000 failed"
	fi
	if ! module_loaded ikvf_test_thread; then
		fail "thread-test: ikvf_test_thread not loaded after count=1000"
	fi
	if ! dmesg | grep -q "ikvf-test-thread: short created=1000 started=1000 finished=1000"; then
		dmesg | grep ikvf-test-thread
		fail "thread-test: count=1000 completion mismatch"
	fi
	dmesg | grep "ikvf-test-thread: short "
	if ! rmmod ikvf_test_thread; then
		fail "thread-test: rmmod ikvf_test_thread after count=1000 failed"
	fi
	if module_loaded ikvf_test_thread; then
		fail "thread-test: ikvf_test_thread still loaded after count=1000 rmmod"
	fi
	if dmesg | grep -q "ikvf-test-thread: FAILED"; then
		dmesg | grep ikvf-test-thread
		fail "thread-test: FAILED after count=1000"
	fi

	# Step 3b: 100 cycles of 8 persistent detached workers (insmod + rmmod).
	mark "step3b 100x thread insmod/rmmod begin"
	cycle=1
	while [ "$cycle" -le 100 ]; do
		if ! insmod /ikvf/ikvf_test_thread.ko; then
			fail "thread-cycle $cycle: insmod ikvf_test_thread.ko failed"
		fi
		if ! module_loaded ikvf_test_thread; then
			fail "thread-cycle $cycle: ikvf_test_thread not loaded"
		fi
		if ! rmmod ikvf_test_thread; then
			fail "thread-cycle $cycle: rmmod ikvf_test_thread failed"
		fi
		if module_loaded ikvf_test_thread; then
			fail "thread-cycle $cycle: ikvf_test_thread still loaded after rmmod"
		fi
		cycle=$((cycle + 1))
	done
	if dmesg | grep -q "ikvf-test-thread: FAILED"; then
		dmesg | grep ikvf-test-thread
		fail "thread-cycle: FAILED diagnostic in dmesg"
	fi

	# Step 3c: 100 cycles of deliberate init failure (-EIO) after draining 8 workers.
	mark "step3c 100x thread fail_init=1 begin"
	cycle=1
	while [ "$cycle" -le 100 ]; do
		if insmod /ikvf/ikvf_test_thread.ko fail_init=1 2>/dev/null; then
			fail "thread-fail-init $cycle: insmod unexpectedly succeeded"
		fi
		if module_loaded ikvf_test_thread; then
			fail "thread-fail-init $cycle: ikvf_test_thread loaded after fail_init=1"
		fi
		cycle=$((cycle + 1))
	done
	if dmesg | grep -q "ikvf-test-thread: FAILED"; then
		dmesg | grep ikvf-test-thread
		fail "thread-fail-init: FAILED diagnostic in dmesg"
	fi

	if ! rmmod ikvf; then
		fail "thread-test: rmmod ikvf failed"
	fi
	if module_loaded ikvf; then
		fail "thread-test: ikvf still loaded after thread-test rmmod"
	fi

	# Step 3d: 20 cycles of deliberate selftest failure (-EIO), then normal load/unload.
	mark "step3d 20x selftest_fail=1 begin"
	cycle=1
	while [ "$cycle" -le 20 ]; do
		if insmod /ikvf/ikvf.ko selftest=1 selftest_fail=1 2>/dev/null; then
			fail "selftest-fail $cycle: insmod unexpectedly succeeded"
		fi
		if module_loaded ikvf; then
			fail "selftest-fail $cycle: ikvf loaded after selftest_fail=1"
		fi
		mark "step3d cycle $cycle done"
		cycle=$((cycle + 1))
	done

	unexpected_fail=$(dmesg | grep "ikvf-selftest: .* FAILED" | grep -v "forced_fail")
	if [ -n "$unexpected_fail" ]; then
		echo "$unexpected_fail"
		fail "selftest-fail: unexpected FAILED item"
	fi

	if ! insmod /ikvf/ikvf.ko; then
		fail "selftest-fail: normal insmod ikvf.ko failed afterwards"
	fi
	if ! module_loaded ikvf; then
		fail "selftest-fail: ikvf not loaded after recovery insmod"
	fi
	if ! rmmod ikvf; then
		fail "selftest-fail: normal rmmod ikvf failed afterwards"
	fi
	if module_loaded ikvf; then
		fail "selftest-fail: ikvf still loaded after recovery rmmod"
	fi
fi

# Step 4: Verify zero unexpected kernel diagnostics before selftest=2.
bad=$(dmesg | grep -E "BUG|WARNING|Oops|taint" | grep -v "loading out-of-tree module taints kernel")
if [ -n "$bad" ]; then
	echo "$bad"
	fail "unexpected kernel diagnostic before selftest=2"
fi

# Step 5: Run selftest=2 and verify failed 0 with exactly the 2 intentional WARNs.
mark "step5 selftest=2 begin"
if ! insmod /ikvf/ikvf.ko selftest=2; then
	dmesg | grep ikvf
	fail "insmod ikvf.ko selftest=2 failed"
fi

if ! module_loaded ikvf; then
	fail "ikvf not in /proc/modules after selftest=2 insmod"
fi

if ! dmesg | grep -q "ikvf-selftest: refcount_bugs ok"; then
	fail "selftest=2 missing refcount_bugs ok"
fi

if ! dmesg | grep -q "ikvf-selftest: waitq_mmap_deadlock ok"; then
	fail "selftest=2 missing waitq_mmap_deadlock ok"
fi

last_summary=$(dmesg | grep "ikvf-selftest: total " | tail -n 1)
echo "selftest2-summary: $last_summary"
case "$last_summary" in
	*" failed 0")
		;;
	*)
		dmesg | grep ikvf-selftest
		fail "selftest=2 did not report failed 0"
		;;
esac

if ! rmmod ikvf; then
	fail "rmmod ikvf after selftest=2 failed"
fi

if module_loaded ikvf; then
	fail "ikvf still in /proc/modules after selftest=2 rmmod"
fi

bad_fatal=$(dmesg | grep -E "BUG|Oops")
if [ -n "$bad_fatal" ]; then
	echo "$bad_fatal"
	fail "BUG or Oops detected after selftest=2"
fi

warn_count=$(dmesg | grep -c "WARNING:")
ref_warn=$(dmesg | grep -c "ikvf: reference count bug in refcount_get; count saturated")
mmap_warn=$(dmesg | grep -c "ikvf: waitq_sleep called inside mmap context")
echo "selftest2-warns: total=$warn_count refcount=$ref_warn mmap=$mmap_warn"

if [ "$warn_count" -ne 2 ] || [ "$ref_warn" -ne 1 ] || [ "$mmap_warn" -ne 1 ]; then
	dmesg | grep -E "WARNING:|ikvf: "
	fail "unexpected WARN count after selftest=2 (total=$warn_count ref=$ref_warn mmap=$mmap_warn)"
fi
fi

# Step 6: Run /dev/gpu0 user-space tests against ikvf_test.ko when present.
if [ -f /ikvf/ikvf_test.ko ] && [ -x /ikvf/ikvf-test ]; then
	mark "step6 user-suite ($ikvf_suite) begin"
	warn_before=$(dmesg | grep -c "WARNING:")
	if ! insmod /ikvf/ikvf.ko; then
		fail "user-suite: insmod ikvf.ko failed"
	fi
	if ! insmod /ikvf/ikvf_test.ko; then
		dmesg | grep ikvf
		fail "user-suite: insmod ikvf_test.ko failed"
	fi

	/ikvf/ikvf-test --suite "$ikvf_suite" --test-ko /ikvf/ikvf_test.ko
	user_rc=$?
	if [ "$user_rc" -ne 0 ]; then
		dmesg | grep -E "ikvf|BUG|WARNING|Oops|hung" | tail -n 80
		fail "user-suite failed (rc=$user_rc)"
	fi

	bad_fatal=$(dmesg | grep -E "BUG|Oops|hung task")
	if [ -n "$bad_fatal" ]; then
		echo "$bad_fatal"
		fail "BUG/Oops/hung task after user-suite"
	fi

	warn_after=$(dmesg | grep -c "WARNING:")
	keep_warn=$(dmesg | grep -c "ikvf: pinning driver modules permanently:")
	warn_delta=$((warn_after - warn_before))
	echo "user-suite-warns: delta=$warn_delta keep=$keep_warn"

	if [ "$ikvf_suite" = "remove" ] || [ "$ikvf_suite" = "all" ]; then
		if ! dmesg | grep -q "ikvf: pmem abandoned: leaked [1-9][0-9]* allocation(s) ([1-9][0-9]* bytes) without dma_free_attrs"; then
			dmesg | grep "ikvf:" | tail -n 40
			fail "missing abandoned pmem leak log line after forced removal"
		fi
		dmesg | grep "ikvf: pmem abandoned:"
		if [ "$keep_warn" -ne 1 ] || [ "$warn_delta" -ne 1 ]; then
			dmesg | grep -E "WARNING:|ikvf:" | tail -n 60
			fail "unexpected WARNING count after forced removal (delta=$warn_delta keep=$keep_warn)"
		fi
	else
		if [ "$warn_delta" -ne 0 ]; then
			dmesg | grep -E "WARNING:|ikvf:" | tail -n 60
			fail "unexpected WARNING during user-suite (delta=$warn_delta)"
		fi
		if module_loaded ikvf_test; then
			rmmod ikvf_test || fail "user-suite: rmmod ikvf_test failed"
		fi
		if module_loaded ikvf; then
			rmmod ikvf || fail "user-suite: rmmod ikvf failed"
		fi
	fi
fi

echo "IKVF-RESULT PASS"
poweroff -f
exit 0
