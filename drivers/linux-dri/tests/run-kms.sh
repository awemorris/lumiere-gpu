#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# GHCI GPU Driver
# Copyright (C) 2026 Awe Morris
#
# End-to-end hardware KMS test runner: checks device setup, runs ghci_kms_test
# under a timeout, optionally cycles module reload, captures debugfs and dmesg
# diffs, and prints a summary.

set -eu

DEV="/dev/dri/card0"
BIN="./tests/ghci_kms_test"
DEBUGFS=""
SOAK_SEC="1800"
TIMEOUT_SEC="2400"
DO_RELOAD="0"
OUT_DIR=""

usage() {
	cat >&2 <<EOF
Usage: $0 [-d /dev/dri/cardN] [-b ghci_kms_test] [-t soak_sec] [-T timeout_sec] [-o out_dir] [--reload] [tests...]
EOF
	exit 2
}

while [ $# -gt 0 ]; do
	case "$1" in
	-d)
		[ $# -ge 2 ] || usage
		DEV="$2"
		shift 2
		;;
	-b)
		[ $# -ge 2 ] || usage
		BIN="$2"
		shift 2
		;;
	-t)
		[ $# -ge 2 ] || usage
		SOAK_SEC="$2"
		shift 2
		;;
	-T)
		[ $# -ge 2 ] || usage
		TIMEOUT_SEC="$2"
		shift 2
		;;
	-o)
		[ $# -ge 2 ] || usage
		OUT_DIR="$2"
		shift 2
		;;
	--reload)
		DO_RELOAD="1"
		shift
		;;
	-h|--help)
		usage
		;;
	--)
		shift
		break
		;;
	-*)
		usage
		;;
	*)
		break
		;;
	esac
done

if [ ! -x "$BIN" ]; then
	echo "ERROR: test binary not executable: $BIN (build with: make kms-test)" >&2
	exit 1
fi

if [ ! -c "$DEV" ]; then
	echo "ERROR: DRM device not found: $DEV" >&2
	exit 1
fi

CARD_NUM="${DEV##*card}"
if [ -z "$DEBUGFS" ] && [ -r "/sys/kernel/debug/dri/${CARD_NUM}/ghci_display" ]; then
	DEBUGFS="/sys/kernel/debug/dri/${CARD_NUM}/ghci_display"
fi

if [ -z "$OUT_DIR" ]; then
	OUT_DIR="$(mktemp -d "${TMPDIR:-/tmp}/ghci-kms-run.XXXXXX")"
else
	mkdir -p "$OUT_DIR"
fi

echo "== GHCI KMS Hardware Test Run =="
echo "Device:   $DEV"
echo "Binary:   $BIN"
echo "Debugfs:  ${DEBUGFS:-unavailable}"
echo "Soak:     ${SOAK_SEC}s (timeout ${TIMEOUT_SEC}s)"
echo "Logs:     $OUT_DIR"

if [ -n "$DEBUGFS" ] && [ -r "$DEBUGFS" ]; then
	cat "$DEBUGFS" > "${OUT_DIR}/debugfs_before.txt"
fi
if command -v dmesg >/dev/null 2>&1; then
	dmesg > "${OUT_DIR}/dmesg_before.txt" 2>/dev/null || :
fi

RC=0
if [ $# -gt 0 ]; then
	timeout "$TIMEOUT_SEC" "$BIN" -d "$DEV" -D "${DEBUGFS:-}" -t "$SOAK_SEC" "$@" \
		> "${OUT_DIR}/test_output.txt" 2>&1 || RC=$?
else
	timeout "$TIMEOUT_SEC" "$BIN" -d "$DEV" -D "${DEBUGFS:-}" -t "$SOAK_SEC" all \
		> "${OUT_DIR}/test_output.txt" 2>&1 || RC=$?
fi

cat "${OUT_DIR}/test_output.txt"

if [ "$DO_RELOAD" = "1" ]; then
	echo "== Module reload test (10 cycles) =="
	RELOAD_FAIL="0"
	i=1
	while [ "$i" -le 10 ]; do
		if ! modprobe -r ghci || ! modprobe ghci; then
			echo "FAIL module_reload: cycle $i modprobe failed"
			RELOAD_FAIL="1"
			break
		fi
		sleep 1
		if ! timeout 30 "$BIN" -d "$DEV" objects >/dev/null 2>&1; then
			echo "FAIL module_reload: cycle $i objects check failed"
			RELOAD_FAIL="1"
			break
		fi
		i=$((i + 1))
	done
	if [ "$RELOAD_FAIL" = "0" ]; then
		echo "PASS module_reload: 10 cycles ok"
	else
		RC=1
	fi
fi

if [ -n "$DEBUGFS" ] && [ -r "$DEBUGFS" ]; then
	cat "$DEBUGFS" > "${OUT_DIR}/debugfs_after.txt"
	diff -u "${OUT_DIR}/debugfs_before.txt" "${OUT_DIR}/debugfs_after.txt" \
		> "${OUT_DIR}/debugfs_diff.txt" || :
	echo "== Debugfs ghci_display diff =="
	cat "${OUT_DIR}/debugfs_diff.txt"
fi

if command -v dmesg >/dev/null 2>&1 && [ -f "${OUT_DIR}/dmesg_before.txt" ]; then
	dmesg > "${OUT_DIR}/dmesg_after.txt" 2>/dev/null || :
	BEFORE_LINES="$(wc -l < "${OUT_DIR}/dmesg_before.txt")"
	tail -n +"$((BEFORE_LINES + 1))" "${OUT_DIR}/dmesg_after.txt" \
		> "${OUT_DIR}/dmesg_diff.txt" || :
	echo "== New dmesg lines (count: $(wc -l < "${OUT_DIR}/dmesg_diff.txt")) =="
	cat "${OUT_DIR}/dmesg_diff.txt"
fi

echo "== Done (exit=$RC, logs in $OUT_DIR) =="
exit "$RC"
