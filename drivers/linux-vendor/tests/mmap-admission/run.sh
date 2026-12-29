#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Builds and runs tests/mmap-admission/test.c against both:
#   1. the patched mirrored source zed/src/drivers/gpu/gpu.c (must PASS), and
#   2. an unpatched copy created in WORKDIR by reverse-applying
#      patches/0001-gpu-mmap-without-session-admission.patch (must build
#      cleanly and fail with a `FAIL ` assertion line).
#
# Usage:
#   sh tests/mmap-admission/run.sh [WORKDIR]
#
# Nothing is removed: build outputs remain in WORKDIR.

set -u

HERE=$(cd "$(dirname -- "$0")" && pwd)
VENDOR=$(cd "$HERE/../.." && pwd)
TOP=$(cd "$VENDOR/../.." && pwd)
WORK=${1:-${TMPDIR:-$TOP/build/tmp}/mmap-admission}
CC=${CC:-clang}
LINUX_UAPI=${LINUX_UAPI:-/usr/include}
PATCH="$VENDOR/patches/0001-gpu-mmap-without-session-admission.patch"
MIRROR_GPU="$VENDOR/zed/src/drivers/gpu/gpu.c"

mkdir -p "$WORK"
WORK=$(cd "$WORK" && pwd -P)

build_test() {
	out_bin=$1
	src_override=$2
	if [ -n "$src_override" ]; then
		"$CC" -std=gnu11 -O1 -g -Wall -Wextra -Werror \
			-ffreestanding -nostdinc -idirafter "$LINUX_UAPI" \
			-DIKVF_WORLD_ZED=1 -DCONFIG_DRIVER_GPU=1 \
			-DCONFIG_GPU_JOB_RESERVATION_MS=10000 \
			-DCONFIG_GPU_JOB_EXECUTION_MS=60000 \
			-DCONFIG_GPU_JOB_STOP_MS=10000 \
			-DCONFIG_GPU_CONTROL_MS=10000 \
			-DGPU_MMAP_ADMISSION_TEST_SOURCE="\"$src_override\"" \
			-I"$VENDOR/kapi" -I"$VENDOR/zed/include" -I"$VENDOR/zed/src" \
			-I"$VENDOR/zed" -I"$VENDOR/compat" -I"$VENDOR/zed/src/drivers/gpu" \
			-fsanitize=address,undefined -fno-sanitize-recover=all \
			-no-pie -Wl,--unresolved-symbols=ignore-all \
			"$HERE/test.c" -o "$out_bin"
	else
		"$CC" -std=gnu11 -O1 -g -Wall -Wextra -Werror \
			-ffreestanding -nostdinc -idirafter "$LINUX_UAPI" \
			-DIKVF_WORLD_ZED=1 -DCONFIG_DRIVER_GPU=1 \
			-DCONFIG_GPU_JOB_RESERVATION_MS=10000 \
			-DCONFIG_GPU_JOB_EXECUTION_MS=60000 \
			-DCONFIG_GPU_JOB_STOP_MS=10000 \
			-DCONFIG_GPU_CONTROL_MS=10000 \
			-I"$VENDOR/kapi" -I"$VENDOR/zed/include" -I"$VENDOR/zed/src" \
			-I"$VENDOR/zed" -I"$VENDOR/compat" -I"$VENDOR/zed/src/drivers/gpu" \
			-fsanitize=address,undefined -fno-sanitize-recover=all \
			-no-pie -Wl,--unresolved-symbols=ignore-all \
			"$HERE/test.c" -o "$out_bin"
	fi
}

# Pass 1: patched mirror must build and pass all checks.
if ! build_test "$WORK/test" ""; then
	echo "mmap-admission: patched test DID NOT BUILD" >&2
	exit 1
fi

if ! ASAN_OPTIONS=detect_leaks=1 timeout 300 "$WORK/test"; then
	echo "mmap-admission: patched mirror FAILED" >&2
	exit 1
fi

# Pass 2: reverse-apply the patch in a unique temporary copy; it must build and FAIL on a check.
seq=0
while :; do
	tag="$$-$seq"
	UNPATCH_DIR="$WORK/unpatched-$tag"
	if mkdir "$UNPATCH_DIR" 2>/dev/null; then
		break
	fi
	seq=$((seq + 1))
done
UNPATCH_GPU="$UNPATCH_DIR/src/drivers/gpu/gpu.c"
APPLY_LOG="$WORK/unpatched-$tag.apply.log"
BUILD_LOG="$WORK/unpatched-$tag.build.log"
RUN_LOG="$WORK/unpatched-$tag.run.log"

mkdir -p "$UNPATCH_DIR/src/drivers/gpu"
cp "$MIRROR_GPU" "$UNPATCH_GPU"

if ! (
	cd "$UNPATCH_DIR"
	unset GIT_DIR GIT_WORK_TREE GIT_INDEX_FILE
	GIT_CEILING_DIRECTORIES="$WORK" LC_ALL=C \
		git -c apply.whitespace=nowarn -c apply.ignoreWhitespace=no \
		-c core.autocrlf=false apply -R --verbose "$PATCH"
) >"$APPLY_LOG" 2>&1; then
	echo "mmap-admission: failed to reverse-apply patch for negative check" >&2
	cat "$APPLY_LOG" >&2
	exit 1
fi

if grep -q 'Skipped patch' "$APPLY_LOG"; then
	echo "mmap-admission: reverse-apply skipped patch" >&2
	cat "$APPLY_LOG" >&2
	exit 1
fi

if cmp -s "$MIRROR_GPU" "$UNPATCH_GPU"; then
	echo "mmap-admission: reverse-apply left gpu.c unchanged" >&2
	exit 1
fi

if ! build_test "$WORK/test-unpatched-$tag" "$UNPATCH_GPU" >"$BUILD_LOG" 2>&1; then
	echo "mmap-admission: unpatched test DID NOT BUILD" >&2
	cat "$BUILD_LOG" >&2
	exit 1
fi

if ASAN_OPTIONS=detect_leaks=1 timeout 300 "$WORK/test-unpatched-$tag" >"$RUN_LOG" 2>&1; then
	echo "mmap-admission: unpatched source unexpectedly PASSED" >&2
	cat "$RUN_LOG" >&2
	exit 1
fi

if ! grep -q '^FAIL ' "$RUN_LOG"; then
	echo "mmap-admission: unpatched source failed without a FAIL check" >&2
	cat "$RUN_LOG" >&2
	exit 1
fi

echo "mmap-admission: unpatched source failed as expected ($(grep -m1 '^FAIL ' "$RUN_LOG"))"
exit 0
