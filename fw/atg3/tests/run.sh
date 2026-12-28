#!/bin/sh
# Builds the pure GHCI 1.0/1.1 CP firmware (fw/gpu-v003/) for the host
# (FW_HOST) with ASan+UBSan and runs all structured GHCI test suites in
# fwtest.c; prints "PASS fwtest.<case>" per suite and "PASS fwtest";
# exits non-zero on any failure.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu
root=$(cd "$(dirname -- "$0")/../../.." && pwd)
src=$root/fw/gpu-v003
out=$root/build/fw-gpu-v003-host
mkdir -p "$out"
srcs=
for c in "$src"/*.c; do
	case $(basename "$c") in
	main.c | lib.c) ;;
	*) srcs="$srcs $c" ;;
	esac
done
# shellcheck disable=SC2086
timeout 120 cc -std=c99 -O1 -g -DFW_HOST -DFW_LINE_BYTES=64u -I"$root/include" -I"$src" \
	-Wall -Wextra -Werror -Wno-unused-parameter -fsanitize=address,undefined \
	-fno-sanitize-recover=undefined -o "$out/fwtest" $srcs "$src/tests/fwhost.c" "$src/tests/fwtest.c" -lm
timeout 120 "$out/fwtest"
