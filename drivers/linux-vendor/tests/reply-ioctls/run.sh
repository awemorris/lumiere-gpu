#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Runs both the lexical handle_fd_install() caller audit on zed/src/drivers/gpu/gpu.c
# and the host unit test for shim/reply.c.

set -eu

HERE=$(cd "$(dirname -- "$0")" && pwd)
VENDOR=$(cd "$HERE/../.." && pwd)
TOP=$(cd "$VENDOR/../.." && pwd)
OUT_DIR="$TOP/build/tmp/reply-ioctls-test"
CC=${CC:-gcc}
PYTHON3=${PYTHON3:-/usr/bin/python3}

mkdir -p "$OUT_DIR"

"$PYTHON3" -I "$HERE/check_calls.py"

"$CC" -std=gnu11 -O2 -Wall -Wextra -Werror \
	-DIKVF_WORLD_ZED=1 \
	-I"$VENDOR/zed/include" \
	-I"$VENDOR/shim" \
	-c "$VENDOR/shim/reply.c" \
	-o "$OUT_DIR/reply.o"

"$CC" -std=gnu11 -O2 -Wall -Wextra -Werror \
	-DIKVF_WORLD_ZED=1 \
	-I"$VENDOR/zed/include" \
	-I"$VENDOR/shim" \
	-o "$OUT_DIR/reply-unit" \
	"$HERE/test_reply.c" \
	"$OUT_DIR/reply.o"

"$OUT_DIR/reply-unit"
