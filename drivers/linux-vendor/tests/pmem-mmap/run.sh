#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Builds and runs the host unit test for ikvf_pmem_mmap_subrange() directly
# against shim/pmem.c without requiring a kernel build tree.

set -eu

HERE=$(cd "$(dirname -- "$0")" && pwd)
VENDOR=$(cd "$HERE/../.." && pwd)
TOP=$(cd "$VENDOR/../.." && pwd)
OUT_DIR="$TOP/build/tmp/pmem-mmap-test"
CC=${CC:-gcc}

mkdir -p "$OUT_DIR"

"$CC" -std=gnu11 -O2 -Wall -Wextra -Werror \
	-DIKVF_PMEM_MMAP_HOST_TEST=1 \
	-o "$OUT_DIR/pmem-mmap-test" \
	"$VENDOR/shim/pmem.c" \
	"$HERE/test.c"

"$OUT_DIR/pmem-mmap-test"
