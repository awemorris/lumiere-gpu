#!/bin/sh
# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Compiles tests/kapi-check/check.c twice with host clang: once against the
# upstream zedBSD include/ tree archived from the recorded commit, and once
# against the local kapi/ headers.

set -eu

if [ "$#" -ne 2 ]; then
	echo "usage: $0 <zedbsd-git-dir> <commit-sha>" >&2
	exit 2
fi

REPO=$1
COMMIT=$2
HERE=$(cd "$(dirname -- "$0")" && pwd)
VENDOR=$(cd "$HERE/../.." && pwd)
TOP=$(cd "$VENDOR/../.." && pwd)
WORK="$TOP/build/tmp/kapi-check"
UPSTREAM="$WORK/upstream-$COMMIT"
CC=${CC:-clang}
RESDIR=$("$CC" -print-resource-dir)

mkdir -p "$UPSTREAM"

# Extracts the upstream include/ tree from git objects at COMMIT.
git -C "$REPO" archive "$COMMIT" include | tar -xf - -C "$UPSTREAM"

# Pass 1: compiles check.c against upstream zedBSD headers.
"$CC" -std=gnu11 -O1 -g -Wall -Wextra -Werror \
	-ffreestanding -nostdinc -isystem "$RESDIR/include" \
	-DKERN_UAPI_NATIVE -DHAL_ARCH_X86_64 -DKERN_KCRT_NATIVE \
	-I"$UPSTREAM/include" -I"$UPSTREAM/include/libc" \
	-fsyntax-only "$HERE/check.c"

# Pass 2: compiles check.c against local kapi/ and compat/ headers.
"$CC" -std=gnu11 -O1 -g -Wall -Wextra -Werror \
	-ffreestanding -nostdinc \
	-DIKVF_WORLD_ZED=1 \
	-I"$VENDOR/kapi" -I"$VENDOR/compat" \
	-fsyntax-only "$HERE/check.c"

echo "kapi-check: ok ($COMMIT)"
