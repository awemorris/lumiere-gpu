#!/bin/sh
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# Checks that a binary PPM holds a picture rather than a single color:
#
#     check-image.sh FILE.ppm MINIMUM_COLORS
#
set -e

# The three header lines are the magic, the size and the maximum value.
colors=$(tail -n +4 "$1" | od -An -v -tx1 -w3 | sort -u | wc -l)

if [ "$colors" -lt "$2" ]; then
	echo "FAIL: $1 has $colors colors, fewer than $2" >&2
	exit 1
fi

echo "PASS: $1 has $colors colors"
