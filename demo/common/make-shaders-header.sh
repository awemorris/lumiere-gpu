#!/bin/sh
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# Writes SPIR-V binaries as C arrays of words:
#
#     make-shaders-header.sh GUARD NAME FILE.spv [NAME FILE.spv ...] > shaders.h
#
set -e

guard=$1
shift

printf '/*\n * Lumiere GPU\n * Copyright (C) 2026 Awe Morris\n *\n * SPDX-License-Identifier: Zlib\n */\n\n'
printf '/*\n * SPIR-V of the shaders in this directory, made by "make shaders".\n */\n\n'
printf '#ifndef %s\n#define %s\n\n#include <stdint.h>\n' "$guard" "$guard"

while [ $# -ge 2 ]; do
	printf '\nstatic const uint32_t %s[] = {\n' "$1"
	od -An -v -tx4 "$2" | awk '{ for (i = 1; i <= NF; i++) printf "%s0x%sU,", (n++ % 8 == 0 ? (n > 1 ? "\n\t" : "\t") : " "), $i } END { printf "\n" }'
	printf '};\n'
	shift 2
done

printf '\n#endif\n'
