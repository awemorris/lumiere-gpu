/*
 * Lumiere GPU — DXIL Program Header & LLVM 3.7 Bitcode Reader
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_dxil_compiler.h"
#include <string.h>

static uint32_t
read_u32_le(const uint8_t *p)
{
	return (uint32_t)p[0] |
	       ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

int
ghci_dxil_inspect_bitcode(const uint8_t *dxil_chunk, uint32_t size,
			  GhciDxilBitcodeInfo *out)
{
	uint32_t ver_word, bc_off, bc_size, dxil_magic;

	if (!dxil_chunk || !out || size < 28u)
		return -1;

	memset(out, 0, sizeof(*out));
	/* DXIL Program Header:
	 *  [0..3]   ProgramVersion: [3:0]=minor, [7:4]=major, [31:16]=ProgramKind
	 *  [4..7]   SizeInUint32
	 *  [8..11]  DxilMagic ('DXIL' = 0x4C495844)
	 *  [12..15] DxilVersion
	 *  [16..19] BitcodeOffset (relative to DxilMagic at +8)
	 *  [20..23] BitcodeSize
	 */
	ver_word = read_u32_le(dxil_chunk + 0);
	dxil_magic = read_u32_le(dxil_chunk + 8);
	if (dxil_magic != GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'))
		return -1;

	bc_off = 8u + read_u32_le(dxil_chunk + 16);
	bc_size = read_u32_le(dxil_chunk + 20);
	if (bc_off + 4u > size || bc_off + bc_size > size)
		return -1;

	/* Verify LLVM bitcode wrapper/stream magic: 'BC\xC0\xDE' */
	if (dxil_chunk[bc_off + 0] != 'B' || dxil_chunk[bc_off + 1] != 'C' ||
	    dxil_chunk[bc_off + 2] != 0xC0u || dxil_chunk[bc_off + 3] != 0xDEu)
		return -1;

	out->shader_kind = (ver_word >> 16) & 0xFFFFu;
	out->major_ver = (ver_word >> 4) & 0xFu;
	out->minor_ver = ver_word & 0xFu;
	out->bitcode_bytes = bc_size;
	return 0;
}
