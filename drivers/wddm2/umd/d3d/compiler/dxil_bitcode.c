/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXIL program header and LLVM 3.7 bitcode reader.
 */

#include "ghci_dxil_compiler.h"

#include <string.h>

static uint32_t read_u32_le(const uint8_t *p);

/*
 * Parses a DXIL chunk header and verifies its LLVM 3.7 bitcode magic.
 */
int
ghci_dxil_inspect_bitcode(
	const uint8_t *dxil_chunk,
	uint32_t size,
	GhciDxilBitcodeInfo *out)
{
	uint32_t ver_word;
	uint32_t bc_off;
	uint32_t bc_size;
	uint32_t dxil_magic;

	/* Rejects null pointers or chunks shorter than the 28-byte DXIL header. */
	if (dxil_chunk == NULL || out == NULL || size < 28u)
		return -1;

	memset(out, 0, sizeof(*out));

	/*
	 * Reads the DXIL program header: [0..3] ProgramVersion, [8..11]
	 * DxilMagic ('DXIL'), [16..19] BitcodeOffset, and [20..23] BitcodeSize.
	 */
	ver_word = read_u32_le(dxil_chunk + 0);
	dxil_magic = read_u32_le(dxil_chunk + 8);
	if (dxil_magic != GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'))
		return -1;

	/* Validates that the bitcode slice fits within the DXIL chunk (overflow-safe, W-22). */
	{
		uint32_t raw_off = read_u32_le(dxil_chunk + 16);
		if (raw_off > UINT32_MAX - 8u)
			return -1;
		bc_off = 8u + raw_off;
	}
	bc_size = read_u32_le(dxil_chunk + 20);
	if (bc_off > size || size - bc_off < 4u || bc_size < 4u || bc_size > size - bc_off)
		return -1;

	/* Verifies the LLVM bitcode stream magic ('BC\xC0\xDE'). */
	if (dxil_chunk[bc_off + 0] != 'B' ||
	    dxil_chunk[bc_off + 1] != 'C' ||
	    dxil_chunk[bc_off + 2] != 0xC0u ||
	    dxil_chunk[bc_off + 3] != 0xDEu)
		return -1;

	/* Publishes the decoded shader kind, shader model version, and size. */
	out->shader_kind = (ver_word >> 16) & 0xFFFFu;
	out->major_ver = (ver_word >> 4) & 0xFu;
	out->minor_ver = ver_word & 0xFu;
	out->bitcode_bytes = bc_size;

	/* Succeeded: DXIL header and bitcode magic verified. */
	return 0;
}

/* Reads a little-endian 32-bit unsigned integer from an unaligned byte pointer. */
static uint32_t
read_u32_le(
	const uint8_t *p)
{
	/* Succeeded: returns the decoded 32-bit little-endian word. */
	return (uint32_t)p[0] |
	       ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}
