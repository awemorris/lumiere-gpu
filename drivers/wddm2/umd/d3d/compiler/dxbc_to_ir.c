/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXBC SM4.0-5.1 token stream validation and drv_gpu_shader_ir lowering.
 */

#include "ghci_dxil_compiler.h"

#include <errno.h>
#include <string.h>

static uint32_t read_u32_le(const uint8_t *p);

/*
 * Validates a parsed DXBC SM4/5 SHEX/SHDR container header.
 * W-21 / C-20: Returns -EINVAL on malformed/overflowing headers and -ENOTSUP
 * for valid headers until full SM4/5 bytecode lowering (U-10) is implemented.
 */
int
ghci_dxbc_to_ir(
	const GhciDxbcContainer *c,
	struct drv_gpu_shader_ir *out_ir)
{
	uint32_t ver_tok;
	uint32_t len_dwords;
	uint32_t program_type;

	/* Rejects containers missing a valid SHEX or SHDR token stream. */
	if (c == NULL || out_ir == NULL || c->shex.data == NULL || c->shex.size < 8u)
		return -EINVAL;

	/*
	 * Decodes the SM4/5 SHEX/SHDR header (overflow-safe, W-22):
	 * dword 0 holds program type in [31:16], dword 1 holds length in dwords.
	 */
	ver_tok = read_u32_le(c->shex.data + 0);
	len_dwords = read_u32_le(c->shex.data + 4);
	if (len_dwords < 2u || len_dwords > c->shex.size / 4u)
		return -EINVAL;

	program_type = (ver_tok >> 16) & 0xFFFFu;
	if (program_type != 0u && program_type != 1u &&
	    program_type != 2u && program_type != 5u)
		return -EINVAL;

	memset(out_ir, 0, sizeof(*out_ir));
	/* Full DXBC SM4/5 token-to-IR lowering is not yet implemented (W-21, U-10). */
	return -ENOTSUP;
}

/* Reads a little-endian 32-bit unsigned integer from an unaligned byte pointer. */
static uint32_t
read_u32_le(
	const uint8_t *p)
{
	return (uint32_t)p[0] |
	       ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}
