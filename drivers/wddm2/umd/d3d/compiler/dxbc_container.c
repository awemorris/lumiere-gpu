/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXBC container parser for DXIL, SHEX/SHDR, ISGN, OSGN, PSV0, and RTS0.
 */

#include "ghci_dxil_compiler.h"

#include <string.h>

static uint32_t read_u32_le(const uint8_t *p);

/*
 * Parses a DXBC container header and indexes its known FourCC chunks.
 */
int
ghci_dxbc_parse_container(
	const void *bytes,
	size_t len,
	GhciDxbcContainer *out)
{
	const uint8_t *b;
	uint32_t magic;
	uint32_t total_bytes;
	uint32_t chunk_count;
	uint32_t i;
	uint32_t off;
	uint32_t fcc;
	uint32_t csz;
	GhciDxbcChunkView view;

	b = (const uint8_t *)bytes;

	/* Rejects null pointers or buffers smaller than the 32-byte DXBC header. */
	if (bytes == NULL || out == NULL || len < 32u)
		return -1;

	/* Validates the 'DXBC' FourCC magic at offset 0. */
	memset(out, 0, sizeof(*out));
	magic = read_u32_le(b + 0);
	if (magic != GHCI_DXBC_FOURCC('D', 'X', 'B', 'C'))
		return -1;

	/* Reads container byte length and chunk count (skipping MD5 digest/version). */
	total_bytes = read_u32_le(b + 24);
	chunk_count = read_u32_le(b + 28);
	if (total_bytes > len || total_bytes < 32u)
		return -1;

	if (chunk_count > 64u || 32u + chunk_count * 4u > total_bytes)
		return -1;

	out->total_bytes = total_bytes;
	out->chunk_count = chunk_count;

	/* Walks the chunk offset table and records known DXBC/DXIL chunks (overflow-safe, W-22). */
	for (i = 0; i < chunk_count; i++) {
		off = read_u32_le(b + 32u + i * 4u);
		if (off > total_bytes || total_bytes - off < 8u)
			return -1;

		fcc = read_u32_le(b + off);
		csz = read_u32_le(b + off + 4u);
		if (csz > total_bytes - off - 8u)
			return -1;

		view.fourcc = fcc;
		view.data = b + off + 8u;
		view.size = csz;

		if (fcc == GHCI_DXBC_FOURCC('I', 'S', 'G', 'N') ||
		    fcc == GHCI_DXBC_FOURCC('I', 'S', 'G', '1')) {
			out->isgn = view;
		} else if (fcc == GHCI_DXBC_FOURCC('O', 'S', 'G', 'N') ||
			   fcc == GHCI_DXBC_FOURCC('O', 'S', 'G', '1')) {
			out->osgn = view;
		} else if (fcc == GHCI_DXBC_FOURCC('P', 'S', 'V', '0')) {
			out->psv0 = view;
		} else if (fcc == GHCI_DXBC_FOURCC('R', 'T', 'S', '0')) {
			out->rts0 = view;
		} else if (fcc == GHCI_DXBC_FOURCC('D', 'X', 'I', 'L')) {
			out->dxil = view;
		} else if (fcc == GHCI_DXBC_FOURCC('S', 'H', 'E', 'X') ||
			   fcc == GHCI_DXBC_FOURCC('S', 'H', 'D', 'R')) {
			out->shex = view;
		}
	}

	/* Succeeded: DXBC container parsed. */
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
