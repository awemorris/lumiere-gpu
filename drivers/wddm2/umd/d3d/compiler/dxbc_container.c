/*
 * Lumiere GPU — DXBC Container Parser (DXIL, SHEX/SHDR, ISGN, OSGN, PSV0, RTS0)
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
ghci_dxbc_parse_container(const void *bytes, size_t len, GhciDxbcContainer *out)
{
	const uint8_t *b = (const uint8_t *)bytes;
	uint32_t magic, total_bytes, chunk_count, i;

	if (!bytes || !out || len < 32u)
		return -1;

	memset(out, 0, sizeof(*out));
	magic = read_u32_le(b + 0);
	if (magic != GHCI_DXBC_FOURCC('D', 'X', 'B', 'C'))
		return -1;

	/* Bytes 4..19: 16-byte MD5 digest */
	/* Bytes 20..23: version (1) */
	total_bytes = read_u32_le(b + 24);
	chunk_count = read_u32_le(b + 28);
	if (total_bytes > len || total_bytes < 32u)
		return -1;
	if (chunk_count > 64u || 32u + chunk_count * 4u > total_bytes)
		return -1;

	out->total_bytes = total_bytes;
	out->chunk_count = chunk_count;

	for (i = 0; i < chunk_count; i++) {
		uint32_t off = read_u32_le(b + 32u + i * 4u);
		uint32_t fcc, csz;
		GhciDxbcChunkView view;

		if (off + 8u > total_bytes)
			return -1;
		fcc = read_u32_le(b + off);
		csz = read_u32_le(b + off + 4u);
		if (off + 8u + csz > total_bytes)
			return -1;

		view.fourcc = fcc;
		view.data = b + off + 8u;
		view.size = csz;

		if (fcc == GHCI_DXBC_FOURCC('I', 'S', 'G', 'N') ||
		    fcc == GHCI_DXBC_FOURCC('I', 'S', 'G', '1'))
			out->isgn = view;
		else if (fcc == GHCI_DXBC_FOURCC('O', 'S', 'G', 'N') ||
			 fcc == GHCI_DXBC_FOURCC('O', 'S', 'G', '1'))
			out->osgn = view;
		else if (fcc == GHCI_DXBC_FOURCC('P', 'S', 'V', '0'))
			out->psv0 = view;
		else if (fcc == GHCI_DXBC_FOURCC('R', 'T', 'S', '0'))
			out->rts0 = view;
		else if (fcc == GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'))
			out->dxil = view;
		else if (fcc == GHCI_DXBC_FOURCC('S', 'H', 'E', 'X') ||
			 fcc == GHCI_DXBC_FOURCC('S', 'H', 'D', 'R'))
			out->shex = view;
	}

	return 0;
}
