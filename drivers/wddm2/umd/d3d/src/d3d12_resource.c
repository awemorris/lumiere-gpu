/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 resource and descriptor management.
 */

#include "ghci_d3d12_device.h"

#include <stdlib.h>

/*
 * Creates a D3D12 buffer or texture resource descriptor with 64-byte stride alignment.
 */
int
ghci_d3d12_resource_create(
	GhciD3d12Device *dev,
	uint64_t size_bytes,
	uint32_t format,
	uint32_t width,
	uint32_t height,
	GhciD3d12Resource **out_res)
{
	GhciD3d12Resource *r;

	/* Rejects null device/output pointers or zero-byte resources. */
	if (dev == NULL || out_res == NULL || size_bytes == 0)
		return -1;

	/* Allocates the resource tracking descriptor. */
	r = (GhciD3d12Resource *)calloc(1, sizeof(*r));
	if (r == NULL)
		return -1;

	/* Records resource dimensions and 64-byte-aligned scanout stride. */
	r->size_bytes = size_bytes;
	r->format = format;
	r->width = width;
	r->height = height;
	r->stride_bytes = (width * 4u + 63u) & ~63u;
	*out_res = r;

	/* Succeeded: resource descriptor created. */
	return 0;
}

/*
 * Frees a D3D12 resource descriptor.
 */
void
ghci_d3d12_resource_destroy(
	GhciD3d12Resource *res)
{
	free(res);
}
