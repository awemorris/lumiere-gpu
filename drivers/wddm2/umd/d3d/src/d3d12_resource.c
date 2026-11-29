/*
 * Lumiere GPU — D3D12 Resource & Descriptor Management
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_d3d12_device.h"
#include <stdlib.h>

int
ghci_d3d12_resource_create(GhciD3d12Device *dev, uint64_t size_bytes,
			   uint32_t format, uint32_t width, uint32_t height,
			   GhciD3d12Resource **out_res)
{
	GhciD3d12Resource *r;

	if (!dev || !out_res || size_bytes == 0)
		return -1;
	r = (GhciD3d12Resource *)calloc(1, sizeof(*r));
	if (!r)
		return -1;
	r->size_bytes = size_bytes;
	r->format = format;
	r->width = width;
	r->height = height;
	r->stride_bytes = (width * 4u + 63u) & ~63u;
	*out_res = r;
	return 0;
}

void
ghci_d3d12_resource_destroy(GhciD3d12Resource *res)
{
	free(res);
}
