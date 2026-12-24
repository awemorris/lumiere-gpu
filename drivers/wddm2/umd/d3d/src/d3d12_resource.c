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

/* Returns bytes per pixel for a GHCI uncompressed format code (W-34). */
static uint32_t
ghci_fmt_bytes_per_pixel(
	uint32_t fmt)
{
	switch (fmt) {
	case GHCI_FMT_R8_UNORM:
	case GHCI_FMT_R8_SNORM:
	case GHCI_FMT_R8_UINT:
	case GHCI_FMT_R8_SINT:
	case GHCI_FMT_S8_UINT:
		return 1u;
	case GHCI_FMT_R8G8_UNORM:
	case GHCI_FMT_R8G8_SNORM:
	case GHCI_FMT_R8G8_UINT:
	case GHCI_FMT_R8G8_SINT:
	case GHCI_FMT_R16_UNORM:
	case GHCI_FMT_R16_SNORM:
	case GHCI_FMT_R16_UINT:
	case GHCI_FMT_R16_SINT:
	case GHCI_FMT_R16_SFLOAT:
	case GHCI_FMT_R5G6B5_UNORM_P16:
	case GHCI_FMT_A1R5G5B5_UNORM_P16:
	case GHCI_FMT_B4G4R4A4_UNORM_P16:
	case GHCI_FMT_D16_UNORM:
		return 2u;
	case GHCI_FMT_R16G16B16A16_UNORM:
	case GHCI_FMT_R16G16B16A16_SNORM:
	case GHCI_FMT_R16G16B16A16_UINT:
	case GHCI_FMT_R16G16B16A16_SINT:
	case GHCI_FMT_R16G16B16A16_SFLOAT:
	case GHCI_FMT_R32G32_UINT:
	case GHCI_FMT_R32G32_SINT:
	case GHCI_FMT_R32G32_SFLOAT:
	case GHCI_FMT_D32_SFLOAT_S8_UINT:
		return 8u;
	case GHCI_FMT_R32G32B32A32_UINT:
	case GHCI_FMT_R32G32B32A32_SINT:
	case GHCI_FMT_R32G32B32A32_SFLOAT:
		return 16u;
	default:
		return 4u;
	}
}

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
	uint64_t row_bytes;

	/* Rejects null device/output pointers or zero-byte resources. */
	if (dev == NULL || out_res == NULL || size_bytes == 0)
		return -1;

	row_bytes = (uint64_t)width * (uint64_t)ghci_fmt_bytes_per_pixel(format);
	if (row_bytes > (uint64_t)UINT32_MAX - 63ULL)
		return -1;

	/* Allocates the resource tracking descriptor. */
	r = (GhciD3d12Resource *)calloc(1, sizeof(*r));
	if (r == NULL)
		return -1;

	/* Records resource dimensions and 64-byte-aligned scanout stride (W-34). */
	r->size_bytes = size_bytes;
	r->format = format;
	r->width = width;
	r->height = height;
	r->stride_bytes = (uint32_t)((row_bytes + 63ULL) & ~63ULL);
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
