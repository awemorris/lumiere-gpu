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

/* Computes row byte stride for uncompressed and BC/ETC2/ASTC compressed formats (W-34). */
static uint64_t
ghci_fmt_row_bytes(
	uint32_t fmt,
	uint32_t width)
{
	/* BC1 / BC4 / ETC2-8B (4x4 blocks, 8 bytes/block). */
	switch (fmt) {
	case GHCI_FMT_BC1_RGB_UNORM_BLK:
	case GHCI_FMT_BC1_RGB_SRGB_BLK:
	case GHCI_FMT_BC1_RGBA_UNORM_BLK:
	case GHCI_FMT_BC1_RGBA_SRGB_BLK:
	case GHCI_FMT_BC4_UNORM_BLK:
	case GHCI_FMT_BC4_SNORM_BLK:
	case GHCI_FMT_ETC2_R8G8B8_UNORM_BLK:
	case GHCI_FMT_ETC2_R8G8B8_SRGB_BLK:
	case GHCI_FMT_ETC2_R8G8B8A1_UNORM_BLK:
	case GHCI_FMT_ETC2_R8G8B8A1_SRGB_BLK:
	case GHCI_FMT_EAC_R11_UNORM_BLK:
	case GHCI_FMT_EAC_R11_SNORM_BLK:
		return ((uint64_t)width + 3ULL) / 4ULL * 8ULL;
	/* BC2 / BC3 / BC5 / BC6H / BC7 / ETC2-16B (4x4 blocks, 16 bytes/block). */
	case GHCI_FMT_BC2_UNORM_BLK:
	case GHCI_FMT_BC2_SRGB_BLK:
	case GHCI_FMT_BC3_UNORM_BLK:
	case GHCI_FMT_BC3_SRGB_BLK:
	case GHCI_FMT_BC5_UNORM_BLK:
	case GHCI_FMT_BC5_SNORM_BLK:
	case GHCI_FMT_BC6H_UFLOAT_BLK:
	case GHCI_FMT_BC6H_SFLOAT_BLK:
	case GHCI_FMT_BC7_UNORM_BLK:
	case GHCI_FMT_BC7_SRGB_BLK:
	case GHCI_FMT_ETC2_R8G8B8A8_UNORM_BLK:
	case GHCI_FMT_ETC2_R8G8B8A8_SRGB_BLK:
	case GHCI_FMT_EAC_R11G11_UNORM_BLK:
	case GHCI_FMT_EAC_R11G11_SNORM_BLK:
	case GHCI_FMT_ASTC_4x4_UNORM_BLK:
	case GHCI_FMT_ASTC_4x4_SRGB_BLK:
	case GHCI_FMT_ASTC_4x4_SFLOAT_BLK:
		return ((uint64_t)width + 3ULL) / 4ULL * 16ULL;
	/* ASTC non-4x4 blocks (all 16 bytes/block, ghci-v003.md §8.5.2). */
	case GHCI_FMT_ASTC_5x4_UNORM_BLK:
	case GHCI_FMT_ASTC_5x4_SRGB_BLK:
	case GHCI_FMT_ASTC_5x4_SFLOAT_BLK:
	case GHCI_FMT_ASTC_5x5_UNORM_BLK:
	case GHCI_FMT_ASTC_5x5_SRGB_BLK:
	case GHCI_FMT_ASTC_5x5_SFLOAT_BLK:
		return ((uint64_t)width + 4ULL) / 5ULL * 16ULL;
	case GHCI_FMT_ASTC_6x5_UNORM_BLK:
	case GHCI_FMT_ASTC_6x5_SRGB_BLK:
	case GHCI_FMT_ASTC_6x5_SFLOAT_BLK:
	case GHCI_FMT_ASTC_6x6_UNORM_BLK:
	case GHCI_FMT_ASTC_6x6_SRGB_BLK:
	case GHCI_FMT_ASTC_6x6_SFLOAT_BLK:
		return ((uint64_t)width + 5ULL) / 6ULL * 16ULL;
	case GHCI_FMT_ASTC_8x5_UNORM_BLK:
	case GHCI_FMT_ASTC_8x5_SRGB_BLK:
	case GHCI_FMT_ASTC_8x5_SFLOAT_BLK:
	case GHCI_FMT_ASTC_8x6_UNORM_BLK:
	case GHCI_FMT_ASTC_8x6_SRGB_BLK:
	case GHCI_FMT_ASTC_8x6_SFLOAT_BLK:
	case GHCI_FMT_ASTC_8x8_UNORM_BLK:
	case GHCI_FMT_ASTC_8x8_SRGB_BLK:
	case GHCI_FMT_ASTC_8x8_SFLOAT_BLK:
		return ((uint64_t)width + 7ULL) / 8ULL * 16ULL;
	case GHCI_FMT_ASTC_10x5_UNORM_BLK:
	case GHCI_FMT_ASTC_10x5_SRGB_BLK:
	case GHCI_FMT_ASTC_10x5_SFLOAT_BLK:
	case GHCI_FMT_ASTC_10x6_UNORM_BLK:
	case GHCI_FMT_ASTC_10x6_SRGB_BLK:
	case GHCI_FMT_ASTC_10x6_SFLOAT_BLK:
	case GHCI_FMT_ASTC_10x8_UNORM_BLK:
	case GHCI_FMT_ASTC_10x8_SRGB_BLK:
	case GHCI_FMT_ASTC_10x8_SFLOAT_BLK:
	case GHCI_FMT_ASTC_10x10_UNORM_BLK:
	case GHCI_FMT_ASTC_10x10_SRGB_BLK:
	case GHCI_FMT_ASTC_10x10_SFLOAT_BLK:
		return ((uint64_t)width + 9ULL) / 10ULL * 16ULL;
	case GHCI_FMT_ASTC_12x10_UNORM_BLK:
	case GHCI_FMT_ASTC_12x10_SRGB_BLK:
	case GHCI_FMT_ASTC_12x10_SFLOAT_BLK:
	case GHCI_FMT_ASTC_12x12_UNORM_BLK:
	case GHCI_FMT_ASTC_12x12_SRGB_BLK:
	case GHCI_FMT_ASTC_12x12_SFLOAT_BLK:
		return ((uint64_t)width + 11ULL) / 12ULL * 16ULL;
	default:
		return (uint64_t)width * (uint64_t)ghci_fmt_bytes_per_pixel(fmt);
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

	row_bytes = ghci_fmt_row_bytes(format, width);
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
