/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 UMD adapter and OpenAdapter12 entrypoint for Path B.
 */

#include "ghci_d3d_adapter.h"
#include "ghci_d3d12_device.h"

#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define GHCI_UMD_EXPORT			__declspec(dllexport)
#else
#define GHCI_UMD_EXPORT
#endif

/*
 * Opens a D3D12 user-mode adapter instance from KMD capability data.
 */
int
ghci_d3d12_open_adapter(
	const GhciUmdAdapterInfo *info,
	GhciD3dAdapter **out_adapter)
{
	GhciD3dAdapter *a;

	/* Rejects missing arguments or mismatched KMD/UMD interface magic. */
	if (info == NULL || out_adapter == NULL || info->magic != GHCI_UMD_IFACE_MAGIC)
		return -1;

	/* Allocates the user-mode adapter handle. */
	a = (GhciD3dAdapter *)calloc(1, sizeof(*a));
	if (a == NULL)
		return -1;

	a->info = *info;
	*out_adapter = a;

	/* Succeeded: D3D12 adapter opened. */
	return 0;
}

/*
 * Closes and frees a D3D12 user-mode adapter instance.
 */
void
ghci_d3d12_close_adapter(
	GhciD3dAdapter *adapter)
{
	free(adapter);
}

/*
 * Creates a logical D3D12 user-mode device on the open adapter.
 */
int
ghci_d3d12_device_create(
	GhciD3dAdapter *adapter,
	GhciD3d12Device **out_dev)
{
	GhciD3d12Device *d;

	/* Rejects null adapter or output device pointers. */
	if (adapter == NULL || out_dev == NULL)
		return -1;

	/* Allocates the logical device and sets D3D_FEATURE_LEVEL_11_0. */
	d = (GhciD3d12Device *)calloc(1, sizeof(*d));
	if (d == NULL)
		return -1;

	d->adapter = adapter;
	d->feature_level = (adapter->info.has_v11 &&
			    (adapter->info.ext_cap_feature2 & GHCI_CAP2_VK13_PROFILE) != 0)
				   ? 0xC000u
				   : 0xB000u;
	*out_dev = d;

	/* Succeeded: logical D3D12 device created. */
	return 0;
}

/*
 * Destroys a logical D3D12 user-mode device.
 */
void
ghci_d3d12_device_destroy(
	GhciD3d12Device *dev)
{
	free(dev);
}

/*
 * Exports the Windows D3D12 UMD DDI OpenAdapter12 entrypoint.
 */
GHCI_UMD_EXPORT long
OpenAdapter12(
	void *pOpenData)
{
	/* Rejects a null D3D12DDIARG_OPENADAPTER descriptor (E_INVALIDARG, W-34). */
	if (pOpenData == NULL)
		return (long)0x80070057UL;

	/* Succeeded: returns S_OK. */
	return 0;
}
