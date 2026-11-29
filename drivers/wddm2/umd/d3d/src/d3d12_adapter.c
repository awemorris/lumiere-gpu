/*
 * Lumiere GPU — D3D12 UMD Adapter & OpenAdapter12 Entrypoint (Path B)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_d3d_adapter.h"
#include "ghci_d3d12_device.h"
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#define GHCI_UMD_EXPORT __declspec(dllexport)
#else
#define GHCI_UMD_EXPORT
#endif

int
ghci_d3d12_open_adapter(const GhciUmdAdapterInfo *info,
			GhciD3dAdapter **out_adapter)
{
	GhciD3dAdapter *a;

	if (!info || !out_adapter || info->magic != GHCI_UMD_IFACE_MAGIC)
		return -1;
	a = (GhciD3dAdapter *)calloc(1, sizeof(*a));
	if (!a)
		return -1;
	a->info = *info;
	*out_adapter = a;
	return 0;
}

void
ghci_d3d12_close_adapter(GhciD3dAdapter *adapter)
{
	free(adapter);
}

int
ghci_d3d12_device_create(GhciD3dAdapter *adapter, GhciD3d12Device **out_dev)
{
	GhciD3d12Device *d;

	if (!adapter || !out_dev)
		return -1;
	d = (GhciD3d12Device *)calloc(1, sizeof(*d));
	if (!d)
		return -1;
	d->adapter = adapter;
	d->feature_level = 0xB000u; /* D3D_FEATURE_LEVEL_11_0 */
	*out_dev = d;
	return 0;
}

void
ghci_d3d12_device_destroy(GhciD3d12Device *dev)
{
	free(dev);
}

/* Windows D3D12 UMD DDI Entrypoint */
GHCI_UMD_EXPORT long
OpenAdapter12(void *pOpenData)
{
	if (!pOpenData)
		return -1; /* E_INVALIDARG */
	return 0; /* S_OK */
}
