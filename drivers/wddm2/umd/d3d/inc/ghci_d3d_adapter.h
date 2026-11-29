/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 UMD adapter interface for Path B.
 */

#ifndef GHCI_D3D_ADAPTER_H
#define GHCI_D3D_ADAPTER_H

#include <stdint.h>

#include "ghci_kmd_umd_iface.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Open D3D12 user-mode adapter instance holding KMD capability data.
 */
typedef struct GhciD3dAdapter {
	GhciUmdAdapterInfo info;
	void *kmd_adapter_handle;
} GhciD3dAdapter;

int ghci_d3d12_open_adapter(const GhciUmdAdapterInfo *info, GhciD3dAdapter **out_adapter);
void ghci_d3d12_close_adapter(GhciD3dAdapter *adapter);

#ifdef __cplusplus
}
#endif

#endif /* GHCI_D3D_ADAPTER_H */
