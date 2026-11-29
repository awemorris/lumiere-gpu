/*
 * Lumiere GPU — D3D12 UMD Device, Command List, PSO & Resource Declarations
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_D3D12_DEVICE_H
#define GHCI_D3D12_DEVICE_H

#include "ghci_d3d_adapter.h"
#include "ghci_pkt_emit.h"
#include "gsi1-compile.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct GhciD3d12Device {
	GhciD3dAdapter *adapter;
	uint32_t        feature_level; /* D3D_FEATURE_LEVEL_11_0 = 0xB000 */
} GhciD3d12Device;

typedef struct GhciD3d12Resource {
	uint64_t gpu_va;
	uint64_t size_bytes;
	uint32_t format;
	uint32_t width;
	uint32_t height;
	uint32_t stride_bytes;
	uint32_t flags;
} GhciD3d12Resource;

typedef struct GhciD3d12CmdList {
	GhciD3d12Device *device;
	GhciPktWriter    writer;
	uint32_t        *storage;
	uint32_t         capacity_dwords;
	uint8_t          closed;
} GhciD3d12CmdList;

typedef struct GhciD3d12PipelineState {
	struct ghci_gsi1_program *vs;
	struct ghci_gsi1_program *fs;
	struct ghci_gsi1_program *cs;
	GhciPipelineState         hw_pso;
} GhciD3d12PipelineState;

int  ghci_d3d12_device_create(GhciD3dAdapter *adapter, GhciD3d12Device **out_dev);
void ghci_d3d12_device_destroy(GhciD3d12Device *dev);

int  ghci_d3d12_resource_create(GhciD3d12Device *dev, uint64_t size_bytes,
				uint32_t format, uint32_t width, uint32_t height,
				GhciD3d12Resource **out_res);
void ghci_d3d12_resource_destroy(GhciD3d12Resource *res);

int  ghci_d3d12_cmdlist_create(GhciD3d12Device *dev, uint32_t capacity_dwords,
			       GhciD3d12CmdList **out_cl);
void ghci_d3d12_cmdlist_destroy(GhciD3d12CmdList *cl);
int  ghci_d3d12_cmdlist_draw_instanced(GhciD3d12CmdList *cl, uint32_t vtx_count,
				       uint32_t inst_count, uint32_t start_vtx,
				       uint32_t start_inst);
int  ghci_d3d12_cmdlist_dispatch(GhciD3d12CmdList *cl, uint32_t x, uint32_t y, uint32_t z);
int  ghci_d3d12_cmdlist_close(GhciD3d12CmdList *cl);

int  ghci_d3d12_pso_create_graphics(GhciD3d12Device *dev,
				    const void *vs_bytecode, size_t vs_bytes,
				    const void *ps_bytecode, size_t ps_bytes,
				    GhciD3d12PipelineState **out_pso);
void ghci_d3d12_pso_destroy(GhciD3d12PipelineState *pso);

#ifdef __cplusplus
}
#endif

#endif /* GHCI_D3D12_DEVICE_H */
