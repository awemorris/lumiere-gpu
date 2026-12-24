/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 UMD device, command list, PSO, and resource declarations.
 */

#ifndef GHCI_D3D12_DEVICE_H
#define GHCI_D3D12_DEVICE_H

#include "ghci_d3d_adapter.h"
#include "ghci_pkt_emit.h"
#include "gsi1-compile.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * Logical D3D12 user-mode device bound to an open adapter.
 */
typedef struct GhciD3d12Device {
	GhciD3dAdapter *adapter;
	uint32_t feature_level;		/* D3D_FEATURE_LEVEL_11_0 = 0xB000 */
} GhciD3d12Device;

/*
 * D3D12 buffer or texture resource descriptor tracked by the UMD.
 */
typedef struct GhciD3d12Resource {
	uint64_t gpu_va;
	uint64_t size_bytes;
	uint32_t format;
	uint32_t width;
	uint32_t height;
	uint32_t stride_bytes;
	uint32_t flags;
} GhciD3d12Resource;

/*
 * D3D12 graphics or compute command list backed by a GHCI packet writer.
 */
typedef struct GhciD3d12CmdList {
	GhciD3d12Device *device;
	GhciPktWriter writer;
	uint32_t *storage;
	uint32_t capacity_dwords;
	uint8_t closed;
} GhciD3d12CmdList;

/*
 * Compiled D3D12 pipeline state holding GSI1 shader programs and HW state.
 */
typedef struct GhciD3d12PipelineState {
	struct ghci_gsi1_program *vs;
	struct ghci_gsi1_program *fs;
	struct ghci_gsi1_program *cs;
	GhciPipelineState hw_pso;
} GhciD3d12PipelineState;

int ghci_d3d12_device_create(GhciD3dAdapter *adapter, GhciD3d12Device **out_dev);
void ghci_d3d12_device_destroy(GhciD3d12Device *dev);

int ghci_d3d12_resource_create(GhciD3d12Device *dev, uint64_t size_bytes, uint32_t format, uint32_t width, uint32_t height, GhciD3d12Resource **out_res);
void ghci_d3d12_resource_destroy(GhciD3d12Resource *res);

int ghci_d3d12_cmdlist_create(GhciD3d12Device *dev, uint32_t capacity_dwords, GhciD3d12CmdList **out_cl);
void ghci_d3d12_cmdlist_destroy(GhciD3d12CmdList *cl);
int ghci_d3d12_cmdlist_draw_instanced(GhciD3d12CmdList *cl, uint32_t vtx_count, uint32_t inst_count, uint32_t start_vtx, uint32_t start_inst);
int ghci_d3d12_cmdlist_dispatch(GhciD3d12CmdList *cl, uint32_t x, uint32_t y, uint32_t z);
int ghci_d3d12_cmdlist_dispatch_base(GhciD3d12CmdList *cl, uint32_t bx, uint32_t by, uint32_t bz, uint32_t cx, uint32_t cy, uint32_t cz);
int ghci_d3d12_cmdlist_barrier2(GhciD3d12CmdList *cl, uint64_t src_stage, uint64_t dst_stage, uint64_t src_access, uint64_t dst_access, uint32_t cache_flags);
int ghci_d3d12_cmdlist_set_dynamic_state(GhciD3d12CmdList *cl, uint32_t state_id, uint32_t dw2, uint32_t dw3, uint32_t dw4, uint32_t dw5);
int ghci_d3d12_cmdlist_close(GhciD3d12CmdList *cl);

int ghci_d3d12_pso_create_graphics(GhciD3d12Device *dev, const void *vs_bytecode, size_t vs_bytes, const void *ps_bytecode, size_t ps_bytes, GhciD3d12PipelineState **out_pso);
void ghci_d3d12_pso_destroy(GhciD3d12PipelineState *pso);

#ifdef __cplusplus
}
#endif

#endif /* GHCI_D3D12_DEVICE_H */
