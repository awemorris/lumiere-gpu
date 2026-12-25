/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 command list to GHCI packet encoder.
 */

#include "ghci_d3d12_device.h"

#include <stdlib.h>

/*
 * Creates a D3D12 command list backed by a GHCI packet writer buffer.
 */
int
ghci_d3d12_cmdlist_create(
	GhciD3d12Device *dev,
	uint32_t capacity_dwords,
	GhciD3d12CmdList **out_cl)
{
	GhciD3d12CmdList *cl;

	/* Rejects invalid device handles or undersized command buffers. */
	if (dev == NULL || out_cl == NULL || capacity_dwords < 16u)
		return -1;

	/* Allocates the command list tracking struct. */
	cl = (GhciD3d12CmdList *)calloc(1, sizeof(*cl));
	if (cl == NULL)
		return -1;

	/* Allocates the backing dword command buffer. */
	cl->storage = (uint32_t *)calloc(capacity_dwords, sizeof(uint32_t));
	if (cl->storage == NULL) {
		free(cl);
		return -1;
	}

	/* Initializes the packet writer over the backing storage. */
	cl->device = dev;
	cl->capacity_dwords = capacity_dwords;
	ghci_pkt_writer_init(&cl->writer, cl->storage, capacity_dwords);
	*out_cl = cl;

	/* Succeeded: command list ready for recording. */
	return 0;
}

/*
 * Frees a D3D12 command list and its backing dword storage.
 */
void
ghci_d3d12_cmdlist_destroy(
	GhciD3d12CmdList *cl)
{
	/* Ignores a null command list pointer. */
	if (cl == NULL)
		return;

	free(cl->storage);
	free(cl);
}

/*
 * Encodes a non-indexed instanced draw into the command list as CMD_DRAW.
 */
int
ghci_d3d12_cmdlist_draw_instanced(
	GhciD3d12CmdList *cl,
	uint32_t vtx_count,
	uint32_t inst_count,
	uint32_t start_vtx,
	uint32_t start_inst)
{
	GhciCmdDraw *p;

	/* Rejects null or already-closed command lists. */
	if (cl == NULL || cl->closed)
		return -1;

	/* Reserves a CMD_DRAW packet in the command buffer. */
	p = (GhciCmdDraw *)ghci_pkt_alloc(&cl->writer, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the draw geometry parameters. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW, sizeof(*p) / 4u, 0);
	p->vertex_count = vtx_count;
	p->instance_count = inst_count;
	p->first_vertex = start_vtx;
	p->first_instance = start_inst;

	/* Succeeded: draw packet recorded. */
	return 0;
}

/*
 * Encodes a compute thread-group dispatch into the command list as CMD_DISPATCH.
 */
int
ghci_d3d12_cmdlist_dispatch(
	GhciD3d12CmdList *cl,
	uint32_t x,
	uint32_t y,
	uint32_t z)
{
	GhciCmdDispatch *p;

	/* Rejects null or already-closed command lists. */
	if (cl == NULL || cl->closed)
		return -1;

	/* Reserves a CMD_DISPATCH packet in the command buffer. */
	p = (GhciCmdDispatch *)ghci_pkt_alloc(&cl->writer, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the 3D workgroup dispatch dimensions. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH, sizeof(*p) / 4u, 0);
	p->group_count_x = x;
	p->group_count_y = y;
	p->group_count_z = z;

	/* Succeeded: dispatch packet recorded. */
	return 0;
}

/*
 * Encodes a base-offset compute dispatch as GHCI 1.1 CMD_DISPATCH_BASE (0x2F),
 * falling back to CMD_DISPATCH (0x30) on GHCI 1.0 when base == (0,0,0) (W-34).
 */
int
ghci_d3d12_cmdlist_dispatch_base(
	GhciD3d12CmdList *cl,
	uint32_t bx,
	uint32_t by,
	uint32_t bz,
	uint32_t cx,
	uint32_t cy,
	uint32_t cz)
{
	uint8_t is_v11;

	if (cl == NULL || cl->closed || cl->device == NULL || cl->device->adapter == NULL)
		return -1;

	/* W-34 (§7.3): validate base + count <= 65535 per axis without overflow. */
	if (bx > 65535u || cx > 65535u - bx ||
	    by > 65535u || cy > 65535u - by ||
	    bz > 65535u || cz > 65535u - bz)
		return -1;

	is_v11 = cl->device->adapter->info.has_v11;
	if (!is_v11) {
		if (bx != 0u || by != 0u || bz != 0u)
			return -1;
		return ghci_d3d12_cmdlist_dispatch(cl, cx, cy, cz);
	}

	return ghci_pkt_emit_dispatch_base(&cl->writer, bx, by, bz, cx, cy, cz);
}

/*
 * Encodes a Synchronization2 barrier as native CMD_BARRIER2 (0x38) when
 * CAP_SYNC2 is available, or lowers to CMD_BARRIER (0x31) per §7.3 (W-34).
 */
int
ghci_d3d12_cmdlist_barrier2(
	GhciD3d12CmdList *cl,
	uint64_t src_stage,
	uint64_t dst_stage,
	uint64_t src_access,
	uint64_t dst_access,
	uint32_t cache_flags)
{
	const GhciUmdAdapterInfo *info;

	if (cl == NULL || cl->closed || cl->device == NULL || cl->device->adapter == NULL)
		return -1;

	info = &cl->device->adapter->info;
	if (info->has_v11 && (info->ext_cap_feature2 & GHCI_CAP2_SYNC2) != 0) {
		/* W-34: Do not force AUTO_CACHE_OPS; honor caller's cache_flags directly. */
		return ghci_pkt_emit_barrier2(&cl->writer,
					      src_stage,
					      dst_stage,
					      src_access,
					      dst_access,
					      cache_flags);
	}

	/* Lower 64-bit Sync2 masks onto CMD_BARRIER (0x31) per spec §7.3 l.1425/1538 (W-34, N-5). */
	{
		uint32_t s31 = 0, d31 = 0;
		/* N-5: Translate BARRIER2 bit 8 (INVAL_L2 = 0x100) -> CMD_BARRIER bit 7 (0x80)
		 * and strip BARRIER2 bit 7 (AUTO_CACHE_OPS = 0x80, reserved/different in 0x31). */
		uint32_t f31 = cache_flags & 0x7Fu;
		uint32_t pre_rast = GHCI_STAGE_VS | GHCI_STAGE_TCS |
				    GHCI_STAGE_TES | GHCI_STAGE_GS | GHCI_STAGE_MS;
		uint64_t any_gpu_w = GHCI_ACCESS2_SHADER_STORAGE_WRITE |
				     GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE |
				     GHCI_ACCESS2_DEPTH_STENCIL_WRITE |
				     GHCI_ACCESS2_TRANSFER_WRITE |
				     GHCI_ACCESS2_MEMORY_WRITE;
		uint64_t any_w = any_gpu_w | GHCI_ACCESS2_HOST_WRITE;

		if (info->has_v11 && (cache_flags & GHCI_BARRIER2_FLAG_INVAL_L2) != 0)
			f31 |= GHCI_BARRIER_FLAG_INVAL_L2;

		if (src_stage & (GHCI_STAGE2_VF | GHCI_STAGE2_INDEX_INPUT | GHCI_STAGE2_VERTEX_ATTR_INPUT | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			s31 |= GHCI_STAGE_VF;
		if (src_stage & (GHCI_STAGE2_VS | GHCI_STAGE2_PRE_RASTER_SHADERS | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			s31 |= pre_rast;
		if (src_stage & GHCI_STAGE2_TCS)
			s31 |= GHCI_STAGE_TCS;
		if (src_stage & GHCI_STAGE2_TES)
			s31 |= GHCI_STAGE_TES;
		if (src_stage & GHCI_STAGE2_GS)
			s31 |= GHCI_STAGE_GS;
		if (src_stage & GHCI_STAGE2_MS)
			s31 |= GHCI_STAGE_MS;
		if (src_stage & (GHCI_STAGE2_FS | GHCI_STAGE2_EARLY_Z | GHCI_STAGE2_LATE_Z | GHCI_STAGE2_CLEAR | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			s31 |= GHCI_STAGE_FS;
		if (src_stage & (GHCI_STAGE2_ROP | GHCI_STAGE2_EARLY_Z | GHCI_STAGE2_LATE_Z | GHCI_STAGE2_CLEAR | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			s31 |= GHCI_STAGE_ROP;
		if (src_stage & (GHCI_STAGE2_CS | GHCI_STAGE2_ALL_COMMANDS))
			s31 |= GHCI_STAGE_CS;
		if (src_stage & (GHCI_STAGE2_BLT | GHCI_STAGE2_COPY | GHCI_STAGE2_BLIT | GHCI_STAGE2_RESOLVE | GHCI_STAGE2_CLEAR | GHCI_STAGE2_ALL_COMMANDS))
			s31 |= GHCI_STAGE_BLT;

		if (dst_stage & (GHCI_STAGE2_VF | GHCI_STAGE2_INDEX_INPUT | GHCI_STAGE2_VERTEX_ATTR_INPUT | GHCI_STAGE2_DRAW_INDIRECT | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			d31 |= GHCI_STAGE_VF;
		if (dst_stage & (GHCI_STAGE2_VS | GHCI_STAGE2_PRE_RASTER_SHADERS | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			d31 |= pre_rast;
		if (dst_stage & GHCI_STAGE2_TCS)
			d31 |= GHCI_STAGE_TCS;
		if (dst_stage & GHCI_STAGE2_TES)
			d31 |= GHCI_STAGE_TES;
		if (dst_stage & GHCI_STAGE2_GS)
			d31 |= GHCI_STAGE_GS;
		if (dst_stage & GHCI_STAGE2_MS)
			d31 |= GHCI_STAGE_MS;
		if (dst_stage & (GHCI_STAGE2_FS | GHCI_STAGE2_EARLY_Z | GHCI_STAGE2_LATE_Z | GHCI_STAGE2_CLEAR | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			d31 |= GHCI_STAGE_FS;
		if (dst_stage & (GHCI_STAGE2_ROP | GHCI_STAGE2_EARLY_Z | GHCI_STAGE2_LATE_Z | GHCI_STAGE2_CLEAR | GHCI_STAGE2_ALL_GRAPHICS | GHCI_STAGE2_ALL_COMMANDS))
			d31 |= GHCI_STAGE_ROP;
		if (dst_stage & (GHCI_STAGE2_CS | GHCI_STAGE2_ALL_COMMANDS))
			d31 |= GHCI_STAGE_CS;
		if (dst_stage & (GHCI_STAGE2_BLT | GHCI_STAGE2_COPY | GHCI_STAGE2_BLIT | GHCI_STAGE2_RESOLVE | GHCI_STAGE2_CLEAR | GHCI_STAGE2_ALL_COMMANDS))
			d31 |= GHCI_STAGE_BLT;

		if (src_access & (GHCI_ACCESS2_SHADER_STORAGE_WRITE | GHCI_ACCESS2_MEMORY_WRITE))
			f31 |= GHCI_BARRIER_FLAG_FLUSH_L1_DATA;
		if ((src_access & any_gpu_w) != 0 &&
		    ((dst_access & GHCI_ACCESS2_HOST_READ) != 0 || (dst_stage & GHCI_STAGE2_HOST) != 0))
			f31 |= GHCI_BARRIER_FLAG_FLUSH_L2;
		if ((src_access & any_w) != 0 &&
		    (dst_access & (GHCI_ACCESS2_INDIRECT_COMMAND_READ | GHCI_ACCESS2_INDEX_READ |
				   GHCI_ACCESS2_VERTEX_ATTRIBUTE_READ | GHCI_ACCESS2_UNIFORM_READ |
				   GHCI_ACCESS2_SHADER_STORAGE_READ | GHCI_ACCESS2_TRANSFER_READ |
				   GHCI_ACCESS2_MEMORY_READ)) != 0)
			f31 |= GHCI_BARRIER_FLAG_INVAL_L1_DATA;
		if ((src_access & any_w) != 0 &&
		    (dst_access & (GHCI_ACCESS2_SHADER_SAMPLED_READ | GHCI_ACCESS2_INPUT_ATTACHMENT_READ |
				   GHCI_ACCESS2_MEMORY_READ)) != 0)
			f31 |= GHCI_BARRIER_FLAG_INVAL_TEX;
		if ((src_access & any_w) != 0 && (dst_access & GHCI_ACCESS2_DESCRIPTOR_READ) != 0)
			f31 |= GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR;
		if (info->has_v11 && (src_access & GHCI_ACCESS2_HOST_WRITE) != 0)
			f31 |= GHCI_BARRIER_FLAG_INVAL_L2;

		return ghci_pkt_emit_barrier(&cl->writer, s31, d31, f31);
	}
}

/*
 * Encodes CMD_SET_DYNAMIC_STATE (0x26), validating state IDs and gating
 * GHCI 1.1 EDS1/EDS2 and CAP_SAMPLER_YCBCR (W-34).
 */
int
ghci_d3d12_cmdlist_set_dynamic_state(
	GhciD3d12CmdList *cl,
	uint32_t state_id,
	uint32_t dw2,
	uint32_t dw3,
	uint32_t dw4,
	uint32_t dw5)
{
	const GhciUmdAdapterInfo *info;

	if (cl == NULL || cl->closed || cl->device == NULL || cl->device->adapter == NULL)
		return -1;

	info = &cl->device->adapter->info;
	switch (state_id) {
	case GHCI_DYNAMIC_STATE_DEPTH_BIAS:
	case GHCI_DYNAMIC_STATE_BLEND_CONSTANTS:
	case GHCI_DYNAMIC_STATE_STENCIL_PARAMS:
	case GHCI_DYNAMIC_STATE_LINE_WIDTH:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_0:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_1:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_2:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_3:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_4:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_5:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_6:
	case GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_7:
	case GHCI_DYNAMIC_STATE_BORDER_COLOR_TABLE:
		break;
	case GHCI_DYNAMIC_STATE_DEPTH_BOUNDS:
	case GHCI_DYNAMIC_STATE_RASTER_EXT:
	case GHCI_DYNAMIC_STATE_PRIMITIVE_EXT:
	case GHCI_DYNAMIC_STATE_DEPTH_EXT:
	case GHCI_DYNAMIC_STATE_STENCIL_EXT:
	case GHCI_DYNAMIC_STATE_VERTEX_STRIDE:
	case GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT:
		if (!info->has_v11)
			return -1;
		break;
	case GHCI_DYNAMIC_STATE_YCBCR_TABLE:
		if (!info->has_v11 || (info->ext_cap_feature2 & GHCI_CAP2_SAMPLER_YCBCR) == 0)
			return -1;
		break;
	default:
		return -1;
	}

	return ghci_pkt_emit_set_dynamic_state(&cl->writer, state_id, dw2, dw3, dw4, dw5);
}

/*
 * Closes a D3D12 command list so no further packets may be recorded.
 */
int
ghci_d3d12_cmdlist_close(
	GhciD3d12CmdList *cl)
{
	/* Rejects null or already-closed command lists. */
	if (cl == NULL || cl->closed)
		return -1;

	cl->closed = 1;

	/* Succeeded: command list closed. */
	return 0;
}
