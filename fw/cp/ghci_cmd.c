/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_cmd.c: GHCI 1.0 Structured Command Parser and Immutable PSO Dispatcher.
 */

#include "fw.h"
#include "hw.h"
#include "ghci_cmd.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"

static uint32_t bound_index_base = 0u;
static uint32_t bound_index_format = 0u;

/*
 * CMD_BIND_PIPELINE (0x20): [u64 pso_gpu_va]
 * Fetches in-memory immutable GhciPipelineState and dispatches to hardware.
 */
void
fw_cmd_bind_pipeline_pso(
	struct fw_command *command)
{
	GhciPipelineState pso;
	uint64_t pso_gpu_va;
	int error;

	pso_gpu_va = fw_reader_u64(command->reader);
	if (command->reader->error)
		return;

	if (pso_gpu_va == 0u || (pso_gpu_va >> 32) != 0u || (pso_gpu_va & 0x3Fu) != 0u) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}

	/* DMA fetch 128-byte GhciPipelineState from shared memory */
	error = fw_copy_in((uint32_t)pso_gpu_va, &pso, sizeof(GhciPipelineState));
	if (error != 0) {
		command->status = FW_VK_ERROR_DEVICE_LOST;
		return;
	}

	/* Validate stage combinations & LDS size before emitting any state */
	{
		int has_gfx = (pso.vs_code_va != 0u) || (pso.fs_code_va != 0u);
		int has_cs = (pso.cs_code_va != 0u);
		uint32_t lds = pso.compute_lds_and_flags & 0xFFFFu;
		if ((!has_gfx && !has_cs) || (has_gfx && has_cs) ||
		    (pso.fs_code_va != 0u && pso.vs_code_va == 0u) ||
		    (has_cs && lds != 0u && ((lds & (lds - 1u)) != 0u || lds > 16384u))) {
			command->status = FW_VK_ERROR_UNKNOWN;
			return;
		}
	}

	fw_emit_begin(NULL, command->tag);

	/* Dispatch shader programs & resource limits */
	if (pso.vs_code_va != 0u) {
		fw_emit_set(GHCI_S_VS_BASE, (uint32_t)pso.vs_code_va);
		fw_emit_set(GHCI_S_VS_WORDS, pso.shader_resource_limits);
		fw_emit_set(GHCI_S_VARYING_COUNT, (pso.shader_resource_limits >> 24) & 0x1Fu);
	}
	if (pso.fs_code_va != 0u)
		fw_emit_set(GHCI_S_FS_BASE, (uint32_t)pso.fs_code_va);
	if (pso.cs_code_va != 0u)
		fw_emit_set(GHCI_S_CS_BASE, (uint32_t)pso.cs_code_va);

	/* Dispatch graphics pipeline state only when graphics stages are present */
	if (pso.vs_code_va != 0u || pso.fs_code_va != 0u) {
		/* Dispatch rasterizer & cull state (raster_state[2]: 0=CCW, 1=CW -> GHCI_S_CULL[2]: 1=CCW) */
		fw_emit_set(GHCI_S_CULL, (pso.raster_state & 3u) | ((((pso.raster_state >> 2) & 1u) ^ 1u) << 2));
		fw_emit_set(GHCI_S_RAST_MODE, (pso.flags & 7u) | (((pso.raster_state >> 3) & 3u) << 4));
		fw_emit_set(GHCI_S_LINE_WIDTH, (pso.raster_state >> 6) & 0xFFu);

		/* Dispatch depth & stencil state */
		{
			uint32_t ds = pso.depth_stencil_state;
			fw_emit_set(GHCI_S_DEPTH, (ds & 3u) | (((ds >> 2) & 7u) << 2) | (((ds >> 5) & 1u) << 5));
			fw_emit_set(GHCI_S_STENCIL_OPS,
				((ds >> 6) & 7u) | (((ds >> 9) & 7u) << 3) | (((ds >> 12) & 7u) << 6) |
				(((ds >> 18) & 7u) << 16) | (((ds >> 21) & 7u) << 19) | (((ds >> 24) & 7u) << 22));
		}
		fw_emit_set(GHCI_S_DEPTH_CLAMP, (pso.flags >> 4) & 1u);

		/* Dispatch blend state (pack 5-bit PSO blend factors into 4-bit GHCI_S_BLEND fields) */
		{
			uint32_t bs = pso.blend_state;
			uint32_t s_blend = (bs & 1u) |
				(((bs >> 1) & 0xFu) << 1) |
				(((bs >> 6) & 0xFu) << 5) |
				(((bs >> 11) & 0x7u) << 9) |
				(((bs >> 14) & 0xFu) << 12) |
				(((bs >> 19) & 0xFu) << 16) |
				(((bs >> 24) & 0x7u) << 20);
			fw_emit_set(GHCI_S_BLEND, (bs & 1u) ? s_blend : 0u);
		}
		fw_emit_set(GHCI_S_WRITE_MASK, (pso.blend_state >> 27) & 0x0Fu);
		fw_emit_set(GHCI_S_LOGIC_OP, ((pso.flags >> 5) & 1u) | (((pso.flags >> 6) & 0xFu) << 1));

		/* Dispatch topology & vertex input */
		fw_emit_set(GHCI_S_TOPOLOGY, pso.flags & 7u);
		fw_emit_set(GHCI_S_PRIM_RESTART, (pso.flags >> 3) & 1u);

		/* Scan vertex attributes and autonomously configure ATTR_DST (§12.10.3) */
		{
			uint32_t i, base_i = 0;
			for (i = 0; i < 16; i++) {
				uint32_t raw_attr = pso.attributes[i];
				uint32_t fmt_id = raw_attr & 0xFFu;
				if (fmt_id != 0) {
					const struct fw_format *fmt = fw_format_find(fmt_id);
					uint32_t comps = (fmt != NULL && fmt->components >= 1 && fmt->components <= 4) ? fmt->components : 4;
					uint32_t attr_dst = (base_i & 0x3Fu) | (((comps - 1u) & 3u) << 6) | (fmt_id << 24);
					fw_emit_set(GHCI_S_ATTR_DST + i, attr_dst);
					base_i += comps;
				} else {
					fw_emit_set(GHCI_S_ATTR_DST + i, 0);
				}
			}
		}
	}

	/* Compute stage configuration */
	if (pso.cs_code_va != 0u) {
		uint32_t lx = pso.compute_local_size & 0x3FFu;
		uint32_t ly = (pso.compute_local_size >> 10) & 0x3FFu;
		uint32_t lz = (pso.compute_local_size >> 20) & 0x3FFu;
		uint32_t lds = pso.compute_lds_and_flags & 0xFFFFu;
		fw_emit_set(GHCI_S_WG_SIZE, lx * ly * lz);
		fw_emit_set(GHCI_S_LDS_BYTES, lds);
	}

	if ((pso.flags & GHCI_PSO_FLAG_HAS_EXT_STAGES) != 0u) {
		GhciPipelineStateExt pso_ext;
		if (fw_copy_in((uint32_t)pso_gpu_va, &pso_ext, sizeof(GhciPipelineStateExt)) != 0) {
			command->status = FW_VK_ERROR_DEVICE_LOST;
			(void)fw_emit_end();
			return;
		}
		(void)pso_ext.tcs_code_va;
		(void)pso_ext.tes_code_va;
		(void)pso_ext.gs_code_va;
	}

	(void)fw_emit_end();
}

/*
 * CMD_BIND_INDEX_BUFFER (0x22): [u64 buffer_gpu_va, u32 index_type_and_flags]
 */
void
fw_cmd_bind_index_buffer_packet(
	struct fw_command *command)
{
	uint64_t index_va = fw_reader_u64(command->reader);
	uint32_t itype = fw_reader_u32(command->reader);
	uint32_t fmt, align_mask;
	if (command->reader->error)
		return;
	align_mask = ((itype & 3u) == 0u) ? 1u : 3u;
	if ((itype & ~3u) != 0u || (itype & 3u) > 1u || (index_va >> 32) != 0u || (index_va & align_mask) != 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}
	fmt = ((itype & 3u) == 0u) ? 1u : 2u; /* 1=u16, 2=u32 */
	bound_index_base = (uint32_t)index_va;
	bound_index_format = fmt;

	fw_emit_begin(NULL, command->tag);
	fw_emit_set(GHCI_S_INDEX_BASE, bound_index_base);
	fw_emit_set(GHCI_S_INDEX_FORMAT, bound_index_format);
	(void)fw_emit_end();
}

/*
 * CMD_SET_VIEWPORT (0x24): Dynamic viewport bounds (X, Y, W, H, MinZ, MaxZ)
 */
void
fw_cmd_set_viewport_packet(
	struct fw_command *command)
{
	uint32_t x = fw_reader_u32(command->reader);
	uint32_t y = fw_reader_u32(command->reader);
	uint32_t w = fw_reader_u32(command->reader);
	uint32_t h = fw_reader_u32(command->reader);
	uint32_t min_z = fw_reader_u32(command->reader);
	uint32_t max_z = fw_reader_u32(command->reader);
	uint32_t half_w, half_h;
	if (command->reader->error)
		return;

	half_w = ((w & 0x7F800000u) > 0x00800000u) ? (w - 0x00800000u) : 0u;
	half_h = ((h & 0x7F800000u) > 0x00800000u) ? (h - 0x00800000u) : 0u;

	fw_emit_begin(NULL, command->tag);
	fw_emit_set(GHCI_S_VIEWPORT + 0u, half_w);
	fw_emit_set(GHCI_S_VIEWPORT + 1u, half_h);
	fw_emit_set(GHCI_S_VIEWPORT + 2u, fw_f32_add(x, half_w));
	fw_emit_set(GHCI_S_VIEWPORT + 3u, fw_f32_add(y, half_h));
	fw_emit_set(GHCI_S_VIEWPORT + 4u, fw_f32_add(max_z, min_z ^ 0x80000000u));
	fw_emit_set(GHCI_S_VIEWPORT + 5u, min_z);
	(void)fw_emit_end();
}

/*
 * CMD_SET_SCISSOR (0x25): Dynamic scissor rectangle
 */
void
fw_cmd_set_scissor_packet(
	struct fw_command *command)
{
	uint32_t x = fw_reader_u32(command->reader);
	uint32_t y = fw_reader_u32(command->reader);
	uint32_t w = fw_reader_u32(command->reader);
	uint32_t h = fw_reader_u32(command->reader);
	if (command->reader->error)
		return;

	fw_emit_begin(NULL, command->tag);
	fw_emit_set(GHCI_S_SCISSOR_MIN, (x & 0xFFFFu) | ((y & 0xFFFFu) << 16));
	fw_emit_set(GHCI_S_SCISSOR_MAX, ((x + w) & 0xFFFFu) | (((y + h) & 0xFFFFu) << 16));
	(void)fw_emit_end();
}

/*
 * CMD_DRAW (0x27): Direct non-indexed primitive draw
 */
void
fw_cmd_draw_packet(
	struct fw_command *command)
{
	uint32_t vertex_count = fw_reader_u32(command->reader);
	uint32_t instance_count = fw_reader_u32(command->reader);
	uint32_t first_vertex = fw_reader_u32(command->reader);
	uint32_t first_instance = fw_reader_u32(command->reader);
	if (command->reader->error)
		return;

	fw_emit_begin(NULL, command->tag);
	fw_emit_set(GHCI_S_INDEX_FORMAT, 0u);
	fw_emit_set(GHCI_S_COUNT, vertex_count);
	fw_emit_set(GHCI_S_INSTANCE_COUNT, instance_count);
	fw_emit_set(GHCI_S_FIRST, first_vertex);
	fw_emit_set(GHCI_S_FIRST_INSTANCE, first_instance);
	fw_emit_op(GHCI_OP_DRAW, 0, NULL, 0);
	(void)fw_emit_end();
}

/*
 * CMD_DRAW_INDEXED (0x28): Indexed primitive draw
 */
void
fw_cmd_draw_indexed_packet(
	struct fw_command *command)
{
	uint32_t index_count = fw_reader_u32(command->reader);
	uint32_t instance_count = fw_reader_u32(command->reader);
	uint32_t first_index = fw_reader_u32(command->reader);
	uint32_t vertex_offset = fw_reader_u32(command->reader);
	uint32_t first_instance = fw_reader_u32(command->reader);
	if (command->reader->error)
		return;

	if (bound_index_format == 0u) {
		command->status = FW_VK_ERROR_UNKNOWN;
		return;
	}

	fw_emit_begin(NULL, command->tag);
	fw_emit_set(GHCI_S_INDEX_BASE, bound_index_base);
	fw_emit_set(GHCI_S_INDEX_FORMAT, bound_index_format);
	fw_emit_set(GHCI_S_COUNT, index_count);
	fw_emit_set(GHCI_S_INSTANCE_COUNT, instance_count);
	fw_emit_set(GHCI_S_FIRST, first_index);
	fw_emit_set(GHCI_S_VERTEX_OFFSET, vertex_offset);
	fw_emit_set(GHCI_S_FIRST_INSTANCE, first_instance);
	fw_emit_op(GHCI_OP_DRAW, 0, NULL, 0);
	(void)fw_emit_end();
}

/*
 * CMD_DISPATCH (0x30): Compute shader workgroup dispatch
 */
void
fw_cmd_dispatch_packet(
	struct fw_command *command)
{
	uint32_t groups[3];
	groups[0] = fw_reader_u32(command->reader);
	groups[1] = fw_reader_u32(command->reader);
	groups[2] = fw_reader_u32(command->reader);
	if (command->reader->error)
		return;

	fw_emit_begin(NULL, command->tag);
	fw_emit_set(GHCI_S_GRID_X, groups[0]);
	fw_emit_set(GHCI_S_GRID_Y, groups[1]);
	fw_emit_set(GHCI_S_GRID_Z, groups[2]);
	fw_emit_op(GHCI_OP_DISPATCH, 0, groups, 3);
	(void)fw_emit_end();
}

/*
 * CMD_BARRIER (0x31): Pipeline barrier
 */
void
fw_cmd_barrier_packet(
	struct fw_command *command)
{
	uint32_t src_stage_mask = fw_reader_u32(command->reader);
	uint32_t flags;
	uint32_t wait_mask = 0u;
	uint32_t inv_mask = 0u;
	(void)fw_reader_u32(command->reader); /* dst_stage_mask */
	flags = fw_reader_u32(command->reader);
	if (command->reader->error)
		return;

	if (flags & GHCI_BARRIER_FLAG_WAIT_IDLE) {
		wait_mask = 0u;
	} else {
		if (src_stage_mask & GHCI_STAGE_BLT) wait_mask |= 0x02u;
		if (src_stage_mask & GHCI_STAGE_VF) wait_mask |= 0x04u;
		if (src_stage_mask & (GHCI_STAGE_FS | GHCI_STAGE_MS)) wait_mask |= 0x08u;
		if (src_stage_mask & GHCI_STAGE_ROP) wait_mask |= 0x10u;
		if (src_stage_mask & (GHCI_STAGE_VS | GHCI_STAGE_FS | GHCI_STAGE_CS |
		    GHCI_STAGE_TCS | GHCI_STAGE_TES | GHCI_STAGE_GS | GHCI_STAGE_MS))
			wait_mask |= 0x40u;
		if (src_stage_mask != 0u) wait_mask |= 0x01u;
	}
	if (flags & GHCI_BARRIER_FLAG_INVAL_ICACHE) inv_mask |= 0x08u;
	if (flags & GHCI_BARRIER_FLAG_INVAL_TEX) inv_mask |= 0x02u;
	if (flags & (GHCI_BARRIER_FLAG_FLUSH_L1_DATA | GHCI_BARRIER_FLAG_INVAL_L1_DATA)) inv_mask |= 0x01u;

	fw_emit_begin(NULL, command->tag);
	if ((flags & GHCI_BARRIER_FLAG_WAIT_IDLE) || (src_stage_mask != 0u))
		fw_emit_op(GHCI_OP_WAIT_IDLE, wait_mask, NULL, 0);
	if (inv_mask != 0u)
		fw_emit_op(GHCI_OP_INVALIDATE, inv_mask, NULL, 0);
	(void)fw_emit_end();
}

/*
 * CMD_EXECUTE_COMMANDS (0x32): UMA Zero-Copy Secondary Command Stream Fetch
 */
void
fw_cmd_execute_commands_packet(
	struct fw_command *command)
{
	static uint32_t sec_depth = 0;
	uint64_t secondary_va;
	uint32_t command_dwords;
	struct fw_reader sec_reader;
	struct fw_command sub_cmd;
	uint32_t hdr;
	uint32_t opcode;
	uint32_t dw_count;

	secondary_va = fw_reader_u64(command->reader);
	command_dwords = fw_reader_u32(command->reader);
	if (command->reader->error)
		return;
	if (command_dwords == 0u)
		return;
	if (sec_depth != 0u || (secondary_va >> 32) != 0u || (secondary_va & 0x3Fu) != 0 ||
	    command_dwords > 0x0FFFFFFFu) {
		command->status = FW_VK_ERROR_UNKNOWN;
		command->stop = 1;
		return;
	}

	sec_depth++;
	fw_reader_init(&sec_reader, (uint32_t)secondary_va, command_dwords * 4u);
	while (!sec_reader.error && (sec_reader.end > sec_reader.addr)) {
		uint32_t next_addr;

		hdr = fw_reader_u32(&sec_reader);
		opcode = GHCI_HEADER_OPCODE(hdr);
		dw_count = GHCI_HEADER_DWORDS(hdr);
		if (dw_count < 1u || opcode == GHCI_CMD_EXECUTE_COMMANDS ||
		    (dw_count - 1u) > ((sec_reader.end - sec_reader.addr) / 4u)) {
			command->status = FW_VK_ERROR_UNKNOWN;
			command->stop = 1;
			break;
		}
		next_addr = sec_reader.addr + (dw_count - 1u) * 4u;

		if (opcode != GHCI_CMD_NOP) {
			sub_cmd.number = opcode;
			sub_cmd.tag = command->tag;
			sub_cmd.reader = &sec_reader;
			sub_cmd.in_frame = 1;
			sub_cmd.reply = 0;
			sub_cmd.stop = 0;
			sub_cmd.status = FW_VK_SUCCESS;
			fw_command_decode(&sub_cmd);
			if (sub_cmd.status != FW_VK_SUCCESS || sub_cmd.stop) {
				command->status = sub_cmd.status;
				command->stop = 1;
				break;
			}
		}
		sec_reader.addr = next_addr;
	}
	sec_depth--;
}
