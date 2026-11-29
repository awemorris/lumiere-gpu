/*
 * Lumiere GPU — Inline Venus-Wire-Modeled GHCI 1.0 Packet Builders
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_PKT_EMIT_H
#define GHCI_PKT_EMIT_H

#include <stdint.h>
#include <string.h>
#include "ghci_cmd.h"
#include "ghci_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct GhciPktWriter {
	uint32_t *buf;
	uint32_t  capacity_dwords;
	uint32_t  used_dwords;
} GhciPktWriter;

static inline void
ghci_pkt_writer_init(GhciPktWriter *w, uint32_t *buf, uint32_t capacity_dwords)
{
	w->buf = buf;
	w->capacity_dwords = capacity_dwords;
	w->used_dwords = 0;
}

static inline uint32_t *
ghci_pkt_alloc(GhciPktWriter *w, uint32_t dwords)
{
	uint32_t *ptr;

	if (!w || !w->buf || w->used_dwords + dwords > w->capacity_dwords)
		return NULL;
	ptr = &w->buf[w->used_dwords];
	w->used_dwords += dwords;
	return ptr;
}

static inline int
ghci_pkt_emit_nop(GhciPktWriter *w, uint32_t dwords)
{
	uint32_t *p;
	uint32_t i;

	if (dwords == 0)
		return 0;
	p = ghci_pkt_alloc(w, dwords);
	if (!p)
		return -1;
	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, dwords, 0);
	for (i = 1; i < dwords; i++)
		p[i] = 0;
	return 0;
}

static inline int
ghci_pkt_emit_session_open(GhciPktWriter *w, uint16_t session_id,
			   uint64_t init_pt_pa, uint32_t init_pt_bytes)
{
	GhciCmdSessionOpen *p = (GhciCmdSessionOpen *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_SESSION_OPEN, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;
	p->flags = 0;
	p->init_pt_pa_lo = (uint32_t)(init_pt_pa & 0xFFFFFFFFu);
	p->init_pt_pa_hi = (uint32_t)(init_pt_pa >> 32);
	p->init_pt_bytes = init_pt_bytes;
	return 0;
}

static inline int
ghci_pkt_emit_session_close(GhciPktWriter *w, uint16_t session_id)
{
	GhciCmdSessionClose *p = (GhciCmdSessionClose *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_SESSION_CLOSE, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;
	return 0;
}

static inline int
ghci_pkt_emit_bind_session(GhciPktWriter *w, uint16_t session_id)
{
	GhciCmdBindSession *p = (GhciCmdBindSession *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_SESSION, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;
	return 0;
}

static inline int
ghci_pkt_emit_vm_map(GhciPktWriter *w, uint16_t session_id, uint32_t flags,
		     uint64_t gpu_va, uint64_t phys, uint64_t size,
		     uint64_t pt_mem_pa, uint32_t pt_mem_bytes,
		     uint64_t comp_pa)
{
	GhciCmdVmMap *p = (GhciCmdVmMap *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_VM_MAP, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;
	p->flags = flags;
	p->gpu_va_lo = (uint32_t)(gpu_va & 0xFFFFFFFFu);
	p->gpu_va_hi = (uint32_t)(gpu_va >> 32);
	p->phys_lo = (uint32_t)(phys & 0xFFFFFFFFu);
	p->phys_hi = (uint32_t)(phys >> 32);
	p->size_lo = (uint32_t)(size & 0xFFFFFFFFu);
	p->size_hi = (uint32_t)(size >> 32);
	p->pt_mem_pa_lo = (uint32_t)(pt_mem_pa & 0xFFFFFFFFu);
	p->pt_mem_pa_hi = (uint32_t)(pt_mem_pa >> 32);
	p->pt_mem_bytes = pt_mem_bytes;
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_vm_unmap(GhciPktWriter *w, uint16_t session_id,
		       uint64_t gpu_va, uint64_t size,
		       uint64_t comp_pa, uint32_t comp_bytes)
{
	GhciCmdVmUnmap *p = (GhciCmdVmUnmap *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_VM_UNMAP, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;
	p->gpu_va_lo = (uint32_t)(gpu_va & 0xFFFFFFFFu);
	p->gpu_va_hi = (uint32_t)(gpu_va >> 32);
	p->size_lo = (uint32_t)(size & 0xFFFFFFFFu);
	p->size_hi = (uint32_t)(size >> 32);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_bytes = comp_bytes;
	return 0;
}

static inline int
ghci_pkt_emit_query_caps(GhciPktWriter *w, uint64_t dst_pa, uint32_t dst_bytes)
{
	GhciCmdQueryCaps *p = (GhciCmdQueryCaps *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_QUERY_CAPS, sizeof(*p) / 4u, 0);
	p->dst_pa_lo = (uint32_t)(dst_pa & 0xFFFFFFFFu);
	p->dst_pa_hi = (uint32_t)(dst_pa >> 32);
	p->dst_bytes = dst_bytes;
	return 0;
}

static inline int
ghci_pkt_emit_vm_query_pt_mem(GhciPktWriter *w, uint64_t dst_pa, uint32_t dst_bytes)
{
	GhciCmdVmQueryPtMem *p = (GhciCmdVmQueryPtMem *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_VM_QUERY_PT_MEM, sizeof(*p) / 4u, 0);
	p->dst_pa_lo = (uint32_t)(dst_pa & 0xFFFFFFFFu);
	p->dst_pa_hi = (uint32_t)(dst_pa >> 32);
	p->dst_bytes = dst_bytes;
	return 0;
}

static inline int
ghci_pkt_emit_mmu_enable(GhciPktWriter *w, uint64_t init_pt_pa, uint32_t init_pt_bytes)
{
	GhciCmdMmuEnable *p = (GhciCmdMmuEnable *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_MMU_ENABLE, sizeof(*p) / 4u, 0);
	p->init_pt_pa_lo = (uint32_t)(init_pt_pa & 0xFFFFFFFFu);
	p->init_pt_pa_hi = (uint32_t)(init_pt_pa >> 32);
	p->init_pt_bytes = init_pt_bytes;
	return 0;
}

static inline int
ghci_pkt_emit_fault_log_setup(GhciPktWriter *w, uint16_t flags,
			      uint64_t ring_pa, uint32_t capacity_entries,
			      uint64_t comp_pa)
{
	GhciCmdFaultLogSetup *p = (GhciCmdFaultLogSetup *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_FAULT_LOG_SETUP, sizeof(*p) / 4u, flags);
	p->ring_pa_lo = (uint32_t)(ring_pa & 0xFFFFFFFFu);
	p->ring_pa_hi = (uint32_t)(ring_pa >> 32);
	p->capacity_entries = capacity_entries;
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_execute_commands(GhciPktWriter *w, uint64_t secondary_va,
			       uint32_t command_dwords)
{
	GhciCmdExecuteCommands *p = (GhciCmdExecuteCommands *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_EXECUTE_COMMANDS, sizeof(*p) / 4u, 0);
	p->secondary_ring_va_lo = (uint32_t)(secondary_va & 0xFFFFFFFFu);
	p->secondary_ring_va_hi = (uint32_t)(secondary_va >> 32);
	p->command_dwords = command_dwords;
	return 0;
}

static inline int
ghci_pkt_emit_fence(GhciPktWriter *w, uint64_t fence_pa, uint64_t seq, uint32_t flags)
{
	GhciCmdFence *p = (GhciCmdFence *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_FENCE, sizeof(*p) / 4u, 0);
	p->fence_addr_lo = (uint32_t)(fence_pa & 0xFFFFFFFFu);
	p->fence_addr_hi = (uint32_t)(fence_pa >> 32);
	p->fence_seq_lo = (uint32_t)(seq & 0xFFFFFFFFu);
	p->fence_seq_hi = (uint32_t)(seq >> 32);
	p->flags = flags;
	return 0;
}

static inline int
ghci_pkt_emit_wait_fence(GhciPktWriter *w, uint64_t fence_pa, uint64_t wait_val)
{
	GhciCmdWaitFence *p = (GhciCmdWaitFence *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_WAIT_FENCE, sizeof(*p) / 4u, 0);
	p->fence_addr_lo = (uint32_t)(fence_pa & 0xFFFFFFFFu);
	p->fence_addr_hi = (uint32_t)(fence_pa >> 32);
	p->wait_value_lo = (uint32_t)(wait_val & 0xFFFFFFFFu);
	p->wait_value_hi = (uint32_t)(wait_val >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_write_mem(GhciPktWriter *w, uint16_t flags, uint64_t dst_va,
			uint64_t value)
{
	GhciCmdWriteMem *p = (GhciCmdWriteMem *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_MEM, sizeof(*p) / 4u, flags);
	p->dst_va_lo = (uint32_t)(dst_va & 0xFFFFFFFFu);
	p->dst_va_hi = (uint32_t)(dst_va >> 32);
	p->value_lo = (uint32_t)(value & 0xFFFFFFFFu);
	p->value_hi = (uint32_t)(value >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_barrier(GhciPktWriter *w, uint32_t src_stage, uint32_t dst_stage,
		      uint32_t flags)
{
	GhciCmdBarrier *p = (GhciCmdBarrier *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, sizeof(*p) / 4u, 0);
	p->src_stage_mask = src_stage;
	p->dst_stage_mask = dst_stage;
	p->flags = flags;
	return 0;
}

static inline int
ghci_pkt_emit_copy_buffer(GhciPktWriter *w, uint64_t src_va, uint64_t dst_va,
			  uint32_t size_bytes, uint32_t flags, uint32_t fill_data)
{
	GhciCmdCopyBuffer *p = (GhciCmdCopyBuffer *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, sizeof(*p) / 4u, 0);
	p->src_va_lo = (uint32_t)(src_va & 0xFFFFFFFFu);
	p->src_va_hi = (uint32_t)(src_va >> 32);
	p->dst_va_lo = (uint32_t)(dst_va & 0xFFFFFFFFu);
	p->dst_va_hi = (uint32_t)(dst_va >> 32);
	p->size_bytes = size_bytes;
	p->flags = flags;
	p->fill_data = fill_data;
	return 0;
}

static inline int
ghci_pkt_emit_disp_set(GhciPktWriter *w, uint16_t flags, uint32_t display_id,
		       uint64_t comp_pa, uint64_t comp_val)
{
	GhciCmdDispSet *p = (GhciCmdDispSet *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
	p->comp_val_hi = (uint32_t)(comp_val >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_flip(GhciPktWriter *w, uint32_t display_id, uint64_t base_pa,
		   uint32_t stride_bytes, uint32_t scanout_format,
		   uint32_t flags, uint32_t value, uint64_t record_pa)
{
	GhciCmdFlip *p = (GhciCmdFlip *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_FLIP, sizeof(*p) / 4u, 0);
	p->display_id = display_id;
	p->base_lo = (uint32_t)(base_pa & 0xFFFFFFFFu);
	p->base_hi = (uint32_t)(base_pa >> 32);
	p->stride_bytes = stride_bytes;
	p->scanout_format = scanout_format;
	p->flags = flags;
	p->value = value;
	p->record_pa_lo = (uint32_t)(record_pa & 0xFFFFFFFFu);
	p->record_pa_hi = (uint32_t)(record_pa >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_disp_set_mode(GhciPktWriter *w, uint16_t flags, uint32_t display_id,
			    uint64_t mode_pa, uint64_t comp_pa, uint64_t comp_val)
{
	GhciCmdDispSetMode *p = (GhciCmdDispSetMode *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_MODE, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->mode_pa_lo = (uint32_t)(mode_pa & 0xFFFFFFFFu);
	p->mode_pa_hi = (uint32_t)(mode_pa >> 32);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
	p->comp_val_hi = (uint32_t)(comp_val >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_disp_set_cursor(GhciPktWriter *w, uint32_t display_id,
			      int16_t x, int16_t y, uint32_t ctrl)
{
	GhciCmdDispSetCursor *p = (GhciCmdDispSetCursor *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_CURSOR, sizeof(*p) / 4u, 0);
	p->display_id = display_id;
	p->pos_xy = ((uint32_t)(uint16_t)x) | (((uint32_t)(uint16_t)y) << 16);
	p->ctrl = ctrl;
	return 0;
}

static inline int
ghci_pkt_emit_disp_event_setup(GhciPktWriter *w, uint16_t flags,
			       uint32_t display_id, uint64_t ring_pa,
			       uint16_t capacity_entries, uint8_t event_mask,
			       uint64_t comp_pa)
{
	GhciCmdDispEventSetup *p = (GhciCmdDispEventSetup *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_EVENT_SETUP, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->event_ring_pa_lo = (uint32_t)(ring_pa & 0xFFFFFFFFu);
	p->event_ring_pa_hi = (uint32_t)(ring_pa >> 32);
	p->ring_cfg = ((uint32_t)capacity_entries) | (((uint32_t)event_mask & 0xFu) << 16);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	return 0;
}

static inline int
ghci_pkt_emit_disp_i2c_xfer(GhciPktWriter *w, uint16_t flags, uint32_t display_id,
			    uint8_t slave_addr_7b, uint8_t reg_offset, uint8_t segment,
			    uint32_t xfer_bytes, uint64_t buf_pa,
			    uint64_t comp_pa, uint64_t comp_val)
{
	GhciCmdDispI2cXfer *p = (GhciCmdDispI2cXfer *)ghci_pkt_alloc(
		w, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_I2C_XFER, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->addr_cfg = ((uint32_t)slave_addr_7b & 0x7Fu) |
		      (((uint32_t)reg_offset) << 8) |
		      (((uint32_t)segment) << 16);
	p->xfer_bytes = xfer_bytes;
	p->buf_pa_lo = (uint32_t)(buf_pa & 0xFFFFFFFFu);
	p->buf_pa_hi = (uint32_t)(buf_pa >> 32);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
	p->comp_val_hi = (uint32_t)(comp_val >> 32);
	return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* GHCI_PKT_EMIT_H */
