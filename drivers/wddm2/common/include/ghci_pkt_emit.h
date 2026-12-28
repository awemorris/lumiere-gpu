/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Inline Venus-wire-modeled GHCI 1.0 packet builders.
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

/*
 * Cursor into a caller-supplied command buffer for sequential packet emission.
 */
typedef struct GhciPktWriter {
	uint32_t *buf;
	uint32_t capacity_dwords;
	uint32_t used_dwords;
} GhciPktWriter;

/* Initializes a packet writer over a caller-provided dword buffer. */
static inline void
ghci_pkt_writer_init(
	GhciPktWriter *w,
	uint32_t *buf,
	uint32_t capacity_dwords)
{
	w->buf = buf;
	w->capacity_dwords = capacity_dwords;
	w->used_dwords = 0;
}

/* Reserves space for one packet in the writer buffer. */
static inline uint32_t *
ghci_pkt_alloc(
	GhciPktWriter *w,
	uint32_t dwords)
{
	uint32_t *ptr;

	/* Rejects invalid writers or packets that exceed remaining capacity. */
	if (w == NULL ||
	    w->buf == NULL ||
	    w->used_dwords + dwords > w->capacity_dwords)
		return NULL;

	/* Advances the write cursor past the reserved packet slot. */
	ptr = &w->buf[w->used_dwords];
	w->used_dwords += dwords;

	/* Succeeded: returns the start of the reserved packet. */
	return ptr;
}

/* Emits a NOP packet of the requested dword length. */
static inline int
ghci_pkt_emit_nop(
	GhciPktWriter *w,
	uint32_t dwords)
{
	uint32_t *p;
	uint32_t i;

	/* A zero-length NOP emits no packet. */
	if (dwords == 0)
		return 0;

	/* Reserves space for the NOP packet. */
	p = ghci_pkt_alloc(w, dwords);
	if (p == NULL)
		return -1;

	/* Encodes the NOP header and zeroes the payload dwords. */
	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, dwords, 0);
	for (i = 1; i < dwords; i++)
		p[i] = 0;

	/* Succeeded: NOP packet written. */
	return 0;
}

/* Emits a CMD_SESSION_OPEN packet with explicit flags (GHCI 1.1 protected). */
static inline int
ghci_pkt_emit_session_open_ex(
	GhciPktWriter *w,
	uint16_t session_id,
	uint32_t flags,
	uint64_t init_pt_pa,
	uint32_t init_pt_bytes)
{
	GhciCmdSessionOpen *p;

	/* Reserves space for the session-open packet. */
	p = (GhciCmdSessionOpen *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the session-open header, flags, and initial page-table address. */
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_SESSION_OPEN, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;
	p->flags = flags;
	p->init_pt_pa_lo = (uint32_t)(init_pt_pa & 0xFFFFFFFFu);
	p->init_pt_pa_hi = (uint32_t)(init_pt_pa >> 32);
	p->init_pt_bytes = init_pt_bytes;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_SESSION_OPEN packet. */
static inline int
ghci_pkt_emit_session_open(
	GhciPktWriter *w,
	uint16_t session_id,
	uint64_t init_pt_pa,
	uint32_t init_pt_bytes)
{
	return ghci_pkt_emit_session_open_ex(w, session_id, 0u, init_pt_pa, init_pt_bytes);
}

/* Emits a CMD_SESSION_CLOSE packet. */
static inline int
ghci_pkt_emit_session_close(
	GhciPktWriter *w,
	uint16_t session_id)
{
	GhciCmdSessionClose *p;

	/* Reserves space for the session-close packet. */
	p = (GhciCmdSessionClose *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Encodes the session-close header and target session ID. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_SESSION_CLOSE, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_BIND_SESSION packet. */
static inline int
ghci_pkt_emit_bind_session(
	GhciPktWriter *w,
	uint16_t session_id)
{
	GhciCmdBindSession *p;

	/* Reserves space for the bind-session packet. */
	p = (GhciCmdBindSession *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Encodes the bind-session header and target session ID. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_SESSION, sizeof(*p) / 4u, 0);
	p->session_id = (uint32_t)session_id;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_VM_MAP packet. */
static inline int
ghci_pkt_emit_vm_map(
	GhciPktWriter *w,
	uint16_t session_id,
	uint32_t flags,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint64_t pt_mem_pa,
	uint32_t pt_mem_bytes,
	uint64_t comp_pa)
{
	GhciCmdVmMap *p;

	/* Reserves space for the VM map packet. */
	p = (GhciCmdVmMap *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the virtual-to-physical mapping descriptor. */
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

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_VM_UNMAP packet. */
static inline int
ghci_pkt_emit_vm_unmap(
	GhciPktWriter *w,
	uint16_t session_id,
	uint64_t gpu_va,
	uint64_t size,
	uint64_t comp_pa,
	uint32_t comp_bytes)
{
	GhciCmdVmUnmap *p;

	/* Reserves space for the VM unmap packet. */
	p = (GhciCmdVmUnmap *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the unmap range and completion address. */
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

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_QUERY_CAPS packet. */
static inline int
ghci_pkt_emit_query_caps(
	GhciPktWriter *w,
	uint64_t dst_pa,
	uint32_t dst_bytes)
{
	GhciCmdQueryCaps *p;

	/* Reserves space for the capability query packet. */
	p = (GhciCmdQueryCaps *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the destination buffer address and byte limit. */
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_QUERY_CAPS, sizeof(*p) / 4u, 0);
	p->dst_pa_lo = (uint32_t)(dst_pa & 0xFFFFFFFFu);
	p->dst_pa_hi = (uint32_t)(dst_pa >> 32);
	p->dst_bytes = dst_bytes;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_VM_QUERY_PT_MEM packet. */
static inline int
ghci_pkt_emit_vm_query_pt_mem(
	GhciPktWriter *w,
	uint64_t dst_pa,
	uint32_t dst_bytes)
{
	GhciCmdVmQueryPtMem *p;

	/* Reserves space for the page-table memory query packet. */
	p = (GhciCmdVmQueryPtMem *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the destination buffer address and byte limit. */
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_VM_QUERY_PT_MEM, sizeof(*p) / 4u, 0);
	p->dst_pa_lo = (uint32_t)(dst_pa & 0xFFFFFFFFu);
	p->dst_pa_hi = (uint32_t)(dst_pa >> 32);
	p->dst_bytes = dst_bytes;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_MMU_ENABLE packet. */
static inline int
ghci_pkt_emit_mmu_enable(
	GhciPktWriter *w,
	uint64_t init_pt_pa,
	uint32_t init_pt_bytes)
{
	GhciCmdMmuEnable *p;

	/* Reserves space for the MMU enable packet. */
	p = (GhciCmdMmuEnable *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the root page-table address and size. */
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_MMU_ENABLE, sizeof(*p) / 4u, 0);
	p->init_pt_pa_lo = (uint32_t)(init_pt_pa & 0xFFFFFFFFu);
	p->init_pt_pa_hi = (uint32_t)(init_pt_pa >> 32);
	p->init_pt_bytes = init_pt_bytes;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_FAULT_LOG_SETUP packet. */
static inline int
ghci_pkt_emit_fault_log_setup(
	GhciPktWriter *w,
	uint16_t flags,
	uint64_t ring_pa,
	uint32_t capacity_entries,
	uint64_t comp_pa)
{
	GhciCmdFaultLogSetup *p;

	/* Reserves space for the fault-log setup packet. */
	p = (GhciCmdFaultLogSetup *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the fault-log ring address and completion pointer. */
	memset(p, 0, sizeof(*p));
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_FAULT_LOG_SETUP, sizeof(*p) / 4u, flags);
	p->ring_pa_lo = (uint32_t)(ring_pa & 0xFFFFFFFFu);
	p->ring_pa_hi = (uint32_t)(ring_pa >> 32);
	p->capacity_entries = capacity_entries;
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_EXECUTE_COMMANDS packet. */
static inline int
ghci_pkt_emit_execute_commands(
	GhciPktWriter *w,
	uint64_t secondary_va,
	uint32_t command_dwords)
{
	GhciCmdExecuteCommands *p;

	/* Reserves space for the secondary command-buffer execute packet. */
	p = (GhciCmdExecuteCommands *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the secondary GPUVA and dword count. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_EXECUTE_COMMANDS, sizeof(*p) / 4u, 0);
	p->secondary_ring_va_lo = (uint32_t)(secondary_va & 0xFFFFFFFFu);
	p->secondary_ring_va_hi = (uint32_t)(secondary_va >> 32);
	p->command_dwords = command_dwords;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_FENCE packet. */
static inline int
ghci_pkt_emit_fence(
	GhciPktWriter *w,
	uint64_t fence_pa,
	uint64_t seq,
	uint32_t flags)
{
	GhciCmdFence *p;

	/* Reserves space for the fence signal packet. */
	p = (GhciCmdFence *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the fence address, sequence value, and flags. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_FENCE, sizeof(*p) / 4u, 0);
	p->fence_addr_lo = (uint32_t)(fence_pa & 0xFFFFFFFFu);
	p->fence_addr_hi = (uint32_t)(fence_pa >> 32);
	p->fence_seq_lo = (uint32_t)(seq & 0xFFFFFFFFu);
	p->fence_seq_hi = (uint32_t)(seq >> 32);
	p->flags = flags;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_WAIT_FENCE packet. */
static inline int
ghci_pkt_emit_wait_fence(
	GhciPktWriter *w,
	uint64_t fence_pa,
	uint64_t wait_val)
{
	GhciCmdWaitFence *p;

	/* Reserves space for the fence wait packet. */
	p = (GhciCmdWaitFence *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the fence address and threshold value. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_WAIT_FENCE, sizeof(*p) / 4u, 0);
	p->fence_addr_lo = (uint32_t)(fence_pa & 0xFFFFFFFFu);
	p->fence_addr_hi = (uint32_t)(fence_pa >> 32);
	p->wait_value_lo = (uint32_t)(wait_val & 0xFFFFFFFFu);
	p->wait_value_hi = (uint32_t)(wait_val >> 32);

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_WRITE_MEM packet. */
static inline int
ghci_pkt_emit_write_mem(
	GhciPktWriter *w,
	uint16_t flags,
	uint64_t dst_va,
	uint64_t value)
{
	GhciCmdWriteMem *p;

	/* Reserves space for the memory write packet. */
	p = (GhciCmdWriteMem *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the destination GPUVA and 64-bit value. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_MEM, sizeof(*p) / 4u, flags);
	p->dst_va_lo = (uint32_t)(dst_va & 0xFFFFFFFFu);
	p->dst_va_hi = (uint32_t)(dst_va >> 32);
	p->value_lo = (uint32_t)(value & 0xFFFFFFFFu);
	p->value_hi = (uint32_t)(value >> 32);

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_BARRIER packet. */
static inline int
ghci_pkt_emit_barrier(
	GhciPktWriter *w,
	uint32_t src_stage,
	uint32_t dst_stage,
	uint32_t flags)
{
	GhciCmdBarrier *p;

	/* Reserves space for the pipeline barrier packet. */
	p = (GhciCmdBarrier *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the source and destination stage masks. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, sizeof(*p) / 4u, 0);
	p->src_stage_mask = src_stage;
	p->dst_stage_mask = dst_stage;
	p->flags = flags;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_COPY_BUFFER packet. */
static inline int
ghci_pkt_emit_copy_buffer(
	GhciPktWriter *w,
	uint64_t src_va,
	uint64_t dst_va,
	uint32_t size_bytes,
	uint32_t flags,
	uint32_t fill_data)
{
	GhciCmdCopyBuffer *p;

	/* Reserves space for the buffer copy/fill packet. */
	p = (GhciCmdCopyBuffer *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the source, destination, byte count, and fill pattern. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, sizeof(*p) / 4u, 0);
	p->src_va_lo = (uint32_t)(src_va & 0xFFFFFFFFu);
	p->src_va_hi = (uint32_t)(src_va >> 32);
	p->dst_va_lo = (uint32_t)(dst_va & 0xFFFFFFFFu);
	p->dst_va_hi = (uint32_t)(dst_va >> 32);
	p->size_bytes = size_bytes;
	p->flags = flags;
	p->fill_data = fill_data;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_DISP_SET packet. */
static inline int
ghci_pkt_emit_disp_set(
	GhciPktWriter *w,
	uint16_t flags,
	uint32_t display_id,
	uint64_t comp_pa,
	uint64_t comp_val)
{
	GhciCmdDispSet *p;

	/* Reserves space for the display enable/disable packet. */
	p = (GhciCmdDispSet *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the display ID and completion fence fields. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
	p->comp_val_hi = (uint32_t)(comp_val >> 32);

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_FLIP packet. */
static inline int
ghci_pkt_emit_flip(
	GhciPktWriter *w,
	uint32_t display_id,
	uint64_t base_pa,
	uint32_t stride_bytes,
	uint32_t scanout_format,
	uint32_t flags,
	uint32_t value,
	uint64_t record_pa)
{
	GhciCmdFlip *p;

	/* Reserves space for the display flip packet. */
	p = (GhciCmdFlip *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the scanout surface base, stride, format, and record address. */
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

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_DISP_SET_MODE packet. */
static inline int
ghci_pkt_emit_disp_set_mode(
	GhciPktWriter *w,
	uint16_t flags,
	uint32_t display_id,
	uint64_t mode_pa,
	uint64_t comp_pa,
	uint64_t comp_val)
{
	GhciCmdDispSetMode *p;

	/* Reserves space for the display mode-set packet. */
	p = (GhciCmdDispSetMode *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the display ID, mode descriptor address, and completion fields. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_MODE, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->mode_pa_lo = (uint32_t)(mode_pa & 0xFFFFFFFFu);
	p->mode_pa_hi = (uint32_t)(mode_pa >> 32);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
	p->comp_val_hi = (uint32_t)(comp_val >> 32);

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_DISP_SET_CURSOR packet. */
static inline int
ghci_pkt_emit_disp_set_cursor(
	GhciPktWriter *w,
	uint32_t display_id,
	int16_t x,
	int16_t y,
	uint32_t ctrl)
{
	GhciCmdDispSetCursor *p;

	/* Reserves space for the hardware cursor update packet. */
	p = (GhciCmdDispSetCursor *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Packs the cursor coordinates and control word. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_SET_CURSOR, sizeof(*p) / 4u, 0);
	p->display_id = display_id;
	p->pos_xy = ((uint32_t)(uint16_t)x) | (((uint32_t)(uint16_t)y) << 16);
	p->ctrl = ctrl;

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_DISP_EVENT_SETUP packet. */
static inline int
ghci_pkt_emit_disp_event_setup(
	GhciPktWriter *w,
	uint16_t flags,
	uint32_t display_id,
	uint64_t ring_pa,
	uint16_t capacity_entries,
	uint8_t event_mask,
	uint64_t comp_pa)
{
	GhciCmdDispEventSetup *p;

	/* Reserves space for the display event-ring setup packet. */
	p = (GhciCmdDispEventSetup *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the event ring address, capacity, mask, and completion address. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_EVENT_SETUP, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->event_ring_pa_lo = (uint32_t)(ring_pa & 0xFFFFFFFFu);
	p->event_ring_pa_hi = (uint32_t)(ring_pa >> 32);
	p->ring_cfg = ((uint32_t)capacity_entries) | (((uint32_t)event_mask & 0xFu) << 16) |
		      (((flags & GHCI_DISP_EVENT_FLAG_ENABLE) && event_mask != 0u) ? GHCI_DISP_EVENT_CFG_IRQ_ENABLE : 0u);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a GHCI 1.1 CMD_DISPATCH_BASE (0x2F) packet. */
static inline int
ghci_pkt_emit_dispatch_base(
	GhciPktWriter *w,
	uint32_t base_x,
	uint32_t base_y,
	uint32_t base_z,
	uint32_t count_x,
	uint32_t count_y,
	uint32_t count_z)
{
	GhciCmdDispatchBase *p;

	p = (GhciCmdDispatchBase *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH_BASE, sizeof(*p) / 4u, 0);
	p->base_group_x = base_x;
	p->base_group_y = base_y;
	p->base_group_z = base_z;
	p->group_count_x = count_x;
	p->group_count_y = count_y;
	p->group_count_z = count_z;
	return 0;
}

/* Emits a GHCI 1.1 CMD_BARRIER2 (0x38) packet. */
static inline int
ghci_pkt_emit_barrier2(
	GhciPktWriter *w,
	uint64_t src_stage,
	uint64_t dst_stage,
	uint64_t src_access,
	uint64_t dst_access,
	uint32_t cache_flags)
{
	GhciCmdBarrier2 *p;

	p = (GhciCmdBarrier2 *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	p->header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER2, sizeof(*p) / 4u, 0);
	p->src_stage_lo = (uint32_t)(src_stage & 0xFFFFFFFFu);
	p->src_stage_hi = (uint32_t)(src_stage >> 32);
	p->dst_stage_lo = (uint32_t)(dst_stage & 0xFFFFFFFFu);
	p->dst_stage_hi = (uint32_t)(dst_stage >> 32);
	p->src_access_lo = (uint32_t)(src_access & 0xFFFFFFFFu);
	p->src_access_hi = (uint32_t)(src_access >> 32);
	p->dst_access_lo = (uint32_t)(dst_access & 0xFFFFFFFFu);
	p->dst_access_hi = (uint32_t)(dst_access >> 32);
	p->cache_flags = cache_flags;
	return 0;
}

/* Emits a CMD_SET_DYNAMIC_STATE (0x26) packet with raw 4-dword payload. */
static inline int
ghci_pkt_emit_set_dynamic_state(
	GhciPktWriter *w,
	uint32_t state_id,
	uint32_t dw2,
	uint32_t dw3,
	uint32_t dw4,
	uint32_t dw5)
{
	uint32_t *p;

	p = ghci_pkt_alloc(w, 6u);
	if (p == NULL)
		return -1;

	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0);
	p[1] = state_id;
	p[2] = dw2;
	p[3] = dw3;
	p[4] = dw4;
	p[5] = dw5;
	return 0;
}

/* Emits a CMD_DISP_I2C_XFER packet. */
static inline int
ghci_pkt_emit_disp_i2c_xfer(
	GhciPktWriter *w,
	uint16_t flags,
	uint32_t display_id,
	uint8_t slave_addr_7b,
	uint8_t reg_offset,
	uint8_t segment,
	uint32_t xfer_bytes,
	uint64_t buf_pa,
	uint64_t comp_pa,
	uint64_t comp_val)
{
	GhciCmdDispI2cXfer *p;

	/* Reserves space for the display I2C transfer packet. */
	p = (GhciCmdDispI2cXfer *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the target I2C address, data buffer, and completion fields. */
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

	/* Succeeded: packet written. */
	return 0;
}

/* Emits a CMD_DISP_QUERY_STATE packet (W-15). */
static inline int
ghci_pkt_emit_disp_query_state(
	GhciPktWriter *w,
	uint16_t flags,
	uint32_t display_id,
	uint64_t dst_pa,
	uint64_t comp_pa,
	uint64_t comp_val)
{
	GhciCmdDispQueryState *p;

	p = (GhciCmdDispQueryState *)ghci_pkt_alloc(w, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISP_QUERY_STATE, sizeof(*p) / 4u, flags);
	p->display_id = display_id;
	p->dst_pa_lo = (uint32_t)(dst_pa & 0xFFFFFFFFu);
	p->dst_pa_hi = (uint32_t)(dst_pa >> 32);
	p->dst_bytes = (uint32_t)sizeof(GhciDisplayState);
	p->comp_pa_lo = (uint32_t)(comp_pa & 0xFFFFFFFFu);
	p->comp_pa_hi = (uint32_t)(comp_pa >> 32);
	p->comp_val_lo = (uint32_t)(comp_val & 0xFFFFFFFFu);
	p->comp_val_hi = (uint32_t)(comp_val >> 32);
	return 0;
}

/* Emits a 1-dword CMD_END_RENDER_PASS (0x22) packet (W-31, GHCI 1.0 rule 6). */
static inline int
ghci_pkt_emit_end_render_pass(
	GhciPktWriter *w)
{
	uint32_t *p = ghci_pkt_alloc(w, 1u);

	if (p == NULL)
		return -1;
	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0u);
	return 0;
}

/* Emits a 4-dword CMD_WRITE_TIMESTAMP (0x35) packet (W-31, GHCI 1.0 erratum). */
static inline int
ghci_pkt_emit_write_timestamp(
	GhciPktWriter *w,
	uint16_t flags,
	uint64_t dst_addr,
	uint32_t stage_mask)
{
	uint32_t *p = ghci_pkt_alloc(w, 4u);

	if (p == NULL)
		return -1;
	p[0] = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4u, flags);
	p[1] = (uint32_t)(dst_addr & 0xFFFFFFFFu);
	p[2] = (uint32_t)(dst_addr >> 32);
	p[3] = stage_mask;
	return 0;
}

#ifdef __cplusplus
}
#endif

#endif /* GHCI_PKT_EMIT_H */
