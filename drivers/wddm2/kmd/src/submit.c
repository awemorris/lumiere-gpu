/*
 * Lumiere GPU — VidSch Command Submission & Monitored Fences
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_sched.h"
#include "ghci_ring.h"
#include "ghci_vidmm.h"
#include "ghci_pkt_emit.h"

static void
record_inflight_fence(GHCI_ADAPTER *a, uint64_t hw_seq,
		      uint32_t node_ordinal, uint64_t submission_fence_id)
{
	uint32_t slot = a->inflight_head % GHCI_KMD_MAX_INFLIGHT_SEQ;
	a->inflight[slot].hw_seq = hw_seq;
	a->inflight[slot].node_ordinal = node_ordinal;
	a->inflight[slot].submission_fence_id = submission_fence_id;
	a->inflight[slot].valid = 1;
	a->inflight_head++;
}

NTSTATUS
ghci_submit_virtual(GHCI_CONTEXT *ctx, uint64_t cmd_gpu_va,
		    uint32_t cmd_dwords, uint32_t node_ordinal,
		    uint64_t submission_fence_id)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	NTSTATUS st;

	if (!ctx || !ctx->device || !ctx->device->adapter || !ctx->device->vm)
		return STATUS_INVALID_PARAMETER;
	if (ctx->invalidated || ctx->device->vm->guilty_fault)
		return STATUS_DEVICE_HUNG;
	if (cmd_dwords == 0)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	st = ghci_acquire_hw_session(a, vm);
	if (!NT_SUCCESS(st))
		return st;

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
	ghci_pkt_emit_bind_session(&w, vm->logical_session_id);

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdExecuteCommands) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdExecuteCommands) / 4u);
	ghci_pkt_emit_execute_commands(&w, cmd_gpu_va, cmd_dwords);

	hw_seq = a->ring.next_hw_seq++;
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
	ghci_pkt_emit_fence(&w, a->fence_buf.dma_pa, hw_seq,
			    GHCI_FENCE_FLAG_IRQ | GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);

	record_inflight_fence(a, hw_seq, node_ordinal, submission_fence_id);
	vm->submit_count++;
	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_submit_flat(GHCI_CONTEXT *ctx, const uint32_t *cmd_dwords_buf,
		 uint32_t cmd_dwords, uint32_t node_ordinal,
		 uint64_t submission_fence_id)
{
	GHCI_ADAPTER *a;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	NTSTATUS st;

	if (!ctx || !ctx->device || !ctx->device->adapter)
		return STATUS_INVALID_PARAMETER;
	if (ctx->invalidated)
		return STATUS_DEVICE_HUNG;

	st = ghci_validate_flat_packets(cmd_dwords_buf, cmd_dwords);
	if (!NT_SUCCESS(st))
		return st;

	a = ctx->device->adapter;
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
	ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

	if (cmd_dwords > 0) {
		pkt = ghci_ring_begin_packet(a, cmd_dwords);
		if (!pkt)
			return STATUS_TIMEOUT;
		memcpy(pkt, cmd_dwords_buf, (size_t)cmd_dwords * 4u);
	}

	hw_seq = a->ring.next_hw_seq++;
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
	ghci_pkt_emit_fence(&w, a->fence_buf.dma_pa, hw_seq,
			    GHCI_FENCE_FLAG_IRQ | GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);

	record_inflight_fence(a, hw_seq, node_ordinal, submission_fence_id);
	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_signal_monitored_fence(GHCI_CONTEXT *ctx, uint64_t fence_gpu_va,
			    uint64_t value)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	NTSTATUS st;

	if (!ctx || !ctx->device || !ctx->device->adapter || !ctx->device->vm)
		return STATUS_INVALID_PARAMETER;
	a = ctx->device->adapter;
	vm = ctx->device->vm;

	st = ghci_acquire_hw_session(a, vm);
	if (!NT_SUCCESS(st))
		return st;

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
	ghci_pkt_emit_bind_session(&w, vm->logical_session_id);

	/* Canonical GHCI 1.0 CMD_WRITE_MEM (0x3C) 64-bit bottom-of-pipe + flush */
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdWriteMem) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdWriteMem) / 4u);
	ghci_pkt_emit_write_mem(&w,
				GHCI_WRITE_MEM_STAGE_BOTTOM |
				GHCI_WRITE_MEM_FLAG_64 |
				GHCI_WRITE_MEM_FLAG_FLUSH_CACHES,
				fence_gpu_va, value);

	hw_seq = a->ring.next_hw_seq++;
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
	ghci_pkt_emit_fence(&w, a->fence_buf.dma_pa, hw_seq,
			    GHCI_FENCE_FLAG_IRQ | GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);

	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_wait_monitored_fence(GHCI_CONTEXT *ctx, uint64_t fence_gpu_va,
			  uint64_t wait_value)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint64_t pa = 0;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (!ctx || !ctx->device || !ctx->device->adapter || !ctx->device->vm)
		return STATUS_INVALID_PARAMETER;
	a = ctx->device->adapter;
	vm = ctx->device->vm;

	st = ghci_vm_resolve_pa(vm, fence_gpu_va, &pa);
	if (!NT_SUCCESS(st))
		return st;

	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdWaitFence) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdWaitFence) / 4u);
	ghci_pkt_emit_wait_fence(&w, pa, wait_value);
	ghci_ring_commit(a);
	return STATUS_SUCCESS;
}
