/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * VidSch command submission and monitored fence signaling/waiting.
 */

#include "ghci_sched.h"
#include "ghci_ring.h"
#include "ghci_vidmm.h"
#include "ghci_pkt_emit.h"

static void record_inflight_fence(GHCI_ADAPTER *a, uint64_t hw_seq, uint32_t node_ordinal, uint64_t submission_fence_id);

/*
 * Submits a secondary command buffer by GPUVA for a virtual-addressed context.
 */
NTSTATUS
ghci_submit_virtual(
	GHCI_CONTEXT *ctx,
	uint64_t cmd_gpu_va,
	uint32_t cmd_dwords,
	uint32_t node_ordinal,
	uint64_t submission_fence_id)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	NTSTATUS st;

	/* Rejects invalid context handles or missing adapter/VM bindings. */
	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Refuses submissions on contexts or VMs invalidated by a GPU fault. */
	if (ctx->invalidated || ctx->device->vm->guilty_fault)
		return STATUS_DEVICE_HUNG;

	/* Rejects empty command buffers. */
	if (cmd_dwords == 0)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	/* CMD_EXECUTE_COMMANDS (0x32) requires CAP_SECONDARY_RING (§7.2, W-06). */
	if (!a->cap_secondary_ring)
		return STATUS_NOT_SUPPORTED;

	/* Ensures the process VM holds an open hardware session slot. */
	st = ghci_acquire_hw_session(a, vm);
	if (!NT_SUCCESS(st))
		return st;

	ghci_lock_acquire(&a->ring.lock);
	{
		uint32_t saved_wptr = a->ring.wptr;
		uint64_t saved_seq = a->ring.next_hw_seq;
		uint32_t saved_nop = a->ring.nop_pad_count;

		/* Binds the target process session on the primary ring. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, vm->logical_session_id);

		/* Launches the secondary command buffer at cmd_gpu_va. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdExecuteCommands) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdExecuteCommands) / 4u);
		ghci_pkt_emit_execute_commands(&w, cmd_gpu_va, cmd_dwords);

		/* Appends a completion fence and records it for interrupt retirement. */
		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		record_inflight_fence(a, hw_seq, node_ordinal, submission_fence_id);
		vm->submit_count++;
		ghci_ring_commit(a);
	}
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: virtual command buffer submitted. */
	return STATUS_SUCCESS;
}

/*
 * Validates and submits a client session's GPU-VA command stream inline onto
 * the primary ring (fallback when CAP_MMU/CAP_PROT == 1 && CAP_SECONDARY_RING == 0).
 */
NTSTATUS
ghci_submit_virtual_inline(
	GHCI_CONTEXT *ctx,
	const uint32_t *cmd_dwords_buf,
	uint32_t cmd_dwords,
	uint32_t node_ordinal,
	uint64_t submission_fence_id)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint32_t *kbuf;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	uint32_t pos;
	NTSTATUS st;

	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if (ctx->invalidated || ctx->device->vm->guilty_fault)
		return STATUS_DEVICE_HUNG;

	if (cmd_dwords == 0 || cmd_dwords_buf == NULL)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	if (!ghci_adapter_has_sessions(a))
		return STATUS_INVALID_DEVICE_STATE;

	/* Copy into kernel memory first to avoid TOCTOU before validation. */
	kbuf = (uint32_t *)ghci_kalloc((size_t)cmd_dwords * sizeof(uint32_t));
	if (kbuf == NULL)
		return STATUS_NO_MEMORY;
	memcpy(kbuf, cmd_dwords_buf, (size_t)cmd_dwords * sizeof(uint32_t));

	st = ghci_validate_flat_packets_ex(a, kbuf, cmd_dwords);
	if (!NT_SUCCESS(st)) {
		ghci_kfree(kbuf);
		return st;
	}

	st = ghci_acquire_hw_session(a, vm);
	if (!NT_SUCCESS(st)) {
		ghci_kfree(kbuf);
		return st;
	}

	ghci_lock_acquire(&a->ring.lock);
	{
		uint32_t saved_wptr = a->ring.wptr;
		uint64_t saved_seq = a->ring.next_hw_seq;
		uint32_t saved_nop = a->ring.nop_pad_count;

		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			ghci_kfree(kbuf);
			return STATUS_IO_TIMEOUT;
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, vm->logical_session_id);

		/* Emit packet by packet so wrap NOPs stay <= 255 dwords. */
		pos = 0;
		while (pos < cmd_dwords) {
			uint32_t pkt_dw = GHCI_HEADER_DWORDS(kbuf[pos]);

			pkt = ghci_ring_begin_packet(a, pkt_dw);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.next_hw_seq = saved_seq;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				ghci_kfree(kbuf);
				return STATUS_IO_TIMEOUT;
			}
			memcpy(pkt, &kbuf[pos], (size_t)pkt_dw * sizeof(uint32_t));
			pos += pkt_dw;
		}

		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			ghci_kfree(kbuf);
			return STATUS_IO_TIMEOUT;
		}
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		record_inflight_fence(a, hw_seq, node_ordinal, submission_fence_id);
		vm->submit_count++;
		ghci_ring_commit(a);
	}
	ghci_lock_release(&a->ring.lock);
	ghci_kfree(kbuf);

	return STATUS_SUCCESS;
}

/*
 * Validates and submits inline flat-mode command dwords under Session 0.
 */
NTSTATUS
ghci_submit_flat(
	GHCI_CONTEXT *ctx,
	const uint32_t *cmd_dwords_buf,
	uint32_t cmd_dwords,
	uint32_t node_ordinal,
	uint64_t submission_fence_id)
{
	GHCI_ADAPTER *a;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	NTSTATUS st;

	/* Rejects invalid context or adapter handles. */
	if (ctx == NULL || ctx->device == NULL || ctx->device->adapter == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Refuses submissions on invalidated contexts. */
	if (ctx->invalidated)
		return STATUS_DEVICE_HUNG;

	a = ctx->device->adapter;

	/* Rejects privileged, malformed, or out-of-range flat packets before ring copy. */
	st = ghci_validate_flat_packets_ex(a, cmd_dwords_buf, cmd_dwords);
	if (!NT_SUCCESS(st))
		return st;

	ghci_lock_acquire(&a->ring.lock);
	{
		uint32_t saved_wptr = a->ring.wptr;
		uint64_t saved_seq = a->ring.next_hw_seq;
		uint32_t saved_nop = a->ring.nop_pad_count;

		/* Binds kernel Session 0 for flat-mode execution. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

		/* Copies the validated flat command stream onto the primary ring. */
		if (cmd_dwords > 0) {
			pkt = ghci_ring_begin_packet(a, cmd_dwords);
			if (pkt == NULL) {
				a->ring.wptr = saved_wptr;
				a->ring.next_hw_seq = saved_seq;
				a->ring.nop_pad_count = saved_nop;
				ghci_lock_release(&a->ring.lock);
				return STATUS_IO_TIMEOUT;
			}

			memcpy(pkt, cmd_dwords_buf, (size_t)cmd_dwords * 4u);
		}

		/* Appends a completion fence and records it for interrupt retirement. */
		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		record_inflight_fence(a, hw_seq, node_ordinal, submission_fence_id);
		ghci_ring_commit(a);
	}
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: flat command stream submitted. */
	return STATUS_SUCCESS;
}

/*
 * Signals a 64-bit monitored fence from the GPU using CMD_WRITE_MEM.
 */
NTSTATUS
ghci_signal_monitored_fence(
	GHCI_CONTEXT *ctx,
	uint64_t fence_gpu_va,
	uint64_t value)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	NTSTATUS st;

	/* Rejects invalid context or VM handles. */
	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if (ctx->invalidated || ctx->device->vm->guilty_fault)
		return STATUS_DEVICE_HUNG;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	/* Ensures the process VM holds an open hardware session slot. */
	st = ghci_acquire_hw_session(a, vm);
	if (!NT_SUCCESS(st))
		return st;

	ghci_lock_acquire(&a->ring.lock);
	{
		uint32_t saved_wptr = a->ring.wptr;
		uint64_t saved_seq = a->ring.next_hw_seq;
		uint32_t saved_nop = a->ring.nop_pad_count;

		/* Binds the process session so fence_gpu_va resolves in its VA space. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, vm->logical_session_id);

		/* Writes the 64-bit monitored fence value at bottom-of-pipe with flush. */
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdWriteMem) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdWriteMem) / 4u);
		ghci_pkt_emit_write_mem(&w,
					GHCI_WRITE_MEM_STAGE_BOTTOM |
					GHCI_WRITE_MEM_FLAG_64 |
					GHCI_WRITE_MEM_FLAG_FLUSH_CACHES,
					fence_gpu_va,
					value);

		/* Appends a ring fence and rings the doorbell. */
		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			return STATUS_IO_TIMEOUT;
		}

		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		ghci_ring_commit(a);
	}
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: monitored fence signal queued. */
	return STATUS_SUCCESS;
}

/*
 * Queues a GPU wait on a monitored fence via CMD_WAIT_FENCE.
 */
NTSTATUS
ghci_wait_monitored_fence(
	GHCI_CONTEXT *ctx,
	uint64_t fence_gpu_va,
	uint64_t wait_value)
{
	GHCI_ADAPTER *a;
	GHCI_PROCESS_VM *vm;
	uint64_t pa;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	pa = 0;

	/* Rejects invalid context or VM handles. */
	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if (ctx->invalidated || ctx->device->vm->guilty_fault)
		return STATUS_DEVICE_HUNG;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	/* Resolves the monitored fence GPUVA to its backing physical address. */
	st = ghci_vm_resolve_pa(vm, fence_gpu_va, &pa);
	if (!NT_SUCCESS(st))
		return st;

	/* Emits the hardware wait packet and rings the doorbell. */
	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdWaitFence) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		return STATUS_IO_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdWaitFence) / 4u);
	ghci_pkt_emit_wait_fence(&w, pa, wait_value);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Succeeded: monitored fence wait queued. */
	return STATUS_SUCCESS;
}

/* Records an in-flight ring sequence for VidSch completion notification. */
static void
record_inflight_fence(
	GHCI_ADAPTER *a,
	uint64_t hw_seq,
	uint32_t node_ordinal,
	uint64_t submission_fence_id)
{
	uint32_t slot;

	/* Stores the submission fence metadata in the circular tracking table. */
	slot = a->inflight_head % GHCI_KMD_MAX_INFLIGHT_SEQ;
	a->inflight[slot].hw_seq = hw_seq;
	a->inflight[slot].node_ordinal = node_ordinal;
	a->inflight[slot].submission_fence_id = submission_fence_id;
	a->inflight[slot].valid = 1;
	a->inflight_head++;
}
