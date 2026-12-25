/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * VidSch command submission and monitored fence signaling/waiting
 * (W-06, W-09, W-10, W-11, W-16, W-17, W-26, W-36, W-37).
 */

#include "ghci_sched.h"
#include "ghci_ring.h"
#include "ghci_vidmm.h"
#include "ghci_pkt_emit.h"

/*
 * Records an in-flight ring fence in the bounded FIFO protected by
 * a->inflight_lock (W-26). Retires already-completed head entries if full;
 * returns STATUS_DEVICE_BUSY instead of overwriting any live entry.
 */
static NTSTATUS
record_inflight_fence_checked(
	GHCI_ADAPTER *a,
	uint64_t hw_seq,
	uint32_t node_ordinal,
	uint64_t submission_fence_id)
{
	uint32_t slot;

	ghci_lock_acquire(&a->inflight_lock);
	if (a->inflight_count >= GHCI_KMD_MAX_INFLIGHT_SEQ) {
		ghci_lock_release(&a->inflight_lock);
		return STATUS_DEVICE_BUSY;
	}

	slot = a->inflight_head;
	a->inflight[slot].hw_seq = hw_seq;
	a->inflight[slot].node_ordinal = node_ordinal;
	a->inflight[slot].submission_fence_id = submission_fence_id;
	a->inflight[slot].valid = 1u;
	a->inflight_head = (a->inflight_head + 1u) % GHCI_KMD_MAX_INFLIGHT_SEQ;
	a->inflight_count++;
	ghci_lock_release(&a->inflight_lock);

	return STATUS_SUCCESS;
}

/* Pre-checks inflight FIFO capacity before mutating ring WPTR (W-26). */
static NTSTATUS
check_inflight_space(
	GHCI_ADAPTER *a)
{
	uint32_t full;

	ghci_lock_acquire(&a->inflight_lock);
	full = (a->inflight_count >= GHCI_KMD_MAX_INFLIGHT_SEQ) ? 1u : 0u;
	ghci_lock_release(&a->inflight_lock);

	return full ? STATUS_DEVICE_BUSY : STATUS_SUCCESS;
}

/*
 * Submits a secondary command buffer by GPUVA for a virtual-addressed context.
 * Holds a->vm_op_mutex across session residency + ring packet emit so the
 * session cannot be evicted before CMD_BIND_SESSION (W-16), and holds
 * a->ring.lock ONLY for the non-blocking packet write + doorbell (W-17).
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
	uint32_t need_dw;
	NTSTATUS st;

	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	if (ctx->invalidated || vm->guilty_fault || a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	if (cmd_dwords == 0)
		return STATUS_INVALID_PARAMETER;

	/* CMD_EXECUTE_COMMANDS (0x32) requires CAP_SECONDARY_RING (§7.2, W-06). */
	if (!a->cap_secondary_ring)
		return STATUS_NOT_SUPPORTED;

	/* Worst-case ring space: optional END_RP + BIND + optional BARRIER + EXEC + optional 2xTS + FENCE. */
	need_dw = 1u + (sizeof(GhciCmdBindSession) +
			sizeof(GhciCmdBarrier) +
			sizeof(GhciCmdExecuteCommands) +
			8u * 4u +
			sizeof(GhciCmdFence)) / 4u;

	ghci_mutex_acquire(&a->vm_op_mutex);

	st = ghci_acquire_hw_session_locked(a, vm);
	if (!NT_SUCCESS(st)) {
		ghci_mutex_release(&a->vm_op_mutex);
		return st;
	}

	/* W-53: Loop wait+reserve until space fits under ring.lock; never fault on contention. */
	for (;;) {
		uint32_t saved_wptr;
		uint64_t saved_seq;
		uint32_t saved_nop;
		uint16_t saved_sess;

		st = ghci_ring_lock_with_space(a, need_dw * 2u);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&a->vm_op_mutex);
			return st;
		}

		saved_wptr = a->ring.wptr;
		saved_seq = a->ring.next_hw_seq;
		saved_nop = a->ring.nop_pad_count;
		saved_sess = a->active_session;

		st = check_inflight_space(a);
		if (!NT_SUCCESS(st)) {
			ghci_lock_release(&a->ring.lock);
			ghci_mutex_release(&a->vm_op_mutex);
			return st;
		}

		/* W-31: GHCI 1.0 rule 6 (§16.1) — close any open RP before leaving client session. */
		if (!a->is_v11 && a->active_session != 0u) {
			pkt = ghci_ring_reserve_locked(a, 1u);
			if (pkt == NULL)
				goto retry_virt;
			ghci_pkt_writer_init(&w, pkt, 1u);
			ghci_pkt_emit_end_render_pass(&w);
		}

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL)
			goto retry_virt;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, vm->logical_session_id);
		a->active_session = vm->logical_session_id;

		/* W-28: Invalidate VA-tagged unit caches before reusing VA after unmap (§11.2). */
		if (vm->needs_cache_inval) {
			uint32_t stages = GHCI_STAGE_VF | GHCI_STAGE_VS | GHCI_STAGE_FS |
					  GHCI_STAGE_CS | GHCI_STAGE_ROP | GHCI_STAGE_BLT;
			if (a->is_v11)
				stages |= GHCI_STAGE_TCS | GHCI_STAGE_TES |
					  GHCI_STAGE_GS | GHCI_STAGE_MS;

			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBarrier) / 4u);
			if (pkt == NULL)
				goto retry_virt;
			ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBarrier) / 4u);
			ghci_pkt_emit_barrier(&w, stages, stages,
					      GHCI_BARRIER_FLAG_WAIT_IDLE |
					      GHCI_BARRIER_FLAG_INVAL_ICACHE |
					      GHCI_BARRIER_FLAG_INVAL_TEX |
					      GHCI_BARRIER_FLAG_INVAL_L1_DATA |
					      GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR);
		}

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdExecuteCommands) / 4u);
		if (pkt == NULL)
			goto retry_virt;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdExecuteCommands) / 4u);
		ghci_pkt_emit_execute_commands(&w, cmd_gpu_va, cmd_dwords);

		/* W-31 / N-4: GHCI 1.0 end-of-session BOTTOM (stage 2) + TOP (stage 0)
		 * timestamp drain (§10 l.2388) so faults latch before fence completion. */
		if (!a->is_v11 && a->ts_scratch_buf.dma_pa != 0) {
			pkt = ghci_ring_reserve_locked(a, 8u);
			if (pkt == NULL)
				goto retry_virt;
			ghci_pkt_writer_init(&w, pkt, 8u);
			ghci_pkt_emit_write_timestamp(&w, GHCI_TIMESTAMP_FLAG_HOST_PA,
						      a->ts_scratch_buf.dma_pa,
						      GHCI_TIMESTAMP_STAGE_BOTTOM);
			ghci_pkt_emit_write_timestamp(&w, GHCI_TIMESTAMP_FLAG_HOST_PA,
						      a->ts_scratch_buf.dma_pa + 8ULL,
						      GHCI_TIMESTAMP_STAGE_TOP);
		}

		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL)
			goto retry_virt;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		st = record_inflight_fence_checked(a, hw_seq, node_ordinal, submission_fence_id);
		if (!NT_SUCCESS(st)) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			a->active_session = saved_sess;
			ghci_lock_release(&a->ring.lock);
			ghci_mutex_release(&a->vm_op_mutex);
			return st;
		}

		vm->needs_cache_inval = 0u;
		vm->submit_count++;
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);
		break;

retry_virt:
		a->ring.wptr = saved_wptr;
		a->ring.next_hw_seq = saved_seq;
		a->ring.nop_pad_count = saved_nop;
		a->active_session = saved_sess;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_mutex_release(&a->vm_op_mutex);

	return STATUS_SUCCESS;
}

/*
 * Validates (strict per-opcode length/framing + RP balance, W-36) and submits
 * a bounded client command stream inline onto the primary ring (fallback when
 * CAP_MMU/CAP_PROT == 1 && CAP_SECONDARY_RING == 0, W-06, W-37).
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
	uint32_t need_dw;
	NTSTATUS st;

	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	if (ctx->invalidated || vm->guilty_fault || a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	if (cmd_dwords == 0 || cmd_dwords_buf == NULL)
		return STATUS_INVALID_PARAMETER;

	/* W-37: enforce hard inline size bound up front so ring space wait never deadlocks. */
	if (cmd_dwords > GHCI_KMD_MAX_INLINE_DWORDS)
		return STATUS_INVALID_PARAMETER;

	if (!ghci_adapter_has_sessions(a))
		return STATUS_INVALID_DEVICE_STATE;

	/* Copy into kernel memory FIRST to prevent TOCTOU before validation. */
	kbuf = (uint32_t *)ghci_kalloc((size_t)cmd_dwords * sizeof(uint32_t));
	if (kbuf == NULL)
		return STATUS_NO_MEMORY;
	memcpy(kbuf, cmd_dwords_buf, (size_t)cmd_dwords * sizeof(uint32_t));

	/* W-36: strict framing, exact per-opcode length, cap & RP validation. */
	st = ghci_validate_flat_packets_ex(a, kbuf, cmd_dwords);
	if (!NT_SUCCESS(st)) {
		ghci_kfree(kbuf);
		return st;
	}

	/* Worst-case ring space: optional END_RP + BIND + BARRIER + stream + 2xTS + FENCE + wrap NOP. */
	need_dw = cmd_dwords + 1u + (sizeof(GhciCmdBindSession) + sizeof(GhciCmdBarrier) +
				     8u * 4u + sizeof(GhciCmdFence)) / 4u + 256u;

	ghci_mutex_acquire(&a->vm_op_mutex);

	st = ghci_acquire_hw_session_locked(a, vm);
	if (!NT_SUCCESS(st)) {
		ghci_mutex_release(&a->vm_op_mutex);
		ghci_kfree(kbuf);
		return st;
	}

	/* W-53: Loop wait+reserve until stream fits under ring.lock. */
	for (;;) {
		uint32_t saved_wptr;
		uint64_t saved_seq;
		uint32_t saved_nop;
		uint16_t saved_sess;

		st = ghci_ring_lock_with_space(a, need_dw);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&a->vm_op_mutex);
			ghci_kfree(kbuf);
			return st;
		}

		saved_wptr = a->ring.wptr;
		saved_seq = a->ring.next_hw_seq;
		saved_nop = a->ring.nop_pad_count;
		saved_sess = a->active_session;

		st = check_inflight_space(a);
		if (!NT_SUCCESS(st)) {
			ghci_lock_release(&a->ring.lock);
			ghci_mutex_release(&a->vm_op_mutex);
			ghci_kfree(kbuf);
			return st;
		}

		if (!a->is_v11 && a->active_session != 0u) {
			pkt = ghci_ring_reserve_locked(a, 1u);
			if (pkt == NULL)
				goto retry_inline;
			ghci_pkt_writer_init(&w, pkt, 1u);
			ghci_pkt_emit_end_render_pass(&w);
		}

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL)
			goto retry_inline;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, vm->logical_session_id);
		a->active_session = vm->logical_session_id;

		if (vm->needs_cache_inval) {
			uint32_t stages = GHCI_STAGE_VF | GHCI_STAGE_VS | GHCI_STAGE_FS |
					  GHCI_STAGE_CS | GHCI_STAGE_ROP | GHCI_STAGE_BLT;
			if (a->is_v11)
				stages |= GHCI_STAGE_TCS | GHCI_STAGE_TES |
					  GHCI_STAGE_GS | GHCI_STAGE_MS;

			pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBarrier) / 4u);
			if (pkt == NULL)
				goto retry_inline;
			ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBarrier) / 4u);
			ghci_pkt_emit_barrier(&w, stages, stages,
					      GHCI_BARRIER_FLAG_WAIT_IDLE |
					      GHCI_BARRIER_FLAG_INVAL_ICACHE |
					      GHCI_BARRIER_FLAG_INVAL_TEX |
					      GHCI_BARRIER_FLAG_INVAL_L1_DATA |
					      GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR);
		}

		/* Emit packet by packet so wrap NOPs stay <= 255 dwords (W-11). */
		pos = 0;
		while (pos < cmd_dwords) {
			uint32_t pkt_dw = GHCI_HEADER_DWORDS(kbuf[pos]);

			pkt = ghci_ring_reserve_locked(a, pkt_dw);
			if (pkt == NULL)
				goto retry_inline;
			memcpy(pkt, &kbuf[pos], (size_t)pkt_dw * sizeof(uint32_t));
			pos += pkt_dw;
		}

		if (!a->is_v11 && a->ts_scratch_buf.dma_pa != 0) {
			pkt = ghci_ring_reserve_locked(a, 8u);
			if (pkt == NULL)
				goto retry_inline;
			ghci_pkt_writer_init(&w, pkt, 8u);
			ghci_pkt_emit_write_timestamp(&w, GHCI_TIMESTAMP_FLAG_HOST_PA,
						      a->ts_scratch_buf.dma_pa,
						      GHCI_TIMESTAMP_STAGE_BOTTOM);
			ghci_pkt_emit_write_timestamp(&w, GHCI_TIMESTAMP_FLAG_HOST_PA,
						      a->ts_scratch_buf.dma_pa + 8ULL,
						      GHCI_TIMESTAMP_STAGE_TOP);
		}

		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL)
			goto retry_inline;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		st = record_inflight_fence_checked(a, hw_seq, node_ordinal, submission_fence_id);
		if (!NT_SUCCESS(st)) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			a->active_session = saved_sess;
			ghci_lock_release(&a->ring.lock);
			ghci_mutex_release(&a->vm_op_mutex);
			ghci_kfree(kbuf);
			return st;
		}

		vm->needs_cache_inval = 0u;
		vm->submit_count++;
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);
		break;

retry_inline:
		a->ring.wptr = saved_wptr;
		a->ring.next_hw_seq = saved_seq;
		a->ring.nop_pad_count = saved_nop;
		a->active_session = saved_sess;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_mutex_release(&a->vm_op_mutex);
	ghci_kfree(kbuf);

	return STATUS_SUCCESS;
}

/*
 * Copies, validates, and submits bounded flat-mode command dwords under
 * Session 0 packet-by-packet (W-10, W-11, W-26, W-36, W-37).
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
	uint32_t *kbuf = NULL;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t hw_seq;
	uint32_t pos;
	uint32_t need_dw;
	NTSTATUS st;

	if (ctx == NULL || ctx->device == NULL || ctx->device->adapter == NULL)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;

	if (ctx->invalidated || a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	/* Flat submission is ONLY valid when hardware sessions (MMU/PROT) are absent (W-10). */
	if (ghci_adapter_has_sessions(a))
		return STATUS_INVALID_DEVICE_STATE;

	/*
	 * W-10 (Q-12a): Without hardware MMU or PROT, flat mode shares Session 0
	 * physical memory with the kernel. Reject untrusted user submissions by
	 * default unless explicitly enabled via a->allow_unsafe_flat.
	 */
	if (!a->allow_unsafe_flat)
		return STATUS_ACCESS_DENIED;

	/* W-37: enforce hard inline size bound up front. */
	if (cmd_dwords > GHCI_KMD_MAX_INLINE_DWORDS)
		return STATUS_INVALID_PARAMETER;

	if (cmd_dwords > 0) {
		if (cmd_dwords_buf == NULL)
			return STATUS_INVALID_PARAMETER;
		/* Copy to kernel buffer BEFORE validation to eliminate TOCTOU (W-10). */
		kbuf = (uint32_t *)ghci_kalloc((size_t)cmd_dwords * sizeof(uint32_t));
		if (kbuf == NULL)
			return STATUS_NO_MEMORY;
		memcpy(kbuf, cmd_dwords_buf, (size_t)cmd_dwords * sizeof(uint32_t));

		st = ghci_validate_flat_packets_ex(a, kbuf, cmd_dwords);
		if (!NT_SUCCESS(st)) {
			ghci_kfree(kbuf);
			return st;
		}
	}

	need_dw = cmd_dwords + (sizeof(GhciCmdBindSession) + sizeof(GhciCmdFence)) / 4u + 256u;

	/* W-53: Loop wait+reserve until stream fits under ring.lock. */
	for (;;) {
		uint32_t saved_wptr;
		uint64_t saved_seq;
		uint32_t saved_nop;

		st = ghci_ring_lock_with_space(a, need_dw);
		if (!NT_SUCCESS(st)) {
			ghci_kfree(kbuf);
			return st;
		}

		saved_wptr = a->ring.wptr;
		saved_seq = a->ring.next_hw_seq;
		saved_nop = a->ring.nop_pad_count;

		st = check_inflight_space(a);
		if (!NT_SUCCESS(st)) {
			ghci_lock_release(&a->ring.lock);
			ghci_kfree(kbuf);
			return st;
		}

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL)
			goto retry_flat;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, GHCI_SESSION_KERNEL);

		/* Emit validated stream packet-by-packet so wrap NOPs stay <= 255 dwords (W-11). */
		pos = 0;
		while (pos < cmd_dwords) {
			uint32_t pkt_dw = GHCI_HEADER_DWORDS(kbuf[pos]);

			pkt = ghci_ring_reserve_locked(a, pkt_dw);
			if (pkt == NULL)
				goto retry_flat;
			memcpy(pkt, &kbuf[pos], (size_t)pkt_dw * sizeof(uint32_t));
			pos += pkt_dw;
		}

		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL)
			goto retry_flat;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		st = record_inflight_fence_checked(a, hw_seq, node_ordinal, submission_fence_id);
		if (!NT_SUCCESS(st)) {
			a->ring.wptr = saved_wptr;
			a->ring.next_hw_seq = saved_seq;
			a->ring.nop_pad_count = saved_nop;
			ghci_lock_release(&a->ring.lock);
			ghci_kfree(kbuf);
			return st;
		}

		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);
		break;

retry_flat:
		a->ring.wptr = saved_wptr;
		a->ring.next_hw_seq = saved_seq;
		a->ring.nop_pad_count = saved_nop;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_kfree(kbuf);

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
	uint32_t need_dw;
	NTSTATUS st;

	if (ctx == NULL ||
	    ctx->device == NULL ||
	    ctx->device->adapter == NULL ||
	    ctx->device->vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if ((fence_gpu_va & 7ULL) != 0)
		return STATUS_INVALID_PARAMETER;

	a = ctx->device->adapter;
	vm = ctx->device->vm;

	if (ctx->invalidated || vm->guilty_fault || a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	need_dw = 1u + (sizeof(GhciCmdBindSession) +
			sizeof(GhciCmdWriteMem) +
			sizeof(GhciCmdFence)) / 4u;

	ghci_mutex_acquire(&a->vm_op_mutex);

	st = ghci_acquire_hw_session_locked(a, vm);
	if (!NT_SUCCESS(st)) {
		ghci_mutex_release(&a->vm_op_mutex);
		return st;
	}

	/* W-53 / W-31: Loop wait+reserve, close any open RP on GHCI 1.0 session switch,
	 * and maintain a->active_session consistently. */
	for (;;) {
		uint32_t saved_wptr;
		uint64_t saved_seq;
		uint32_t saved_nop;
		uint32_t saved_sess;

		st = ghci_ring_lock_with_space(a, need_dw * 2u);
		if (!NT_SUCCESS(st)) {
			ghci_mutex_release(&a->vm_op_mutex);
			return st;
		}

		saved_wptr = a->ring.wptr;
		saved_seq = a->ring.next_hw_seq;
		saved_nop = a->ring.nop_pad_count;
		saved_sess = a->active_session;

		if (!a->is_v11 && a->active_session != 0u) {
			pkt = ghci_ring_reserve_locked(a, 1u);
			if (pkt == NULL)
				goto retry_sig;
			ghci_pkt_writer_init(&w, pkt, 1u);
			ghci_pkt_emit_end_render_pass(&w);
		}

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdBindSession) / 4u);
		if (pkt == NULL)
			goto retry_sig;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdBindSession) / 4u);
		ghci_pkt_emit_bind_session(&w, vm->logical_session_id);
		a->active_session = vm->logical_session_id;

		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdWriteMem) / 4u);
		if (pkt == NULL)
			goto retry_sig;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdWriteMem) / 4u);
		ghci_pkt_emit_write_mem(&w,
					GHCI_WRITE_MEM_STAGE_BOTTOM |
					GHCI_WRITE_MEM_FLAG_64 |
					GHCI_WRITE_MEM_FLAG_FLUSH_CACHES,
					fence_gpu_va,
					value);

		hw_seq = a->ring.next_hw_seq++;
		pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFence) / 4u);
		if (pkt == NULL)
			goto retry_sig;
		ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
		ghci_pkt_emit_fence(&w,
				    a->fence_buf.dma_pa,
				    hw_seq,
				    GHCI_FENCE_FLAG_IRQ |
				    GHCI_FENCE_FLAG_MEM_WRITE |
				    GHCI_FENCE_FLAG_HOST_FLUSH);

		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);
		break;

retry_sig:
		a->ring.wptr = saved_wptr;
		a->ring.next_hw_seq = saved_seq;
		a->ring.nop_pad_count = saved_nop;
		a->active_session = saved_sess;
		ghci_lock_release(&a->ring.lock);
	}
	ghci_mutex_release(&a->vm_op_mutex);

	return STATUS_SUCCESS;
}

/*
 * W-09: Monitored-fence waits are NOT performed on the shared GHCI primary
 * ring (CMD_WAIT_FENCE 0x34 would stall all sessions on the single ring) and
 * must not silently fake success. Under WDDM 2.x VidSch, dxgkrnl gates
 * dependent submissions in the OS scheduler and KMD reports completions via
 * DXGK_INTERRUPT_MONITORED_FENCE_SIGNALED (wired in U-07).
 */
NTSTATUS
ghci_wait_monitored_fence(
	GHCI_CONTEXT *ctx,
	uint64_t fence_gpu_va,
	uint64_t wait_value)
{
	UNREFERENCED_PARAMETER(ctx);
	UNREFERENCED_PARAMETER(fence_gpu_va);
	UNREFERENCED_PARAMETER(wait_value);
	return STATUS_NOT_SUPPORTED;
}
