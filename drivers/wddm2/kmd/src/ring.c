/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Primary command ring allocator, chained CMD_NOP wrap padding, and doorbell.
 */

#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

static uint32_t ghci_ring_free_dwords(uint32_t wptr, uint32_t rptr, uint32_t cap);

/*
 * Allocates the primary command ring buffer and programs its MMIO registers.
 */
NTSTATUS
ghci_ring_init(
	GHCI_ADAPTER *a)
{
	GHCI_RING *r;
	GHCI_DMA_BUF buf;
	int rc;

	r = &a->ring;

	/* Requires a DMA allocator callback to back the command ring. */
	if (a->alloc_dma_fn == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Allocates 64-byte-aligned coherent DMA memory for the primary ring. */
	memset(&buf, 0, sizeof(buf));
	rc = a->alloc_dma_fn(a, GHCI_KMD_RING_BYTES, 64u, a->effective_host_limit, &buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

	/* Initializes the ring state and fence sequence counters. */
	memset(r, 0, sizeof(*r));
	r->cpu_va = (uint32_t *)buf.cpu_va;
	r->dma_pa = buf.dma_pa;
	r->size_bytes = buf.size_bytes;
	r->capacity_dwords = buf.size_bytes / 4u;
	r->wptr = 0;
	r->cached_rptr = 0;
	r->next_hw_seq = 1;
	r->completed_hw_seq = 0;
	ghci_lock_init(&r->lock);

	/* Programs the ring base address, size, and initial write pointer. */
	GHCI_MMIO_WRITE32(a->mmio_base,
			  GHCI_REG_RING_BASE_LO,
			  (uint32_t)(r->dma_pa & 0xFFFFFFFFu));
	GHCI_MMIO_WRITE32(a->mmio_base,
			  GHCI_REG_RING_BASE_HI,
			  (uint32_t)(r->dma_pa >> 32));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_SIZE, r->size_bytes);
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_WPTR, 0);

	/* Succeeded: primary command ring initialized. */
	return STATUS_SUCCESS;
}

/*
 * Frees the primary command ring DMA buffer and clears ring state.
 */
void
ghci_ring_fini(
	GHCI_ADAPTER *a)
{
	GHCI_RING *r;
	GHCI_DMA_BUF buf;

	r = &a->ring;

	/* Releases the ring DMA buffer if it was allocated. */
	if (r->cpu_va != NULL && a->free_dma_fn != NULL) {
		buf.cpu_va = r->cpu_va;
		buf.dma_pa = r->dma_pa;
		buf.size_bytes = r->size_bytes;
		buf.is_vram = 0u;
		a->free_dma_fn(a, &buf);
	}

	memset(r, 0, sizeof(*r));
}

/*
 * Pads [r->wptr, cap) with chained CMD_NOP packets, each <= 255 dwords so the
 * 8-bit header dwords field never truncates (spec §7.1, W-11).
 */
static void
ghci_ring_pad_tail_locked(
	GHCI_RING *r,
	uint32_t tail)
{
	uint32_t pos = r->wptr;
	uint32_t rem = tail;

	while (rem > 0u) {
		uint32_t chunk = (rem > 255u) ? 255u : rem;
		uint32_t i;

		r->cpu_va[pos] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, chunk, 0u);
		for (i = 1u; i < chunk; i++)
			r->cpu_va[pos + i] = 0u;

		pos += chunk;
		rem -= chunk;
		r->nop_pad_count++;
	}

	r->wptr = 0u;
}

/*
 * Non-blocking packet reservation when caller holds a->ring.lock (W-11, W-17).
 * Never spins at raised IRQL.
 */
uint32_t *
ghci_ring_reserve_locked(
	GHCI_ADAPTER *a,
	uint32_t dwords)
{
	GHCI_RING *r;
	uint32_t cap;
	uint32_t tail;
	uint32_t needed;
	uint32_t free_dw;
	uint32_t *slot;

	if (a == NULL || a->ring.cpu_va == NULL)
		return NULL;

	r = &a->ring;
	cap = r->capacity_dwords;

	if (dwords == 0 || dwords >= cap)
		return NULL;

	tail = cap - r->wptr;
	needed = (tail < dwords) ? (tail + dwords) : dwords;

	r->cached_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
	free_dw = ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap);
	if (free_dw < needed)
		return NULL;

	if (tail < dwords)
		ghci_ring_pad_tail_locked(r, tail);

	slot = &r->cpu_va[r->wptr];
	r->wptr = (r->wptr + dwords) % cap;
	return slot;
}

/* W-54(b): Progress-stall timeout strictly > 2 s WDT/TDR so per-session WDT
 * fault fires before driver escalates to whole-device reset. */
#define GHCI_RING_STALL_TIMEOUT_US	5000000ULL

/*
 * Acquires a->ring.lock atomically with >= needed_dwords guaranteed free
 * (retrying if concurrent producers race, W-53). Measures real monotonic time
 * and resets the stall deadline whenever RING_RPTR or completed_hw_seq advances
 * (W-54). On STATUS_SUCCESS returns WITH a->ring.lock HELD!
 */
NTSTATUS
ghci_ring_lock_with_space(
	GHCI_ADAPTER *a,
	uint32_t needed_dwords)
{
	uint32_t cap;
	uint64_t stall_start_us;
	uint32_t last_rptr;
	uint64_t last_comp;

	if (a == NULL || a->ring.cpu_va == NULL)
		return STATUS_INVALID_PARAMETER;

	cap = a->ring.capacity_dwords;
	if (needed_dwords == 0 || needed_dwords >= cap)
		return STATUS_INVALID_PARAMETER;

	stall_start_us = ghci_monotonic_us();
	last_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
	last_comp = ghci_ring_completed_seq(a);

	for (;;) {
		uint32_t snap = ghci_event_snapshot(&a->fence_event);
		uint32_t status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		uint32_t rptr;
		uint32_t free_dw;
		uint64_t comp;
		uint64_t now_us;

		if ((status & GHCI_STATUS_FAULTED) != 0) {
			a->device_faulted = 1u;
			a->reset_required = 1u;
			return STATUS_DEVICE_HUNG;
		}
		if (a->device_faulted || a->reset_required)
			return STATUS_DEVICE_HUNG;

		ghci_lock_acquire(&a->ring.lock);
		rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		a->ring.cached_rptr = rptr;
		free_dw = ghci_ring_free_dwords(a->ring.wptr, rptr, cap);
		if (free_dw >= needed_dwords)
			return STATUS_SUCCESS; /* Returns WITH a->ring.lock HELD */
		ghci_lock_release(&a->ring.lock);

		comp = ghci_ring_completed_seq(a);
		now_us = ghci_monotonic_us();
		if (rptr != last_rptr || comp != last_comp) {
			last_rptr = rptr;
			last_comp = comp;
			stall_start_us = now_us;
		}

		if (now_us - stall_start_us >= GHCI_RING_STALL_TIMEOUT_US) {
			a->reset_required = 1u;
			return STATUS_IO_TIMEOUT;
		}

		{
			uint64_t rem = GHCI_RING_STALL_TIMEOUT_US - (now_us - stall_start_us);
			uint32_t wait_us = (rem > 50000ULL) ? 50000u : (uint32_t)rem;

			ghci_event_wait_since_us(&a->fence_event, snap, wait_us);
		}
	}
}

/*
 * Waits at PASSIVE_LEVEL (WITHOUT holding ring.lock) until needed_dwords are
 * available in the primary ring, using real monotonic progress-stall timing
 * (W-17, W-54).
 */
NTSTATUS
ghci_ring_wait_space(
	GHCI_ADAPTER *a,
	uint32_t needed_dwords)
{
	NTSTATUS st = ghci_ring_lock_with_space(a, needed_dwords);
	if (NT_SUCCESS(st))
		ghci_lock_release(&a->ring.lock);
	return st;
}

/*
 * Flushes memory writes and rings the hardware WPTR doorbell.
 */
void
ghci_ring_commit(
	GHCI_ADAPTER *a)
{
	/* Orders packet writes before updating the hardware write pointer. */
	ghci_mem_barrier();
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_WPTR, a->ring.wptr);
}

/*
 * Reads the latest completed hardware fence sequence from the fence page.
 */
uint64_t
ghci_ring_completed_seq(
	GHCI_ADAPTER *a)
{
	volatile uint64_t *p;

	p = (volatile uint64_t *)a->fence_buf.cpu_va;

	/* Returns the cached sequence if no fence page is mapped. */
	if (p == NULL)
		return a->ring.completed_hw_seq;

	ghci_mem_barrier();
	a->ring.completed_hw_seq = *p;

	/* Succeeded: returns the latest observed hardware fence sequence. */
	return a->ring.completed_hw_seq;
}

/*
 * Emits a fence packet (acquiring ring.lock atomically with space via
 * ghci_ring_lock_with_space, W-53) and waits at PASSIVE_LEVEL WITHOUT holding
 * ring.lock, using real monotonic progress-based stall timeouts and per-waiter
 * generation-checked events (W-17, W-48, W-54).
 */
NTSTATUS
ghci_ring_emit_fence_and_wait_ms(
	GHCI_ADAPTER *a,
	uint32_t timeout_ms,
	uint64_t *out_seq)
{
	uint64_t seq;
	uint64_t comp;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t limit_us;
	uint64_t stall_start_us;
	uint32_t last_rptr;
	uint64_t last_comp;
	uint32_t fence_dw = sizeof(GhciCmdFence) / 4u;
	NTSTATUS st;

	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	if (a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	limit_us = (timeout_ms == 0) ? 2000000ULL : ((uint64_t)timeout_ms * 1000ULL);

	/* Acquire ring.lock ONLY once space is guaranteed under the lock (W-53). */
	for (;;) {
		st = ghci_ring_lock_with_space(a, fence_dw * 2u);
		if (!NT_SUCCESS(st))
			return st;
		pkt = ghci_ring_reserve_locked(a, fence_dw);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}

	seq = a->ring.next_hw_seq++;
	ghci_pkt_writer_init(&w, pkt, fence_dw);
	ghci_pkt_emit_fence(&w,
			    a->fence_buf.dma_pa,
			    seq,
			    GHCI_FENCE_FLAG_IRQ |
			    GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Wait WITHOUT ring.lock using real monotonic progress-stall timing (W-54). */
	stall_start_us = ghci_monotonic_us();
	last_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
	last_comp = ghci_ring_completed_seq(a);

	for (;;) {
		uint32_t snap = ghci_event_snapshot(&a->fence_event);
		uint32_t hw_st;
		uint32_t rptr;
		uint64_t now_us;

		comp = ghci_ring_completed_seq(a);
		if ((int64_t)(comp - seq) >= 0) {
			if (out_seq != NULL)
				*out_seq = seq;
			return STATUS_SUCCESS;
		}

		hw_st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((hw_st & GHCI_STATUS_FAULTED) != 0) {
			a->device_faulted = 1u;
			a->reset_required = 1u;
			return STATUS_DEVICE_HUNG;
		}

		rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		now_us = ghci_monotonic_us();
		if (rptr != last_rptr || comp != last_comp) {
			last_rptr = rptr;
			last_comp = comp;
			stall_start_us = now_us;
		}

		if (now_us - stall_start_us >= limit_us)
			break;

		{
			uint64_t rem = limit_us - (now_us - stall_start_us);
			uint32_t wait_us = (rem > 50000ULL) ? 50000u : (uint32_t)rem;

			ghci_event_wait_since_us(&a->fence_event, snap, wait_us);
		}
	}

	/* Unified timeout policy: escalate to reset; caller MUST NOT free/reuse HW resources. */
	a->reset_required = 1u;
	return STATUS_IO_TIMEOUT;
}

NTSTATUS
ghci_ring_emit_fence_and_wait(
	GHCI_ADAPTER *a,
	uint64_t *out_seq)
{
	return ghci_ring_emit_fence_and_wait_ms(a, 5000u, out_seq);
}

/* Computes available free dwords in a ring buffer of capacity cap. */
static uint32_t
ghci_ring_free_dwords(
	uint32_t wptr,
	uint32_t rptr,
	uint32_t cap)
{
	/* Leaves one sentinel dword unused to distinguish full from empty. */
	if (wptr >= rptr)
		return (cap - 1u) - (wptr - rptr);

	/* Succeeded: returns wrapped free dword count. */
	return (rptr - wptr) - 1u;
}
