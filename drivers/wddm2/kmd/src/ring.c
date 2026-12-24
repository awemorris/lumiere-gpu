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

/*
 * Waits at PASSIVE_LEVEL (WITHOUT holding ring.lock) until needed_dwords are
 * available in the primary ring, or until timeout / device fault (W-17).
 */
NTSTATUS
ghci_ring_wait_space(
	GHCI_ADAPTER *a,
	uint32_t needed_dwords)
{
	uint32_t cap;
	uint32_t waited_us = 0;

	if (a == NULL || a->ring.cpu_va == NULL)
		return STATUS_INVALID_PARAMETER;

	cap = a->ring.capacity_dwords;
	if (needed_dwords == 0 || needed_dwords >= cap)
		return STATUS_INVALID_PARAMETER;

	while (waited_us < 1000000u) {
		uint32_t status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		uint32_t rptr;
		uint32_t wptr;
		uint32_t free_dw;

		if ((status & GHCI_STATUS_FAULTED) != 0) {
			a->device_faulted = 1u;
			a->reset_required = 1u;
			return STATUS_DEVICE_HUNG;
		}

		ghci_lock_acquire(&a->ring.lock);
		wptr = a->ring.wptr;
		rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		a->ring.cached_rptr = rptr;
		free_dw = ghci_ring_free_dwords(wptr, rptr, cap);
		ghci_lock_release(&a->ring.lock);

		if (free_dw >= needed_dwords)
			return STATUS_SUCCESS;

		ghci_event_wait_us(&a->fence_event, 100u);
		waited_us += 100u;
	}

	a->reset_required = 1u;
	return STATUS_IO_TIMEOUT;
}

/*
 * Reserves contiguous dwords in the primary ring, padding the tail with
 * chained CMD_NOP packets (<= 255 dwords each) if wrap-around would split the
 * packet (W-11).
 */
uint32_t *
ghci_ring_begin_packet(
	GHCI_ADAPTER *a,
	uint32_t dwords)
{
	GHCI_RING *r;
	uint32_t cap;
	uint32_t tail;
	uint32_t needed;
	uint32_t free_dw;
	uint32_t spin;
	uint32_t *slot;

	if (a == NULL || a->ring.cpu_va == NULL)
		return NULL;

	r = &a->ring;
	cap = r->capacity_dwords;

	/* Rejects empty packets or packets that cannot fit in the ring. */
	if (dwords == 0 || dwords >= cap)
		return NULL;

	/* Computes contiguous space needed including any wrap NOP padding. */
	tail = cap - r->wptr;
	needed = (tail < dwords) ? (tail + dwords) : dwords;

	/* Fast path + bounded short poll for legacy single-threaded callers. */
	for (spin = 0; spin < 1000u; spin++) {
		uint32_t status = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((status & GHCI_STATUS_FAULTED) != 0) {
			a->device_faulted = 1u;
			a->reset_required = 1u;
			return NULL;
		}
		r->cached_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		free_dw = ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap);
		if (free_dw >= needed)
			break;
		GHCI_UDELAY(1);
	}

	free_dw = ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap);
	if (free_dw < needed)
		return NULL;

	/* Pads the ring tail with chained CMD_NOP (<= 255 dwords each, W-11). */
	if (tail < dwords)
		ghci_ring_pad_tail_locked(r, tail);

	slot = &r->cpu_va[r->wptr];
	r->wptr = (r->wptr + dwords) % cap;
	return slot;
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
 * Emits a fence packet (acquiring ring.lock ONLY while writing the packet and
 * ringing the doorbell) and waits at PASSIVE_LEVEL WITHOUT holding ring.lock,
 * using IRQ-signaled events instead of spinning at DISPATCH_LEVEL (W-17, W-48).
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
	uint32_t waited_us = 0;
	uint32_t limit_us;
	NTSTATUS st;

	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	if (a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	limit_us = (timeout_ms == 0) ? 1000000u : (timeout_ms * 1000u);

	/* Ensure space before acquiring ring.lock (PASSIVE_LEVEL wait). */
	st = ghci_ring_wait_space(a, (sizeof(GhciCmdFence) / 4u) * 2u);
	if (!NT_SUCCESS(st))
		return st;

	ghci_event_reset(&a->fence_event);

	/* Hold ring.lock ONLY for writing the packet and ringing WPTR doorbell. */
	ghci_lock_acquire(&a->ring.lock);
	pkt = ghci_ring_reserve_locked(a, sizeof(GhciCmdFence) / 4u);
	if (pkt == NULL) {
		ghci_lock_release(&a->ring.lock);
		a->reset_required = 1u;
		return STATUS_IO_TIMEOUT;
	}
	seq = a->ring.next_hw_seq++;

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
	ghci_pkt_emit_fence(&w,
			    a->fence_buf.dma_pa,
			    seq,
			    GHCI_FENCE_FLAG_IRQ |
			    GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* Wait WITHOUT ring.lock using IRQ event / sleep (W-17). */
	for (;;) {
		uint32_t hw_st;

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

		if (waited_us >= limit_us)
			break;

		ghci_event_wait_us(&a->fence_event, 100u);
		waited_us += 100u;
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
	return ghci_ring_emit_fence_and_wait_ms(a, 1000u, out_seq);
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
