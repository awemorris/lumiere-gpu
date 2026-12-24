/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Primary command ring allocator, wrap padding, and doorbell.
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
		a->free_dma_fn(a, &buf);
	}

	memset(r, 0, sizeof(*r));
}

/*
 * Reserves contiguous dwords in the primary ring, padding the tail with
 * CMD_NOP if wrap-around would split the packet.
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
	uint32_t i;
	uint32_t *slot;

	r = &a->ring;
	cap = r->capacity_dwords;

	/* Rejects empty packets or packets that cannot fit in the ring. */
	if (dwords == 0 || dwords >= cap)
		return NULL;

	/* Computes contiguous space needed including any wrap NOP padding. */
	tail = cap - r->wptr;
	needed = dwords;
	if (tail < dwords)
		needed = tail + dwords;

	/* Polls RPTR until enough ring space becomes available. */
	for (spin = 0; spin < 100000u; spin++) {
		r->cached_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		free_dw = ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap);
		if (free_dw >= needed)
			break;

		GHCI_UDELAY(1);
	}

	/* Fails if the ring remained full after the polling timeout. */
	free_dw = ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap);
	if (free_dw < needed)
		return NULL;

	/* Pads the ring tail with CMD_NOP so the packet never splits across wrap. */
	if (tail < dwords) {
		r->cpu_va[r->wptr] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, tail, 0);
		for (i = 1; i < tail; i++)
			r->cpu_va[r->wptr + i] = 0;

		r->wptr = 0;
		r->nop_pad_count++;
	}

	/* Reserves the packet slot and advances the write pointer. */
	slot = &r->cpu_va[r->wptr];
	r->wptr = (r->wptr + dwords) % cap;

	/* Succeeded: returns the contiguous ring slot. */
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

	a->ring.completed_hw_seq = *p;

	/* Succeeded: returns the latest observed hardware fence sequence. */
	return a->ring.completed_hw_seq;
}

/*
 * Emits a fence packet on the primary ring and waits synchronously for it.
 */
NTSTATUS
ghci_ring_emit_fence_and_wait(
	GHCI_ADAPTER *a,
	uint64_t *out_seq)
{
	uint64_t seq;
	uint64_t comp;
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t spin;

	/* Reserves a fence packet and assigns the next hardware sequence number. */
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
	if (pkt == NULL)
		return STATUS_IO_TIMEOUT;
	seq = a->ring.next_hw_seq++;

	/* Emits the fence writeback packet and rings the doorbell. */
	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
	ghci_pkt_emit_fence(&w,
			    a->fence_buf.dma_pa,
			    seq,
			    GHCI_FENCE_FLAG_IRQ |
			    GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);
	ghci_ring_commit(a);

	/* Polls the fence page until the hardware reaches seq or times out. */
	for (spin = 0; spin < 1000000u; spin++) {
		comp = ghci_ring_completed_seq(a);
		if ((int64_t)(comp - seq) >= 0) {
			if (out_seq != NULL)
				*out_seq = seq;

			/* Succeeded: fence observed in memory. */
			return STATUS_SUCCESS;
		}

		GHCI_UDELAY(1);
	}

	/* Timed out waiting for the hardware fence writeback. */
	return STATUS_IO_TIMEOUT;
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
