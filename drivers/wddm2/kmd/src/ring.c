/*
 * Lumiere GPU — Primary Command Ring Allocator, Wrap Padding & Doorbell
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

NTSTATUS
ghci_ring_init(GHCI_ADAPTER *a)
{
	GHCI_RING *r = &a->ring;
	GHCI_DMA_BUF buf;
	int rc;

	if (!a->alloc_dma_fn)
		return STATUS_INVALID_PARAMETER;

	memset(&buf, 0, sizeof(buf));
	rc = a->alloc_dma_fn(a, GHCI_KMD_RING_BYTES, 64u, a->host_limit, &buf);
	if (rc != 0)
		return STATUS_NO_MEMORY;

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

	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_BASE_LO,
			  (uint32_t)(r->dma_pa & 0xFFFFFFFFu));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_BASE_HI,
			  (uint32_t)(r->dma_pa >> 32));
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_SIZE, r->size_bytes);
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_WPTR, 0);
	return STATUS_SUCCESS;
}

void
ghci_ring_fini(GHCI_ADAPTER *a)
{
	GHCI_RING *r = &a->ring;
	if (r->cpu_va && a->free_dma_fn) {
		GHCI_DMA_BUF buf;
		buf.cpu_va = r->cpu_va;
		buf.dma_pa = r->dma_pa;
		buf.size_bytes = r->size_bytes;
		a->free_dma_fn(a, &buf);
	}
	memset(r, 0, sizeof(*r));
}

static uint32_t
ghci_ring_free_dwords(uint32_t wptr, uint32_t rptr, uint32_t cap)
{
	if (wptr >= rptr)
		return (cap - 1u) - (wptr - rptr);
	return (rptr - wptr) - 1u;
}

uint32_t *
ghci_ring_begin_packet(GHCI_ADAPTER *a, uint32_t dwords)
{
	GHCI_RING *r = &a->ring;
	uint32_t cap = r->capacity_dwords;
	uint32_t tail;
	uint32_t needed;
	uint32_t spin;
	uint32_t *slot;

	if (dwords == 0 || dwords >= cap)
		return NULL;

	tail = cap - r->wptr;
	needed = (tail < dwords) ? (tail + dwords) : dwords;

	for (spin = 0; spin < 100000u; spin++) {
		r->cached_rptr = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_RING_RPTR);
		if (ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap) >= needed)
			break;
		GHCI_UDELAY(1);
	}
	if (ghci_ring_free_dwords(r->wptr, r->cached_rptr, cap) < needed)
		return NULL;

	/* Pad tail with CMD_NOP so the packet is never split across wrap */
	if (tail < dwords) {
		uint32_t i;
		r->cpu_va[r->wptr] = GHCI_MAKE_HEADER(GHCI_CMD_NOP, tail, 0);
		for (i = 1; i < tail; i++)
			r->cpu_va[r->wptr + i] = 0;
		r->wptr = 0;
		r->nop_pad_count++;
	}

	slot = &r->cpu_va[r->wptr];
	r->wptr = (r->wptr + dwords) % cap;
	return slot;
}

void
ghci_ring_commit(GHCI_ADAPTER *a)
{
	ghci_mem_barrier();
	GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_RING_WPTR, a->ring.wptr);
}

uint64_t
ghci_ring_completed_seq(GHCI_ADAPTER *a)
{
	volatile uint64_t *p = (volatile uint64_t *)a->fence_buf.cpu_va;
	if (!p)
		return a->ring.completed_hw_seq;
	a->ring.completed_hw_seq = *p;
	return a->ring.completed_hw_seq;
}

NTSTATUS
ghci_ring_emit_fence_and_wait(GHCI_ADAPTER *a, uint64_t *out_seq)
{
	uint64_t seq;
	uint32_t *pkt;
	GhciPktWriter w;
	uint32_t spin;

	seq = a->ring.next_hw_seq++;
	pkt = ghci_ring_begin_packet(a, sizeof(GhciCmdFence) / 4u);
	if (!pkt)
		return STATUS_TIMEOUT;

	ghci_pkt_writer_init(&w, pkt, sizeof(GhciCmdFence) / 4u);
	ghci_pkt_emit_fence(&w, a->fence_buf.dma_pa, seq,
			    GHCI_FENCE_FLAG_IRQ | GHCI_FENCE_FLAG_MEM_WRITE |
			    GHCI_FENCE_FLAG_HOST_FLUSH);
	ghci_ring_commit(a);

	for (spin = 0; spin < 1000000u; spin++) {
		if ((int64_t)(ghci_ring_completed_seq(a) - seq) >= 0) {
			if (out_seq)
				*out_seq = seq;
			return STATUS_SUCCESS;
		}
		GHCI_UDELAY(1);
	}
	return STATUS_TIMEOUT;
}
