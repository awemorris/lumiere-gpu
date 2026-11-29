/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Primary command ring allocator and doorbell interface.
 */

#ifndef GHCI_RING_H
#define GHCI_RING_H

#include "ghci_kmd.h"

NTSTATUS ghci_ring_init(GHCI_ADAPTER *a);
void ghci_ring_fini(GHCI_ADAPTER *a);

/*
 * Reserves contiguous dwords in the primary ring, padding the tail with
 * CMD_NOP if wrap-around would split the packet.  Returns a pointer to the
 * ring slot, or NULL if the ring is full or timed out.
 */
uint32_t *ghci_ring_begin_packet(GHCI_ADAPTER *a, uint32_t dwords);

/* Advances WPTR and rings the hardware doorbell. */
void ghci_ring_commit(GHCI_ADAPTER *a);

/* Emits a fence packet and waits synchronously for completion. */
NTSTATUS ghci_ring_emit_fence_and_wait(GHCI_ADAPTER *a, uint64_t *out_seq);

/* Polls and updates completed_hw_seq from the fence buffer. */
uint64_t ghci_ring_completed_seq(GHCI_ADAPTER *a);

#endif /* GHCI_RING_H */
