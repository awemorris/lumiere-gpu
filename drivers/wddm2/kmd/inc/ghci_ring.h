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

/* Non-blocking packet reservation when caller holds a->ring.lock (W-11, W-17). */
uint32_t *ghci_ring_reserve_locked(GHCI_ADAPTER *a, uint32_t dwords);

/*
 * Acquires a->ring.lock ONLY once needed_dwords are confirmed free under the
 * lock (eliminating check-then-lock contention races, W-53). Uses real-time
 * progress-based stall timeouts (W-54). On STATUS_SUCCESS returns WITH
 * a->ring.lock HELD; caller must release a->ring.lock.
 */
NTSTATUS ghci_ring_lock_with_space(GHCI_ADAPTER *a, uint32_t needed_dwords);

/* Waits at PASSIVE_LEVEL (WITHOUT ring.lock) until needed dwords are free. */
NTSTATUS ghci_ring_wait_space(GHCI_ADAPTER *a, uint32_t needed_dwords);

/* Advances WPTR and rings the hardware doorbell. */
void ghci_ring_commit(GHCI_ADAPTER *a);

/*
 * Emits a fence packet (taking ring.lock only for the write + doorbell) and
 * waits WITHOUT holding ring.lock using IRQ-signaled events (W-17).
 */
NTSTATUS ghci_ring_emit_fence_and_wait(GHCI_ADAPTER *a, uint64_t *out_seq);
NTSTATUS ghci_ring_emit_fence_and_wait_ms(GHCI_ADAPTER *a, uint32_t timeout_ms, uint64_t *out_seq);

/* Polls and updates completed_hw_seq from the fence buffer. */
uint64_t ghci_ring_completed_seq(GHCI_ADAPTER *a);

#endif /* GHCI_RING_H */
