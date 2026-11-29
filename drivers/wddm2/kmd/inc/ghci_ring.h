/*
 * Lumiere GPU — Primary Command Ring Allocator & Doorbell
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_RING_H
#define GHCI_RING_H

#include "ghci_kmd.h"

NTSTATUS ghci_ring_init(GHCI_ADAPTER *a);
void     ghci_ring_fini(GHCI_ADAPTER *a);

/*
 * Reserve contiguous dwords in the primary ring (padding tail with CMD_NOP
 * if wrap-around would split the packet). Returns pointer to ring slot, or
 * NULL if ring is full / timeout.
 */
uint32_t *ghci_ring_begin_packet(GHCI_ADAPTER *a, uint32_t dwords);

/* Advance WPTR and ring the hardware doorbell */
void      ghci_ring_commit(GHCI_ADAPTER *a);

/* Emit a fence packet and wait synchronously for completion (used at init/reset) */
NTSTATUS  ghci_ring_emit_fence_and_wait(GHCI_ADAPTER *a, uint64_t *out_seq);

/* Poll/update completed_hw_seq from fence_buf */
uint64_t  ghci_ring_completed_seq(GHCI_ADAPTER *a);

#endif /* GHCI_RING_H */
