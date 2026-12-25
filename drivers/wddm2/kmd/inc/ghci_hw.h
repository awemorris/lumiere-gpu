/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Hardware initialization, reset, and register helpers.
 */

#ifndef GHCI_HW_H
#define GHCI_HW_H

#include "ghci_kmd.h"

NTSTATUS ghci_hw_init(GHCI_ADAPTER *a);
void ghci_hw_fini(GHCI_ADAPTER *a);
NTSTATUS ghci_hw_reset_and_reinit(GHCI_ADAPTER *a);
void ghci_hw_halt_cp_best_effort(GHCI_ADAPTER *a);
void ghci_hw_close_boot_window(GHCI_ADAPTER *a);
void ghci_hw_fill_umd_adapter_info(const GHCI_ADAPTER *a, GhciUmdAdapterInfo *out);
int ghci_pt_alloc_mem(GHCI_ADAPTER *a, uint32_t bytes, uint32_t align, GHCI_DMA_BUF *out);
void ghci_pt_free_mem(GHCI_ADAPTER *a, GHCI_DMA_BUF *buf);
void ghci_pt_free_vram_range(GHCI_ADAPTER *a, uint64_t pa, uint32_t bytes);
void ghci_s0_free_pt_allocs(GHCI_ADAPTER *a);
void ghci_s0_reclaim_pt_range(GHCI_ADAPTER *a, uint64_t pa, uint32_t bytes);
void ghci_adapter_defer_zombie_dma(GHCI_ADAPTER *a, const GHCI_DMA_BUF *buf);
void ghci_adapter_free_zombies(GHCI_ADAPTER *a);

/* Reads the 16-bit fault session ID from GHCI_REG_FAULT_SESSION. */
static inline uint16_t
ghci_hw_read_fault_session(
	const GHCI_ADAPTER *a)
{
	uint32_t v;

	/* Reads the canonical fault-session register. */
	v = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_SESSION);

	/* Succeeded: returns the faulted session ID. */
	return (uint16_t)GHCI_FAULT_SESSION_ID(v);
}

/* Reads the active hardware session count from GHCI_REG_SESSION_ACTIVE. */
static inline uint16_t
ghci_hw_read_session_active_count(
	const GHCI_ADAPTER *a)
{
	uint32_t v;

	/* Reads the active session count register. */
	v = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_SESSION_ACTIVE);

	/* Succeeded: returns the active session count. */
	return (uint16_t)GHCI_SESSION_ACTIVE_COUNT(v);
}

#endif /* GHCI_HW_H */
