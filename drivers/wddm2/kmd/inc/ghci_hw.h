/*
 * Lumiere GPU — Hardware Initialization, Reset & Register Helpers
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_HW_H
#define GHCI_HW_H

#include "ghci_kmd.h"

NTSTATUS ghci_hw_init(GHCI_ADAPTER *a);
void     ghci_hw_fini(GHCI_ADAPTER *a);
NTSTATUS ghci_hw_reset_and_reinit(GHCI_ADAPTER *a);
void     ghci_hw_close_boot_window(GHCI_ADAPTER *a);
void     ghci_hw_fill_umd_adapter_info(const GHCI_ADAPTER *a,
				       GhciUmdAdapterInfo *out);

/* Read 16-bit fault session from canonical GHCI_REG_FAULT_SESSION (0x05C) */
static inline uint16_t
ghci_hw_read_fault_session(const GHCI_ADAPTER *a)
{
	uint32_t v = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_FAULT_SESSION);
	return (uint16_t)GHCI_FAULT_SESSION_ID(v);
}

static inline uint16_t
ghci_hw_read_session_active_count(const GHCI_ADAPTER *a)
{
	uint32_t v = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_SESSION_ACTIVE);
	return (uint16_t)GHCI_SESSION_ACTIVE_COUNT(v);
}

#endif /* GHCI_HW_H */
