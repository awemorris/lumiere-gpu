/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * VidSch submission, monitored fences, and TDR recovery.
 */

#ifndef GHCI_SCHED_H
#define GHCI_SCHED_H

#include "ghci_kmd.h"
#include "ghci_session.h"

NTSTATUS ghci_submit_virtual(GHCI_CONTEXT *ctx, uint64_t cmd_gpu_va, uint32_t cmd_dwords, uint32_t node_ordinal, uint64_t submission_fence_id);
NTSTATUS ghci_submit_virtual_inline(GHCI_CONTEXT *ctx, const uint32_t *cmd_dwords_buf, uint32_t cmd_dwords, uint32_t node_ordinal, uint64_t submission_fence_id);
NTSTATUS ghci_submit_flat(GHCI_CONTEXT *ctx, const uint32_t *cmd_dwords_buf, uint32_t cmd_dwords, uint32_t node_ordinal, uint64_t submission_fence_id);
NTSTATUS ghci_signal_monitored_fence(GHCI_CONTEXT *ctx, uint64_t fence_gpu_va, uint64_t value);
NTSTATUS ghci_wait_monitored_fence(GHCI_CONTEXT *ctx, uint64_t fence_gpu_va, uint64_t wait_value);
void ghci_process_irq_or_poll(GHCI_ADAPTER *a);

/* TDR and debug info. */
NTSTATUS ghci_tdr_reset_from_timeout(GHCI_ADAPTER *a);
NTSTATUS ghci_tdr_restart_from_timeout(GHCI_ADAPTER *a);
void ghci_tdr_collect_dbg_info(GHCI_ADAPTER *a, void *buf, uint32_t buf_bytes, uint32_t *out_written);

#endif /* GHCI_SCHED_H */
