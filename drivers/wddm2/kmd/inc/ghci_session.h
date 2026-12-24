/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Software session-slot virtualizer and shadow VMA manager.
 */

#ifndef GHCI_SESSION_H
#define GHCI_SESSION_H

#include "ghci_kmd.h"

/*
 * Coalesced virtual memory extent in a process's shadow VMA list.
 */
typedef struct GHCI_VMA_EXTENT {
	uint64_t gpu_va;
	uint64_t phys;
	uint64_t size;
	uint32_t vm_flags;		/* GHCI_VM_FLAG_* */
	struct GHCI_VMA_EXTENT *next;
} GHCI_VMA_EXTENT;

/*
 * Tracked page-table allocation belonging to an open hardware session.
 */
typedef struct GHCI_PT_ALLOC {
	GHCI_DMA_BUF buf;
	uint32_t freed_bytes;		/* UMA partial-reclaim tracker */
	struct GHCI_PT_ALLOC *next;
} GHCI_PT_ALLOC;

/*
 * Per-process virtual address space state, shadow VMA list, and LRU link.
 */
typedef struct GHCI_PROCESS_VM {
	uint16_t logical_session_id;	/* Stable 0x0001..0xFFFE */
	uint8_t hw_session_open;	/* 1 if currently open on HW/CP */
	uint8_t pinned;			/* 1 for DWM / compositor */
	uint8_t is_protected;		/* 1 for GHCI 1.1 protected session */
	uint8_t guilty_fault;		/* 1 if faulted; context must abort */
	uint8_t fault_close_pending;	/* 1 if HW session still needs CMD_SESSION_CLOSE (W-05) */
	uint8_t needs_cache_inval;	/* 1 after unmap: emit 4-cache barrier before reuse (W-28) */
	uint32_t submit_count;

	/* Authoritative shadow VMA extents, sorted by gpu_va. */
	GHCI_VMA_EXTENT *vma_head;
	uint32_t vma_count;

	/* Driver-allocated PT memory for this session when CAP_MMU == 1. */
	GHCI_DMA_BUF init_pt;
	GHCI_PT_ALLOC *pt_allocs;

	/* Intrusive LRU doubly-linked list when hw_session_open == 1. */
	struct GHCI_PROCESS_VM *lru_prev;
	struct GHCI_PROCESS_VM *lru_next;

	/* Registry of all live VMs. */
	struct GHCI_PROCESS_VM *all_next;
} GHCI_PROCESS_VM;

/*
 * Adapter-wide session slot virtualizer, LRU eviction list, and counters.
 */
typedef struct GHCI_SESSION_MGR {
	GHCI_ADAPTER *adapter;
	uint32_t max_sessions;
	uint32_t open_count;
	uint32_t live_vm_count;

	/* Counters for telemetry and unit tests. */
	uint64_t eviction_count;
	uint64_t replay_map_count;
	uint64_t session_open_count;
	uint64_t session_close_count;

	GHCI_PROCESS_VM *lru_head;	/* MRU */
	GHCI_PROCESS_VM *lru_tail;	/* LRU */
	GHCI_PROCESS_VM *all_vms;

	/* Simple 16-bit ID allocator cursor (0x0001..0xFFFE). */
	uint16_t next_id_cursor;
	GHCI_SPINLOCK lock;
} GHCI_SESSION_MGR;

NTSTATUS ghci_session_mgr_init(GHCI_ADAPTER *a);
void ghci_session_mgr_fini(GHCI_ADAPTER *a);

NTSTATUS ghci_vm_create(GHCI_ADAPTER *a, uint8_t pinned, GHCI_PROCESS_VM **out_vm);
NTSTATUS ghci_vm_create_ex(GHCI_ADAPTER *a, uint8_t pinned, uint8_t is_protected, GHCI_PROCESS_VM **out_vm);
void ghci_vm_destroy(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm);

/* Shadow VMA manipulation coalescing contiguous extents. */
NTSTATUS ghci_vm_map_range(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t phys, uint64_t size, uint32_t vm_flags);
NTSTATUS ghci_vm_unmap_range(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t size);

/* Resolves a GPU virtual address to a physical address. */
NTSTATUS ghci_vm_resolve_pa(GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t *out_pa);

/*
 * Acquires an open hardware session for vm, evicting an LRU victim if
 * open_count == max_sessions, then opening and replaying the shadow VMA.
 */
NTSTATUS ghci_acquire_hw_session(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm);
NTSTATUS ghci_acquire_hw_session_locked(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm);

/* Allocates PT memory, evicting LRU sessions under vm_op_mutex if pool is full (W-41). */
int ghci_pt_alloc_with_evict_locked(GHCI_ADAPTER *a, GHCI_PROCESS_VM *exclude_vm, uint32_t bytes, uint32_t align, GHCI_DMA_BUF *out);

/*
 * Marks vm guilty in IRQ/DPC context WITHOUT freeing PT pages or decrementing
 * open_count (W-05, W-40). Call ghci_session_reap_faulted() at PASSIVE_LEVEL
 * to emit CMD_SESSION_CLOSE + fence before releasing slot and PT pages.
 */
void ghci_session_handle_fault(GHCI_ADAPTER *a, uint16_t session_id);
NTSTATUS ghci_session_reap_faulted(GHCI_ADAPTER *a);
NTSTATUS ghci_session_reap_faulted_locked(GHCI_ADAPTER *a);

/* Marks all sessions closed after whole-device reset for lazy replay. */
void ghci_session_invalidate_all_hw(GHCI_ADAPTER *a);
void ghci_session_invalidate_all_hw_locked(GHCI_ADAPTER *a);

#endif /* GHCI_SESSION_H */
