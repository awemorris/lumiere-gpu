/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x kernel-mode driver core structures.
 */

#ifndef GHCI_KMD_H
#define GHCI_KMD_H

#include "ghci_kmd_compat.h"
#include "ghci_regs.h"
#include "ghci_cmd.h"
#include "ghci_kmd_umd_iface.h"

#define GHCI_KMD_MAX_CAPS_DWORDS	GHCI_CAPS_STD_DWORDS
#define GHCI_KMD_RING_BYTES		(256u * 1024u)
#define GHCI_KMD_RING_DWORDS		(GHCI_KMD_RING_BYTES / 4u)
#define GHCI_KMD_FAULT_LOG_CAP		128u
#define GHCI_KMD_DISP_EVENT_CAP		128u
#define GHCI_KMD_MAX_INFLIGHT_SEQ	256u

struct GHCI_ADAPTER;
struct GHCI_PROCESS_VM;
struct GHCI_SESSION_MGR;
struct GHCI_DISP_STATE;

/*
 * Contiguous DMA buffer descriptor pairing CPU virtual and bus physical addresses.
 */
typedef struct GHCI_DMA_BUF {
	void *cpu_va;
	uint64_t dma_pa;
	uint32_t size_bytes;
} GHCI_DMA_BUF;

/*
 * In-flight ring fence record mapping a hardware sequence to a WDDM2 fence ID.
 */
typedef struct GHCI_INFLIGHT_FENCE {
	uint64_t hw_seq;
	uint32_t node_ordinal;
	uint64_t submission_fence_id;
	uint8_t valid;
} GHCI_INFLIGHT_FENCE;

/*
 * Primary kernel command ring state and synchronization lock.
 */
typedef struct GHCI_RING {
	uint32_t *cpu_va;
	uint64_t dma_pa;
	uint32_t size_bytes;
	uint32_t capacity_dwords;
	uint32_t wptr;
	uint32_t cached_rptr;
	uint64_t next_hw_seq;
	uint64_t completed_hw_seq;
	uint32_t nop_pad_count;
	GHCI_SPINLOCK lock;
} GHCI_RING;

/*
 * Per-adapter WDDM2 device extension holding BAR mappings, capabilities,
 * core DMA allocations, subsystems, and diagnostic counters.
 */
typedef struct GHCI_ADAPTER {
	volatile void *mmio_base;
	uint64_t mmio_bytes;
	volatile void *bar2_base;
	uint64_t bar2_bytes;

	/* Hardware capabilities from MMIO and CMD_QUERY_CAPS. */
	uint32_t boot_caps;
	uint32_t va_bits;
	uint32_t pa_bits;
	uint64_t vram_base;
	uint64_t vram_size;
	uint64_t fw_vram_base;
	uint64_t fw_vram_size;
	uint64_t host_limit;
	uint64_t window_size;

	uint8_t cap_mmu;
	uint8_t cap_prot;
	uint8_t cap_mem;
	uint8_t cap_boot_disp;
	uint8_t cap_disp;
	uint8_t cap_blt;
	uint8_t cap_secondary_ring;
	uint8_t polled_mode;

	uint32_t caps_dwords[GHCI_KMD_MAX_CAPS_DWORDS];
	uint32_t max_sessions;
	uint32_t effective_max_sessions;

	/* BOOT_DISP pre-OS framebuffer info. */
	uint8_t boot_fb_active;
	uint32_t boot_fb_format;
	uint32_t boot_fb_width;
	uint32_t boot_fb_height;
	uint32_t boot_fb_stride;
	uint64_t boot_fb_offset;

	/* MMU page-table memory requirements from CMD_VM_QUERY_PT_MEM. */
	GhciVmPtMemInfo pt_mem_info;

	/* Core DMA allocations. */
	GHCI_RING ring;
	GHCI_DMA_BUF fence_buf;		/* 4 KiB coherent fence page */
	GHCI_DMA_BUF caps_buf;		/* 4 KiB CMD_QUERY_CAPS output */
	GHCI_DMA_BUF pt_query_buf;	/* 4 KiB CMD_VM_QUERY_PT_MEM output */
	GHCI_DMA_BUF session0_pt;	/* Session 0 initial PT */
	GHCI_DMA_BUF prot_table_buf;	/* PROT table when CAP_MMU==0 && CAP_PROT==1 */
	GHCI_DMA_BUF fault_log_ring;	/* GhciFaultRecord[GHCI_KMD_FAULT_LOG_CAP] */
	GHCI_DMA_BUF fault_log_comp;	/* 8B next_seq writeback */
	GHCI_DMA_BUF vm_comp_buf;	/* Scratch completion buffer for CMD_VM_MAP/UNMAP */

	/* Subsystems. */
	struct GHCI_SESSION_MGR *session_mgr;
	struct GHCI_DISP_STATE *disp;

	/* Fence tracking. */
	GHCI_INFLIGHT_FENCE inflight[GHCI_KMD_MAX_INFLIGHT_SEQ];
	uint32_t inflight_head;

	/* Diagnostics and TDR. */
	uint32_t tdr_reset_count;
	uint32_t fault_count;
	uint32_t last_fault_info;
	uint16_t last_fault_session;
	uint64_t last_fault_addr;

	/* Host-test or DxgkCb DMA allocator and notification callbacks. */
	int (*alloc_dma_fn)(struct GHCI_ADAPTER *a, uint32_t bytes, uint32_t align, uint64_t max_pa, GHCI_DMA_BUF *out);
	void (*free_dma_fn)(struct GHCI_ADAPTER *a, GHCI_DMA_BUF *buf);
	void (*notify_dma_completed_fn)(struct GHCI_ADAPTER *a, uint32_t node, uint64_t fence_id);
	void (*notify_vsync_fn)(struct GHCI_ADAPTER *a, uint32_t display_id);
} GHCI_ADAPTER;

/*
 * Per-process WDDM2 device handle binding an adapter to a shadow VM.
 */
typedef struct GHCI_DEVICE {
	GHCI_ADAPTER *adapter;
	struct GHCI_PROCESS_VM *vm;
} GHCI_DEVICE;

/*
 * Per-engine WDDM2 submission context belonging to a GHCI_DEVICE.
 */
typedef struct GHCI_CONTEXT {
	GHCI_DEVICE *device;
	uint32_t node_ordinal;
	uint32_t engine_type;
	uint32_t priority;
	uint8_t invalidated;		/* Set on per-session fault */
} GHCI_CONTEXT;

#endif /* GHCI_KMD_H */
