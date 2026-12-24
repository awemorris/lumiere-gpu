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

#define GHCI_KMD_MAX_CAPS_DWORDS	GHCI_CAPS_V11_MAX_DWORDS
#define GHCI_KMD_RING_BYTES		(256u * 1024u)
#define GHCI_KMD_RING_DWORDS		(GHCI_KMD_RING_BYTES / 4u)
/* Max dwords accepted per inline/flat submission (fits in ring with wrap NOPs, W-37). */
#define GHCI_KMD_MAX_INLINE_DWORDS	(GHCI_KMD_RING_DWORDS / 2u)
#define GHCI_KMD_FAULT_LOG_CAP		128u
#define GHCI_KMD_DISP_EVENT_CAP		128u
#define GHCI_KMD_MAX_INFLIGHT_SEQ	256u

struct GHCI_ADAPTER;
struct GHCI_PROCESS_VM;
struct GHCI_SESSION_MGR;
struct GHCI_DISP_STATE;
struct GHCI_PT_ALLOC;

/*
 * Contiguous DMA buffer descriptor pairing CPU virtual and bus physical addresses.
 */
typedef struct GHCI_DMA_BUF {
	void *cpu_va;
	uint64_t dma_pa;
	uint32_t size_bytes;
	uint8_t is_vram;
} GHCI_DMA_BUF;

/*
 * Tracked intermediate page-table allocation for Session 0 (paging windows).
 */
typedef struct GHCI_S0_PT_NODE {
	GHCI_DMA_BUF buf;
	uint32_t freed_bytes;
	struct GHCI_S0_PT_NODE *next;
} GHCI_S0_PT_NODE;

/*
 * Zombie DMA allocation retained until CTRL.RESET after a wait timeout
 * (W-40, W-43, W-45 unified timeout policy).
 */
typedef struct GHCI_ZOMBIE_DMA_NODE {
	GHCI_DMA_BUF buf;
	struct GHCI_ZOMBIE_DMA_NODE *next;
} GHCI_ZOMBIE_DMA_NODE;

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
	uint32_t ghci_version;
	uint32_t boot_caps;
	uint32_t va_bits;
	uint32_t pa_bits;
	uint32_t flat_addr_bits;
	uint64_t vram_base;
	uint64_t vram_size;
	uint64_t fw_vram_base;
	uint64_t fw_vram_size;
	uint64_t host_limit;
	uint64_t effective_host_limit;
	uint64_t window_size;

	uint8_t is_v11;
	uint8_t cap_mmu;
	uint8_t cap_prot;
	uint8_t cap_mem;
	uint8_t cap_boot_disp;
	uint8_t cap_disp;
	uint8_t cap_blt;
	uint8_t cap_secondary_ring;
	uint8_t cap_sync2;
	uint8_t cap_protected_mem;
	uint8_t cap_disp_protected;
	uint8_t polled_mode;
	/* W-10 (Q-12a): Explicit admin opt-in required for unisolated flat user submit. */
	uint8_t allow_unsafe_flat;

	uint32_t caps_dwords[GHCI_KMD_MAX_CAPS_DWORDS];
	uint32_t caps_dwords_count;
	uint32_t ext_cap_feature2;
	uint32_t num_su;
	uint32_t l2_kb;
	uint32_t max_viewports;
	uint32_t max_fb_layers;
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
	GHCI_S0_PT_NODE *session0_pt_allocs; /* Session 0 intermediate PT pages */
	GHCI_DMA_BUF prot_table_buf;	/* PROT table when CAP_MMU==0 && CAP_PROT==1 */
	GHCI_DMA_BUF fault_log_ring;	/* GhciFaultRecord[GHCI_KMD_FAULT_LOG_CAP] */
	GHCI_DMA_BUF fault_log_comp;	/* 8B next_seq writeback */
	GHCI_DMA_BUF vm_comp_buf;	/* Scratch completion buffer for CMD_VM_MAP/UNMAP */
	GHCI_DMA_BUF ts_scratch_buf;	/* 64B host scratch for GHCI 1.0 timestamp drain (W-31) */

	/* Driver-owned VRAM carveout for MMU page tables when vram_size != 0 (§11.2). */
	uint64_t vram_pt_pool_base;
	uint64_t vram_pt_pool_size;
	uint32_t vram_pt_pool_pages;
	uint8_t *vram_pt_bitmap;
	GHCI_SPINLOCK pt_pool_lock;	/* Leaf lock for vram_pt_bitmap (W-39) */

	/* PASSIVE_LEVEL serialization & IRQ-signaled wait events (W-16, W-17, W-42, W-48). */
	GHCI_MUTEX paging_mutex;	/* Serializes VidMm paging transfers */
	GHCI_MUTEX vm_op_mutex;		/* Serializes vm_comp_buf and session HW ops */
	GHCI_EVENT fence_event;		/* Signaled on GHCI_IRQ_FENCE / fault */
	GHCI_EVENT disp_event;		/* Signaled on GHCI_IRQ_DISPLAY / fault */

	/* Subsystems. */
	struct GHCI_SESSION_MGR *session_mgr;
	struct GHCI_DISP_STATE *disp;

	/* Bounded FIFO fence tracking protected by inflight_lock (W-26). */
	GHCI_INFLIGHT_FENCE inflight[GHCI_KMD_MAX_INFLIGHT_SEQ];
	uint32_t inflight_head;
	uint32_t inflight_tail;
	uint32_t inflight_count;
	GHCI_SPINLOCK inflight_lock;

	/* Fault log ring sequence cursor (W-05). */
	uint64_t fault_log_setup_next_seq;
	uint64_t fault_log_next_seq;

	/* Unified hang/reset policy & zombie resources (W-40, W-43, W-45, W-31, W-33). */
	uint8_t hw_initialized;		/* 1 while ghci_hw_init() resources live (W-33) */
	uint8_t hw_running;		/* 1 once CTRL.RUN or CPFW_CTRL.RUN was set */
	uint8_t device_faulted;		/* 1 if STATUS.FAULTED latched */
	uint8_t reset_required;		/* 1 after timeout/hang; blocks reuse until reset */
	uint16_t active_session;	/* Last bound session ID for GHCI 1.0 rule 6 (W-31) */
	uint64_t s0_src_mapped_size;	/* Non-zero if Session 0 src window still mapped */
	uint64_t s0_dst_mapped_size;	/* Non-zero if Session 0 dst window still mapped */
	GHCI_ZOMBIE_DMA_NODE *zombie_dma_list;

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

/* Returns 1 when operating in flat-physical + local-VRAM mode (§3.2.0, §11.2). */
static inline uint8_t
ghci_adapter_is_flat_vram(
	const GHCI_ADAPTER *a)
{
	return (a != NULL && !a->cap_mmu && !a->cap_prot && a->vram_size != 0) ? 1u : 0u;
}

/* Returns 1 when hardware sessions (CMD_SESSION_OPEN / CMD_VM_MAP) exist. */
static inline uint8_t
ghci_adapter_has_sessions(
	const GHCI_ADAPTER *a)
{
	return (a != NULL && (a->cap_mmu || a->cap_prot)) ? 1u : 0u;
}

/*
 * Validates that [addr, addr + size) lies wholly inside a single contiguous
 * unit-reachable flat range (host memory OR usable local VRAM outside
 * MEM_FW_VRAM), never crossing the host/VRAM boundary or 2^max(VA_BITS, 32)
 * (§11.2, §13.3).
 */
static inline uint8_t
ghci_flat_span_valid(
	const GHCI_ADAPTER *a,
	uint64_t addr,
	uint64_t size)
{
	uint64_t end;
	uint64_t flat_max;
	uint64_t host_lim;

	if (a == NULL || size == 0)
		return 0u;
	if (addr > UINT64_MAX - size)
		return 0u;
	end = addr + size;

	if (a->flat_addr_bits >= 64u)
		flat_max = UINT64_MAX;
	else
		flat_max = (1ULL << a->flat_addr_bits);

	if (end > flat_max)
		return 0u;

	/* Check if span lies wholly in usable local VRAM (outside MEM_FW_VRAM). */
	if (a->vram_size != 0 && addr >= a->vram_base) {
		uint64_t vram_end = a->vram_base + a->vram_size;

		if (end > vram_end)
			return 0u;
		if (a->fw_vram_size != 0) {
			uint64_t fw_end = a->fw_vram_base + a->fw_vram_size;

			if (addr < fw_end && end > a->fw_vram_base)
				return 0u;
		}
		return 1u;
	}

	/* Otherwise span must lie wholly in host memory below effective_host_limit. */
	host_lim = a->effective_host_limit ? a->effective_host_limit : flat_max;
	if (end > host_lim)
		return 0u;

	/* Ensure host span does not overlap local VRAM if VRAM is present. */
	if (a->vram_size != 0) {
		uint64_t vram_end = a->vram_base + a->vram_size;

		if (addr < vram_end && end > a->vram_base)
			return 0u;
	}

	return 1u;
}

#endif /* GHCI_KMD_H */
