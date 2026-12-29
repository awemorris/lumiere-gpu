/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_drv.h: the Linux DRM driver for GHCI 1.0 GPUs (ghci.md).  The
 * driver owns the one command ring (ghci.md 6) and gives user space buffer
 * objects, VMs and job submission through include/uapi/drm/ghci_drm.h.
 * The bus that holds the GPU (PCI in ghci_pci.c, the device tree in
 * ghci_platform.c) is reached through struct ghci_bus_ops.
 */

#ifndef GHCI_DRV_H
#define GHCI_DRV_H

#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-fence.h>
#include <linux/dma-mapping.h>
#include <linux/hrtimer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/kref.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pm.h>
#include <linux/rbtree.h>
#include <linux/spinlock.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/xarray.h>

#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_file.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_mm.h>
#include <drm/drm_modes.h>
#include <drm/drm_simple_kms_helper.h>
#include <drm/gpu_scheduler.h>

#include "ghci_cmd.h"
#include "ghci_regs.h"
#include "ghci_dc.h"
#include "ghci_pm_calc.h"

#include "include/uapi/drm/ghci_drm.h"

#define GHCI_DRIVER_DESC	"GHCI 1.0/1.1 GPU"
#define GHCI_DRIVER_DATE	"20261225"
#define GHCI_DRIVER_MAJOR	1
#define GHCI_DRIVER_MINOR	2

/* The register window GHCI 1.0 uses: page 0 and the capability list. */
#define GHCI_WINDOW_BYTES	0x400u

/* The ring: a power of two between 4 KiB and 16 MiB (ghci.md 6.1). */
#define GHCI_RING_BYTES_MIN	(4u << 10)
#define GHCI_RING_BYTES_MAX	(16u << 20)
#define GHCI_RING_BYTES		(256u << 10)

/* Word 0 of the capability block, "GCAP" (ghci.md 3.2.5). */
#define GHCI_CAPS_MAGIC		0x50414347u

/* Scratch DMA page for CMD_VM_QUERY_PT_MEM & 1.0 timestamp fence. */
#define GHCI_CP_HEAP_BYTES	PAGE_SIZE

/* First GPU virtual address user space may bind (64 KiB guard at VA 0). */
#define GHCI_VA_START		0x10000ull

/* Hardware sessions: 0 is reserved for the kernel, 1..15 for clients. */
#define GHCI_MAX_CLIENT_SESSIONS	15u
#define GHCI_TOTAL_SESSIONS		16u

/* The command chunks of one job, and the dwords of one chunk. */
#define GHCI_MAX_CHUNKS		64u
#define GHCI_MAX_CHUNK_DWORDS	(1u << 20)
/* per-VM cap on queued kernel-copied inline command bytes (4 MiB). */
#define GHCI_MAX_VM_INLINE_BYTES	(4u << 20)

struct ghci_vm;
struct ghci_device;

/* What differs between the buses a GPU sits on. */
struct ghci_bus_ops {
	/* Turns bus mastering on or off; NULL where the bus has no switch. */
	void (*set_master)(struct ghci_device *gdev, bool on);
	/* Resets the GPU before its first access; may be NULL. */
	int (*reset)(struct ghci_device *gdev);
	/* The PCI IDs user space is told, zero where the bus has none. */
	void (*identify)(struct ghci_device *gdev, u32 *vendor, u32 *device);
	/* Removes conflicting firmware framebuffers; NULL on non-PCI buses. */
	int (*remove_conflicting_fb)(struct ghci_device *gdev);
};

struct ghci_hw_fence {
	struct dma_fence base;
	struct list_head node;
	u64 seq;
	bool completed;
	bool requires_reset;
};

struct ghci_device {
	struct drm_device drm;
	struct device *dev;
	const struct ghci_bus_ops *bus;
	void __iomem *mmio;

	/* From the register window, before the ring runs. */
	u32 version;
	u32 boot_caps;
	bool is_v11;
	u32 va_bits;
	u32 pa_bits;
	u32 flat_addr_bits;	/* max(va_bits, 32) for flat Category-1 range */
	u32 mem_regs;		/* offset of the MEM capability, 0 if none */
	u32 prot_regs;		/* offset of the PROT capability, 0 if none */
	u32 disp2_regs;		/* offset of the DISP2 capability, 0 if none */
	u64 local_base;
	u64 local_size;
	u64 fw_local_base;
	u64 fw_local_size;
	u64 host_limit;
	unsigned int dma_bits;

	/* MMU virtual address space range (0 when flat). */
	u64 va_start;
	u64 va_end;

	/* The capability block CMD_QUERY_CAPS wrote (ghci-1.1.md §3.2.5). */
	u32 caps[GHCI_CAPS_V11_MAX_DWORDS];
	u32 caps_dwords;
	u32 caps_bytes;
	u32 ext_cap_feature2;
	struct debugfs_blob_wrapper caps_blob;

	/* The waits the watchdog period sets (ghci.md 10). */
	u32 wdt_cycles;
	u32 halt_wait_ms;
	u32 reset_wait_ms;

	/* The ring, which only the kernel writes (ghci.md 6). */
	struct mutex ring_lock;
	__le32 *ring;
	dma_addr_t ring_dma;
	u32 ring_bytes;
	u32 ring_dwords;
	u32 wptr;
	u32 active_session;

	/* The fence page: the 64-bit sequence CMD_FENCE writes (ghci.md 9.1). */
	__le64 *fence;
	dma_addr_t fence_dma;
	u64 fence_emitted;
	wait_queue_head_t fence_wq;

	/* Hardware dma_fence tracking and polled completion. */
	spinlock_t fence_lock;
	struct list_head pending_fences;
	u64 fence_context;
	struct hrtimer poll_timer;
	bool poll_running;		/* KMS-2: timer armed or in callback */
	bool poll_requested;		/* KMS-2: kick arrived while callback running */
	bool poll_stopped;		/* KMS-2: suppressed during recover/fini */

	/* GPU scheduler and reset/fault recovery. */
	struct drm_gpu_scheduler sched;
	struct workqueue_struct *submit_wq;
	struct work_struct fault_work;
	struct mutex reset_lock;
	atomic64_t reset_epoch;
	atomic64_t force_reset_epoch;	/* epoch-tagged reset request (-1 = none) */
	bool in_recovery;		/* true while ghci_recover stops/resets */
	bool sched_ready;

	/* Client session allocation (1..max_client_sessions) for MMU devices. */
	struct mutex session_lock;
	unsigned long session_bitmap;
	u32 max_client_sessions;
	struct ghci_vm *sessions[GHCI_TOTAL_SESSIONS];

	/* All open VMs, so sched_fini can tear down entities safely, plus
	 * zombie VMs and timed-out temp unmap buffers awaiting CTRL.RESET. */
	struct mutex vm_list_lock;
	struct list_head vm_list;
	struct list_head zombie_vm_list;
	struct list_head zombie_comp_bufs;	/* (d) */

	/* The buffer CMD_QUERY_CAPS writes. */
	void *caps_buf;
	dma_addr_t caps_dma;

	/* CP_HEAP and MMU/PROT PT & VRAM management. */
	void *cp_heap;
	dma_addr_t cp_heap_dma;
	struct mutex vm_comp_lock;	/* serializes vm_comp_buf across fence waits */
	void *vm_comp_buf;
	dma_addr_t vm_comp_dma;
	void *prot_table;
	dma_addr_t prot_table_dma;
	u32 prot_table_bytes;
#define GHCI_FAULT_RING_ENTRIES	64u

	GhciFaultRecord *fault_ring;
	dma_addr_t fault_ring_dma;
	u64 fault_setup_seq;
	u64 fault_seq;
	u32 init_pt_bytes;
	u32 init_pt_align;
	u32 table_page_bytes;
	u32 table_page_align;
	u64 mmu_root_pt_pa;
	u32 mmu_root_pt_bytes;
	struct drm_mm vram_mm;
	struct drm_mm_node fw_vram_node;
	bool vram_mm_init;
	bool fw_vram_reserved;
	struct mutex vram_lock;
	struct mutex vram_clear_lock;
	struct mutex pt_lock;
	struct list_head pt_pages;

	/* Interrupt, or polling when the function has none. */
	bool polled;
	int irq;
	u32 irq_mask;

	/* Display state (DSQ multi-DC, §13.2). */
	bool has_display;
	bool disp_fini_done;
	bool kms_ready;
	u32 display_count;
	struct ghci_dc *dcs;
	struct ghci_dsq_use dsq_use;
	u8 disp_restore_fails;
	struct llist_head scan_free;
	struct work_struct scan_free_work;

	/* Suspend/resume state and VRAM backup tracking. */
	struct notifier_block pm_nb;
	bool pm_nb_registered;
	struct mutex pm_backup_lock;
	struct list_head pm_backups;
	bool pm_backed_up;
	int pm_prepare_err;
	u32 pm_saved_irq_en;
	u32 pm_saved_ring_lo;
	u32 pm_saved_ring_hi;

	bool hw_configured;
	bool reset_failed;
	bool running;
};

static inline struct ghci_device *to_ghci(struct drm_device *drm)
{
	return container_of(drm, struct ghci_device, drm);
}

/* What one open DRM file owns. */
struct ghci_file {
	struct ghci_device *gdev;
	struct xarray vms;
};

struct ghci_vm {
	struct kref refcount;
	struct ghci_device *gdev;
	struct list_head dev_node;
	u32 id;
	u32 session_id;		/* 1..15 on MMU/PROT, 0 on flat */
	u32 state;		/* enum drm_ghci_vm_state */
	bool protected;		/* GHCI 1.1 CAP2_PROTECTED_MEMORY */
	bool destroyed;
	bool entity_destroyed;
	bool session_closed;
	bool needs_cache_inval;	/* unmap occurred; emit 4-cache barrier */
	u64 min_fault_seq;	/* ignore older ATG1 fault records */
	struct mutex submit_lock; /* serializes job arm/push vs entity destroy */
	struct mutex lock;	/* protects vma_root */
	struct rb_root vma_root;
	struct drm_sched_entity entity;
	atomic64_t inline_queued_bytes;	/* queued kernel inline copy cap */
	u64 init_pt_pa;
	u32 init_pt_bytes;
};

struct ghci_bo {
	struct drm_gem_shmem_object base;
	u32 flags;		/* DRM_GHCI_BO_* */
	/* Flat or scanout: the bus address of byte 0, once mapped. */
	bool is_dma;
	bool is_vram;
	struct drm_mm_node vram_node;
	void *dma_vaddr;
	dma_addr_t dma_addr;
	struct sg_table *dma_sgt;
	bool gpu_mapped;
	u64 gpu_addr;
	/* Protected-mapping tracking, serialized by bo->lock. */
	u32 prot_maps;
	u32 unprot_maps;
	struct mutex lock;
};

static inline struct ghci_bo *to_ghci_bo(struct drm_gem_object *obj)
{
	return container_of(to_drm_gem_shmem_obj(obj), struct ghci_bo, base);
}

struct ghci_submit_chunk {
	u64 addr;
	u32 dwords;
	u32 *kbuf;		/* flat mode kernel copy */
};

struct ghci_vm_map_seg {
	u64 va;
	u64 phys;
	u64 len;
};

struct ghci_pt_chunk {
	u64 pa;
	u32 bytes;
};

struct ghci_pt_reserve {
	struct ghci_pt_chunk *chunks;
	u32 count;
	u32 cur;
};

struct ghci_unmap_buf {
	void *cpu;
	dma_addr_t dma;
	u32 bytes;
	struct ghci_zombie_comp_buf *zombie;
};

struct ghci_vm_bind_op_exec {
	u32 op;
	u32 vm_flags;		/* GHCI_VM_FLAG_* */
	u64 va;
	u64 size;
	u32 num_segs;
	bool map_ref_held;
	struct ghci_vm_map_seg *segs;
};

enum ghci_job_type {
	GHCI_JOB_SUBMIT = 0,
	GHCI_JOB_VM_BIND = 1,
};

struct ghci_job {
	struct drm_sched_job base;
	struct ghci_device *gdev;
	struct ghci_vm *vm;
	enum ghci_job_type type;
	struct ghci_hw_fence *hw_fence;	/* KMS-3: pre-allocated before run_job() */

	/* Referenced GEM objects kept alive until free_job(). */
	struct drm_gem_object **bos;
	u32 num_bos;

	/* Submit payload. */
	struct ghci_submit_chunk *chunks;
	u32 num_chunks;
	size_t inline_bytes;

	/* VM bind payload. */
	struct ghci_vm_bind_op_exec *bind_ops;
	u32 num_bind_ops;
	bool bind_committed;
	bool bind_failed;
	struct ghci_vma **prealloc_vmas;
	u32 num_prealloc_vmas;
	struct ghci_pt_reserve pt_res;		/* pre-allocated PT pages */
	struct ghci_unmap_buf unmap_buf;	/* pre-allocated >4K unmap comp */
	struct list_head added_vmas;
	struct list_head unref_vmas;
};

static inline struct ghci_job *to_ghci_job(struct drm_sched_job *s_job)
{
	return container_of(s_job, struct ghci_job, base);
}

static inline u32 ghci_read(struct ghci_device *gdev, u32 reg)
{
	return readl(gdev->mmio + reg);
}

static inline void ghci_write(struct ghci_device *gdev, u32 reg, u32 value)
{
	writel(value, gdev->mmio + reg);
}

static inline void ghci_set_master(struct ghci_device *gdev, bool on)
{
	if (gdev->bus->set_master)
		gdev->bus->set_master(gdev, on);
}

static inline bool ghci_has_walker(const struct ghci_device *gdev)
{
	return !!(gdev->boot_caps & GHCI_BOOT_CAP_MMU);
}

static inline bool ghci_has_prot(const struct ghci_device *gdev)
{
	return !!(gdev->boot_caps & GHCI_BOOT_CAP_PROT);
}

static inline bool ghci_has_sessions(const struct ghci_device *gdev)
{
	return ghci_has_walker(gdev) || ghci_has_prot(gdev);
}

static inline bool ghci_is_flat_vram(const struct ghci_device *gdev)
{
	return !ghci_has_walker(gdev) && !ghci_has_prot(gdev) &&
	       gdev->local_size != 0;
}

static inline bool ghci_is_v11(const struct ghci_device *gdev)
{
	return gdev->is_v11;
}

static inline u32 ghci_caps_word(const struct ghci_device *gdev, unsigned int w)
{
	u32 limit = gdev->caps_dwords ? gdev->caps_dwords : GHCI_CAPS_V11_MAX_DWORDS;

	return w < limit ? gdev->caps[w] : 0;
}

static inline bool ghci_has_secondary_ring(const struct ghci_device *gdev)
{
	return !!(ghci_caps_word(gdev, GHCI_CAPS_WORD_DEVICE_CAPS) &
		  GHCI_DEV_CAP_SECONDARY_RING);
}

static inline bool ghci_use_secondary_ring(const struct ghci_device *gdev)
{
	return ghci_has_walker(gdev) && ghci_has_secondary_ring(gdev);
}

/*
 * maximum total dwords per inline SUBMIT job so every inline job
 * fits atomically in the primary ring (reserving room for wrap padding + fence)
 * and cannot pin arbitrary kernel memory.
 */
static inline u32 ghci_max_inline_job_dwords(const struct ghci_device *gdev)
{
	u32 ring_dw = gdev->ring_dwords ? gdev->ring_dwords :
		      (gdev->ring_bytes / 4u);

	if (ring_dw <= 512u)
		return ring_dw > 64u ? ring_dw - 64u : 64u;
	return min_t(u32, ring_dw - 512u, 65536u);
}

/*
 * Validates a flat-physical range [addr, addr + size) against §11.2 / §11.3:
 * must stay strictly inside either usable host memory [0, H) \ VRAM or usable
 * local VRAM [VRAM_BASE, VRAM_END) \ MEM_FW_VRAM without crossing boundaries.
 */
static inline bool ghci_flat_span_valid(const struct ghci_device *gdev,
					u64 addr, u64 size, bool allow_vram)
{
	u64 end;
	u64 flat_limit;
	u64 host_end;

	if (!size)
		return true;
	if (check_add_overflow(addr, size, &end))
		return false;

	flat_limit = (gdev->flat_addr_bits >= 64u) ? U64_MAX :
		     (1ULL << gdev->flat_addr_bits);
	if (end > flat_limit)
		return false;

	/* Check local VRAM range first when local VRAM exists. */
	if (gdev->local_size != 0 &&
	    addr >= gdev->local_base &&
	    addr < gdev->local_base + gdev->local_size) {
		if (!allow_vram)
			return false;
		if (end > gdev->local_base + gdev->local_size)
			return false;
		/* Must not overlap permanently reserved MEM_FW_VRAM. */
		if (gdev->fw_local_size != 0 &&
		    addr < gdev->fw_local_base + gdev->fw_local_size &&
		    end > gdev->fw_local_base)
			return false;
		return true;
	}

	/* Otherwise must stay strictly within host range [0, host_end) \ VRAM. */
	host_end = flat_limit;
	if (gdev->host_limit != 0 && gdev->host_limit < host_end)
		host_end = gdev->host_limit;
	if (end > host_end)
		return false;
	if (gdev->local_size != 0 && end > gdev->local_base &&
	    addr < gdev->local_base + gdev->local_size)
		return false;

	return true;
}

/* ghci_drv.c */
extern bool ghci_allow_unsafe_flat;
extern bool ghci_poll;
/*
 * irq is the interrupt line, or the error of the bus that found none, with
 * which the GPU is polled.
 */
int ghci_device_probe(struct device *dev, void __iomem *mmio, int irq,
		      const struct ghci_bus_ops *bus);
void ghci_device_remove(struct device *dev);
void ghci_device_shutdown(struct device *dev);

/* ghci_pci.c */
#ifdef CONFIG_PCI
int ghci_pci_register(void);
void ghci_pci_unregister(void);
#else
static inline int ghci_pci_register(void)
{
	return 0;
}

static inline void ghci_pci_unregister(void)
{
}
#endif

/* ghci_platform.c */
#ifdef CONFIG_OF
int ghci_platform_register(void);
void ghci_platform_unregister(void);
#else
static inline int ghci_platform_register(void)
{
	return 0;
}

static inline void ghci_platform_unregister(void)
{
}
#endif

/* ghci_hw.c */
int ghci_hw_init(struct ghci_device *gdev);
void ghci_hw_fini(struct ghci_device *gdev);
int ghci_hw_reset_and_restart(struct ghci_device *gdev);
void ghci_hw_log_fault(struct ghci_device *gdev, const char *what);
void ghci_hw_update_irq_mask(struct ghci_device *gdev);
void ghci_hw_close_local_window(struct ghci_device *gdev);
void ghci_hw_pm_halt_cp(struct ghci_device *gdev);
bool ghci_hw_pm_regs_intact(struct ghci_device *gdev);
int ghci_hw_pm_resume_warm(struct ghci_device *gdev);
int ghci_hw_pm_resume_cold(struct ghci_device *gdev);
irqreturn_t ghci_irq_handler(int irq, void *arg);
u32 ghci_protection(const struct ghci_device *gdev);

static inline u32 ghci_first_fence_timeout_ms(const struct ghci_device *gdev)
{
	/*
	 * Post-reset protected-VRAM scrub completes in <= 10 ms/MiB
	 * of MEM_VRAM_SIZE. Before CMD_QUERY_CAPS (cold attach) or whenever
	 * CAP_PROTECTED_MEMORY is set with local VRAM, size the first-fence
	 * timeout from local_size rather than a fixed 1000 ms.
	 */
	if (gdev->local_size != 0 &&
	    (!gdev->caps_dwords ||
	     (gdev->ext_cap_feature2 & GHCI_CAP2_PROTECTED_MEMORY))) {
		u64 mib = DIV_ROUND_UP_ULL(gdev->local_size, 1024ULL * 1024ULL);
		u64 ms = mib * 10ULL + 2000ULL;

		/* Do not cap below 10 ms/MiB on >12 GiB VRAM configs. */
		return (u32)min_t(u64, max_t(u64, ms, 10000ULL), U32_MAX);
	}
	return max_t(u32, gdev->halt_wait_ms, 1000u);
}

void ghci_sched_queue_fault(struct ghci_device *gdev);

static inline void ghci_request_reset(struct ghci_device *gdev, u64 epoch)
{
	/* Only record a reset request for the current reset_epoch. */
	if (atomic64_read(&gdev->reset_epoch) == (s64)epoch)
		atomic64_set(&gdev->force_reset_epoch, (s64)epoch);
	ghci_sched_queue_fault(gdev);
}

/* ghci_ring.c */
int ghci_ring_wait_room_locked(struct ghci_device *gdev, u32 need);
int ghci_ring_emit_locked(struct ghci_device *gdev, const u32 *packets,
			  u32 dwords);
int ghci_ring_emit(struct ghci_device *gdev, const u32 *packets, u32 dwords);
void ghci_fence_packet(struct ghci_device *gdev, u32 *p, u64 seq);
u64 ghci_ring_emit_fence(struct ghci_device *gdev);
u64 ghci_ring_emit_fence_epoch(struct ghci_device *gdev, u64 *epoch_out);
int ghci_fence_wait_epoch(struct ghci_device *gdev, u64 seq, u64 epoch,
			  unsigned int timeout_ms);
u64 ghci_fence_read(struct ghci_device *gdev);
int ghci_ring_query_caps(struct ghci_device *gdev);
void ghci_fence_process(struct ghci_device *gdev);
void ghci_fence_abort_all(struct ghci_device *gdev, int err);
struct ghci_hw_fence *ghci_hw_fence_alloc(void);
struct dma_fence *ghci_ring_submit_fence_prealloc_locked(struct ghci_device *gdev,
							 struct ghci_hw_fence *hf);
struct dma_fence *ghci_ring_queue_reset_fence_locked(struct ghci_device *gdev,
						     struct ghci_hw_fence *hf,
						     int err);

/* ghci_gem.c */
struct drm_gem_object *ghci_gem_create_object(struct drm_device *drm,
					      size_t size);
struct ghci_bo *ghci_bo_create(struct ghci_device *gdev, size_t size,
			       u32 flags);
int ghci_bo_gpu_addr(struct ghci_device *gdev, struct ghci_bo *bo, u64 *addr);
int ghci_bo_scanout_addr(struct ghci_device *gdev, struct ghci_bo *bo, u64 *pa);
int ghci_bo_get_sgt(struct ghci_device *gdev, struct ghci_bo *bo,
		    struct sg_table **out_sgt);
int ghci_dumb_create(struct drm_file *file, struct drm_device *drm,
		     struct drm_mode_create_dumb *args);

/* ghci_vm.c */
int ghci_vm_init_dev(struct ghci_device *gdev);
void ghci_vm_drain_entities(struct ghci_device *gdev);
void ghci_vm_reap_zombies(struct ghci_device *gdev);
void ghci_vm_free_unref_vmas(struct ghci_job *job);
void ghci_vm_release_job_resources(struct ghci_device *gdev,
				   struct ghci_job *job);
void ghci_bo_map_unref(struct ghci_bo *bo, bool is_prot);
struct ghci_vm *ghci_vm_create(struct ghci_file *gfile, u32 flags,
			       int *err_out);
void ghci_vm_close(struct ghci_vm *vm);
struct ghci_vm *ghci_vm_get(struct ghci_vm *vm);
void ghci_vm_put(struct ghci_vm *vm);
struct ghci_vm *ghci_vm_lookup_session(struct ghci_device *gdev, u32 session_id);
void ghci_vm_mark_guilty(struct ghci_vm *vm);
void ghci_vm_mark_innocent(struct ghci_vm *vm);
int ghci_vm_close_hw_session(struct ghci_device *gdev, struct ghci_vm *vm);
int ghci_vm_replay_all(struct ghci_device *gdev);
int ghci_vm_clear_vram(struct ghci_device *gdev, u64 vram_pa, u64 size);
int ghci_vm_bind_prepare(struct ghci_vm *vm, struct drm_file *file,
			 const struct drm_ghci_vm_bind_op *ops, u32 num_ops,
			 struct ghci_job *job);
void ghci_vm_bind_commit(struct ghci_vm *vm,
			 const struct drm_ghci_vm_bind_op *ops, u32 num_ops,
			 struct ghci_job *job);
void ghci_vm_bind_rollback(struct ghci_vm *vm, struct ghci_job *job);
void ghci_vm_bind_detach_added(struct ghci_vm *vm, struct ghci_job *job);
int ghci_vm_emit_bind_locked(struct ghci_device *gdev, struct ghci_job *job,
			     bool *emitted_any);
int ghci_pt_alloc_session(struct ghci_device *gdev, u32 session_id, bool is_root,
			  u32 bytes, u32 align, u64 *pa_out);
int ghci_pt_alloc(struct ghci_device *gdev, u32 bytes, u32 align, u64 *pa_out);
void ghci_pt_free(struct ghci_device *gdev, u64 pa, u32 bytes);
void ghci_pt_free_session(struct ghci_device *gdev, u32 session_id,
			  bool keep_root);
void ghci_pt_free_all(struct ghci_device *gdev);

/* ghci_sched.c */
int ghci_sched_init(struct ghci_device *gdev);
void ghci_sched_fini(struct ghci_device *gdev);
void ghci_sched_kick_poll(struct ghci_device *gdev);
void ghci_sched_sync_poll(struct ghci_device *gdev);
void ghci_sched_queue_fault(struct ghci_device *gdev);
void ghci_sched_process_fault(struct ghci_device *gdev);
void ghci_sched_recover(struct ghci_device *gdev);
void ghci_sched_recover_epoch(struct ghci_device *gdev, u64 epoch);
struct ghci_job *ghci_job_alloc(struct ghci_vm *vm, struct drm_file *file,
				enum ghci_job_type type);
void ghci_job_free_partial(struct ghci_job *job);

/* ghci_dc.c */
void ghci_scan_free_work_fn(struct work_struct *work);

/* ghci_ddc.c */
struct i2c_adapter *ghci_ddc_init(struct ghci_dc *dc);
bool ghci_scdc_setup(struct drm_connector *connector, bool high);

/* ghci_kms.c */
int ghci_kms_init(struct ghci_device *gdev);
void ghci_kms_hpd_work(struct ghci_dc *dc);
void ghci_kms_debugfs_init(struct drm_minor *minor);

/* ghci_pm.c */
extern const struct dev_pm_ops ghci_pm_ops;
int ghci_pm_init(struct ghci_device *gdev);
void ghci_pm_fini(struct ghci_device *gdev);

/* ghci_ioctl.c */
#define GHCI_NUM_IOCTLS		(DRM_GHCI_BO_WAIT + 1)
extern const struct drm_ioctl_desc ghci_ioctls[GHCI_NUM_IOCTLS];
int ghci_file_open(struct drm_device *drm, struct drm_file *file);
void ghci_file_close(struct drm_device *drm, struct drm_file *file);

#endif /* GHCI_DRV_H */
