/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Software session-slot virtualizer and shadow VMA manager
 * (W-05, W-16, W-17, W-18, W-38, W-40, W-41).
 */

#include "ghci_session.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

static void lru_remove(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static void lru_push_front(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static void lru_touch(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static void free_vm_pt_allocs(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm);
static void defer_vm_pt_allocs_as_zombies(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm);
static void reclaim_vm_pt_range(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t pa, uint32_t bytes);
static uint16_t alloc_logical_session_id(GHCI_SESSION_MGR *m);
static NTSTATUS emit_hw_vm_map_locked(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t phys, uint64_t size, uint32_t vm_flags);
static NTSTATUS emit_hw_vm_unmap_locked(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t size);
static NTSTATUS emit_hw_session_close_locked(GHCI_ADAPTER *a, GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *victim);
static NTSTATUS emit_hw_session_open_locked(GHCI_ADAPTER *a, GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static NTSTATUS ghci_vm_unmap_range_locked(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t size);
static GHCI_PROCESS_VM *pick_lru_victim(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *exclude_vm);

/*
 * Allocates and initializes the per-adapter session virtualizer.
 */
NTSTATUS
ghci_session_mgr_init(
	GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;

	/* Allocates the session manager state. */
	m = (GHCI_SESSION_MGR *)ghci_kalloc(sizeof(*m));
	if (m == NULL)
		return STATUS_NO_MEMORY;

	/* Initializes slot limits, ID cursor, and IRQ-safe leaf spinlock. */
	m->adapter = a;
	m->max_sessions = a->effective_max_sessions;
	m->next_id_cursor = GHCI_SESSION_CLIENT_MIN;
	ghci_lock_init(&m->lock);
	a->session_mgr = m;

	/* Succeeded: session manager ready. */
	return STATUS_SUCCESS;
}

/*
 * Destroys all live process VMs, shadow VMAs, and the session manager.
 * Called ONLY from ghci_hw_fini() after CTRL.RESET has completed.
 */
void
ghci_session_mgr_fini(
	GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *vm;
	GHCI_PROCESS_VM *next;
	GHCI_VMA_EXTENT *ext;
	GHCI_VMA_EXTENT *enext;

	if (a == NULL || a->session_mgr == NULL)
		return;

	m = a->session_mgr;
	vm = m->all_vms;

	while (vm != NULL) {
		next = vm->all_next;
		ext = vm->vma_head;
		while (ext != NULL) {
			enext = ext->next;
			ghci_kfree(ext);
			ext = enext;
		}

		free_vm_pt_allocs(a, vm);
		ghci_kfree(vm);
		vm = next;
	}

	ghci_kfree(m);
	a->session_mgr = NULL;
}

/*
 * Creates a new process VM with a unique 16-bit logical session ID and
 * optional GHCI 1.1 protected-session flag.
 */
NTSTATUS
ghci_vm_create_ex(
	GHCI_ADAPTER *a,
	uint8_t pinned,
	uint8_t is_protected,
	GHCI_PROCESS_VM **out_vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *vm;
	uint16_t sid;

	if (a == NULL || a->session_mgr == NULL || out_vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if (is_protected && (!a->cap_protected_mem || !a->cap_mmu))
		return STATUS_NOT_SUPPORTED;

	m = a->session_mgr;

	vm = (GHCI_PROCESS_VM *)ghci_kalloc(sizeof(*vm));
	if (vm == NULL)
		return STATUS_NO_MEMORY;

	ghci_mutex_acquire(&a->vm_op_mutex);
	ghci_lock_acquire(&m->lock);

	sid = alloc_logical_session_id(m);
	if (sid == 0) {
		ghci_lock_release(&m->lock);
		ghci_mutex_release(&a->vm_op_mutex);
		ghci_kfree(vm);
		return STATUS_NO_MEMORY;
	}

	vm->logical_session_id = sid;
	vm->pinned = pinned;
	vm->is_protected = is_protected;
	vm->all_next = m->all_vms;
	m->all_vms = vm;
	m->live_vm_count++;

	ghci_lock_release(&m->lock);
	ghci_mutex_release(&a->vm_op_mutex);

	*out_vm = vm;
	return STATUS_SUCCESS;
}

/*
 * Creates a new process VM with a unique 16-bit logical session ID.
 */
NTSTATUS
ghci_vm_create(
	GHCI_ADAPTER *a,
	uint8_t pinned,
	GHCI_PROCESS_VM **out_vm)
{
	return ghci_vm_create_ex(a, pinned, 0u, out_vm);
}

/*
 * Closes any open hardware session and frees a process VM and its extents.
 * Unified timeout policy (W-40): if CMD_SESSION_CLOSE + fence times out or
 * fails, NEVER return PT pages to the pool while HW may still use them; defer
 * them to a->zombie_dma_list so they are only freed after CTRL.RESET.
 */
void
ghci_vm_destroy(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM **pp;
	GHCI_VMA_EXTENT *ext;
	GHCI_VMA_EXTENT *enext;
	NTSTATUS close_st = STATUS_SUCCESS;

	if (a == NULL || a->session_mgr == NULL || vm == NULL)
		return;

	m = a->session_mgr;

	ghci_mutex_acquire(&a->vm_op_mutex);

	if (vm->hw_session_open) {
		close_st = emit_hw_session_close_locked(a, m, vm);
		if (!NT_SUCCESS(close_st)) {
			/*
			 * Device hung or close timed out (W-40): unlink from LRU
			 * without releasing PT memory back to the live pool.
			 */
			lru_remove(m, vm);
			vm->hw_session_open = 0;
			vm->fault_close_pending = 0;
			defer_vm_pt_allocs_as_zombies(a, vm);
			a->reset_required = 1u;
		}
	}

	ghci_lock_acquire(&m->lock);
	for (pp = &m->all_vms; *pp != NULL; pp = &(*pp)->all_next) {
		if (*pp == vm) {
			*pp = vm->all_next;
			break;
		}
	}
	if (m->live_vm_count > 0)
		m->live_vm_count--;
	ghci_lock_release(&m->lock);

	ghci_mutex_release(&a->vm_op_mutex);

	ext = vm->vma_head;
	while (ext != NULL) {
		enext = ext->next;
		ghci_kfree(ext);
		ext = enext;
	}

	/* Free any remaining PT allocs only if close confirmed (or never opened). */
	if (NT_SUCCESS(close_st))
		free_vm_pt_allocs(a, vm);
	ghci_kfree(vm);
}

/*
 * Inserts a mapping into the shadow VMA, coalescing contiguous extents,
 * and emits CMD_VM_MAP immediately if the hardware session is open.
 * Serialized under a->vm_op_mutex (W-16, W-18).
 */
NTSTATUS
ghci_vm_map_range(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint32_t vm_flags)
{
	GHCI_VMA_EXTENT *cur;
	GHCI_VMA_EXTENT *prev;
	GHCI_VMA_EXTENT *ext;
	NTSTATUS st;

	if (a == NULL || vm == NULL || size == 0)
		return STATUS_INVALID_PARAMETER;

	if (gpu_va > UINT64_MAX - size || phys > UINT64_MAX - size)
		return STATUS_INVALID_PARAMETER;

	/* Flat-physical + local-VRAM skips CMD_VM_MAP (§3.2.0, §11.2). */
	if (!ghci_adapter_has_sessions(a))
		return STATUS_SUCCESS;

	/* Reject reserved flag bits [31:6] before touching HW (W-08). */
	if ((vm_flags & ~(GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE |
			  GHCI_VM_FLAG_EXEC | GHCI_VM_FLAG_COHERENT |
			  GHCI_VM_FLAG_WC | GHCI_VM_FLAG_PROTECTED)) != 0)
		return STATUS_INVALID_PARAMETER;

	/* GHCI 1.1 protected memory mapping validation (§11.6, W-28). */
	if ((vm_flags & GHCI_VM_FLAG_PROTECTED) != 0) {
		if (!a->cap_protected_mem || !vm->is_protected)
			return STATUS_NOT_SUPPORTED;
		if (a->vram_size != 0) {
			uint64_t vram_end = a->vram_base + a->vram_size;
			uint64_t fw_end = a->fw_vram_base + a->fw_vram_size;

			if (size > a->vram_size || phys < a->vram_base || phys > vram_end - size)
				return STATUS_ACCESS_VIOLATION;
			if (a->fw_vram_size != 0 &&
			    phys < fw_end && phys + size > a->fw_vram_base)
				return STATUS_ACCESS_VIOLATION;
		}
	}

	ghci_mutex_acquire(&a->vm_op_mutex);

	if (vm->guilty_fault) {
		ghci_mutex_release(&a->vm_op_mutex);
		return STATUS_DEVICE_HUNG;
	}

	/*
	 * W-19: Detect any overlapping existing shadow VMA in [gpu_va, gpu_va + size)
	 * BEFORE calling emit_hw_vm_map_locked(). Unmap overlaps first so in-place
	 * VidMm PTE updates never cause HW COLLISION or duplicate shadow extents.
	 */
	{
		uint64_t end = gpu_va + size;
		uint8_t has_overlap = 0u;

		for (cur = vm->vma_head; cur != NULL; cur = cur->next) {
			if (cur->gpu_va >= end)
				break;
			if (cur->gpu_va + cur->size > gpu_va) {
				has_overlap = 1u;
				break;
			}
		}
		if (has_overlap) {
			st = ghci_vm_unmap_range_locked(a, vm, gpu_va, size);
			if (!NT_SUCCESS(st)) {
				ghci_mutex_release(&a->vm_op_mutex);
				return st;
			}
		}
	}

	/* Pre-allocate extent node before mutating HW so map cannot fail after HW commit (W-62). */
	ext = (GHCI_VMA_EXTENT *)ghci_kalloc(sizeof(*ext));
	if (ext == NULL) {
		ghci_mutex_release(&a->vm_op_mutex);
		return STATUS_NO_MEMORY;
	}

	/*
	 * W-50: If the adapter is awaiting reset, record the OS mapping in the
	 * shadow VMA and return STATUS_SUCCESS so post-reset replay matches OS
	 * VidMm state. When healthy and session is open, propagate to HW first;
	 * if a timeout/hang triggers reset_required during map, still record the
	 * shadow extent so replay restores it after reset.
	 */
	if (vm->hw_session_open && !a->device_faulted && !a->reset_required) {
		st = emit_hw_vm_map_locked(a, vm, gpu_va, phys, size, vm_flags);
		if (!NT_SUCCESS(st) && !a->device_faulted && !a->reset_required) {
			ghci_kfree(ext);
			ghci_mutex_release(&a->vm_op_mutex);
			return st;
		}
	}

	prev = NULL;
	for (cur = vm->vma_head; cur != NULL && cur->gpu_va < gpu_va; cur = cur->next)
		prev = cur;

	if (prev != NULL &&
	    prev->gpu_va + prev->size == gpu_va &&
	    prev->phys + prev->size == phys &&
	    prev->vm_flags == vm_flags) {
		prev->size += size;
		ghci_kfree(ext);
	} else {
		ext->gpu_va = gpu_va;
		ext->phys = phys;
		ext->size = size;
		ext->vm_flags = vm_flags;
		ext->next = cur;
		if (prev != NULL)
			prev->next = ext;
		else
			vm->vma_head = ext;

		vm->vma_count++;
	}

	ghci_mutex_release(&a->vm_op_mutex);
	return STATUS_SUCCESS;
}

/*
 * Internal unmap helper (caller holds a->vm_op_mutex).
 * W-50: Shadow VMA ALWAYS obeys OS unmap requests (even when device_faulted /
 * reset_required or when HW unmap fails/times out) so post-reset replay can
 * NEVER remap physical pages the OS has already freed and reassigned.
 */
static NTSTATUS
ghci_vm_unmap_range_locked(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t size)
{
	GHCI_VMA_EXTENT *cur;
	GHCI_VMA_EXTENT *prev;
	GHCI_VMA_EXTENT *next;
	GHCI_VMA_EXTENT *spare_tail = NULL;
	uint64_t end;
	uint64_t cur_end;
	uint64_t delta;
	uint8_t needs_split = 0u;
	NTSTATUS st;

	end = gpu_va + size;

	/* Only require a split allocation if an existing extent strictly straddles [gpu_va, end). */
	for (cur = vm->vma_head; cur != NULL; cur = cur->next) {
		if (cur->gpu_va >= end)
			break;
		if (cur->gpu_va < gpu_va && cur->gpu_va + cur->size > end) {
			needs_split = 1u;
			break;
		}
	}
	if (needs_split) {
		spare_tail = (GHCI_VMA_EXTENT *)ghci_kalloc(sizeof(*spare_tail));
		if (spare_tail == NULL) {
			/*
			 * N-2: OS cannot accept unmap failure; on split-node OOM,
			 * latch reset_required + halt CP and drop the entire
			 * straddling extent from shadow VMA so post-reset replay
			 * never remaps freed pages.
			 */
			a->reset_required = 1u;
			ghci_hw_halt_cp_best_effort(a);
		}
	}

	/*
	 * Propagate to HW when healthy and open; if HW unmap fails/times out or
	 * adapter is already reset_required/faulted, halt CP (N-1) so queued
	 * client jobs cannot access OS-reassigned pages before CTRL.RESET, and
	 * STILL remove the range from shadow VMA (W-50).
	 */
	if (vm->hw_session_open && !vm->guilty_fault) {
		if (!a->device_faulted && !a->reset_required) {
			st = emit_hw_vm_unmap_locked(a, vm, gpu_va, size);
			if (!NT_SUCCESS(st)) {
				a->reset_required = 1u;
				ghci_hw_halt_cp_best_effort(a);
			} else {
				vm->needs_cache_inval = 1u;
			}
		} else {
			ghci_hw_halt_cp_best_effort(a);
		}
	}

	prev = NULL;
	cur = vm->vma_head;
	while (cur != NULL) {
		next = cur->next;
		cur_end = cur->gpu_va + cur->size;

		if (cur_end <= gpu_va) {
			prev = cur;
			cur = next;
			continue;
		}

		if (cur->gpu_va >= end)
			break;

		if (cur->gpu_va >= gpu_va && cur_end <= end) {
			if (prev != NULL)
				prev->next = next;
			else
				vm->vma_head = next;

			ghci_kfree(cur);
			vm->vma_count--;
			cur = next;
			continue;
		} else if (cur->gpu_va < gpu_va && cur_end > end) {
			if (spare_tail == NULL) {
				/* N-2 OOM fallback: drop entire straddling extent. */
				if (prev != NULL)
					prev->next = next;
				else
					vm->vma_head = next;
				ghci_kfree(cur);
				vm->vma_count--;
				cur = next;
				continue;
			}
			GHCI_VMA_EXTENT *tail = spare_tail;

			spare_tail = NULL;
			tail->gpu_va = end;
			tail->phys = cur->phys + (end - cur->gpu_va);
			tail->size = cur_end - end;
			tail->vm_flags = cur->vm_flags;
			tail->next = next;
			cur->size = gpu_va - cur->gpu_va;
			cur->next = tail;
			vm->vma_count++;
			break;
		} else if (cur->gpu_va < gpu_va) {
			cur->size = gpu_va - cur->gpu_va;
		} else {
			delta = end - cur->gpu_va;
			cur->gpu_va = end;
			cur->phys += delta;
			cur->size -= delta;
		}

		prev = cur;
		cur = next;
	}

	if (spare_tail != NULL)
		ghci_kfree(spare_tail);

	return STATUS_SUCCESS;
}

/*
 * Removes or splits overlapping shadow VMA extents for [gpu_va, gpu_va + size)
 * and emits CMD_VM_UNMAP FIRST if the hardware session is open (W-18, W-28, W-38).
 */
NTSTATUS
ghci_vm_unmap_range(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t size)
{
	NTSTATUS st;

	if (a == NULL || vm == NULL || size == 0 || gpu_va > UINT64_MAX - size)
		return STATUS_INVALID_PARAMETER;

	ghci_mutex_acquire(&a->vm_op_mutex);
	st = ghci_vm_unmap_range_locked(a, vm, gpu_va, size);
	ghci_mutex_release(&a->vm_op_mutex);
	return st;
}

/*
 * Resolves a GPU virtual address to its backing physical address in vm.
 */
NTSTATUS
ghci_vm_resolve_pa(
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t *out_pa)
{
	GHCI_VMA_EXTENT *cur;

	if (vm == NULL || out_pa == NULL)
		return STATUS_INVALID_PARAMETER;

	for (cur = vm->vma_head; cur != NULL; cur = cur->next) {
		if (gpu_va >= cur->gpu_va && gpu_va < cur->gpu_va + cur->size) {
			*out_pa = cur->phys + (gpu_va - cur->gpu_va);
			return STATUS_SUCCESS;
		}
	}

	return STATUS_INVALID_PARAMETER;
}

/*
 * Reaps any faulted sessions at PASSIVE_LEVEL by issuing CMD_SESSION_CLOSE +
 * CMD_FENCE and ONLY freeing their slots and PT pages after confirmation
 * (W-05, W-40). Caller holds a->vm_op_mutex.
 */
NTSTATUS
ghci_session_reap_faulted_locked(
	GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;
	NTSTATUS st = STATUS_SUCCESS;

	if (a == NULL || a->session_mgr == NULL)
		return STATUS_SUCCESS;

	m = a->session_mgr;
	for (it = m->all_vms; it != NULL; it = it->all_next) {
		uint8_t pending;

		ghci_lock_acquire(&m->lock);
		pending = (it->fault_close_pending && it->hw_session_open) ? 1u : 0u;
		ghci_lock_release(&m->lock);

		if (!pending)
			continue;

		st = emit_hw_session_close_locked(a, m, it);
		if (!NT_SUCCESS(st))
			return st;

		ghci_lock_acquire(&m->lock);
		it->fault_close_pending = 0u;
		ghci_lock_release(&m->lock);
	}

	return STATUS_SUCCESS;
}

NTSTATUS
ghci_session_reap_faulted(
	GHCI_ADAPTER *a)
{
	NTSTATUS st;

	if (a == NULL || a->session_mgr == NULL)
		return STATUS_SUCCESS;

	ghci_mutex_acquire(&a->vm_op_mutex);
	st = ghci_session_reap_faulted_locked(a);
	ghci_mutex_release(&a->vm_op_mutex);
	return st;
}

/*
 * Allocates PT memory, reaping faulted sessions and evicting LRU resident
 * sessions (excluding exclude_vm) when the VRAM PT pool is exhausted (W-41).
 * Caller holds a->vm_op_mutex.
 */
int
ghci_pt_alloc_with_evict_locked(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *exclude_vm,
	uint32_t bytes,
	uint32_t align,
	GHCI_DMA_BUF *out)
{
	GHCI_SESSION_MGR *m;
	uint32_t evict_tries;

	if (ghci_pt_alloc_mem(a, bytes, align, out) == 0)
		return 0;

	if (a == NULL || a->session_mgr == NULL)
		return -1;

	/* First reclaim PT pages from any faulted sessions awaiting CMD_SESSION_CLOSE. */
	if (NT_SUCCESS(ghci_session_reap_faulted_locked(a))) {
		if (ghci_pt_alloc_mem(a, bytes, align, out) == 0)
			return 0;
	}

	m = a->session_mgr;
	for (evict_tries = 0; evict_tries < m->max_sessions + 1u; evict_tries++) {
		GHCI_PROCESS_VM *victim = pick_lru_victim(m, exclude_vm);
		NTSTATUS st;

		if (victim == NULL)
			break;

		st = emit_hw_session_close_locked(a, m, victim);
		if (!NT_SUCCESS(st))
			break;
		m->eviction_count++;

		if (ghci_pt_alloc_mem(a, bytes, align, out) == 0)
			return 0;
	}

	return -1;
}

/*
 * Ensures vm holds an open hardware session slot (caller holds a->vm_op_mutex).
 */
NTSTATUS
ghci_acquire_hw_session_locked(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *victim;
	GHCI_VMA_EXTENT *ext;
	NTSTATUS st;
	uint8_t guilty;

	if (a == NULL || a->session_mgr == NULL || vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if (a->device_faulted || a->reset_required)
		return STATUS_DEVICE_HUNG;

	m = a->session_mgr;
	if (m->max_sessions == 0)
		return STATUS_NOT_SUPPORTED;

	/* Reap any faulted sessions first so their slots and PT pages are reclaimed cleanly. */
	st = ghci_session_reap_faulted_locked(a);
	if (!NT_SUCCESS(st))
		return st;

	ghci_lock_acquire(&m->lock);
	guilty = vm->guilty_fault;
	ghci_lock_release(&m->lock);
	if (guilty)
		return STATUS_DEVICE_HUNG;

	/* Refreshes LRU position when the session is already open on hardware. */
	if (vm->hw_session_open) {
		lru_touch(m, vm);
		return STATUS_SUCCESS;
	}

	/* Evicts the least-recently-used unpinned victim when all slots are full. */
	if (m->open_count >= m->max_sessions) {
		victim = pick_lru_victim(m, vm);
		if (victim == NULL)
			return STATUS_UNSUCCESSFUL;

		st = emit_hw_session_close_locked(a, m, victim);
		if (!NT_SUCCESS(st))
			return st;

		m->eviction_count++;
	}

	/* Opens the hardware session slot for vm. */
	st = emit_hw_session_open_locked(a, m, vm);
	if (!NT_SUCCESS(st))
		return st;

	/* Replays all shadow VMA extents into the newly opened hardware session. */
	for (ext = vm->vma_head; ext != NULL; ext = ext->next) {
		st = emit_hw_vm_map_locked(a, vm, ext->gpu_va, ext->phys, ext->size, ext->vm_flags);
		if (!NT_SUCCESS(st)) {
			/* Close partially populated session if device is not hung. */
			if (!a->reset_required)
				(void)emit_hw_session_close_locked(a, m, vm);
			return st;
		}

		m->replay_map_count++;
	}

	return STATUS_SUCCESS;
}

NTSTATUS
ghci_acquire_hw_session(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	NTSTATUS st;

	if (a == NULL || a->session_mgr == NULL || vm == NULL)
		return STATUS_INVALID_PARAMETER;

	ghci_mutex_acquire(&a->vm_op_mutex);
	st = ghci_acquire_hw_session_locked(a, vm);
	ghci_mutex_release(&a->vm_op_mutex);
	return st;
}

/*
 * IRQ/DPC-safe per-session fault handler (W-05, W-40):
 * Marks vm guilty and flags fault_close_pending WITHOUT decrementing open_count
 * and WITHOUT freeing PT pages. Hardware keeps a faulted session open until
 * PASSIVE_LEVEL ghci_session_reap_faulted() completes CMD_SESSION_CLOSE + fence.
 */
void
ghci_session_handle_fault(
	GHCI_ADAPTER *a,
	uint16_t session_id)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;

	if (a == NULL || a->session_mgr == NULL || session_id == GHCI_SESSION_KERNEL)
		return;

	m = a->session_mgr;

	ghci_lock_acquire(&m->lock);
	for (it = m->all_vms; it != NULL; it = it->all_next) {
		if (it->logical_session_id == session_id) {
			it->guilty_fault = 1u;
			if (it->hw_session_open)
				it->fault_close_pending = 1u;
			break;
		}
	}
	ghci_lock_release(&m->lock);
}

/*
 * Marks all hardware sessions closed after a whole-device CTRL.RESET so the
 * next submission lazily reopens and replays each VM's shadow VMA.
 */
void
ghci_session_invalidate_all_hw_locked(
	GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;

	if (a == NULL || a->session_mgr == NULL)
		return;

	m = a->session_mgr;
	for (it = m->all_vms; it != NULL; it = it->all_next) {
		if (it->hw_session_open || it->init_pt.dma_pa != 0 || it->pt_allocs != NULL) {
			lru_remove(m, it);
			it->hw_session_open = 0u;
			it->fault_close_pending = 0u;
			it->needs_cache_inval = 0u;
			free_vm_pt_allocs(a, it);
		}
	}
	m->open_count = 0;
}

void
ghci_session_invalidate_all_hw(
	GHCI_ADAPTER *a)
{
	if (a == NULL || a->session_mgr == NULL)
		return;

	ghci_mutex_acquire(&a->vm_op_mutex);
	ghci_session_invalidate_all_hw_locked(a);
	ghci_mutex_release(&a->vm_op_mutex);
}

/* Picks the least-recently-used unpinned resident session (never evicts pinned, W-28). */
static GHCI_PROCESS_VM *
pick_lru_victim(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *exclude_vm)
{
	GHCI_PROCESS_VM *victim = m->lru_tail;

	while (victim != NULL && (victim == exclude_vm || victim->pinned))
		victim = victim->lru_prev;

	return victim;
}

static void
lru_remove(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	if (vm->lru_prev != NULL)
		vm->lru_prev->lru_next = vm->lru_next;
	else if (m->lru_head == vm)
		m->lru_head = vm->lru_next;

	if (vm->lru_next != NULL)
		vm->lru_next->lru_prev = vm->lru_prev;
	else if (m->lru_tail == vm)
		m->lru_tail = vm->lru_prev;

	vm->lru_prev = NULL;
	vm->lru_next = NULL;
}

static void
lru_push_front(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	vm->lru_prev = NULL;
	vm->lru_next = m->lru_head;
	if (m->lru_head != NULL)
		m->lru_head->lru_prev = vm;
	else
		m->lru_tail = vm;

	m->lru_head = vm;
}

static void
lru_touch(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	if (m->lru_head == vm)
		return;

	lru_remove(m, vm);
	lru_push_front(m, vm);
}

static void
free_vm_pt_allocs(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	GHCI_PT_ALLOC *cur;
	GHCI_PT_ALLOC *next;

	cur = vm->pt_allocs;
	while (cur != NULL) {
		next = cur->next;
		ghci_pt_free_mem(a, &cur->buf);
		ghci_kfree(cur);
		cur = next;
	}
	vm->pt_allocs = NULL;

	if (vm->init_pt.dma_pa != 0)
		ghci_pt_free_mem(a, &vm->init_pt);
	memset(&vm->init_pt, 0, sizeof(vm->init_pt));
}

/* Defers all PT pages owned by vm to a->zombie_dma_list until CTRL.RESET (W-40). */
static void
defer_vm_pt_allocs_as_zombies(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	GHCI_PT_ALLOC *cur = vm->pt_allocs;

	vm->pt_allocs = NULL;
	while (cur != NULL) {
		GHCI_PT_ALLOC *next = cur->next;
		ghci_adapter_defer_zombie_dma(a, &cur->buf);
		ghci_kfree(cur);
		cur = next;
	}
	if (vm->init_pt.dma_pa != 0) {
		ghci_adapter_defer_zombie_dma(a, &vm->init_pt);
		memset(&vm->init_pt, 0, sizeof(vm->init_pt));
	}
}

/* Reclaims a freed intermediate PT range reported by CMD_VM_UNMAP (W-18, W-38). */
static void
reclaim_vm_pt_range(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t pa,
	uint32_t bytes)
{
	GHCI_PT_ALLOC **pp;

	if (a == NULL || vm == NULL || bytes == 0)
		return;

	pp = &vm->pt_allocs;
	while (*pp != NULL) {
		GHCI_PT_ALLOC *node = *pp;
		uint64_t nstart = node->buf.dma_pa;
		uint64_t nend = nstart + node->buf.size_bytes;
		uint64_t rstart = pa;
		uint64_t rend = pa + bytes;

		if (rstart < nend && rend > nstart) {
			uint64_t ov_start = (rstart > nstart) ? rstart : nstart;
			uint64_t ov_end = (rend < nend) ? rend : nend;
			uint32_t ov_bytes = (uint32_t)(ov_end - ov_start);

			if (node->buf.is_vram) {
				if (ov_start == nstart && ov_end == nend) {
					ghci_pt_free_vram_range(a, ov_start, ov_bytes);
					*pp = node->next;
					ghci_kfree(node);
					continue;
				} else if (ov_start == nstart) {
					ghci_pt_free_vram_range(a, ov_start, ov_bytes);
					node->buf.dma_pa = ov_end;
					node->buf.size_bytes = (uint32_t)(nend - ov_end);
				} else if (ov_end == nend) {
					ghci_pt_free_vram_range(a, ov_start, ov_bytes);
					node->buf.size_bytes = (uint32_t)(ov_start - nstart);
				} else {
					/* W-62: Allocate split tail BEFORE freeing so OOM never drops upper half. */
					GHCI_PT_ALLOC *tail =
						(GHCI_PT_ALLOC *)ghci_kalloc(sizeof(*tail));
					if (tail != NULL) {
						ghci_pt_free_vram_range(a, ov_start, ov_bytes);
						tail->buf.cpu_va = NULL;
						tail->buf.dma_pa = ov_end;
						tail->buf.size_bytes = (uint32_t)(nend - ov_end);
						tail->buf.is_vram = 1u;
						tail->next = node->next;
						node->next = tail;
						node->buf.size_bytes = (uint32_t)(ov_start - nstart);
					}
				}
			} else {
				node->freed_bytes += ov_bytes;
				if (node->freed_bytes >= node->buf.size_bytes) {
					*pp = node->next;
					ghci_pt_free_mem(a, &node->buf);
					ghci_kfree(node);
					continue;
				}
			}
		}
		pp = &node->next;
	}
}

static uint16_t
alloc_logical_session_id(
	GHCI_SESSION_MGR *m)
{
	uint32_t tries;
	uint16_t cand;
	GHCI_PROCESS_VM *it;
	bool in_use;

	for (tries = 0; tries < 65534u; tries++) {
		cand = m->next_id_cursor;
		in_use = false;

		m->next_id_cursor++;
		if (m->next_id_cursor > GHCI_SESSION_CLIENT_MAX ||
		    m->next_id_cursor < GHCI_SESSION_CLIENT_MIN)
			m->next_id_cursor = GHCI_SESSION_CLIENT_MIN;

		for (it = m->all_vms; it != NULL; it = it->all_next) {
			if (it->logical_session_id == cand) {
				in_use = true;
				break;
			}
		}

		if (!in_use)
			return cand;
	}

	return 0;
}

/*
 * Emits a single CMD_VM_MAP (caller holds a->vm_op_mutex, NOT ring.lock).
 * On NEED_PT_MEM, allocates from VRAM PT pool (evicting LRU sessions if needed).
 * If a multi-page contiguous run is unavailable due to pool fragmentation,
 * splits large ranges (> 2 MiB) into smaller sub-maps (W-41).
 */
static NTSTATUS
emit_hw_vm_map_locked(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint32_t vm_flags)
{
	GhciVmMapComp *comp;
	uint64_t pt_pa = 0;
	uint32_t pt_bytes = 0;
	uint32_t attempts;
	uint32_t dwords = sizeof(GhciCmdVmMap) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;
	GHCI_PT_ALLOC *pa_node;
	uint32_t req_bytes;
	uint32_t req_align;
	int rc;

	comp = (GhciVmMapComp *)a->vm_comp_buf.cpu_va;

	for (attempts = 0; attempts < 64u; attempts++) {
		memset(comp, 0, sizeof(*comp));
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, dwords * 2u);
			if (!NT_SUCCESS(st))
				return st;
			pkt = ghci_ring_reserve_locked(a, dwords);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_map(&w,
				     vm->logical_session_id,
				     vm_flags,
				     gpu_va,
				     phys,
				     size,
				     pt_pa,
				     pt_bytes,
				     a->vm_comp_buf.dma_pa);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;

		ghci_mem_barrier();
		if (comp->status == GHCI_VM_MAP_OK)
			return STATUS_SUCCESS;

		if (comp->status == GHCI_VM_MAP_NEED_PT_MEM && a->cap_mmu) {
			req_bytes = a->pt_mem_info.table_page_bytes;
			if (comp->required_bytes != 0)
				req_bytes = comp->required_bytes;
			if (req_bytes == 0)
				req_bytes = 4096u;

			req_align = a->pt_mem_info.table_page_align;
			if (comp->required_align != 0)
				req_align = comp->required_align;
			if (req_align < 4096u)
				req_align = 4096u;

			pa_node = (GHCI_PT_ALLOC *)ghci_kalloc(sizeof(*pa_node));
			if (pa_node == NULL)
				return STATUS_NO_MEMORY;

			rc = ghci_pt_alloc_with_evict_locked(a, vm, req_bytes, req_align, &pa_node->buf);
			if (rc != 0) {
				ghci_kfree(pa_node);
				/*
				 * W-41 fragmentation fallback: if contiguous multi-page PT run
				 * could not be satisfied and range exceeds one L3 table (2 MiB)
				 * or > 4 KiB, split the mapping in half and map recursively.
				 */
				if (req_bytes > 4096u && size > 0x200000ULL) {
					uint64_t half = (size / 2u) & ~4095ULL;
					if (half == 0)
						half = 4096ULL;
					st = emit_hw_vm_map_locked(a, vm, gpu_va, phys, half, vm_flags);
					if (!NT_SUCCESS(st))
						return st;
					st = emit_hw_vm_map_locked(a, vm,
								   gpu_va + half,
								   phys + half,
								   size - half,
								   vm_flags);
					if (!NT_SUCCESS(st)) {
						/* W-62: If rollback unmap fails, escalate to reset. */
						if (!a->reset_required &&
						    !NT_SUCCESS(emit_hw_vm_unmap_locked(a, vm, gpu_va, half)))
							a->reset_required = 1u;
						return st;
					}
					return STATUS_SUCCESS;
				}
				return STATUS_NO_MEMORY;
			}

			if (!pa_node->buf.is_vram && pa_node->buf.cpu_va != NULL)
				memset(pa_node->buf.cpu_va, 0, pa_node->buf.size_bytes);
			pa_node->next = vm->pt_allocs;
			vm->pt_allocs = pa_node;
			pt_pa = pa_node->buf.dma_pa;
			pt_bytes = pa_node->buf.size_bytes;
			continue;
		}

		if (comp->status == GHCI_VM_MAP_NO_GRANT)
			return STATUS_NO_MEMORY;

		return STATUS_UNSUCCESSFUL;
	}

	return STATUS_UNSUCCESSFUL;
}

/*
 * Emits CMD_VM_UNMAP, handles GHCI_VM_UNMAP_NEED_BUF by allocating a larger
 * completion buffer, waits for fence confirmation, and reclaims all returned
 * GhciVmUnmapComp.entries[] back to the PT pool (W-18, W-38).
 * Caller holds a->vm_op_mutex (NOT ring.lock).
 */
static NTSTATUS
emit_hw_vm_unmap_locked(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t size)
{
	uint32_t dwords = sizeof(GhciCmdVmUnmap) / 4u;
	GHCI_DMA_BUF comp_buf = a->vm_comp_buf;
	uint8_t is_temp_buf = 0u;
	uint32_t attempt;
	NTSTATUS st = STATUS_UNSUCCESSFUL;

	for (attempt = 0; attempt < 2u; attempt++) {
		GhciVmUnmapComp *comp = (GhciVmUnmapComp *)comp_buf.cpu_va;
		uint32_t *pkt;
		GhciPktWriter w;

		memset(comp, 0, comp_buf.size_bytes);
		ghci_mem_barrier();

		for (;;) {
			st = ghci_ring_lock_with_space(a, dwords * 2u);
			if (!NT_SUCCESS(st))
				break;
			pkt = ghci_ring_reserve_locked(a, dwords);
			if (pkt != NULL)
				break;
			ghci_lock_release(&a->ring.lock);
		}
		if (!NT_SUCCESS(st))
			break;

		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_unmap(&w,
				       vm->logical_session_id,
				       gpu_va,
				       size,
				       comp_buf.dma_pa,
				       comp_buf.size_bytes);
		ghci_ring_commit(a);
		ghci_lock_release(&a->ring.lock);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st)) {
			/* Unified timeout policy: do NOT free temp comp buffer while HW may write it. */
			if (is_temp_buf) {
				ghci_adapter_defer_zombie_dma(a, &comp_buf);
				is_temp_buf = 0u;
			}
			break;
		}

		ghci_mem_barrier();
		if (comp->status == GHCI_VM_UNMAP_NEED_BUF && attempt == 0) {
			uint32_t req_bytes = comp->required_bytes;
			GHCI_DMA_BUF big_buf;

			if (req_bytes < comp_buf.size_bytes || req_bytes > (16u * 1024u * 1024u)) {
				st = STATUS_UNSUCCESSFUL;
				break;
			}
			req_bytes = (req_bytes + 4095u) & ~4095u;
			memset(&big_buf, 0, sizeof(big_buf));
			if (a->alloc_dma_fn == NULL ||
			    a->alloc_dma_fn(a, req_bytes, 64u, a->effective_host_limit, &big_buf) != 0) {
				st = STATUS_NO_MEMORY;
				break;
			}
			comp_buf = big_buf;
			is_temp_buf = 1u;
			continue;
		}

		/* W-50: INVALID_SESSION (1) on a faulted/closed session means no live PTEs remain. */
		if (comp->status == GHCI_VM_UNMAP_INVALID_SESSION) {
			st = STATUS_SUCCESS;
			break;
		}

		if (comp->status != GHCI_VM_UNMAP_OK) {
			st = STATUS_UNSUCCESSFUL;
			break;
		}

		/* Reclaim freed intermediate page-table pages AFTER fence completion (W-18, W-38). */
		{
			uint32_t max_ent = (comp_buf.size_bytes > sizeof(GhciVmUnmapComp)) ?
					   (uint32_t)((comp_buf.size_bytes - sizeof(GhciVmUnmapComp)) /
						      sizeof(GhciVmUnmapEntry)) : 0u;
			uint32_t n = comp->written_count;
			uint32_t i;

			if (n > max_ent)
				n = max_ent;
			for (i = 0; i < n; i++)
				reclaim_vm_pt_range(a, vm, comp->entries[i].pa, comp->entries[i].bytes);
		}

		st = STATUS_SUCCESS;
		break;
	}

	if (is_temp_buf && a->free_dma_fn != NULL)
		a->free_dma_fn(a, &comp_buf);

	return st;
}

/*
 * Closes a resident hardware session slot and releases its page tables ONLY
 * after CMD_SESSION_CLOSE + fence completes (W-40).
 * Caller holds a->vm_op_mutex (NOT ring.lock).
 */
static NTSTATUS
emit_hw_session_close_locked(
	GHCI_ADAPTER *a,
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *victim)
{
	uint32_t dwords = sizeof(GhciCmdSessionClose) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (!victim->hw_session_open)
		return STATUS_SUCCESS;

	for (;;) {
		st = ghci_ring_lock_with_space(a, dwords * 2u);
		if (!NT_SUCCESS(st))
			return st;
		pkt = ghci_ring_reserve_locked(a, dwords);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}

	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_session_close(&w, victim->logical_session_id);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	/* MUST wait for fence completion before freeing PT pages (spec §11.2 l.2506, W-40). */
	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	lru_remove(m, victim);
	victim->hw_session_open = 0u;
	free_vm_pt_allocs(a, victim);
	if (m->open_count > 0)
		m->open_count--;

	m->session_close_count++;
	return STATUS_SUCCESS;
}

/*
 * Allocates an initial page table if needed (evicting LRU victims if the PT
 * pool is full, W-41) and opens a hardware session slot.
 * Caller holds a->vm_op_mutex (NOT ring.lock).
 */
static NTSTATUS
emit_hw_session_open_locked(
	GHCI_ADAPTER *a,
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	uint32_t dwords = sizeof(GhciCmdSessionOpen) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t init_pa = 0;
	uint32_t init_bytes = 0;
	uint32_t align;
	NTSTATUS st;
	int rc;

	if (a->cap_mmu) {
		align = a->pt_mem_info.init_pt_align;
		if (align < 4096u)
			align = 4096u;

		rc = ghci_pt_alloc_with_evict_locked(a,
						     vm,
						     a->pt_mem_info.init_pt_bytes,
						     align,
						     &vm->init_pt);
		if (rc != 0)
			return STATUS_NO_MEMORY;

		if (!vm->init_pt.is_vram && vm->init_pt.cpu_va != NULL)
			memset(vm->init_pt.cpu_va, 0, vm->init_pt.size_bytes);
		init_pa = vm->init_pt.dma_pa;
		init_bytes = vm->init_pt.size_bytes;
	}

	for (;;) {
		st = ghci_ring_lock_with_space(a, dwords * 2u);
		if (!NT_SUCCESS(st)) {
			if (vm->init_pt.dma_pa != 0)
				ghci_pt_free_mem(a, &vm->init_pt);
			return st;
		}
		pkt = ghci_ring_reserve_locked(a, dwords);
		if (pkt != NULL)
			break;
		ghci_lock_release(&a->ring.lock);
	}

	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_session_open_ex(&w,
				      vm->logical_session_id,
				      vm->is_protected ? GHCI_SESSION_FLAG_PROTECTED : 0u,
				      init_pa,
				      init_bytes);
	ghci_ring_commit(a);
	ghci_lock_release(&a->ring.lock);

	vm->hw_session_open = 1u;
	m->open_count++;
	m->session_open_count++;
	lru_push_front(m, vm);

	return STATUS_SUCCESS;
}
