/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Software session-slot virtualizer and shadow VMA manager.
 */

#include "ghci_session.h"
#include "ghci_hw.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

static void lru_remove(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static void lru_push_front(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static void lru_touch(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);
static void free_vm_pt_allocs(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm);
static uint16_t alloc_logical_session_id(GHCI_SESSION_MGR *m);
static NTSTATUS emit_hw_vm_map(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t phys, uint64_t size, uint32_t vm_flags);
static NTSTATUS emit_hw_vm_unmap(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t size);
static NTSTATUS emit_hw_session_close(GHCI_ADAPTER *a, GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *victim);
static NTSTATUS emit_hw_session_open(GHCI_ADAPTER *a, GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm);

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

	/* Initializes slot limits, ID cursor, and spinlock. */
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

	/* Ignores adapters without an initialized session manager. */
	if (a == NULL || a->session_mgr == NULL)
		return;

	m = a->session_mgr;
	vm = m->all_vms;

	/* Walks every registered VM and frees its extents, PT pages, and record. */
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

	/* Rejects missing adapter, session manager, or output pointer. */
	if (a == NULL || a->session_mgr == NULL || out_vm == NULL)
		return STATUS_INVALID_PARAMETER;

	if (is_protected && (!a->cap_protected_mem || !a->cap_mmu))
		return STATUS_NOT_SUPPORTED;

	m = a->session_mgr;

	/* Allocates the process VM tracking structure. */
	vm = (GHCI_PROCESS_VM *)ghci_kalloc(sizeof(*vm));
	if (vm == NULL)
		return STATUS_NO_MEMORY;

	/* Allocates a unique logical session ID and registers the VM. */
	ghci_lock_acquire(&m->lock);

	sid = alloc_logical_session_id(m);
	if (sid == 0) {
		ghci_lock_release(&m->lock);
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

	*out_vm = vm;

	/* Succeeded: process VM created and registered. */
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

	/* Ignores missing adapter, session manager, or VM handle. */
	if (a == NULL || a->session_mgr == NULL || vm == NULL)
		return;

	m = a->session_mgr;

	/* Closes the hardware session if open and unlinks vm from all_vms. */
	ghci_lock_acquire(&m->lock);

	if (vm->hw_session_open)
		emit_hw_session_close(a, m, vm);

	for (pp = &m->all_vms; *pp != NULL; pp = &(*pp)->all_next) {
		if (*pp == vm) {
			*pp = vm->all_next;
			break;
		}
	}

	if (m->live_vm_count > 0)
		m->live_vm_count--;

	ghci_lock_release(&m->lock);

	/* Frees all shadow VMA extents and page-table allocations. */
	ext = vm->vma_head;
	while (ext != NULL) {
		enext = ext->next;
		ghci_kfree(ext);
		ext = enext;
	}

	free_vm_pt_allocs(a, vm);
	ghci_kfree(vm);
}

/*
 * Inserts a mapping into the shadow VMA, coalescing contiguous extents,
 * and emits CMD_VM_MAP immediately if the hardware session is open.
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

	prev = NULL;

	/* Rejects null handles or zero-sized mappings. */
	if (a == NULL || vm == NULL || size == 0)
		return STATUS_INVALID_PARAMETER;

	/* Flat-physical + local-VRAM skips CMD_VM_MAP (§3.2.0, §11.2). */
	if (!ghci_adapter_has_sessions(a))
		return STATUS_SUCCESS;

	/* GHCI 1.1 protected memory mapping validation (§11.6). */
	if ((vm_flags & GHCI_VM_FLAG_PROTECTED) != 0) {
		if (!a->cap_protected_mem || !vm->is_protected)
			return STATUS_NOT_SUPPORTED;
		if (a->vram_size != 0) {
			uint64_t vram_end = a->vram_base + a->vram_size;
			uint64_t fw_end = a->fw_vram_base + a->fw_vram_size;

			if (phys < a->vram_base || phys > vram_end - size)
				return STATUS_ACCESS_VIOLATION;
			if (a->fw_vram_size != 0 &&
			    phys < fw_end && phys + size > a->fw_vram_base)
				return STATUS_ACCESS_VIOLATION;
		}
	}

	/* Locates the sorted insertion point in the shadow VMA list. */
	for (cur = vm->vma_head; cur != NULL && cur->gpu_va < gpu_va; cur = cur->next)
		prev = cur;

	/* Coalesces with the preceding extent when VA, PA, and flags are contiguous. */
	if (prev != NULL &&
	    prev->gpu_va + prev->size == gpu_va &&
	    prev->phys + prev->size == phys &&
	    prev->vm_flags == vm_flags) {
		prev->size += size;
	} else {
		ext = (GHCI_VMA_EXTENT *)ghci_kalloc(sizeof(*ext));
		if (ext == NULL)
			return STATUS_NO_MEMORY;

		ext->gpu_va = gpu_va;
		ext->phys = phys;
		ext->size = size;
		ext->vm_flags = vm_flags;
		ext->next = cur;
		if (prev != NULL) {
			prev->next = ext;
		} else {
			vm->vma_head = ext;
		}

		vm->vma_count++;
	}

	/* Propagates the mapping to hardware immediately if the session is resident. */
	if (vm->hw_session_open) {
		st = emit_hw_vm_map(a, vm, gpu_va, phys, size, vm_flags);
		if (!NT_SUCCESS(st))
			return st;
	}

	/* Succeeded: shadow VMA updated. */
	return STATUS_SUCCESS;
}

/*
 * Removes or splits overlapping shadow VMA extents for [gpu_va, gpu_va + size)
 * and emits CMD_VM_UNMAP if the hardware session is open.
 */
NTSTATUS
ghci_vm_unmap_range(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t size)
{
	GHCI_VMA_EXTENT *cur;
	GHCI_VMA_EXTENT *prev;
	GHCI_VMA_EXTENT *next;
	GHCI_VMA_EXTENT *tail;
	uint64_t end;
	uint64_t cur_end;
	uint64_t delta;
	NTSTATUS st;

	prev = NULL;
	end = gpu_va + size;

	/* Rejects null handles or zero-sized unmap requests. */
	if (a == NULL || vm == NULL || size == 0)
		return STATUS_INVALID_PARAMETER;

	/* Walks sorted extents and removes, trims, or splits overlaps. */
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
			/* Removes an extent fully covered by the unmap range. */
			if (prev != NULL) {
				prev->next = next;
			} else {
				vm->vma_head = next;
			}

			ghci_kfree(cur);
			vm->vma_count--;
			cur = next;
			continue;
		} else if (cur->gpu_va < gpu_va && cur_end > end) {
			/* Splits an extent that strictly contains the unmap hole. */
			tail = (GHCI_VMA_EXTENT *)ghci_kalloc(sizeof(*tail));
			if (tail == NULL)
				return STATUS_NO_MEMORY;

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
			/* Trims the trailing portion of the extent. */
			cur->size = gpu_va - cur->gpu_va;
		} else {
			/* Trims the leading portion of the extent. */
			delta = end - cur->gpu_va;
			cur->gpu_va = end;
			cur->phys += delta;
			cur->size -= delta;
		}

		prev = cur;
		cur = next;
	}

	/* Propagates the unmap to hardware immediately if the session is resident. */
	if (vm->hw_session_open) {
		st = emit_hw_vm_unmap(a, vm, gpu_va, size);
		if (!NT_SUCCESS(st))
			return st;
	}

	/* Succeeded: shadow VMA unmapped. */
	return STATUS_SUCCESS;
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

	/* Rejects null VM or output pointers. */
	if (vm == NULL || out_pa == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Searches the shadow VMA list for an extent containing gpu_va. */
	for (cur = vm->vma_head; cur != NULL; cur = cur->next) {
		if (gpu_va >= cur->gpu_va && gpu_va < cur->gpu_va + cur->size) {
			*out_pa = cur->phys + (gpu_va - cur->gpu_va);

			/* Succeeded: GPUVA resolved to physical address. */
			return STATUS_SUCCESS;
		}
	}

	/* Address is not mapped in this process VM. */
	return STATUS_INVALID_PARAMETER;
}

/*
 * Ensures vm holds an open hardware session slot, evicting an LRU victim if
 * all hardware slots are occupied and replaying vm's shadow VMA.
 */
NTSTATUS
ghci_acquire_hw_session(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *victim;
	GHCI_VMA_EXTENT *ext;
	NTSTATUS st;

	/* Rejects invalid adapter, session manager, or VM handles. */
	if (a == NULL || a->session_mgr == NULL || vm == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Refuses hardware residency for a VM invalidated by a fault. */
	if (vm->guilty_fault)
		return STATUS_DEVICE_HUNG;

	m = a->session_mgr;
	if (m->max_sessions == 0)
		return STATUS_NOT_SUPPORTED;

	/* Refreshes LRU position when the session is already open on hardware. */
	if (vm->hw_session_open) {
		lru_touch(m, vm);
		return STATUS_SUCCESS;
	}

	/* Evicts the least-recently-used unpinned victim when all slots are full. */
	if (m->open_count >= m->max_sessions) {
		victim = m->lru_tail;
		while (victim != NULL && victim->pinned && victim->lru_prev != NULL)
			victim = victim->lru_prev;

		if (victim == NULL)
			victim = m->lru_tail;

		if (victim == NULL)
			return STATUS_UNSUCCESSFUL;

		st = emit_hw_session_close(a, m, victim);
		if (!NT_SUCCESS(st))
			return st;

		m->eviction_count++;
	}

	/* Opens the hardware session slot for vm. */
	st = emit_hw_session_open(a, m, vm);
	if (!NT_SUCCESS(st))
		return st;

	/* Replays all shadow VMA extents into the newly opened hardware session. */
	for (ext = vm->vma_head; ext != NULL; ext = ext->next) {
		st = emit_hw_vm_map(a, vm, ext->gpu_va, ext->phys, ext->size, ext->vm_flags);
		if (!NT_SUCCESS(st))
			return st;

		m->replay_map_count++;
	}

	/* Succeeded: hardware session is open and populated. */
	return STATUS_SUCCESS;
}

/*
 * Marks the faulting process VM as guilty and closes its hardware session.
 */
void
ghci_session_handle_fault(
	GHCI_ADAPTER *a,
	uint16_t session_id)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;

	/* Ignores invalid adapters or faults attributed to kernel Session 0. */
	if (a == NULL || a->session_mgr == NULL || session_id == GHCI_SESSION_KERNEL)
		return;

	m = a->session_mgr;

	ghci_lock_acquire(&m->lock);
	/* Hardware auto-closes faulted sessions; retire KMD slot bookkeeping without touching ring in IRQ/DPC. */
	for (it = m->all_vms; it != NULL; it = it->all_next) {
		if (it->logical_session_id == session_id) {
			it->guilty_fault = 1;
			if (it->hw_session_open) {
				lru_remove(m, it);
				it->hw_session_open = 0;
				free_vm_pt_allocs(a, it);
				if (m->open_count > 0)
					m->open_count--;
				m->session_close_count++;
			}
			break;
		}
	}
	ghci_lock_release(&m->lock);
}

/*
 * Marks all hardware sessions closed after a whole-device reset so the next
 * submission lazily reopens and replays each VM's shadow VMA.
 */
void
ghci_session_invalidate_all_hw(
	GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;

	/* Ignores adapters without an initialized session manager. */
	if (a == NULL || a->session_mgr == NULL)
		return;

	m = a->session_mgr;

	/* Clears residency state and frees old page-table pages for every VM. */
	for (it = m->all_vms; it != NULL; it = it->all_next) {
		if (it->hw_session_open) {
			lru_remove(m, it);
			it->hw_session_open = 0;
			free_vm_pt_allocs(a, it);
		}
	}

	m->open_count = 0;
}

/* Unlinks vm from the active hardware session LRU list. */
static void
lru_remove(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	/* Detaches the previous link or updates the list head. */
	if (vm->lru_prev != NULL) {
		vm->lru_prev->lru_next = vm->lru_next;
	} else if (m->lru_head == vm) {
		m->lru_head = vm->lru_next;
	}

	/* Detaches the next link or updates the list tail. */
	if (vm->lru_next != NULL) {
		vm->lru_next->lru_prev = vm->lru_prev;
	} else if (m->lru_tail == vm) {
		m->lru_tail = vm->lru_prev;
	}

	vm->lru_prev = NULL;
	vm->lru_next = NULL;
}

/* Inserts vm at the most-recently-used head of the LRU list. */
static void
lru_push_front(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	/* Links vm ahead of the current MRU head. */
	vm->lru_prev = NULL;
	vm->lru_next = m->lru_head;
	if (m->lru_head != NULL) {
		m->lru_head->lru_prev = vm;
	} else {
		m->lru_tail = vm;
	}

	m->lru_head = vm;
}

/* Moves vm to the MRU head of the LRU list. */
static void
lru_touch(
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	/* Skips relinking when vm is already at the MRU head. */
	if (m->lru_head == vm)
		return;

	lru_remove(m, vm);
	lru_push_front(m, vm);
}

/* Frees all driver-allocated page-table DMA buffers owned by vm. */
static void
free_vm_pt_allocs(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm)
{
	GHCI_PT_ALLOC *cur;
	GHCI_PT_ALLOC *next;

	/* Frees every auxiliary page-table page allocated on demand. */
	cur = vm->pt_allocs;
	while (cur != NULL) {
		next = cur->next;
		ghci_pt_free_mem(a, &cur->buf);

		ghci_kfree(cur);
		cur = next;
	}

	vm->pt_allocs = NULL;

	/* Frees the initial root page table if one was allocated. */
	if (vm->init_pt.dma_pa != 0)
		ghci_pt_free_mem(a, &vm->init_pt);

	memset(&vm->init_pt, 0, sizeof(vm->init_pt));
}

/* Allocates an unused 16-bit client logical session ID. */
static uint16_t
alloc_logical_session_id(
	GHCI_SESSION_MGR *m)
{
	uint32_t tries;
	uint16_t cand;
	GHCI_PROCESS_VM *it;
	bool in_use;

	/* Scans the 16-bit client ID space starting from next_id_cursor. */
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

	/* All 65534 client session IDs are currently in use. */
	return 0;
}

/* Emits CMD_VM_MAP and supplies page-table pages if the MMU requests memory. */
static NTSTATUS
emit_hw_vm_map(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t phys,
	uint64_t size,
	uint32_t vm_flags)
{
	GhciVmMapComp *comp;
	uint64_t pt_pa;
	uint32_t pt_bytes;
	uint32_t attempts;
	uint32_t dwords;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;
	GHCI_PT_ALLOC *pa_node;
	uint32_t req_bytes;
	uint32_t req_align;
	int rc;

	comp = (GhciVmMapComp *)a->vm_comp_buf.cpu_va;
	pt_pa = 0;
	pt_bytes = 0;

	/* Retries up to 4 times to satisfy multi-level page-table page requests. */
	for (attempts = 0; attempts < 4u; attempts++) {
		dwords = sizeof(GhciCmdVmMap) / 4u;
		memset(comp, 0, sizeof(*comp));

		pkt = ghci_ring_begin_packet(a, dwords);
		if (pkt == NULL)
			return STATUS_IO_TIMEOUT;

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

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;

		if (comp->status == GHCI_VM_MAP_OK)
			return STATUS_SUCCESS;

		/* Allocates a page-table page if the command processor requests one. */
		if (comp->status == GHCI_VM_MAP_NEED_PT_MEM && a->cap_mmu) {
			pa_node = (GHCI_PT_ALLOC *)ghci_kalloc(sizeof(*pa_node));
			if (pa_node == NULL)
				return STATUS_NO_MEMORY;

			req_bytes = a->pt_mem_info.table_page_bytes;
			if (comp->required_bytes != 0)
				req_bytes = comp->required_bytes;

			req_align = a->pt_mem_info.table_page_align;
			if (comp->required_align != 0)
				req_align = comp->required_align;
			if (req_align < 64u)
				req_align = 4096u;

			rc = ghci_pt_alloc_mem(a, req_bytes, req_align, &pa_node->buf);
			if (rc != 0) {
				ghci_kfree(pa_node);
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

	/* Exceeded maximum page-table allocation retries for one map request. */
	return STATUS_UNSUCCESSFUL;
}

/* Emits CMD_VM_UNMAP and waits for completion. */
static NTSTATUS
emit_hw_vm_unmap(
	GHCI_ADAPTER *a,
	GHCI_PROCESS_VM *vm,
	uint64_t gpu_va,
	uint64_t size)
{
	uint32_t dwords;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	dwords = sizeof(GhciCmdVmUnmap) / 4u;

	/* Submits CMD_VM_UNMAP for the target session and VA range. */
	pkt = ghci_ring_begin_packet(a, dwords);
	if (pkt == NULL)
		return STATUS_IO_TIMEOUT;

	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_vm_unmap(&w,
			       vm->logical_session_id,
			       gpu_va,
			       size,
			       a->vm_comp_buf.dma_pa,
			       a->vm_comp_buf.size_bytes);
	ghci_ring_commit(a);

	/* Waits for the hardware unmap and TLB shootdown to finish. */
	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	/* Succeeded: hardware VA range unmapped. */
	return STATUS_SUCCESS;
}

/* Closes a resident hardware session slot and releases its page tables. */
static NTSTATUS
emit_hw_session_close(
	GHCI_ADAPTER *a,
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *victim)
{
	uint32_t dwords;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	dwords = sizeof(GhciCmdSessionClose) / 4u;

	/* Returns immediately if the victim is not currently resident. */
	if (!victim->hw_session_open)
		return STATUS_SUCCESS;

	/* Submits CMD_SESSION_CLOSE and waits for the slot to drain. */
	pkt = ghci_ring_begin_packet(a, dwords);
	if (pkt == NULL)
		return STATUS_IO_TIMEOUT;

	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_session_close(&w, victim->logical_session_id);
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	/* Retires the victim from the LRU list and frees its page tables. */
	lru_remove(m, victim);
	victim->hw_session_open = 0;
	free_vm_pt_allocs(a, victim);
	if (m->open_count > 0)
		m->open_count--;

	m->session_close_count++;

	/* Succeeded: hardware session slot closed. */
	return STATUS_SUCCESS;
}

/* Allocates an initial page table if needed and opens a hardware session slot. */
static NTSTATUS
emit_hw_session_open(
	GHCI_ADAPTER *a,
	GHCI_SESSION_MGR *m,
	GHCI_PROCESS_VM *vm)
{
	uint32_t dwords;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t init_pa;
	uint32_t init_bytes;
	uint32_t align;
	int rc;

	dwords = sizeof(GhciCmdSessionOpen) / 4u;
	init_pa = 0;
	init_bytes = 0;

	/* Allocates the root page table when the hardware MMU is enabled:
	 * VRAM carveout on discrete, host DMA on UMA (§11.2 l.2455-2458). */
	if (a->cap_mmu) {
		align = a->pt_mem_info.init_pt_align;
		if (align < 64u)
			align = 4096u;

		rc = ghci_pt_alloc_mem(a,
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

	/* Emits CMD_SESSION_OPEN and registers the VM at the MRU head. */
	pkt = ghci_ring_begin_packet(a, dwords);
	if (pkt == NULL) {
		if (vm->init_pt.dma_pa != 0)
			ghci_pt_free_mem(a, &vm->init_pt);
		return STATUS_IO_TIMEOUT;
	}

	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_session_open_ex(&w,
				      vm->logical_session_id,
				      vm->is_protected ? GHCI_SESSION_FLAG_PROTECTED : 0u,
				      init_pa,
				      init_bytes);
	ghci_ring_commit(a);

	vm->hw_session_open = 1;
	m->open_count++;
	m->session_open_count++;
	lru_push_front(m, vm);

	/* Succeeded: hardware session slot opened. */
	return STATUS_SUCCESS;
}
