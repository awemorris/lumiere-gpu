/*
 * Lumiere GPU — Software Session-Slot Virtualizer & Shadow VMA Manager
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_session.h"
#include "ghci_ring.h"
#include "ghci_pkt_emit.h"

static void
lru_remove(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm)
{
	if (vm->lru_prev)
		vm->lru_prev->lru_next = vm->lru_next;
	else if (m->lru_head == vm)
		m->lru_head = vm->lru_next;

	if (vm->lru_next)
		vm->lru_next->lru_prev = vm->lru_prev;
	else if (m->lru_tail == vm)
		m->lru_tail = vm->lru_prev;

	vm->lru_prev = NULL;
	vm->lru_next = NULL;
}

static void
lru_push_front(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm)
{
	vm->lru_prev = NULL;
	vm->lru_next = m->lru_head;
	if (m->lru_head)
		m->lru_head->lru_prev = vm;
	else
		m->lru_tail = vm;
	m->lru_head = vm;
}

static void
lru_touch(GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm)
{
	if (m->lru_head == vm)
		return;
	lru_remove(m, vm);
	lru_push_front(m, vm);
}

static void
free_vm_pt_allocs(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm)
{
	GHCI_PT_ALLOC *cur = vm->pt_allocs;
	while (cur) {
		GHCI_PT_ALLOC *next = cur->next;
		if (a->free_dma_fn)
			a->free_dma_fn(a, &cur->buf);
		ghci_kfree(cur);
		cur = next;
	}
	vm->pt_allocs = NULL;
	if (vm->init_pt.cpu_va && a->free_dma_fn)
		a->free_dma_fn(a, &vm->init_pt);
	memset(&vm->init_pt, 0, sizeof(vm->init_pt));
}

static uint16_t
alloc_logical_session_id(GHCI_SESSION_MGR *m)
{
	uint32_t tries;

	for (tries = 0; tries < 65534u; tries++) {
		uint16_t cand = m->next_id_cursor;
		GHCI_PROCESS_VM *it;
		bool in_use = false;

		m->next_id_cursor++;
		if (m->next_id_cursor > GHCI_SESSION_CLIENT_MAX ||
		    m->next_id_cursor < GHCI_SESSION_CLIENT_MIN)
			m->next_id_cursor = GHCI_SESSION_CLIENT_MIN;

		for (it = m->all_vms; it; it = it->all_next) {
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

static NTSTATUS
emit_hw_vm_map(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm,
	       uint64_t gpu_va, uint64_t phys, uint64_t size, uint32_t vm_flags)
{
	GhciVmMapComp *comp = (GhciVmMapComp *)a->vm_comp_buf.cpu_va;
	uint64_t pt_pa = 0;
	uint32_t pt_bytes = 0;
	uint32_t attempts;

	for (attempts = 0; attempts < 4u; attempts++) {
		uint32_t dwords = sizeof(GhciCmdVmMap) / 4u;
		uint32_t *pkt;
		GhciPktWriter w;
		NTSTATUS st;

		memset(comp, 0, sizeof(*comp));
		pkt = ghci_ring_begin_packet(a, dwords);
		if (!pkt)
			return STATUS_TIMEOUT;
		ghci_pkt_writer_init(&w, pkt, dwords);
		ghci_pkt_emit_vm_map(&w, vm->logical_session_id, vm_flags,
				     gpu_va, phys, size, pt_pa, pt_bytes,
				     a->vm_comp_buf.dma_pa);
		ghci_ring_commit(a);

		st = ghci_ring_emit_fence_and_wait(a, NULL);
		if (!NT_SUCCESS(st))
			return st;

		if (comp->status == GHCI_VM_MAP_OK)
			return STATUS_SUCCESS;

		if (comp->status == GHCI_VM_MAP_NEED_PT_MEM && a->cap_mmu) {
			GHCI_PT_ALLOC *pa_node = (GHCI_PT_ALLOC *)ghci_kalloc(sizeof(*pa_node));
			uint32_t req_bytes = comp->required_bytes ?
					     comp->required_bytes : a->pt_mem_info.table_page_bytes;
			uint32_t req_align = comp->required_align ?
					     comp->required_align : a->pt_mem_info.table_page_align;
			if (!pa_node)
				return STATUS_NO_MEMORY;
			if (req_align < 64u)
				req_align = 4096u;
			if (a->alloc_dma_fn(a, req_bytes, req_align, a->host_limit,
					    &pa_node->buf) != 0) {
				ghci_kfree(pa_node);
				return STATUS_NO_MEMORY;
			}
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

static NTSTATUS
emit_hw_vm_unmap(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm,
		 uint64_t gpu_va, uint64_t size)
{
	uint32_t dwords = sizeof(GhciCmdVmUnmap) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;

	pkt = ghci_ring_begin_packet(a, dwords);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_vm_unmap(&w, vm->logical_session_id, gpu_va, size,
			       a->vm_comp_buf.dma_pa, a->vm_comp_buf.size_bytes);
	ghci_ring_commit(a);
	return ghci_ring_emit_fence_and_wait(a, NULL);
}

static NTSTATUS
emit_hw_session_close(GHCI_ADAPTER *a, GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *victim)
{
	uint32_t dwords = sizeof(GhciCmdSessionClose) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;
	NTSTATUS st;

	if (!victim->hw_session_open)
		return STATUS_SUCCESS;

	pkt = ghci_ring_begin_packet(a, dwords);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_session_close(&w, victim->logical_session_id);
	ghci_ring_commit(a);

	st = ghci_ring_emit_fence_and_wait(a, NULL);
	if (!NT_SUCCESS(st))
		return st;

	lru_remove(m, victim);
	victim->hw_session_open = 0;
	free_vm_pt_allocs(a, victim);
	if (m->open_count > 0)
		m->open_count--;
	m->session_close_count++;
	return STATUS_SUCCESS;
}

static NTSTATUS
emit_hw_session_open(GHCI_ADAPTER *a, GHCI_SESSION_MGR *m, GHCI_PROCESS_VM *vm)
{
	uint32_t dwords = sizeof(GhciCmdSessionOpen) / 4u;
	uint32_t *pkt;
	GhciPktWriter w;
	uint64_t init_pa = 0;
	uint32_t init_bytes = 0;

	if (a->cap_mmu) {
		uint32_t align = a->pt_mem_info.init_pt_align;
		if (align < 64u)
			align = 4096u;
		if (a->alloc_dma_fn(a, a->pt_mem_info.init_pt_bytes, align,
				    a->host_limit, &vm->init_pt) != 0)
			return STATUS_NO_MEMORY;
		memset(vm->init_pt.cpu_va, 0, vm->init_pt.size_bytes);
		init_pa = vm->init_pt.dma_pa;
		init_bytes = vm->init_pt.size_bytes;
	}

	pkt = ghci_ring_begin_packet(a, dwords);
	if (!pkt)
		return STATUS_TIMEOUT;
	ghci_pkt_writer_init(&w, pkt, dwords);
	ghci_pkt_emit_session_open(&w, vm->logical_session_id, init_pa, init_bytes);
	ghci_ring_commit(a);

	vm->hw_session_open = 1;
	m->open_count++;
	m->session_open_count++;
	lru_push_front(m, vm);
	return STATUS_SUCCESS;
}

NTSTATUS
ghci_session_mgr_init(GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m = (GHCI_SESSION_MGR *)ghci_kalloc(sizeof(*m));
	if (!m)
		return STATUS_NO_MEMORY;
	m->adapter = a;
	m->max_sessions = a->effective_max_sessions;
	m->next_id_cursor = GHCI_SESSION_CLIENT_MIN;
	ghci_lock_init(&m->lock);
	a->session_mgr = m;
	return STATUS_SUCCESS;
}

void
ghci_session_mgr_fini(GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *vm;

	if (!a || !a->session_mgr)
		return;
	m = a->session_mgr;
	vm = m->all_vms;
	while (vm) {
		GHCI_PROCESS_VM *next = vm->all_next;
		GHCI_VMA_EXTENT *ext = vm->vma_head;
		while (ext) {
			GHCI_VMA_EXTENT *enext = ext->next;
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

NTSTATUS
ghci_vm_create(GHCI_ADAPTER *a, uint8_t pinned, GHCI_PROCESS_VM **out_vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *vm;
	uint16_t sid;

	if (!a || !a->session_mgr || !out_vm)
		return STATUS_INVALID_PARAMETER;
	m = a->session_mgr;

	vm = (GHCI_PROCESS_VM *)ghci_kalloc(sizeof(*vm));
	if (!vm)
		return STATUS_NO_MEMORY;

	ghci_lock_acquire(&m->lock);
	sid = alloc_logical_session_id(m);
	if (sid == 0) {
		ghci_lock_release(&m->lock);
		ghci_kfree(vm);
		return STATUS_NO_MEMORY;
	}
	vm->logical_session_id = sid;
	vm->pinned = pinned;
	vm->all_next = m->all_vms;
	m->all_vms = vm;
	m->live_vm_count++;
	ghci_lock_release(&m->lock);

	*out_vm = vm;
	return STATUS_SUCCESS;
}

void
ghci_vm_destroy(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM **pp;
	GHCI_VMA_EXTENT *ext;

	if (!a || !a->session_mgr || !vm)
		return;
	m = a->session_mgr;

	ghci_lock_acquire(&m->lock);
	if (vm->hw_session_open)
		emit_hw_session_close(a, m, vm);

	for (pp = &m->all_vms; *pp; pp = &(*pp)->all_next) {
		if (*pp == vm) {
			*pp = vm->all_next;
			break;
		}
	}
	if (m->live_vm_count > 0)
		m->live_vm_count--;
	ghci_lock_release(&m->lock);

	ext = vm->vma_head;
	while (ext) {
		GHCI_VMA_EXTENT *enext = ext->next;
		ghci_kfree(ext);
		ext = enext;
	}
	free_vm_pt_allocs(a, vm);
	ghci_kfree(vm);
}

NTSTATUS
ghci_vm_map_range(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm,
		 uint64_t gpu_va, uint64_t phys, uint64_t size,
		 uint32_t vm_flags)
{
	GHCI_VMA_EXTENT *cur;
	GHCI_VMA_EXTENT *prev = NULL;
	GHCI_VMA_EXTENT *ext;
	NTSTATUS st = STATUS_SUCCESS;

	if (!a || !vm || size == 0)
		return STATUS_INVALID_PARAMETER;

	/* Coalesce with immediately preceding contiguous extent if possible */
	for (cur = vm->vma_head; cur && cur->gpu_va < gpu_va; cur = cur->next)
		prev = cur;

	if (prev &&
	    prev->gpu_va + prev->size == gpu_va &&
	    prev->phys + prev->size == phys &&
	    prev->vm_flags == vm_flags) {
		prev->size += size;
	} else {
		ext = (GHCI_VMA_EXTENT *)ghci_kalloc(sizeof(*ext));
		if (!ext)
			return STATUS_NO_MEMORY;
		ext->gpu_va = gpu_va;
		ext->phys = phys;
		ext->size = size;
		ext->vm_flags = vm_flags;
		ext->next = cur;
		if (prev)
			prev->next = ext;
		else
			vm->vma_head = ext;
		vm->vma_count++;
	}

	/* If HW session is open, emit CMD_VM_MAP immediately */
	if (vm->hw_session_open)
		st = emit_hw_vm_map(a, vm, gpu_va, phys, size, vm_flags);

	return st;
}

NTSTATUS
ghci_vm_unmap_range(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm,
		   uint64_t gpu_va, uint64_t size)
{
	GHCI_VMA_EXTENT *cur;
	GHCI_VMA_EXTENT *prev = NULL;
	uint64_t end = gpu_va + size;
	NTSTATUS st = STATUS_SUCCESS;

	if (!a || !vm || size == 0)
		return STATUS_INVALID_PARAMETER;

	cur = vm->vma_head;
	while (cur) {
		GHCI_VMA_EXTENT *next = cur->next;
		uint64_t cur_end = cur->gpu_va + cur->size;

		if (cur_end <= gpu_va) {
			prev = cur;
			cur = next;
			continue;
		}
		if (cur->gpu_va >= end)
			break;

		if (cur->gpu_va >= gpu_va && cur_end <= end) {
			/* Full removal */
			if (prev)
				prev->next = next;
			else
				vm->vma_head = next;
			ghci_kfree(cur);
			vm->vma_count--;
			cur = next;
			continue;
		} else if (cur->gpu_va < gpu_va && cur_end > end) {
			/* Split middle */
			GHCI_VMA_EXTENT *tail = (GHCI_VMA_EXTENT *)ghci_kalloc(sizeof(*tail));
			if (!tail)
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
			/* Trim tail */
			cur->size = gpu_va - cur->gpu_va;
		} else {
			/* Trim head */
			uint64_t delta = end - cur->gpu_va;
			cur->gpu_va = end;
			cur->phys += delta;
			cur->size -= delta;
		}
		prev = cur;
		cur = next;
	}

	if (vm->hw_session_open)
		st = emit_hw_vm_unmap(a, vm, gpu_va, size);

	return st;
}

NTSTATUS
ghci_vm_resolve_pa(GHCI_PROCESS_VM *vm, uint64_t gpu_va, uint64_t *out_pa)
{
	GHCI_VMA_EXTENT *cur;

	if (!vm || !out_pa)
		return STATUS_INVALID_PARAMETER;

	for (cur = vm->vma_head; cur; cur = cur->next) {
		if (gpu_va >= cur->gpu_va && gpu_va < cur->gpu_va + cur->size) {
			*out_pa = cur->phys + (gpu_va - cur->gpu_va);
			return STATUS_SUCCESS;
		}
	}
	return STATUS_INVALID_PARAMETER;
}

NTSTATUS
ghci_acquire_hw_session(GHCI_ADAPTER *a, GHCI_PROCESS_VM *vm)
{
	GHCI_SESSION_MGR *m;
	GHCI_VMA_EXTENT *ext;
	NTSTATUS st;

	if (!a || !a->session_mgr || !vm)
		return STATUS_INVALID_PARAMETER;
	if (vm->guilty_fault)
		return STATUS_DEVICE_HUNG;

	m = a->session_mgr;
	if (m->max_sessions == 0)
		return STATUS_NOT_SUPPORTED;

	if (vm->hw_session_open) {
		lru_touch(m, vm);
		return STATUS_SUCCESS;
	}

	/* Evict LRU victim only when open_count == max_sessions */
	if (m->open_count >= m->max_sessions) {
		GHCI_PROCESS_VM *victim = m->lru_tail;
		while (victim && victim->pinned && victim->lru_prev)
			victim = victim->lru_prev;
		if (!victim)
			victim = m->lru_tail;
		if (!victim)
			return STATUS_UNSUCCESSFUL;

		st = emit_hw_session_close(a, m, victim);
		if (!NT_SUCCESS(st))
			return st;
		m->eviction_count++;
	}

	st = emit_hw_session_open(a, m, vm);
	if (!NT_SUCCESS(st))
		return st;

	/* Replay Shadow VMA extents into newly opened HW session */
	for (ext = vm->vma_head; ext; ext = ext->next) {
		st = emit_hw_vm_map(a, vm, ext->gpu_va, ext->phys,
				    ext->size, ext->vm_flags);
		if (!NT_SUCCESS(st))
			return st;
		m->replay_map_count++;
	}

	return STATUS_SUCCESS;
}

void
ghci_session_handle_fault(GHCI_ADAPTER *a, uint16_t session_id)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;

	if (!a || !a->session_mgr || session_id == GHCI_SESSION_KERNEL)
		return;
	m = a->session_mgr;

	for (it = m->all_vms; it; it = it->all_next) {
		if (it->logical_session_id == session_id) {
			it->guilty_fault = 1;
			if (it->hw_session_open) {
				emit_hw_session_close(a, m, it);
			}
			break;
		}
	}
}

void
ghci_session_invalidate_all_hw(GHCI_ADAPTER *a)
{
	GHCI_SESSION_MGR *m;
	GHCI_PROCESS_VM *it;

	if (!a || !a->session_mgr)
		return;
	m = a->session_mgr;

	for (it = m->all_vms; it; it = it->all_next) {
		if (it->hw_session_open) {
			lru_remove(m, it);
			it->hw_session_open = 0;
			free_vm_pt_allocs(a, it);
		}
	}
	m->open_count = 0;
}
