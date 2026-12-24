/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mmu.c: autonomous multi-level page table and TLB management in CP firmware.
 *
 * Supports both legacy 32-bit 2-level (4B entries) and 64-bit 2/3/4-level
 * (8B entries, 512 per 4 KiB page) formats matching rtl/gpu/mmu/atg_mmu_walker.v.
 * Dynamically inspects BOOT_CAPS (VA_BITS / PA_BITS) at init time, handles
 * VM_MAP and VM_UNMAP commands, in-flight memory draining, race-free TLB
 * invalidations, and session reclamation.
 * See spec/gpu/mmu/atg_mmu.md and docs/noc_and_mmu_architecture.md §3.1.
 */

#include "fw.h"
#include "hw.h"
#include "ghci_cmd.h"
#include "ghci_frame.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "ghci_v003.h"

#define MMU_HW_SLOTS 16u
#define MMU_GLOBAL_MAPS 64u
#define MMU_PTE_PA_MASK 0x0000FFFFFFFFF000ull
#define MMU_PTE_PROT (1ull << 56)

struct mmu_slot {
	uint32_t session_id;
	uint64_t root_pt;
	int active;
	int faulted;
	int is_protected;
};

/* Hardware MMU slots: slot 0 = kernel (0x0000), slots 1..15 = client sessions */
static struct mmu_slot mmu_slots[MMU_HW_SLOTS];
static uint64_t mmu_global_root;
static int walker_present;
static uint32_t mmu_va_bits = 32u;
static uint32_t mmu_pa_bits = 40u;
static uint32_t mmu_levels = 3u;
static int mmu_64bit = 1;

/* PA-level protected memory bitmap state (CAP_PROTECTED_MEMORY == 1) */
static int pmem_present;
static int fw_pmem_zero_done;
static uint64_t pmem_local_base;
static uint64_t pmem_local_bytes;
static uint64_t pmem_tbase;
static uint64_t pmem_tbytes;

static uint64_t mmu_pt_pa;
static uint32_t mmu_pt_rem;
static uint32_t mmu_pt_used;
static uint32_t mmu_pt_required_bytes;

void
fw_mmu_set_pt_mem(
	uint64_t pt_mem_pa,
	uint32_t pt_mem_bytes)
{
	mmu_pt_pa = pt_mem_pa;
	mmu_pt_rem = pt_mem_bytes;
	mmu_pt_used = 0u;
	mmu_pt_required_bytes = 4096u;
}

uint32_t
fw_mmu_used_pt_mem(void)
{
	return mmu_pt_used;
}

uint32_t
fw_mmu_required_pt_mem(void)
{
	return mmu_pt_required_bytes;
}

static uint64_t
mmu_alloc_pt_page(
	uint32_t session_id)
{
	uint64_t addr;

	(void)session_id;
	if (mmu_pt_rem >= 4096u && mmu_pt_pa != 0ull) {
		addr = mmu_pt_pa;
		mmu_pt_pa += 4096ull;
		mmu_pt_rem -= 4096u;
		mmu_pt_used += 4096u;
		return addr;
	}
	return 0ull;
}

static int
mmu_find_slot(
	uint32_t session_id)
{
	uint32_t i;

	if (session_id == GHCI_SESSION_KERNEL)
		return 0;
	for (i = 1u; i < MMU_HW_SLOTS; i++) {
		if (mmu_slots[i].active && mmu_slots[i].session_id == session_id)
			return (int)i;
	}
	return -1;
}

uint32_t
fw_mmu_hw_slot(
	uint32_t session_id)
{
	int s;

	s = mmu_find_slot(session_id);
	return (s > 0) ? (uint32_t)s : 0u;
}

int
fw_mmu_walker_present(void)
{
	return walker_present;
}

int
fw_mmu_pmem_enabled(void)
{
	return pmem_present;
}

int
fw_mmu_pmem_overlaps(
	uint64_t pa,
	uint64_t bytes)
{
	uint64_t end;

	if (!pmem_present || pmem_tbase == 0ull || pmem_tbytes == 0ull || bytes == 0ull)
		return 0;
	end = pa + bytes;
	if (end < pa)
		return 1;
	return (pa < pmem_tbase + pmem_tbytes && end > pmem_tbase) ? 1 : 0;
}

static uint32_t fw_wdt_hold_cnt = 0u;

void
fw_wdt_hold(
	int hold)
{
	uint32_t val;

	if (hold)
		fw_wdt_hold_cnt++;
	else if (fw_wdt_hold_cnt > 0u)
		fw_wdt_hold_cnt--;
	val = fw_pmem_zero_done ? HW_FW_PMEM_ZERO_DONE : 0u;
	if (fw_wdt_hold_cnt != 0u)
		val |= HW_FW_PMEM_WDT_HOLD;
	hw_write(HW_FW_PMEM_CTL, val);
}

int
fw_mmu_session_is_protected(
	uint32_t session_id)
{
	int s;

	if (session_id == GHCI_SESSION_KERNEL || session_id >= GHCI_SESSION_ALL)
		return 0;
	s = mmu_find_slot(session_id);
	return (s > 0 && mmu_slots[s].is_protected) ? 1 : 0;
}

/* Aligned buffers for line-aligned DMA transfers */
static uint8_t mmu_zero_line[FW_LINE_BYTES] __attribute__((aligned(FW_LINE_BYTES)));
static uint8_t mmu_read_line[FW_LINE_BYTES] __attribute__((aligned(FW_LINE_BYTES)));

static uint32_t
mmu_cap_word(
	uint32_t idx)
{
	hw_write(HW_CAPS_IDX, idx);
	return hw_read(HW_CAPS_DATA);
}

static void
pmem_inv_wait(void)
{
	uint32_t polls;

	for (polls = 0u; polls < 0x100000u; polls++) {
		if ((hw_read(HW_PMEM_INV_PEND) & 1u) == 0u)
			return;
	}
}

static void
pmem_invalidate(
	uint64_t first_pa,
	uint32_t pages)
{
	if (!pmem_present)
		return;
	pmem_inv_wait();
	hw_write(HW_PMEM_INV_G, (uint32_t)(first_pa >> 12));
	hw_write(HW_PMEM_INV_N, pages);
	pmem_inv_wait();
}

static int
pmem_in_vram(
	uint64_t pa,
	uint64_t size)
{
	uint64_t end;

	if (pmem_local_bytes == 0ull || size == 0ull)
		return 0;
	end = pa + size;
	if (end < pa)
		return 0;
	return (pa >= pmem_local_base && end <= pmem_local_base + pmem_local_bytes) ? 1 : 0;
}

static int
pmem_bitmap_get(
	uint64_t pa)
{
	uint64_t rel_g, byte_off, line;
	uint32_t off, old_mode;
	int err;

	if (!pmem_present || pmem_tbase == 0ull || !pmem_in_vram(pa, 4096ull))
		return 0;
	rel_g = (pa - pmem_local_base) >> 12;
	byte_off = rel_g >> 3;
	line = (pmem_tbase + byte_off) & ~(uint64_t)(FW_LINE_BYTES - 1u);
	off = (uint32_t)((pmem_tbase + byte_off) - line);
	old_mode = fw_dma_mode(FW_DMA_TBL | FW_DMA_NOCACHE);
	err = fw_dma_read64(line, mmu_read_line, 1);
	(void)fw_dma_mode(old_mode);
	if (err != 0)
		return -1;
	return (mmu_read_line[off] >> (rel_g & 7u)) & 1;
}

static int
pmem_bitmap_set_range(
	uint64_t first_pa,
	uint64_t size_bytes,
	int val)
{
	uint64_t cur_pa, end_pa;
	uint32_t old_mode;

	if (!pmem_present || pmem_tbase == 0ull)
		return 0;
	cur_pa = first_pa;
	end_pa = first_pa + size_bytes;
	old_mode = fw_dma_mode(FW_DMA_TBL | FW_DMA_NOCACHE);
	while (cur_pa < end_pa) {
		uint64_t rel_g = (cur_pa - pmem_local_base) >> 12;
		uint64_t byte_off = rel_g >> 3;
		uint64_t line = (pmem_tbase + byte_off) & ~(uint64_t)(FW_LINE_BYTES - 1u);
		uint32_t changed = 0u;
		if (fw_dma_read64(line, mmu_read_line, 1) != 0) {
			(void)fw_dma_mode(old_mode);
			return FW_VK_ERROR_DEVICE_LOST;
		}
		while (cur_pa < end_pa) {
			uint64_t rg = (cur_pa - pmem_local_base) >> 12;
			uint64_t bo = rg >> 3;
			uint64_t ln = (pmem_tbase + bo) & ~(uint64_t)(FW_LINE_BYTES - 1u);
			uint32_t off;
			uint8_t mask, nb;
			if (ln != line)
				break;
			off = (uint32_t)((pmem_tbase + bo) - line);
			mask = (uint8_t)(1u << (rg & 7u));
			nb = val ? (uint8_t)(mmu_read_line[off] | mask)
				 : (uint8_t)(mmu_read_line[off] & ~mask);
			if (nb != mmu_read_line[off]) {
				mmu_read_line[off] = nb;
				changed = 1u;
			}
			cur_pa += 4096ull;
		}
		if (changed) {
			if (fw_dma_write64(line, mmu_read_line, 1) != 0) {
				(void)fw_dma_mode(old_mode);
				return FW_VK_ERROR_DEVICE_LOST;
			}
		}
	}
	(void)fw_dma_mode(old_mode);
	pmem_invalidate(first_pa, (uint32_t)(size_bytes >> 12));
	return 0;
}

static int
pmem_zero_page(
	uint64_t pa)
{
	uint32_t offset, old_mode;

	(void)fw_store_flush();
	old_mode = fw_dma_mode(FW_DMA_PROT | FW_DMA_NOCACHE);
	for (offset = 0u; offset < 4096u; offset += FW_LINE_BYTES) {
		if (fw_dma_write64(pa + offset, mmu_zero_line, 1) != 0) {
			(void)fw_dma_mode(old_mode);
			return FW_VK_ERROR_DEVICE_LOST;
		}
	}
	(void)fw_dma_mode(old_mode);
	return 0;
}

static void
mmu_flush_l2_and_caches(void)
{
	fw_emit_begin_hw(NULL, 0u);
	fw_emit_ghci_fence_l2();
	fw_emit_op(GHCI_OP_INVALIDATE, 0x1Fu, NULL, 0u);
	(void)fw_emit_end();
	(void)fw_wait_units();
}

void
fw_pmem_boot_init(void)
{
	uint64_t tbase, off;
	uint32_t old_mode;

	if (!pmem_present || pmem_local_bytes == 0ull) {
		fw_pmem_zero_done = 1;
		hw_write(HW_FW_PMEM_CTL, HW_FW_PMEM_ZERO_DONE);
		return;
	}

	pmem_tbytes = ((((pmem_local_bytes >> 12) + 7ull) >> 3) + 4095ull) & ~4095ull;
	if (pmem_tbytes == 0ull || pmem_tbytes > pmem_local_bytes) {
		pmem_present = 0;
		fw_pmem_zero_done = 1;
		hw_write(HW_FW_PMEM_CTL, HW_FW_PMEM_ZERO_DONE);
		return;
	}

	hw_write(HW_FW_PMEM_CTL, HW_FW_PMEM_WDT_HOLD);
	tbase = ((uint64_t)hw_read(HW_PMEM_TBASE_HI_R) << 32) |
		(uint64_t)hw_read(HW_PMEM_TBASE_LO_R);
	if (tbase != 0ull) {
		/* Post-CTRL.RESET: zero every page whose bit survived reset, then clear bitmap. */
		pmem_tbase = tbase;
		for (off = 0ull; off < pmem_tbytes; off += FW_LINE_BYTES) {
			uint32_t b, dirty = 0u;
			old_mode = fw_dma_mode(FW_DMA_TBL | FW_DMA_NOCACHE);
			if (fw_dma_read64(pmem_tbase + off, mmu_read_line, 1) != 0) {
				(void)fw_dma_mode(old_mode);
				break;
			}
			(void)fw_dma_mode(old_mode);
			for (b = 0u; b < FW_LINE_BYTES; b++) {
				uint8_t v = mmu_read_line[b];
				uint32_t bit;
				if (v == 0u)
					continue;
				dirty = 1u;
				for (bit = 0u; bit < 8u; bit++) {
					if ((v & (1u << bit)) != 0u) {
						uint64_t rel_g = ((off + (uint64_t)b) << 3) + (uint64_t)bit;
						uint64_t pa = pmem_local_base + (rel_g << 12);
						if (pmem_in_vram(pa, 4096ull))
							(void)pmem_zero_page(pa);
					}
				}
			}
			if (dirty) {
				old_mode = fw_dma_mode(FW_DMA_TBL | FW_DMA_NOCACHE);
				(void)fw_dma_write64(pmem_tbase + off, mmu_zero_line, 1);
				(void)fw_dma_mode(old_mode);
			}
		}
		pmem_invalidate(0ull, 0u);
	} else {
		/* POR: place bitmap at top of VRAM, zero it, and program PMEM sub-bus. */
		pmem_tbase = pmem_local_base + pmem_local_bytes - pmem_tbytes;
		old_mode = fw_dma_mode(FW_DMA_TBL | FW_DMA_NOCACHE);
		for (off = 0ull; off < pmem_tbytes; off += FW_LINE_BYTES) {
			if (fw_dma_write64(pmem_tbase + off, mmu_zero_line, 1) != 0)
				break;
		}
		(void)fw_dma_mode(old_mode);
		hw_write(HW_PMEM_TBASE_HI_W, (uint32_t)(pmem_tbase >> 32));
		hw_write(HW_PMEM_TBASE_LO_W, (uint32_t)pmem_tbase);
		pmem_invalidate(0ull, 0u);
	}

	fw_pmem_zero_done = 1;
	hw_write(HW_FW_PMEM_CTL, HW_FW_PMEM_ZERO_DONE);
}

static int
mmu_clear_page(
	uint64_t base_addr)
{
	uint32_t offset;

	(void)fw_store_flush();
	for (offset = 0; offset < 4096u; offset += FW_LINE_BYTES) {
		if (fw_dma_write64(base_addr + offset, mmu_zero_line, 1) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
	}
	return 0;
}

static int
mmu_read_entry(
	uint64_t address,
	uint64_t *val_out)
{
	uint64_t line;
	uint32_t offset;
	uint64_t val64;
	uint32_t val32;

	(void)fw_store_flush();
	line = address & ~(uint64_t)(FW_LINE_BYTES - 1u);
	offset = (uint32_t)address & (FW_LINE_BYTES - 1u);

	if (fw_dma_read64(line, mmu_read_line, 1) != 0)
		return FW_VK_ERROR_DEVICE_LOST;

	if (mmu_64bit) {
		memcpy(&val64, &mmu_read_line[offset], 8);
		*val_out = val64;
		return 0;
	}
	memcpy(&val32, &mmu_read_line[offset], 4);
	*val_out = (uint64_t)val32;
	return 0;
}

static int
mmu_write_entry(
	uint64_t address,
	uint64_t val)
{
	uint32_t val32;

	(void)fw_store_flush();
	if (mmu_64bit) {
		if (fw_copy_out64(address, &val, 8) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
	} else {
		val32 = (uint32_t)val;
		if (fw_copy_out64(address, &val32, 4) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
	}
	return 0;
}

static uint32_t
mmu_level_index(
	uint64_t va,
	uint32_t lvl)
{
	uint32_t shift;
	uint32_t rem;

	if (!mmu_64bit) {
		shift = (lvl == 0u) ? 22u : 12u;
		return (uint32_t)(va >> shift) & 0x3FFu;
	}
	/* 64-bit: level 0 is root (top), level (mmu_levels-1) is leaf ([20:12]) */
	rem = (mmu_levels - 1u) - lvl;
	shift = 12u + rem * 9u;
	return (uint32_t)(va >> shift) & 0x1FFu;
}

void
fw_mmu_init(void)
{
	uint32_t i;
	uint32_t boot, caps, vpn_bits;

	memset(mmu_zero_line, 0, sizeof(mmu_zero_line));
	memset(mmu_slots, 0, sizeof(mmu_slots));
	mmu_global_root = 0ull;
	fw_wdt_hold_cnt = 0u;
	mmu_slots[0].active = 1;
	mmu_slots[0].session_id = GHCI_SESSION_KERNEL;
	(void)i;

	boot = hw_read(HW_BOOT_CAPS);
#ifdef FW_HOST
	caps = hw_read(HW_DEVICE_CAPS);
	walker_present = (boot != 0) ? ((boot & 2u) != 0) : ((caps & GHCI_CAP_MMU) != 0);
#elif defined(CONFIG_CP_AUTONOMOUS_MMU)
	walker_present = (CONFIG_CP_AUTONOMOUS_MMU != 0);
#else
	caps = hw_read(HW_DEVICE_CAPS);
	walker_present = (boot != 0) ? ((boot & 2u) != 0) : ((caps & GHCI_CAP_MMU) != 0);
#endif

	if (boot != 0) {
		mmu_va_bits = 30u + ((boot >> 8) & 0xFu);
		mmu_pa_bits = 40u + ((boot >> 12) & 0xFu);
	} else {
		mmu_va_bits = 32u;
		mmu_pa_bits = 40u;
	}

	mmu_64bit = (mmu_pa_bits > 32u) ? 1 : 0;
	if (!mmu_64bit) {
		mmu_levels = 2u;
	} else {
		vpn_bits = (mmu_va_bits > 12u) ? (mmu_va_bits - 12u) : 18u;
		if (vpn_bits <= 18u)
			mmu_levels = 2u;
		else if (vpn_bits <= 27u)
			mmu_levels = 3u;
		else
			mmu_levels = 4u;
	}

	pmem_present = 0;
	fw_pmem_zero_done = 0;
	pmem_local_base = (uint64_t)hw_read(HW_LOCAL_BASE);
	pmem_local_bytes = (uint64_t)hw_read(HW_LOCAL_BYTES);
	pmem_tbase = 0ull;
	pmem_tbytes = 0ull;
	if (walker_present && pmem_local_bytes != 0ull) {
		uint32_t blk_info = mmu_cap_word(GHCI_CAP_W_BLOCK_INFO);
		if ((blk_info & 0xFFFFu) >= 2u) {
			uint32_t feat2 = mmu_cap_word(GHCI_CAP_W_EXT_CAP_FEATURE2);
			if ((feat2 & GHCI_CAP2_PROTECTED_MEMORY) != 0u)
				pmem_present = 1;
		}
	}
}

static int
mmu_va_valid(
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	uint64_t end_va = gpu_va + size_bytes;
	uint64_t mask = (mmu_va_bits >= 64u) ? ~0ull : ((1ull << mmu_va_bits) - 1ull);

	if ((gpu_va & 0xFFFull) != 0ull || (size_bytes & 0xFFFull) != 0ull || size_bytes == 0ull)
		return 0;
	if (end_va < gpu_va)
		return 0;
	if ((gpu_va & ~mask) != 0ull || ((end_va - 1ull) & ~mask) != 0ull)
		return 0;
	return 1;
}

static int
mmu_copy_page(
	uint64_t dst_pa,
	uint64_t src_pa)
{
	uint32_t off;

	(void)fw_store_flush();
	for (off = 0u; off < 4096u; off += FW_LINE_BYTES) {
		if (fw_dma_read64(src_pa + off, mmu_read_line, 1) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		if (fw_dma_write64(dst_pa + off, mmu_read_line, 1) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
	}
	return 0;
}

static int
mmu_is_global_tbl(
	uint64_t tbl,
	uint64_t va,
	uint32_t target_lvl)
{
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint64_t cur_tbl;
	uint32_t lvl, idx;
	uint64_t entry;

	if (mmu_global_root == 0ull || target_lvl == 0u)
		return 0;
	cur_tbl = mmu_global_root;
	for (lvl = 0u; lvl < target_lvl; lvl++) {
		idx = mmu_level_index(va, lvl);
		if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
			return 0;
		if ((entry & 1ull) == 0ull)
			return 0;
		cur_tbl = entry & ~0xFFFull;
	}
	return (cur_tbl == tbl);
}

static int
mmu_check_collision_tbl_ex(
	uint64_t root,
	uint64_t gpu_va,
	uint64_t size_bytes,
	int skip_global)
{
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint64_t cur_va = gpu_va;
	uint64_t end_va = gpu_va + size_bytes;
	uint32_t idx, lvl;
	uint64_t cur_tbl, entry;

	if (root == 0ull)
		return FW_VK_SUCCESS;

	while (cur_va < end_va) {
		cur_tbl = root;
		for (lvl = 0; lvl < mmu_levels - 1u; lvl++) {
			idx = mmu_level_index(cur_va, lvl);
			if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if ((entry & 1ull) == 0ull) {
				cur_tbl = 0ull;
				break;
			}
			cur_tbl = entry & ~0xFFFull;
			if (skip_global && mmu_is_global_tbl(cur_tbl, cur_va, lvl + 1u)) {
				cur_tbl = 0ull;
				break;
			}
		}
		if (cur_tbl != 0ull) {
			idx = mmu_level_index(cur_va, mmu_levels - 1u);
			if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if (entry & 1ull)
				return GHCI_VM_MAP_COLLISION;
		}
		cur_va += 4096ull;
	}
	return FW_VK_SUCCESS;
}

static int
mmu_check_collision_tbl(
	uint64_t root,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	return mmu_check_collision_tbl_ex(root, gpu_va, size_bytes, 0);
}

static int
mmu_check_collision(
	uint32_t slot,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	return mmu_check_collision_tbl(mmu_slots[slot].root_pt, gpu_va, size_bytes);
}

static uint32_t
mmu_count_pt_pages_tbl(
	uint64_t root,
	int is_private,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint64_t cur_va = gpu_va;
	uint64_t end_va = gpu_va + size_bytes;
	uint64_t last_vpn[4];
	uint32_t pages = 0u;
	uint32_t lvl, idx, rem, shift;
	uint64_t cur_tbl, entry, vpn;

	for (lvl = 0u; lvl < 4u; lvl++)
		last_vpn[lvl] = ~0ull;
	if (root == 0ull)
		pages++;

	while (cur_va < end_va) {
		cur_tbl = root;
		for (lvl = 0u; lvl < mmu_levels - 1u; lvl++) {
			if (cur_tbl != 0ull) {
				idx = mmu_level_index(cur_va, lvl);
				if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
					entry = 0ull;
				if ((entry & 1ull) != 0ull) {
					uint64_t child = entry & ~0xFFFull;
					if (is_private && mmu_is_global_tbl(child, cur_va, lvl + 1u)) {
						rem = (mmu_levels - 1u) - lvl;
						shift = mmu_64bit ? (12u + rem * 9u) : ((lvl == 0u) ? 22u : 12u);
						vpn = cur_va >> shift;
						if (vpn != last_vpn[lvl]) {
							last_vpn[lvl] = vpn;
							pages++;
						}
					}
					cur_tbl = child;
					continue;
				}
				cur_tbl = 0u;
			}
			rem = (mmu_levels - 1u) - lvl;
			shift = mmu_64bit ? (12u + rem * 9u) : ((lvl == 0u) ? 22u : 12u);
			vpn = cur_va >> shift;
			if (vpn != last_vpn[lvl]) {
				last_vpn[lvl] = vpn;
				pages++;
			}
		}
		cur_va += 4096ull;
	}
	return pages;
}

static uint32_t
mmu_count_pt_pages(
	uint32_t slot,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	return mmu_count_pt_pages_tbl(mmu_slots[slot].root_pt, 1, gpu_va, size_bytes);
}

static int mmu_unmap_slot(uint32_t slot, uint64_t gpu_va, uint64_t size_bytes);

static int
mmu_map_tbl(
	uint64_t *root_ptr,
	int is_private,
	uint32_t slot,
	uint32_t session_id,
	uint32_t flags,
	uint64_t gpu_va,
	uint64_t phys_addr,
	uint64_t size_bytes)
{
	uint64_t root;
	uint64_t cur_va, cur_pa, end_va;
	uint32_t lvl, idx, entry_sz;
	uint64_t cur_tbl, next_tbl;
	uint64_t entry;

	entry_sz = mmu_64bit ? 8u : 4u;

	root = *root_ptr;
	if (root == 0ull) {
		root = mmu_alloc_pt_page(session_id);
		if (root == 0ull)
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;

		if (mmu_clear_page(root) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		*root_ptr = root;
		if (is_private) {
			hw_write(HW_MMU_SESSION, slot);
			hw_write(HW_MMU_ROOT_PT_HI, (uint32_t)(root >> 44));
			hw_write(HW_MMU_ROOT_PT, (uint32_t)(root >> 12));
		}
	}

	if (mmu_check_collision_tbl_ex(*root_ptr, gpu_va, size_bytes,
	                               (is_private && session_id == GHCI_SESSION_ALL) ? 1 : 0) != FW_VK_SUCCESS)
		return GHCI_VM_MAP_COLLISION;

	cur_va = gpu_va;
	cur_pa = phys_addr;
	end_va = gpu_va + size_bytes;

	while (cur_va < end_va) {
		cur_tbl = root;
		for (lvl = 0; lvl < mmu_levels - 1u; lvl++) {
			idx = mmu_level_index(cur_va, lvl);
			if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if ((entry & 1ull) == 0ull) {
				next_tbl = mmu_alloc_pt_page(session_id);
				if (next_tbl == 0ull)
					return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
				if (mmu_clear_page(next_tbl) != 0)
					return FW_VK_ERROR_DEVICE_LOST;
				entry = (next_tbl & ~0xFFFull) | 1ull;
				if (mmu_write_entry(cur_tbl + idx * entry_sz, entry) != 0)
					return FW_VK_ERROR_DEVICE_LOST;
			} else {
				next_tbl = entry & ~0xFFFull;
				if (is_private && session_id == GHCI_SESSION_ALL &&
				    mmu_is_global_tbl(next_tbl, cur_va, lvl + 1u)) {
					cur_tbl = 0ull;
					break;
				}
				if (is_private && mmu_is_global_tbl(next_tbl, cur_va, lvl + 1u)) {
					uint64_t priv_tbl = mmu_alloc_pt_page(session_id);
					if (priv_tbl == 0ull)
						return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
					if (mmu_copy_page(priv_tbl, next_tbl) != 0)
						return FW_VK_ERROR_DEVICE_LOST;
					entry = (priv_tbl & ~0xFFFull) | (entry & 0xFFFull);
					if (mmu_write_entry(cur_tbl + idx * entry_sz, entry) != 0)
						return FW_VK_ERROR_DEVICE_LOST;
					next_tbl = priv_tbl;
				}
			}
			cur_tbl = next_tbl;
		}

		if (cur_tbl == 0u) {
			cur_va += 4096ull;
			cur_pa += 4096ull;
			continue;
		}
		/* Leaf PTE: [PA_BITS-1:12]=PFN, [11:6]=HW slot, [5:0]=Flags */
		idx = mmu_level_index(cur_va, mmu_levels - 1u);
		{
			uint64_t old_entry = 0ull;
			if (mmu_read_entry(cur_tbl + idx * entry_sz, &old_entry) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if (old_entry & 1ull)
				return GHCI_VM_MAP_COLLISION;
		}
		entry = (cur_pa & MMU_PTE_PA_MASK) | 1ull;	/* Valid */
		if (flags & GHCI_VM_FLAG_READ)      entry |= (1ull << 1);
		if (flags & GHCI_VM_FLAG_WRITE)     entry |= (1ull << 2);
		if (flags & GHCI_VM_FLAG_EXEC)      entry |= (1ull << 3);
		if (flags & GHCI_VM_FLAG_COHERENT)  entry |= (1ull << 4);
		if (flags & GHCI_VM_FLAG_WC)        entry |= (1ull << 5);
		if (mmu_64bit && (flags & GHCI_VM_FLAG_PROTECTED))
			entry |= MMU_PTE_PROT;
		entry |= ((uint64_t)(slot & 0x3Fu) << 6);

		if (mmu_write_entry(cur_tbl + idx * entry_sz, entry) != 0)
			return FW_VK_ERROR_DEVICE_LOST;

		cur_va += 4096ull;
		cur_pa += 4096ull;
	}

	return FW_VK_SUCCESS;
}

static int
mmu_tree_has_pa(
	uint64_t tbl,
	uint32_t lvl,
	uint64_t target_pa,
	int want_prot)
{
	uint32_t n_ent = mmu_64bit ? 512u : 1024u;
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint32_t idx;

	if (tbl == 0ull)
		return 0;
	for (idx = 0u; idx < n_ent; idx++) {
		uint64_t entry = 0ull;
		if (mmu_read_entry(tbl + idx * entry_sz, &entry) != 0)
			return 0;
		if ((entry & 1ull) == 0ull)
			continue;
		if (lvl + 1u < mmu_levels) {
			if (mmu_tree_has_pa(entry & MMU_PTE_PA_MASK, lvl + 1u, target_pa, want_prot))
				return 1;
		} else {
			int ep = (mmu_64bit && (entry & MMU_PTE_PROT) != 0ull) ? 1 : 0;
			if ((entry & MMU_PTE_PA_MASK) == (target_pa & MMU_PTE_PA_MASK) && ep == want_prot)
				return 1;
		}
	}
	return 0;
}

static int
mmu_any_slot_has_pa(
	uint64_t target_pa,
	int want_prot)
{
	uint32_t i;

	if (want_prot == 0 && mmu_global_root != 0ull &&
	    mmu_tree_has_pa(mmu_global_root, 0u, target_pa, 0))
		return 1;
	for (i = 0u; i < MMU_HW_SLOTS; i++) {
		if (!mmu_slots[i].active || mmu_slots[i].root_pt == 0ull)
			continue;
		if (want_prot != 0 && !mmu_slots[i].is_protected)
			continue;
		if (mmu_tree_has_pa(mmu_slots[i].root_pt, 0u, target_pa, want_prot))
			return 1;
	}
	return 0;
}

static void
pmem_reclaim_page(
	uint64_t pa)
{
	if (!pmem_present || !pmem_in_vram(pa, 4096ull))
		return;
	if (mmu_any_slot_has_pa(pa, 1))
		return;
	fw_wdt_hold(1);
	(void)pmem_zero_page(pa);
	(void)pmem_bitmap_set_range(pa, 4096ull, 0);
	fw_wdt_hold(0);
}

static int
mmu_map_slot(
	uint32_t slot,
	uint32_t session_id,
	uint32_t flags,
	uint64_t gpu_va,
	uint64_t phys_addr,
	uint64_t size_bytes)
{
	return mmu_map_tbl(&mmu_slots[slot].root_pt, 1, slot, session_id,
			   flags, gpu_va, phys_addr, size_bytes);
}

static uint64_t
mmu_level_span(uint32_t lvl)
{
	uint32_t rem = (mmu_levels - 1u) - lvl;
	uint32_t shift = mmu_64bit ? (12u + rem * 9u) : ((lvl == 0u) ? 22u : 12u);
	return 1ull << shift;
}

static int
mmu_table_all_in_range(
	uint64_t tbl,
	uint32_t lvl,
	uint64_t base_va,
	uint64_t unmap_va,
	uint64_t unmap_end)
{
	uint32_t n_ent = mmu_64bit ? 512u : 1024u;
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint64_t span = mmu_level_span(lvl);
	uint32_t idx;

	for (idx = 0u; idx < n_ent; idx++) {
		uint64_t entry = 0ull;
		if (mmu_read_entry(tbl + idx * entry_sz, &entry) != 0)
			return 0;
		if (entry & 1ull) {
			uint64_t eva = base_va + (uint64_t)idx * span;
			uint64_t eend = eva + span;
			if (eva < unmap_va || eend > unmap_end) {
				if (lvl + 1u >= mmu_levels)
					return 0;
				if (!mmu_table_all_in_range(entry & ~0xFFFull, lvl + 1u, eva, unmap_va, unmap_end))
					return 0;
			}
		}
	}
	return 1;
}

static int
mmu_table_is_empty(uint64_t tbl)
{
	uint32_t n_ent = mmu_64bit ? 512u : 1024u;
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint32_t idx;

	for (idx = 0u; idx < n_ent; idx++) {
		uint64_t entry = 0ull;
		if (mmu_read_entry(tbl + idx * entry_sz, &entry) != 0)
			return 0;
		if (entry & 1ull)
			return 0;
	}
	return 1;
}

static uint32_t
mmu_count_freed_tbl(
	uint64_t root,
	int is_private,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint64_t cur_va = gpu_va, end_va = gpu_va + size_bytes;
	uint32_t freed = 0u;
	uint64_t last_freed_tbl[4];
	uint32_t lvl, idx;

	if (root == 0ull || mmu_levels <= 1u)
		return 0u;
	for (lvl = 0u; lvl < 4u; lvl++)
		last_freed_tbl[lvl] = 0ull;

	while (cur_va < end_va) {
		uint64_t cur_tbl = root;
		for (lvl = 0u; lvl < mmu_levels - 1u; lvl++) {
			uint64_t child, span, base_va;
			uint64_t entry;
			idx = mmu_level_index(cur_va, lvl);
			if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
				break;
			if ((entry & 1ull) == 0ull)
				break;
			child = entry & ~0xFFFull;
			if (is_private && mmu_is_global_tbl(child, cur_va, lvl + 1u))
				break;
			span = mmu_level_span(lvl);
			base_va = cur_va & ~(span - 1ull);
			if (child != last_freed_tbl[lvl + 1u] &&
			    mmu_table_all_in_range(child, lvl + 1u, base_va, gpu_va, end_va)) {
				last_freed_tbl[lvl + 1u] = child;
				freed++;
			}
			cur_tbl = child;
		}
		cur_va += 4096ull;
	}
	return freed;
}

static int
mmu_unmap_tbl_do(
	uint32_t session_id,
	uint64_t root,
	int is_private,
	uint64_t gpu_va,
	uint64_t size_bytes,
	uint64_t comp_pa,
	uint32_t max_freed,
	uint32_t *freed_total)
{
	uint32_t entry_sz = mmu_64bit ? 8u : 4u;
	uint64_t cur_va = gpu_va, end_va = gpu_va + size_bytes;
	uint64_t path_tbl[4];
	uint32_t path_idx[4];
	uint32_t lvl, idx;
	uint64_t entry;

	if (root == 0ull)
		return 0;

	while (cur_va < end_va) {
		uint64_t cur_tbl = root;
		uint32_t depth = 0u;
		for (lvl = 0u; lvl < mmu_levels - 1u; lvl++) {
			idx = mmu_level_index(cur_va, lvl);
			if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if ((entry & 1ull) == 0ull) {
				cur_tbl = 0ull;
				break;
			}
			path_tbl[lvl] = cur_tbl;
			path_idx[lvl] = idx;
			cur_tbl = entry & ~0xFFFull;
			if (is_private && mmu_is_global_tbl(cur_tbl, cur_va, lvl + 1u)) {
				if (session_id == GHCI_SESSION_ALL) {
					uint64_t span = mmu_level_span(lvl);
					uint64_t bva = cur_va & ~(span - 1ull);
					if (mmu_table_all_in_range(cur_tbl, lvl + 1u, bva, gpu_va, end_va)) {
						if (mmu_write_entry(path_tbl[lvl] + path_idx[lvl] * entry_sz, 0ull) != 0)
							return FW_VK_ERROR_DEVICE_LOST;
						cur_tbl = path_tbl[lvl];
						for (; lvl >= 1u; lvl--) {
							if (!mmu_table_is_empty(cur_tbl))
								break;
							if (mmu_write_entry(path_tbl[lvl - 1u] + path_idx[lvl - 1u] * entry_sz, 0ull) != 0)
								return FW_VK_ERROR_DEVICE_LOST;
							if (comp_pa != ~0ull && *freed_total < max_freed) {
								uint32_t ent[4];
								ent[0] = (uint32_t)cur_tbl;
								ent[1] = (uint32_t)(cur_tbl >> 32);
								ent[2] = 4096u;
								ent[3] = 0u;
								if (fw_copy_out64_nc(comp_pa + 16ull + (uint64_t)(*freed_total) * 16ull, ent, sizeof(ent)) != 0)
									return FW_VK_ERROR_DEVICE_LOST;
							}
							(*freed_total)++;
							if ((cur_tbl >> 32) == 0ull && fw_heap_contains((uint32_t)cur_tbl))
								fw_heap_free(session_id, (uint32_t)cur_tbl, 4096u);
							cur_tbl = path_tbl[lvl - 1u];
						}
					}
				}
				cur_tbl = 0ull;
				break;
			}
			depth = lvl + 1u;
		}
		if (cur_tbl != 0ull) {
			uint64_t old_leaf = 0ull;
			uint64_t prot_pa = 0ull;
			idx = mmu_level_index(cur_va, mmu_levels - 1u);
			if (pmem_present && is_private) {
				if (mmu_read_entry(cur_tbl + idx * entry_sz, &old_leaf) != 0)
					return FW_VK_ERROR_DEVICE_LOST;
				if ((old_leaf & 1ull) != 0ull && mmu_64bit && (old_leaf & MMU_PTE_PROT) != 0ull)
					prot_pa = old_leaf & MMU_PTE_PA_MASK;
			}
			if (mmu_write_entry(cur_tbl + idx * entry_sz, 0ull) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if (prot_pa != 0ull) {
				while (hw_read(HW_MMU_INFLIGHT) > 0) {}
				hw_write(HW_MMU_FLUSH, 3u);
				pmem_reclaim_page(prot_pa);
			}
			for (lvl = depth; lvl >= 1u; lvl--) {
				if (!mmu_table_is_empty(cur_tbl))
					break;
				if (mmu_write_entry(path_tbl[lvl - 1u] + path_idx[lvl - 1u] * entry_sz, 0ull) != 0)
					return FW_VK_ERROR_DEVICE_LOST;
				if (comp_pa != ~0ull && *freed_total < max_freed) {
					uint32_t ent[4];
					ent[0] = (uint32_t)cur_tbl;
					ent[1] = (uint32_t)(cur_tbl >> 32);
					ent[2] = 4096u;
					ent[3] = 0u;
					if (fw_copy_out64_nc(comp_pa + 16ull + (uint64_t)(*freed_total) * 16ull, ent, sizeof(ent)) != 0)
						return FW_VK_ERROR_DEVICE_LOST;
				}
				(*freed_total)++;
				if ((cur_tbl >> 32) == 0ull && fw_heap_contains((uint32_t)cur_tbl))
					fw_heap_free(session_id, (uint32_t)cur_tbl, 4096u);
				cur_tbl = path_tbl[lvl - 1u];
			}
		}
		cur_va += 4096ull;
	}
	return 0;
}

static int
mmu_unmap_slot(
	uint32_t slot,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	uint64_t root = mmu_slots[slot].root_pt;
	uint32_t dummy = 0u;
	if (root == 0ull)
		return FW_VK_SUCCESS;

	(void)fw_wait_units();
	{
		int err = mmu_unmap_tbl_do(mmu_slots[slot].session_id, root, 1, gpu_va, size_bytes, ~0ull, 0u, &dummy);
		if (err != 0)
			return err;
	}

	/* Wait for all in-flight execution unit memory requests to drain */
	while (hw_read(HW_MMU_INFLIGHT) > 0) {
		/* Spin until memory pipeline is quiescent */
	}

	/* Trigger hardware TLB flush for this HW slot */
	hw_write(HW_MMU_FLUSH, ((slot & 0xFu) << 4) | 1u);

	return FW_VK_SUCCESS;
}

int
fw_mmu_map(
	uint32_t session_id,
	uint32_t flags,
	uint64_t gpu_va,
	uint64_t phys_addr,
	uint64_t size_bytes)
{
	uint32_t i;
	int s;
	int error;

	if (!walker_present)
		return FW_VK_ERROR_FEATURE_NOT_PRESENT;
	if (session_id > GHCI_SESSION_ALL)
		return GHCI_VM_MAP_INVALID_SESSION;

	/* 4 KiB alignment, VA range, and PA_BITS check */
	if ((phys_addr & 0xFFFull) != 0 || !mmu_va_valid(gpu_va, size_bytes) ||
	    (phys_addr + size_bytes) < phys_addr ||
	    (mmu_pa_bits < 64u && (((phys_addr + size_bytes - 1ull) >> mmu_pa_bits) != 0ull)))
		return FW_VK_ERROR_INITIALIZATION_FAILED;
	if (fw_mmu_pmem_overlaps(phys_addr, size_bytes))
		return FW_VK_ERROR_INITIALIZATION_FAILED;

	if ((flags & GHCI_VM_FLAG_PROTECTED) != 0u) {
		if (!pmem_present)
			return FW_VK_ERROR_FEATURE_NOT_PRESENT;
		if (session_id == GHCI_SESSION_KERNEL || session_id == GHCI_SESSION_ALL)
			return FW_VK_ERROR_INITIALIZATION_FAILED;
	}

	if (pmem_present && (flags & GHCI_VM_FLAG_PROTECTED) == 0u &&
	    pmem_in_vram(phys_addr, size_bytes)) {
		uint64_t cp;
		for (cp = phys_addr; cp < phys_addr + size_bytes; cp += 4096ull) {
			int bp = pmem_bitmap_get(cp);
			if (bp < 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if (bp != 0)
				return FW_VK_ERROR_INITIALIZATION_FAILED;
		}
	}

	if (session_id == GHCI_SESSION_ALL) {
		uint32_t needed_pages = 0u;
		uint32_t entry_sz = mmu_64bit ? 8u : 4u;

		if (mmu_check_collision_tbl(mmu_global_root, gpu_va, size_bytes) != FW_VK_SUCCESS)
			return GHCI_VM_MAP_COLLISION;
		needed_pages = mmu_count_pt_pages_tbl(mmu_global_root, 0, gpu_va, size_bytes);
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			uint64_t sroot;
			if (!mmu_slots[i].active || mmu_slots[i].faulted)
				continue;
			if (mmu_check_collision(i, gpu_va, size_bytes) != FW_VK_SUCCESS)
				return GHCI_VM_MAP_COLLISION;
			sroot = mmu_slots[i].root_pt;
			if (sroot != 0ull) {
				uint64_t cv = gpu_va, ev = gpu_va + size_bytes;
				uint64_t step = 1ull << (mmu_64bit ? (12u + (mmu_levels - 1u) * 9u) : 22u);
				while (cv < ev) {
					uint32_t idx0 = mmu_level_index(cv, 0u);
					uint64_t pde = 0ull;
					if (mmu_read_entry(sroot + idx0 * entry_sz, &pde) != 0)
						return FW_VK_ERROR_DEVICE_LOST;
					if ((pde & 1ull) != 0ull && !mmu_is_global_tbl(pde & ~0xFFFull, cv, 1u)) {
						uint64_t next_cv = (cv & ~(step - 1ull)) + step;
						uint64_t sub_end = (next_cv < ev) ? next_cv : ev;
						needed_pages += mmu_count_pt_pages_tbl(sroot, 1, cv, sub_end - cv);
					}
					cv = (cv & ~(step - 1ull)) + step;
				}
			}
		}
		if (needed_pages > (mmu_pt_rem >> 12)) {
			mmu_pt_required_bytes = needed_pages * 4096u;
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
		}
		if (mmu_global_root != 0ull &&
		    mmu_check_collision_tbl(mmu_global_root, gpu_va, size_bytes) != FW_VK_SUCCESS)
			return GHCI_VM_MAP_COLLISION;
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			if (!mmu_slots[i].active || mmu_slots[i].faulted)
				continue;
			if (mmu_slots[i].root_pt != 0ull &&
			    mmu_check_collision_tbl(mmu_slots[i].root_pt, gpu_va, size_bytes) != FW_VK_SUCCESS)
				return GHCI_VM_MAP_COLLISION;
		}
		error = mmu_map_tbl(&mmu_global_root, 0, 0u, GHCI_SESSION_KERNEL, flags,
				    gpu_va, phys_addr, size_bytes);
		if (error != FW_VK_SUCCESS)
			return error;

		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			uint64_t sroot;
			uint64_t cv = gpu_va, cp = phys_addr, ev = gpu_va + size_bytes;
			uint64_t step = 1ull << (mmu_64bit ? (12u + (mmu_levels - 1u) * 9u) : 22u);
			if (!mmu_slots[i].active || mmu_slots[i].faulted)
				continue;
			sroot = mmu_slots[i].root_pt;
			if (sroot == 0ull)
				continue;
			while (cv < ev) {
				uint32_t idx0 = mmu_level_index(cv, 0u);
				uint64_t pde = 0ull;
				uint64_t gpde = 0ull;
				uint64_t next_cv = (cv & ~(step - 1ull)) + step;
				uint64_t sub_end = (next_cv < ev) ? next_cv : ev;
				uint64_t sub_sz = sub_end - cv;
				if (mmu_read_entry(sroot + idx0 * entry_sz, &pde) != 0 ||
				    mmu_read_entry(mmu_global_root + idx0 * entry_sz, &gpde) != 0)
					return FW_VK_ERROR_DEVICE_LOST;
				if ((pde & 1ull) == 0ull) {
					if (mmu_write_entry(sroot + idx0 * entry_sz, gpde) != 0)
						return FW_VK_ERROR_DEVICE_LOST;
				} else if ((pde & ~0xFFFull) != (gpde & ~0xFFFull)) {
					error = mmu_map_slot(i, GHCI_SESSION_ALL, flags, cv, cp, sub_sz);
					if (error != FW_VK_SUCCESS) {
						uint32_t j;
						uint64_t cv2 = gpu_va, ev2 = gpu_va + size_bytes;
						while (cv2 < ev2) {
							uint64_t ct = mmu_global_root;
							uint32_t lv, ix;
							uint64_t ent;
							for (lv = 0u; lv < mmu_levels - 1u; lv++) {
								ix = mmu_level_index(cv2, lv);
								if (mmu_read_entry(ct + ix * entry_sz, &ent) != 0) {
									ct = 0ull;
									break;
								}
								if ((ent & 1ull) == 0ull) {
									ct = 0ull;
									break;
								}
								ct = ent & ~0xFFFull;
							}
							if (ct != 0ull) {
								ix = mmu_level_index(cv2, mmu_levels - 1u);
								(void)mmu_write_entry(ct + ix * entry_sz, 0ull);
							}
							cv2 += 4096ull;
						}
						for (j = 0u; j < i; j++) {
							if (mmu_slots[j].active && !mmu_slots[j].faulted)
								(void)mmu_unmap_slot(j, gpu_va, size_bytes);
						}
						return error;
					}
				}
				cp += sub_sz;
				cv = next_cv;
			}
		}

		return FW_VK_SUCCESS;
	}

	s = mmu_find_slot(session_id);
	if (s < 0 && fw_session_is_open(session_id)) {
		fw_mmu_session_open(session_id);
		s = mmu_find_slot(session_id);
	}
	if (s < 0 || mmu_slots[s].faulted)
		return GHCI_VM_MAP_INVALID_SESSION;

	if ((flags & GHCI_VM_FLAG_PROTECTED) != 0u) {
		uint64_t cp;
		if (!mmu_slots[s].is_protected || !pmem_in_vram(phys_addr, size_bytes))
			return FW_VK_ERROR_INITIALIZATION_FAILED;
		for (cp = phys_addr; cp < phys_addr + size_bytes; cp += 4096ull) {
			if (mmu_any_slot_has_pa(cp, 0))
				return FW_VK_ERROR_INITIALIZATION_FAILED;
		}
	}

	if (mmu_check_collision((uint32_t)s, gpu_va, size_bytes) != FW_VK_SUCCESS ||
	    mmu_check_collision_tbl(mmu_global_root, gpu_va, size_bytes) != FW_VK_SUCCESS)
		return GHCI_VM_MAP_COLLISION;
	{
		uint32_t needed_pages = mmu_count_pt_pages((uint32_t)s, gpu_va, size_bytes);
		if (needed_pages > (mmu_pt_rem >> 12)) {
			mmu_pt_required_bytes = needed_pages * 4096u;
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
		}
	}

	error = mmu_map_slot((uint32_t)s, session_id, flags, gpu_va, phys_addr, size_bytes);
	if (error == FW_VK_SUCCESS && (flags & GHCI_VM_FLAG_PROTECTED) != 0u) {
		error = pmem_bitmap_set_range(phys_addr, size_bytes, 1);
	}
	return error;
}

int
fw_mmu_unmap_ex(
	uint32_t session_id,
	uint32_t flags,
	uint64_t gpu_va,
	uint64_t size_bytes,
	uint64_t comp_pa,
	uint32_t max_freed,
	uint32_t *freed_total)
{
	uint32_t i, cnt = 0u;
	int s;
	int error;

	(void)flags;
	if (freed_total != NULL)
		*freed_total = 0u;

	if (!walker_present)
		return FW_VK_ERROR_FEATURE_NOT_PRESENT;
	if (session_id > GHCI_SESSION_ALL)
		return GHCI_VM_UNMAP_INVALID_SESSION;
	if (!mmu_va_valid(gpu_va, size_bytes))
		return FW_VK_ERROR_INITIALIZATION_FAILED;

	if (session_id == GHCI_SESSION_ALL) {
		cnt += mmu_count_freed_tbl(mmu_global_root, 0, gpu_va, size_bytes);
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			if (mmu_slots[i].active)
				cnt += mmu_count_freed_tbl(mmu_slots[i].root_pt, 1, gpu_va, size_bytes);
		}
		if (freed_total != NULL)
			*freed_total = cnt;
		if (cnt > max_freed)
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;

		cnt = 0u;
		(void)fw_wait_units();
		mmu_flush_l2_and_caches();
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			if (!mmu_slots[i].active)
				continue;
			error = mmu_unmap_tbl_do(GHCI_SESSION_ALL, mmu_slots[i].root_pt, 1, gpu_va, size_bytes, comp_pa, max_freed, &cnt);
			if (error != 0)
				return error;
			while (hw_read(HW_MMU_INFLIGHT) > 0) {}
			hw_write(HW_MMU_FLUSH, ((i & 0xFu) << 4) | 1u);
		}
		error = mmu_unmap_tbl_do(GHCI_SESSION_ALL, mmu_global_root, 0, gpu_va, size_bytes, comp_pa, max_freed, &cnt);
		if (freed_total != NULL)
			*freed_total = cnt;
		return (error != 0) ? error : FW_VK_SUCCESS;
	}

	s = mmu_find_slot(session_id);
	if (s < 0 || mmu_slots[s].faulted)
		return GHCI_VM_UNMAP_INVALID_SESSION;

	cnt = mmu_count_freed_tbl(mmu_slots[s].root_pt, 1, gpu_va, size_bytes);
	if (freed_total != NULL)
		*freed_total = cnt;
	if (cnt > max_freed)
		return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;

	cnt = 0u;
	(void)fw_wait_units();
	mmu_flush_l2_and_caches();
	error = mmu_unmap_tbl_do(session_id, mmu_slots[s].root_pt, 1, gpu_va, size_bytes, comp_pa, max_freed, &cnt);
	while (hw_read(HW_MMU_INFLIGHT) > 0) {}
	hw_write(HW_MMU_FLUSH, (((uint32_t)s & 0xFu) << 4) | 1u);
	if (freed_total != NULL)
		*freed_total = cnt;
	return (error != 0) ? error : FW_VK_SUCCESS;
}

int
fw_mmu_unmap(
	uint32_t session_id,
	uint32_t flags,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	return fw_mmu_unmap_ex(session_id, flags, gpu_va, size_bytes, ~0ull, 0xFFFFFFFFu, NULL);
}

static void
mmu_free_tree(
	uint32_t session_id,
	uint64_t table_addr,
	uint32_t lvl,
	int reclaim_prot)
{
	uint32_t n_ent, entry_sz, idx;
	uint64_t entry, child;

	n_ent = mmu_64bit ? 512u : 1024u;
	entry_sz = mmu_64bit ? 8u : 4u;

	if (lvl + 1u < mmu_levels) {
		for (idx = 0; idx < n_ent; idx++) {
			if (mmu_read_entry(table_addr + idx * entry_sz, &entry) == 0 &&
			    (entry & 1ull)) {
				child = entry & MMU_PTE_PA_MASK;
				mmu_free_tree(session_id, child, lvl + 1u, reclaim_prot);
			}
		}
	} else if (reclaim_prot && pmem_present && mmu_64bit) {
		for (idx = 0; idx < n_ent; idx++) {
			if (mmu_read_entry(table_addr + idx * entry_sz, &entry) == 0 &&
			    (entry & 1ull) != 0ull && (entry & MMU_PTE_PROT) != 0ull) {
				pmem_reclaim_page(entry & MMU_PTE_PA_MASK);
			}
		}
	}

	if (lvl > 0u && (table_addr >> 32) == 0ull && fw_heap_contains((uint32_t)table_addr))
		fw_heap_free(session_id, (uint32_t)table_addr, 4096);
}

int
fw_mmu_enable_root(
	uint64_t init_pt_pa)
{
	if (!walker_present)
		return 0;
	if (fw_mmu_pmem_overlaps(init_pt_pa, 4096ull))
		return FW_VK_ERROR_INITIALIZATION_FAILED;
	if (mmu_clear_page(init_pt_pa) != 0)
		return FW_VK_ERROR_DEVICE_LOST;
	mmu_slots[0].active = 1;
	mmu_slots[0].session_id = GHCI_SESSION_KERNEL;
	mmu_slots[0].root_pt = init_pt_pa;
	mmu_slots[0].is_protected = 0;
	hw_write(HW_MMU_SESSION, 0x100u);
	hw_write(HW_MMU_ROOT_PT_HI, (uint32_t)(init_pt_pa >> 44));
	hw_write(HW_MMU_ROOT_PT, (uint32_t)(init_pt_pa >> 12));
	hw_write(HW_MMU_FLUSH, 3u);
	return 0;
}

int
fw_mmu_session_open_pt_ex(
	uint32_t session_id,
	uint64_t init_pt_pa,
	int is_protected)
{
	uint32_t i;
	uint32_t slot;

	if (!walker_present || session_id == GHCI_SESSION_KERNEL ||
	    session_id >= GHCI_SESSION_ALL)
		return -1;
	if (is_protected && !pmem_present)
		return FW_VK_ERROR_FEATURE_NOT_PRESENT;
	if (mmu_find_slot(session_id) >= 0)
		return -1;
	if (init_pt_pa != 0ull) {
		if (init_pt_pa == mmu_global_root ||
		    fw_mmu_pmem_overlaps(init_pt_pa, 4096ull) ||
		    ((init_pt_pa >> 32) == 0ull && fw_heap_contains((uint32_t)init_pt_pa)))
			return -1;
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			if (mmu_slots[i].active && mmu_slots[i].root_pt == init_pt_pa)
				return -1;
		}
	}

	slot = 0u;
	for (i = 1u; i < MMU_HW_SLOTS; i++) {
		if (!mmu_slots[i].active) {
			slot = i;
			break;
		}
	}
	if (slot == 0u)
		return -1;

	mmu_slots[slot].active = 1;
	mmu_slots[slot].faulted = 0;
	mmu_slots[slot].is_protected = is_protected ? 1 : 0;
	mmu_slots[slot].session_id = session_id;
	mmu_slots[slot].root_pt = init_pt_pa;
	if (init_pt_pa != 0ull && mmu_clear_page(init_pt_pa) != 0) {
		mmu_slots[slot].active = 0;
		mmu_slots[slot].is_protected = 0;
		return FW_VK_ERROR_DEVICE_LOST;
	}
	hw_write(HW_MMU_SESSION, ((session_id & 0xFFFFu) << 16) | 0x100u |
		(is_protected ? HW_MMU_SESSION_PROT : 0u) | slot);
	hw_write(HW_MMU_SESSION, slot);
	hw_write(HW_MMU_ROOT_PT_HI, (uint32_t)(init_pt_pa >> 44));
	hw_write(HW_MMU_ROOT_PT, (uint32_t)(init_pt_pa >> 12));

	if (mmu_global_root != 0ull && init_pt_pa != 0ull) {
		if (mmu_copy_page(init_pt_pa, mmu_global_root) != 0) {
			mmu_slots[slot].active = 0;
			mmu_slots[slot].is_protected = 0;
			hw_write(HW_MMU_SESSION, slot);
			return FW_VK_ERROR_DEVICE_LOST;
		}
	}
	return 0;
}

int
fw_mmu_session_open_pt(
	uint32_t session_id,
	uint64_t init_pt_pa)
{
	return fw_mmu_session_open_pt_ex(session_id, init_pt_pa, 0);
}

void
fw_mmu_session_open(
	uint32_t session_id)
{
	(void)fw_mmu_session_open_pt_ex(session_id, 0u, 0);
}

void
fw_mmu_session_close(
	uint32_t session_id)
{
	uint64_t root;
	uint32_t slot;
	int was_prot;
	int s;

	if (session_id == GHCI_SESSION_KERNEL || session_id >= GHCI_SESSION_ALL)
		return;
	s = mmu_find_slot(session_id);
	if (s <= 0)
		return;
	slot = (uint32_t)s;

	if (walker_present) {
		(void)fw_wait_units();
		mmu_flush_l2_and_caches();
		while (hw_read(HW_MMU_INFLIGHT) > 0) {
			/* Drain in-flight translations before reusing slot */
		}
		hw_write(HW_MMU_SESSION, 0x200u | slot);
	}

	root = mmu_slots[slot].root_pt;
	was_prot = mmu_slots[slot].is_protected;
	mmu_slots[slot].active = 0;
	mmu_slots[slot].faulted = 0;
	mmu_slots[slot].is_protected = 0;
	mmu_slots[slot].session_id = 0u;
	mmu_slots[slot].root_pt = 0ull;

	/* Clear Hardware MMU root pointer & flush TLB before zeroing protected pages */
	hw_write(HW_MMU_SESSION, slot);
	hw_write(HW_MMU_ROOT_PT_HI, 0u);
	hw_write(HW_MMU_ROOT_PT, 0u);
	hw_write(HW_MMU_FLUSH, ((slot & 0xFu) << 4) | 1u);

	if (root != 0ull)
		mmu_free_tree(session_id, root, 0u, was_prot);
}

void
fw_mmu_mark_faulted(
	uint32_t session_id)
{
	int s;

	if (session_id == GHCI_SESSION_KERNEL || session_id >= GHCI_SESSION_ALL)
		return;
	s = mmu_find_slot(session_id);
	if (s > 0)
		mmu_slots[s].faulted = 1;
}

uint32_t
fw_mmu_slot_session(
	uint32_t slot)
{
	if (slot >= MMU_HW_SLOTS || !mmu_slots[slot].active)
		return 0u;
	return mmu_slots[slot].session_id;
}

int
fw_mmu_is_faulted(
	uint32_t session_id)
{
	int s;

	if (session_id == GHCI_SESSION_KERNEL || session_id >= GHCI_SESSION_ALL)
		return 0;
	s = mmu_find_slot(session_id);
	return (s > 0 && mmu_slots[s].faulted) ? 1 : 0;
}

int
fw_mmu_translate_ex(
	uint32_t session_id,
	uint64_t gpu_va,
	int is_write,
	uint64_t *pa_out,
	uint32_t *dma_flags_out)
{
	int s;
	uint64_t root, entry, cur_tbl, pa;
	uint64_t perm_bit = is_write ? 4ull : 2ull;
	uint32_t lvl, idx, entry_sz;
	uint32_t dflags = 0u;

	if (dma_flags_out != NULL)
		*dma_flags_out = 0u;
	if (!walker_present) {
		*pa_out = gpu_va;
		return 0;
	}
	if (mmu_va_bits < 64u && (gpu_va >> mmu_va_bits) != 0ull)
		return -1;
	s = mmu_find_slot(session_id);
	if (s < 0 || mmu_slots[s].faulted)
		return -1;
	root = mmu_slots[s].root_pt;
	if (root == 0ull)
		return -1;

	entry_sz = mmu_64bit ? 8u : 4u;
	cur_tbl = root;
	for (lvl = 0u; lvl < mmu_levels - 1u; lvl++) {
		idx = mmu_level_index(gpu_va, lvl);
		if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		if ((entry & 1ull) == 0ull)
			return -1;
		cur_tbl = entry & MMU_PTE_PA_MASK;
	}
	idx = mmu_level_index(gpu_va, mmu_levels - 1u);
	if (mmu_read_entry(cur_tbl + idx * entry_sz, &entry) != 0)
		return FW_VK_ERROR_DEVICE_LOST;
	if ((entry & 1ull) == 0ull)
		return -1;
	if ((entry & perm_bit) == 0ull)
		return -2;
	pa = (entry & MMU_PTE_PA_MASK) | (gpu_va & 0xFFFull);
	if (pmem_present) {
		int sess_prot = mmu_slots[s].is_protected;
		int pte_prot = (mmu_64bit && (entry & MMU_PTE_PROT) != 0ull) ? 1 : 0;
		if (!sess_prot && pte_prot)
			return -2;
		if (sess_prot && is_write && (!pte_prot || !pmem_in_vram(pa, 1ull)))
			return -2;
		if (sess_prot)
			dflags |= FW_DMA_PROT;
	}
	if ((entry & (1ull << 4)) != 0ull)
		dflags |= FW_DMA_NOCACHE;
	*pa_out = pa;
	if (dma_flags_out != NULL)
		*dma_flags_out = dflags;
	return 0;
}

int
fw_mmu_translate_read(
	uint32_t session_id,
	uint64_t gpu_va,
	uint64_t *pa_out)
{
	return fw_mmu_translate_ex(session_id, gpu_va, 0, pa_out, NULL);
}

int
fw_mmu_translate_write(
	uint32_t session_id,
	uint64_t gpu_va,
	uint64_t *pa_out)
{
	return fw_mmu_translate_ex(session_id, gpu_va, 1, pa_out, NULL);
}
