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
	uint32_t prot_pages;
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
static uint8_t mmu_walk_lines[4][FW_LINE_BYTES] __attribute__((aligned(FW_LINE_BYTES)));
static uint8_t mmu_scan_lines[4][FW_LINE_BYTES] __attribute__((aligned(FW_LINE_BYTES)));
struct pmem_reclaim_run {
	uint64_t pa;
	uint32_t pages;
};
static struct pmem_reclaim_run pmem_reclaim_buf[64];
static uint32_t pmem_reclaim_cnt;

static __attribute__((noinline)) int
mmu_dma_line(
	uint64_t addr,
	void *buf,
	int write,
	uint32_t mode)
{
	uint32_t old_mode = fw_dma_mode(mode);
	int err = write ? fw_dma_write64(addr, buf, 1) : fw_dma_read64(addr, buf, 1);

	(void)fw_dma_mode(old_mode);
	return err;
}

static __attribute__((noinline)) uint64_t
mmu_next_span(
	uint64_t va,
	uint64_t end,
	uint64_t span)
{
	uint64_t next = (va & ~(span - 1ull)) + span;

	return (next < end && next > va) ? next : end;
}

static __attribute__((noinline)) void
mmu_flush_and_drain(
	uint32_t flush_val)
{
	while (hw_read(HW_MMU_INFLIGHT) > 0) {}
	hw_write(HW_MMU_FLUSH, flush_val);
}

static __attribute__((noinline)) void
mmu_set_root_hw(
	uint32_t slot,
	uint64_t root)
{
	hw_write(HW_MMU_SESSION, slot);
	hw_write(HW_MMU_ROOT_PT_HI, (uint32_t)(root >> 44));
	hw_write(HW_MMU_ROOT_PT, (uint32_t)(root >> 12));
}

static uint32_t
mmu_cap_word(
	uint32_t idx)
{
	hw_write(HW_CAPS_IDX, idx);
	return hw_read(HW_CAPS_DATA);
}

static int
pmem_inv_wait(void)
{
	uint32_t polls;

	for (polls = 0u; polls < 0x100000u; polls++) {
		if ((hw_read(HW_PMEM_INV_PEND) & 1u) == 0u)
			return 0;
	}
	return FW_VK_ERROR_DEVICE_LOST;
}

static int
pmem_invalidate(
	uint64_t first_pa,
	uint32_t pages)
{
	if (!pmem_present)
		return 0;
	if (pmem_inv_wait() != 0)
		return FW_VK_ERROR_DEVICE_LOST;
	hw_write(HW_PMEM_INV_G, (uint32_t)(first_pa >> 12));
	hw_write(HW_PMEM_INV_N, pages);
	return pmem_inv_wait();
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
	uint32_t rel_g, byte_off, off;
	uint64_t line;

	if (!pmem_present || pmem_tbase == 0ull || !pmem_in_vram(pa, 4096ull))
		return 0;
	rel_g = (uint32_t)((pa - pmem_local_base) >> 12);
	byte_off = rel_g >> 3;
	line = (pmem_tbase + byte_off) & ~(uint64_t)(FW_LINE_BYTES - 1u);
	off = (uint32_t)((pmem_tbase + byte_off) - line);
	if (mmu_dma_line(line, mmu_read_line, 0, FW_DMA_TBL | FW_DMA_NOCACHE) != 0)
		return -1;
	return (mmu_read_line[off] >> (rel_g & 7u)) & 1;
}

static int
pmem_bitmap_set_range(
	uint64_t first_pa,
	uint64_t size_bytes,
	int val)
{
	uint32_t cur_g, end_g;

	if (!pmem_present || pmem_tbase == 0ull)
		return 0;
	cur_g = (uint32_t)((first_pa - pmem_local_base) >> 12);
	end_g = cur_g + (uint32_t)(size_bytes >> 12);
	while (cur_g < end_g) {
		uint64_t line = (pmem_tbase + (cur_g >> 3)) & ~(uint64_t)(FW_LINE_BYTES - 1u);
		uint32_t changed = 0u;
		if (mmu_dma_line(line, mmu_read_line, 0, FW_DMA_TBL | FW_DMA_NOCACHE) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		while (cur_g < end_g) {
			uint64_t baddr = pmem_tbase + (cur_g >> 3);
			uint32_t off;
			uint8_t mask, nb;
			if ((baddr & ~(uint64_t)(FW_LINE_BYTES - 1u)) != line)
				break;
			off = (uint32_t)(baddr - line);
			mask = (uint8_t)(1u << (cur_g & 7u));
			nb = val ? (uint8_t)(mmu_read_line[off] | mask)
				 : (uint8_t)(mmu_read_line[off] & ~mask);
			if (nb != mmu_read_line[off]) {
				mmu_read_line[off] = nb;
				changed = 1u;
			}
			cur_g++;
		}
		if (changed && mmu_dma_line(line, mmu_read_line, 1, FW_DMA_TBL | FW_DMA_NOCACHE) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
	}
	return pmem_invalidate(first_pa, (uint32_t)(size_bytes >> 12));
}

static int
pmem_zero_page(
	uint64_t pa)
{
	uint32_t offset;

	for (offset = 0u; offset < 4096u; offset += FW_LINE_BYTES) {
		if (mmu_dma_line(pa + offset, mmu_zero_line, 1, FW_DMA_PROT | FW_DMA_NOCACHE) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
	}
	return 0;
}

static void
mmu_flush_l2_and_caches(void)
{
	fw_emit_begin_hw(0u);
	fw_emit_ghci_fence_l2();
	fw_emit_op(GHCI_OP_INVALIDATE, 0x1Fu, NULL, 0u);
	(void)fw_emit_end();
	(void)fw_wait_units();
}

void
fw_pmem_boot_init(void)
{
	uint64_t tbase;
	uint32_t off;
	int scrub_err = 0;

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

	/* Report dedicated SCRUB state and beat ALIVE before scrubbing / init (spec §4.3). */
	hw_write(HW_FW_STATUS, FW_STATE_SCRUB << 8);
	hw_write(HW_FW_PMEM_CTL, HW_FW_PMEM_WDT_HOLD);
	tbase = ((uint64_t)hw_read(HW_PMEM_TBASE_HI_R) << 32) |
		(uint64_t)hw_read(HW_PMEM_TBASE_LO_R);
	if (tbase != 0ull) {
		/* Post-CTRL.RESET: zero every page whose bit survived reset, then clear bitmap. */
		pmem_tbase = tbase;
		for (off = 0u; off < (uint32_t)pmem_tbytes && !scrub_err; off += FW_LINE_BYTES) {
			uint32_t b, dirty = 0u;
			uint8_t *next_line = mmu_walk_lines[0];
			hw_write(HW_FW_STATUS, FW_STATE_SCRUB << 8);
			if (mmu_dma_line(pmem_tbase + off, mmu_read_line, 0, FW_DMA_TBL | FW_DMA_NOCACHE) != 0) {
				scrub_err = 1;
				break;
			}
			memset(next_line, 0, FW_LINE_BYTES);
			for (b = 0u; b < FW_LINE_BYTES; b++) {
				uint8_t v = mmu_read_line[b];
				uint8_t keep = 0u;
				uint32_t bit;
				for (bit = 0u; v != 0u && bit < 8u; bit++) {
					if ((v & (1u << bit)) == 0u)
						continue;
					{
						uint64_t pa = pmem_local_base + ((uint64_t)(((off + b) << 3) + bit) << 12);
						if (pmem_in_vram(pa, 4096ull)) {
							if (pmem_zero_page(pa) != 0) {
								keep |= (uint8_t)(1u << bit);
								scrub_err = 1;
							} else {
								dirty = 1u;
							}
							hw_write(HW_FW_STATUS, FW_STATE_SCRUB << 8);
						} else {
							dirty = 1u;
						}
					}
				}
				next_line[b] = keep;
			}
			if (dirty && mmu_dma_line(pmem_tbase + off, next_line, 1, FW_DMA_TBL | FW_DMA_NOCACHE) != 0)
				scrub_err = 1;
		}
		if (pmem_invalidate(0ull, 0u) != 0)
			scrub_err = 1;
	} else {
		/* POR: place bitmap at top of VRAM, zero it, and program PMEM sub-bus. */
		pmem_tbase = pmem_local_base + pmem_local_bytes - pmem_tbytes;
		for (off = 0u; off < (uint32_t)pmem_tbytes; off += FW_LINE_BYTES) {
			hw_write(HW_FW_STATUS, FW_STATE_SCRUB << 8);
			if (mmu_dma_line(pmem_tbase + off, mmu_zero_line, 1, FW_DMA_TBL | FW_DMA_NOCACHE) != 0) {
				scrub_err = 1;
				break;
			}
		}
		if (!scrub_err) {
			hw_write(HW_PMEM_TBASE_HI_W, (uint32_t)(pmem_tbase >> 32));
			hw_write(HW_PMEM_TBASE_LO_W, (uint32_t)pmem_tbase);
			if (pmem_invalidate(0ull, 0u) != 0)
				scrub_err = 1;
		}
	}

	if (scrub_err) {
		hw_write(HW_FW_PMEM_CTL, 0u);
		hw_write(HW_ASYNC_FAULT, 5u); /* GHCI_FAULT_KIND_AXI_ERROR */
		return;
	}
	fw_pmem_zero_done = 1;
	hw_write(HW_FW_PMEM_CTL, HW_FW_PMEM_ZERO_DONE);
}

static int
mmu_clear_page(
	uint64_t base_addr)
{
	uint32_t offset;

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
mmu_level_shift(
	uint32_t lvl)
{
	uint32_t rem;

	if (!mmu_64bit)
		return (lvl == 0u) ? 22u : 12u;
	rem = (mmu_levels - 1u) - lvl;
	return 12u + rem * 9u;
}

static uint64_t
mmu_level_span(
	uint32_t lvl)
{
	return 1ull << mmu_level_shift(lvl);
}

static __attribute__((noinline)) uint64_t
mmu_line_get(
	const uint8_t *buf,
	uint32_t off)
{
	if (mmu_64bit) {
		uint64_t v;
		memcpy(&v, buf + off, 8);
		return v;
	} else {
		uint32_t v;
		memcpy(&v, buf + off, 4);
		return (uint64_t)v;
	}
}

static __attribute__((noinline)) void
mmu_line_put(
	uint8_t *buf,
	uint32_t off,
	uint64_t v)
{
	if (mmu_64bit) {
		memcpy(buf + off, &v, 8);
	} else {
		uint32_t v32 = (uint32_t)v;
		memcpy(buf + off, &v32, 4);
	}
}

static __attribute__((noinline)) uint32_t
mmu_level_index(
	uint64_t va,
	uint32_t lvl)
{
	uint32_t shift = mmu_level_shift(lvl);

	return (uint32_t)(va >> shift) & (mmu_64bit ? 0x1FFu : 0x3FFu);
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
	uint32_t epl = mmu_64bit ? 8u : 16u;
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
			if ((entry & 1ull) == 0ull ||
			    (skip_global && mmu_global_root != 0ull &&
			     mmu_is_global_tbl(entry & ~0xFFFull, cur_va, lvl + 1u))) {
				cur_va = mmu_next_span(cur_va, end_va, mmu_level_span(lvl));
				cur_tbl = 0ull;
				break;
			}
			cur_tbl = entry & ~0xFFFull;
		}
		if (cur_tbl != 0ull) {
			uint32_t lidx = mmu_level_index(cur_va, mmu_levels - 1u);
			uint32_t lb = lidx & ~(epl - 1u);
			uint32_t off = lidx - lb;
			uint32_t cnt = epl - off;
			uint64_t rem = (end_va - cur_va) >> 12;
			uint32_t k;
			if (rem < (uint64_t)cnt)
				cnt = (uint32_t)rem;
			if (fw_dma_read64(cur_tbl + (uint64_t)lb * entry_sz, mmu_read_line, 1) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			for (k = 0u; k < cnt; k++) {
				if ((mmu_line_get(mmu_read_line, (off + k) * entry_sz) & 1ull) != 0ull)
					return GHCI_VM_MAP_COLLISION;
			}
			cur_va += (uint64_t)cnt << 12;
		}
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
	uint64_t leaf_span = (mmu_levels >= 2u) ? mmu_level_span(mmu_levels - 2u) : 4096ull;
	uint64_t last_vpn[4];
	uint32_t pages = 0u;
	uint32_t lvl, idx, shift;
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
					if (is_private && mmu_global_root != 0ull &&
					    mmu_is_global_tbl(child, cur_va, lvl + 1u)) {
						shift = mmu_level_shift(lvl);
						vpn = cur_va >> shift;
						if (vpn != last_vpn[lvl]) {
							last_vpn[lvl] = vpn;
							pages++;
						}
					}
					cur_tbl = child;
					continue;
				}
				cur_tbl = 0ull;
			}
			shift = mmu_level_shift(lvl);
			vpn = cur_va >> shift;
			if (vpn != last_vpn[lvl]) {
				last_vpn[lvl] = vpn;
				pages++;
			}
		}
		cur_va = mmu_next_span(cur_va, end_va, leaf_span);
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
	uint32_t lvl, idx, entry_sz, epl;
	uint64_t cur_tbl, next_tbl;
	uint64_t entry, pte_flags;

	entry_sz = mmu_64bit ? 8u : 4u;
	epl = FW_LINE_BYTES / entry_sz;

	root = *root_ptr;
	if (root == 0ull) {
		root = mmu_alloc_pt_page(session_id);
		if (root == 0ull)
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;

		if (mmu_clear_page(root) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		*root_ptr = root;
		if (is_private)
			mmu_set_root_hw(slot, root);
	}

	pte_flags = 1ull | ((uint64_t)(slot & 0x3Fu) << 6);
	if (flags & GHCI_VM_FLAG_READ)      pte_flags |= (1ull << 1);
	if (flags & GHCI_VM_FLAG_WRITE)     pte_flags |= (1ull << 2);
	if (flags & GHCI_VM_FLAG_EXEC)      pte_flags |= (1ull << 3);
	if (flags & GHCI_VM_FLAG_COHERENT)  pte_flags |= (1ull << 4);
	if (flags & GHCI_VM_FLAG_WC)        pte_flags |= (1ull << 5);
	if (mmu_64bit && (flags & GHCI_VM_FLAG_PROTECTED))
		pte_flags |= MMU_PTE_PROT;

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
				    mmu_global_root != 0ull &&
				    mmu_is_global_tbl(next_tbl, cur_va, lvl + 1u)) {
					uint64_t adv = mmu_next_span(cur_va, end_va, mmu_level_span(lvl)) - cur_va;
					cur_va += adv;
					cur_pa += adv;
					cur_tbl = 0ull;
					break;
				}
				if (is_private && mmu_global_root != 0ull &&
				    mmu_is_global_tbl(next_tbl, cur_va, lvl + 1u)) {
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

		if (cur_tbl == 0ull)
			continue;

		/* Batch-write up to one full cache line of leaf PTEs per DMA. */
		{
			uint32_t lidx = mmu_level_index(cur_va, mmu_levels - 1u);
			uint32_t lb = lidx & ~(epl - 1u);
			uint32_t off = lidx - lb;
			uint32_t cnt = epl - off;
			uint64_t rem = (end_va - cur_va) >> 12;
			uint64_t line_pa = cur_tbl + (uint64_t)lb * entry_sz;
			uint32_t k;
			if (rem < (uint64_t)cnt)
				cnt = (uint32_t)rem;
			if (cnt < epl) {
				if (fw_dma_read64(line_pa, mmu_read_line, 1) != 0)
					return FW_VK_ERROR_DEVICE_LOST;
			}
			for (k = 0u; k < cnt; k++) {
				entry = ((cur_pa + ((uint64_t)k << 12)) & MMU_PTE_PA_MASK) | pte_flags;
				mmu_line_put(mmu_read_line, (off + k) * entry_sz, entry);
			}
			if (fw_dma_write64(line_pa, mmu_read_line, 1) != 0)
				return FW_VK_ERROR_DEVICE_LOST;
			if (is_private && mmu_64bit && (flags & GHCI_VM_FLAG_PROTECTED) != 0u)
				mmu_slots[slot].prot_pages += cnt;
			cur_va += (uint64_t)cnt << 12;
			cur_pa += (uint64_t)cnt << 12;
		}
	}

	return FW_VK_SUCCESS;
}

static int
mmu_tree_has_pa_range(
	uint64_t tbl,
	uint32_t lvl,
	uint64_t pa_lo,
	uint64_t pa_hi,
	int want_prot)
{
	uint8_t *lbuf = mmu_scan_lines[lvl];
	uint32_t esz = mmu_64bit ? 8u : 4u;
	uint32_t off, e;

	if (tbl == 0ull)
		return 0;
	for (off = 0u; off < 4096u; off += FW_LINE_BYTES) {
		if (fw_dma_read64(tbl + off, lbuf, 1) != 0)
			return 0;
		for (e = 0u; e < FW_LINE_BYTES; e += esz) {
			uint64_t entry = mmu_line_get(lbuf, e);
			if ((entry & 1ull) == 0ull)
				continue;
			if (lvl + 1u < mmu_levels) {
				if (mmu_tree_has_pa_range(entry & MMU_PTE_PA_MASK, lvl + 1u, pa_lo, pa_hi, want_prot))
					return 1;
			} else {
				uint64_t epa = entry & MMU_PTE_PA_MASK;
				int ep = (mmu_64bit && (entry & MMU_PTE_PROT) != 0ull) ? 1 : 0;
				if (epa >= pa_lo && epa < pa_hi && ep == want_prot)
					return 1;
			}
		}
	}
	return 0;
}

static int
mmu_any_slot_has_pa_range(
	uint64_t pa_lo,
	uint64_t pa_hi,
	int want_prot)
{
	uint32_t i;

	pa_lo &= MMU_PTE_PA_MASK;
	if (want_prot == 0 && mmu_global_root != 0ull &&
	    mmu_tree_has_pa_range(mmu_global_root, 0u, pa_lo, pa_hi, 0))
		return 1;
	for (i = 0u; i < MMU_HW_SLOTS; i++) {
		if (!mmu_slots[i].active || mmu_slots[i].root_pt == 0ull)
			continue;
		if (want_prot != 0 && (!mmu_slots[i].is_protected || mmu_slots[i].prot_pages == 0u))
			continue;
		if (mmu_tree_has_pa_range(mmu_slots[i].root_pt, 0u, pa_lo, pa_hi, want_prot))
			return 1;
	}
	return 0;
}

static int
pmem_reclaim_page(
	uint64_t pa)
{
	int err;

	if (!pmem_present || !pmem_in_vram(pa, 4096ull))
		return 0;
	if (mmu_any_slot_has_pa_range(pa, pa + 4096ull, 1))
		return 0;
	fw_wdt_hold(1);
	err = pmem_zero_page(pa);
	if (err == 0)
		err = pmem_bitmap_set_range(pa, 4096ull, 0);
	fw_wdt_hold(0);
	return err;
}

static void
pmem_reclaim_push(
	uint64_t pa)
{
	if (pmem_reclaim_cnt > 0u) {
		struct pmem_reclaim_run *prev = &pmem_reclaim_buf[pmem_reclaim_cnt - 1u];
		if (prev->pa + ((uint64_t)prev->pages << 12) == pa) {
			prev->pages++;
			return;
		}
	}
	if (pmem_reclaim_cnt < 64u) {
		pmem_reclaim_buf[pmem_reclaim_cnt].pa = pa;
		pmem_reclaim_buf[pmem_reclaim_cnt].pages = 1u;
		pmem_reclaim_cnt++;
	}
}

static int
pmem_reclaim_flush(void)
{
	uint32_t i;
	int err = 0;

	if (pmem_reclaim_cnt == 0u)
		return 0;
	mmu_flush_and_drain(3u);
	for (i = 0u; i < pmem_reclaim_cnt && err == 0; i++) {
		uint64_t base = pmem_reclaim_buf[i].pa;
		uint32_t pages = pmem_reclaim_buf[i].pages;
		uint64_t bytes = (uint64_t)pages << 12;
		if (!pmem_present || !pmem_in_vram(base, bytes))
			continue;
		if (!mmu_any_slot_has_pa_range(base, base + bytes, 1)) {
			uint32_t p;
			fw_wdt_hold(1);
			for (p = 0u; p < pages; p++) {
				err = pmem_zero_page(base + ((uint64_t)p << 12));
				if (err != 0)
					break;
			}
			if (p > 0u) {
				int berr = pmem_bitmap_set_range(base, (uint64_t)p << 12, 0);
				if (err == 0)
					err = berr;
			}
			fw_wdt_hold(0);
		} else {
			uint32_t p;
			for (p = 0u; p < pages && err == 0; p++)
				err = pmem_reclaim_page(base + ((uint64_t)p << 12));
		}
	}
	pmem_reclaim_cnt = 0u;
	return err;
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

struct mmu_unmap_ctx {
	uint32_t session_id;
	int slot;
	int is_private;
	int need_prot_reclaim;
	int dry_run;
	uint64_t unmap_va;
	uint64_t unmap_end;
	uint64_t comp_pa;
	uint32_t max_freed;
	uint32_t freed_total;
	int error;
};

static int
mmu_unmap_walk(
	struct mmu_unmap_ctx *ctx,
	uint64_t tbl,
	uint32_t lvl,
	uint64_t base_va)
{
	uint32_t esz_sh = mmu_64bit ? 3u : 2u;
	uint32_t esz = 1u << esz_sh;
	uint32_t epl_sh = 6u - esz_sh;
	uint32_t epl = 1u << epl_sh;
	uint32_t n_ent = mmu_64bit ? 512u : 1024u;
	uint32_t shift = mmu_level_shift(lvl);
	uint64_t tbl_span = (uint64_t)n_ent << shift;
	uint64_t tbl_end = base_va + tbl_span;
	uint64_t lo_va = (ctx->unmap_va > base_va) ? ctx->unmap_va : base_va;
	uint64_t hi_va = (ctx->unmap_end < tbl_end) ? ctx->unmap_end : tbl_end;
	uint32_t first_idx = (uint32_t)((lo_va - base_va) >> shift);
	uint32_t last_idx = (uint32_t)((hi_va - 1ull - base_va) >> shift);
	int full_cover = (first_idx == 0u && last_idx == n_ent - 1u);
	uint32_t first_line, last_line, li, sl;
	uint8_t *lbuf = mmu_walk_lines[lvl];
	int any_kept = 0;

	/* Fully-covered leaf table: empty in O(1) DMAs unless protected reclaim or root. */
	if (lvl + 1u == mmu_levels && full_cover) {
		if (ctx->dry_run || (lvl > 0u && !ctx->need_prot_reclaim))
			return 1;
	}

	first_line = first_idx >> epl_sh;
	last_line = last_idx >> epl_sh;
	for (li = first_line; li <= last_line; li++) {
		int line_dirty = 0;
		if (fw_dma_read64(tbl + (uint64_t)li * FW_LINE_BYTES, lbuf, 1) != 0) {
			ctx->error = FW_VK_ERROR_DEVICE_LOST;
			return 0;
		}
		for (sl = 0u; sl < epl; sl++) {
			uint32_t idx = li * epl + sl;
			uint64_t entry = mmu_line_get(lbuf, sl * esz);
			if ((entry & 1ull) == 0ull)
				continue;
			if (idx < first_idx || idx > last_idx) {
				any_kept = 1;
				continue;
			}
			if (lvl + 1u == mmu_levels) {
				if (!ctx->dry_run) {
					if (ctx->need_prot_reclaim && mmu_64bit && (entry & MMU_PTE_PROT) != 0ull) {
						if (ctx->slot > 0 && mmu_slots[ctx->slot].prot_pages > 0u)
							mmu_slots[ctx->slot].prot_pages--;
						pmem_reclaim_push(entry & MMU_PTE_PA_MASK);
					}
					mmu_line_put(lbuf, sl * esz, 0ull);
					line_dirty = 1;
				}
			} else {
				uint64_t child = entry & MMU_PTE_PA_MASK;
				uint64_t eva = base_va + ((uint64_t)idx << shift);
				int child_empty;
				if (ctx->is_private && mmu_global_root != 0ull &&
				    mmu_is_global_tbl(child, eva, lvl + 1u)) {
					if (ctx->session_id != GHCI_SESSION_ALL) {
						any_kept = 1;
					} else {
						struct mmu_unmap_ctx sub = *ctx;
						sub.is_private = 0;
						sub.need_prot_reclaim = 0;
						sub.dry_run = 1;
						sub.freed_total = 0u;
						sub.error = 0;
						child_empty = mmu_unmap_walk(&sub, child, lvl + 1u, eva);
						if (sub.error != 0) {
							ctx->error = sub.error;
							return 0;
						}
						if (child_empty) {
							if (!ctx->dry_run) {
								mmu_line_put(lbuf, sl * esz, 0ull);
								line_dirty = 1;
							}
						} else {
							any_kept = 1;
						}
					}
					continue;
				}
				child_empty = mmu_unmap_walk(ctx, child, lvl + 1u, eva);
				if (ctx->error != 0)
					return 0;
				if (child_empty) {
					if (ctx->dry_run) {
						ctx->freed_total++;
					} else {
						mmu_line_put(lbuf, sl * esz, 0ull);
						line_dirty = 1;
						if (ctx->comp_pa != ~0ull && ctx->freed_total < ctx->max_freed) {
							uint32_t ent[4];
							ent[0] = (uint32_t)child;
							ent[1] = (uint32_t)(child >> 32);
							ent[2] = 4096u;
							ent[3] = 0u;
							if (fw_copy_out64_nc(ctx->comp_pa + 16ull + (uint64_t)ctx->freed_total * 16ull, ent, sizeof(ent)) != 0) {
								ctx->error = FW_VK_ERROR_DEVICE_LOST;
								return 0;
							}
						}
						ctx->freed_total++;
					}
				} else {
					any_kept = 1;
				}
			}
		}
		if (!ctx->dry_run && line_dirty) {
			if (fw_dma_write64(tbl + (uint64_t)li * FW_LINE_BYTES, lbuf, 1) != 0) {
				ctx->error = FW_VK_ERROR_DEVICE_LOST;
				return 0;
			}
		}
		if (!ctx->dry_run && pmem_reclaim_cnt >= 56u) {
			int rerr = pmem_reclaim_flush();
			if (rerr != 0) {
				ctx->error = rerr;
				return 0;
			}
		}
	}

	if (any_kept || lvl == 0u)
		return 0;
	if (full_cover)
		return 1;

	/* Check remaining lines outside [first_line, last_line] once per table (line-batched). */
	for (li = 0u; li < 4096u / FW_LINE_BYTES; li++) {
		if (li >= first_line && li <= last_line)
			continue;
		if (fw_dma_read64(tbl + (uint64_t)li * FW_LINE_BYTES, mmu_read_line, 1) != 0) {
			ctx->error = FW_VK_ERROR_DEVICE_LOST;
			return 0;
		}
		for (sl = 0u; sl < epl; sl++) {
			if ((mmu_line_get(mmu_read_line, sl * esz) & 1ull) != 0ull)
				return 0;
		}
	}
	return 1;
}

static int
mmu_run_unmap(
	uint32_t session_id,
	int slot,
	uint64_t root,
	int is_private,
	uint64_t gpu_va,
	uint64_t size_bytes,
	uint64_t comp_pa,
	uint32_t max_freed,
	uint32_t *freed_total,
	int dry_run)
{
	struct mmu_unmap_ctx ctx;

	if (root == 0ull)
		return 0;
	ctx.session_id = session_id;
	ctx.slot = slot;
	ctx.is_private = is_private;
	ctx.need_prot_reclaim = (pmem_present && is_private && slot > 0 &&
				 mmu_slots[slot].is_protected && mmu_slots[slot].prot_pages > 0u) ? 1 : 0;
	ctx.dry_run = dry_run;
	ctx.unmap_va = gpu_va;
	ctx.unmap_end = gpu_va + size_bytes;
	ctx.comp_pa = comp_pa;
	ctx.max_freed = max_freed;
	ctx.freed_total = *freed_total;
	ctx.error = 0;
	(void)mmu_unmap_walk(&ctx, root, 0u, 0ull);
	*freed_total = ctx.freed_total;
	return ctx.error;
}

static int
mmu_unmap_slot(
	uint32_t slot,
	uint64_t gpu_va,
	uint64_t size_bytes)
{
	uint64_t root = mmu_slots[slot].root_pt;
	uint32_t dummy = 0u;
	int err;

	if (root == 0ull)
		return FW_VK_SUCCESS;

	if (fw_wait_units() != 0)
		return FW_VK_ERROR_DEVICE_LOST;
	pmem_reclaim_cnt = 0u;
	err = mmu_run_unmap(mmu_slots[slot].session_id, (int)slot, root, 1,
			    gpu_va, size_bytes, ~0ull, 0u, &dummy, 0);
	if (err == 0)
		err = pmem_reclaim_flush();
	if (err != 0)
		return err;

	/* Drain in-flight memory requests and trigger hardware TLB flush for this HW slot */
	mmu_flush_and_drain(((slot & 0xFu) << 4) | 1u);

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

		fw_wdt_hold(1);
		if (mmu_check_collision_tbl(mmu_global_root, gpu_va, size_bytes) != FW_VK_SUCCESS) {
			fw_wdt_hold(0);
			return GHCI_VM_MAP_COLLISION;
		}
		needed_pages = mmu_count_pt_pages_tbl(mmu_global_root, 0, gpu_va, size_bytes);
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			uint64_t sroot;
			if (!mmu_slots[i].active || mmu_slots[i].faulted)
				continue;
			if (mmu_check_collision(i, gpu_va, size_bytes) != FW_VK_SUCCESS) {
				fw_wdt_hold(0);
				return GHCI_VM_MAP_COLLISION;
			}
			sroot = mmu_slots[i].root_pt;
			if (sroot != 0ull) {
				uint64_t cv = gpu_va, ev = gpu_va + size_bytes;
				uint64_t step = mmu_level_span(0u);
				while (cv < ev) {
					uint32_t idx0 = mmu_level_index(cv, 0u);
					uint64_t pde = 0ull;
					uint64_t next_cv = (cv & ~(step - 1ull)) + step;
					if (mmu_read_entry(sroot + idx0 * entry_sz, &pde) != 0) {
						fw_wdt_hold(0);
						return FW_VK_ERROR_DEVICE_LOST;
					}
					if ((pde & 1ull) != 0ull &&
					    !(mmu_global_root != 0ull && mmu_is_global_tbl(pde & ~0xFFFull, cv, 1u))) {
						uint64_t sub_end = (next_cv < ev && next_cv > cv) ? next_cv : ev;
						needed_pages += mmu_count_pt_pages_tbl(sroot, 1, cv, sub_end - cv);
					}
					cv = (next_cv < ev && next_cv > cv) ? next_cv : ev;
				}
			}
		}
		if (needed_pages > (mmu_pt_rem >> 12)) {
			mmu_pt_required_bytes = needed_pages * 4096u;
			fw_wdt_hold(0);
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
		}
		error = mmu_map_tbl(&mmu_global_root, 0, 0u, GHCI_SESSION_KERNEL, flags,
				    gpu_va, phys_addr, size_bytes);
		if (error != FW_VK_SUCCESS) {
			fw_wdt_hold(0);
			return error;
		}

		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			uint64_t sroot;
			uint64_t cv = gpu_va, cp = phys_addr, ev = gpu_va + size_bytes;
			uint64_t step = mmu_level_span(0u);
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
				uint64_t sub_end = (next_cv < ev && next_cv > cv) ? next_cv : ev;
				uint64_t sub_sz = sub_end - cv;
				if (mmu_read_entry(sroot + idx0 * entry_sz, &pde) != 0 ||
				    mmu_read_entry(mmu_global_root + idx0 * entry_sz, &gpde) != 0) {
					fw_wdt_hold(0);
					return FW_VK_ERROR_DEVICE_LOST;
				}
				if ((pde & 1ull) == 0ull) {
					if (mmu_write_entry(sroot + idx0 * entry_sz, gpde) != 0) {
						fw_wdt_hold(0);
						return FW_VK_ERROR_DEVICE_LOST;
					}
				} else if ((pde & ~0xFFFull) != (gpde & ~0xFFFull)) {
					error = mmu_map_slot(i, GHCI_SESSION_ALL, flags, cv, cp, sub_sz);
					if (error != FW_VK_SUCCESS) {
						uint32_t j, dummy = 0u;
						(void)mmu_run_unmap(GHCI_SESSION_ALL, -1, mmu_global_root, 0,
								    gpu_va, size_bytes, ~0ull, 0u, &dummy, 0);
						for (j = 0u; j < i; j++) {
							if (mmu_slots[j].active && !mmu_slots[j].faulted)
								(void)mmu_unmap_slot(j, gpu_va, size_bytes);
						}
						fw_wdt_hold(0);
						return error;
					}
				}
				cp += sub_sz;
				cv = sub_end;
			}
		}

		fw_wdt_hold(0);
		return FW_VK_SUCCESS;
	}

	s = mmu_find_slot(session_id);
	if (s < 0 && fw_session_is_open(session_id)) {
		fw_mmu_session_open(session_id);
		s = mmu_find_slot(session_id);
	}
	if (s < 0 || mmu_slots[s].faulted)
		return GHCI_VM_MAP_INVALID_SESSION;

	fw_wdt_hold(1);
	if ((flags & GHCI_VM_FLAG_PROTECTED) != 0u) {
		if (!mmu_slots[s].is_protected || !pmem_in_vram(phys_addr, size_bytes) ||
		    mmu_any_slot_has_pa_range(phys_addr, phys_addr + size_bytes, 0)) {
			fw_wdt_hold(0);
			return FW_VK_ERROR_INITIALIZATION_FAILED;
		}
	}

	if (mmu_check_collision((uint32_t)s, gpu_va, size_bytes) != FW_VK_SUCCESS ||
	    mmu_check_collision_tbl(mmu_global_root, gpu_va, size_bytes) != FW_VK_SUCCESS) {
		fw_wdt_hold(0);
		return GHCI_VM_MAP_COLLISION;
	}
	{
		uint32_t needed_pages = mmu_count_pt_pages((uint32_t)s, gpu_va, size_bytes);
		if (needed_pages > (mmu_pt_rem >> 12)) {
			mmu_pt_required_bytes = needed_pages * 4096u;
			fw_wdt_hold(0);
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
		}
	}

	error = mmu_map_slot((uint32_t)s, session_id, flags, gpu_va, phys_addr, size_bytes);
	if (error == FW_VK_SUCCESS && (flags & GHCI_VM_FLAG_PROTECTED) != 0u)
		error = pmem_bitmap_set_range(phys_addr, size_bytes, 1);
	fw_wdt_hold(0);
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
		fw_wdt_hold(1);
		error = mmu_run_unmap(GHCI_SESSION_ALL, -1, mmu_global_root, 0,
				      gpu_va, size_bytes, ~0ull, 0u, &cnt, 1);
		for (i = 0u; error == 0 && i < MMU_HW_SLOTS; i++) {
			if (mmu_slots[i].active)
				error = mmu_run_unmap(GHCI_SESSION_ALL, (int)i, mmu_slots[i].root_pt, 1,
						      gpu_va, size_bytes, ~0ull, 0u, &cnt, 1);
		}
		if (error != 0) {
			fw_wdt_hold(0);
			return error;
		}
		if (freed_total != NULL)
			*freed_total = cnt;
		if (cnt > max_freed) {
			fw_wdt_hold(0);
			return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
		}

		cnt = 0u;
		pmem_reclaim_cnt = 0u;
		if (fw_wait_units() != 0) {
			fw_wdt_hold(0);
			return FW_VK_ERROR_DEVICE_LOST;
		}
		mmu_flush_l2_and_caches();
		for (i = 0u; i < MMU_HW_SLOTS; i++) {
			if (!mmu_slots[i].active)
				continue;
			error = mmu_run_unmap(GHCI_SESSION_ALL, (int)i, mmu_slots[i].root_pt, 1,
					      gpu_va, size_bytes, comp_pa, max_freed, &cnt, 0);
			if (error != 0) {
				fw_wdt_hold(0);
				return error;
			}
		}
		error = mmu_run_unmap(GHCI_SESSION_ALL, -1, mmu_global_root, 0,
				      gpu_va, size_bytes, comp_pa, max_freed, &cnt, 0);
		if (error == 0)
			error = pmem_reclaim_flush();
		mmu_flush_and_drain(3u);
		fw_wdt_hold(0);
		if (freed_total != NULL)
			*freed_total = cnt;
		return (error != 0) ? error : FW_VK_SUCCESS;
	}

	s = mmu_find_slot(session_id);
	if (s < 0 || mmu_slots[s].faulted)
		return GHCI_VM_UNMAP_INVALID_SESSION;

	fw_wdt_hold(1);
	error = mmu_run_unmap(session_id, s, mmu_slots[s].root_pt, 1,
			      gpu_va, size_bytes, ~0ull, 0u, &cnt, 1);
	if (error != 0) {
		fw_wdt_hold(0);
		return error;
	}
	if (freed_total != NULL)
		*freed_total = cnt;
	if (cnt > max_freed) {
		fw_wdt_hold(0);
		return FW_VK_ERROR_OUT_OF_DEVICE_MEMORY;
	}

	cnt = 0u;
	pmem_reclaim_cnt = 0u;
	if (fw_wait_units() != 0) {
		fw_wdt_hold(0);
		return FW_VK_ERROR_DEVICE_LOST;
	}
	mmu_flush_l2_and_caches();
	error = mmu_run_unmap(session_id, s, mmu_slots[s].root_pt, 1,
			      gpu_va, size_bytes, comp_pa, max_freed, &cnt, 0);
	if (error == 0)
		error = pmem_reclaim_flush();
	mmu_flush_and_drain((((uint32_t)s & 0xFu) << 4) | 1u);
	fw_wdt_hold(0);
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

static int
mmu_free_tree(
	uint64_t table_addr,
	uint32_t lvl,
	int reclaim_prot)
{
	uint8_t *lbuf = mmu_walk_lines[lvl];
	uint32_t esz = mmu_64bit ? 8u : 4u;
	uint32_t off, e;
	int err = 0;

	for (off = 0u; off < 4096u; off += FW_LINE_BYTES) {
		if (fw_dma_read64(table_addr + off, lbuf, 1) != 0)
			return FW_VK_ERROR_DEVICE_LOST;
		for (e = 0u; e < FW_LINE_BYTES; e += esz) {
			uint64_t entry = mmu_line_get(lbuf, e);
			if ((entry & 1ull) == 0ull)
				continue;
			if (lvl + 1u < mmu_levels) {
				err = mmu_free_tree(entry & MMU_PTE_PA_MASK, lvl + 1u, reclaim_prot);
				if (err != 0)
					return err;
			} else if (reclaim_prot && pmem_present && mmu_64bit && (entry & MMU_PTE_PROT) != 0ull) {
				err = pmem_reclaim_page(entry & MMU_PTE_PA_MASK);
				if (err != 0)
					return err;
			}
		}
	}
	return 0;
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
		    fw_mmu_pmem_overlaps(init_pt_pa, 4096ull))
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
	mmu_slots[slot].prot_pages = 0u;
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
	{
		uint32_t prev_prot_pages = mmu_slots[slot].prot_pages;
		mmu_slots[slot].active = 0;
		mmu_slots[slot].faulted = 0;
		mmu_slots[slot].is_protected = 0;
		mmu_slots[slot].prot_pages = 0u;
		mmu_slots[slot].session_id = 0u;
		mmu_slots[slot].root_pt = 0ull;

		/* Clear Hardware MMU root pointer & flush TLB before zeroing protected pages */
		hw_write(HW_MMU_SESSION, slot);
		hw_write(HW_MMU_ROOT_PT_HI, 0u);
		hw_write(HW_MMU_ROOT_PT, 0u);
		hw_write(HW_MMU_FLUSH, ((slot & 0xFu) << 4) | 1u);

		if (root != 0ull && was_prot && prev_prot_pages > 0u) {
			if (mmu_free_tree(root, 0u, 1) != 0)
				hw_write(HW_ASYNC_FAULT, 5u); /* GHCI_FAULT_KIND_AXI_ERROR */
		}
	}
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
