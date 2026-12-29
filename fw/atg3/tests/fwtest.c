/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * fwtest.c: host test suite for the pure GHCI 1.0/1.1 CP firmware (fw/atg3/).
 *
 * Every test exercises the structured GHCI ring command protocol (`host_raw`,
 * matching RTL `.GHCI_ONLY(1)`) plus unit tests for format.c and float.c.
 */

#include "fwhost.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../fw.h"
#include "../hw.h"
#include "../ghci_v003.h"
#include "ghci_cmd.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"

#define TAG 5u
#define TABLE_BASE 0x00200000u

static int test_case(const char *name, int failures_before);
static uint32_t v003_hdr(uint32_t op, uint32_t total_dwords, uint32_t flags);
static void v003_raw_vm_map(uint32_t sid, uint32_t flags, uint64_t gpu_va, uint64_t phys, uint64_t size, uint64_t pt_pa, uint32_t pt_bytes, uint64_t comp_pa);
static void v003_raw_vm_unmap(uint32_t sid, uint32_t flags, uint64_t gpu_va, uint64_t size, uint64_t comp_pa, uint32_t comp_bytes);
static void v003_raw_session_open(uint32_t sid, uint32_t flags, uint64_t pt_pa, uint32_t pt_bytes);
static void v003_raw_session_close(uint32_t sid);
static void v003_raw_bind_session(uint32_t sid);
static void v003_raw_mmu_enable(uint64_t pt_pa, uint32_t pt_bytes);
static void v003_start_flat_vram(void);
static void v003_start_flat_simple(void);
static void v003_make_gfx_pso(uint32_t pso_addr);
static void v003_bind_valid_gfx_pso(uint32_t tag, uint32_t pso_addr);

static void test_ghci_mmu_sessions(void);
static void test_ghci_prot(void);
static void test_bind_epoch(void);
static void test_ghci_draw_render(void);
static void test_ghci_narrow_writes(void);
static void test_ghci_transfer_blit_resolve(void);
static void test_ghci_format_float(void);
static void test_v003_flat_vram(void);
static void test_v003_pmem_and_coherence(void);
static void test_v003_dispatch_and_barrier2(void);
static void test_v003_dynamic_states_and_pso(void);
static void test_v003_render_pass2_and_scoping(void);
static void test_v003_copy_astc_indirect_query(void);
static void test_v003_fill_mode_and_ds_formats(void);
static void test_v003_ds_aspects(void);
static void test_v003_resolve_d32_nan(void);
static void test_v003_resolve_ycbcr(void);
static void test_v003_query_multiview_mix(void);
static void test_v003_query_multiview_no_draw(void);

int
main(void)
{
	test_ghci_mmu_sessions();
	test_ghci_prot();
	test_bind_epoch();
	test_ghci_draw_render();
	test_ghci_narrow_writes();
	test_ghci_transfer_blit_resolve();
	test_ghci_format_float();
	test_v003_flat_vram();
	test_v003_pmem_and_coherence();
	test_v003_dispatch_and_barrier2();
	test_v003_dynamic_states_and_pso();
	test_v003_render_pass2_and_scoping();
	test_v003_copy_astc_indirect_query();
	test_v003_fill_mode_and_ds_formats();
	test_v003_ds_aspects();
	test_v003_resolve_d32_nan();
	test_v003_resolve_ycbcr();
	test_v003_query_multiview_mix();
	test_v003_query_multiview_no_draw();

	if (host_failures != 0) {
		printf("FAIL fwtest: %d failures\n", host_failures);
		return 1;
	}
	printf("PASS fwtest\n");
	return 0;
}

static int
test_case(
	const char *name,
	int failures_before)
{
	if (host_failures == failures_before) {
		printf("PASS fwtest.%s\n", name);
		return 1;
	}
	printf("FAIL fwtest.%s\n", name);
	return 0;
}

/* Whether a SET_REG from the µop `from` on wrote a STATE word in [low, high). */
static int
set_reg_since(
	uint32_t from,
	uint32_t low,
	uint32_t high)
{
	uint32_t index = host_uop_find(GHCI_OP_SET_REG, from);

	while (index < host_uop_count) {
		uint32_t word;
		for (word = index + 1u; word + 1u <= index + (host_uops[index] & 0xFFu); word += 2u) {
			if (host_uops[word] >= low && host_uops[word] < high)
				return 1;
		}
		index = host_uop_find(GHCI_OP_SET_REG, index + 1u);
	}
	return 0;
}

static int
state_reset_since(
	uint32_t from)
{
	return set_reg_since(from, GHCI_S_VS_BASE, GHCI_S_VS_BASE + 1u);
}

static int
tu_window_since(
	uint32_t from)
{
	return set_reg_since(from, GHCI_S_TU, GHCI_S_TU + 256u) ||
	       set_reg_since(from, GHCI_S_TU_VS, GHCI_S_TU_VS + 256u);
}

static void
raw_barrier_draw(void)
{
	uint32_t args[4];

	args[0] = 0;
	args[1] = 0;
	args[2] = 0;
	host_raw(TAG, GHCI_CMD_BARRIER | 4u << 8, args, 3);
	args[0] = 3;
	args[1] = 1;
	args[2] = 0;
	args[3] = 0;
	host_raw(TAG, GHCI_CMD_DRAW | 5u << 8, args, 4);
}

static void
raw_bind(void)
{
	uint32_t args[1];

	args[0] = GHCI_SESSION_KERNEL;
	host_raw(TAG, GHCI_CMD_BIND_SESSION | 2u << 8, args, 1);
}

static void
start_flat_epoch(
	uint32_t epoch)
{
	host_reset();
	host_walker_enable(0);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();
	fw_uop_reset();
	host_bind_epoch_set(epoch);
	fw_ghci_bind_epoch_forget();
}

/*
 * 1. Autonomous MMU sessions, O(N) unmap (M1), write/exec-only maps (M3),
 *    zero-prot fast close (m6), header/reader BAD_REG & §7.1 priority (m8a/m8c),
 *    and global unmap TLB flush (m10).
 */
static void
test_ghci_mmu_sessions(void)
{
	uint32_t pt_kern = 0x00100000u;
	uint32_t pt_s1 = 0x00101000u;
	uint32_t pt_s2 = 0x00102000u;
	uint32_t pt_pool = 0x00110000u;
	uint32_t comp_pa = 0x00200000u;
	uint32_t unmap_comp = 0x00200100u;
	uint32_t qinfo_pa = 0x00200200u;
	uint32_t qa[4];
	uint32_t ops, tlb_before;
	uint64_t pa = 0ull;
	int before = host_failures;

	host_reset();
	host_walker_enable(1);
	host_set_boot_va_pa(32u, 40u);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();

	/* Legacy/zero opcode rejected with BAD_REG (3) */
	host_fault_clear();
	host_raw(0u, 0u, qa, 0u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 3u, "zero header rejected BAD_REG");

	/* §7.1 priority (m8c): MMU==OFF returns INVALID_OP before KICK_ABSENT on PROTECTED */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	fw_mmu_init();
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00400000ull, 0x00400000ull, 4096ull, pt_pool, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "MMU==OFF VM_MAP -> INVALID_OP before KICK_ABSENT");
	v003_raw_session_open(1u, GHCI_SESSION_FLAG_PROTECTED, pt_s1, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "MMU==OFF SESSION_OPEN -> INVALID_OP before KICK_ABSENT");
	host_set_v11_caps(1);
	fw_mmu_init();

	/* Truncated payload -> BAD_REG (m8a) */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_MMU_ENABLE, 6u, 0u), qa, 2u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 3u, "truncated packet -> BAD_REG");

	/* CMD_VM_QUERY_PT_MEM */
	qa[0] = qinfo_pa; qa[1] = 0u; qa[2] = 64u; qa[3] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_VM_QUERY_PT_MEM, 5u, 0u), qa, 4u);
	host_check(host_fault_count == 0u && host_peek(qinfo_pa) >= 2u, "VM_QUERY_PT_MEM OK");

	/* Enable MMU & open sessions */
	v003_raw_mmu_enable(pt_kern, 4096u);
	host_check(host_fault_count == 0u, "MMU_ENABLE OK");
	v003_raw_session_open(1u, 0u, pt_s1, 4096u);
	host_check(host_fault_count == 0u, "SESSION_OPEN sid=1 OK");
	v003_raw_session_open(2u, 0u, pt_s2, 4096u);
	host_check(host_fault_count == 0u, "SESSION_OPEN sid=2 OK");

	/* M3: CAP_MMU==1 permits WRITE-only and EXEC-only mappings (spec §7.3.1:1024) */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_WRITE,
			0x00400000ull, 0x00800000ull, 4096ull, pt_pool, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "M3: WRITE-only VM_MAP succeeds under MMU");
	host_check(fw_mmu_translate_write(1u, 0x00400000ull, &pa) == 0 && pa == 0x00800000ull,
		   "M3: WRITE-only mapping translates for write");
	host_check(fw_mmu_translate_read(1u, 0x00400000ull, &pa) == -2,
		   "M3: WRITE-only mapping denies read (PERM_FAULT)");

	v003_raw_vm_map(1u, GHCI_VM_FLAG_EXEC,
			0x00401000ull, 0x00801000ull, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "M3: EXEC-only VM_MAP succeeds under MMU");

	/* M1: 2 MiB (512 pages, full leaf table) map & O(N) unmap */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00600000ull, 0x00A00000ull, 0x00200000ull, pt_pool + 0x8000u, 0x10000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "M1: 2 MiB VM_MAP OK");
	host_dma_counts_clear();
	v003_raw_vm_unmap(1u, 0u, 0x00600000ull, 0x00200000ull, unmap_comp, 4096u);
	ops = host_dma_read_cnt + host_dma_write_cnt;
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u && host_peek(unmap_comp + 4u) >= 1u,
		   "M1: 2 MiB VM_UNMAP OK & reports freed leaf");
	host_check(ops < 100u, "M1: 2 MiB VM_UNMAP runs in O(N) (<100 DMAs)");

	/* M1: Empty 1 GiB range unmap does not scan nonexistent pages */
	host_dma_counts_clear();
	v003_raw_vm_unmap(1u, 0u, 0x40000000ull, 0x40000000ull, unmap_comp, 4096u);
	ops = host_dma_read_cnt + host_dma_write_cnt;
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u && host_peek(unmap_comp + 4u) == 0u,
		   "M1: empty 1 GiB VM_UNMAP OK");
	host_check(ops < 64u, "M1: empty 1 GiB VM_UNMAP skips empty PDEs (<64 DMAs)");

	/* m10: GHCI_SESSION_ALL global map & unmap invalidates TLB after unmapping global root */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00C00000ull, 0x00C00000ull, 0x2000ull, pt_pool + 0x20000u, 0x10000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "global 0xFFFF VM_MAP OK");
	tlb_before = host_mmu_tlb_invs;
	v003_raw_vm_unmap(GHCI_SESSION_ALL, 0u, 0x00C00000ull, 0x2000ull, unmap_comp, 4096u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u && host_mmu_tlb_invs > tlb_before,
		   "m10: global 0xFFFF VM_UNMAP flushes TLB");

	/* m6: Closing unprotected session does zero PT tree-walk DMAs */
	host_dma_counts_clear();
	v003_raw_session_close(1u);
	host_check(host_fault_count == 0u && (host_dma_read_cnt + host_dma_write_cnt) <= 2u,
		   "m6: unprotected SESSION_CLOSE skips PT walk");
	v003_raw_session_close(2u);
	host_check(host_fault_count == 0u, "SESSION_CLOSE sid=2 OK");

	(void)test_case("ghci.mmu_sessions", before);
}

/*
 * 2. CAP_PROT physical-range protection via structured GHCI commands
 *    (M3 READ-required under CAP_MMU==0, RW->RO single drain m11, CAM grant, close).
 */
static void
test_ghci_prot(void)
{
	uint32_t comp_pa = 0x00180000u;
	uint32_t unmap_comp = 0x00180100u;
	uint32_t s1, s2;
	int before = host_failures;

	host_reset();
	host_prot_enable(4u, 8u);
	host_set_mem_layout(0u, 0u, 0x01000000u);
	host_prot_table(TABLE_BASE, 0u, 0x01000000u >> 12);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();

	v003_raw_session_open(1u, 0u, 0ull, 0u);
	host_check(host_fault_count == 0u, "PROT SESSION_OPEN sid=1 OK");
	v003_raw_session_open(2u, 0u, 0ull, 0u);
	host_check(host_fault_count == 0u, "PROT SESSION_OPEN sid=2 OK");
	s1 = host_prot_slot(1u);
	s2 = host_prot_slot(2u);
	host_check(s1 != 0u && s2 != 0u && s1 != s2, "PROT assigns distinct slots");

	/* M3: CAP_MMU==0 requires READ permission */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_WRITE,
			0x00400000ull, 0x00400000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "M3: CAP_PROT rejects WRITE-only without READ");

	/* RW map owned by sid=1 */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00400000ull, 0x00400000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "PROT sid=1 RW map OK");
	host_check(host_prot_allowed(s1, 0x00400000u, 1) && !host_prot_allowed(s2, 0x00400000u, 0),
		   "PROT enforces ownership");

	/* m11: RW -> RO downgrade across 4 granules succeeds & drains once */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ,
			0x00400000ull, 0x00400000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "m11: PROT RW->RO downgrade OK");
	host_check(host_prot_allowed(s1, 0x00400000u, 0) && !host_prot_allowed(s1, 0x00400000u, 1),
		   "m11: downgraded range is read-only");

	/* Cross-session RO grant into CAM for sid=2; RW collision rejected */
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ,
			0x00400000ull, 0x00400000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u && host_prot_cam(s2, 0x00400000u, 0x4000u) == 1u,
		   "PROT cross-session RO CAM grant OK");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00400000ull, 0x00400000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == GHCI_VM_MAP_COLLISION,
		   "PROT cross-session RW returns COLLISION");

	/* Close sid=1 & sid=2 reclaims table bytes and CAM entries cleanly */
	v003_raw_vm_unmap(1u, 0u, 0x00400000ull, 0x4000ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u, "PROT unmap OK");
	v003_raw_session_close(2u);
	v003_raw_session_close(1u);
	host_check(host_prot_byte(0x00400000u) == 0u && host_prot_cam(0u, 0u, 0u) == 0u,
		   "PROT close clears table bytes and CAM");

	(void)test_case("ghci.prot", before);
}

/*
 * 3. Bind epoch synchronization & m7 implicit RP close fault-log ordering.
 */
static void
test_bind_epoch(void)
{
	uint32_t mark;
	int before = host_failures;

	start_flat_epoch(5);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset at the start with the counter at 5");
	host_check(!tu_window_since(mark), "no TU window write at the start");

	host_bind_epoch_set(6);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(state_reset_since(mark), "a foreign bind resets the state");
	host_check(!tu_window_since(mark), "the reset leaves the TU windows");
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "the reset happens once");

	start_flat_epoch(5);
	raw_barrier_draw();
	host_bind_epoch_hold(1);
	raw_bind();
	host_check(host_state_written(0x1FCu), "the bind wrote the session register");
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset while the bind is pending");
	host_check(!tu_window_since(mark), "no TU window write while the bind is pending");
	host_bind_epoch_hold(0);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset when the bind has run");

	start_flat_epoch(5);
	host_bind_epoch_hold(1);
	raw_bind();
	host_bind_epoch_hold(0);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset after a first bind");

	start_flat_epoch(0);
	mark = host_uop_count;
	raw_bind();
	host_check(set_reg_since(mark, 0x1FCu, 0x1FDu), "the bind writes the session register");
	host_check(!tu_window_since(mark), "the bind leaves the TU windows");
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset after the bind");

	/* m7: Implicit render pass close on BIND_SESSION records fault log BEFORE fault µop */
	{
		uint32_t pt_kern = 0x00100000u, pt_s1 = 0x00101000u, pt_s2 = 0x00102000u, pt_pool = 0x00110000u;
		uint32_t comp_pa = 0x00200000u, flog_pa = 0x00210000u, rp_va = 0x00300000u, col_va = 0x00310000u;
		uint32_t fl[6] = { flog_pa, 0u, 16u, 0u, comp_pa, 0u };
		uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
		GhciRenderPassDesc rp;

		host_reset();
		host_walker_enable(1);
		fw_heap_init();
		fw_prot_init();
		fw_mmu_init();
		fw_pmem_boot_init();
		v003_raw_mmu_enable(pt_kern, 4096u);
		v003_raw_session_open(1u, 0u, pt_s1, 4096u);
		v003_raw_session_open(2u, 0u, pt_s2, 4096u);
		v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				rp_va, rp_va, 0x20000ull, pt_pool, 0x10000u, comp_pa);
		host_raw(0u, v003_hdr(GHCI_CMD_FAULT_LOG_SETUP, 7u, 1u), fl, 6u);
		host_check(host_fault_count == 0u && host_fault_log_en == 1u, "m7: FAULT_LOG_SETUP OK");
		v003_raw_bind_session(1u);
		memset(&rp, 0, sizeof(rp));
		rp.colors[0].image_va = col_va; rp.colors[0].row_pitch_bytes = 64u;
		rp.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		rp.width = 4u; rp.height = 4u; rp.layers = 1u; rp.samples = 1u;
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));
		host_raw(1u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_check(host_fault_count == 0u, "m7: sid=1 BEGIN_RENDER_PASS OK");
		v003_raw_bind_session(2u);
		host_check(host_fault_count == 1u && host_last_fault_syndrome == 0x0002u && host_fault_log_irqs >= 1u,
			   "m7: implicit RP close writes fault log & raises fault");
	}

	(void)test_case("ghci.bind_epoch", before);
}

/*
 * 4. Structured GHCI graphics pipeline, draws, secondary CB, and B1 MSAA D32S8 single-aspect clear.
 */
static void
test_ghci_draw_render(void)
{
	uint32_t pso_va = 0x00240000u;
	uint32_t rp_va = 0x00250000u;
	uint32_t col_va = 0x00260000u;
	uint32_t ds_va = 0x00270000u;
	uint32_t sec_va = 0x00280000u;
	uint32_t vb[5], ib[3], draw[5], vp[7], sc[4], lc[4], dt[3], sec[3], bpa[9];
	uint32_t mark;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, pso_va);
	host_check(host_fault_count == 0u, "draw: BIND_PIPELINE gfx PSO OK");

	/* Bind vertex buffer: sizes around 2 GiB and up to 2^32-1 reach ATTR_LIMIT whole */
	{
		static const uint32_t vb_bounds[3] = { 0x7FFFFFFFu, 0x80000000u, 0xFFFFFFFFu };
		GhciPipelineState pso_vb;
		uint32_t pso_vb_va = 0x00280400u;
		uint32_t bi, ba[2];
		memset(&pso_vb, 0, sizeof(pso_vb));
		pso_vb.vs_code_va = 0x00210000ull;
		pso_vb.fs_code_va = 0x00211000ull;
		pso_vb.flags = 3u;
		pso_vb.raster_state = (16u << 6);
		pso_vb.blend_state = (0xFu << 27);
		pso_vb.shader_resource_limits = (8u << 0) | (8u << 8);
		/* attr 0: binding=0, offset=0, format=0x20 (R8G8B8A8_UNORM) */
		pso_vb.attributes[0] = 0x20u;
		memcpy(&host_mem[pso_vb_va], &pso_vb, sizeof(pso_vb));
		ba[0] = pso_vb_va; ba[1] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u, "draw: BIND_PIPELINE attr0 PSO OK");
		for (bi = 0u; bi < 3u; bi++) {
			vb[0] = (1u << 16) | 0u; vb[1] = 0x00290000u; vb[2] = 0u;
			vb[3] = vb_bounds[bi]; vb[4] = 16u;
			host_fault_clear();
			host_raw(0u, v003_hdr(GHCI_CMD_BIND_VERTEX_BUFFERS, 6u, 0u), vb, 5u);
			host_check(host_fault_count == 0u, "draw: BIND_VERTEX_BUFFERS boundary OK");
			host_check(host_state[GHCI_S_ATTR_LIMIT] == vb_bounds[bi],
				"draw: ATTR_LIMIT is the buffer's 32-bit byte count");
			host_check((host_state[GHCI_S_ATTR + 1u] & (1u << 21)) != 0u,
				"draw: ATTR_DESC[0] turns the range check on");
		}
		v003_bind_valid_gfx_pso(0u, pso_va);
	}

	/* Bind vertex buffer, index buffer, viewport, scissor, load_const, descriptor table */
	vb[0] = (1u << 16) | 0u; vb[1] = 0x00290000u; vb[2] = 0u; vb[3] = 16u; vb[4] = 256u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_VERTEX_BUFFERS, 6u, 0u), vb, 5u);
	host_check(host_fault_count == 0u, "draw: BIND_VERTEX_BUFFERS OK");

	ib[0] = 0x00291000u; ib[1] = 0u; ib[2] = 1u; /* UINT32 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0u), ib, 3u);
	host_check(host_fault_count == 0u, "draw: BIND_INDEX_BUFFER OK");

	vp[0] = 0u; vp[1] = 0u; vp[2] = 0x42800000u; vp[3] = 0x42800000u; vp[4] = 0u; vp[5] = 0x3F800000u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, 0u), vp, 6u);
	host_check(host_fault_count == 0u, "draw: SET_VIEWPORT OK");

	sc[0] = 0u; sc[1] = 0u; sc[2] = 64u; sc[3] = 64u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_SCISSOR, 5u, 0u), sc, 4u);
	host_check(host_fault_count == 0u, "draw: SET_SCISSOR OK");

	lc[0] = 0u; lc[1] = 2u; lc[2] = 0x12345678u; lc[3] = 0x9ABCDEF0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_LOAD_CONST, 5u, 0u), lc, 4u);
	host_check(host_fault_count == 0u, "draw: primary LOAD_CONST validated OK");

	dt[0] = 0x00292000u; dt[1] = 0u; dt[2] = (16u << 16) | 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_DESCRIPTOR_TABLE, 4u, 0u), dt, 3u);
	host_check(host_fault_count == 0u, "draw: BIND_DESCRIPTOR_TABLE OK");

	/* Render pass with DRAW, DRAW_INDEXED, and CMD_EXECUTE_COMMANDS secondary CB */
	{
		GhciRenderPassDesc rp;
		memset(&rp, 0, sizeof(rp));
		rp.colors[0].image_va = col_va; rp.colors[0].row_pitch_bytes = 256u;
		rp.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		rp.width = 64u; rp.height = 64u; rp.layers = 1u; rp.samples = 1u;
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));
		bpa[0] = rp_va; bpa[1] = 0u; bpa[2] = 0u; bpa[3] = (64u << 16) | 64u;
		bpa[4] = bpa[5] = bpa[6] = bpa[7] = bpa[8] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_check(host_fault_count == 0u, "draw: BEGIN_RENDER_PASS OK");

		mark = host_uop_count;
		draw[0] = 3u; draw[1] = 1u; draw[2] = 0u; draw[3] = 0u;
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), draw, 4u);
		host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DRAW, mark) < host_uop_count,
			   "draw: CMD_DRAW emits DRAW uop");

		mark = host_uop_count;
		draw[0] = 6u; draw[1] = 1u; draw[2] = 0u; draw[3] = 0u; draw[4] = 0u;
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDEXED, 6u, 0u), draw, 5u);
		host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DRAW, mark) < host_uop_count,
			   "draw: CMD_DRAW_INDEXED emits DRAW uop");

		/* Secondary CB containing CMD_LOAD_CONST (5 dwords) + CMD_DRAW (5 dwords) */
		host_poke(sec_va + 0u, v003_hdr(GHCI_CMD_LOAD_CONST, 5u, 0u));
		host_poke(sec_va + 4u, 0u);
		host_poke(sec_va + 8u, 2u);
		host_poke(sec_va + 12u, 0x12345678u);
		host_poke(sec_va + 16u, 0x9ABCDEF0u);
		host_poke(sec_va + 20u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u));
		host_poke(sec_va + 24u, 3u);
		host_poke(sec_va + 28u, 2u);
		host_poke(sec_va + 32u, 0u);
		host_poke(sec_va + 36u, 0u);
		sec[0] = sec_va; sec[1] = 0u; sec[2] = 10u;
		mark = host_uop_count;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_EXECUTE_COMMANDS, 4u, 0u), sec, 3u);
		host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DRAW, mark) < host_uop_count &&
			   host_lc_bank[0] == 0x12345678u && host_lc_bank[1] == 0x9ABCDEF0u,
			   "draw: CMD_EXECUTE_COMMANDS executes secondary LOAD_CONST + DRAW");

		host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
		host_check(host_fault_count == 0u, "draw: END_RENDER_PASS OK");
	}

	/* B1: MSAA 4x D32_SFLOAT_S8_UINT depth-only clear preserves stencil across all 4 samples,
	 *     and stencil-only clear preserves depth across all 4 samples! */
	{
		GhciRenderPassDesc rp;
		uint32_t px, s, ok;
		memset(&rp, 0, sizeof(rp));
		rp.depth_stencil.depth_stencil_va = ds_va;
		rp.depth_stencil.row_pitch_bytes = 256u; /* 4px * 4 samples * 8B = 128B, rounded to 256B */
		rp.depth_stencil.format = GHCI_FMT_D32_SFLOAT_S8_UINT;
		rp.depth_stencil.ops = 1u; /* DepthLoad=CLEAR(1), StencilLoad=LOAD(0) */
		rp.width = 4u; rp.height = 2u; rp.layers = 1u; rp.samples = 4u;
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));

		/* Seed all 4 pixels x 4 samples with distinct depth & stencil */
		for (px = 0u; px < 4u; px++) {
			for (s = 0u; s < 4u; s++) {
				uint32_t off = (px * 4u + s) * 8u;
				host_poke(ds_va + off + 0u, 0x3F000000u + off);
				host_poke(ds_va + off + 4u, 0xA0u + px * 4u + s);
			}
		}
		bpa[0] = rp_va; bpa[1] = 0u; bpa[2] = 0u; bpa[3] = (2u << 16) | 4u;
		bpa[4] = 0u; bpa[5] = 0x3F800000u; bpa[6] = 0x99u; bpa[7] = 0u; bpa[8] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		ok = (host_fault_count == 0u);
		for (px = 0u; px < 4u; px++) {
			for (s = 0u; s < 4u; s++) {
				uint32_t off = (px * 4u + s) * 8u;
				if (host_peek(ds_va + off + 0u) != 0x3F800000u)
					ok = 0u;
				if (host_peek(ds_va + off + 4u) != (0xA0u + px * 4u + s))
					ok = 0u;
			}
		}
		host_check(ok != 0u, "B1: MSAA 4x D32S8 depth-only clear clears all 4 depths & preserves all 4 stencils");
		host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);

		/* Now stencil-only clear: preserves all 4 depths, clears all 4 stencils to 0x5A */
		rp.depth_stencil.ops = (1u << 4); /* DepthLoad=LOAD(0), StencilLoad=CLEAR(1) */
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));
		bpa[6] = 0x5Au;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		ok = (host_fault_count == 0u);
		for (px = 0u; px < 4u; px++) {
			for (s = 0u; s < 4u; s++) {
				uint32_t off = (px * 4u + s) * 8u;
				if (host_peek(ds_va + off + 0u) != 0x3F800000u)
					ok = 0u;
				if ((host_peek(ds_va + off + 4u) & 0xFFu) != 0x5Au)
					ok = 0u;
			}
		}
		host_check(ok != 0u, "B1: MSAA 4x D32S8 stencil-only clear clears all 4 stencils & preserves all 4 depths");
		host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	}

	/* A clear of an aspect that the format does not have leaves the other one. */
	{
		static const uint8_t formats[3] = { GHCI_FMT_D16_UNORM, GHCI_FMT_X8D24_UNORM_P32, GHCI_FMT_D32_SFLOAT };
		GhciRenderPassDesc rp;
		uint32_t f, px, pass, ok;

		for (f = 0u; f < 3u; f++) {
			for (pass = 0u; pass < 2u; pass++) {
				memset(&rp, 0, sizeof(rp));
				rp.depth_stencil.depth_stencil_va = ds_va;
				rp.depth_stencil.row_pitch_bytes = 64u;
				rp.depth_stencil.format = formats[f];
				rp.depth_stencil.ops = pass != 0u ? (1u << 4) : 0u;
				rp.width = 4u; rp.height = 2u; rp.layers = 1u; rp.samples = 1u;
				memcpy(&host_mem[rp_va], &rp, sizeof(rp));
				for (px = 0u; px < 4u; px++)
					host_poke(ds_va + px * 4u, 0x00123456u + px);
				bpa[0] = rp_va; bpa[1] = 0u; bpa[2] = 0u; bpa[3] = (2u << 16) | 4u;
				bpa[4] = 0u; bpa[5] = 0x3F800000u; bpa[6] = 0x5Au; bpa[7] = pass != 0u ? 0u : (1u << 9); bpa[8] = 0u;
				host_fault_clear();
				host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
				ok = (host_fault_count == 0u);
				for (px = 0u; px < 4u; px++) {
					if (host_peek(ds_va + px * 4u) != 0x00123456u + px)
						ok = 0u;
				}
				host_check(ok != 0u, "stencil clear of a depth-only format keeps the depth");
				host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
			}
		}
	}

	(void)test_case("ghci.draw_render", before);
}

/*
 * 5. Narrow 4B/8B non-RMW writes (M2), WRITE_TIMESTAMP invalid PA (m8b),
 *    and WRITE_MEM stage=TOP non-wait (m9).
 */
static void
test_ghci_narrow_writes(void)
{
	uint32_t line_base = 0x00300000u;
	uint32_t ts[3], wm[4], qa[3];
	uint32_t mark;
	int before = host_failures;

	v003_start_flat_simple();
	host_set_mem_layout(0u, 0u, 0x01000000u);

	/* Seed cache line with sentinel neighbor values */
	host_poke(line_base + 0u, 0xAAAAAAAAu);
	host_poke(line_base + 4u, 0xBBBBBBBBu);
	host_poke(line_base + 8u, 0u);
	host_poke(line_base + 12u, 0u);
	host_poke(line_base + 16u, 0xCCCCCCCCu);

	/* M2: WRITE_TIMESTAMP (PA mode, flags=1) uses OP_RESULT -> 0 line DMA writes, neighbor preserved */
	host_dma_counts_clear();
	ts[0] = line_base + 8u; ts[1] = 0u; ts[2] = 0u; /* stage=TOP */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_WRITE_TIMESTAMP, 4u, 1u), ts, 3u);
	host_check(host_fault_count == 0u && host_dma_write_cnt == 0u,
		   "M2: WRITE_TIMESTAMP PA performs 0 DMA writes (no 64B RMW)");
	host_check(host_peek(line_base + 0u) == 0xAAAAAAAAu && host_peek(line_base + 4u) == 0xBBBBBBBBu &&
		   host_peek(line_base + 8u) != 0u && host_peek(line_base + 16u) == 0xCCCCCCCCu,
		   "M2: WRITE_TIMESTAMP PA writes 8B & preserves neighbors");

	/* M2 + m9: WRITE_MEM (32-bit, stage=TOP) uses 1x1 BLT_FILL, 0 DMA writes, no WAIT_IDLE */
	host_dma_counts_clear();
	mark = host_uop_count;
	wm[0] = line_base + 4u; wm[1] = 0u; wm[2] = 0x11223344u; wm[3] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, GHCI_WRITE_MEM_STAGE_TOP), wm, 4u);
	host_check(host_fault_count == 0u && host_dma_write_cnt == 0u,
		   "M2: WRITE_MEM 32b performs 0 DMA writes (1x1 BLT_FILL)");
	host_check(host_peek(line_base + 0u) == 0xAAAAAAAAu && host_peek(line_base + 4u) == 0x11223344u,
		   "M2: WRITE_MEM 32b updates target & preserves neighbor");
	host_check(host_uop_find(GHCI_OP_WAIT_IDLE, mark) == host_uop_count,
		   "m9: WRITE_MEM stage=TOP skips WAIT_IDLE");

	/* m9: WRITE_MEM (64-bit, stage=BOTTOM) DOES emit WAIT_IDLE and performs 0 DMA writes */
	host_dma_counts_clear();
	mark = host_uop_count;
	wm[0] = line_base + 24u; wm[1] = 0u; wm[2] = 0xDEADBEEFu; wm[3] = 0xCAFEBABEu;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64), wm, 4u);
	host_check(host_fault_count == 0u && host_dma_write_cnt == 0u &&
		   host_peek(line_base + 24u) == 0xDEADBEEFu && host_peek(line_base + 28u) == 0xCAFEBABEu,
		   "M2: WRITE_MEM 64b BOTTOM writes 8B with 0 DMA writes");
	host_check(host_uop_find(GHCI_OP_WAIT_IDLE, mark) < host_uop_count,
		   "m9: WRITE_MEM stage=BOTTOM emits WAIT_IDLE");

	/* M2: END_QUERY with avail bit (bit 25 of idx_flags) writes availability word without DMA RMW */
	{
		uint32_t qpool = 0x00301000u;
		host_poke(qpool + 16u, 0x55AA55AAu);
		qa[0] = qpool; qa[1] = 0u; qa[2] = (1u << 25);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
		host_dma_counts_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u && host_dma_write_cnt == 0u &&
			   host_peek(qpool + 8u) == 1u && host_peek(qpool + 16u) == 0x55AA55AAu,
			   "M2: END_QUERY availability word written with 0 DMA writes");
	}

	/* m8b: WRITE_TIMESTAMP invalid PA returns INVALID_OP (1), not AXI_ERROR (5) */
	ts[0] = 0x01800000u; ts[1] = 0u; ts[2] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_WRITE_TIMESTAMP, 4u, 1u), ts, 3u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "m8b: WRITE_TIMESTAMP invalid PA -> INVALID_OP (1)");
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_WRITE_TIMESTAMP, 4u, 0u), ts, 3u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "m8b: WRITE_TIMESTAMP VA invalid PA -> INVALID_OP (1)");

	(void)test_case("ghci.narrow_writes", before);
}

/*
 * 6. Structured GHCI transfers, Major 2 sRGB blit, B2 HDR linear blit, B4 HW resolve, Minor 1 wide MSAA fill.
 */
static void
test_ghci_transfer_blit_resolve(void)
{
	uint32_t src_va = 0x00310000u;
	uint32_t dst_va = 0x00320000u;
	uint32_t fb[4], bl[11], rs[10];
	int before = host_failures;

	v003_start_flat_simple();

	/* CMD_FILL_BUFFER */
	fb[0] = dst_va; fb[1] = 0u; fb[2] = 16u; fb[3] = 0x13579BDFu;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_FILL_BUFFER, 5u, 0u), fb, 4u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == 0x13579BDFu && host_peek(dst_va + 12u) == 0x13579BDFu,
		   "transfer: CMD_FILL_BUFFER fills 16 bytes");

	/* Major 2: CMD_BLIT linear filter on uniform R8G8B8A8_SRGB code 180 preserves 180 (0 error!) */
	{
		uint32_t c180 = 0xFF000000u | (180u << 16) | (180u << 8) | 180u;
		uint32_t i;
		for (i = 0u; i < 4u; i++)
			host_poke(src_va + i * 4u, c180);
		host_poke(dst_va, 0u);
		bl[0] = src_va; bl[1] = 0u; bl[2] = dst_va; bl[3] = 0u;
		bl[4] = 8u; bl[5] = 4u;
		bl[6] = 0u; bl[7] = (2u << 16) | 2u;
		bl[8] = 0u; bl[9] = (1u << 16) | 1u;
		bl[10] = GHCI_FMT_R8G8B8A8_SRGB | (GHCI_FMT_R8G8B8A8_SRGB << 8) | (1u << 16);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BLIT, 12u, 0u), bl, 11u);
		host_check(host_fault_count == 0u && host_peek(dst_va) == c180,
			   "Major 2: CMD_BLIT linear R8G8B8A8_SRGB preserves uniform code 180");
	}

	/* B2: CMD_BLIT linear filter on HDR R32G32B32A32_SFLOAT (0.0 vs 500.0) has no 32-bit overflow */
	{
		/* 2x1 -> 2x1 linear blit: x0=0.0, x1=500.0 (0x43FA0000) */
		uint32_t p0[4] = { 0u, 0u, 0u, 0x3F800000u };
		uint32_t p1[4] = { 0x43FA0000u, 0x43FA0000u, 0x43FA0000u, 0x3F800000u };
		float r0;
		uint32_t r0_bits;
		memcpy(&host_mem[src_va], p0, 16u);
		memcpy(&host_mem[src_va + 16u], p1, 16u);
		memset(&host_mem[dst_va], 0, 32u);
		bl[0] = src_va; bl[1] = 0u; bl[2] = dst_va; bl[3] = 0u;
		bl[4] = 32u; bl[5] = 16u;
		bl[6] = 0u; bl[7] = (1u << 16) | 2u;
		bl[8] = 0u; bl[9] = (1u << 16) | 1u;
		bl[10] = GHCI_FMT_R32G32B32A32_SFLOAT | (GHCI_FMT_R32G32B32A32_SFLOAT << 8) | (1u << 16);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BLIT, 12u, 0u), bl, 11u);
		r0_bits = host_peek(dst_va);
		memcpy(&r0, &r0_bits, 4u);
		host_check(host_fault_count == 0u && r0 > 240.0f && r0 < 260.0f,
			   "B2: CMD_BLIT linear HDR 0..500 averages ~250 without int32 overflow");
	}

	/* B4: CMD_RESOLVE_IMAGE on R5G6B5_UNORM uses hardware BLT_RESOLVE */
	{
		uint32_t kicks_before = host_color_resolve_kicks;
		host_poke(src_va + 0u, 0xF800F800u);
		host_poke(src_va + 4u, 0xF800F800u);
		host_poke(dst_va, 0u);
		rs[0] = src_va; rs[1] = 0u; rs[2] = dst_va; rs[3] = 0u;
		rs[4] = 64u; rs[5] = 64u;
		rs[6] = 0u; rs[7] = 0u; rs[8] = (1u << 16) | 1u;
		rs[9] = GHCI_FMT_R5G6B5_UNORM_P16 | (2u << 10); /* AVERAGE(0), 4x(2) */
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_RESOLVE_IMAGE, 11u, 0u), rs, 10u);
		host_check(host_fault_count == 0u && host_color_resolve_kicks > kicks_before,
			   "B4: CMD_RESOLVE_IMAGE R5G6B5 uses hardware BLT_RESOLVE");
	}

	/* Minor 1: fw_blt_fill_rect with x*samples > 65535 advances BLT_DST_BASE instead of wrapping */
	{
		uint32_t rect[4] = { 16384u, 0u, 2u, 1u };
		uint32_t raw[4] = { 0xCAFE1234u, 0u, 0u, 0u };
		uint32_t expected_pa = 0x00400000u + 16384u * 4u * 4u;
		host_poke(expected_pa, 0u);
		host_poke(0x00400000u, 0x77777777u);
		fw_emit_begin_hw(0u);
		fw_blt_fill_rect(0x00400000ull, 0x80000u, 4u, 4u, rect, raw, 0u);
		(void)fw_emit_end();
		host_check(host_peek(expected_pa) == 0xCAFE1234u && host_peek(0x00400000u) == 0x77777777u,
			   "Minor 1: fw_blt_fill_rect advances dst_base when x*samples > 65535");
	}

	(void)test_case("ghci.transfer_blit_resolve", before);
}

/*
 * 7. Unit tests for format.c and float.c (Major 2 sRGB exact curve & 0/256 round-trip,
 *    Minor 2 pack_depth zeroing, Minor 4 resolve_average widths, Minor 5/6 float).
 */
static void
test_ghci_format_float(void)
{
	uint32_t c;
	uint32_t changed = 0u;
	double max_err = 0.0;
	int before = host_failures;

	/* Major 2: verify all 256 sRGB8 codes against IEC 61966-2-1 EOTF & unpack->pack round-trip */
	for (c = 0u; c < 256u; c++) {
		uint32_t in_raw[4] = { 0xFF000000u | (c << 16) | (c << 8) | c, 0u, 0u, 0u };
		uint32_t col[4] = { 0u, 0u, 0u, 0u };
		uint32_t out_raw[4] = { 0u, 0u, 0u, 0u };
		float got;
		double s = (double)c / 255.0;
		double expected = (s <= 0.04045) ? (s / 12.92) : pow((s + 0.055) / 1.055, 2.4);
		double err;
		(void)fw_format_unpack_color(FW_VK_FORMAT_R8G8B8A8_SRGB, in_raw, col);
		memcpy(&got, &col[0], 4u);
		err = fabs((double)got - expected);
		if (err > max_err)
			max_err = err;
		(void)fw_format_pack_color(FW_VK_FORMAT_R8G8B8A8_SRGB, col, out_raw);
		if ((out_raw[0] & 0xFFu) != c)
			changed++;
	}
	host_check(changed == 0u && max_err < 1e-6, "Major 2: sRGB8 unpack->pack 0/256 diff & <1e-6 linear error");

	/* Minor 2: fw_format_pack_depth zeroes raw[1..3] */
	{
		uint32_t raw[4] = { 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu, 0xDEADBEEFu };
		uint32_t keep = 0u;
		host_check(fw_format_pack_depth(FW_VK_FORMAT_D24_UNORM_S8_UINT, 0x3F800000u, 0xABu,
						FW_ASPECT_DEPTH | FW_ASPECT_STENCIL, raw, &keep) == 0 &&
			   raw[1] == 0u && raw[2] == 0u && raw[3] == 0u,
			   "Minor 2: fw_format_pack_depth clears raw[1..3]");
	}

	/* Minor 4: fw_resolve_average validates component widths */
	host_check(fw_resolve_average(FW_VK_FORMAT_R8G8B8A8_UNORM) == 0u, "Minor 4: RGBA8_UNORM avg=0");
	host_check(fw_resolve_average(FW_VK_FORMAT_R8G8B8A8_SRGB) == 3u, "Minor 4: RGBA8_SRGB avg=3");
	host_check(fw_resolve_average(FW_VK_FORMAT_R5G6B5_UNORM_PACK16) == 1u, "Minor 4: R5G6B5 avg=1");
	host_check(fw_resolve_average(77u) == 2u, "Minor 4: R16G16_UNORM (77) falls back to sample 0 (2)");

	/* Minor 6: fw_f32_fixed clamps 0 and denormal into [min, max] */
	host_check(fw_f32_fixed(0u, 16u, 100, 200) == 100, "Minor 6: fw_f32_fixed(0, [100,200]) == 100");
	host_check(fw_f32_fixed(0x00000001u, 16u, -200, -100) == -100, "Minor 6: fw_f32_fixed(denorm, [-200,-100]) == -100");

	/* Minor 5/15: fw_f32_from_int and fw_f32_add spot checks */
	host_check(fw_f32_from_int(-2147483647 - 1) == 0xCF000000u, "float: fw_f32_from_int(INT32_MIN)");
	host_check(fw_f32_add(0x3F800000u, 0x40000000u) == 0x40400000u, "float: fw_f32_add(1.0 + 2.0 == 3.0)");

	(void)test_case("ghci.format_float", before);
}

/* ---------------- GHCI 1.1 / v003 Helpers & Test Suites ---------------- */

static uint32_t
v003_hdr(uint32_t op, uint32_t total_dwords, uint32_t flags)
{
	return (op & 0xFFu) | ((total_dwords & 0xFFu) << 8) | ((flags & 0xFFFFu) << 16);
}

static void
v003_raw_vm_map(
	uint32_t sid, uint32_t flags, uint64_t gpu_va, uint64_t phys,
	uint64_t size, uint64_t pt_pa, uint32_t pt_bytes, uint64_t comp_pa)
{
	uint32_t a[15];
	a[0] = sid;
	a[1] = flags;
	a[2] = 0u;
	a[3] = (uint32_t)gpu_va;
	a[4] = (uint32_t)(gpu_va >> 32);
	a[5] = (uint32_t)phys;
	a[6] = (uint32_t)(phys >> 32);
	a[7] = (uint32_t)size;
	a[8] = (uint32_t)(size >> 32);
	a[9] = (uint32_t)pt_pa;
	a[10] = (uint32_t)(pt_pa >> 32);
	a[11] = pt_bytes;
	a[12] = 0u;
	a[13] = (uint32_t)comp_pa;
	a[14] = (uint32_t)(comp_pa >> 32);
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_VM_MAP, 16u, 0u), a, 15u);
}

static void
v003_raw_vm_unmap(
	uint32_t sid, uint32_t flags, uint64_t gpu_va, uint64_t size,
	uint64_t comp_pa, uint32_t comp_bytes)
{
	uint32_t a[11];
	a[0] = sid;
	a[1] = flags;
	a[2] = 0u;
	a[3] = (uint32_t)gpu_va;
	a[4] = (uint32_t)(gpu_va >> 32);
	a[5] = (uint32_t)size;
	a[6] = (uint32_t)(size >> 32);
	a[7] = (uint32_t)comp_pa;
	a[8] = (uint32_t)(comp_pa >> 32);
	a[9] = comp_bytes;
	a[10] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_VM_UNMAP, 12u, 0u), a, 11u);
}

static void
v003_raw_session_open(uint32_t sid, uint32_t flags, uint64_t pt_pa, uint32_t pt_bytes)
{
	uint32_t a[5];
	a[0] = sid;
	a[1] = flags;
	a[2] = (uint32_t)pt_pa;
	a[3] = (uint32_t)(pt_pa >> 32);
	a[4] = pt_bytes;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SESSION_OPEN, 6u, 0u), a, 5u);
}

static void
v003_raw_session_close(uint32_t sid)
{
	uint32_t a[1];
	a[0] = sid;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SESSION_CLOSE, 2u, 0u), a, 1u);
}

static void
v003_raw_bind_session(uint32_t sid)
{
	uint32_t a[1];
	a[0] = sid;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_SESSION, 2u, 0u), a, 1u);
}

static void
v003_raw_mmu_enable(uint64_t pt_pa, uint32_t pt_bytes)
{
	uint32_t a[5];
	a[0] = 0u;
	a[1] = (uint32_t)pt_pa;
	a[2] = (uint32_t)(pt_pa >> 32);
	a[3] = pt_bytes;
	a[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_MMU_ENABLE, 6u, 0u), a, 5u);
}

static void
v003_start_flat_vram(void)
{
	host_reset();
	host_walker_enable(0);
	host_set_boot_va_pa(32u, 40u);
	host_set_mem_layout(0x01000000u, 0x00800000u, 0x00800000u);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();
	fw_uop_reset();
	fw_ghci_bind_epoch_forget();
}

static void
v003_start_flat_simple(void)
{
	host_reset();
	host_walker_enable(0);
	host_set_boot_va_pa(32u, 40u);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();
	fw_uop_reset();
	fw_ghci_bind_epoch_forget();
	v003_raw_bind_session(0u);
}

static void
v003_make_gfx_pso(uint32_t pso_addr)
{
	GhciPipelineState pso;
	memset(&pso, 0, sizeof(pso));
	pso.vs_code_va = 0x00210000ull;
	pso.fs_code_va = 0x00211000ull;
	pso.flags = 3u; /* TRIANGLE */
	pso.raster_state = (16u << 6); /* line_width = 1.0 */
	pso.blend_state = (0xFu << 27);
	pso.shader_resource_limits = (8u << 0) | (8u << 8);
	memcpy(&host_mem[pso_addr], &pso, sizeof(pso));
}

static void
v003_bind_valid_gfx_pso(uint32_t tag, uint32_t pso_addr)
{
	uint32_t a[2];
	v003_make_gfx_pso(pso_addr);
	a[0] = pso_addr;
	a[1] = 0u;
	host_fault_clear();
	host_raw(tag, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), a, 2u);
}

/*
 * 1. Flat-physical + Local-VRAM mode & CAP_PROT HOST_LIMIT bounds
 */
static void
test_v003_flat_vram(void)
{
	uint32_t comp_pa = 0x00200000u;
	uint32_t unmap_comp = 0x00200100u;
	uint32_t nc_before;
	uint32_t cpy[7];
	int before = host_failures;

	v003_start_flat_vram();
	host_check(host_prot_zero_done == 1u, "flat-vram boot signals prot_zero_done");

	/* Valid 0xFFFF VM_MAP in host range [0, HOST_LIMIT) */
	nc_before = host_dma_nocache_cnt;
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00300000ull, 0x00300000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "flat-vram VM_MAP host OK");
	host_check(host_dma_nocache_cnt > nc_before, "flat-vram VM_MAP comp_pa uses NOCACHE");

	/* Valid 0xFFFF VM_MAP in local VRAM [0x01000000, 0x01800000) */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x01000000ull, 0x01000000ull, 0x10000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "flat-vram VM_MAP VRAM OK");

	/* Rejects gpu_va != phys_addr */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00300000ull, 0x00301000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP va!=pa INVALID_OP");

	/* Rejects non-0xFFFF session_id */
	v003_raw_vm_map(0u, GHCI_VM_FLAG_READ,
			0x00300000ull, 0x00300000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP sid!=0xFFFF INVALID_OP");

	/* Rejects gap between HOST_LIMIT (0x800000) and VRAM (0x1000000) */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00900000ull, 0x00900000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP gap INVALID_OP");

	/* Rejects host->VRAM spanning range */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x007FF000ull, 0x007FF000ull, 0x2000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP cross-limit INVALID_OP");

	/* Rejects 64-bit wrap & >2^max(VA,32) & size==0 */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0xFFFFF000ull, 0xFFFFF000ull, 0x2000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP >2^32 INVALID_OP");
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00300000ull, 0x00300000ull, 0ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP size==0 INVALID_OP");

	/* Rejects PROTECTED flag[5] when CAP_MMU==0 */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x01000000ull, 0x01000000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "flat-vram VM_MAP PROTECTED KICK_ABSENT");

	/* Valid and invalid VM_UNMAP in flat-vram mode */
	v003_raw_vm_unmap(GHCI_SESSION_ALL, 0u, 0x01000000ull, 0x10000ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u && host_peek(unmap_comp + 4u) == 0u,
		   "flat-vram VM_UNMAP VRAM OK");
	v003_raw_vm_unmap(GHCI_SESSION_ALL, 0u, 0x00900000ull, 0x1000ull, unmap_comp, 64u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_UNMAP gap INVALID_OP");

	/* BIND_SESSION 0 OK, non-zero INVALID_OP; SESSION_OPEN KICK_ABSENT */
	v003_raw_bind_session(0u);
	host_check(host_fault_count == 0u, "flat-vram BIND_SESSION(0) OK");
	v003_raw_bind_session(1u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram BIND_SESSION(1) INVALID_OP");
	v003_raw_session_open(1u, 0u, 0ull, 0u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "flat-vram SESSION_OPEN KICK_ABSENT");

	/* CMD_COPY_BUFFER host <-> local VRAM */
	host_poke(0x00300000u, 0x11223344u);
	host_poke(0x00300004u, 0x55667788u);
	cpy[0] = 0x00300000u; cpy[1] = 0u;
	cpy[2] = 0x01000000u; cpy[3] = 0u;
	cpy[4] = 8u; cpy[5] = 0u; cpy[6] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER, 8u, 0u), cpy, 7u);
	host_check(host_fault_count == 0u && host_peek(0x01000000u) == 0x11223344u &&
		   host_peek(0x01000004u) == 0x55667788u, "flat-vram COPY_BUFFER host->VRAM");

	/* CAP_PROT with HOST_LIMIT rejects PA >= HOST_LIMIT and uses NOCACHE on PROT_TABLE */
	host_reset();
	host_prot_enable(4u, 64u);
	host_set_mem_layout(0u, 0u, 0x00800000u);
	host_prot_table(TABLE_BASE, 0u, 0x00800000u >> 12);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	v003_raw_session_open(1u, 0u, 0ull, 0u);
	host_check(host_fault_count == 0u, "PROT session open OK");
	nc_before = host_dma_nocache_cnt;
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00300000ull, 0x00300000ull, 0x2000ull, 0ull, 0u, 0x00210000ull);
	host_check(host_fault_count == 0u && host_peek(0x00210000u) == 0u && host_dma_nocache_cnt > nc_before,
		   "PROT VM_MAP in HOST_LIMIT OK + NOCACHE");
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00800000ull, 0x00800000ull, 0x1000ull, 0ull, 0u, 0x00210000ull);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PROT VM_MAP >= HOST_LIMIT INVALID_OP");

	(void)test_case("v003.flat_vram", before);
}

/*
 * 2. CAP_MMU + CAP_PROTECTED_MEMORY (PMEM bitmap, PTE.P, unidirectional rules, 4-step zeroing, post-CTRL.RESET zeroing)
 */
static void
test_v003_pmem_and_coherence(void)
{
	uint32_t vram_base = 0x01000000u;
	uint32_t vram_size = 0x00800000u; /* 8 MiB: bitmap = 4 KiB at 0x017FF000 */
	uint32_t comp_pa = 0x00200000u;
	uint32_t unmap_comp = 0x00200100u;
	uint32_t pt_kern = 0x01001000u;
	uint32_t pt_s1 = 0x01002000u;
	uint32_t pt_s2 = 0x01003000u;
	uint32_t pt_pool = 0x01010000u;
	uint32_t vram_prot_page = 0x01100000u;
	uint32_t vram_norm_page = 0x01101000u;
	uint32_t host_norm_page = 0x00300000u;
	uint32_t wmem[4];
	uint32_t l2_before, inv_before, prot_dma_before, nc_before;
	uint32_t i, all_zero;
	int before = host_failures;

	host_reset();
	host_walker_enable(1);
	host_set_boot_va_pa(32u, 40u);
	host_set_mem_layout(vram_base, vram_size, 0x00800000u);
	fw_heap_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();

	host_check(host_prot_zero_done == 1u, "PMEM POR sets prot_zero_done");
	host_check(host_pmem_tbase == (uint64_t)(vram_base + vram_size - 4096u), "PMEM POR bitmap at top of VRAM");
	host_check(host_pmem_invs >= 1u, "PMEM POR invalidates PLB");

	/* CMD_MMU_ENABLE rejects host PA and PMEM bitmap overlap, accepts VRAM PA */
	v003_raw_mmu_enable(0x00300000ull, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "MMU_ENABLE rejects host PA when VRAM exists");
	v003_raw_mmu_enable(host_pmem_tbase, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "MMU_ENABLE rejects PMEM bitmap PA");
	v003_raw_mmu_enable(pt_kern, 4096u);
	host_check(host_fault_count == 0u, "MMU_ENABLE in VRAM OK");

	/* CMD_SESSION_OPEN: normal sid=1, protected sid=2, reserved flags rejected */
	v003_raw_session_open(1u, 0u, pt_s1, 4096u);
	host_check(host_fault_count == 0u && host_mmu_slot_prot[fw_mmu_hw_slot(1u)] == 0u, "normal session open");
	v003_raw_session_open(2u, GHCI_SESSION_FLAG_PROTECTED, pt_s2, 4096u);
	host_check(host_fault_count == 0u && host_mmu_slot_prot[fw_mmu_hw_slot(2u)] == 1u, "protected session sets HW bit10");
	v003_raw_session_open(3u, 2u, 0x01004000ull, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "SESSION_OPEN reserved flags INVALID_OP");

	/* Map unprotected VRAM page into sid=1 */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00100000ull, vram_norm_page, 4096ull, pt_pool, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "sid=1 unprotected VRAM map OK");

	/* Reject PROTECTED flag on non-protected sid=1, host PA, bitmap PA, and already-unprotected VRAM PA */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00101000ull, vram_prot_page, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "VM_MAP PROTECTED on non-prot session INVALID_OP");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, host_norm_page, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "VM_MAP PROTECTED on host PA INVALID_OP");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, host_pmem_tbase, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "VM_MAP PROTECTED on bitmap PA INVALID_OP");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, vram_norm_page, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "VM_MAP PROTECTED on already-unprotected PA -> INVALID_OP");

	/* Valid PROTECTED map in sid=2 with COHERENT */
	inv_before = host_pmem_invs;
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_COHERENT | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, vram_prot_page, 4096ull, pt_pool + 0x8000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "sid=2 PROTECTED+COHERENT map OK");
	host_check(host_pmem_invs > inv_before, "PROTECTED map invalidates PLB");
	/* Bitmap bit for vram_prot_page is set */
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 1u, "PMEM bitmap bit set for protected page");
	}
	/* Reject mapping that protected PA as unprotected in sid=1 */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ,
			0x00102000ull, vram_prot_page, 4096ull, pt_pool + 0xC000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "VM_MAP unprotected on protected PA -> INVALID_OP");

	/* Map an unprotected host page RW into sid=2 to test unidirectional rule (read OK, write PERM_FAULT!) */
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00201000ull, host_norm_page, 4096ull, pt_pool + 0x10000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "sid=2 maps unprotected page");

	/* Bind sid=2: HAS_BLT=1 narrow BLT_FILL write to PROTECTED+COHERENT page avoids 64B DMA RMW */
	v003_raw_bind_session(2u);
	host_poke(vram_prot_page + 4u, 0xA5A5A5A5u);
	host_dma_counts_clear();
	wmem[0] = 0x00200000u; wmem[1] = 0u; wmem[2] = 0xDEADBEEFu; wmem[3] = 0u;
	host_fault_clear();
	host_raw(2u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, 0u), wmem, 4u);
	host_check(host_fault_count == 0u && host_peek(vram_prot_page) == 0xDEADBEEFu &&
		   host_peek(vram_prot_page + 4u) == 0xA5A5A5A5u && host_dma_write_cnt == 0u,
		   "M2: sid=2 WRITE_MEM (HAS_BLT=1) uses narrow BLT_FILL with 0 DMA RMW");

	/* Compute-only fallback (HAS_BLT=0) sets DMA_GO_PROT & DMA_GO_NOCACHE */
	host_set_units(0x7Du);
	prot_dma_before = host_dma_prot_cnt;
	nc_before = host_dma_nocache_cnt;
	wmem[0] = 0x00200008u; wmem[1] = 0u; wmem[2] = 0x11223344u; wmem[3] = 0u;
	host_fault_clear();
	host_raw(2u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, 0u), wmem, 4u);
	host_check(host_fault_count == 0u && host_peek(vram_prot_page + 8u) == 0x11223344u &&
		   host_dma_prot_cnt > prot_dma_before && host_dma_nocache_cnt > nc_before,
		   "protected+coherent VA fallback (HAS_BLT=0) sets DMA_GO_PROT & DMA_GO_NOCACHE");
	host_set_units(0x7Fu);

	/* 4-step unmap of protected page: L2 flush + zero page + clear bitmap + PLB/TLB inval */
	l2_before = host_l2_flushes;
	inv_before = host_pmem_invs;
	v003_raw_vm_unmap(2u, 0u, 0x00200000ull, 4096ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u, "protected VM_UNMAP OK");
	host_check(host_l2_flushes > l2_before && host_pmem_invs > inv_before, "unmap flushes L2 & invalidates PLB");
	all_zero = 1u;
	for (i = 0u; i < 4096u; i += 4u) {
		if (host_peek(vram_prot_page + i) != 0u)
			all_zero = 0u;
	}
	host_check(all_zero != 0u, "protected page zeroed to 0 on VM_UNMAP");
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 0u, "PMEM bitmap bit cleared on VM_UNMAP");
	}

	/* Re-map protected page, test unidirectional PERM_FAULT (faults sid=2), then close zeroes page */
	host_poke(vram_prot_page, 0xCAFEBABEu);
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_PROTECTED,
			0x00202000ull, vram_prot_page, 4096ull, pt_pool + 0x14000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "re-map protected page before fault+close");
	wmem[0] = 0x00201000u; wmem[1] = 0u; wmem[2] = 0xBAD0C0DEu; wmem[3] = 0u;
	host_fault_clear();
	host_raw(2u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, 0u), wmem, 4u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 10u && host_peek(host_norm_page) == 0u,
		   "protected session write to unprotected page -> PERM_FAULT");
	v003_raw_vm_unmap(2u, 0u, 0x00202000ull, 4096ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == GHCI_VM_UNMAP_INVALID_SESSION,
		   "faulted session VM_UNMAP returns INVALID_SESSION");
	v003_raw_session_close(2u);
	host_check(host_fault_count == 0u && host_peek(vram_prot_page) == 0u, "protected page zeroed on SESSION_CLOSE");

	/* Post-CTRL.RESET zeroing: map protected page in sid=3, write secret, simulate CTRL.RESET */
	v003_raw_session_open(3u, GHCI_SESSION_FLAG_PROTECTED, 0x01005000ull, 4096u);
	v003_raw_vm_map(3u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_PROTECTED,
			0x00300000ull, vram_prot_page, 4096ull, pt_pool + 0x18000u, 0x4000u, comp_pa);
	host_poke(vram_prot_page, 0x5EC2E701u);
	host_poke(vram_prot_page + 4092u, 0x5EC2E702u);

	/* m4: Failed DMA during post-reset scrub preserves bitmap bit & raises ASYNC_FAULT without zero_done */
	host_set_dma_fail_addr(vram_prot_page);
	host_soft_reset();
	host_check(host_prot_zero_done == 0u && host_async_faults >= 1u && host_last_async_fault_kind == 5u,
		   "m4: failed post-reset scrub suppresses zero_done & raises ASYNC_FAULT(5)");
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 1u, "m4: failed scrub preserves PMEM bitmap bit");
	}
	host_set_dma_fail_addr(~0ull);

	/* M5: Successful post-CTRL.RESET scrub reports FW_STATE_SCRUB and clears page + bitmap */
	host_soft_reset();
	host_check(host_fw_status_scrub_seen >= 2u, "M5: post-CTRL.RESET scrub emits FW_STATE_SCRUB heartbeats");
	host_check(host_prot_zero_done == 1u, "post-CTRL.RESET sets prot_zero_done");
	host_check(host_peek(vram_prot_page) == 0u && host_peek(vram_prot_page + 4092u) == 0u,
		   "post-CTRL.RESET zeroes retained protected VRAM page");
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 0u, "post-CTRL.RESET clears PMEM bitmap");
	}

	/* CAP_PROTECTED_MEMORY == 0 -> SESSION_OPEN flags[0] raises KICK_ABSENT */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	fw_mmu_init();
	fw_pmem_boot_init();
	v003_raw_mmu_enable(pt_kern, 4096u);
	v003_raw_session_open(4u, GHCI_SESSION_FLAG_PROTECTED, 0x01006000ull, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "SESSION_OPEN PROTECTED without cap -> KICK_ABSENT");

	(void)test_case("v003.pmem_coherence", before);
}

/*
 * 3. CMD_DISPATCH_BASE (0x2F), CMD_DISPATCH (0x30), CMD_BARRIER (0x31), CMD_BARRIER2 (0x38)
 */
static void
test_v003_dispatch_and_barrier2(void)
{
	uint32_t a[9];
	uint32_t mark, l2_before, idx;
	int before = host_failures;

	v003_start_flat_simple();

	/* Bind a valid compute PSO */
	{
		GhciPipelineState cpso;
		uint32_t ba[2] = { 0x00220000u, 0u };
		memset(&cpso, 0, sizeof(cpso));
		cpso.cs_code_va = 0x00221000ull;
		cpso.shader_resource_limits = (16u << 16);
		cpso.compute_local_size = (8u << 0) | (4u << 10) | (1u << 20);
		cpso.compute_lds_and_flags = 4096u; /* 4 KiB LDS -> S_ZERO_INIT_WG = 1 */
		memcpy(&host_mem[0x00220000u], &cpso, sizeof(cpso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u, "compute PSO bind OK");
		host_check(host_state[GHCI_S_ZERO_INIT_WG] == 1u, "compute PSO enables S_ZERO_INIT_WG");
	}

	/* CMD_DISPATCH_BASE valid */
	a[0] = 10u; a[1] = 20u; a[2] = 30u;
	a[3] = 4u;  a[4] = 5u;  a[5] = 6u;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 0u, "DISPATCH_BASE valid OK");
	host_check(host_state[GHCI_S_BASE_GROUP_X] == 10u &&
		   host_state[GHCI_S_BASE_GROUP_Y] == 20u &&
		   host_state[GHCI_S_BASE_GROUP_Z] == 30u, "DISPATCH_BASE sets S_BASE_GROUP_X/Y/Z");
	host_check(host_uop_find(GHCI_OP_DISPATCH, mark) < host_uop_count, "DISPATCH_BASE emits OP_DISPATCH");

	/* CMD_DISPATCH_BASE zero count -> no-op */
	a[0] = 100u; a[1] = 0u; a[2] = 0u; a[3] = 4u; a[4] = 0u; a[5] = 1u;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DISPATCH, mark) == host_uop_count,
		   "DISPATCH_BASE zero count is no-op");

	/* CMD_DISPATCH_BASE base+count > 65535 (even when another axis count == 0, or 32-bit wrap!) */
	a[0] = 65535u; a[1] = 0u; a[2] = 0u; a[3] = 1u; a[4] = 1u; a[5] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE 65535+1 INVALID_OP");
	a[0] = 70000u; a[1] = 0u; a[2] = 0u; a[3] = 0u; a[4] = 0u; a[5] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE base>65535 w/ zero count INVALID_OP");
	a[0] = 0xFFFF0000u; a[1] = 0u; a[2] = 0u; a[3] = 0x00020000u; a[4] = 1u; a[5] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE u32 wrap INVALID_OP");

	/* CMD_DISPATCH resets base_group to 0 and rejects > 65535 */
	a[0] = 2u; a[1] = 3u; a[2] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH, 4u, 0u), a, 3u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_BASE_GROUP_X] == 0u &&
		   host_state[GHCI_S_BASE_GROUP_Y] == 0u && host_state[GHCI_S_BASE_GROUP_Z] == 0u,
		   "DISPATCH resets S_BASE_GROUP to 0");
	a[0] = 65536u; a[1] = 1u; a[2] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH, 4u, 0u), a, 3u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH >65535 INVALID_OP");

	/* CMD_DISPATCH_INDIRECT > 65535 -> INVALID_OP (6 dwords) */
	host_poke(0x00230000u, 65536u);
	host_poke(0x00230004u, 1u);
	host_poke(0x00230008u, 1u);
	a[0] = 0x00230000u; a[1] = 0u; a[2] = 0u; a[3] = 0u; a[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_INDIRECT, 6u, 0u), a, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_INDIRECT >65535 INVALID_OP");

	/* CMD_BARRIER flags[7] INVAL_L2 */
	l2_before = host_l2_flushes;
	a[0] = GHCI_STAGE_CS; a[1] = GHCI_STAGE_FS; a[2] = GHCI_BARRIER_FLAG_INVAL_L2;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER, 4u, 0u), a, 3u);
	host_check(host_fault_count == 0u && host_l2_flushes > l2_before, "BARRIER flags[7] INVAL_L2 OK");

	/* CMD_BARRIER2 AUTO_CACHE_OPS: HOST write + MEMORY_READ|DESCRIPTOR_READ -> INVAL_L2 + L1D|TEX|DESC, never ICACHE */
	memset(a, 0, sizeof(a));
	a[0] = (uint32_t)GHCI_STAGE2_HOST;
	a[2] = (uint32_t)GHCI_STAGE2_ALL_COMMANDS;
	a[4] = (uint32_t)GHCI_ACCESS2_HOST_WRITE;
	a[6] = (uint32_t)(GHCI_ACCESS2_MEMORY_READ | GHCI_ACCESS2_DESCRIPTOR_READ);
	a[8] = GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS;
	l2_before = host_l2_flushes;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 0u && host_l2_flushes > l2_before, "BARRIER2 AUTO HOST_WRITE flushes/invals L2");
	idx = host_uop_find(GHCI_OP_INVALIDATE, mark);
	host_check(idx < host_uop_count && (((host_uops[idx] >> 8) & 0x1Fu) == 0x13u),
		   "BARRIER2 AUTO derives L1D|TEX|DESC (0x13) and NOT ICACHE (0x08)");

	/* CMD_BARRIER2 AUTO_CACHE_OPS: dst_access=SHADER_SAMPLED_READ -> INVAL_TEX only */
	memset(a, 0, sizeof(a));
	a[0] = (uint32_t)GHCI_STAGE2_ROP;
	a[2] = (uint32_t)GHCI_STAGE2_FS;
	a[4] = (uint32_t)GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE;
	a[6] = (uint32_t)GHCI_ACCESS2_SHADER_SAMPLED_READ;
	a[8] = GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	idx = host_uop_find(GHCI_OP_INVALIDATE, mark);
	host_check(host_fault_count == 0u && idx < host_uop_count &&
		   (((host_uops[idx] >> 8) & 0x1Fu) == 0x02u), "BARRIER2 AUTO SHADER_SAMPLED_READ -> INVAL_TEX");

	/* CMD_BARRIER2 reserved bits -> INVALID_OP */
	memset(a, 0, sizeof(a));
	a[0] = (1u << 9); /* reserved stage bit 9 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 reserved stage bit9 INVALID_OP");
	memset(a, 0, sizeof(a));
	a[4] = (1u << 21); /* reserved access bit 21 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 reserved access bit21 INVALID_OP");
	memset(a, 0, sizeof(a));
	a[8] = (1u << 9); /* reserved cache_flags bit 9 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 reserved cache_flags bit9 INVALID_OP");

	/* CAP_SYNC2 == 0 -> KICK_ABSENT */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	memset(a, 0, sizeof(a));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "BARRIER2 without CAP_SYNC2 -> KICK_ABSENT");

	/* GHCI_MINOR == 0 precedence: 0x2F, 0x38, 0x31 flags[7] all -> INVALID_OP */
	host_set_v11_caps(0);
	memset(a, 0, sizeof(a));
	a[3] = 1u; a[4] = 1u; a[5] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE on GHCI_MINOR==0 -> INVALID_OP");
	memset(a, 0, sizeof(a));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 on GHCI_MINOR==0 -> INVALID_OP");
	a[0] = 0u; a[1] = 0u; a[2] = GHCI_BARRIER_FLAG_INVAL_L2;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER, 4u, 0u), a, 3u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER flags[7] on GHCI_MINOR==0 -> INVALID_OP");

	(void)test_case("v003.dispatch_barrier2", before);
}

/*
 * 4. Multi-Viewport/Scissor (0x24/0x25), Extended Dynamic States (0x26), Inline UBO (0x2D), PSO rules (0x20)
 */
static void
test_v003_dynamic_states_and_pso(void)
{
	uint32_t vp[18], sc[12], ds[5], a[4];
	uint32_t i;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);
	host_check(host_fault_count == 0u, "valid gfx PSO bind OK");

	/*
	 * The rasterizer takes LAYER and VIEWPORT_INDEX from the vertices and
	 * numbers the primitives itself, whatever waits come between the
	 * pipeline's bind and the draw.
	 */
	for (i = 0u; i < 8u; i++) {
		host_check(host_state[GHCI_S_RX_VTX_EXP_FLAGS] == 3u,
			   "vertex export flags are LAYER and VIEWPORT_INDEX, waits or not");
		(void)fw_wait_units();
	}

	/* Variable-length CMD_SET_VIEWPORT: first=2, count=3 (count_m1=2) -> 1+18=19 dwords */
	for (i = 0u; i < 3u; i++) {
		vp[6u * i + 0u] = 0x00000000u; /* x = 0.0 */
		vp[6u * i + 1u] = 0x00000000u; /* y = 0.0 */
		vp[6u * i + 2u] = 0x42000000u + (i << 23); /* w = 32.0, 64.0, 128.0 */
		vp[6u * i + 3u] = 0x42000000u; /* h = 32.0 */
		vp[6u * i + 4u] = 0x00000000u; /* min_z = 0.0 */
		vp[6u * i + 5u] = 0x3F800000u; /* max_z = 1.0 */
	}
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 19u, 2u | (2u << 4)), vp, 18u);
	host_check(host_fault_count == 0u && host_viewports[2][0] == 0x41800000u &&
		   host_viewports[4][0] == 0x42800000u && host_viewports[4][5] == 0x00000000u,
		   "SET_VIEWPORT multi-slot 2..4 OK");

	/* -0.0 is a depth of the range [0, 1] */
	vp[4] = 0x80000000u; vp[5] = 0x80000000u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, 2u), vp, 6u);
	host_check(host_fault_count == 0u && host_viewports[2][4] == 0u && host_viewports[2][5] == 0u,
		   "SET_VIEWPORT takes a depth of -0.0 as 0.0");
	vp[4] = 0x00000000u; vp[5] = 0x3F800000u;

	/* SET_COUNT with first=0, count=2 -> S_VP_SC_CNT low byte = 2; SET_COUNT with first!=0 -> INVALID_OP */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 13u, 0u | (1u << 4) | GHCI_VP_FLAG_SET_COUNT), vp, 12u);
	host_check(host_fault_count == 0u && (host_state[GHCI_S_VP_SC_CNT] & 0xFFu) == 2u,
		   "SET_VIEWPORT SET_COUNT updates active_vp_cnt");
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, 1u | GHCI_VP_FLAG_SET_COUNT), vp, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "SET_VIEWPORT SET_COUNT first!=0 INVALID_OP");
	/* Length mismatch -> BAD_REG (kind 3) */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, 0u | (1u << 4)), vp, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 3u, "SET_VIEWPORT length mismatch BAD_REG");

	/* Variable-length CMD_SET_SCISSOR: first=0, count=3, SET_COUNT -> 1+12=13 dwords */
	for (i = 0u; i < 3u; i++) {
		sc[4u * i + 0u] = i * 10u;
		sc[4u * i + 1u] = i * 20u;
		sc[4u * i + 2u] = 100u;
		sc[4u * i + 3u] = 50u;
	}
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_SCISSOR, 13u, 0u | (2u << 4) | GHCI_VP_FLAG_SET_COUNT), sc, 12u);
	host_check(host_fault_count == 0u && ((host_state[GHCI_S_VP_SC_CNT] >> 8) & 0xFFu) == 3u &&
		   host_scissors[2][0] == ((40u << 16) | 20u), "SET_SCISSOR multi-slot + SET_COUNT OK");
	/* A width or height whose edge would pass 2^32 reaches beyond every target. */
	sc[0] = 1u;
	sc[1] = 2u;
	sc[2] = 0xFFFFFFFFu;
	sc[3] = 0xFFFFFFFEu;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_SCISSOR, 5u, 0u), sc, 4u);
	host_check(host_fault_count == 0u && host_scissors[0][0] == ((2u << 16) | 1u) &&
		   host_scissors[0][1] == 0xFFFFFFFFu, "SET_SCISSOR edges do not wrap");

	/* 0x04 LINE_WIDTH clamping: NaN -> 1.0f, 0.5f -> 1.0f, 20.0f -> 15.9375f */
	ds[0] = GHCI_DYNAMIC_STATE_LINE_WIDTH; ds[1] = 0x7FC00000u; ds[2] = ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_LINE_WIDTH] == 0x3F800000u, "LINE_WIDTH NaN -> 1.0f");
	ds[1] = 0x41A00000u; /* 20.0f */
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_state[GHCI_S_LINE_WIDTH] == 0x417F0000u, "LINE_WIDTH 20.0f -> 15.9375f");

	/* 0x05 DEPTH_BOUNDS: enable=1 sets GHCI_S_DEPTH[9], MIN/MAX; gfx PSO bind resets bit 9 to 0 */
	ds[0] = GHCI_DYNAMIC_STATE_DEPTH_BOUNDS;
	ds[1] = 0x3E800000u; /* 0.25f */
	ds[2] = 0x3F400000u; /* 0.75f */
	ds[3] = 0x103u; /* update bounds + enable=1 */
	ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u &&
		   host_state[GHCI_S_DEPTH_BOUNDS_MIN] == 0x3E800000u &&
		   host_state[GHCI_S_DEPTH_BOUNDS_MAX] == 0x3F400000u &&
		   ((host_state[GHCI_S_DEPTH] >> 9) & 1u) == 1u, "DEPTH_BOUNDS sets MIN/MAX & S_DEPTH[9]");
	v003_bind_valid_gfx_pso(0u, 0x00240000u);
	host_check(((host_state[GHCI_S_DEPTH] >> 9) & 1u) == 0u, "gfx PSO bind resets depth_bounds_en to 0");

	/* 0x11 RASTER_EXT, 0x12 PRIMITIVE_EXT, 0x13 DEPTH_EXT, 0x14 STENCIL_EXT */
	ds[0] = GHCI_DYNAMIC_STATE_RASTER_EXT; ds[1] = 0xFu; ds[2] = 2u | (1u << 2) | (1u << 5); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && (host_state[GHCI_S_CULL] & 7u) == 2u &&
		   (host_state[GHCI_S_RAST_MODE] & 1u) == 1u, "RASTER_EXT updates cull/front/bias");

	ds[0] = GHCI_DYNAMIC_STATE_PRIMITIVE_EXT; ds[1] = 3u; ds[2] = 5u | (1u << 3); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_TOPOLOGY] == 5u &&
		   host_state[GHCI_S_PRIM_RESTART] == 1u, "PRIMITIVE_EXT sets TRIANGLE_FAN + restart");
	ds[2] = 7u; /* PATCH_LIST without CAP_TESSELLATION -> KICK_ABSENT */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "PRIMITIVE_EXT PATCH_LIST KICK_ABSENT");

	ds[0] = GHCI_DYNAMIC_STATE_DEPTH_EXT; ds[1] = 7u; ds[2] = 1u | 2u | (3u << 2); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && (host_state[GHCI_S_DEPTH] & 0x1Fu) == 0x0Fu, "DEPTH_EXT updates S_DEPTH");

	ds[0] = GHCI_DYNAMIC_STATE_STENCIL_EXT;
	ds[1] = 7u;
	ds[2] = (1u << 5) | (0x123u << 6) | (2u << 15) | (0x145u << 18) | (4u << 27);
	ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u &&
		   ((host_state[GHCI_S_DEPTH] >> 8) & 1u) == 1u &&
		   host_state[GHCI_S_STENCIL_OPS] == (0x123u | (0x145u << 16)), "STENCIL_EXT front/back ops OK");

	/* 0x15 VERTEX_STRIDE, 0x16 VIEWPORT_SCISSOR_CNT, 0x17 YCBCR_TABLE */
	ds[0] = GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT; ds[1] = 3u; ds[2] = 4u | (5u << 8); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_VP_SC_CNT] == (4u | (5u << 8)), "VP_SC_CNT OK");

	ds[0] = GHCI_DYNAMIC_STATE_YCBCR_TABLE; ds[1] = 0x00250000u; ds[2] = 0u; ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_YCBCR_TBL_LO] == 0x00250000u, "YCBCR_TABLE OK");
	ds[1] = 0x00250020u; /* not 64B aligned */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "YCBCR_TABLE unaligned INVALID_OP");

	/* 0x15 VERTEX_STRIDE overrides GHCI_STRIDE_FROM_PSO */
	{
		uint32_t vb[5] = { (1u << 16) | 0u, 0x00251000u, 0u, 256u, 0xFFFFFFFFu };
		GhciPipelineState vpso;
		uint32_t vpa = 0x00242000u;
		uint32_t vba[2] = { vpa, 0u };
		v003_make_gfx_pso(vpa);
		memcpy(&vpso, &host_mem[vpa], sizeof(vpso));
		vpso.vertex_strides = 16u;
		vpso.attributes[0] = GHCI_FMT_R32G32B32A32_SFLOAT; /* binding 0, offset 0 */
		memcpy(&host_mem[vpa], &vpso, sizeof(vpso));
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), vba, 2u);
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_VERTEX_BUFFERS, 6u, 0u), vb, 5u);
		host_check((host_state[GHCI_S_ATTR + 1u] & 0xFFFu) == 16u, "VB FROM_PSO starts at PSO stride 16");
		ds[0] = GHCI_DYNAMIC_STATE_VERTEX_STRIDE; ds[1] = 0u; ds[2] = 48u; ds[3] = ds[4] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
		host_check(host_fault_count == 0u && (host_state[GHCI_S_ATTR + 1u] & 0xFFFu) == 48u &&
			   (host_state[GHCI_S_VERTEX_STRIDE_DYN] & 0xFFFFu) == 48u,
			   "VERTEX_STRIDE dynamic state updates S_VERTEX_STRIDE_DYN & ATTR stride to 48");
	}

	/* DEPTH_BOUNDS cap=0 allows enable=0, rejects enable=1 w/ KICK_ABSENT */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	ds[0] = GHCI_DYNAMIC_STATE_DEPTH_BOUNDS; ds[1] = 0u; ds[2] = 0x3F800000u; ds[3] = 0x003u; ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u, "DEPTH_BOUNDS enable=0 allowed when CAP_DEPTH_BOUNDS==0");
	ds[3] = 0x102u; /* enable=1 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "DEPTH_BOUNDS enable=1 KICK_ABSENT when cap==0");
	host_set_v11_caps(1);

	/* CMD_LOAD_CONST flags[0]=1 INLINE_UNIFORM_BLOCK (64 dwords via secondary command buffer) */
	{
		uint32_t sec_va = 0x00260000u;
		uint32_t sec[67];
		sec[0] = v003_hdr(GHCI_CMD_LOAD_CONST, 67u, GHCI_LOAD_CONST_FLAG_INLINE_UBO);
		sec[1] = 64u; /* offset */
		sec[2] = 64u; /* count = 64 dwords (256B) */
		for (i = 0u; i < 64u; i++)
			sec[3u + i] = 0xA0000000u + i;
		memcpy(&host_mem[sec_va], sec, sizeof(sec));
		a[0] = sec_va; a[1] = 0u; a[2] = 67u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_EXECUTE_COMMANDS, 4u, 0u), a, 3u);
		host_check(host_fault_count == 0u && host_lc_bank[64] == 0xA0000000u &&
			   host_lc_bank[127] == 0xA000003Fu, "LOAD_CONST 64-dw INLINE_UBO OK");
	}

	/* PSO rules: force_early_tests + S_EARLY_Z_CTRL, conflict w/ depth_export, depth_stencil[31], WG limit, fs_code_va==0 */
	{
		GhciPipelineState pso;
		uint32_t pa = 0x00241000u;
		uint32_t ba[2] = { pa, 0u };
		v003_make_gfx_pso(pa);
		memcpy(&pso, &host_mem[pa], sizeof(pso));
		pso.flags = 5u; /* TRIANGLE_FAN */
		pso.compute_lds_and_flags = (1u << 19) | (1u << 20); /* fs_side_effects + fs_force_early_tests */
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u && host_state[GHCI_S_EARLY_Z_CTRL] == 1u,
			   "PSO TRIANGLE_FAN + fs_force_early_tests OK");

		/* force_early_tests + fs_depth_export conflict -> INVALID_OP */
		pso.compute_lds_and_flags |= (1u << 17);
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PSO early_z + depth_export INVALID_OP");

		/* depth_stencil_state[31] reserved -> INVALID_OP */
		v003_make_gfx_pso(pa);
		memcpy(&pso, &host_mem[pa], sizeof(pso));
		pso.depth_stencil_state = (1u << 31);
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PSO depth_stencil[31] INVALID_OP");

		/* fs_code_va==0 without rasterizer_discard -> INVALID_OP; with discard=1 OK, then clearing discard via 0x11 faults DRAW */
		v003_make_gfx_pso(pa);
		memcpy(&pso, &host_mem[pa], sizeof(pso));
		pso.fs_code_va = 0ull;
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PSO fs==0 & discard==0 INVALID_OP");

		pso.raster_state |= (1u << 14); /* rasterizer_discard = 1 */
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u, "PSO fs==0 & discard==1 OK");
		{
			GhciRenderPassDesc rpd;
			uint32_t rp_va = 0x00270000u, col_va = 0x00280000u;
			uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
			uint32_t dr[4] = { 3u, 1u, 0u, 0u };
			memset(&rpd, 0, sizeof(rpd));
			rpd.colors[0].image_va = col_va; rpd.colors[0].row_pitch_bytes = 64u;
			rpd.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
			rpd.width = 4u; rpd.height = 4u; rpd.layers = 1u; rpd.samples = 1u;
			memcpy(&host_mem[rp_va], &rpd, sizeof(rpd));
			host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
			ds[0] = GHCI_DYNAMIC_STATE_RASTER_EXT; ds[1] = 4u; ds[2] = 0u; ds[3] = ds[4] = 0u; /* clear discard */
			host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
			host_fault_clear();
			host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
			host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
				   "DRAW after clearing rasterizer_discard with fs_code_va==0 -> INVALID_OP");
			host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
		}

		/* GHCI_MINOR == 0 rejects GHCI 1.1 dynamic states 0x05/0x11..0x17 and SET_VIEWPORT flags */
		host_set_v11_caps(0);
		ds[0] = GHCI_DYNAMIC_STATE_RASTER_EXT; ds[1] = 1u; ds[2] = 0u; ds[3] = ds[4] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "RASTER_EXT on GHCI_MINOR==0 -> INVALID_OP");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, GHCI_VP_FLAG_SET_COUNT), vp, 6u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "SET_VIEWPORT flags on GHCI_MINOR==0 -> INVALID_OP");
		host_set_v11_caps(1);

		/* Compute WG size vs RESIDENT_WARPS/NUM_SU (4 warps/SU -> max 128 invocations) */
		host_set_su_caps((63u << 16) | 4u);
		memset(&pso, 0, sizeof(pso));
		pso.cs_code_va = 0x00221000ull;
		pso.shader_resource_limits = (16u << 16);
		pso.compute_local_size = (256u << 0) | (1u << 10) | (1u << 20); /* 256 > 128! */
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "compute WG > RESIDENT_WARPS/NUM_SU INVALID_OP");
	}

	(void)test_case("v003.dyn_states_pso", before);
}

/*
 * 5. RenderPass2, Dynamic Rendering, Layered, Multiview, HW+SW DS Resolve, Scoping & BIND_SESSION Fault Isolation
 */
static void
test_v003_render_pass2_and_scoping(void)
{
	GhciRenderPassDescExt rp;
	uint32_t rp_va = 0x00270000u;
	uint32_t col_va = 0x00280000u; /* 3 layers x 4 KiB */
	uint32_t ds_va = 0x00290000u;  /* 4x MSAA D24S8 / 2x MSAA D32S8 */
	uint32_t dsr_va = 0x002A0000u;
	uint32_t qpool_va = 0x002B0000u;
	uint32_t bpa[9], dr[4], qa[4];
	uint32_t mark, kicks_before;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);

	/* Scoping: CMD_DRAW outside RP -> INVALID_OP; CMD_END_RENDER_PASS outside RP -> benign no-op */
	dr[0] = 3u; dr[1] = 1u; dr[2] = 0u; dr[3] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DRAW outside RP -> INVALID_OP");
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "END_RENDER_PASS outside RP -> benign no-op");

	/* Multiview (view_mask = 0x5: layers 0 and 2, skipping layer 1) + Dynamic Rendering + StoreOp=None + Occ Query */
	memset(&rp, 0, sizeof(rp));
	rp.base.colors[0].image_va = col_va;
	rp.base.colors[0].row_pitch_bytes = 64u;
	rp.base.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
	rp.base.colors[0].ops = 1u | (2u << 2); /* LoadOp=Clear, StoreOp=None(2) */
	rp.base.width = 4u;
	rp.base.height = 4u;
	rp.base.layers = 3u;
	rp.base.samples = 1u;
	rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT | GHCI_RP_FLAG_DYNAMIC_RENDERING;
	rp.color_layer_stride_bytes[0] = 4096u;
	rp.view_mask = 0x5u; /* views 0 and 2 */
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	memset(&host_mem[col_va], 0xAA, 3u * 4096u);

	bpa[0] = rp_va; bpa[1] = 0u;
	bpa[2] = 0u; bpa[3] = (4u << 16) | 4u;
	bpa[4] = 0xFF00FF00u; /* clear RGBA8 */
	bpa[5] = 0x3F800000u; bpa[6] = 0u; bpa[7] = 0u; bpa[8] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 0u, "BEGIN_RENDER_PASS multiview+dynamic+StoreOp=None OK");
	host_check(host_peek(col_va) == 0xFF00FF00u &&
		   host_peek(col_va + 4096u) == 0xAAAAAAAAu &&
		   host_peek(col_va + 8192u) == 0xFF00FF00u,
		   "multiview clears ONLY active views 0 and 2 (layer 1 untouched)");
	host_check(host_rt_layer_stride[0] == 4096u, "RT0 layer stride emitted");

	/* Scoping inside RP: DISPATCH and nested BEGIN_RENDER_PASS -> INVALID_OP */
	{
		uint32_t d[3] = { 1u, 1u, 1u };
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH, 4u, 0u), d, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH inside RP -> INVALID_OP");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "nested BEGIN_RENDER_PASS -> INVALID_OP");
	}

	/* Multiview occlusion query (4 dwords): replays draw twice and writes slots 2 and 3 */
	host_set_query_val(11u);
	qa[0] = qpool_va; qa[1] = 0u; qa[2] = 2u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
	mark = host_uop_count;
	host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
	host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DRAW, mark) < host_uop_count, "multiview DRAW OK");
	host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
	host_check(host_fault_count == 0u &&
		   host_peek(qpool_va + 2u * 8u) == 11u &&
		   host_peek(qpool_va + 3u * 8u) == 11u, "multiview occlusion query writes consecutive slots 2 & 3");
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "END_RENDER_PASS multiview OK");

	/* Strict render_area & row_pitch_bytes validation */
	rp.base.colors[0].row_pitch_bytes = 12u; /* < P_min=16 and not mult of 8 */
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BEGIN_RP bad row_pitch INVALID_OP");
	rp.base.colors[0].row_pitch_bytes = 64u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	bpa[3] = 0u; /* zero render_area extent */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BEGIN_RP zero render_area INVALID_OP");
	bpa[3] = (4u << 16) | 4u;

	/* HW Depth/Stencil Resolve: 4x MSAA D24S8 both aspects (dm=MIN, sm=MAX) */
	memset(&rp, 0, sizeof(rp));
	rp.base.depth_stencil.depth_stencil_va = ds_va;
	rp.base.depth_stencil.row_pitch_bytes = 64u; /* >= roundup(2,2)*4*4 = 32, mult of 32 */
	rp.base.depth_stencil.format = GHCI_FMT_D24_UNORM_S8_UINT;
	rp.base.width = 2u; rp.base.height = 1u; rp.base.layers = 1u; rp.base.samples = 4u;
	rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT;
	rp.depth_stencil_resolve.resolve_va = dsr_va;
	rp.depth_stencil_resolve.row_pitch_bytes = 64u;
	rp.depth_stencil_resolve.format = GHCI_FMT_D24_UNORM_S8_UINT;
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_MIN | (GHCI_DS_RESOLVE_MAX << 4);
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	/* Pixel 0: 4 samples with depths {0x30, 0x10, 0x40, 0x20} and stencils {0x05, 0x0A, 0x22, 0x11} */
	host_poke(ds_va + 0u,  (0x05u << 24) | 0x000030u);
	host_poke(ds_va + 4u,  (0x0Au << 24) | 0x000010u);
	host_poke(ds_va + 8u,  (0x22u << 24) | 0x000040u);
	host_poke(ds_va + 12u, (0x11u << 24) | 0x000020u);
	host_poke(dsr_va, 0x99FFFFFFu);
	bpa[2] = 0u; bpa[3] = (1u << 16) | 1u;
	kicks_before = host_ds_resolve_kicks;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u && host_ds_resolve_kicks == kicks_before + 1u &&
		   host_peek(dsr_va) == ((0x22u << 24) | 0x000010u),
		   "HW DS_RESOLVE D24S8 MIN depth + MAX stencil OK");

	/* SW Partial DS Resolve: D24S8 dm=MIN, sm=NONE -> MUST preserve pre-existing stencil 0x77! */
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_MIN | (GHCI_DS_RESOLVE_NONE << 4);
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_poke(dsr_va, (0x77u << 24) | 0xABCDEFu);
	kicks_before = host_ds_resolve_kicks;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u && host_ds_resolve_kicks == kicks_before &&
		   host_peek(dsr_va) == ((0x77u << 24) | 0x000010u),
		   "SW partial DS_RESOLVE preserves unresolved stencil byte (0x77)");

	/* SW Partial DS Resolve on D32_SFLOAT_S8_UINT (2x MSAA, dm=NONE, sm=MAX) preserves float32 depth */
	memset(&rp, 0, sizeof(rp));
	rp.base.depth_stencil.depth_stencil_va = ds_va;
	rp.base.depth_stencil.row_pitch_bytes = 64u;
	rp.base.depth_stencil.format = GHCI_FMT_D32_SFLOAT_S8_UINT;
	rp.base.width = 2u; rp.base.height = 1u; rp.base.layers = 1u; rp.base.samples = 2u;
	rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT;
	rp.depth_stencil_resolve.resolve_va = dsr_va;
	rp.depth_stencil_resolve.row_pitch_bytes = 64u;
	rp.depth_stencil_resolve.format = GHCI_FMT_D32_SFLOAT_S8_UINT;
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_NONE | (GHCI_DS_RESOLVE_MAX << 4);
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_poke(ds_va + 0u,  0x3F000000u); host_poke(ds_va + 4u,  0x00000012u);
	host_poke(ds_va + 8u,  0x3F400000u); host_poke(ds_va + 12u, 0x00000099u);
	host_poke(dsr_va + 0u, 0x3E800000u); host_poke(dsr_va + 4u, 0x00000001u);
	kicks_before = host_ds_resolve_kicks;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u && host_ds_resolve_kicks == kicks_before &&
		   host_peek(dsr_va + 0u) == 0x3E800000u && (host_peek(dsr_va + 4u) & 0xFFu) == 0x99u,
		   "SW partial DS_RESOLVE D32S8 preserves float32 depth & takes MAX stencil 0x99");

	/* Reject DS_RESOLVE AVERAGE (2) -> INVALID_OP */
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_AVERAGE_INVALID;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DS_RESOLVE AVERAGE -> INVALID_OP");

	/* V31-3: rp->resolve with resolve_va == 0 requires all other fields == 0 */
	memset(&rp.depth_stencil_resolve, 0, sizeof(rp.depth_stencil_resolve));
	memset(&rp.base.resolve, 0, sizeof(rp.base.resolve));
	rp.resolve_layer_stride_bytes = 0u;
	rp.ds_resolve_layer_stride_bytes = 0u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "V31-3: rp->resolve all-zero OK");

	rp.base.resolve.row_pitch_bytes = 64u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "V31-3: resolve_va==0 nonzero pitch -> INVALID_OP");
	rp.base.resolve.row_pitch_bytes = 0u;

	rp.base.resolve.format = GHCI_FMT_R8G8B8A8_UNORM;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "V31-3: resolve_va==0 nonzero format -> INVALID_OP");
	rp.base.resolve.format = 0u;

	rp.base.resolve.mode = 1u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "V31-3: resolve_va==0 nonzero mode -> INVALID_OP");
	rp.base.resolve.mode = 0u;

	rp.base.resolve.mip_level = 1u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "V31-3: resolve_va==0 nonzero mip_level -> INVALID_OP");
	rp.base.resolve.mip_level = 0u;

	rp.base.resolve.base_array_layer = 1u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "V31-3: resolve_va==0 nonzero base_array_layer -> INVALID_OP");
	rp.base.resolve.base_array_layer = 0u;

	rp.resolve_layer_stride_bytes = 256u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "V31-3: resolve_va==0 nonzero resolve_layer_stride -> INVALID_OP");
	rp.resolve_layer_stride_bytes = 0u;

	/* CMD_BIND_SESSION with open RP in client session + single fault record per session */
	{
		uint32_t ring_pa = 0x002C0000u;
		uint32_t fsetup[6] = { ring_pa, 0u, 16u, 0u, 0u, 0u };
		uint32_t pt_k = 0x00500000u, pt_1 = 0x00501000u, pt_2 = 0x00502000u;
		uint32_t pt_p = 0x00510000u, cmp = 0x00200000u;
		GhciFaultRecord frec;

		host_reset();
		host_walker_enable(1);
		fw_heap_init(); fw_prot_init(); fw_mmu_init(); fw_pmem_boot_init();
		v003_raw_mmu_enable(pt_k, 4096u);
		host_raw(0u, v003_hdr(GHCI_CMD_FAULT_LOG_SETUP, 7u, 1u), fsetup, 6u);
		host_check(host_fault_count == 0u && host_fault_log_en == 1u, "FAULT_LOG_SETUP enable OK");

		v003_raw_session_open(1u, 0u, pt_1, 4096u);
		v003_raw_session_open(2u, 0u, pt_2, 4096u);
		v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				rp_va, rp_va, 4096ull, pt_p, 0x4000u, cmp);
		v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				col_va, col_va, 4096ull, pt_p + 0x4000u, 0x4000u, cmp);
		memset(&rp, 0, sizeof(rp));
		rp.base.colors[0].image_va = col_va;
		rp.base.colors[0].row_pitch_bytes = 64u;
		rp.base.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		rp.base.width = 4u; rp.base.height = 4u; rp.base.layers = 1u; rp.base.samples = 1u;
		memcpy(&host_mem[rp_va], &rp.base, sizeof(rp.base));

		/* Open RP in sid=1, then switch to sid=2 without closing RP */
		v003_raw_bind_session(1u);
		bpa[0] = rp_va; bpa[1] = 0u; bpa[2] = 0u; bpa[3] = (4u << 16) | 4u;
		bpa[4] = bpa[5] = bpa[6] = bpa[7] = bpa[8] = 0u;
		host_fault_clear();
		host_raw(1u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_check(host_fault_count == 0u, "sid=1 BEGIN_RENDER_PASS OK");

		v003_raw_bind_session(2u);
		host_check(host_fault_count == 1u && host_last_fault_tag != 0u &&
			   host_last_fault_kind == 1u && host_last_fault_syndrome == 0x0002u,
			   "BIND_SESSION w/ open RP faults outgoing client session (syndrome 0x0002, NOT sid 0)");
		memcpy(&frec, &host_mem[ring_pa], sizeof(frec));
		host_check(frec.seq == 1ull && frec.session_id == 1u &&
			   (frec.fault_info_word & 0xFu) == 1u &&
			   ((frec.fault_info_word >> 20) & 0xFFFu) == 0x002u,
			   "fault log ring records outgoing sid=1 with syndrome 0x002");
		host_check(ghci_bound_session() == 2u, "BIND_SESSION(2) completed after faulting sid=1");

		/* Single fault record per client session: second fault for sid=1 must NOT append record 2 */
		(void)ghci_fault_log_write(1u, 0x1234ull, 9u);
		memcpy(&frec, &host_mem[ring_pa + sizeof(GhciFaultRecord)], sizeof(frec));
		host_check(frec.seq == 0ull, "at most one fault record per client session");
		/* Closing and re-opening sid=1 allows a new fault record */
		v003_raw_session_close(1u);
		v003_raw_session_open(1u, 0u, pt_1, 4096u);
		(void)ghci_fault_log_write(1u, 0x5678ull, 9u);
		memcpy(&frec, &host_mem[ring_pa + sizeof(GhciFaultRecord)], sizeof(frec));
		host_check(frec.seq == 2ull && frec.session_id == 1u, "re-opened session can log fault again");

		/* Session 0 open RP + CMD_BIND_SESSION -> fatal Session 0 fault (tag==0, syndrome 0x0002) */
		v003_raw_vm_map(0u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				rp_va, rp_va, 4096ull, pt_p + 0x8000u, 0x4000u, cmp);
		v003_raw_vm_map(0u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				col_va, col_va, 4096ull, pt_p + 0xC000u, 0x4000u, cmp);
		v003_raw_bind_session(0u);
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		v003_raw_bind_session(0u);
		host_check(host_fault_count == 1u && host_last_fault_tag == 0u &&
			   host_last_fault_kind == 1u && host_last_fault_syndrome == 0x0002u,
			   "Session 0 open RP + BIND_SESSION -> fatal Session 0 fault (syndrome 0x0002)");
	}

	(void)test_case("v003.rp2_scoping", before);
}

/*
 * 6. CMD_COPY_IMAGE (dw10[13:10], ASTC non-4x4), COPY_BUF_IMG alignment/tiled, DRAW_INDIRECT_COUNT, Query nesting
 */
static void
test_v003_copy_astc_indirect_query(void)
{
	uint32_t src_va = 0x002D0000u;
	uint32_t dst_va = 0x002E0000u;
	uint32_t ci[10], cbi[9], di[7], qa[4];
	uint32_t mark;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);

	/* CMD_COPY_IMAGE dw10[11:10] aspect=1 (depth only) on D24S8 preserves dst stencil */
	host_poke(src_va, (0x11u << 24) | 0x001234u);
	host_poke(dst_va, (0xAAu << 24) | 0xFFFFFFu);
	ci[0] = src_va; ci[1] = 0u; ci[2] = dst_va; ci[3] = 0u;
	ci[4] = 64u; ci[5] = 64u;
	ci[6] = 0u; ci[7] = 0u; ci[8] = (1u << 16) | 1u;
	ci[9] = GHCI_FMT_D24_UNORM_S8_UINT | (1u << 10); /* aspect=1 depth */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == ((0xAAu << 24) | 0x001234u),
		   "COPY_IMAGE D24S8 aspect=1 preserves dst stencil");

	/* CMD_COPY_IMAGE dw10[11:10] aspect=2 (stencil only) on D32_SFLOAT_S8_UINT preserves dst depth */
	host_poke(src_va, 0x3F000000u);
	host_poke(src_va + 4u, 0x0000005Au);
	host_poke(dst_va, 0x3F800000u);
	host_poke(dst_va + 4u, 0x000000CCu);
	ci[9] = GHCI_FMT_D32_SFLOAT_S8_UINT | (2u << 10); /* aspect=2 stencil */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == 0x3F800000u &&
		   (host_peek(dst_va + 4u) & 0xFFu) == 0x5Au,
		   "COPY_IMAGE D32S8 aspect=2 preserves dst float depth");

	/* CMD_COPY_IMAGE dw10[13:12] samples_log2=1 (2x MSAA) copies 2 samples per pixel */
	host_poke(src_va + 0u, 0x11111111u);
	host_poke(src_va + 4u, 0x22222222u);
	host_poke(dst_va + 0u, 0u);
	host_poke(dst_va + 4u, 0u);
	ci[9] = GHCI_FMT_R8G8B8A8_UNORM | (1u << 12); /* 2x */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == 0x11111111u &&
		   host_peek(dst_va + 4u) == 0x22222222u, "COPY_IMAGE samples_log2=1 copies 2 samples");

	/* ASTC 5x4 (0xA2): block-aligned (5,4) succeeds, unaligned (3,0) faults, tiled==1 faults */
	memset(&host_mem[src_va], 0x55, 256u);
	memset(&host_mem[dst_va], 0x00, 256u);
	ci[4] = 64u; ci[5] = 64u;
	ci[6] = (4u << 16) | 5u; /* (5,4) = block (1,1) */
	ci[7] = (4u << 16) | 5u;
	ci[8] = (4u << 16) | 5u; /* 1x1 block */
	ci[9] = 0xA2u; /* ASTC_5x4_UNORM_BLK */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va + 64u + 16u) == 0x55555555u,
		   "COPY_IMAGE ASTC 5x4 block (1,1) OK");
	ci[6] = 3u; /* unaligned x=3 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMAGE ASTC unaligned INVALID_OP");
	ci[6] = 0u; ci[7] = 0u; ci[9] = 0xA2u | (1u << 8); /* tiled on _BLK */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMAGE tiled on _BLK INVALID_OP");
	/* BLT Minor 1: tiled==1 requires 64B alignment on tiled surface base VA */
	ci[0] = src_va + 4u; ci[1] = 0u; ci[2] = dst_va; ci[3] = 0u;
	ci[4] = 64u; ci[5] = 64u; ci[6] = 0u; ci[7] = 0u; ci[8] = (4u << 16) | 4u;
	ci[9] = GHCI_FMT_R8G8B8A8_UNORM | (1u << 8); /* src tiled, unaligned src_va */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMAGE src tiled unaligned 64B INVALID_OP");
	ci[0] = src_va; ci[2] = dst_va + 16u;
	ci[9] = GHCI_FMT_R8G8B8A8_UNORM | (1u << 9); /* dst tiled, unaligned dst_va */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMAGE dst tiled unaligned 64B INVALID_OP");

	/* COPY_BUFFER_TO_IMAGE: buf_va alignment (including 12B R32G32B32_SFLOAT) & tiled on 16B rejected */
	cbi[0] = src_va + 4u; cbi[1] = 0u; cbi[2] = dst_va; cbi[3] = 0u;
	cbi[4] = 48u; cbi[5] = 48u; cbi[6] = 0u; cbi[7] = (1u << 16) | 1u;
	cbi[8] = 0x64u; /* R32G32B32_SFLOAT (12B): src_va+4 not multiple of 12 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0u), cbi, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_BUF_IMG 12B unaligned INVALID_OP");
	cbi[0] = src_va; cbi[8] = 0x6Cu | (1u << 8); /* 16B tiled==1 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0u), cbi, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_BUF_IMG tiled on 16B INVALID_OP");
	/* 0x45 / 0x46 tiled==1 requires 64B alignment on img_va */
	cbi[0] = src_va; cbi[2] = dst_va + 4u; cbi[4] = 64u; cbi[5] = 64u;
	cbi[7] = (4u << 16) | 4u; cbi[8] = GHCI_FMT_R8G8B8A8_UNORM | (1u << 8);
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0u), cbi, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_BUF_IMG (0x45) tiled unaligned 64B INVALID_OP");
	cbi[0] = src_va + 4u; cbi[2] = dst_va;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE_TO_BUFFER, 10u, 0u), cbi, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMG_BUF (0x46) tiled unaligned 64B INVALID_OP");

	/* Q-55: GhciRenderPassDesc (va==0) != (format==0) rejected for color & depth/stencil */
	{
		GhciRenderPassDesc qrp;
		uint32_t qrp_va = 0x00270000u, qcol_va = 0x00280000u;
		uint32_t qbpa[9] = { qrp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };

		/* Color va==0 with format!=0 -> INVALID_OP */
		memset(&qrp, 0, sizeof(qrp));
		qrp.width = 4u; qrp.height = 4u; qrp.layers = 1u; qrp.samples = 1u;
		qrp.colors[0].image_va = 0ull; qrp.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		memcpy(&host_mem[qrp_va], &qrp, sizeof(qrp));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), qbpa, 9u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "RP color va==0 fmt!=0 -> INVALID_OP");

		/* Color va!=0 with format==0 -> INVALID_OP */
		qrp.colors[0].image_va = qcol_va; qrp.colors[0].format = 0u;
		memcpy(&host_mem[qrp_va], &qrp, sizeof(qrp));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), qbpa, 9u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "RP color va!=0 fmt==0 -> INVALID_OP");

		/* Depth/stencil va==0 with format!=0 -> INVALID_OP */
		memset(&qrp, 0, sizeof(qrp));
		qrp.width = 4u; qrp.height = 4u; qrp.layers = 1u; qrp.samples = 1u;
		qrp.depth_stencil.depth_stencil_va = 0ull; qrp.depth_stencil.format = GHCI_FMT_D24_UNORM_S8_UINT;
		memcpy(&host_mem[qrp_va], &qrp, sizeof(qrp));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), qbpa, 9u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "RP ds va==0 fmt!=0 -> INVALID_OP");

		/* Depth/stencil va!=0 with format==0 -> INVALID_OP */
		qrp.depth_stencil.depth_stencil_va = qcol_va; qrp.depth_stencil.format = 0u;
		memcpy(&host_mem[qrp_va], &qrp, sizeof(qrp));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), qbpa, 9u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "RP ds va!=0 fmt==0 -> INVALID_OP");
	}

	/* CMD_DRAW_INDIRECT with count buffer (flags[1]=1) + stride<=1 rule + query nesting/mismatch */
	{
		GhciRenderPassDesc rp;
		uint32_t rp_va = 0x00270000u, col_va = 0x00280000u;
		uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
		uint32_t ind_va = 0x002F0000u, cnt_va = 0x002F1000u;
		uint32_t qpool = 0x002F2000u;
		uint32_t draws = 0u, idx;

		memset(&rp, 0, sizeof(rp));
		rp.colors[0].image_va = col_va; rp.colors[0].row_pitch_bytes = 64u;
		rp.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		rp.width = 4u; rp.height = 4u; rp.layers = 1u; rp.samples = 1u;
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);

		/* Indirect buffer: 2 draw records, count buffer = 2, max draw_count = 5 */
		host_poke(ind_va + 0u, 3u); host_poke(ind_va + 4u, 1u);
		host_poke(ind_va + 16u, 6u); host_poke(ind_va + 20u, 1u);
		host_poke(cnt_va, 2u);
		di[0] = ind_va; di[1] = 0u; di[2] = 0u; di[3] = 5u; di[4] = 16u;
		di[5] = cnt_va; di[6] = 0u;
		mark = host_uop_count;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDIRECT, 8u, 2u), di, 7u);
		idx = host_uop_find(GHCI_OP_DRAW, mark);
		while (idx < host_uop_count) {
			draws++;
			idx = host_uop_find(GHCI_OP_DRAW, idx + 1u);
		}
		host_check(host_fault_count == 0u && draws == 2u, "DRAW_INDIRECT_COUNT emits min(2,5)=2 draws");

		/* draw_count == 1 ignores stride=3; draw_count == 2 rejects stride=3 */
		di[3] = 1u; di[4] = 3u; di[5] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDIRECT, 7u, 0u), di, 6u);
		host_check(host_fault_count == 0u, "DRAW_INDIRECT draw_count==1 ignores invalid stride");
		di[3] = 2u; di[4] = 3u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDIRECT, 7u, 0u), di, 6u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DRAW_INDIRECT draw_count==2 bad stride INVALID_OP");

		/* Query nesting & mismatch validation (4 dwords) */
		qa[0] = qpool; qa[1] = 0u; qa[2] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u, "BEGIN_QUERY OK");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "nested BEGIN_QUERY INVALID_OP");
		qa[2] = 1u; /* mismatched query_index */
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "END_QUERY index mismatch INVALID_OP");
		qa[2] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u, "END_QUERY matching OK");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "END_QUERY without active INVALID_OP");

		host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	}

	(void)test_case("v003.copy_astc_indirect_query", before);
}

/* The fault count and kind after a BIND_PIPELINE of the PSO at pso_va. */
static int
bind_is_invalid(uint32_t pso_va)
{
	uint32_t a[2] = { pso_va, 0u };

	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), a, 2u);
	return host_fault_count == 1u && host_last_fault_kind == 1u;
}

static int
bind_is_taken(uint32_t pso_va)
{
	uint32_t a[2] = { pso_va, 0u };

	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), a, 2u);
	return host_fault_count == 0u;
}

/* A graphics PSO with the polygon mode (raster_state[4:3]). */
static void
make_polygon_pso(uint32_t pso_va, uint32_t mode)
{
	GhciPipelineState pso;

	v003_make_gfx_pso(pso_va);
	memcpy(&pso, &host_mem[pso_va], sizeof(pso));
	pso.raster_state |= mode << 3;
	memcpy(&host_mem[pso_va], &pso, sizeof(pso));
}

/*
 * Begins and ends a 4x4 render pass with only a depth/stencil attachment of
 * format fmt.  Returns 0 when the pass is taken and 1 when it raises
 * INVALID_OP; -1 for anything else.
 */
static int
ds_render_pass(uint32_t fmt)
{
	uint32_t rp_va = 0x00250000u;
	uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
	GhciRenderPassDesc rp;

	memset(&rp, 0, sizeof(rp));
	rp.depth_stencil.depth_stencil_va = 0x00270000u;
	rp.depth_stencil.row_pitch_bytes = 64u;
	rp.depth_stencil.format = (uint8_t)fmt;
	rp.width = 4u;
	rp.height = 4u;
	rp.layers = 1u;
	rp.samples = 1u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	if (host_fault_count == 1u && host_last_fault_kind == 1u)
		return 1;
	if (host_fault_count != 0u)
		return -1;
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	return (host_fault_count == 0u) ? 0 : -1;
}

/*
 * 7. The polygon modes LINE and POINT (CAP_FILL_MODE_NON_SOLID) and the
 * depth/stencil formats of the format table
 */
static void
test_v003_fill_mode_and_ds_formats(void)
{
	static const uint32_t formats[6] = {
		GHCI_FMT_D16_UNORM, GHCI_FMT_X8D24_UNORM_P32, GHCI_FMT_D32_SFLOAT,
		GHCI_FMT_S8_UINT, GHCI_FMT_D24_UNORM_S8_UINT, GHCI_FMT_D32_SFLOAT_S8_UINT
	};
	uint32_t pso_va = 0x00240000u;
	uint32_t cap2;
	uint32_t i;
	GhciPipelineState pso;
	int before = host_failures;

	/* The bit is set: all three polygon modes are taken. */
	v003_start_flat_simple();
	for (i = 0u; i <= 2u; i++) {
		make_polygon_pso(pso_va, i);
		host_check(bind_is_taken(pso_va), "polygon mode taken with CAP_FILL_MODE_NON_SOLID");
	}

	/* The bit is clear: LINE and POINT are not, FILL is. */
	cap2 = host_cap_get(GHCI_CAP_W_EXT_CAP_FEATURE2);
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, cap2 & ~GHCI_CAP2_FILL_MODE_NON_SOLID);
	make_polygon_pso(pso_va, 1u);
	host_check(bind_is_invalid(pso_va), "LINE without CAP_FILL_MODE_NON_SOLID -> INVALID_OP");
	make_polygon_pso(pso_va, 2u);
	host_check(bind_is_invalid(pso_va), "POINT without CAP_FILL_MODE_NON_SOLID -> INVALID_OP");
	make_polygon_pso(pso_va, 0u);
	host_check(bind_is_taken(pso_va), "FILL without CAP_FILL_MODE_NON_SOLID");

	/* A compute pipeline does not rasterize. */
	memset(&pso, 0, sizeof(pso));
	pso.cs_code_va = 0x00221000ull;
	pso.shader_resource_limits = (16u << 16);
	pso.compute_local_size = (32u << 0) | (1u << 10) | (1u << 20);
	pso.raster_state = (1u << 3);
	memcpy(&host_mem[pso_va], &pso, sizeof(pso));
	host_check(bind_is_taken(pso_va), "compute PSO ignores the polygon mode");

	/* A GHCI 1.0 device reads Word 18 as 0. */
	host_set_v11_caps(0);
	make_polygon_pso(pso_va, 1u);
	host_check(bind_is_invalid(pso_va), "LINE on GHCI_MINOR==0 -> INVALID_OP");
	make_polygon_pso(pso_va, 0u);
	host_check(bind_is_taken(pso_va), "FILL on GHCI_MINOR==0");

	/* Every depth/stencil format whose LINEAR.DEPTH_STENCIL is set. */
	v003_start_flat_simple();
	for (i = 0u; i < 6u; i++)
		host_check(ds_render_pass(formats[i]) == 0, "render pass of a supported ds format");

	/* A format whose word is 0 is refused; the others stay. */
	for (i = 0u; i < 6u; i++) {
		v003_start_flat_simple();
		host_cap_set(GHCI_CAP_W_FMT_BASE + formats[i], 0u);
		host_check(ds_render_pass(formats[i]) == 1, "render pass of an unsupported ds format -> INVALID_OP");
		host_check(ds_render_pass(formats[(i + 1u) % 6u]) == 0, "render pass of another ds format");
	}

	/* OPTIMAL.DEPTH_STENCIL alone does not: attachments are linear. */
	v003_start_flat_simple();
	host_cap_set(GHCI_CAP_W_FMT_BASE + GHCI_FMT_D24_UNORM_S8_UINT, (1u << 4));
	host_check(ds_render_pass(GHCI_FMT_D24_UNORM_S8_UINT) == 1,
		   "render pass without LINEAR.DEPTH_STENCIL -> INVALID_OP");

	/* A device without a format table takes the formats of its version. */
	v003_start_flat_simple();
	host_cap_set(GHCI_CAP_W_FMT_BASE + 0x20u, 0u);
	for (i = 0u; i < 6u; i++) {
		host_cap_set(GHCI_CAP_W_FMT_BASE + formats[i], 0u);
		host_check(ds_render_pass(formats[i]) == 0, "render pass with no format table");
	}
	v003_start_flat_simple();
	host_set_v11_caps(0);
	host_check(ds_render_pass(GHCI_FMT_D24_UNORM_S8_UINT) == 0, "D24S8 on GHCI_MINOR==0");
	host_check(ds_render_pass(GHCI_FMT_S8_UINT) == 1, "S8 on GHCI_MINOR==0 -> INVALID_OP");
	host_check(ds_render_pass(GHCI_FMT_D32_SFLOAT_S8_UINT) == 1, "D32S8 on GHCI_MINOR==0 -> INVALID_OP");

	(void)test_case("v003.fill_mode_ds_formats", before);
}

/* Begins a 4x4 render pass with only a depth/stencil attachment of format fmt. */
static void
ds_pass_begin(uint32_t fmt)
{
	uint32_t rp_va = 0x00250000u;
	uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
	GhciRenderPassDesc rp;

	memset(&rp, 0, sizeof(rp));
	rp.depth_stencil.depth_stencil_va = 0x00270000u;
	rp.depth_stencil.row_pitch_bytes = 64u;
	rp.depth_stencil.format = (uint8_t)fmt;
	rp.width = 4u;
	rp.height = 4u;
	rp.layers = 1u;
	rp.samples = 1u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 0u, "ds pass begins");
}

static void
ds_pass_end(void)
{
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "ds pass ends");
}

/* A dynamic state of four words; it must be taken. */
static void
set_dynamic(uint32_t state, uint32_t p0, uint32_t p1)
{
	uint32_t ds[5] = { state, p0, p1, 0u, 0u };

	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u, "dynamic state taken");
}

/*
 * 8. The stencil test stays off with a depth format without stencil,
 * whichever of the pipeline, the dynamic state and the pass comes last.
 */
static void
test_v003_ds_aspects(void)
{
	static const uint32_t formats[4] = {
		GHCI_FMT_D16_UNORM, GHCI_FMT_X8D24_UNORM_P32, GHCI_FMT_D32_SFLOAT,
		GHCI_FMT_D24_UNORM_S8_UINT
	};
	uint32_t pso_va = 0x00240000u;
	uint32_t i;
	GhciPipelineState pso;
	int before = host_failures;

	v003_start_flat_simple();
	v003_make_gfx_pso(pso_va);
	memcpy(&pso, &host_mem[pso_va], sizeof(pso));
	pso.depth_stencil_state = 1u | (1u << 1) | (7u << 2) | (1u << 5);
	memcpy(&host_mem[pso_va], &pso, sizeof(pso));

	for (i = 0u; i < 4u; i++) {
		uint32_t fmt = formats[i];
		uint32_t want = (fmt == GHCI_FMT_D24_UNORM_S8_UINT) ? 1u : 0u;

		/* The pipeline after the pass. */
		ds_pass_begin(fmt);
		host_check(bind_is_taken(pso_va), "stencil PSO taken");
		host_check(((host_state[GHCI_S_DEPTH] >> 8) & 1u) == want, "stencil enable: PSO after pass");
		ds_pass_end();

		/* The pass after the pipeline, itself after a pass with stencil. */
		ds_pass_begin(GHCI_FMT_D24_UNORM_S8_UINT);
		ds_pass_end();
		host_check(bind_is_taken(pso_va), "stencil PSO taken");
		ds_pass_begin(fmt);
		host_check(((host_state[GHCI_S_DEPTH] >> 8) & 1u) == want, "stencil enable: pass after PSO");

		/* The dynamic states after the pass. */
		set_dynamic(GHCI_DYNAMIC_STATE_STENCIL_EXT, 1u, 1u << 5);
		host_check(((host_state[GHCI_S_DEPTH] >> 8) & 1u) == want, "stencil enable: STENCIL_EXT after pass");
		set_dynamic(GHCI_DYNAMIC_STATE_DEPTH_EXT, 2u, 2u);
		host_check(((host_state[GHCI_S_DEPTH] >> 8) & 1u) == want, "stencil enable: DEPTH_EXT after pass");
		host_check((host_state[GHCI_S_DEPTH] & 3u) == 3u, "depth bits of a depth format are kept");
		ds_pass_end();

		/* The pass after the dynamic state. */
		ds_pass_begin(GHCI_FMT_D24_UNORM_S8_UINT);
		ds_pass_end();
		set_dynamic(GHCI_DYNAMIC_STATE_STENCIL_EXT, 1u, 1u << 5);
		ds_pass_begin(fmt);
		host_check(((host_state[GHCI_S_DEPTH] >> 8) & 1u) == want, "stencil enable: pass after STENCIL_EXT");
		ds_pass_end();
	}

	/* X8D24 keeps the code of D24S8 in DEPTH[7:5]. */
	ds_pass_begin(GHCI_FMT_X8D24_UNORM_P32);
	host_check(((host_state[GHCI_S_DEPTH] >> 5) & 7u) == 1u, "X8D24 format code");
	ds_pass_end();

	(void)test_case("v003.ds_aspects", before);
}

/* Four pixels of four D32_SFLOAT samples at va, with NaN samples of both signs. */
static void
poke_nan_depths(uint32_t va)
{
	static const uint32_t samples[16] = {
		0x7FC00000u, 0x3F000000u, 0x3F400000u, 0x3F800000u,	/* NaN .5 .75 1 */
		0x3F000000u, 0x7FC00000u, 0x3F400000u, 0xFFC00000u,	/* .5 NaN .75 -NaN */
		0xFFC00000u, 0x3F800000u, 0x3F000000u, 0x7FC00000u,	/* -NaN 1 .5 NaN */
		0x7FC00000u, 0xFFC00000u, 0x7FC00000u, 0x7FC00000u	/* all NaN */
	};
	uint32_t i;

	for (i = 0u; i < 16u; i++)
		host_poke(va + i * 4u, samples[i]);
}

/* The Min (mode 1) or Max (mode 2) of the four pixels of poke_nan_depths. */
static void
check_nan_depths(uint32_t va, uint32_t mode, const char *what)
{
	static const uint32_t min_want[3] = { 0x3F000000u, 0x3F000000u, 0x3F000000u };
	static const uint32_t max_want[3] = { 0x3F800000u, 0x3F400000u, 0x3F800000u };
	uint32_t i;
	int ok = 1;

	for (i = 0u; i < 3u; i++) {
		if (host_peek(va + i * 4u) != (mode == 1u ? min_want[i] : max_want[i]))
			ok = 0;
	}
	if ((host_peek(va + 12u) & 0x7FFFFFFFu) <= 0x7F800000u)
		ok = 0;
	host_check(ok, what);
}

/* 9. Min and Max of D32_SFLOAT ignore a NaN sample unless all are NaN. */
static void
test_v003_resolve_d32_nan(void)
{
	uint32_t src_va = 0x00310000u;
	uint32_t dst_va = 0x00320000u;
	uint32_t rp_va = 0x00250000u;
	uint32_t rs[10], bpa[9], mode;
	GhciRenderPassDescExt rp;
	int before = host_failures;

	v003_start_flat_simple();
	for (mode = 1u; mode <= 2u; mode++) {
		poke_nan_depths(src_va);
		rs[0] = src_va; rs[1] = 0u; rs[2] = dst_va; rs[3] = 0u;
		rs[4] = 64u; rs[5] = 64u;
		rs[6] = 0u; rs[7] = 0u; rs[8] = (1u << 16) | 4u;
		rs[9] = GHCI_FMT_D32_SFLOAT | (mode << 8) | (2u << 10);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_RESOLVE_IMAGE, 11u, 0u), rs, 10u);
		host_check(host_fault_count == 0u, "CMD_RESOLVE_IMAGE D32 taken");
		check_nan_depths(dst_va, mode, "CMD_RESOLVE_IMAGE D32 Min/Max skips NaN");
	}

	/* The resolve at the end of a pass, without the blitter. */
	v003_start_flat_simple();
	host_set_units((1u << 6) | (1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | 1u);
	for (mode = 1u; mode <= 2u; mode++) {
		poke_nan_depths(src_va);
		memset(&rp, 0, sizeof(rp));
		rp.base.depth_stencil.depth_stencil_va = src_va;
		rp.base.depth_stencil.row_pitch_bytes = 64u;
		rp.base.depth_stencil.format = GHCI_FMT_D32_SFLOAT;
		rp.base.width = 4u; rp.base.height = 1u; rp.base.layers = 1u; rp.base.samples = 4u;
		rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT;
		rp.depth_stencil_resolve.resolve_va = dst_va;
		rp.depth_stencil_resolve.row_pitch_bytes = 64u;
		rp.depth_stencil_resolve.format = GHCI_FMT_D32_SFLOAT;
		rp.depth_stencil_resolve.resolve_modes =
			(mode == 1u) ? GHCI_DS_RESOLVE_MIN : GHCI_DS_RESOLVE_MAX;
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));
		memset(bpa, 0, sizeof(bpa));
		bpa[0] = rp_va;
		bpa[3] = (1u << 16) | 4u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
		host_check(host_fault_count == 0u, "D32 resolve pass taken");
		check_nan_depths(dst_va, mode, "render pass D32 Min/Max resolve skips NaN");
	}

	(void)test_case("v003.resolve_d32_nan", before);
}

/* 10. CMD_RESOLVE_IMAGE of a Y'CbCr format without CAP_SAMPLER_YCBCR. */
static void
test_v003_resolve_ycbcr(void)
{
	uint32_t src_va = 0x00310000u;
	uint32_t dst_va = 0x00320000u;
	uint32_t rs[10] = { 0u };
	uint32_t fmt, cap2;
	int before = host_failures;

	v003_start_flat_simple();
	rs[0] = src_va; rs[2] = dst_va;
	rs[4] = 64u; rs[5] = 64u;
	rs[8] = (1u << 16) | 1u;
	cap2 = host_cap_get(GHCI_CAP_W_EXT_CAP_FEATURE2);
	for (fmt = 0xD0u; fmt <= 0xD5u; fmt++) {
		rs[9] = fmt | (3u << 8) | (2u << 10); /* SAMPLE_ZERO, 4x */
		host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, cap2 & ~GHCI_CAP2_SAMPLER_YCBCR);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_RESOLVE_IMAGE, 11u, 0u), rs, 10u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
			   "Y'CbCr resolve without CAP_SAMPLER_YCBCR -> INVALID_OP");
		host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, cap2);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_RESOLVE_IMAGE, 11u, 0u), rs, 10u);
		host_check(host_fault_count == 0u, "Y'CbCr resolve with CAP_SAMPLER_YCBCR is taken");
	}

	(void)test_case("v003.resolve_ycbcr", before);
}

/* A pass over a 4x4 colour image, of two views when multiview. */
static void
begin_query_pass(int multiview)
{
	uint32_t rp_va = 0x00250000u;
	uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
	GhciRenderPassDescExt rp;

	memset(&rp, 0, sizeof(rp));
	rp.base.colors[0].image_va = 0x00280000u;
	rp.base.colors[0].row_pitch_bytes = 64u;
	rp.base.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
	rp.base.width = 4u;
	rp.base.height = 4u;
	rp.base.layers = 1u;
	rp.base.samples = 1u;
	if (multiview) {
		rp.base.layers = 2u;
		rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT;
		rp.color_layer_stride_bytes[0] = 4096u;
		rp.view_mask = 0x3u;
	}
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 0u, "BEGIN_RENDER_PASS of a query test");
}

static void
query_pass_draw(void)
{
	uint32_t dr[4] = { 3u, 1u, 0u, 0u };

	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
	host_check(host_fault_count == 0u, "DRAW of a query test");
}

static void
end_query_pass(void)
{
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "END_RENDER_PASS of a query test");
}

static void
one_draw_pass(int multiview)
{
	begin_query_pass(multiview);
	query_pass_draw();
	end_query_pass();
}

/*
 * 11. An occlusion query over passes with and without multiview counts all
 * of them: a pass without multiview counts into the query's first slot.
 */
static void
test_v003_query_multiview_mix(void)
{
	/* The passes of a query, 1 = multiview; the two slots' draws. */
	static const struct {
		uint32_t count;
		uint8_t multiview[4];
		uint32_t slot0, slot1;
	} cases[3] = {
		{ 2u, { 0u, 1u }, 2u, 1u },
		{ 3u, { 1u, 0u, 0u }, 3u, 1u },
		{ 4u, { 0u, 1u, 0u, 1u }, 4u, 2u }
	};
	uint32_t qpool = 0x002B0000u;
	uint32_t qa[3] = { qpool, 0u, 0u };
	uint32_t i, p;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);
	host_set_query_val(5u);
	for (i = 0u; i < 3u; i++) {
		host_poke(qpool, 0u);
		host_poke(qpool + 8u, 0u);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u, "BEGIN_QUERY");
		for (p = 0u; p < cases[i].count; p++)
			one_draw_pass(cases[i].multiview[p]);
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u, "END_QUERY");
		host_check(host_peek(qpool) == 5u * cases[i].slot0 &&
			   host_peek(qpool + 8u) == 5u * cases[i].slot1,
			   "query over passes with and without multiview counts all");
	}

	(void)test_case("v003.query_multiview_mix", before);
}

static void
test_v003_query_multiview_no_draw(void)
{
	/*
	 * A query over a pass of views 0 and 1: begun outside the pass or
	 * inside it, after a draw without multiview or not, and with a draw in
	 * the pass or not.
	 */
	static const struct {
		uint8_t inside, plain_draw, mv_draw;
		uint32_t slot0, slot1;
	} cases[4] = {
		{ 0u, 0u, 0u, 0u, 0u },
		{ 1u, 0u, 0u, 0u, 0u },
		{ 0u, 1u, 0u, 1u, 0u },
		{ 1u, 0u, 1u, 1u, 1u }
	};
	uint32_t qpool = 0x002B0000u;
	uint32_t i, k, avail, stride;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);
	host_set_query_val(5u);
	for (avail = 0u; avail < 2u; avail++) {
		stride = avail ? 16u : 8u;
		for (i = 0u; i < 4u; i++) {
			uint32_t qa[3] = { qpool, 0u, avail << 25 };

			for (k = 0u; k < 3u * stride; k += 4u)
				host_poke(qpool + k, 0xFFFFFFFFu);
			if (cases[i].inside)
				begin_query_pass(1);
			host_fault_clear();
			host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
			host_check(host_fault_count == 0u, "BEGIN_QUERY");
			if (!cases[i].inside) {
				if (cases[i].plain_draw)
					one_draw_pass(0);
				begin_query_pass(1);
			}
			if (cases[i].mv_draw)
				query_pass_draw();
			end_query_pass();
			host_fault_clear();
			host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
			host_check(host_fault_count == 0u, "END_QUERY");
			host_check(host_peek(qpool) == 5u * cases[i].slot0 &&
				   host_peek(qpool + 4u) == 0u &&
				   host_peek(qpool + stride) == 5u * cases[i].slot1 &&
				   host_peek(qpool + stride + 4u) == 0u,
				   "one result per view, drawn or not");
			if (avail != 0u)
				host_check(host_peek(qpool + 8u) == 1u &&
					   host_peek(qpool + 12u) == 0u &&
					   host_peek(qpool + 24u) == 1u &&
					   host_peek(qpool + 28u) == 0u,
					   "one availability word per view");
			host_check(host_peek(qpool + 2u * stride) == 0xFFFFFFFFu,
				   "nothing past the last view's slot");
		}
	}

	(void)test_case("v003.query_multiview_no_draw", before);
}
