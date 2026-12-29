// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * test_ghci_pm_calc.c: host unit tests for ghci_pm_calc.h (span splitting,
 * 4 GiB boundary handling, single-page and fully-scattered runs, zero length,
 * and overflow/alignment validation).
 */

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "ghci_pm_calc.h"

static unsigned long g_checks;
static unsigned long g_fails;

#define CHECK(cond) do { \
	g_checks++; \
	if (!(cond)) { \
		fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
		g_fails++; \
	} \
} while (0)

static void verify_invariants(const struct ghci_pm_copy_op *ops, size_t n,
			      uint64_t expected_total, uint32_t max_chunk)
{
	uint64_t sum = 0u;
	size_t i;

	for (i = 0u; i < n; i++) {
		uint64_t s_hi;
		uint64_t d_hi;

		CHECK(ops[i].len > 0u);
		CHECK(ops[i].len <= max_chunk);
		CHECK((ops[i].len % GHCI_PM_COPY_ALIGN) == 0u);
		CHECK((ops[i].src % GHCI_PM_COPY_ALIGN) == 0u);
		CHECK((ops[i].dst % GHCI_PM_COPY_ALIGN) == 0u);

		/* Neither side may cross a 4 GiB boundary. */
		s_hi = (ops[i].src + (uint64_t)ops[i].len - 1ULL) >> 32;
		d_hi = (ops[i].dst + (uint64_t)ops[i].len - 1ULL) >> 32;
		CHECK(s_hi == (ops[i].src >> 32));
		CHECK(d_hi == (ops[i].dst >> 32));
		sum += ops[i].len;
	}
	CHECK(sum == expected_total);
}

static void test_zero_bytes(void)
{
	struct ghci_pm_span src = { 0x100000ULL, 4096u };
	struct ghci_pm_span dst = { 0x200000ULL, 4096u };
	struct ghci_pm_copy_op ops[4];
	size_t n = 99u;

	CHECK(ghci_pm_plan_copies(&src, 1u, &dst, 1u, 0u, 4096u, ops, 4u, &n) == 0);
	CHECK(n == 0u);

	/* Zero bytes with NULL spans is also valid. */
	n = 99u;
	CHECK(ghci_pm_plan_copies(NULL, 0u, NULL, 0u, 0u, 4096u, NULL, 0u, &n) == 0);
	CHECK(n == 0u);
}

static void test_single_page(void)
{
	struct ghci_pm_span src = { 0x80000000ULL, 4096u };
	struct ghci_pm_span dst = { 0x20000000ULL, 4096u };
	struct ghci_pm_copy_op ops[4];
	size_t n = 0u;

	CHECK(ghci_pm_plan_copies(&src, 1u, &dst, 1u, 4096u,
				  16u << 20, ops, 4u, &n) == 0);
	CHECK(n == 1u);
	CHECK(ops[0].src == 0x80000000ULL);
	CHECK(ops[0].dst == 0x20000000ULL);
	CHECK(ops[0].len == 4096u);
	verify_invariants(ops, n, 4096u, 16u << 20);
}

static void test_range_boundaries(void)
{
	/* Unaligned span boundaries between src (3, 5, 4 pages) and dst (4, 2, 6 pages). */
	struct ghci_pm_span src[4] = {
		{ 0x10000000ULL, 0u },		/* zero-length span skipped */
		{ 0x10000000ULL, 3u * 4096u },
		{ 0x10020000ULL, 5u * 4096u },
		{ 0x10050000ULL, 4u * 4096u },
	};
	struct ghci_pm_span dst[3] = {
		{ 0x40000000ULL, 4u * 4096u },
		{ 0x50000000ULL, 2u * 4096u },
		{ 0x60000000ULL, 6u * 4096u },
	};
	struct ghci_pm_copy_op ops[16];
	size_t n = 0u;

	CHECK(ghci_pm_plan_copies(src, 4u, dst, 3u, 12u * 4096u,
				  16u << 20, ops, 16u, &n) == 0);
	CHECK(n == 5u);
	CHECK(ops[0].src == 0x10000000ULL && ops[0].dst == 0x40000000ULL &&
	      ops[0].len == 3u * 4096u);
	CHECK(ops[1].src == 0x10020000ULL && ops[1].dst == 0x40003000ULL &&
	      ops[1].len == 1u * 4096u);
	CHECK(ops[2].src == 0x10021000ULL && ops[2].dst == 0x50000000ULL &&
	      ops[2].len == 2u * 4096u);
	CHECK(ops[3].src == 0x10023000ULL && ops[3].dst == 0x60000000ULL &&
	      ops[3].len == 2u * 4096u);
	CHECK(ops[4].src == 0x10050000ULL && ops[4].dst == 0x60002000ULL &&
	      ops[4].len == 4u * 4096u);
	verify_invariants(ops, n, 12u * 4096u, 16u << 20);
}

static void test_4gib_boundaries(void)
{
	/* Both src and dst cross 4 GiB at different offsets. */
	struct ghci_pm_span src = { 0x00000000ffffd000ULL, 6u * 4096u };
	struct ghci_pm_span dst = { 0x00000001ffffb000ULL, 6u * 4096u };
	struct ghci_pm_copy_op ops[8];
	size_t n = 0u;

	CHECK(ghci_pm_plan_copies(&src, 1u, &dst, 1u, 6u * 4096u,
				  16u << 20, ops, 8u, &n) == 0);
	/* Splits at +3 pages (src hits 4G) and +5 pages (dst hits 8G). */
	CHECK(n == 3u);
	CHECK(ops[0].src == 0x00000000ffffd000ULL &&
	      ops[0].dst == 0x00000001ffffb000ULL &&
	      ops[0].len == 3u * 4096u);
	CHECK(ops[1].src == 0x0000000100000000ULL &&
	      ops[1].dst == 0x00000001ffffe000ULL &&
	      ops[1].len == 2u * 4096u);
	CHECK(ops[2].src == 0x0000000100002000ULL &&
	      ops[2].dst == 0x0000000200000000ULL &&
	      ops[2].len == 1u * 4096u);
	verify_invariants(ops, n, 6u * 4096u, 16u << 20);

	/* Span ending cleanly at the very top of 64-bit address space. */
	{
		struct ghci_pm_span hi_src = { 0xffffffffffffe000ULL, 2u * 4096u };
		struct ghci_pm_span hi_dst = { 0x0000000400000000ULL, 2u * 4096u };

		n = 0u;
		CHECK(ghci_pm_plan_copies(&hi_src, 1u, &hi_dst, 1u,
					  2u * 4096u, 16u << 20,
					  ops, 8u, &n) == 0);
		CHECK(n == 1u);
		CHECK(ops[0].src == 0xffffffffffffe000ULL);
		CHECK(ops[0].len == 2u * 4096u);
		verify_invariants(ops, n, 2u * 4096u, 16u << 20);
	}
}

static void test_max_chunk_split(void)
{
	struct ghci_pm_span src = { 0x100000000ULL, 64u << 20 };
	struct ghci_pm_span dst = { 0x200000000ULL, 64u << 20 };
	struct ghci_pm_copy_op ops[8];
	size_t n = 0u;

	CHECK(ghci_pm_plan_copies(&src, 1u, &dst, 1u, 64u << 20,
				  16u << 20, ops, 8u, &n) == 0);
	CHECK(n == 4u);
	verify_invariants(ops, n, 64u << 20, 16u << 20);

	/* Buffer too small reports -ENOSPC with exact required count. */
	n = 0u;
	CHECK(ghci_pm_plan_copies(&src, 1u, &dst, 1u, 64u << 20,
				  16u << 20, ops, 2u, &n) == -ENOSPC);
	CHECK(n == 4u);
}

static void test_all_single_page_scatter(void)
{
	enum { PAGES = 512 };
	struct ghci_pm_span vram = { 0x0000000800000000ULL, PAGES * 4096ULL };
	struct ghci_pm_span host[PAGES];
	struct ghci_pm_copy_op ops[PAGES];
	size_t n = 0u;
	size_t i;

	for (i = 0u; i < PAGES; i++) {
		/* Non-contiguous pages spaced by 64 KiB, crossing 4 GiB mid-way. */
		host[i].addr = 0x00000000ff000000ULL + (uint64_t)i * 65536ULL;
		host[i].len = 4096u;
	}

	CHECK(ghci_pm_plan_copies(&vram, 1u, host, PAGES,
				  PAGES * 4096ULL, 16u << 20,
				  ops, PAGES, &n) == 0);
	CHECK(n == PAGES);
	verify_invariants(ops, n, PAGES * 4096ULL, 16u << 20);
	for (i = 0u; i < PAGES; i++) {
		CHECK(ops[i].src == vram.addr + (uint64_t)i * 4096ULL);
		CHECK(ops[i].dst == host[i].addr);
		CHECK(ops[i].len == 4096u);
	}
}

static void test_invalid_inputs(void)
{
	struct ghci_pm_span ok = { 0x1000u, 4096u };
	struct ghci_pm_span bad_align = { 0x1002u, 4096u };
	struct ghci_pm_span bad_len = { 0x1000u, 4098u };
	struct ghci_pm_span wrap = { 0xfffffffffffff000ULL, 8192u };
	size_t n = 0u;

	CHECK(ghci_pm_plan_copies(&ok, 1u, &ok, 1u, 4096u, 0u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&ok, 1u, &ok, 1u, 4096u, 6u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&ok, 1u, &ok, 1u, 4098u, 4096u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&bad_align, 1u, &ok, 1u, 4096u, 4096u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&bad_len, 1u, &ok, 1u, 4096u, 4096u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&wrap, 1u, &ok, 1u, 4096u, 4096u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&ok, 1u, &ok, 1u, 8192u, 4096u, NULL, 0u, &n) == -EINVAL);
	CHECK(ghci_pm_plan_copies(&ok, 1u, &ok, 1u, 4096u, 4096u, NULL, 0u, NULL) == -EINVAL);
}

static void test_vram_node_classification(void)
{
	static const unsigned long nodes[] = {
		GHCI_VRAM_NODE_FW,
		GHCI_VRAM_NODE_BO,
		GHCI_VRAM_NODE_PT,
		GHCI_VRAM_NODE_BO,
		GHCI_VRAM_NODE_PT,
		0u,
	};
	size_t bo_count;
	size_t i;

	CHECK(!ghci_vram_node_needs_backup(0u));
	CHECK(!ghci_vram_node_needs_backup(GHCI_VRAM_NODE_FW));
	CHECK(ghci_vram_node_needs_backup(GHCI_VRAM_NODE_BO));
	CHECK(!ghci_vram_node_needs_backup(GHCI_VRAM_NODE_PT));
	CHECK(!ghci_vram_node_needs_backup(99u));

	bo_count = 0u;
	for (i = 0u; i < sizeof(nodes) / sizeof(nodes[0]); i++) {
		if (ghci_vram_node_needs_backup(nodes[i])) {
			CHECK(nodes[i] == GHCI_VRAM_NODE_BO);
			bo_count++;
		}
	}
	CHECK(bo_count == 2u);
}

int main(void)
{
	test_zero_bytes();
	test_single_page();
	test_range_boundaries();
	test_4gib_boundaries();
	test_max_chunk_split();
	test_all_single_page_scatter();
	test_invalid_inputs();
	test_vram_node_classification();

	if (g_fails != 0u) {
		fprintf(stderr, "test_ghci_pm_calc: FAILED (%lu/%lu checks failed)\n",
			g_fails, g_checks);
		return 1;
	}

	printf("test_ghci_pm_calc: ALL PASSED (%lu checks)\n", g_checks);
	return 0;
}
