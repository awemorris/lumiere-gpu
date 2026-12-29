/* SPDX-License-Identifier: Zlib */
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_pm_calc.h: pure C11 address-span splitting helper for VRAM backup and
 * restore transfers via CMD_COPY_BUFFER.
 *
 * Each generated copy operation is bounded to:
 *  - a single contiguous source span and a single contiguous destination span,
 *  - at most max_chunk bytes,
 *  - a single 4 GiB address region on both source and destination (never
 *    crossing a 4 GiB boundary or wrapping uint64_t).
 */

#ifndef GHCI_PM_CALC_H
#define GHCI_PM_CALC_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/stddef.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#endif

#define GHCI_PM_4G_BOUNDARY	0x100000000ULL
#define GHCI_PM_COPY_ALIGN	4u

/*
 * Node kinds stored in drm_mm_node.color for the local VRAM allocator.
 * Zero is left unassigned so untagged nodes are never treated as user BOs.
 */
enum ghci_vram_node_kind {
	GHCI_VRAM_NODE_FW = 1u,
	GHCI_VRAM_NODE_BO = 2u,
	GHCI_VRAM_NODE_PT = 3u,
};

/* Reports whether a VRAM allocator node belongs to a user BO to back up. */
static inline bool ghci_vram_node_needs_backup(unsigned long color)
{
	return color == GHCI_VRAM_NODE_BO;
}

struct ghci_pm_span {
	uint64_t addr;
	uint64_t len;
};

struct ghci_pm_copy_op {
	uint64_t src;
	uint64_t dst;
	uint32_t len;
};

struct ghci_pm_copy_iter {
	const struct ghci_pm_span *src_spans;
	size_t num_src;
	size_t src_idx;
	uint64_t src_off;

	const struct ghci_pm_span *dst_spans;
	size_t num_dst;
	size_t dst_idx;
	uint64_t dst_off;

	uint64_t remaining;
	uint32_t max_chunk;
};

static inline bool ghci_pm_span_valid(const struct ghci_pm_span *sp)
{
	if (sp->len == 0u)
		return true;
	if ((sp->addr % GHCI_PM_COPY_ALIGN) != 0u ||
	    (sp->len % GHCI_PM_COPY_ALIGN) != 0u)
		return false;
	if (sp->addr > (~(uint64_t)0) - sp->len + 1ULL)
		return false;
	return true;
}

/*
 * Initializes a streaming copy iterator over source and destination spans.
 * Validates alignment, max_chunk, and 64-bit overflow across covered bytes.
 * Returns 0 on success or -EINVAL on invalid input.
 */
static inline int
ghci_pm_copy_iter_init(struct ghci_pm_copy_iter *it,
		       const struct ghci_pm_span *src_spans, size_t num_src,
		       const struct ghci_pm_span *dst_spans, size_t num_dst,
		       uint64_t total_bytes, uint32_t max_chunk)
{
	uint64_t src_sum;
	uint64_t dst_sum;
	size_t i;

	if (it == NULL)
		return -EINVAL;
	if (max_chunk == 0u || (max_chunk % GHCI_PM_COPY_ALIGN) != 0u)
		return -EINVAL;
	if ((total_bytes % GHCI_PM_COPY_ALIGN) != 0u)
		return -EINVAL;
	if (total_bytes > 0u &&
	    (src_spans == NULL || num_src == 0u ||
	     dst_spans == NULL || num_dst == 0u))
		return -EINVAL;

	src_sum = 0u;
	for (i = 0u; i < num_src; i++) {
		if (!ghci_pm_span_valid(&src_spans[i]))
			return -EINVAL;
		if (src_sum < total_bytes) {
			uint64_t add = src_spans[i].len;

			if (add > total_bytes - src_sum)
				add = total_bytes - src_sum;
			src_sum += add;
		}
	}
	if (src_sum < total_bytes)
		return -EINVAL;

	dst_sum = 0u;
	for (i = 0u; i < num_dst; i++) {
		if (!ghci_pm_span_valid(&dst_spans[i]))
			return -EINVAL;
		if (dst_sum < total_bytes) {
			uint64_t add = dst_spans[i].len;

			if (add > total_bytes - dst_sum)
				add = total_bytes - dst_sum;
			dst_sum += add;
		}
	}
	if (dst_sum < total_bytes)
		return -EINVAL;

	it->src_spans = src_spans;
	it->num_src = num_src;
	it->src_idx = 0u;
	it->src_off = 0u;
	it->dst_spans = dst_spans;
	it->num_dst = num_dst;
	it->dst_idx = 0u;
	it->dst_off = 0u;
	it->remaining = total_bytes;
	it->max_chunk = max_chunk;
	return 0;
}

/*
 * Advances the iterator by one copy operation.
 * Returns true and writes *op if another operation remains, or false when done.
 */
static inline bool ghci_pm_copy_next(struct ghci_pm_copy_iter *it,
				     struct ghci_pm_copy_op *op)
{
	uint64_t src_addr;
	uint64_t dst_addr;
	uint64_t src_avail;
	uint64_t dst_avail;
	uint64_t rem_src_4g;
	uint64_t rem_dst_4g;
	uint64_t step;

	if (it == NULL || op == NULL || it->remaining == 0u)
		return false;

	while (it->src_idx < it->num_src &&
	       it->src_off >= it->src_spans[it->src_idx].len) {
		it->src_idx++;
		it->src_off = 0u;
	}
	while (it->dst_idx < it->num_dst &&
	       it->dst_off >= it->dst_spans[it->dst_idx].len) {
		it->dst_idx++;
		it->dst_off = 0u;
	}

	if (it->src_idx >= it->num_src || it->dst_idx >= it->num_dst)
		return false;

	src_addr = it->src_spans[it->src_idx].addr + it->src_off;
	dst_addr = it->dst_spans[it->dst_idx].addr + it->dst_off;
	src_avail = it->src_spans[it->src_idx].len - it->src_off;
	dst_avail = it->dst_spans[it->dst_idx].len - it->dst_off;

	rem_src_4g = GHCI_PM_4G_BOUNDARY -
		     (src_addr & (GHCI_PM_4G_BOUNDARY - 1ULL));
	rem_dst_4g = GHCI_PM_4G_BOUNDARY -
		     (dst_addr & (GHCI_PM_4G_BOUNDARY - 1ULL));

	step = it->remaining;
	if (step > (uint64_t)it->max_chunk)
		step = (uint64_t)it->max_chunk;
	if (step > src_avail)
		step = src_avail;
	if (step > dst_avail)
		step = dst_avail;
	if (step > rem_src_4g)
		step = rem_src_4g;
	if (step > rem_dst_4g)
		step = rem_dst_4g;

	op->src = src_addr;
	op->dst = dst_addr;
	op->len = (uint32_t)step;

	it->src_off += step;
	it->dst_off += step;
	it->remaining -= step;
	return true;
}

/*
 * Plans all copy operations into ops[0..max_ops-1], or counts them when
 * ops == NULL. Returns 0, -EINVAL, or -ENOSPC (with *out_count set to total).
 */
static inline int
ghci_pm_plan_copies(const struct ghci_pm_span *src_spans, size_t num_src,
		    const struct ghci_pm_span *dst_spans, size_t num_dst,
		    uint64_t total_bytes, uint32_t max_chunk,
		    struct ghci_pm_copy_op *ops, size_t max_ops,
		    size_t *out_count)
{
	struct ghci_pm_copy_iter it;
	struct ghci_pm_copy_op op;
	size_t count;
	int ret;

	if (out_count == NULL)
		return -EINVAL;

	ret = ghci_pm_copy_iter_init(&it, src_spans, num_src,
				     dst_spans, num_dst,
				     total_bytes, max_chunk);
	if (ret < 0)
		return ret;

	count = 0u;
	while (ghci_pm_copy_next(&it, &op)) {
		if (ops != NULL && count < max_ops)
			ops[count] = op;
		count++;
	}

	*out_count = count;
	if (ops != NULL && count > max_ops)
		return -ENOSPC;
	return 0;
}

#endif /* GHCI_PM_CALC_H */
