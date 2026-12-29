/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Host unit test for ikvf_pmem_mmap_subrange() in shim/pmem.c.
 *
 * Verifies that dma_mmap_attrs() always receives the allocation's base CPU
 * address, base DMA address, and full allocation size with vma->vm_pgoff set
 * solely to the page displacement during the call, that vma->vm_pgoff is
 * restored on both success and failure, and that out-of-bounds or unaligned
 * requests are rejected before invoking dma_mmap_attrs().
 */

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#ifndef PAGE_SHIFT
#define PAGE_SHIFT	12U
#endif

#ifndef PAGE_SIZE
#define PAGE_SIZE	(1UL << PAGE_SHIFT)
#endif

typedef uint64_t dma_addr_t;
typedef uint64_t u64;

struct device {
	int dummy;
};

struct vm_area_struct {
	unsigned long vm_pgoff;
};

typedef int (*ikvf_dma_mmap_fn)(struct device *dev, struct vm_area_struct *vma,
				void *cpu_addr, dma_addr_t dma_addr,
				size_t size, unsigned long attrs);

extern int ikvf_pmem_mmap_subrange(struct device *dev,
				   struct vm_area_struct *vma,
				   void *base_cpu,
				   dma_addr_t base_dma,
				   size_t alloc_size,
				   u64 bus_addr,
				   size_t map_bytes,
				   unsigned long attrs,
				   ikvf_dma_mmap_fn map_fn);

/* Recorded arguments captured by fake_dma_mmap(). */
struct fake_mmap_capture {
	unsigned int call_count;
	struct device *dev;
	struct vm_area_struct *vma;
	void *cpu_addr;
	dma_addr_t dma_addr;
	size_t size;
	unsigned long attrs;
	unsigned long seen_pgoff;
	int return_code;
};

static struct fake_mmap_capture g_capture;
static unsigned int g_passed;
static unsigned int g_failed;

static int fake_dma_mmap(struct device *dev, struct vm_area_struct *vma,
			 void *cpu_addr, dma_addr_t dma_addr,
			 size_t size, unsigned long attrs);
static void reset_capture(int return_code);
static void check(const char *name, int condition);

/* Records every argument supplied by ikvf_pmem_mmap_subrange(). */
static int
fake_dma_mmap(
	struct device *dev,
	struct vm_area_struct *vma,
	void *cpu_addr,
	dma_addr_t dma_addr,
	size_t size,
	unsigned long attrs)
{
	g_capture.call_count++;
	g_capture.dev = dev;
	g_capture.vma = vma;
	g_capture.cpu_addr = cpu_addr;
	g_capture.dma_addr = dma_addr;
	g_capture.size = size;
	g_capture.attrs = attrs;
	g_capture.seen_pgoff = vma->vm_pgoff;

	return g_capture.return_code;
}

/* Clears the capture state and sets the synthetic return code. */
static void
reset_capture(
	int return_code)
{
	memset(&g_capture, 0, sizeof(g_capture));
	g_capture.return_code = return_code;
}

/* Prints one pass/fail line and updates test counters. */
static void
check(
	const char *name,
	int condition)
{
	if (condition != 0) {
		g_passed++;
		printf("pmem-mmap: PASS %s\n", name);
	} else {
		g_failed++;
		printf("pmem-mmap: FAIL %s\n", name);
	}
}

/* Runs all subrange mmap calculation and boundary checks. */
int
main(void)
{
	struct device dev;
	struct vm_area_struct vma;
	uint8_t backing[8U * PAGE_SIZE];
	void *base_cpu;
	dma_addr_t base_dma;
	size_t alloc_size;
	unsigned long token_pgoff;
	int rc;

	dev.dummy = 1;
	base_cpu = backing;
	base_dma = 0x80100000ULL;
	alloc_size = sizeof(backing);
	token_pgoff = 0x12345UL;

	/* Case 1: full mapping from displacement 0 with token offset restored. */
	reset_capture(0);
	vma.vm_pgoff = token_pgoff;
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma, alloc_size, 0x55UL, fake_dma_mmap);
	check("full_mapping_rc", rc == 0);
	check("full_mapping_called_once", g_capture.call_count == 1U);
	check("full_mapping_base_cpu", g_capture.cpu_addr == base_cpu);
	check("full_mapping_base_dma", g_capture.dma_addr == base_dma);
	check("full_mapping_full_size", g_capture.size == alloc_size);
	check("full_mapping_pgoff_zero", g_capture.seen_pgoff == 0UL);
	check("full_mapping_attrs", g_capture.attrs == 0x55UL);
	check("full_mapping_pgoff_restored", vma.vm_pgoff == token_pgoff);

	/*
	 * Case 2: subrange starting at page 3 for 2 pages.
	 * Base CPU/DMA addresses and full allocation size must NOT be shifted;
	 * only vma->vm_pgoff carries the page displacement (3).
	 */
	reset_capture(0);
	vma.vm_pgoff = 0x99999UL;
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma + 3ULL * PAGE_SIZE,
				     2U * PAGE_SIZE, 0UL, fake_dma_mmap);
	check("subrange_rc", rc == 0);
	check("subrange_called_once", g_capture.call_count == 1U);
	check("subrange_base_cpu_unshifted", g_capture.cpu_addr == base_cpu);
	check("subrange_base_dma_unshifted", g_capture.dma_addr == base_dma);
	check("subrange_full_size_unshifted", g_capture.size == alloc_size);
	check("subrange_pgoff_equals_3", g_capture.seen_pgoff == 3UL);
	check("subrange_pgoff_restored", vma.vm_pgoff == 0x99999UL);

	/* Case 3: failure from dma_mmap_attrs() still restores vm_pgoff. */
	reset_capture(-ENXIO);
	vma.vm_pgoff = 0x54321UL;
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma + 5ULL * PAGE_SIZE,
				     3U * PAGE_SIZE, 0UL, fake_dma_mmap);
	check("failure_propagates_enxio", rc == -ENXIO);
	check("failure_pgoff_seen_5", g_capture.seen_pgoff == 5UL);
	check("failure_pgoff_restored", vma.vm_pgoff == 0x54321UL);

	/* Case 4: displacement not page-aligned is rejected without calling mapper. */
	reset_capture(0);
	vma.vm_pgoff = token_pgoff;
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma + 128ULL, PAGE_SIZE, 0UL, fake_dma_mmap);
	check("unaligned_displacement_einval", rc == -EINVAL && g_capture.call_count == 0U);
	check("unaligned_displacement_pgoff_unchanged", vma.vm_pgoff == token_pgoff);

	/* Case 5: map_bytes not page-aligned is rejected. */
	reset_capture(0);
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma, PAGE_SIZE + 1U, 0UL, fake_dma_mmap);
	check("unaligned_length_einval", rc == -EINVAL && g_capture.call_count == 0U);

	/* Case 6: bus_addr before base_dma is rejected. */
	reset_capture(0);
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma - PAGE_SIZE, PAGE_SIZE, 0UL, fake_dma_mmap);
	check("before_base_einval", rc == -EINVAL && g_capture.call_count == 0U);

	/* Case 7: subrange extending past allocation end is rejected. */
	reset_capture(0);
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma + 6ULL * PAGE_SIZE,
				     3U * PAGE_SIZE, 0UL, fake_dma_mmap);
	check("past_end_einval", rc == -EINVAL && g_capture.call_count == 0U);

	/* Case 8: displacement equal to alloc_size is rejected. */
	reset_capture(0);
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma + alloc_size, PAGE_SIZE, 0UL, fake_dma_mmap);
	check("at_end_einval", rc == -EINVAL && g_capture.call_count == 0U);

	/* Case 9: zero size or NULL pointers are rejected. */
	reset_capture(0);
	rc = ikvf_pmem_mmap_subrange(&dev, &vma, base_cpu, base_dma, alloc_size,
				     base_dma, 0U, 0UL, fake_dma_mmap);
	check("zero_map_bytes_einval", rc == -EINVAL && g_capture.call_count == 0U);

	reset_capture(0);
	rc = ikvf_pmem_mmap_subrange(NULL, &vma, base_cpu, base_dma, alloc_size,
				     base_dma, PAGE_SIZE, 0UL, fake_dma_mmap);
	check("null_dev_einval", rc == -EINVAL && g_capture.call_count == 0U);

	printf("pmem-mmap: total=%u passed=%u failed=%u\n",
	       g_passed + g_failed, g_passed, g_failed);

	if (g_failed != 0U)
		return 1;

	return 0;
}
