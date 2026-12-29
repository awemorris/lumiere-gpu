/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * DMA-coherent physical memory allocation, bus-to-kernel address translation,
 * subrange mmap argument calculation, and post-unbind abandonment tracking.
 */

#ifdef IKVF_PMEM_MMAP_HOST_TEST

#include <errno.h>
#include <stddef.h>
#include <stdint.h>

#ifndef PAGE_SHIFT
#define PAGE_SHIFT	12U
#endif

#ifndef PAGE_SIZE
#define PAGE_SIZE	(1UL << PAGE_SHIFT)
#endif

typedef uint64_t dma_addr_t;
typedef uint64_t u64;

struct device;

/* Minimal VMA stub carrying only the vm_pgoff field used by the helper. */
struct vm_area_struct {
	unsigned long vm_pgoff;
};

typedef int (*ikvf_dma_mmap_fn)(struct device *dev, struct vm_area_struct *vma,
				void *cpu_addr, dma_addr_t dma_addr,
				size_t size, unsigned long attrs);

int ikvf_pmem_mmap_subrange(struct device *dev, struct vm_area_struct *vma,
			    void *base_cpu, dma_addr_t base_dma,
			    size_t alloc_size, u64 bus_addr,
			    size_t map_bytes, unsigned long attrs,
			    ikvf_dma_mmap_fn map_fn);

#else /* !IKVF_PMEM_MMAP_HOST_TEST */

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/gfp.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/printk.h>
#include <linux/rbtree.h>
#include <linux/rwsem.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#include "ikvf-abi.h"
#include "internal.h"

/*
 * One active DMA-coherent physical memory allocation tracked in the bus
 * address red-black tree.
 *
 * Allocated on ikvf_kern_pmem_alloc_limited() and freed on
 * ikvf_kern_pmem_free().  Protected by ikvf_pmem_tree_lock.
 */
struct ikvf_pmem_entry {
	struct rb_node node;
	dma_addr_t bus_addr;
	void *cpu_addr;
	size_t alloc_size;
	size_t requested_size;
	unsigned long attrs;
};

/*
 * Coordinates DMA API calls against post-unbind abandonment.
 *
 * Allocation, release, and dma_mmap_attrs() hold the read lock;
 * ikvf_pmem_abandon() holds the write lock so no DMA API call remains in
 * flight when it returns.  Lock order is mmap_lock -> ikvf_pmem_rwsem ->
 * fs_reclaim; reclaim paths never take mmap_lock or ikvf_pmem_rwsem.
 */
static DECLARE_RWSEM(ikvf_pmem_rwsem);

/*
 * Innermost spinlock protecting the allocation tree, live count, abandonment
 * flag, and leak totals.  Never held across sleeping or DMA API calls.
 */
static DEFINE_SPINLOCK(ikvf_pmem_tree_lock);

/* Red-black tree of live allocations ordered by bus_addr; protected by ikvf_pmem_tree_lock. */
static struct rb_root ikvf_pmem_tree = RB_ROOT;

/* Number of entries currently in ikvf_pmem_tree; protected by ikvf_pmem_tree_lock. */
static unsigned long ikvf_pmem_live_count;

/* Set once by ikvf_pmem_abandon() to stop all future DMA API calls; protected by ikvf_pmem_tree_lock. */
static bool ikvf_pmem_abandoned;

/* Count of allocations leaked without dma_free_attrs() after abandon; protected by ikvf_pmem_tree_lock. */
static unsigned long ikvf_pmem_leaked_count;

/* Total bytes leaked without dma_free_attrs() after abandon; protected by ikvf_pmem_tree_lock. */
static size_t ikvf_pmem_leaked_bytes;

static struct ikvf_pmem_entry *ikvf_pmem_find_exact_locked(dma_addr_t bus_addr);
static struct ikvf_pmem_entry *ikvf_pmem_find_containing_locked(u64 bus_addr);
static int ikvf_pmem_insert_locked(struct ikvf_pmem_entry *entry);
static bool ikvf_pmem_is_power_of_two(size_t value);
static bool ikvf_pmem_check_constraints(dma_addr_t bus_addr, size_t alloc_size,
					size_t alignment, u64 max_address,
					size_t boundary);

#endif /* !IKVF_PMEM_MMAP_HOST_TEST */

/*
 * Maps a page-aligned subrange of one DMA allocation into vma by passing the
 * allocation's base CPU and bus addresses and full size to map_fn while
 * temporarily setting vma->vm_pgoff to the page displacement.
 *
 * Restores vma->vm_pgoff before returning on both success and failure so a
 * caller's token offset is never disturbed and IOMMU page tables always look
 * up the allocation from its base address.
 */
int
ikvf_pmem_mmap_subrange(
	struct device *dev,
	struct vm_area_struct *vma,
	void *base_cpu,
	dma_addr_t base_dma,
	size_t alloc_size,
	u64 bus_addr,
	size_t map_bytes,
	unsigned long attrs,
	ikvf_dma_mmap_fn map_fn)
{
	unsigned long saved_pgoff;
	u64 displacement;
	int result;

	/* Rejects missing device, VMA, backing, or mapper pointers. */
	if (dev == NULL || vma == NULL || base_cpu == NULL || map_fn == NULL)
		return -EINVAL;

	/* Rejects empty allocations, empty mappings, or unaligned lengths. */
	if (alloc_size == 0U || map_bytes == 0U)
		return -EINVAL;

	if ((map_bytes & (PAGE_SIZE - 1UL)) != 0UL)
		return -EINVAL;

	/* Rejects addresses preceding the allocation's base bus address. */
	if (bus_addr < (u64)base_dma)
		return -EINVAL;

	/* Rejects sub-page displacements or subranges extending past the allocation. */
	displacement = bus_addr - (u64)base_dma;
	if ((displacement & (u64)(PAGE_SIZE - 1UL)) != 0ULL)
		return -EINVAL;

	if (displacement > (u64)alloc_size)
		return -EINVAL;

	if ((u64)map_bytes > (u64)alloc_size - displacement)
		return -EINVAL;

	/* Sets vm_pgoff to the page displacement only for the duration of map_fn. */
	saved_pgoff = vma->vm_pgoff;
	vma->vm_pgoff = (unsigned long)(displacement >> PAGE_SHIFT);

	/* Invokes dma_mmap_attrs() with base addresses and full allocation size. */
	result = map_fn(dev, vma, base_cpu, base_dma, alloc_size, attrs);

	/* Restores the caller's original token page offset unconditionally. */
	vma->vm_pgoff = saved_pgoff;

	/* Propagates mapping failures from dma_mmap_attrs(). */
	if (result != 0)
		return result;

	/* Succeeded: the requested subrange is mapped into vma. */
	return 0;
}

#ifndef IKVF_PMEM_MMAP_HOST_TEST

/*
 * Allocates one contiguous DMA-coherent physical memory run bounded by
 * alignment, max_address, and optional power-of-two boundary.
 *
 * Returns 0 on success or positive errno (EINVAL, ENODEV, ENOMEM).
 */
int
ikvf_kern_pmem_alloc_limited(
	ikvf_size size,
	ikvf_size alignment,
	ikvf_u64 max_address,
	ikvf_size boundary,
	struct ikvf_kern_pmem *run)
{
	struct ikvf_pmem_entry *entry;
	struct device *dev;
	void *cpu_addr;
	dma_addr_t bus_addr;
	size_t alloc_size;
	unsigned long attrs;
	unsigned long flags;
	bool abandoned;
	bool valid;
	int insert_error;

	/* Rejects missing destination or zero-byte requests. */
	if (run == NULL || size == 0U)
		return EINVAL;

	/* Clears output before any failure can return. */
	run->paddr = 0U;
	run->size = 0U;

	/* Validates optional alignment and boundary as powers of two. */
	if (alignment != 0U) {
		valid = ikvf_pmem_is_power_of_two((size_t)alignment);
		if (!valid)
			return EINVAL;
	}

	if (boundary != 0U) {
		valid = ikvf_pmem_is_power_of_two((size_t)boundary);
		if (!valid)
			return EINVAL;
	}

	/* Rounds the backing size up to whole pages without overflow. */
	if ((size_t)size > SIZE_MAX - (PAGE_SIZE - 1UL))
		return ENOMEM;
	alloc_size = PAGE_ALIGN((size_t)size);

	/* Guards the DMA allocation against concurrent post-unbind abandonment. */
	down_read(&ikvf_pmem_rwsem);

	/* Refuses new allocations once the device's DMA state has been abandoned. */
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	abandoned = ikvf_pmem_abandoned;

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	if (abandoned) {
		up_read(&ikvf_pmem_rwsem);
		return ENODEV;
	}

	/* Resolves the attached DMA device; fails when no device is registered. */
	dev = ikvf_driver_device();
	if (dev == NULL) {
		up_read(&ikvf_pmem_rwsem);
		return ENODEV;
	}

	/* Allocates tracking metadata without invoking the OOM killer. */
	entry = kzalloc(sizeof(*entry),
			GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL);
	if (entry == NULL) {
		up_read(&ikvf_pmem_rwsem);
		return ENOMEM;
	}

	/* Requests contiguous coherent memory via the DMA API without OOM kill. */
	attrs = 0UL;
	bus_addr = 0;
	cpu_addr = dma_alloc_attrs(dev,
				   alloc_size,
				   &bus_addr,
				   GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL,
				   attrs);
	if (cpu_addr == NULL) {
		kfree(entry);
		up_read(&ikvf_pmem_rwsem);
		return ENOMEM;
	}

	/* Rejects and immediately frees runs that violate caller placement limits. */
	valid = ikvf_pmem_check_constraints(bus_addr,
					    alloc_size,
					    (size_t)alignment,
					    (u64)max_address,
					    (size_t)boundary);
	if (!valid) {
		dma_free_attrs(dev, alloc_size, cpu_addr, bus_addr, attrs);
		kfree(entry);
		up_read(&ikvf_pmem_rwsem);
		return ENOMEM;
	}

	/* Records the allocation in the bus-address tree under the tree spinlock. */
	entry->bus_addr = bus_addr;
	entry->cpu_addr = cpu_addr;
	entry->alloc_size = alloc_size;
	entry->requested_size = (size_t)size;
	entry->attrs = attrs;

	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	insert_error = ikvf_pmem_insert_locked(entry);
	if (insert_error == 0)
		ikvf_pmem_live_count++;

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	/* Releases the allocation if its bus range collided with a live entry. */
	if (insert_error != 0) {
		dma_free_attrs(dev, alloc_size, cpu_addr, bus_addr, attrs);
		kfree(entry);
		up_read(&ikvf_pmem_rwsem);
		return insert_error;
	}

	up_read(&ikvf_pmem_rwsem);

	/* Publishes the bus address and requested size to the mirrored driver. */
	run->paddr = (ikvf_uptr)bus_addr;
	run->size = size;

	/* Succeeded: caller owns the contiguous DMA run until ikvf_kern_pmem_free(). */
	return 0;
}

/*
 * Releases a DMA-coherent physical memory run previously allocated by
 * ikvf_kern_pmem_alloc_limited().
 *
 * After ikvf_pmem_abandon(), removes only the tracking record and deliberately
 * skips dma_free_attrs() so an unbound device's cleared DMA ops are never
 * invoked.
 */
int
ikvf_kern_pmem_free(
	struct ikvf_kern_pmem *run)
{
	struct ikvf_pmem_entry *entry;
	struct device *dev;
	unsigned long flags;
	unsigned long remaining;
	unsigned long leaked_count;
	size_t leaked_bytes;
	bool abandoned;

	/* Rejects a missing run descriptor and treats an empty run as a no-op. */
	if (run == NULL)
		return EINVAL;

	if (run->size == 0U)
		return 0;

	/* Holds the read lock across lookup and dma_free_attrs() to block abandon. */
	down_read(&ikvf_pmem_rwsem);

	entry = NULL;
	abandoned = false;
	remaining = 0UL;
	leaked_count = 0UL;
	leaked_bytes = 0U;

	/* Detaches the exact bus-address entry from the tracking tree. */
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	entry = ikvf_pmem_find_exact_locked((dma_addr_t)run->paddr);
	if (entry != NULL) {
		rb_erase(&entry->node, &ikvf_pmem_tree);
		ikvf_pmem_live_count--;
		abandoned = ikvf_pmem_abandoned;
		if (abandoned) {
			ikvf_pmem_leaked_count++;
			ikvf_pmem_leaked_bytes += entry->alloc_size;
			remaining = ikvf_pmem_live_count;
			leaked_count = ikvf_pmem_leaked_count;
			leaked_bytes = ikvf_pmem_leaked_bytes;
		}
	}

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	/* Refuses an unknown run address rather than freeing unowned memory. */
	if (entry == NULL) {
		up_read(&ikvf_pmem_rwsem);
		return EINVAL;
	}

	/* Returns the DMA allocation only while the device has not been abandoned. */
	if (!abandoned) {
		dev = ikvf_driver_device();
		if (dev != NULL) {
			dma_free_attrs(dev,
				       entry->alloc_size,
				       entry->cpu_addr,
				       entry->bus_addr,
				       entry->attrs);
		}
	} else if (remaining == 0UL) {
		/* Logs the leak total once every abandoned allocation has been dropped. */
		pr_info("ikvf: pmem abandoned: leaked %lu allocation(s) (%zu bytes) without dma_free_attrs\n",
			leaked_count,
			leaked_bytes);
	}

	kfree(entry);
	up_read(&ikvf_pmem_rwsem);

	/* Empties the caller's record so repeated frees remain benign. */
	run->paddr = 0U;
	run->size = 0U;

	/* Succeeded: the physical run is no longer tracked. */
	return 0;
}

/*
 * Translates any bus address inside a live physical run to its kernel virtual
 * address, or returns NULL if no live run contains address.
 *
 * Safe to call after ikvf_pmem_abandon() and from any context.
 */
void *
ikvf_kern_pmem_to_kernel(
	ikvf_uptr address)
{
	struct ikvf_pmem_entry *entry;
	void *kernel_addr;
	unsigned long flags;
	u64 offset;

	/* Searches the bus-address tree under the innermost spinlock. */
	kernel_addr = NULL;
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	entry = ikvf_pmem_find_containing_locked((u64)address);
	if (entry != NULL) {
		offset = (u64)address - (u64)entry->bus_addr;
		kernel_addr = (u8 *)entry->cpu_addr + (size_t)offset;
	}

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	/* Reports absence when no live run contains address. */
	if (kernel_addr == NULL)
		return NULL;

	/* Succeeded: reports the kernel virtual address matching bus address. */
	return kernel_addr;
}

/*
 * Returns the DMA-coherent kernel view for run, which already carries the
 * device's coherence policy from dma_alloc_attrs().
 */
int
ikvf_kern_pmem_map_uncached(
	const struct ikvf_kern_pmem *run,
	void **mapped)
{
	struct ikvf_pmem_entry *entry;
	void *kernel_addr;
	unsigned long flags;
	u64 offset;

	/* Rejects missing descriptors or empty runs. */
	if (run == NULL || mapped == NULL || run->size == 0U)
		return EINVAL;

	*mapped = NULL;
	kernel_addr = NULL;

	/* Verifies that run lies completely inside a tracked coherent allocation. */
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	entry = ikvf_pmem_find_containing_locked((u64)run->paddr);
	if (entry != NULL) {
		offset = (u64)run->paddr - (u64)entry->bus_addr;
		if ((u64)run->size <= (u64)entry->alloc_size - offset)
			kernel_addr = (u8 *)entry->cpu_addr + (size_t)offset;
	}

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	/* Reports an unknown or out-of-bounds physical run. */
	if (kernel_addr == NULL)
		return EINVAL;

	*mapped = kernel_addr;

	/* Succeeded: caller may access the coherent kernel view. */
	return 0;
}

/*
 * Releases an uncached view returned by ikvf_kern_pmem_map_uncached().
 *
 * Coherent views live for the duration of their allocation, so unmapping is a
 * validated no-op.
 */
int
ikvf_kern_pmem_unmap_uncached(
	void *mapped,
	ikvf_size size)
{
	/* Rejects a missing pointer when a non-zero span was named. */
	if (mapped == NULL && size != 0U)
		return EINVAL;

	/* Succeeded: coherent kernel view remains owned by the allocation itself. */
	return 0;
}

/*
 * Returns the number of live physical allocations currently tracked.
 */
unsigned long
ikvf_pmem_live(void)
{
	unsigned long count;
	unsigned long flags;

	/* Samples the live allocation count under the tree spinlock. */
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	count = ikvf_pmem_live_count;

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	/* Reports the live count. */
	return count;
}

/*
 * Marks all physical memory state abandoned and waits for every in-flight
 * allocation, free, and dma_mmap_attrs() call to finish before returning.
 *
 * After this call returns, new allocations and mmaps fail with ENODEV, frees
 * skip dma_free_attrs() and leak their backing safely, and
 * ikvf_kern_pmem_to_kernel() continues to work for remaining live runs.
 */
void
ikvf_pmem_abandon(void)
{
	unsigned long flags;

	/* Acquires the write lock so every active DMA API call has returned. */
	down_write(&ikvf_pmem_rwsem);

	/* Publishes abandonment under the tree spinlock. */
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	ikvf_pmem_abandoned = true;

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	up_write(&ikvf_pmem_rwsem);
}

/*
 * Maps the page-aligned subrange starting at bus_addr for map_bytes into vma
 * by delegating to ikvf_pmem_mmap_subrange() under the pmem read lock.
 *
 * Returns 0 on success or negative Linux errno.
 */
int
ikvf_pmem_mmap_vma(
	struct vm_area_struct *vma,
	u64 bus_addr,
	size_t map_bytes)
{
	struct ikvf_pmem_entry *entry;
	struct device *dev;
	void *base_cpu;
	dma_addr_t base_dma;
	size_t alloc_size;
	unsigned long attrs;
	unsigned long flags;
	bool abandoned;
	bool found;
	int result;

	/* Holds the read lock across lookup and dma_mmap_attrs() against abandon. */
	down_read(&ikvf_pmem_rwsem);

	found = false;
	abandoned = false;
	base_cpu = NULL;
	base_dma = 0;
	alloc_size = 0U;
	attrs = 0UL;

	/* Snapshots the base allocation fields under the innermost spinlock. */
	spin_lock_irqsave(&ikvf_pmem_tree_lock, flags);

	abandoned = ikvf_pmem_abandoned;
	if (!abandoned) {
		entry = ikvf_pmem_find_containing_locked(bus_addr);
		if (entry != NULL) {
			base_cpu = entry->cpu_addr;
			base_dma = entry->bus_addr;
			alloc_size = entry->alloc_size;
			attrs = entry->attrs;
			found = true;
		}
	}

	spin_unlock_irqrestore(&ikvf_pmem_tree_lock, flags);

	/* Refuses new DMA mmaps once the device has been abandoned. */
	if (abandoned) {
		up_read(&ikvf_pmem_rwsem);
		return -ENODEV;
	}

	/* Rejects addresses that do not belong to any active allocation. */
	if (!found) {
		up_read(&ikvf_pmem_rwsem);
		return -EINVAL;
	}

	/* Resolves the attached DMA device for dma_mmap_attrs(). */
	dev = ikvf_driver_device();
	if (dev == NULL) {
		up_read(&ikvf_pmem_rwsem);
		return -ENODEV;
	}

	/* Maps the subrange via the shared base-address + displacement helper. */
	result = ikvf_pmem_mmap_subrange(dev,
					 vma,
					 base_cpu,
					 base_dma,
					 alloc_size,
					 bus_addr,
					 map_bytes,
					 attrs,
					 dma_mmap_attrs);

	up_read(&ikvf_pmem_rwsem);

	/* Propagates validation or DMA mapping errors. */
	if (result != 0)
		return result;

	/* Succeeded: user VMA maps the requested DMA subrange. */
	return 0;
}

/* Finds the entry starting at exact bus_addr; caller holds ikvf_pmem_tree_lock. */
static struct ikvf_pmem_entry *
ikvf_pmem_find_exact_locked(
	dma_addr_t bus_addr)
{
	struct rb_node *node;
	struct ikvf_pmem_entry *entry;

	/* Traverses the red-black tree ordered by base bus address. */
	node = ikvf_pmem_tree.rb_node;
	while (node != NULL) {
		entry = rb_entry(node, struct ikvf_pmem_entry, node);
		if (bus_addr < entry->bus_addr)
			node = node->rb_left;
		else if (bus_addr > entry->bus_addr)
			node = node->rb_right;
		else
			return entry;
	}

	/* Reports no matching base address. */
	return NULL;
}

/* Finds the entry whose [bus_addr, bus_addr + alloc_size) span contains bus_addr. */
static struct ikvf_pmem_entry *
ikvf_pmem_find_containing_locked(
	u64 bus_addr)
{
	struct rb_node *node;
	struct ikvf_pmem_entry *entry;
	u64 start;
	u64 end;

	/* Searches non-overlapping half-open bus ranges in the red-black tree. */
	node = ikvf_pmem_tree.rb_node;
	while (node != NULL) {
		entry = rb_entry(node, struct ikvf_pmem_entry, node);
		start = (u64)entry->bus_addr;
		end = start + (u64)entry->alloc_size;

		if (bus_addr < start)
			node = node->rb_left;
		else if (bus_addr >= end)
			node = node->rb_right;
		else
			return entry;
	}

	/* Reports no containing run. */
	return NULL;
}

/* Inserts entry into ikvf_pmem_tree if its range does not overlap any existing run. */
static int
ikvf_pmem_insert_locked(
	struct ikvf_pmem_entry *entry)
{
	struct rb_node **link;
	struct rb_node *parent;
	struct ikvf_pmem_entry *other;
	u64 new_start;
	u64 new_end;
	u64 other_start;
	u64 other_end;

	new_start = (u64)entry->bus_addr;
	new_end = new_start + (u64)entry->alloc_size;
	parent = NULL;
	link = &ikvf_pmem_tree.rb_node;

	/* Walks to the insertion point while rejecting any overlapping bus range. */
	while (*link != NULL) {
		parent = *link;
		other = rb_entry(parent, struct ikvf_pmem_entry, node);
		other_start = (u64)other->bus_addr;
		other_end = other_start + (u64)other->alloc_size;

		if (new_end <= other_start) {
			link = &parent->rb_left;
		} else if (new_start >= other_end) {
			link = &parent->rb_right;
		} else {
			return EEXIST;
		}
	}

	/* Links and rebalances the new entry into the tree. */
	rb_link_node(&entry->node, parent, link);
	rb_insert_color(&entry->node, &ikvf_pmem_tree);

	/* Succeeded: entry is stored without range overlap. */
	return 0;
}

/* Reports whether value is a nonzero power of two. */
static bool
ikvf_pmem_is_power_of_two(
	size_t value)
{
	/* Zero is not a power of two. */
	if (value == 0U)
		return false;

	/* Tests that exactly one bit is set. */
	if ((value & (value - 1U)) != 0U)
		return false;

	/* Succeeded: value is a power of two. */
	return true;
}

/* Verifies alignment, max_address, and boundary limits on a DMA bus run. */
static bool
ikvf_pmem_check_constraints(
	dma_addr_t bus_addr,
	size_t alloc_size,
	size_t alignment,
	u64 max_address,
	size_t boundary)
{
	u64 start;
	u64 last;
	u64 mask;

	start = (u64)bus_addr;

	/* Rejects address wraparound at the end of the 64-bit bus range. */
	if ((u64)(alloc_size - 1U) > U64_MAX - start)
		return false;
	last = start + (u64)(alloc_size - 1U);

	/* Verifies required alignment when specified. */
	if (alignment != 0U) {
		mask = (u64)(alignment - 1U);
		if ((start & mask) != 0ULL)
			return false;
	}

	/* Verifies the run stays within the caller's maximum bus address. */
	if (max_address != 0ULL && last > max_address)
		return false;

	/* Verifies the run does not cross a caller-specified boundary. */
	if (boundary != 0U) {
		mask = ~((u64)boundary - 1ULL);
		if ((start & mask) != (last & mask))
			return false;
	}

	/* Succeeded: the allocated DMA range meets every placement constraint. */
	return true;
}

#endif /* !IKVF_PMEM_MMAP_HOST_TEST */
