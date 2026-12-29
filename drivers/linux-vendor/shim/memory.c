/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Kernel heap allocation for mirrored driver sources.
 *
 * Uses GFP_KERNEL_ACCOUNT | __GFP_NOWARN | __GFP_RETRY_MAYFAIL so memory
 * pressure returns NULL instead of invoking the OOM killer.
 */

#include <linux/bug.h>
#include <linux/irqflags.h>
#include <linux/mm.h>
#include <linux/overflow.h>
#include <linux/preempt.h>
#include <linux/sched.h>
#include <linux/slab.h>

#include "ikvf-abi.h"

/* Allocation flags for normal sleepable thread context. */
#define IKVF_ALLOC_GFP	(GFP_KERNEL_ACCOUNT | __GFP_NOWARN | __GFP_RETRY_MAYFAIL)

/*
 * Allocates size bytes of kernel memory.
 *
 * Returns NULL when size is zero or allocation fails.  An unexpected call
 * with local interrupts disabled warns once and falls back to GFP_ATOMIC.
 */
void *
ikvf_kern_malloc(
	ikvf_size size)
{
	void *pointer;
	bool disabled;
	bool task_ctx;

	/* Refuses a zero-byte allocation cleanly. */
	if (size == 0U)
		return NULL;

	/* Falls back to an atomic allocation if local interrupts are disabled. */
	disabled = irqs_disabled();
	if (disabled) {
		WARN_ONCE(1, "ikvf: kern_malloc called with interrupts disabled\n");
		pointer = kmalloc(size, GFP_ATOMIC | __GFP_NOWARN);
		if (pointer == NULL)
			return NULL;

		/* Succeeded: atomic allocation returned usable memory. */
		return pointer;
	}

	/* Yields between large allocations during long shader compiles. */
	task_ctx = in_task();
	if (task_ctx)
		cond_resched();

	/* Allocates from slab or vmalloc without triggering the OOM killer. */
	pointer = kvmalloc(size, IKVF_ALLOC_GFP);
	if (pointer == NULL)
		return NULL;

	/* Succeeded: caller owns the allocated block. */
	return pointer;
}

/*
 * Allocates zero-initialized storage for count elements of size bytes.
 *
 * Returns NULL when either argument is zero, count * size overflows, or
 * allocation fails.
 */
void *
ikvf_kern_calloc(
	ikvf_size count,
	ikvf_size size)
{
	ikvf_size total;
	void *pointer;
	bool overflowed;
	bool disabled;
	bool task_ctx;

	/* Refuses an empty allocation cleanly. */
	if (count == 0U || size == 0U)
		return NULL;

	/* Rejects a multiplication overflow before touching the allocator. */
	overflowed = check_mul_overflow(count, size, &total);
	if (overflowed)
		return NULL;

	/* Falls back to an atomic zeroed allocation if interrupts are disabled. */
	disabled = irqs_disabled();
	if (disabled) {
		WARN_ONCE(1, "ikvf: kern_calloc called with interrupts disabled\n");
		pointer = kcalloc(count, size, GFP_ATOMIC | __GFP_NOWARN);
		if (pointer == NULL)
			return NULL;

		/* Succeeded: atomic zeroed allocation returned usable memory. */
		return pointer;
	}

	/* Yields between large allocations during long shader compiles. */
	task_ctx = in_task();
	if (task_ctx)
		cond_resched();

	/* Allocates zeroed storage without triggering the OOM killer. */
	pointer = kvcalloc(count, size, IKVF_ALLOC_GFP);
	if (pointer == NULL)
		return NULL;

	/* Succeeded: caller owns the zeroed block. */
	return pointer;
}

/*
 * Releases a block allocated by ikvf_kern_malloc() or ikvf_kern_calloc().
 */
void
ikvf_kern_free(
	void *pointer)
{
	bool disabled;
	bool task_ctx;

	/* Ignores a null pointer. */
	if (pointer == NULL)
		return;

	/* Yields when freeing in normal sleepable task context. */
	disabled = irqs_disabled();
	task_ctx = in_task();
	if (!disabled && task_ctx)
		cond_resched();

	/* Returns the block to the slab or vmalloc allocator. */
	kvfree(pointer);
}
