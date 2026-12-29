/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Memory-mapped I/O accessors with RCU-synchronized register blocking.
 *
 * Touching GPU registers while the hardware is held in reset causes a bus
 * error.  Blocking sets a flag and waits with synchronize_rcu() until all
 * in-flight reads and writes have completed.
 */

#include <linux/atomic.h>
#include <linux/io.h>
#include <linux/rcupdate.h>

#include "ikvf-abi.h"
#include "internal.h"

/* Value returned by blocked 32-bit register reads. */
#define IKVF_MMIO_BLOCKED_VALUE		0xffffffffU

/*
 * Nonzero while register reads must return all-ones and register writes must
 * be discarded.  Written by ikvf_mmio_block() and read inside RCU read-side
 * critical sections.
 */
static atomic_t ikvf_mmio_blocked_state = ATOMIC_INIT(0);

/*
 * Blocks or unblocks device register access across all CPUs.
 *
 * When block is true, sleeps in synchronize_rcu() until every concurrent
 * MMIO accessor has exited its RCU read-side critical section.
 */
void
ikvf_mmio_block(
	bool block)
{
	/* Publishes the new gate state and drains in-flight accesses when blocking. */
	if (block) {
		atomic_set(&ikvf_mmio_blocked_state, 1);
		synchronize_rcu();
	} else {
		atomic_set(&ikvf_mmio_blocked_state, 0);
	}
}

/*
 * Reports whether register access is currently blocked.
 */
bool
ikvf_mmio_is_blocked(void)
{
	int blocked;

	/* Samples the current block flag. */
	blocked = atomic_read(&ikvf_mmio_blocked_state);
	if (blocked != 0)
		return true;

	/* Register access is open. */
	return false;
}

/*
 * Reads a 32-bit device register, or returns all-ones while MMIO is blocked.
 */
ikvf_u32
ikvf_kern_mmio_read32(
	const volatile void *address)
{
	const volatile void __iomem *iomem;
	ikvf_u32 value;
	int blocked;

	value = IKVF_MMIO_BLOCKED_VALUE;

	/* Checks the block state and performs the read inside an RCU read section. */
	rcu_read_lock();

	blocked = atomic_read(&ikvf_mmio_blocked_state);
	if (blocked == 0) {
		iomem = (const volatile void __iomem __force *)address;
		value = (ikvf_u32)readl(iomem);
	}

	rcu_read_unlock();

	/* Reports the register word or all-ones if blocked. */
	return value;
}

/*
 * Writes a 32-bit device register, or discards the write while MMIO is blocked.
 */
void
ikvf_kern_mmio_write32(
	volatile void *address,
	ikvf_u32 value)
{
	volatile void __iomem *iomem;
	int blocked;

	/* Checks the block state and performs the write inside an RCU read section. */
	rcu_read_lock();

	blocked = atomic_read(&ikvf_mmio_blocked_state);
	if (blocked == 0) {
		iomem = (volatile void __iomem __force *)address;
		writel((u32)value, iomem);
	}

	rcu_read_unlock();
}

/*
 * Orders earlier MMIO reads before later reads.
 */
void
ikvf_kern_io_read_barrier(void)
{
	/* Issues a read memory barrier. */
	rmb();
}

/*
 * Orders earlier MMIO writes before later writes.
 */
void
ikvf_kern_io_write_barrier(void)
{
	/* Issues a write memory barrier. */
	wmb();
}
