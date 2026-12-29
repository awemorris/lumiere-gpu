/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Active GPU device registration, module reference tracking, and external
 * kernel-thread drain synchronization shared across ikvf.ko and backends.
 */

#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/module.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include "ikvf-abi.h"

/* Protects the sole active GPU device registration and withdrawal state. */
static DEFINE_SPINLOCK(ikvf_driver_lock);

/* Currently attached GPU device (referenced), or NULL when none is attached. */
static struct device *ikvf_active_dev;

/* Owning backend module for ikvf_active_dev; protected by ikvf_driver_lock. */
static struct module *ikvf_active_owner;

/* Whether ikvf_active_dev is DMA-coherent; protected by ikvf_driver_lock. */
static bool ikvf_active_coherent;

/* Set by ikvf_driver_withdraw() to refuse new ikvf_driver_get() calls. */
static bool ikvf_active_withdrawn;

/* Set by ikvf_driver_keep() to pin modules permanently and block attach/detach. */
static bool ikvf_active_kept;

/* Count of active kernel threads whose entry function lies outside ikvf.ko. */
static atomic_t ikvf_external_threads = ATOMIC_INIT(0);

/* Wait queue signaled whenever ikvf_external_threads reaches zero. */
static DECLARE_WAIT_QUEUE_HEAD(ikvf_external_threads_wq);

/*
 * Registers dev as the sole active GPU device and retains a device reference.
 *
 * Returns 0 on success, -EINVAL for missing arguments, or -EBUSY if a device
 * is already attached or permanently kept.
 */
int
ikvf_driver_attach(
	struct device *dev,
	struct module *owner,
	bool coherent)
{
	unsigned long flags;
	int error;

	/* Rejects missing device or owner module pointers. */
	if (dev == NULL || owner == NULL)
		return -EINVAL;

	/* Takes the device reference before acquiring the registration spinlock. */
	get_device(dev);
	error = 0;

	/* Publishes the sole active device if no device is attached or kept. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	if (ikvf_active_kept || ikvf_active_dev != NULL) {
		error = -EBUSY;
	} else {
		ikvf_active_dev = dev;
		ikvf_active_owner = owner;
		ikvf_active_coherent = coherent;
		ikvf_active_withdrawn = false;
	}

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Releases the speculative reference when another device owns the slot. */
	if (error != 0) {
		put_device(dev);
		return error;
	}

	/* Succeeded: dev is now the active GPU device. */
	return 0;
}

/*
 * Unregisters dev as the active GPU device and drops its device reference.
 *
 * Refuses to detach if ikvf_driver_keep() permanently pinned the slot or if
 * dev does not match the registered device.
 */
void
ikvf_driver_detach(
	struct device *dev)
{
	struct device *previous;
	unsigned long flags;

	/* Ignores a missing device pointer. */
	if (dev == NULL)
		return;

	previous = NULL;

	/* Clears the registration when it matches dev and has not been kept. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	if (!ikvf_active_kept && ikvf_active_dev == dev) {
		previous = ikvf_active_dev;
		ikvf_active_dev = NULL;
		ikvf_active_owner = NULL;
		ikvf_active_coherent = false;
		ikvf_active_withdrawn = false;
	}

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Releases the retained device reference outside the spinlock. */
	if (previous != NULL)
		put_device(previous);
}

/*
 * Marks the active device as withdrawing so future ikvf_driver_get() calls fail.
 */
void
ikvf_driver_withdraw(
	struct device *dev)
{
	unsigned long flags;

	/* Ignores a missing device pointer. */
	if (dev == NULL)
		return;

	/* Marks the matching active device withdrawn. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	if (ikvf_active_dev == dev)
		ikvf_active_withdrawn = true;

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);
}

/*
 * Permanently pins both the backend owner module and ikvf.ko when device
 * teardown cannot reclaim live resources or active threads.
 */
void
ikvf_driver_keep(
	struct device *dev,
	const char *why)
{
	struct module *owner;
	const char *reason;
	unsigned long flags;
	bool pin_now;

	/* Ignores a missing device pointer. */
	if (dev == NULL)
		return;

	owner = NULL;
	pin_now = false;

	/* Transitions the active device into the irreversible kept state once. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	if (ikvf_active_dev == dev && !ikvf_active_kept) {
		ikvf_active_withdrawn = true;
		ikvf_active_kept = true;
		owner = ikvf_active_owner;
		pin_now = true;
	}

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Leaves if the device did not match or was already pinned. */
	if (!pin_now)
		return;

	/* Permanently pins ikvf.ko and the backend module to prevent unload. */
	__module_get(THIS_MODULE);
	if (owner != NULL && owner != THIS_MODULE)
		__module_get(owner);

	/* Emits a one-time diagnostic naming why teardown kept the modules. */
	reason = "teardown incomplete";
	if (why != NULL)
		reason = why;
	WARN_ONCE(1, "ikvf: pinning driver modules permanently: %s\n", reason);
}

/*
 * Returns the currently registered GPU device, or NULL when none is attached.
 */
struct device *
ikvf_driver_device(void)
{
	struct device *dev;
	unsigned long flags;

	/* Reads the registered device pointer under the driver lock. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	dev = ikvf_active_dev;

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Reports the active device or NULL. */
	return dev;
}

/*
 * Reports whether the currently registered GPU device is DMA-coherent.
 */
bool
ikvf_driver_coherent(void)
{
	unsigned long flags;
	bool coherent;

	/* Reads coherence status only while a device is attached. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	coherent = false;
	if (ikvf_active_dev != NULL)
		coherent = ikvf_active_coherent;

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Reports the coherence flag. */
	return coherent;
}

/*
 * Acquires one module reference on the active device's backend module.
 *
 * Returns false if no device is attached, the device is withdrawn, or the
 * owner module is already unloading.
 */
bool
ikvf_driver_get(void)
{
	unsigned long flags;
	bool acquired;

	/* Attempts to take a module reference while attached and not withdrawn. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	acquired = false;
	if (ikvf_active_dev != NULL &&
	    !ikvf_active_withdrawn &&
	    ikvf_active_owner != NULL) {
		acquired = try_module_get(ikvf_active_owner);
	}

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Reports whether the module reference was taken. */
	return acquired;
}

/*
 * Releases one module reference acquired with ikvf_driver_get().
 */
void
ikvf_driver_put(void)
{
	struct module *owner;
	unsigned long flags;

	/* Reads the active owner module under the driver lock. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	owner = ikvf_active_owner;

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Drops the reference on the backend owner module. */
	if (owner != NULL)
		module_put(owner);
}

/*
 * Acquires one module reference on the active device's backend module and
 * returns that module pointer, or NULL if no device is attached, the device
 * has been withdrawn, or the owner module is unloading.
 */
struct module *
ikvf_driver_get_owner(void)
{
	struct module *owner;
	unsigned long flags;
	bool acquired;

	/* Attempts to take a module reference while attached and not withdrawn. */
	spin_lock_irqsave(&ikvf_driver_lock, flags);

	owner = NULL;
	acquired = false;
	if (ikvf_active_dev != NULL &&
	    !ikvf_active_withdrawn &&
	    ikvf_active_owner != NULL) {
		acquired = try_module_get(ikvf_active_owner);
		if (acquired)
			owner = ikvf_active_owner;
	}

	spin_unlock_irqrestore(&ikvf_driver_lock, flags);

	/* Reports absence when no active owner reference could be taken. */
	if (owner == NULL)
		return NULL;

	/* Succeeded: caller owns one module reference on the returned module. */
	return owner;
}

/*
 * Records entry into a kernel thread whose entry function lives outside
 * ikvf.ko so backend unload can wait until all such threads return.
 */
void
ikvf_thread_begin(
	const void *entry)
{
	bool inside;

	/* Ignores a missing entry address. */
	if (entry == NULL)
		return;

	/* Counts only entry points belonging to another module. */
	inside = within_module((unsigned long)entry, THIS_MODULE);
	if (!inside)
		atomic_inc(&ikvf_external_threads);
}

/*
 * Records exit from a kernel thread whose entry function lives outside
 * ikvf.ko and wakes waiters when the count reaches zero.
 */
void
ikvf_thread_end(
	const void *entry)
{
	bool inside;
	int remaining;

	/* Ignores a missing entry address. */
	if (entry == NULL)
		return;

	/* Decrements the counter only for entry points outside ikvf.ko. */
	inside = within_module((unsigned long)entry, THIS_MODULE);
	if (inside)
		return;

	/* Wakes unload waiters once the final external thread exits. */
	remaining = atomic_dec_return(&ikvf_external_threads);
	if (remaining == 0)
		wake_up_all(&ikvf_external_threads_wq);
}

/*
 * Sleeps until every tracked kernel thread outside ikvf.ko has exited.
 */
void
ikvf_driver_wait_threads(void)
{
	/* Waits uninterruptibly until no external thread remains active. */
	wait_event(ikvf_external_threads_wq,
		   atomic_read(&ikvf_external_threads) == 0);
}
