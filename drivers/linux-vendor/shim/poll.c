/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Static poll wait-queue table and shared Linux .poll dispatch for both
 * /dev/gpuN device files and exported fence descriptors.
 */

#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/hash.h>
#include <linux/poll.h>
#include <linux/spinlock.h>
#include <linux/wait.h>

#include "ikvf-abi.h"
#include "internal.h"

/* Number of static object-keyed hash buckets (power of two). */
#define IKVF_POLL_BUCKETS	64U
#define IKVF_POLL_BUCKET_BITS	6U

/*
 * Stack-owned state attached to IKVF_CALL_POLL during one driver poll pass
 * so ikvf_poll_wait_object() can add the object's bucket queue to poll_table.
 */
struct ikvf_poll_context {
	struct file *linux_file;
	poll_table *wait;
	bool registered_object;
};

static void ikvf_poll_ensure_init(void);

/* Global fallback wait queue woken by every poll_notify() and poll_notify_object(). */
static DECLARE_WAIT_QUEUE_HEAD(ikvf_poll_global_wq);

/* Object-keyed wait queues indexed by hash_ptr(object, 6); initialized once before use. */
static wait_queue_head_t ikvf_poll_object_wqs[IKVF_POLL_BUCKETS];

/* Serializes one-time initialization of ikvf_poll_object_wqs[]. */
static DEFINE_SPINLOCK(ikvf_poll_init_lock);

/* Nonzero with release ordering once every bucket wait queue is initialized. */
static int ikvf_poll_ready;

/*
 * Wakes every global and object-keyed poll waiter.
 *
 * Safe to call from hard interrupt context.
 */
void
ikvf_poll_notify(void)
{
	unsigned int index;

	/* Skips wakeups when no poll has ever initialized the bucket table. */
	if (smp_load_acquire(&ikvf_poll_ready) == 0)
		return;

	/* Wakes wildcard waiters and every object bucket. */
	wake_up_all(&ikvf_poll_global_wq);
	for (index = 0U; index < IKVF_POLL_BUCKETS; index++)
		wake_up_all(&ikvf_poll_object_wqs[index]);
}

/*
 * Wakes wildcard waiters and the object-keyed bucket matching object.
 *
 * Safe to call from hard interrupt context.
 */
void
ikvf_poll_notify_object(
	const void *object)
{
	unsigned int bucket;

	/* Skips wakeups when no poll has ever initialized the bucket table. */
	if (smp_load_acquire(&ikvf_poll_ready) == 0)
		return;

	/* Always wakes wildcard waiters; also wakes object's hashed bucket. */
	wake_up_all(&ikvf_poll_global_wq);
	if (object != NULL) {
		bucket = (unsigned int)hash_ptr(object, IKVF_POLL_BUCKET_BITS);
		wake_up_all(&ikvf_poll_object_wqs[bucket]);
	}
}

/*
 * Subscribes the current task's active poll call to the static bucket for
 * object.
 */
void
ikvf_poll_wait_object(
	const void *object)
{
	struct ikvf_call *call;
	struct ikvf_poll_context *ctx;
	unsigned int bucket;

	/* Ignores a missing object key or calls outside an active .poll scan. */
	if (object == NULL)
		return;

	call = ikvf_call_find(IKVF_CALL_POLL);
	if (call == NULL || call->arg == NULL)
		return;

	ctx = (struct ikvf_poll_context *)call->arg;
	bucket = (unsigned int)hash_ptr(object, IKVF_POLL_BUCKET_BITS);
	poll_wait(ctx->linux_file, &ikvf_poll_object_wqs[bucket], ctx->wait);
	ctx->registered_object = true;
}

/*
 * Dispatches one Linux .poll invocation into a mirrored poll callback.
 *
 * Strips EPOLLERR and EPOLLHUP from the requested mask before calling the
 * mirrored driver so POLLPRI-only polls remain distinguishable, registers on
 * the global queue and re-reads readiness when no object bucket was
 * registered, and returns EPOLLERR on callback error.
 */
__poll_t
ikvf_poll_dispatch(
	struct file *linux_file,
	poll_table *wait,
	ikvf_poll_fn callback,
	void *context)
{
	struct ikvf_poll_context ctx;
	struct ikvf_call call;
	__poll_t requested;
	short events;
	short revents;
	int err;

	BUILD_BUG_ON((__force unsigned int)EPOLLIN != IKVF_POLLIN);
	BUILD_BUG_ON((__force unsigned int)EPOLLPRI != IKVF_POLLPRI);
	BUILD_BUG_ON((__force unsigned int)EPOLLOUT != IKVF_POLLOUT);
	BUILD_BUG_ON((__force unsigned int)EPOLLERR != IKVF_POLLERR);
	BUILD_BUG_ON((__force unsigned int)EPOLLHUP != IKVF_POLLHUP);
	BUILD_BUG_ON((__force unsigned int)EPOLLRDNORM != IKVF_POLLRDNORM);

	/* Initializes the static bucket table before any waiter registers. */
	ikvf_poll_ensure_init();

	/* Handles objects that supply no poll callback by reporting idle. */
	if (callback == NULL)
		return 0;

	/*
	 * Translates requested events while clearing EPOLLERR and EPOLLHUP,
	 * which Linux adds unconditionally.  When no event key is supplied
	 * (all bits set), defaults to POLLIN | POLLRDNORM | POLLPRI.
	 */
	requested = poll_requested_events(wait);
	if (requested == ~(__poll_t)0U) {
		events = (short)(IKVF_POLLIN | IKVF_POLLRDNORM | IKVF_POLLPRI);
	} else {
		requested &= ~(EPOLLERR | EPOLLHUP);
		events = (short)((__force unsigned int)requested & 0x7fffU);
	}

	/* First pass: lets the callback subscribe to a specific object bucket. */
	ctx.linux_file = linux_file;
	ctx.wait = wait;
	ctx.registered_object = false;
	revents = 0;

	ikvf_call_begin(&call, IKVF_CALL_POLL, &ctx);
	err = callback(context, events, &revents);
	ikvf_call_end(&call);

	if (err != 0)
		return EPOLLERR;

	/*
	 * When no specific object bucket was registered, subscribes to the
	 * global wait queue and re-reads readiness so a notification arriving
	 * before poll_wait() cannot be lost.
	 */
	if (!ctx.registered_object && wait != NULL) {
		poll_wait(linux_file, &ikvf_poll_global_wq, wait);

		revents = 0;
		err = callback(context, events, &revents);
		if (err != 0)
			return EPOLLERR;
	}

	/* Succeeded: returns the readiness mask including any ERR or HUP bits. */
	return (__force __poll_t)(unsigned short)revents;
}

/* Lazily initializes the 64 static object wait queues once. */
static void
ikvf_poll_ensure_init(void)
{
	unsigned long flags;
	unsigned int index;

	/* Fast path once initialization is visible with acquire ordering. */
	if (smp_load_acquire(&ikvf_poll_ready) != 0)
		return;

	/* Initializes every bucket wait queue under the one-time init spinlock. */
	spin_lock_irqsave(&ikvf_poll_init_lock, flags);

	if (ikvf_poll_ready == 0) {
		for (index = 0U; index < IKVF_POLL_BUCKETS; index++)
			init_waitqueue_head(&ikvf_poll_object_wqs[index]);
		smp_store_release(&ikvf_poll_ready, 1);
	}

	spin_unlock_irqrestore(&ikvf_poll_init_lock, flags);
}
