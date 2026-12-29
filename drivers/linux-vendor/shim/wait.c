/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Wait queues, timed kernel sleeps, and restart-aware deadline calculation
 * for mirrored driver sources.
 *
 * Queue lifetime contract:
 *   ikvf_waitq_wake_all() increments the sequence counter and continues to
 *   touch the wait_queue_head_t inside queue until wake_up_all() returns.
 *   This shim does not guarantee that a waiter observing a 0 return from
 *   ikvf_waitq_sleep() sees every concurrent waker finished with queue.
 *   Callers that destroy a wait queue rely either on wakers calling
 *   ikvf_waitq_wake_all() while holding the condition spinlock (as session,
 *   fence, and Vulkan queue wait queues do) or on the enclosing device object
 *   outliving all wakers and interrupt handlers.
 */

#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/ktime.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/time64.h>
#include <linux/wait.h>

#include "ikvf-abi.h"

/* Timer coalescing slack in nanoseconds (50 microseconds) for timed waits. */
#define IKVF_WAIT_SLACK_NS	50000ULL

/* Maximum unsigned 64-bit tick value used for saturating deadline math. */
#define IKVF_U64_MAX		(~(ikvf_u64)0ULL)

/*
 * Native Linux wait queue and monotonic wakeup sequence overlaid onto
 * struct ikvf_wait_queue.space.
 *
 * The sequence counter lets waiters detect wakeups issued without holding
 * condition_lock (including hard-IRQ wakeups) between condition observation
 * and wait-queue registration.
 */
struct ikvf_waitq_native {
	wait_queue_head_t head;
	atomic64_t sequence;
};

static unsigned int ikvf_wait_sleep_state(bool interruptible);

/*
 * Initializes a wait queue with an empty waiter list and sequence zero.
 */
void
ikvf_waitq_init(
	struct ikvf_wait_queue *queue,
	const char *name)
{
	struct ikvf_waitq_native *native;

	BUILD_BUG_ON(sizeof(struct ikvf_waitq_native) > sizeof(queue->space));
	BUILD_BUG_ON(__alignof__(struct ikvf_waitq_native) > __alignof__(queue->space));

	(void)name;

	/* Ignores a missing wait-queue pointer. */
	if (queue == NULL)
		return;

	/* Clears storage, initializes the Linux wait queue, and zeroes sequence. */
	memset(queue->space, 0, sizeof(queue->space));
	native = (struct ikvf_waitq_native *)queue->space;
	init_waitqueue_head(&native->head);
	atomic64_set(&native->sequence, 0);
}

/*
 * Reads the current wakeup sequence of queue with acquire ordering.
 */
ikvf_u64
ikvf_waitq_sequence(
	const struct ikvf_wait_queue *queue)
{
	const struct ikvf_waitq_native *native;
	s64 sequence;

	/* Reports sequence zero for a missing wait-queue pointer. */
	if (queue == NULL)
		return 0ULL;

	/* Reads the sequence counter with acquire ordering. */
	native = (const struct ikvf_waitq_native *)queue->space;
	sequence = atomic64_read_acquire(&native->sequence);

	/* Reports the observed wakeup sequence. */
	return (ikvf_u64)sequence;
}

/*
 * Advances the wakeup sequence and wakes every task waiting on queue.
 *
 * Safe to invoke from hard interrupt context without holding any condition
 * spinlock.  Callers that free queue must ensure all wakers either hold the
 * condition lock or have been drained before destruction.
 */
void
ikvf_waitq_wake_all(
	struct ikvf_wait_queue *queue)
{
	struct ikvf_waitq_native *native;

	/* Ignores a missing wait-queue pointer. */
	if (queue == NULL)
		return;

	native = (struct ikvf_waitq_native *)queue->space;

	/*
	 * Orders prior condition updates before the sequence increment, then
	 * orders the sequence increment before reading the waiter list so no
	 * waiter that registered via prepare_to_wait() can miss this wakeup.
	 */
	smp_mb__before_atomic();
	atomic64_inc(&native->sequence);
	smp_mb();
	wake_up_all(&native->head);
}

/*
 * Sleeps on queue until woken, signaled, or deadline expires, releasing
 * condition_lock while asleep and re-acquiring it before returning.
 *
 * Caller must hold condition_lock from ikvf_spin_lock_irqsave() with no outer
 * interrupt-disabled region.  On every return path condition_lock remains
 * held with local interrupts disabled.
 */
int
ikvf_waitq_sleep(
	struct ikvf_wait_queue *queue,
	struct ikvf_spinlock *condition_lock,
	ikvf_u64 observed,
	ikvf_u64 deadline,
	unsigned flags)
{
	struct ikvf_waitq_native *native;
	struct ikvf_call *mmap_call;
	struct wait_queue_entry wait;
	spinlock_t *lock_native;
	ktime_t expires;
	ikvf_u64 current_seq;
	u64 now;
	unsigned int sleep_state;
	bool interruptible;
	bool has_deadline;
	int pending;

	BUILD_BUG_ON(sizeof(spinlock_t) > sizeof(condition_lock->space));
	BUILD_BUG_ON(__alignof__(spinlock_t) > __alignof__(condition_lock->space));

	/* Rejects missing queue or lock pointers and unrecognized flag bits. */
	if (queue == NULL || condition_lock == NULL)
		return EINVAL;

	if ((flags & ~IKVF_WAITQ_INTERRUPTIBLE) != 0U)
		return EINVAL;

	/* Classifies whether signals may interrupt this sleep. */
	interruptible = false;
	if ((flags & IKVF_WAITQ_INTERRUPTIBLE) != 0U)
		interruptible = true;

	/*
	 * Warns once if a wait occurs inside mmap().  Interruptible waits return
	 * EDEADLK immediately (never EAGAIN, which callers treat as a retry loop
	 * while holding a spinlock); uninterruptible waits still sleep.
	 */
	mmap_call = ikvf_call_find(IKVF_CALL_MMAP);
	if (mmap_call != NULL) {
		WARN_ONCE(1, "ikvf: waitq_sleep called inside mmap context\n");
		if (interruptible)
			return EDEADLK;
	}

	/* Skips sleeping immediately if a wakeup already advanced sequence. */
	native = (struct ikvf_waitq_native *)queue->space;
	current_seq = (ikvf_u64)atomic64_read_acquire(&native->sequence);
	if (current_seq != observed)
		return EAGAIN;

	/* Enqueues on the wait queue and sets task state with a full barrier. */
	sleep_state = ikvf_wait_sleep_state(interruptible);
	init_wait_entry(&wait, 0);
	prepare_to_wait(&native->head, &wait, (int)sleep_state);

	/*
	 * Re-reads sequence after prepare_to_wait() so a lockless waker that
	 * ran between the first check and wait-queue insertion cannot be missed.
	 */
	current_seq = (ikvf_u64)atomic64_read_acquire(&native->sequence);
	if (current_seq != observed) {
		finish_wait(&native->head, &wait);
		return 0;
	}

	/* Treats zero and deadlines at or above KTIME_MAX as unbounded sleeps. */
	has_deadline = false;
	if (deadline != 0ULL && deadline < (ikvf_u64)KTIME_MAX)
		has_deadline = true;

	/* Releases condition_lock with IRQs enabled, sleeps, then re-acquires it. */
	lock_native = (spinlock_t *)condition_lock->space;
	spin_unlock_irq(lock_native);

	if (has_deadline) {
		expires = (ktime_t)deadline;
		(void)schedule_hrtimeout_range(&expires,
					       IKVF_WAIT_SLACK_NS,
					       HRTIMER_MODE_ABS);
	} else {
		schedule();
	}

	spin_lock_irq(lock_native);

	/* Removes the wait entry and restores TASK_RUNNING under condition_lock. */
	finish_wait(&native->head, &wait);

	/* Prioritizes observed wakeups ahead of pending signals and timeouts. */
	current_seq = (ikvf_u64)atomic64_read_acquire(&native->sequence);
	if (current_seq != observed)
		return 0;

	/* Reports signal interruption only for interruptible sleeps. */
	if (interruptible) {
		pending = signal_pending(current);
		if (pending != 0)
			return EINTR;
	}

	/* Reports timeout only when a finite deadline has been reached. */
	if (has_deadline) {
		now = ktime_get_ns();
		if ((ikvf_u64)now >= deadline)
			return ETIMEDOUT;
	}

	/* Succeeded: spurious wakeup returns 0 so callers recheck their predicate. */
	return 0;
}

/*
 * Sleeps uninterruptibly until the monotonic clock reaches deadline.
 *
 * Returns immediately if deadline is zero or already in the past, and sleeps
 * again if woken before deadline arrives.
 */
void
ikvf_kern_thread_sleep_until(
	ikvf_u64 deadline)
{
	ktime_t expires;
	u64 now;
	unsigned int sleep_state;

	/* Treats a zero deadline as an immediate return. */
	if (deadline == 0ULL)
		return;

	/* Uses TASK_IDLE for kthreads so idle waits do not trigger hung-task warnings. */
	sleep_state = ikvf_wait_sleep_state(false);

	/* Loops until the monotonic clock reaches or passes deadline. */
	for (;;) {
		now = ktime_get_ns();
		if ((ikvf_u64)now >= deadline)
			return;

		set_current_state(sleep_state);

		if (deadline >= (ikvf_u64)KTIME_MAX) {
			schedule();
		} else {
			expires = (ktime_t)deadline;
			(void)schedule_hrtimeout_range(&expires,
						       IKVF_WAIT_SLACK_NS,
						       HRTIMER_MODE_ABS);
		}

		__set_current_state(TASK_RUNNING);
	}
}

/*
 * Computes an absolute monotonic wait deadline ticks from now, saturating at
 * UINT64_MAX on overflow.
 *
 * Returns 0 on success or positive EINVAL when deadline is NULL.
 */
int
ikvf_syscall_restart_deadline_after(
	ikvf_u64 ticks,
	ikvf_u64 *deadline)
{
	u64 now;

	/* Rejects a missing output pointer. */
	if (deadline == NULL)
		return EINVAL;

	/* Adds ticks to the monotonic clock with saturation at UINT64_MAX. */
	now = ktime_get_ns();
	if (ticks > IKVF_U64_MAX - (ikvf_u64)now) {
		*deadline = IKVF_U64_MAX;
	} else {
		*deadline = (ikvf_u64)now + ticks;
	}

	/* Succeeded: absolute deadline stored for caller wait loops. */
	return 0;
}

/* Selects the Linux task sleep state for interruptible, kthread, or user waits. */
static unsigned int
ikvf_wait_sleep_state(
	bool interruptible)
{
	/* Interruptible waits always use TASK_INTERRUPTIBLE. */
	if (interruptible)
		return TASK_INTERRUPTIBLE;

	/* Kernel threads use TASK_IDLE to avoid load accounting and hung-task warnings. */
	if ((current->flags & PF_KTHREAD) != 0U)
		return TASK_IDLE;

	/* User tasks use TASK_UNINTERRUPTIBLE for non-interruptible sleeps. */
	return TASK_UNINTERRUPTIBLE;
}
