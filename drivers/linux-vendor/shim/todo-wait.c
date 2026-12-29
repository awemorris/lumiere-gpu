/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Placeholder wait-queue and kernel-thread entry points.
 *
 * Replaced in full by the wait-queue and thread implementation without
 * touching exports.c or ikvf-abi.h.
 */

#include <linux/bug.h>
#include <linux/errno.h>
#include <linux/sched.h>
#include <linux/wait.h>

#include "ikvf-abi.h"

/*
 * Placeholder wait-queue initialization.
 */
void
ikvf_waitq_init(
	struct ikvf_wait_queue *queue,
	const char *name)
{
	BUILD_BUG_ON(sizeof(wait_queue_head_t) > sizeof(queue->space));

	(void)queue;
	(void)name;

	/* Warns once if unimplemented wait-queue initialization is reached. */
	WARN_ONCE(1, "ikvf: waitq_init is not implemented\n");
}

/*
 * Placeholder wait-queue sequence query.
 */
ikvf_u64
ikvf_waitq_sequence(
	const struct ikvf_wait_queue *queue)
{
	(void)queue;

	/* Reports sequence zero while wait queues are stubbed. */
	return 0ULL;
}

/*
 * Placeholder wait-queue sleep; returns positive EINTR immediately.
 */
int
ikvf_waitq_sleep(
	struct ikvf_wait_queue *queue,
	struct ikvf_spinlock *condition_lock,
	ikvf_u64 observed,
	ikvf_u64 deadline,
	unsigned flags)
{
	(void)queue;
	(void)condition_lock;
	(void)observed;
	(void)deadline;
	(void)flags;

	/* Refuses to sleep while wait queues are stubbed. */
	return EINTR;
}

/*
 * Placeholder wait-queue wakeup.
 */
void
ikvf_waitq_wake_all(
	struct ikvf_wait_queue *queue)
{
	(void)queue;

	/* Warns once if unimplemented wait-queue wakeup is reached. */
	WARN_ONCE(1, "ikvf: waitq_wake_all is not implemented\n");
}

/*
 * Placeholder absolute-deadline sleep.
 */
void
ikvf_kern_thread_sleep_until(
	ikvf_u64 deadline)
{
	(void)deadline;

	/* Warns once if unimplemented timed sleep is reached. */
	WARN_ONCE(1, "ikvf: kern_thread_sleep_until is not implemented\n");
}

/*
 * Placeholder restart-aware wait deadline calculation.
 */
int
ikvf_syscall_restart_deadline_after(
	ikvf_u64 ticks,
	ikvf_u64 *deadline)
{
	(void)ticks;
	(void)deadline;

	/* Reports unsupported while wait helpers are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder kernel-thread creation.
 */
int
ikvf_kthread_create(
	void (*entry)(void *),
	void *arg,
	int priority,
	struct ikvf_thread **result)
{
	(void)entry;
	(void)arg;
	(void)priority;
	(void)result;

	/* Reports unsupported while kernel threads are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder joinable thread start.
 */
void
ikvf_thread_start(
	struct ikvf_thread *thread)
{
	(void)thread;

	/* Warns once if unimplemented thread start is reached. */
	WARN_ONCE(1, "ikvf: thread_start is not implemented\n");
}

/*
 * Placeholder non-blocking thread reap.
 */
int
ikvf_thread_wait(
	struct ikvf_thread *thread,
	int *status)
{
	(void)thread;
	(void)status;

	/* Reports unsupported while thread reaping is stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder detached thread start.
 */
void
ikvf_kern_thread_start_detached(
	struct ikvf_thread *thread)
{
	(void)thread;

	/* Warns once if unimplemented detached thread start is reached. */
	WARN_ONCE(1, "ikvf: kern_thread_start_detached is not implemented\n");
}

/*
 * Returns the calling task cast to the opaque mirrored thread handle.
 */
struct ikvf_thread *
ikvf_thread_current(void)
{
	struct ikvf_thread *thread;

	/* Exposes Linux current directly as the opaque thread pointer. */
	thread = (struct ikvf_thread *)current;

	/* Reports the current task handle. */
	return thread;
}

/*
 * Placeholder process ID query for a thread handle.
 */
ikvf_s32
ikvf_kern_thread_pid(
	const struct ikvf_thread *thread)
{
	(void)thread;

	/* Reports unsupported placeholder value while thread layer is stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder thread ID query for a thread handle.
 */
ikvf_s32
ikvf_kern_thread_tid(
	const struct ikvf_thread *thread)
{
	(void)thread;

	/* Reports unsupported placeholder value while thread layer is stubbed. */
	return EOPNOTSUPP;
}
