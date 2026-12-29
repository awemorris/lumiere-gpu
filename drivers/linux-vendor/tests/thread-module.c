/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Test-only companion module (ikvf_test_thread.ko) exercising detached kernel
 * threads whose entry functions live outside ikvf.ko.
 *
 * Built only when IKVF_TESTS=1 (never included in distribution builds).
 * Verifies that ikvf_driver_wait_threads() drains external detached threads
 * completely before module exit or init-failure text teardown, even with a
 * deliberate tail loop inside this module's text right before returning.
 */

#include <linux/atomic.h>
#include <linux/compiler.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/sched.h>

#include "../shim/ikvf-abi.h"

/* Number of persistent detached workers launched on every load. */
#define IKVF_TEST_PERSISTENT_WORKERS	8U

/* Tail-loop iterations inside short-lived detached threads before exit. */
#define IKVF_TEST_SHORT_TAIL_SPINS	200000U

/* Tail-loop iterations inside persistent detached threads before exit. */
#define IKVF_TEST_WORKER_TAIL_SPINS	200000U

/*
 * Number of short-lived detached threads to spawn and drain during init.
 * Defaults to 0; pass count=1000 on a single load for the 1000-thread test.
 */
static int ikvf_test_short_count;
module_param_named(count, ikvf_test_short_count, int, 0444);
MODULE_PARM_DESC(count, "Number of short-lived detached threads to spawn and drain in init");

/*
 * When nonzero, module init drains its 8 persistent workers and returns -EIO
 * to test module-text safety on init failure.
 */
static int ikvf_test_fail_init;
module_param_named(fail_init, ikvf_test_fail_init, int, 0444);
MODULE_PARM_DESC(fail_init, "Wait for workers and deliberately fail init with -EIO when nonzero");

/* Spinlock protecting stop-flag publication for the persistent workers. */
static struct ikvf_spinlock ikvf_test_stop_lock = {
	{ 0 }, IKVF_LOCK_RANK_DEVICE, "ikvf-test-thread-stop", 0U, 0U
};

/* Wait queue slept on by persistent workers until exit or fail_init. */
static struct ikvf_wait_queue ikvf_test_stop_wq;

/* Nonzero once persistent workers should exit; synchronized with stop_lock. */
static atomic_t ikvf_test_stop;

/* Number of short-lived detached threads that entered their entry function. */
static atomic_t ikvf_test_short_started;

/* Number of short-lived detached threads that reached the end of their body. */
static atomic_t ikvf_test_short_finished;

/* Number of persistent workers successfully created and started in init. */
static int ikvf_test_worker_created;

/* Number of persistent workers that entered their entry function. */
static atomic_t ikvf_test_worker_started;

/* Number of persistent workers that completed their wait loop before tail spin. */
static atomic_t ikvf_test_worker_finished;

static void ikvf_test_short_entry(void *arg);
static void ikvf_test_worker_entry(void *arg);
static void ikvf_test_drain_workers(void);
static int __init ikvf_test_thread_init(void);
static void __exit ikvf_test_thread_exit(void);

/* Runs a short-lived detached thread with a tail loop inside this module's text. */
static void
ikvf_test_short_entry(
	void *arg)
{
	unsigned int spin;

	(void)arg;

	/* Records entry into this module's text. */
	atomic_inc(&ikvf_test_short_started);

	/* Widens the window before marking completion so early thread_end fails. */
	for (spin = 0U; spin < IKVF_TEST_SHORT_TAIL_SPINS; spin++)
		barrier();

	/* Marks body completion, then spins again inside module text before return. */
	atomic_inc(&ikvf_test_short_finished);

	for (spin = 0U; spin < IKVF_TEST_SHORT_TAIL_SPINS; spin++)
		barrier();
}

/* Sleeps until stopped, then spins in this module's text before returning. */
static void
ikvf_test_worker_entry(
	void *arg)
{
	unsigned long flags;
	unsigned int spin;
	ikvf_u64 observed;
	int stopping;

	(void)arg;

	/* Records worker entry. */
	atomic_inc(&ikvf_test_worker_started);

	/* Waits until exit or fail_init signals stop. */
	flags = ikvf_spin_lock_irqsave(&ikvf_test_stop_lock);

	for (;;) {
		stopping = atomic_read_acquire(&ikvf_test_stop);
		if (stopping != 0)
			break;

		observed = ikvf_waitq_sequence(&ikvf_test_stop_wq);
		stopping = atomic_read_acquire(&ikvf_test_stop);
		if (stopping != 0)
			break;

		(void)ikvf_waitq_sleep(&ikvf_test_stop_wq,
				       &ikvf_test_stop_lock,
				       observed,
				       0ULL,
				       0U);
	}

	ikvf_spin_unlock_irqrestore(&ikvf_test_stop_lock, flags);

	/* Marks body completion and executes a long tail loop in module text. */
	atomic_inc(&ikvf_test_worker_finished);

	for (spin = 0U; spin < IKVF_TEST_WORKER_TAIL_SPINS; spin++)
		barrier();
}

/* Signals all persistent workers to stop and waits until every one returns. */
static void
ikvf_test_drain_workers(void)
{
	unsigned long flags;
	int finished;

	/* Publishes stop under the condition lock and wakes all persistent workers. */
	flags = ikvf_spin_lock_irqsave(&ikvf_test_stop_lock);

	atomic_set_release(&ikvf_test_stop, 1);
	ikvf_waitq_wake_all(&ikvf_test_stop_wq);

	ikvf_spin_unlock_irqrestore(&ikvf_test_stop_lock, flags);

	/* Blocks until every external thread has returned to ikvf.ko text. */
	ikvf_driver_wait_threads();

	/* Verifies every started worker actually ran to completion before drain returned. */
	finished = atomic_read(&ikvf_test_worker_finished);
	if (finished != ikvf_test_worker_created) {
		pr_err("ikvf-test-thread: FAILED worker drain incomplete (created=%d finished=%d)\n",
		       ikvf_test_worker_created,
		       finished);
	}
}

/* Initializes the test module, runs optional count= batch, and spawns 8 workers. */
static int __init
ikvf_test_thread_init(void)
{
	struct ikvf_thread *thread;
	int created_short;
	int started_short;
	int finished_short;
	int index;
	int error;
	unsigned int worker_idx;

	/* Rejects a negative short-thread count. */
	if (ikvf_test_short_count < 0)
		return -EINVAL;

	/* Initializes shared wait queue and counters. */
	ikvf_waitq_init(&ikvf_test_stop_wq, "ikvf-test-thread-stop");
	atomic_set(&ikvf_test_stop, 0);
	atomic_set(&ikvf_test_short_started, 0);
	atomic_set(&ikvf_test_short_finished, 0);
	atomic_set(&ikvf_test_worker_started, 0);
	atomic_set(&ikvf_test_worker_finished, 0);
	ikvf_test_worker_created = 0;

	/* Runs the one-shot batch of short-lived detached threads when count > 0. */
	if (ikvf_test_short_count > 0) {
		created_short = 0;
		for (index = 0; index < ikvf_test_short_count; index++) {
			thread = NULL;
			error = ikvf_kthread_create(ikvf_test_short_entry,
						    NULL,
						    IKVF_SCHED_PRIORITY_DEFAULT,
						    &thread);
			if (error != 0)
				break;

			created_short++;
			ikvf_kern_thread_start_detached(thread);
		}

		/* Waits until every short-lived external thread returns to ikvf.ko. */
		ikvf_driver_wait_threads();

		started_short = atomic_read(&ikvf_test_short_started);
		finished_short = atomic_read(&ikvf_test_short_finished);
		pr_info("ikvf-test-thread: short created=%d started=%d finished=%d\n",
			created_short,
			started_short,
			finished_short);

		if (created_short != ikvf_test_short_count ||
		    started_short != ikvf_test_short_count ||
		    finished_short != ikvf_test_short_count) {
			pr_err("ikvf-test-thread: FAILED short threads incomplete (want=%d created=%d started=%d finished=%d)\n",
			       ikvf_test_short_count,
			       created_short,
			       started_short,
			       finished_short);
			return -EIO;
		}
	}

	/* Spawns 8 persistent detached workers that run until exit or fail_init. */
	for (worker_idx = 0U; worker_idx < IKVF_TEST_PERSISTENT_WORKERS; worker_idx++) {
		thread = NULL;
		error = ikvf_kthread_create(ikvf_test_worker_entry,
					    NULL,
					    IKVF_SCHED_PRIORITY_DEFAULT,
					    &thread);
		if (error != 0) {
			ikvf_test_drain_workers();
			return -error;
		}

		ikvf_test_worker_created++;
		ikvf_kern_thread_start_detached(thread);
	}

	/* Exercises init-failure teardown by draining all workers before returning -EIO. */
	if (ikvf_test_fail_init != 0) {
		ikvf_test_drain_workers();
		return -EIO;
	}

	/* Succeeded: all 8 persistent workers are live until module unload. */
	return 0;
}

/* Stops all persistent workers and drains external threads before unload. */
static void __exit
ikvf_test_thread_exit(void)
{
	/* Stops workers and waits for every thread to leave this module's text. */
	ikvf_test_drain_workers();
}

module_init(ikvf_test_thread_init);
module_exit(ikvf_test_thread_exit);

MODULE_AUTHOR("Awe Morris");
MODULE_DESCRIPTION("IKVF detached thread lifecycle test module");
MODULE_LICENSE("GPL and additional rights");
