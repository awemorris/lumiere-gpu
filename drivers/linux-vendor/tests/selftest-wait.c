/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Built-in wait-queue and kernel-thread self-tests for ikvf.ko.
 *
 * Exercises lost-wakeup immunity, sequence/lock/IRQ contracts, hrtimer
 * deadline accuracy, overflowing deadline saturation, signal handling,
 * hard-IRQ wakeups, and mmap-context deadlock protection.  Before returning
 * (on success or failure), waits for THIS_MODULE refcount to return to its
 * entry value so immediate rmmod or -EIO init failure never unmaps live
 * module text.
 */

#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/hrtimer.h>
#include <linux/irqflags.h>
#include <linux/kthread.h>
#include <linux/limits.h>
#include <linux/module.h>
#include <linux/pid.h>
#include <linux/preempt.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/sched/signal.h>
#include <linux/signal.h>
#include <linux/spinlock.h>
#include <linux/time64.h>

#include "../shim/ikvf-abi.h"
#include "../shim/internal.h"

/* Round-trip wakeups exchanged between two threads in the lost-wakeup test. */
#define IKVF_WAIT_PINGPONG_ROUNDS	100000U

/* Per-round timeout (5 seconds) for the lost-wakeup test. */
#define IKVF_WAIT_PINGPONG_TIMEOUT_NS	(5ULL * NSEC_PER_SEC)

/* Watchdog polling interval (500 ms) for the lost-wakeup test. */
#define IKVF_WAIT_WATCHDOG_MS		500U

/* Samples collected per deadline interval in the timer accuracy test. */
#define IKVF_WAIT_DEADLINE_SAMPLES	100U

/* Maximum acceptable median timer lateness (10 milliseconds). */
#define IKVF_WAIT_MEDIAN_MAX_NS		(10ULL * NSEC_PER_MSEC)

/* Delay before waking an overflowing-deadline waiter (100 milliseconds). */
#define IKVF_WAIT_OVERFLOW_WAKE_MS	100U

/* Minimum expected elapsed time for the 100 ms overflow wake check. */
#define IKVF_WAIT_OVERFLOW_MIN_NS	(80ULL * NSEC_PER_MSEC)

/* Maximum voluntary context switches permitted during one overflow sleep. */
#define IKVF_WAIT_OVERFLOW_MAX_NVCSW	10UL

/* Upper bound on wait iterations before treating an overflow wait as spinning. */
#define IKVF_WAIT_OVERFLOW_MAX_LOOPS	100U

/* Maximum seconds spent waiting for module refcount drain on self-test exit. */
#define IKVF_WAIT_REF_DRAIN_TIMEOUT_NS	(10ULL * NSEC_PER_SEC)

/* Total joinable threads created, started, and reaped in the thread test. */
#define IKVF_THREAD_LIFECYCLE_TOTAL	1000U

/* Concurrent threads per batch in the 1000-thread lifecycle test. */
#define IKVF_THREAD_LIFECYCLE_BATCH	20U

/* Total thread creations performed while SIGKILL is pending on the caller. */
#define IKVF_THREAD_SIGKILL_TOTAL	100U

/* Concurrent threads per batch in the SIGKILL creation test. */
#define IKVF_THREAD_SIGKILL_BATCH	10U

/* Timeout (10 seconds) for reaping a single joinable test thread. */
#define IKVF_THREAD_REAP_TIMEOUT_NS	(10ULL * NSEC_PER_SEC)

/*
 * Cumulative test pass and failure counters for the wait-queue suite.
 */
struct ikvf_wait_suite {
	unsigned int total;
	unsigned int failed;
};

/*
 * Shared state for the two-thread 100,000-round ping-pong lost-wakeup test.
 */
struct ikvf_pingpong_ctx {
	struct ikvf_wait_queue wq[2];
	struct ikvf_spinlock lock[2];
	struct hrtimer watchdog;
	atomic_t turn;
	atomic_t progress;
	atomic_t abort;
	atomic_t timed_out;
	int last_progress;
	u64 last_progress_ns;
	const char *peer_error;
	struct completion peer_done;
};

/*
 * Shared state for a delayed single-shot wait-queue wakeup helper.
 */
struct ikvf_delay_wake_ctx {
	struct ikvf_wait_queue *wq;
	atomic_t *flag;
	unsigned int delay_ms;
	struct completion done;
};

/*
 * Shared state for testing interruptible and non-interruptible waits against
 * delivered signals inside an allow_signal() kthread.
 */
struct ikvf_signal_ctx {
	struct ikvf_wait_queue wq;
	struct ikvf_spinlock lock;
	struct completion ready_intr;
	struct completion ready_unintr;
	struct completion ready_sleep_until;
	struct completion done;
	int intr_error;
	int unintr_error;
	bool intr_irqs_off;
	bool unintr_irqs_off;
	u64 unintr_elapsed_ns;
	bool sleep_until_early;
};

/*
 * Shared state for waking a wait queue from a hard-IRQ hrtimer callback.
 */
struct ikvf_irq_wake_ctx {
	struct hrtimer timer;
	struct ikvf_wait_queue wq;
	struct ikvf_spinlock lock;
	atomic_t fired;
	int saw_hardirq;
};

/*
 * Synchronization gate used to verify ikvf_thread_wait() returns EBUSY while
 * a joinable thread is still executing.
 */
struct ikvf_thread_gate_ctx {
	struct completion started;
	struct completion release;
};

/*
 * Shared state for testing ikvf_kthread_create() 100 times from a kthread
 * carrying a pending SIGKILL signal.
 */
struct ikvf_sigkill_create_ctx {
	const char *reason;
	atomic_t ran;
	struct completion done;
};

static void ikvf_wait_report(struct ikvf_wait_suite *suite, const char *name, const char *reason);
static void ikvf_sort_u64(u64 *values, unsigned int count);
static bool ikvf_check_lock_held(struct ikvf_spinlock *lock);
static int ikvf_reap_thread(struct ikvf_thread *thread, int *status_out);
static int ikvf_pingpong_peer_fn(void *data);
static enum hrtimer_restart ikvf_pingpong_watchdog_cb(struct hrtimer *timer);
static int ikvf_delay_wake_fn(void *data);
static int ikvf_signal_worker_fn(void *data);
static enum hrtimer_restart ikvf_irq_wake_timer_cb(struct hrtimer *timer);
static void ikvf_thread_count_entry(void *arg);
static void ikvf_thread_gate_entry(void *arg);
static int ikvf_sigkill_worker_fn(void *data);
static const char *ikvf_test_waitq_pingpong(void);
static const char *ikvf_test_waitq_basic(void);
static const char *ikvf_test_waitq_deadlines(void);
static const char *ikvf_test_waitq_overflow(void);
static const char *ikvf_test_waitq_signals(void);
static const char *ikvf_test_waitq_irq_wake(void);
static const char *ikvf_test_waitq_mmap_deadlock(void);
static const char *ikvf_test_thread_lifecycle(void);
static const char *ikvf_test_thread_sigkill(void);

/*
 * Runs all wait-queue self-tests and adds their totals to *total and *failed.
 *
 * Waits for THIS_MODULE refcount to return to its entry count before returning
 * so no spawned helper thread still executes ikvf.ko text during unload or
 * init-failure teardown.
 */
void
ikvf_selftest_wait_run(
	int level,
	bool skip_timed,
	unsigned int *total,
	unsigned int *failed)
{
	struct ikvf_wait_suite suite;
	const char *reason;
	u64 drain_deadline;
	u64 now;
	int initial_refs;
	int current_refs;

	suite.total = 0U;
	suite.failed = 0U;

	/* Snapshots module refcount before launching any self-test threads. */
	initial_refs = module_refcount(THIS_MODULE);

	/* 1. Exercises 100,000 ping-pong wakeups for lost-wakeup safety. */
	if (!skip_timed) {
		reason = ikvf_test_waitq_pingpong();
		ikvf_wait_report(&suite, "waitq_pingpong", reason);
	}

	/* 2. Verifies EAGAIN, 0 wakeup, EINVAL, and lock/IRQ invariants. */
	reason = ikvf_test_waitq_basic();
	ikvf_wait_report(&suite, "waitq_basic", reason);

	/* 3. Verifies 1 ms, 5 ms, and 20 ms deadline accuracy and median lateness. */
	if (!skip_timed) {
		reason = ikvf_test_waitq_deadlines();
		ikvf_wait_report(&suite, "waitq_deadlines", reason);
	}

	/* 4. Verifies overflowing and zero deadlines do not expire early or spin. */
	if (!skip_timed) {
		reason = ikvf_test_waitq_overflow();
		ikvf_wait_report(&suite, "waitq_overflow", reason);
	}

	/* 5. Verifies signal wakeup for interruptible waits and immunity otherwise. */
	if (!skip_timed) {
		reason = ikvf_test_waitq_signals();
		ikvf_wait_report(&suite, "waitq_signals", reason);
	}

	/* 6. Verifies waitq_wake_all() from hard-IRQ hrtimer callback context. */
	reason = ikvf_test_waitq_irq_wake();
	ikvf_wait_report(&suite, "waitq_irq_wake", reason);

	/* 7. Verifies WARN_ONCE and EDEADLK inside IKVF_CALL_MMAP at level 2. */
	if (level >= 2) {
		reason = ikvf_test_waitq_mmap_deadlock();
		ikvf_wait_report(&suite, "waitq_mmap_deadlock", reason);
	}

	/* 8. Verifies 1000 joinable threads, EBUSY before completion, and pid/tid. */
	reason = ikvf_test_thread_lifecycle();
	ikvf_wait_report(&suite, "thread_lifecycle", reason);

	/* 9. Verifies 100 kthread_create() calls succeed while SIGKILL is pending. */
	reason = ikvf_test_thread_sigkill();
	ikvf_wait_report(&suite, "thread_sigkill", reason);

	/*
	 * Waits until every helper kthread has dropped its THIS_MODULE reference
	 * inside vmlinux before returning to module_init, whether tests passed
	 * or failed.
	 */
	drain_deadline = ikvf_clock_ticks() + IKVF_WAIT_REF_DRAIN_TIMEOUT_NS;
	for (;;) {
		current_refs = module_refcount(THIS_MODULE);
		if (current_refs == initial_refs)
			break;

		if (current_refs < initial_refs) {
			WARN(1,
			     "ikvf-selftest: module refcount %d fell below entry %d\n",
			     current_refs,
			     initial_refs);
			ikvf_wait_report(&suite, "wait_refcount_drain", "module refcount underflow");
			break;
		}

		now = ikvf_clock_ticks();
		if (now >= drain_deadline) {
			WARN(1,
			     "ikvf-selftest: module refcount %d did not return to %d within 10s\n",
			     current_refs,
			     initial_refs);
			ikvf_wait_report(&suite, "wait_refcount_drain", "module refcount did not return");
			break;
		}

		msleep(5U);
	}

	/* Adds wait-suite counts to the caller's overall totals. */
	*total += suite.total;
	*failed += suite.failed;
}

/* Logs one wait-suite test outcome and updates counters. */
static void
ikvf_wait_report(
	struct ikvf_wait_suite *suite,
	const char *name,
	const char *reason)
{
	/* Counts every executed wait-suite item. */
	suite->total++;

	/* Prints ok or FAILED using the shared selftest log format. */
	if (reason == NULL) {
		pr_info("ikvf-selftest: %s ok\n", name);
	} else {
		suite->failed++;
		pr_info("ikvf-selftest: %s FAILED %s\n", name, reason);
	}
}

/* Sorts an array of unsigned 64-bit values in ascending order via insertion sort. */
static void
ikvf_sort_u64(
	u64 *values,
	unsigned int count)
{
	unsigned int outer;
	unsigned int inner;
	u64 key;

	/* Inserts each element into the sorted prefix values[0..outer-1]. */
	for (outer = 1U; outer < count; outer++) {
		key = values[outer];
		inner = outer;
		while (inner > 0U && values[inner - 1U] > key) {
			values[inner] = values[inner - 1U];
			inner--;
		}
		values[inner] = key;
	}
}

/* Reports whether lock is currently held (always true on uniprocessor builds). */
static bool
ikvf_check_lock_held(
	struct ikvf_spinlock *lock)
{
#ifdef CONFIG_SMP
	spinlock_t *native;
	int locked;

	/* Inspects the native spinlock state on SMP kernels. */
	native = (spinlock_t *)lock->space;
	locked = spin_is_locked(native);
	if (locked != 0)
		return true;

	/* Lock is unexpectedly unlocked. */
	return false;
#else
	(void)lock;

	/* Uniprocessor spinlocks carry no lock state word. */
	return true;
#endif
}

/* Executes the peer side of the 100,000-round ping-pong wakeup test. */
static int
ikvf_pingpong_peer_fn(
	void *data)
{
	struct ikvf_pingpong_ctx *ctx;
	unsigned long flags;
	unsigned int round;
	ikvf_u64 observed;
	int error;
	int current_turn;
	int aborted;

	ctx = (struct ikvf_pingpong_ctx *)data;

	/* Waits for turn 1, then hands turn 0 back without holding lock[0]. */
	for (round = 0U; round < IKVF_WAIT_PINGPONG_ROUNDS; round++) {
		flags = ikvf_spin_lock_irqsave(&ctx->lock[1]);

		for (;;) {
			aborted = atomic_read_acquire(&ctx->abort);
			if (aborted != 0)
				break;

			observed = ikvf_waitq_sequence(&ctx->wq[1]);
			current_turn = atomic_read_acquire(&ctx->turn);
			if (current_turn == 1)
				break;

			error = ikvf_waitq_sleep(&ctx->wq[1],
						 &ctx->lock[1],
						 observed,
						 0ULL,
						 0U);
			if (error != 0 && error != EAGAIN) {
				ctx->peer_error = "peer unexpected sleep error";
				atomic_set_release(&ctx->abort, 1);
				break;
			}
		}

		ikvf_spin_unlock_irqrestore(&ctx->lock[1], flags);

		aborted = atomic_read_acquire(&ctx->abort);
		if (aborted != 0) {
			ikvf_waitq_wake_all(&ctx->wq[0]);
			break;
		}

		/* Publishes turn 0 and wakes the coordinator locklessly. */
		atomic_set_release(&ctx->turn, 0);
		ikvf_waitq_wake_all(&ctx->wq[0]);
	}

	/* Signals completion and releases THIS_MODULE from vmlinux. */
	complete(&ctx->peer_done);
	module_put_and_kthread_exit(0);
}

/* Aborts the ping-pong test if no round completes within 5 seconds. */
static enum hrtimer_restart
ikvf_pingpong_watchdog_cb(
	struct hrtimer *timer)
{
	struct ikvf_pingpong_ctx *ctx;
	u64 now;
	int current_progress;

	ctx = container_of(timer, struct ikvf_pingpong_ctx, watchdog);
	now = ikvf_clock_ticks();
	current_progress = atomic_read(&ctx->progress);

	/* Resets the stall clock whenever the round counter has advanced. */
	if (current_progress != ctx->last_progress) {
		ctx->last_progress = current_progress;
		ctx->last_progress_ns = now;
		hrtimer_forward_now(timer, ms_to_ktime(IKVF_WAIT_WATCHDOG_MS));
		return HRTIMER_RESTART;
	}

	/* Aborts and wakes both sides if a single round stalled beyond 5 seconds. */
	if (now - ctx->last_progress_ns >= IKVF_WAIT_PINGPONG_TIMEOUT_NS) {
		atomic_set_release(&ctx->timed_out, 1);
		atomic_set_release(&ctx->abort, 1);
		ikvf_waitq_wake_all(&ctx->wq[0]);
		ikvf_waitq_wake_all(&ctx->wq[1]);
		return HRTIMER_NORESTART;
	}

	/* Continues monitoring until the test finishes or stalls. */
	hrtimer_forward_now(timer, ms_to_ktime(IKVF_WAIT_WATCHDOG_MS));
	return HRTIMER_RESTART;
}

/* Sleeps delay_ms, sets *flag if provided, and wakes the target wait queue. */
static int
ikvf_delay_wake_fn(
	void *data)
{
	struct ikvf_delay_wake_ctx *ctx;

	ctx = (struct ikvf_delay_wake_ctx *)data;

	/* Waits so the target thread enters waitq_sleep() before wakeup. */
	msleep(ctx->delay_ms);

	/* Publishes the wake flag and wakes the target queue locklessly. */
	if (ctx->flag != NULL)
		atomic_set_release(ctx->flag, 1);
	ikvf_waitq_wake_all(ctx->wq);

	/* Signals completion and releases THIS_MODULE from vmlinux. */
	complete(&ctx->done);
	module_put_and_kthread_exit(0);
}

/* Exercises interruptible and non-interruptible sleeps while SIGUSR1 arrives. */
static int
ikvf_signal_worker_fn(
	void *data)
{
	struct ikvf_signal_ctx *ctx;
	unsigned long flags;
	ikvf_u64 observed;
	ikvf_u64 start_ns;
	ikvf_u64 deadline;
	ikvf_u64 after_ns;

	ctx = (struct ikvf_signal_ctx *)data;

	/* Enables SIGUSR1 delivery for this kernel thread. */
	allow_signal(SIGUSR1);

	/* Part 1: interruptible wait must return EINTR when SIGUSR1 arrives. */
	flags = ikvf_spin_lock_irqsave(&ctx->lock);

	observed = ikvf_waitq_sequence(&ctx->wq);
	deadline = ikvf_clock_ticks() + IKVF_WAIT_PINGPONG_TIMEOUT_NS;
	complete(&ctx->ready_intr);
	ctx->intr_error = ikvf_waitq_sleep(&ctx->wq,
					   &ctx->lock,
					   observed,
					   deadline,
					   IKVF_WAITQ_INTERRUPTIBLE);
	ctx->intr_irqs_off = irqs_disabled();

	ikvf_spin_unlock_irqrestore(&ctx->lock, flags);
	flush_signals(current);

	/* Part 2: non-interruptible wait must ignore SIGUSR1 until timeout. */
	flags = ikvf_spin_lock_irqsave(&ctx->lock);

	observed = ikvf_waitq_sequence(&ctx->wq);
	start_ns = ikvf_clock_ticks();
	deadline = start_ns + ikvf_kern_ms_to_ticks(150ULL);
	complete(&ctx->ready_unintr);
	ctx->unintr_error = ikvf_waitq_sleep(&ctx->wq,
					     &ctx->lock,
					     observed,
					     deadline,
					     0U);
	ctx->unintr_irqs_off = irqs_disabled();
	after_ns = ikvf_clock_ticks();
	ctx->unintr_elapsed_ns = after_ns - start_ns;

	ikvf_spin_unlock_irqrestore(&ctx->lock, flags);
	flush_signals(current);

	/* Part 3: kern_thread_sleep_until must ignore SIGUSR1 until deadline. */
	start_ns = ikvf_clock_ticks();
	deadline = start_ns + ikvf_kern_ms_to_ticks(100ULL);
	complete(&ctx->ready_sleep_until);
	ikvf_kern_thread_sleep_until(deadline);
	after_ns = ikvf_clock_ticks();
	ctx->sleep_until_early = false;
	if (after_ns < deadline)
		ctx->sleep_until_early = true;

	flush_signals(current);
	disallow_signal(SIGUSR1);

	/* Signals completion and releases THIS_MODULE from vmlinux. */
	complete(&ctx->done);
	module_put_and_kthread_exit(0);
}

/* Fires in hard-IRQ hrtimer context to wake the test waiter. */
static enum hrtimer_restart
ikvf_irq_wake_timer_cb(
	struct hrtimer *timer)
{
	struct ikvf_irq_wake_ctx *ctx;

	ctx = container_of(timer, struct ikvf_irq_wake_ctx, timer);

	/* Records hard-IRQ context and issues a lockless wakeup. */
	ctx->saw_hardirq = (int)in_hardirq();
	atomic_set_release(&ctx->fired, 1);
	ikvf_waitq_wake_all(&ctx->wq);

	/* Single-shot timer does not re-arm. */
	return HRTIMER_NORESTART;
}

/* Exercises 100,000 ping-pong lockless wakeups between two threads. */
static const char *
ikvf_test_waitq_pingpong(void)
{
	struct ikvf_pingpong_ctx ctx;
	struct task_struct *peer;
	const char *reason;
	unsigned long flags;
	unsigned int round;
	ikvf_u64 observed;
	ikvf_u64 round_start;
	ikvf_u64 round_end;
	int error;
	int current_turn;
	int aborted;
	int timed_out;
	bool spawn_err;

	/* Initializes both wait queues, spinlocks, watchdog, and handoff state. */
	ikvf_waitq_init(&ctx.wq[0], "selftest-pp-0");
	ikvf_waitq_init(&ctx.wq[1], "selftest-pp-1");
	ikvf_spin_init(&ctx.lock[0], IKVF_LOCK_RANK_DEVICE, "selftest-pp-lock-0");
	ikvf_spin_init(&ctx.lock[1], IKVF_LOCK_RANK_DEVICE, "selftest-pp-lock-1");
	atomic_set(&ctx.turn, 0);
	atomic_set(&ctx.progress, 0);
	atomic_set(&ctx.abort, 0);
	atomic_set(&ctx.timed_out, 0);
	ctx.last_progress = 0;
	ctx.last_progress_ns = ikvf_clock_ticks();
	ctx.peer_error = NULL;
	init_completion(&ctx.peer_done);
	reason = NULL;

	/* Creates the peer kthread and pins THIS_MODULE before starting it. */
	peer = kthread_create(ikvf_pingpong_peer_fn, &ctx, "ikvf-pp-peer");
	spawn_err = IS_ERR(peer);
	if (spawn_err)
		return "kthread_create pingpong peer failed";

	/* Arms a single 5-second stall watchdog covering all 100,000 rounds. */
	hrtimer_setup_on_stack(&ctx.watchdog,
			       ikvf_pingpong_watchdog_cb,
			       CLOCK_MONOTONIC,
			       HRTIMER_MODE_REL_HARD);
	hrtimer_start(&ctx.watchdog,
		      ms_to_ktime(IKVF_WAIT_WATCHDOG_MS),
		      HRTIMER_MODE_REL_HARD);

	__module_get(THIS_MODULE);
	wake_up_process(peer);

	/* Exchanges 100,000 wakeups, failing if any single round exceeds 5 seconds. */
	for (round = 0U; round < IKVF_WAIT_PINGPONG_ROUNDS; round++) {
		round_start = ikvf_clock_ticks();
		atomic_set_release(&ctx.turn, 1);
		ikvf_waitq_wake_all(&ctx.wq[1]);

		flags = ikvf_spin_lock_irqsave(&ctx.lock[0]);

		for (;;) {
			aborted = atomic_read_acquire(&ctx.abort);
			if (aborted != 0)
				break;

			observed = ikvf_waitq_sequence(&ctx.wq[0]);
			current_turn = atomic_read_acquire(&ctx.turn);
			if (current_turn == 0)
				break;

			error = ikvf_waitq_sleep(&ctx.wq[0],
						 &ctx.lock[0],
						 observed,
						 0ULL,
						 0U);
			if (error != 0 && error != EAGAIN) {
				reason = "coordinator unexpected sleep error";
				atomic_set_release(&ctx.abort, 1);
				break;
			}
		}

		ikvf_spin_unlock_irqrestore(&ctx.lock[0], flags);

		aborted = atomic_read_acquire(&ctx.abort);
		if (aborted != 0) {
			ikvf_waitq_wake_all(&ctx.wq[1]);
			break;
		}

		round_end = ikvf_clock_ticks();
		if (round_end - round_start > IKVF_WAIT_PINGPONG_TIMEOUT_NS) {
			reason = "pingpong round exceeded 5s";
			atomic_set_release(&ctx.abort, 1);
			ikvf_waitq_wake_all(&ctx.wq[1]);
			break;
		}

		atomic_inc(&ctx.progress);
	}

	/* Waits for the peer kthread and cancels the watchdog before stack unwind. */
	wait_for_completion(&ctx.peer_done);
	hrtimer_cancel(&ctx.watchdog);
	destroy_hrtimer_on_stack(&ctx.watchdog);

	/* Reports stall timeout, coordinator error, or peer error if any occurred. */
	timed_out = atomic_read_acquire(&ctx.timed_out);
	if (timed_out != 0)
		return "pingpong stalled (>5s)";

	if (reason != NULL)
		return reason;

	if (ctx.peer_error != NULL)
		return ctx.peer_error;

	/* Succeeded: all 100,000 ping-pong wakeups completed without loss. */
	return NULL;
}

/* Verifies EAGAIN, woken 0, EINVAL, deadline saturation, and lock/IRQ contracts. */
static const char *
ikvf_test_waitq_basic(void)
{
	struct ikvf_wait_queue wq;
	struct ikvf_spinlock lock;
	struct ikvf_delay_wake_ctx wake_ctx;
	struct task_struct *waker;
	unsigned long flags;
	unsigned long nvcsw_before;
	unsigned long nvcsw_after;
	ikvf_u64 observed;
	ikvf_u64 after_seq;
	ikvf_u64 deadline;
	ikvf_u64 now;
	ikvf_u64 max_u64;
	int error;
	bool irqs_off;
	bool locked;
	bool spawn_err;

	max_u64 = ~(ikvf_u64)0ULL;
	ikvf_waitq_init(&wq, "selftest-basic-wq");
	ikvf_spin_init(&lock, IKVF_LOCK_RANK_DEVICE, "selftest-basic-lock");

	/* Verifies NULL lock returns EINVAL. */
	error = ikvf_waitq_sleep(&wq, NULL, 0ULL, 0ULL, 0U);
	if (error != EINVAL)
		return "null lock != EINVAL";

	/* Verifies NULL queue and unknown flags return EINVAL with lock and IRQs intact. */
	flags = ikvf_spin_lock_irqsave(&lock);

	error = ikvf_waitq_sleep(NULL, &lock, 0ULL, 0ULL, 0U);
	irqs_off = irqs_disabled();
	locked = ikvf_check_lock_held(&lock);
	if (error != EINVAL || !irqs_off || !locked) {
		ikvf_spin_unlock_irqrestore(&lock, flags);
		return "null queue EINVAL/lock/irq failed";
	}

	observed = ikvf_waitq_sequence(&wq);
	error = ikvf_waitq_sleep(&wq, &lock, observed, 0ULL, 0x0002U);
	irqs_off = irqs_disabled();
	locked = ikvf_check_lock_held(&lock);
	if (error != EINVAL || !irqs_off || !locked) {
		ikvf_spin_unlock_irqrestore(&lock, flags);
		return "bad flag EINVAL/lock/irq failed";
	}

	/* Verifies EAGAIN when woken after observing sequence, without sleeping. */
	observed = ikvf_waitq_sequence(&wq);
	ikvf_waitq_wake_all(&wq);
	nvcsw_before = current->nvcsw;
	error = ikvf_waitq_sleep(&wq, &lock, observed, 0ULL, 0U);
	nvcsw_after = current->nvcsw;
	irqs_off = irqs_disabled();
	locked = ikvf_check_lock_held(&lock);

	ikvf_spin_unlock_irqrestore(&lock, flags);

	if (error != EAGAIN)
		return "stale sequence != EAGAIN";

	if (nvcsw_after != nvcsw_before)
		return "EAGAIN path slept";

	if (!irqs_off || !locked)
		return "EAGAIN lost lock or IRQ state";

	/* Verifies unlocking restored local interrupts. */
	irqs_off = irqs_disabled();
	if (irqs_off)
		return "unlock did not restore IRQs after EAGAIN";

	/* Verifies waking from an actual sleep returns 0 with lock held and IRQs off. */
	wake_ctx.wq = &wq;
	wake_ctx.flag = NULL;
	wake_ctx.delay_ms = 20U;
	init_completion(&wake_ctx.done);

	waker = kthread_create(ikvf_delay_wake_fn, &wake_ctx, "ikvf-basic-wake");
	spawn_err = IS_ERR(waker);
	if (spawn_err)
		return "kthread_create basic waker failed";

	flags = ikvf_spin_lock_irqsave(&lock);

	observed = ikvf_waitq_sequence(&wq);
	deadline = ikvf_clock_ticks() + IKVF_WAIT_PINGPONG_TIMEOUT_NS;
	__module_get(THIS_MODULE);
	wake_up_process(waker);
	error = ikvf_waitq_sleep(&wq,
				 &lock,
				 observed,
				 deadline,
				 0U);
	irqs_off = irqs_disabled();
	locked = ikvf_check_lock_held(&lock);
	after_seq = ikvf_waitq_sequence(&wq);

	ikvf_spin_unlock_irqrestore(&lock, flags);
	wait_for_completion(&wake_ctx.done);

	if (error != 0)
		return "woken sleep != 0";

	if (after_seq == observed)
		return "sequence did not advance on wakeup";

	if (!irqs_off || !locked)
		return "woken sleep lost lock or IRQ state";

	/* Verifies unlocking restored local interrupts. */
	irqs_off = irqs_disabled();
	if (irqs_off)
		return "unlock did not restore IRQs after sleep";

	/* Verifies syscall_restart_deadline_after validation and saturation. */
	error = ikvf_syscall_restart_deadline_after(100ULL, NULL);
	if (error != EINVAL)
		return "deadline_after NULL != EINVAL";

	now = ikvf_clock_ticks();
	error = ikvf_syscall_restart_deadline_after(1000000ULL, &deadline);
	if (error != 0 || deadline < now + 1000000ULL)
		return "deadline_after normal mismatch";

	error = ikvf_syscall_restart_deadline_after(max_u64, &deadline);
	if (error != 0 || deadline != max_u64)
		return "deadline_after UINT64_MAX did not saturate";

	error = ikvf_syscall_restart_deadline_after(max_u64 - 1ULL, &deadline);
	if (error != 0 || deadline != max_u64)
		return "deadline_after UINT64_MAX-1 did not saturate";

	/* Succeeded: all basic waitq and deadline-helper checks passed. */
	return NULL;
}

/* Verifies 1 ms, 5 ms, and 20 ms deadlines never return early and stay within 10 ms median. */
static const char *
ikvf_test_waitq_deadlines(void)
{
	static const unsigned int intervals_ms[3] = { 1U, 5U, 20U };
	u64 lateness[IKVF_WAIT_DEADLINE_SAMPLES];
	struct ikvf_wait_queue wq;
	struct ikvf_spinlock lock;
	unsigned long flags;
	unsigned int case_idx;
	unsigned int sample;
	unsigned int ms;
	ikvf_u64 observed;
	ikvf_u64 now;
	ikvf_u64 deadline;
	ikvf_u64 after;
	u64 median_ns;
	u64 max_ns;
	int error;
	bool irqs_off;
	bool locked;

	ikvf_waitq_init(&wq, "selftest-deadline-wq");
	ikvf_spin_init(&lock, IKVF_LOCK_RANK_DEVICE, "selftest-deadline-lock");

	/* Measures 100 timed waitq_sleep() calls at each interval. */
	for (case_idx = 0U; case_idx < 3U; case_idx++) {
		ms = intervals_ms[case_idx];

		for (sample = 0U; sample < IKVF_WAIT_DEADLINE_SAMPLES; sample++) {
			flags = ikvf_spin_lock_irqsave(&lock);

			observed = ikvf_waitq_sequence(&wq);
			now = ikvf_clock_ticks();
			deadline = now + ikvf_kern_ms_to_ticks((ikvf_u64)ms);
			error = ikvf_waitq_sleep(&wq, &lock, observed, deadline, 0U);
			after = ikvf_clock_ticks();
			irqs_off = irqs_disabled();
			locked = ikvf_check_lock_held(&lock);

			ikvf_spin_unlock_irqrestore(&lock, flags);

			if (error != ETIMEDOUT)
				return "timed sleep != ETIMEDOUT";

			if (!irqs_off || !locked)
				return "timed sleep lost lock or IRQ state";

			if (after < deadline)
				return "timed sleep returned before deadline";

			lateness[sample] = (u64)(after - deadline);
		}

		/* Records the median and worst lateness for this interval. */
		ikvf_sort_u64(lateness, IKVF_WAIT_DEADLINE_SAMPLES);
		median_ns = (lateness[49] + lateness[50]) / 2ULL;
		max_ns = lateness[IKVF_WAIT_DEADLINE_SAMPLES - 1U];
		pr_info("ikvf-selftest: deadline %ums median_late_us %llu max_late_us %llu\n",
			ms,
			(unsigned long long)(median_ns / 1000ULL),
			(unsigned long long)(max_ns / 1000ULL));

		if (median_ns > IKVF_WAIT_MEDIAN_MAX_NS)
			return "median deadline lateness exceeded 10ms";
	}

	/* Verifies kern_thread_sleep_until() immediate return for 0 and past deadlines. */
	now = ikvf_clock_ticks();
	ikvf_kern_thread_sleep_until(0ULL);
	if (now > 1000ULL)
		ikvf_kern_thread_sleep_until(now - 1000ULL);
	after = ikvf_clock_ticks();
	if (after - now > ikvf_kern_ms_to_ticks(50ULL))
		return "sleep_until(0/past) did not return promptly";

	/* Verifies kern_thread_sleep_until() never returns before a 5 ms deadline. */
	for (sample = 0U; sample < 5U; sample++) {
		deadline = ikvf_clock_ticks() + ikvf_kern_ms_to_ticks(5ULL);
		ikvf_kern_thread_sleep_until(deadline);
		after = ikvf_clock_ticks();
		if (after < deadline)
			return "sleep_until returned before deadline";
	}

	/* Succeeded: all deadline intervals met accuracy and non-early requirements. */
	return NULL;
}

/* Verifies INT64_MAX, INT64_MAX+1, UINT64_MAX-1, UINT64_MAX, and 0 sleep until woken. */
static const char *
ikvf_test_waitq_overflow(void)
{
	ikvf_u64 cases[5];
	struct ikvf_wait_queue wq;
	struct ikvf_spinlock lock;
	struct ikvf_delay_wake_ctx wake_ctx;
	struct task_struct *waker;
	atomic_t woken;
	unsigned long flags;
	unsigned long nvcsw_before;
	unsigned long nvcsw_delta;
	unsigned int index;
	unsigned int loops;
	ikvf_u64 observed;
	ikvf_u64 start_ns;
	ikvf_u64 elapsed_ns;
	int error;
	int flag_val;
	bool spawn_err;

	cases[0] = (ikvf_u64)S64_MAX;
	cases[1] = (ikvf_u64)S64_MAX + 1ULL;
	cases[2] = (~(ikvf_u64)0ULL) - 1ULL;
	cases[3] = ~(ikvf_u64)0ULL;
	cases[4] = 0ULL;

	ikvf_waitq_init(&wq, "selftest-overflow-wq");
	ikvf_spin_init(&lock, IKVF_LOCK_RANK_DEVICE, "selftest-overflow-lock");

	/* Sleeps on each overflowing or zero deadline until a 100 ms waker fires. */
	for (index = 0U; index < 5U; index++) {
		atomic_set(&woken, 0);
		wake_ctx.wq = &wq;
		wake_ctx.flag = &woken;
		wake_ctx.delay_ms = IKVF_WAIT_OVERFLOW_WAKE_MS;
		init_completion(&wake_ctx.done);

		waker = kthread_create(ikvf_delay_wake_fn, &wake_ctx, "ikvf-ovf-wake");
		spawn_err = IS_ERR(waker);
		if (spawn_err)
			return "kthread_create overflow waker failed";

		start_ns = ikvf_clock_ticks();
		nvcsw_before = current->nvcsw;
		loops = 0U;
		error = 0;

		__module_get(THIS_MODULE);
		wake_up_process(waker);

		flags = ikvf_spin_lock_irqsave(&lock);

		for (;;) {
			flag_val = atomic_read_acquire(&woken);
			if (flag_val != 0)
				break;

			observed = ikvf_waitq_sequence(&wq);
			flag_val = atomic_read_acquire(&woken);
			if (flag_val != 0)
				break;

			loops++;
			if (loops >= IKVF_WAIT_OVERFLOW_MAX_LOOPS) {
				error = ELOOP;
				break;
			}

			error = ikvf_waitq_sleep(&wq, &lock, observed, cases[index], 0U);
			if (error != 0 && error != EAGAIN)
				break;
		}

		ikvf_spin_unlock_irqrestore(&lock, flags);

		elapsed_ns = ikvf_clock_ticks() - start_ns;
		nvcsw_delta = current->nvcsw - nvcsw_before;
		flag_val = atomic_read_acquire(&woken);

		/* Always joins the waker before returning on either pass or fail. */
		wait_for_completion(&wake_ctx.done);

		if (error == ELOOP)
			return "overflow deadline spun instead of sleeping";

		if (error != 0)
			return "overflow deadline returned non-zero";

		if (flag_val == 0)
			return "overflow deadline returned before wake";

		if (elapsed_ns < IKVF_WAIT_OVERFLOW_MIN_NS)
			return "overflow deadline returned early";

		if (nvcsw_delta >= IKVF_WAIT_OVERFLOW_MAX_NVCSW)
			return "overflow deadline exceeded nvcsw limit";

		if (loops >= IKVF_WAIT_OVERFLOW_MAX_NVCSW)
			return "overflow deadline looped repeatedly";
	}

	/* Succeeded: all five overflowing/zero deadlines slept quietly until woken. */
	return NULL;
}

/* Verifies SIGUSR1 wakes interruptible waits with EINTR and leaves others asleep. */
static const char *
ikvf_test_waitq_signals(void)
{
	struct ikvf_signal_ctx ctx;
	struct task_struct *worker;
	bool spawn_err;

	ikvf_waitq_init(&ctx.wq, "selftest-sig-wq");
	ikvf_spin_init(&ctx.lock, IKVF_LOCK_RANK_DEVICE, "selftest-sig-lock");
	init_completion(&ctx.ready_intr);
	init_completion(&ctx.ready_unintr);
	init_completion(&ctx.ready_sleep_until);
	init_completion(&ctx.done);
	ctx.intr_error = 0;
	ctx.unintr_error = 0;
	ctx.intr_irqs_off = false;
	ctx.unintr_irqs_off = false;
	ctx.unintr_elapsed_ns = 0ULL;
	ctx.sleep_until_early = false;

	/* Starts the signal-enabled worker kthread with THIS_MODULE pinned. */
	worker = kthread_create(ikvf_signal_worker_fn, &ctx, "ikvf-sig-worker");
	spawn_err = IS_ERR(worker);
	if (spawn_err)
		return "kthread_create signal worker failed";

	__module_get(THIS_MODULE);
	wake_up_process(worker);

	/* Sends SIGUSR1 while worker sleeps interruptibly. */
	wait_for_completion(&ctx.ready_intr);
	msleep(20U);
	(void)send_sig(SIGUSR1, worker, 1);

	/* Sends SIGUSR1 while worker sleeps non-interruptibly in waitq_sleep. */
	wait_for_completion(&ctx.ready_unintr);
	msleep(20U);
	(void)send_sig(SIGUSR1, worker, 1);

	/* Sends SIGUSR1 while worker sleeps in kern_thread_sleep_until. */
	wait_for_completion(&ctx.ready_sleep_until);
	msleep(20U);
	(void)send_sig(SIGUSR1, worker, 1);

	/* Joins the worker before reading its final results. */
	wait_for_completion(&ctx.done);

	if (ctx.intr_error != EINTR)
		return "interruptible wait did not return EINTR";

	if (!ctx.intr_irqs_off)
		return "interruptible EINTR did not keep IRQs off";

	if (ctx.unintr_error != ETIMEDOUT)
		return "non-interruptible wait did not time out";

	if (!ctx.unintr_irqs_off)
		return "non-interruptible wait did not keep IRQs off";

	if (ctx.unintr_elapsed_ns < ikvf_kern_ms_to_ticks(130ULL))
		return "non-interruptible wait woke on signal";

	if (ctx.sleep_until_early)
		return "sleep_until woke early on signal";

	/* Succeeded: signal handling matched interruptible and non-interruptible contracts. */
	return NULL;
}

/* Verifies waitq_wake_all() wakes a waiter from hard-IRQ hrtimer context. */
static const char *
ikvf_test_waitq_irq_wake(void)
{
	struct ikvf_irq_wake_ctx ctx;
	unsigned long flags;
	ikvf_u64 observed;
	ikvf_u64 deadline;
	int error;
	int fired;
	bool irqs_off;
	bool locked;

	ikvf_waitq_init(&ctx.wq, "selftest-irq-wq");
	ikvf_spin_init(&ctx.lock, IKVF_LOCK_RANK_DEVICE, "selftest-irq-lock");
	atomic_set(&ctx.fired, 0);
	ctx.saw_hardirq = 0;

	/* Sets up a hard-IRQ hrtimer on the stack to issue waitq_wake_all(). */
	hrtimer_setup_on_stack(&ctx.timer,
			       ikvf_irq_wake_timer_cb,
			       CLOCK_MONOTONIC,
			       HRTIMER_MODE_REL_HARD);

	flags = ikvf_spin_lock_irqsave(&ctx.lock);

	observed = ikvf_waitq_sequence(&ctx.wq);
	deadline = ikvf_clock_ticks() + IKVF_WAIT_PINGPONG_TIMEOUT_NS;
	hrtimer_start(&ctx.timer, ms_to_ktime(20U), HRTIMER_MODE_REL_HARD);

	error = 0;
	for (;;) {
		fired = atomic_read_acquire(&ctx.fired);
		if (fired != 0)
			break;

		observed = ikvf_waitq_sequence(&ctx.wq);
		fired = atomic_read_acquire(&ctx.fired);
		if (fired != 0)
			break;

		error = ikvf_waitq_sleep(&ctx.wq, &ctx.lock, observed, deadline, 0U);
		if (error != 0 && error != EAGAIN)
			break;
	}

	irqs_off = irqs_disabled();
	locked = ikvf_check_lock_held(&ctx.lock);

	ikvf_spin_unlock_irqrestore(&ctx.lock, flags);

	/* Cancels and destroys the stack hrtimer before evaluating results. */
	hrtimer_cancel(&ctx.timer);
	destroy_hrtimer_on_stack(&ctx.timer);

	if (error != 0)
		return "hard-IRQ wake sleep failed";

	if (!irqs_off || !locked)
		return "hard-IRQ wake lost lock or IRQ state";

	/* Verifies the hard-IRQ callback actually ran in hard-IRQ context. */
	fired = atomic_read(&ctx.fired);
	if (fired == 0)
		return "hard-IRQ timer did not fire";

	if (ctx.saw_hardirq == 0)
		return "hrtimer callback did not run in hard-IRQ context";

	/* Succeeded: hard-IRQ waitq_wake_all() woke the waiter cleanly. */
	return NULL;
}

/* Verifies IKVF_CALL_MMAP warns once and returns EDEADLK for interruptible waits. */
static const char *
ikvf_test_waitq_mmap_deadlock(void)
{
	struct ikvf_wait_queue wq;
	struct ikvf_spinlock lock;
	struct ikvf_call call;
	unsigned long flags;
	unsigned long nvcsw_before;
	unsigned long nvcsw_after;
	ikvf_u64 observed;
	ikvf_u64 deadline;
	int error_intr;
	int error_unintr;
	bool irqs_off;
	bool locked;

	ikvf_waitq_init(&wq, "selftest-mmap-wq");
	ikvf_spin_init(&lock, IKVF_LOCK_RANK_DEVICE, "selftest-mmap-lock");

	/* Registers an active IKVF_CALL_MMAP record on this task's stack. */
	ikvf_call_begin(&call, IKVF_CALL_MMAP, NULL);

	flags = ikvf_spin_lock_irqsave(&lock);

	/* Interruptible wait inside mmap must not sleep and must return EDEADLK. */
	observed = ikvf_waitq_sequence(&wq);
	nvcsw_before = current->nvcsw;
	error_intr = ikvf_waitq_sleep(&wq,
				      &lock,
				      observed,
				      0ULL,
				      IKVF_WAITQ_INTERRUPTIBLE);
	nvcsw_after = current->nvcsw;
	irqs_off = irqs_disabled();
	locked = ikvf_check_lock_held(&lock);

	/* Non-interruptible wait (flags == 0) still sleeps normally inside mmap. */
	observed = ikvf_waitq_sequence(&wq);
	deadline = ikvf_clock_ticks() + ikvf_kern_ms_to_ticks(5ULL);
	error_unintr = ikvf_waitq_sleep(&wq, &lock, observed, deadline, 0U);

	ikvf_spin_unlock_irqrestore(&lock, flags);
	ikvf_call_end(&call);

	if (error_intr != EDEADLK)
		return "mmap interruptible wait != EDEADLK";

	if (nvcsw_after != nvcsw_before)
		return "mmap interruptible wait slept";

	if (!irqs_off || !locked)
		return "mmap EDEADLK lost lock or IRQ state";

	if (error_unintr != ETIMEDOUT)
		return "mmap flags=0 wait did not sleep until timeout";

	/* Succeeded: mmap deadlock guard returned EDEADLK and allowed flags=0 sleeps. */
	return NULL;
}

/* Polls ikvf_thread_wait() uninterruptibly until thread finishes or times out. */
static int
ikvf_reap_thread(
	struct ikvf_thread *thread,
	int *status_out)
{
	ikvf_u64 deadline;
	ikvf_u64 now;
	unsigned int spin;
	int status;
	int error;

	deadline = ikvf_clock_ticks() + IKVF_THREAD_REAP_TIMEOUT_NS;
	status = -1;
	spin = 0U;

	/* Polls non-blocking thread_wait() using uninterruptible backoff sleeps. */
	for (;;) {
		error = ikvf_thread_wait(thread, &status);
		if (error == 0) {
			if (status_out != NULL)
				*status_out = status;
			return 0;
		}

		if (error != EBUSY)
			return error;

		now = ikvf_clock_ticks();
		if (now >= deadline)
			return ETIMEDOUT;

		if (spin < 16U) {
			spin++;
			cond_resched();
		} else {
			ikvf_kern_thread_sleep_until(now + 500000ULL);
		}
	}
}

/* Increments the atomic counter passed as arg and returns immediately. */
static void
ikvf_thread_count_entry(
	void *arg)
{
	atomic_t *counter;

	/* Records execution of this test thread. */
	counter = (atomic_t *)arg;
	atomic_inc(counter);
}

/* Signals entry and waits until the coordinator releases the EBUSY gate. */
static void
ikvf_thread_gate_entry(
	void *arg)
{
	struct ikvf_thread_gate_ctx *gate;

	gate = (struct ikvf_thread_gate_ctx *)arg;

	/* Announces execution and holds until the EBUSY check completes. */
	complete(&gate->started);
	wait_for_completion(&gate->release);
}

/* Calls ikvf_kthread_create() 100 times while carrying a pending SIGKILL. */
static int
ikvf_sigkill_worker_fn(
	void *data)
{
	struct ikvf_sigkill_create_ctx *ctx;
	struct ikvf_thread *batch[IKVF_THREAD_SIGKILL_BATCH];
	unsigned int done_total;
	unsigned int slot;
	unsigned int created;
	int fatal;
	int error;
	int status;
	int ran_count;

	ctx = (struct ikvf_sigkill_create_ctx *)data;
	ctx->reason = NULL;

	/* Allows SIGKILL delivery and marks SIGKILL pending on this kthread. */
	allow_signal(SIGKILL);
	(void)send_sig(SIGKILL, current, 1);

	/* Confirms fatal_signal_pending() is actually true before testing. */
	fatal = fatal_signal_pending(current);
	if (fatal == 0) {
		ctx->reason = "fatal_signal_pending false after SIGKILL";
		goto out;
	}

	/* Creates, starts, and reaps 100 threads in batches of 10 under SIGKILL. */
	done_total = 0U;
	while (done_total < IKVF_THREAD_SIGKILL_TOTAL) {
		created = 0U;
		for (slot = 0U; slot < IKVF_THREAD_SIGKILL_BATCH; slot++) {
			fatal = fatal_signal_pending(current);
			if (fatal == 0) {
				ctx->reason = "SIGKILL cleared unexpectedly";
				break;
			}

			batch[slot] = NULL;
			error = ikvf_kthread_create(ikvf_thread_count_entry,
						    &ctx->ran,
						    IKVF_SCHED_PRIORITY_DEFAULT,
						    &batch[slot]);
			if (error != 0) {
				ctx->reason = "kthread_create failed under SIGKILL";
				break;
			}
			created++;
		}

		/* Always starts and reaps every thread created in this batch. */
		for (slot = 0U; slot < created; slot++)
			ikvf_thread_start(batch[slot]);

		for (slot = 0U; slot < created; slot++) {
			error = ikvf_reap_thread(batch[slot], &status);
			if (error != 0 || status != 0) {
				if (ctx->reason == NULL)
					ctx->reason = "reap failed under SIGKILL";
			}
		}

		if (ctx->reason != NULL)
			break;

		done_total += created;
	}

	/* Verifies all 100 created threads executed. */
	if (ctx->reason == NULL) {
		ran_count = atomic_read(&ctx->ran);
		if (ran_count != (int)IKVF_THREAD_SIGKILL_TOTAL)
			ctx->reason = "SIGKILL ran count mismatch";
	}

out:
	flush_signals(current);
	disallow_signal(SIGKILL);

	/* Signals completion and releases THIS_MODULE from vmlinux. */
	complete(&ctx->done);
	module_put_and_kthread_exit(0);
}

/* Verifies thread creation, EBUSY before exit, 1000 thread reaps, and pid/tid. */
static const char *
ikvf_test_thread_lifecycle(void)
{
	struct ikvf_thread *batch[IKVF_THREAD_LIFECYCLE_BATCH];
	struct ikvf_thread_gate_ctx gate;
	struct ikvf_thread *thread;
	struct ikvf_thread *cur;
	atomic_t ran;
	const char *failure;
	unsigned int done_total;
	unsigned int slot;
	unsigned int created;
	ikvf_s32 pid;
	ikvf_s32 tid;
	ikvf_s32 expected_pid;
	ikvf_s32 expected_tid;
	ikvf_s32 null_pid;
	ikvf_s32 null_tid;
	int status;
	int error;
	int ran_count;

	/* Verifies argument validation on create and wait. */
	thread = NULL;
	error = ikvf_kthread_create(NULL, NULL, IKVF_SCHED_PRIORITY_DEFAULT, &thread);
	if (error != EINVAL)
		return "create(NULL entry) != EINVAL";

	error = ikvf_kthread_create(ikvf_thread_count_entry,
				    NULL,
				    IKVF_SCHED_PRIORITY_DEFAULT,
				    NULL);
	if (error != EINVAL)
		return "create(NULL result) != EINVAL";

	error = ikvf_kthread_create(ikvf_thread_count_entry,
				    NULL,
				    IKVF_SCHED_PRIORITY_DEFAULT + 1,
				    &thread);
	if (error != EINVAL)
		return "create(bad priority) != EINVAL";

	error = ikvf_thread_wait(NULL, &status);
	if (error != EINVAL)
		return "thread_wait(NULL) != EINVAL";

	/* Verifies thread_current(), kern_thread_pid(), and kern_thread_tid(). */
	cur = ikvf_thread_current();
	if (cur == NULL)
		return "thread_current() returned NULL";

	pid = ikvf_kern_thread_pid(cur);
	tid = ikvf_kern_thread_tid(cur);
	expected_pid = (ikvf_s32)task_tgid_nr(current);
	expected_tid = (ikvf_s32)task_pid_nr(current);
	if (pid != expected_pid || tid != expected_tid)
		return "kern_thread_pid/tid mismatch";

	null_pid = ikvf_kern_thread_pid(NULL);
	null_tid = ikvf_kern_thread_tid(NULL);
	if (null_pid != 0 || null_tid != 0)
		return "kern_thread_pid/tid(NULL) != 0";

	/* Verifies thread_wait() returns EBUSY before start and while running. */
	init_completion(&gate.started);
	init_completion(&gate.release);
	error = ikvf_kthread_create(ikvf_thread_gate_entry,
				    &gate,
				    IKVF_SCHED_PRIORITY_DEFAULT,
				    &thread);
	if (error != 0)
		return "create gate thread failed";

	error = ikvf_thread_wait(thread, &status);
	if (error != EBUSY) {
		ikvf_thread_start(thread);
		complete(&gate.release);
		(void)ikvf_reap_thread(thread, &status);
		return "thread_wait before start != EBUSY";
	}

	ikvf_thread_start(thread);
	wait_for_completion(&gate.started);

	error = ikvf_thread_wait(thread, &status);
	complete(&gate.release);
	if (error != EBUSY) {
		(void)ikvf_reap_thread(thread, &status);
		return "thread_wait while running != EBUSY";
	}

	error = ikvf_reap_thread(thread, &status);
	if (error != 0 || status != 0)
		return "reap gate thread failed";

	/* Creates, starts, and reaps 1000 joinable threads in batches of 20. */
	atomic_set(&ran, 0);
	failure = NULL;
	done_total = 0U;
	while (done_total < IKVF_THREAD_LIFECYCLE_TOTAL) {
		created = 0U;
		for (slot = 0U; slot < IKVF_THREAD_LIFECYCLE_BATCH; slot++) {
			batch[slot] = NULL;
			error = ikvf_kthread_create(ikvf_thread_count_entry,
						    &ran,
						    IKVF_SCHED_PRIORITY_DEFAULT,
						    &batch[slot]);
			if (error != 0) {
				failure = "1000-thread kthread_create failed";
				break;
			}
			created++;
		}

		for (slot = 0U; slot < created; slot++)
			ikvf_thread_start(batch[slot]);

		for (slot = 0U; slot < created; slot++) {
			error = ikvf_reap_thread(batch[slot], &status);
			if (error != 0 || status != 0) {
				if (failure == NULL)
					failure = "1000-thread reap failed";
			}
		}

		if (failure != NULL)
			return failure;

		done_total += created;
	}

	/* Verifies every one of the 1000 threads executed. */
	ran_count = atomic_read(&ran);
	if (ran_count != (int)IKVF_THREAD_LIFECYCLE_TOTAL)
		return "1000-thread ran count mismatch";

	/* Succeeded: all 1000 joinable threads ran and were cleanly reaped. */
	return NULL;
}

/* Verifies 100 ikvf_kthread_create() calls succeed from a SIGKILL-pending kthread. */
static const char *
ikvf_test_thread_sigkill(void)
{
	struct ikvf_sigkill_create_ctx ctx;
	struct task_struct *worker;
	bool spawn_err;

	ctx.reason = NULL;
	atomic_set(&ctx.ran, 0);
	init_completion(&ctx.done);

	/* Starts the SIGKILL worker with THIS_MODULE pinned. */
	worker = kthread_create(ikvf_sigkill_worker_fn, &ctx, "ikvf-sigkill-test");
	spawn_err = IS_ERR(worker);
	if (spawn_err)
		return "kthread_create sigkill worker failed";

	__module_get(THIS_MODULE);
	wake_up_process(worker);

	/* Waits for all 100 creations and reaps inside the worker to finish. */
	wait_for_completion(&ctx.done);

	if (ctx.reason != NULL)
		return ctx.reason;

	/* Succeeded: all 100 creations succeeded with SIGKILL pending. */
	return NULL;
}
