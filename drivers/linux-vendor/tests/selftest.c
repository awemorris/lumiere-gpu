/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Built-in kernel self-test suite for ikvf.ko.
 *
 * Exercises the Linux shim primitives (string helpers, heap allocation,
 * clock conversions, spinlocks, mutexes, lockdep class table, driver
 * attachment/withdrawal, per-task call tracking, external thread wait,
 * MMIO blocking, console hooks, and reference counters).
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/errno.h>
#include <linux/irqflags.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/printk.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "../shim/ikvf-abi.h"
#include "../shim/internal.h"

/* Iterations executed per kthread in spinlock and mutex contention checks. */
#define IKVF_TEST_LOCK_ITERS		100000U

/* Number of distinct lock names used to exercise class table overflow (>64). */
#define IKVF_TEST_LOCK_CLASSES		70U

/* Expected fixed capacity of the named lockdep class table in lock.c. */
#define IKVF_TEST_LOCK_CLASS_MAX	64U

/* Milliseconds slept by the external-thread waiter test helper. */
#define IKVF_TEST_THREAD_DELAY_MS	20U

/*
 * Cumulative test pass and failure counters for one self-test invocation.
 */
struct ikvf_test_suite {
	unsigned int total;
	unsigned int failed;
};

/*
 * Shared state for the two-thread spinlock contention test.
 */
struct ikvf_spin_worker {
	struct ikvf_spinlock *lock;
	unsigned long *counter;
	struct completion done;
};

/*
 * Shared state for the two-thread mutex contention test.
 */
struct ikvf_mutex_worker {
	struct ikvf_mutex *mutex;
	unsigned long *counter;
	struct completion done;
};

/*
 * Shared state for the mutex trylock-while-held test.
 */
struct ikvf_mutex_holder {
	struct ikvf_mutex *mutex;
	struct completion acquired;
	struct completion release;
	struct completion done;
};

/*
 * Shared state for verifying another task cannot observe our call record.
 */
struct ikvf_call_probe {
	struct ikvf_call *seen;
	struct completion done;
};

/*
 * Shared state for testing ikvf_driver_wait_threads() with an external entry.
 */
struct ikvf_ext_thread_ctx {
	const void *entry;
	atomic_t finished;
	struct completion done;
};

/* Statically zero-initialized spinlock exercising lazy spin_lock_irqsave init. */
static struct ikvf_spinlock ikvf_test_static_spin = {
	{ 0 }, IKVF_LOCK_RANK_DEVICE, "selftest-static-spin", 0U, 0U
};

#ifdef IKVF_TESTS
/*
 * Forces one deliberate self-test failure after thread cleanup so init
 * returns -EIO and exercises safe module-text teardown on failure.
 */
static int ikvf_selftest_force_fail;
module_param_named(selftest_fail, ikvf_selftest_force_fail, int, 0444);
MODULE_PARM_DESC(selftest_fail, "Force one self-test failure on load (test builds only)");
#endif

static void ikvf_test_report(struct ikvf_test_suite *suite, const char *name, const char *reason);
static int ikvf_spin_worker_fn(void *data);
static int ikvf_mutex_worker_fn(void *data);
static int ikvf_mutex_holder_fn(void *data);
static int ikvf_call_probe_fn(void *data);
static int ikvf_ext_thread_fn(void *data);
static const char *ikvf_test_string(void);
static const char *ikvf_test_snprintf(void);
static const char *ikvf_test_malloc(void);
static const char *ikvf_test_clock(void);
static const char *ikvf_test_spinlock_pair(struct ikvf_spinlock *lock);
static const char *ikvf_test_spinlock(void);
static const char *ikvf_test_mutex(void);
static const char *ikvf_test_lock_classes(void);
static const char *ikvf_test_driver_attach(void);
static const char *ikvf_test_calls(void);
static const char *ikvf_test_driver_threads(void);
static const char *ikvf_test_mmio(void);
static const char *ikvf_test_console(void);
static const char *ikvf_test_refcount_normal(void);
static const char *ikvf_test_refcount_bugs(void);

/*
 * Executes the built-in self-test suite and returns the number of failures.
 *
 * Level 1 runs all normal tests without invoking WARN_ONCE paths.  Level 2
 * additionally exercises saturating reference-count error paths that warn.
 */
int
ikvf_selftest_run(
	int level)
{
	struct ikvf_test_suite suite;
	const char *reason;
	bool skip_timed;

	suite.total = 0U;
	suite.failed = 0U;
	skip_timed = false;
#ifdef IKVF_TESTS
	if (ikvf_selftest_force_fail != 0)
		skip_timed = true;
#endif

	/* Runs string comparison and length boundary checks. */
	reason = ikvf_test_string();
	ikvf_test_report(&suite, "string", reason);

	/* Runs snprintf truncation and required-length checks. */
	reason = ikvf_test_snprintf();
	ikvf_test_report(&suite, "snprintf", reason);

	/* Runs malloc, calloc zero-fill, and overflow checks. */
	reason = ikvf_test_malloc();
	ikvf_test_report(&suite, "malloc", reason);

	/* Runs monotonic clock advancement and saturating tick conversions. */
	reason = ikvf_test_clock();
	ikvf_test_report(&suite, "clock", reason);

	/* Runs static and dynamic spinlock contention and IRQ restoration checks. */
	reason = ikvf_test_spinlock();
	ikvf_test_report(&suite, "spinlock", reason);

	/* Runs mutex contention and trylock checks. */
	reason = ikvf_test_mutex();
	ikvf_test_report(&suite, "mutex", reason);

	/* Runs name-based lockdep class deduplication and >64 overflow checks. */
	reason = ikvf_test_lock_classes();
	ikvf_test_report(&suite, "lock_classes", reason);

	/* Runs driver attach, double-attach refusal, withdraw, and detach checks. */
	reason = ikvf_test_driver_attach();
	ikvf_test_report(&suite, "driver_attach", reason);

	/* Runs per-task call record isolation checks across kthreads. */
	reason = ikvf_test_calls();
	ikvf_test_report(&suite, "calls", reason);

	/* Runs external thread tracking and drain wait checks. */
	reason = ikvf_test_driver_threads();
	ikvf_test_report(&suite, "driver_threads", reason);

	/* Runs MMIO blocking and unblocking checks on simulated register memory. */
	reason = ikvf_test_mmio();
	ikvf_test_report(&suite, "mmio", reason);

	/* Runs console handover return-value checks. */
	reason = ikvf_test_console();
	ikvf_test_report(&suite, "console", reason);

	/* Runs normal reference-counter lifecycle checks. */
	reason = ikvf_test_refcount_normal();
	ikvf_test_report(&suite, "refcount", reason);

	/* Runs warning-emitting reference-counter error paths only at level 2. */
	if (level >= 2) {
		reason = ikvf_test_refcount_bugs();
		ikvf_test_report(&suite, "refcount_bugs", reason);
	}

	/* Runs wait-queue and kernel-thread self-test items. */
	ikvf_selftest_wait_run(level, skip_timed, &suite.total, &suite.failed);

#ifdef IKVF_TESTS
	/* Deliberately fails one item after wait/thread cleanup when requested. */
	if (ikvf_selftest_force_fail != 0)
		ikvf_test_report(&suite, "forced_fail", "requested by selftest_fail");
#endif

	/* Emits the summary line parsed by automated test runners. */
	pr_info("ikvf-selftest: total %u failed %u\n",
		suite.total,
		suite.failed);

	/* Reports any failures so module_init refuses load. */
	if (suite.failed != 0U)
		return (int)suite.failed;

	/* Succeeded: all self-test items passed. */
	return 0;
}

/* Logs one test item outcome and updates the suite totals. */
static void
ikvf_test_report(
	struct ikvf_test_suite *suite,
	const char *name,
	const char *reason)
{
	/* Counts every executed test case. */
	suite->total++;

	/* Prints either ok or FAILED with a short failure reason. */
	if (reason == NULL) {
		pr_info("ikvf-selftest: %s ok\n", name);
	} else {
		suite->failed++;
		pr_info("ikvf-selftest: %s FAILED %s\n", name, reason);
	}
}

/* Increments a shared counter under a spinlock 100,000 times. */
static int
ikvf_spin_worker_fn(
	void *data)
{
	struct ikvf_spin_worker *worker;
	unsigned long flags;
	unsigned int index;

	worker = (struct ikvf_spin_worker *)data;

	/* Acquires and releases the spinlock around each counter increment. */
	for (index = 0U; index < IKVF_TEST_LOCK_ITERS; index++) {
		flags = ikvf_spin_lock_irqsave(worker->lock);

		(*worker->counter)++;

		ikvf_spin_unlock_irqrestore(worker->lock, flags);
	}

	/* Signals the test coordinator that all increments completed. */
	complete(&worker->done);

	/* Succeeded: worker exits cleanly. */
	return 0;
}

/* Increments a shared counter under a mutex 100,000 times. */
static int
ikvf_mutex_worker_fn(
	void *data)
{
	struct ikvf_mutex_worker *worker;
	unsigned int index;

	worker = (struct ikvf_mutex_worker *)data;

	/* Acquires and releases the mutex around each counter increment. */
	for (index = 0U; index < IKVF_TEST_LOCK_ITERS; index++) {
		ikvf_mutex_lock(worker->mutex);

		(*worker->counter)++;

		ikvf_mutex_unlock(worker->mutex);
	}

	/* Signals the test coordinator that all increments completed. */
	complete(&worker->done);

	/* Succeeded: worker exits cleanly. */
	return 0;
}

/* Holds a mutex until the test thread finishes its trylock probe. */
static int
ikvf_mutex_holder_fn(
	void *data)
{
	struct ikvf_mutex_holder *holder;

	holder = (struct ikvf_mutex_holder *)data;

	/* Acquires the mutex and waits for the coordinator to probe trylock. */
	ikvf_mutex_lock(holder->mutex);

	complete(&holder->acquired);
	wait_for_completion(&holder->release);

	ikvf_mutex_unlock(holder->mutex);

	/* Signals completion so the coordinator can safely free stack state. */
	complete(&holder->done);

	/* Succeeded: holder released the mutex and exited. */
	return 0;
}

/* Looks up the coordinator's call record from a separate kernel thread. */
static int
ikvf_call_probe_fn(
	void *data)
{
	struct ikvf_call_probe *probe;

	probe = (struct ikvf_call_probe *)data;

	/* Queries the per-task call list; another task's record must not appear. */
	probe->seen = ikvf_call_find(IKVF_CALL_MMAP);
	complete(&probe->done);

	/* Succeeded: probe completed. */
	return 0;
}

/* Waits briefly and releases an external thread reference. */
static int
ikvf_ext_thread_fn(
	void *data)
{
	struct ikvf_ext_thread_ctx *ctx;

	ctx = (struct ikvf_ext_thread_ctx *)data;

	/* Delays briefly so the coordinator actually blocks in wait_threads. */
	msleep(IKVF_TEST_THREAD_DELAY_MS);

	/* Publishes completion before decrementing the external thread count. */
	atomic_set_release(&ctx->finished, 1);
	ikvf_thread_end(ctx->entry);
	complete(&ctx->done);

	/* Succeeded: external thread marker released. */
	return 0;
}

/* Verifies kern_strlen() and kern_memcmp() on empty and boundary inputs. */
static const char *
ikvf_test_string(void)
{
	static const unsigned char left[4] = { 0x10, 0x20, 0x30, 0x40 };
	static const unsigned char right[4] = { 0x10, 0x20, 0x31, 0x00 };
	ikvf_size length;
	int diff;

	/* Checks empty and non-empty string lengths. */
	length = ikvf_kern_strlen("");
	if (length != 0U)
		return "strlen empty != 0";

	length = ikvf_kern_strlen("ikvf-test");
	if (length != 9U)
		return "strlen != 9";

	/* Checks equal, zero-byte, less-than, and greater-than comparisons. */
	diff = ikvf_kern_memcmp(left, left, sizeof(left));
	if (diff != 0)
		return "memcmp equal != 0";

	diff = ikvf_kern_memcmp(left, right, 0U);
	if (diff != 0)
		return "memcmp zero != 0";

	diff = ikvf_kern_memcmp(left, right, 2U);
	if (diff != 0)
		return "memcmp prefix != 0";

	diff = ikvf_kern_memcmp(left, right, sizeof(left));
	if (diff >= 0)
		return "memcmp less >= 0";

	diff = ikvf_kern_memcmp(right, left, sizeof(left));
	if (diff <= 0)
		return "memcmp greater <= 0";

	/* Succeeded: all string checks passed. */
	return NULL;
}

/* Verifies kern_snprintf() full formatting, truncation, and zero capacity. */
static const char *
ikvf_test_snprintf(void)
{
	char buffer[16];
	char small[4];
	int length;
	int diff;

	/* Verifies an exact fit writes the string and returns its length. */
	length = ikvf_kern_snprintf(buffer, sizeof(buffer), "gpu%u", 12U);
	if (length != 5)
		return "fit length != 5";

	diff = strcmp(buffer, "gpu12");
	if (diff != 0)
		return "fit text mismatch";

	/* Verifies truncation NUL-terminates and returns the full untruncated length. */
	memset(small, 'X', sizeof(small));
	length = ikvf_kern_snprintf(small, sizeof(small), "abcdef");
	if (length != 6)
		return "truncated length != 6";

	diff = strcmp(small, "abc");
	if (diff != 0)
		return "truncated text mismatch";

	/* Verifies a zero-capacity call measures length without writing. */
	length = ikvf_kern_snprintf(NULL, 0U, "hello-%d", 42);
	if (length != 8)
		return "zero-cap length != 8";

	/* Succeeded: all snprintf checks passed. */
	return NULL;
}

/* Verifies malloc/calloc size boundaries, zero-fill, and overflow rejection. */
static const char *
ikvf_test_malloc(void)
{
	unsigned char *block;
	unsigned char *page_block;
	unsigned char *large_block;
	unsigned char *zero_block;
	ikvf_size overflow_count;
	ikvf_size index;

	/* Verifies zero-sized allocations return NULL. */
	block = ikvf_kern_malloc(0U);
	if (block != NULL)
		return "malloc(0) != NULL";

	block = ikvf_kern_calloc(0U, 16U);
	if (block != NULL)
		return "calloc(0,16) != NULL";

	block = ikvf_kern_calloc(16U, 0U);
	if (block != NULL)
		return "calloc(16,0) != NULL";

	/* Verifies a 1-byte allocation succeeds and is writable. */
	block = ikvf_kern_malloc(1U);
	if (block == NULL)
		return "malloc(1) failed";

	block[0] = 0x5aU;
	ikvf_kern_free(block);

	/* Verifies a 4096-byte page allocation succeeds and is writable. */
	page_block = ikvf_kern_malloc(4096U);
	if (page_block == NULL)
		return "malloc(4096) failed";

	page_block[0] = 0x11U;
	page_block[4095] = 0x22U;
	ikvf_kern_free(page_block);

	/* Verifies a 1 MiB vmalloc-backed allocation succeeds and is writable. */
	large_block = ikvf_kern_malloc(1024U * 1024U);
	if (large_block == NULL)
		return "malloc(1MiB) failed";

	large_block[0] = 0xaaU;
	large_block[1024U * 1024U - 1U] = 0x55U;
	ikvf_kern_free(large_block);

	/* Verifies multiplication overflow in calloc returns NULL. */
	overflow_count = ((~(ikvf_size)0U) / 4U) + 2U;
	block = ikvf_kern_calloc(overflow_count, 4U);
	if (block != NULL) {
		ikvf_kern_free(block);
		return "calloc overflow != NULL";
	}

	/* Verifies calloc zero-fills every allocated byte. */
	zero_block = ikvf_kern_calloc(256U, 16U);
	if (zero_block == NULL)
		return "calloc(256,16) failed";

	for (index = 0U; index < 256U * 16U; index++) {
		if (zero_block[index] != 0U) {
			ikvf_kern_free(zero_block);
			return "calloc not zeroed";
		}
	}

	ikvf_kern_free(zero_block);
	ikvf_kern_free(NULL);

	/* Succeeded: all allocation checks passed. */
	return NULL;
}

/* Verifies monotonic clock progression, rounding, and saturating conversions. */
static const char *
ikvf_test_clock(void)
{
	ikvf_u64 start;
	ikvf_u64 end;
	ikvf_u64 ticks;
	ikvf_u64 max_u64;
	ikvf_u64 ms;
	ikvf_u64 ns;

	max_u64 = ~(ikvf_u64)0ULL;

	/* Verifies clock_ticks() advances across a short sleep. */
	start = ikvf_clock_ticks();
	msleep(5U);
	end = ikvf_clock_ticks();
	if (end <= start)
		return "clock did not advance";

	/* Verifies millisecond and nanosecond round trips. */
	ticks = ikvf_kern_ms_to_ticks(0ULL);
	if (ticks != 0ULL)
		return "ms_to_ticks(0) != 0";

	ticks = ikvf_kern_ms_to_ticks(123ULL);
	if (ticks != 123000000ULL)
		return "ms_to_ticks(123) mismatch";

	ms = ikvf_kern_ticks_to_ms(ticks);
	if (ms != 123ULL)
		return "ticks_to_ms round trip mismatch";

	/* Verifies ticks_to_ms() rounds down partial milliseconds. */
	ms = ikvf_kern_ticks_to_ms(1999999ULL);
	if (ms != 1ULL)
		return "ticks_to_ms did not round down";

	ticks = ikvf_kern_ns_to_ticks(987654321ULL);
	ns = ikvf_kern_ticks_to_ns(ticks);
	if (ticks != 987654321ULL || ns != 987654321ULL)
		return "ns round trip mismatch";

	/* Verifies overflow saturates to UINT64_MAX instead of wrapping. */
	ticks = ikvf_kern_ms_to_ticks((max_u64 / 1000000ULL) + 1ULL);
	if (ticks != max_u64)
		return "ms_to_ticks did not saturate";

	ticks = ikvf_kern_ms_to_ticks(max_u64);
	if (ticks != max_u64)
		return "ms_to_ticks(UINT64_MAX) did not saturate";

	/* Succeeded: all clock checks passed. */
	return NULL;
}

/* Exercises two contending kthreads against one spinlock. */
static const char *
ikvf_test_spinlock_pair(
	struct ikvf_spinlock *lock)
{
	struct ikvf_spin_worker workers[2];
	struct task_struct *tasks[2];
	unsigned long counter;
	unsigned long flags;
	bool before_off;
	bool inside_off;
	bool after_off;
	bool spawn_err;

	/* Verifies spin_lock_irqsave disables IRQs and unlock restores them. */
	before_off = irqs_disabled();
	flags = ikvf_spin_lock_irqsave(lock);

	inside_off = irqs_disabled();

	ikvf_spin_unlock_irqrestore(lock, flags);
	after_off = irqs_disabled();

	if (before_off || !inside_off || after_off)
		return "irq state not restored";

	/* Launches two kernel threads to contend on the lock. */
	counter = 0UL;
	workers[0].lock = lock;
	workers[0].counter = &counter;
	init_completion(&workers[0].done);

	workers[1].lock = lock;
	workers[1].counter = &counter;
	init_completion(&workers[1].done);

	tasks[0] = kthread_run(ikvf_spin_worker_fn, &workers[0], "ikvf-spin-0");
	spawn_err = IS_ERR(tasks[0]);
	if (spawn_err)
		return "kthread_run spin-0 failed";

	tasks[1] = kthread_run(ikvf_spin_worker_fn, &workers[1], "ikvf-spin-1");
	spawn_err = IS_ERR(tasks[1]);
	if (spawn_err) {
		wait_for_completion(&workers[0].done);
		return "kthread_run spin-1 failed";
	}

	wait_for_completion(&workers[0].done);
	wait_for_completion(&workers[1].done);

	/* Verifies no increments were lost under contention. */
	if (counter != (unsigned long)(2U * IKVF_TEST_LOCK_ITERS))
		return "spinlock counter mismatch";

	/* Succeeded: lock held mutual exclusion and restored IRQs. */
	return NULL;
}

/* Exercises both a statically initialized spinlock and a dynamic spinlock. */
static const char *
ikvf_test_spinlock(void)
{
	struct ikvf_spinlock dynamic_lock;
	const char *reason;

	/* Tests the statically zero-initialized spinlock. */
	reason = ikvf_test_spinlock_pair(&ikvf_test_static_spin);
	if (reason != NULL)
		return reason;

	/* Tests a dynamically initialized spinlock. */
	ikvf_spin_init(&dynamic_lock, IKVF_LOCK_RANK_DEVICE, "selftest-dynamic-spin");
	reason = ikvf_test_spinlock_pair(&dynamic_lock);
	if (reason != NULL)
		return reason;

	/* Succeeded: both static and dynamic spinlocks passed. */
	return NULL;
}

/* Exercises mutex contention across two kthreads and trylock semantics. */
static const char *
ikvf_test_mutex(void)
{
	struct ikvf_mutex mutex;
	struct ikvf_mutex_worker workers[2];
	struct ikvf_mutex_holder holder;
	struct task_struct *tasks[2];
	struct task_struct *holder_task;
	unsigned long counter;
	int error;
	int acquired;
	bool spawn_err;

	/* Initializes the test mutex. */
	error = ikvf_mutex_init(&mutex, IKVF_LOCK_RANK_DEVICE, "selftest-mutex");
	if (error != 0)
		return "mutex_init failed";

	/* Verifies trylock returns 1 on an unlocked mutex. */
	acquired = ikvf_mutex_trylock(&mutex);
	if (acquired != 1)
		return "mutex_trylock free != 1";

	ikvf_mutex_unlock(&mutex);

	/* Contends two kthreads for 100,000 increments each. */
	counter = 0UL;
	workers[0].mutex = &mutex;
	workers[0].counter = &counter;
	init_completion(&workers[0].done);

	workers[1].mutex = &mutex;
	workers[1].counter = &counter;
	init_completion(&workers[1].done);

	tasks[0] = kthread_run(ikvf_mutex_worker_fn, &workers[0], "ikvf-mtx-0");
	spawn_err = IS_ERR(tasks[0]);
	if (spawn_err)
		return "kthread_run mtx-0 failed";

	tasks[1] = kthread_run(ikvf_mutex_worker_fn, &workers[1], "ikvf-mtx-1");
	spawn_err = IS_ERR(tasks[1]);
	if (spawn_err) {
		wait_for_completion(&workers[0].done);
		return "kthread_run mtx-1 failed";
	}

	wait_for_completion(&workers[0].done);
	wait_for_completion(&workers[1].done);

	if (counter != (unsigned long)(2U * IKVF_TEST_LOCK_ITERS))
		return "mutex counter mismatch";

	/* Verifies trylock returns 0 while another kthread holds the mutex. */
	holder.mutex = &mutex;
	init_completion(&holder.acquired);
	init_completion(&holder.release);
	init_completion(&holder.done);

	holder_task = kthread_run(ikvf_mutex_holder_fn, &holder, "ikvf-mtx-hold");
	spawn_err = IS_ERR(holder_task);
	if (spawn_err)
		return "kthread_run holder failed";

	wait_for_completion(&holder.acquired);
	acquired = ikvf_mutex_trylock(&mutex);
	complete(&holder.release);
	wait_for_completion(&holder.done);

	if (acquired != 0)
		return "mutex_trylock contended != 0";

	/* Verifies trylock succeeds again once the holder released it. */
	acquired = ikvf_mutex_trylock(&mutex);
	if (acquired != 1)
		return "mutex_trylock after unlock != 1";

	ikvf_mutex_unlock(&mutex);

	/* Succeeded: all mutex checks passed. */
	return NULL;
}

/* Exercises name-based lockdep class reuse and table overflow beyond 64 names. */
static const char *
ikvf_test_lock_classes(void)
{
	struct ikvf_spinlock first_lock;
	struct ikvf_spinlock second_lock;
	struct ikvf_spinlock overflow_lock;
	char name_first[32];
	char name_second[32];
	char name_unique[32];
	const char *ptr_first;
	const char *ptr_second;
	unsigned long flags;
	unsigned int count_after_first;
	unsigned int count_after_second;
	unsigned int final_count;
	unsigned int index;
	int slot_first;
	int slot_second;

	/* Builds two identical names at distinct stack addresses. */
	(void)ikvf_kern_snprintf(name_first, sizeof(name_first), "selftest-dedup");
	(void)ikvf_kern_snprintf(name_second, sizeof(name_second), "selftest-dedup");
	ptr_first = name_first;
	ptr_second = name_second;
	if (ptr_first == ptr_second)
		return "names share address";

	/* Initializes both locks and confirms they share one class slot. */
	ikvf_spin_init(&first_lock, IKVF_LOCK_RANK_DEVICE, name_first);
	count_after_first = ikvf_lock_class_count();
	slot_first = ikvf_lock_class_slot(name_first);

	ikvf_spin_init(&second_lock, IKVF_LOCK_RANK_DEVICE, name_second);
	count_after_second = ikvf_lock_class_count();
	slot_second = ikvf_lock_class_slot(name_second);

	if (slot_first < 0 || slot_first != slot_second)
		return "same name got different slots";

	if (count_after_second != count_after_first)
		return "duplicate name allocated new slot";

	flags = ikvf_spin_lock_irqsave(&first_lock);
	ikvf_spin_unlock_irqrestore(&first_lock, flags);

	flags = ikvf_spin_lock_irqsave(&second_lock);
	ikvf_spin_unlock_irqrestore(&second_lock, flags);

	/* Initializes more than 64 distinct names and verifies overflow works. */
	for (index = 0U; index < IKVF_TEST_LOCK_CLASSES; index++) {
		(void)ikvf_kern_snprintf(name_unique,
					 sizeof(name_unique),
					 "selftest-cls-%02u",
					 index);
		ikvf_spin_init(&overflow_lock, IKVF_LOCK_RANK_DEVICE, name_unique);
		flags = ikvf_spin_lock_irqsave(&overflow_lock);
		ikvf_spin_unlock_irqrestore(&overflow_lock, flags);
	}

	final_count = ikvf_lock_class_count();
	if (final_count != IKVF_TEST_LOCK_CLASS_MAX)
		return "lock class count exceeded 64";

	/* Succeeded: class deduplication and overflow fallback passed. */
	return NULL;
}

/* Verifies single-device attach, double-attach refusal, withdraw, and detach. */
static const char *
ikvf_test_driver_attach(void)
{
	struct device *first_dev;
	struct device *second_dev;
	struct device *active;
	const char *reason;
	int error;
	bool acquired;
	bool coherent;

	reason = NULL;

	/* Allocates two dummy device records with initialized kobject refcounts. */
	first_dev = kzalloc(sizeof(*first_dev), GFP_KERNEL);
	if (first_dev == NULL)
		return "alloc first_dev failed";

	second_dev = kzalloc(sizeof(*second_dev), GFP_KERNEL);
	if (second_dev == NULL) {
		kfree(first_dev);
		return "alloc second_dev failed";
	}

	device_initialize(first_dev);
	device_initialize(second_dev);

	/* Verifies initial detached state rejects ikvf_driver_get(). */
	acquired = ikvf_driver_get();
	if (acquired) {
		ikvf_driver_put();
		reason = "get succeeded before attach";
		goto out;
	}

	/* Attaches the first device and checks accessors. */
	error = ikvf_driver_attach(first_dev, THIS_MODULE, true);
	if (error != 0) {
		reason = "first attach failed";
		goto out;
	}

	active = ikvf_driver_device();
	coherent = ikvf_driver_coherent();
	if (active != first_dev || !coherent) {
		ikvf_driver_detach(first_dev);
		reason = "device/coherent mismatch";
		goto out;
	}

	/* Verifies a second concurrent attach is refused with -EBUSY. */
	error = ikvf_driver_attach(second_dev, THIS_MODULE, false);
	if (error != -EBUSY) {
		ikvf_driver_detach(first_dev);
		reason = "double attach not -EBUSY";
		goto out;
	}

	/* Verifies ikvf_driver_get() succeeds while attached and not withdrawn. */
	acquired = ikvf_driver_get();
	if (!acquired) {
		ikvf_driver_detach(first_dev);
		reason = "get failed while attached";
		goto out;
	}
	ikvf_driver_put();

	/* Verifies ikvf_driver_get() fails once withdrawn. */
	ikvf_driver_withdraw(first_dev);
	acquired = ikvf_driver_get();
	if (acquired) {
		ikvf_driver_put();
		ikvf_driver_detach(first_dev);
		reason = "get succeeded after withdraw";
		goto out;
	}

	/* Detaches the first device and confirms the slot is empty again. */
	ikvf_driver_detach(first_dev);
	active = ikvf_driver_device();
	if (active != NULL)
		reason = "device not cleared after detach";

out:
	kfree(second_dev);
	kfree(first_dev);

	/* Reports any failure or NULL on success. */
	if (reason != NULL)
		return reason;

	/* Succeeded: all driver registration checks passed. */
	return NULL;
}

/* Verifies per-task call records are visible to current and hidden from others. */
static const char *
ikvf_test_calls(void)
{
	struct ikvf_call record;
	struct ikvf_call *found;
	struct ikvf_call_probe probe;
	struct task_struct *task;
	int marker;
	bool spawn_err;

	marker = 7;

	/* Registers an active mmap call record on this task's stack. */
	ikvf_call_begin(&record, IKVF_CALL_MMAP, &marker);

	found = ikvf_call_find(IKVF_CALL_MMAP);
	if (found != &record || found->arg != &marker) {
		ikvf_call_end(&record);
		return "call_find missed current record";
	}

	found = ikvf_call_find(IKVF_CALL_POLL);
	if (found != NULL) {
		ikvf_call_end(&record);
		return "call_find returned wrong kind";
	}

	/* Confirms a separate kthread cannot see this task's record. */
	probe.seen = &record;
	init_completion(&probe.done);
	task = kthread_run(ikvf_call_probe_fn, &probe, "ikvf-call-probe");
	spawn_err = IS_ERR(task);
	if (spawn_err) {
		ikvf_call_end(&record);
		return "kthread_run probe failed";
	}

	wait_for_completion(&probe.done);
	ikvf_call_end(&record);

	if (probe.seen != NULL)
		return "other task saw call record";

	/* Confirms the record is gone after ikvf_call_end(). */
	found = ikvf_call_find(IKVF_CALL_MMAP);
	if (found != NULL)
		return "record remained after call_end";

	/* Succeeded: per-task call isolation passed. */
	return NULL;
}

/* Verifies ikvf_driver_wait_threads() blocks until external threads end. */
static const char *
ikvf_test_driver_threads(void)
{
	struct ikvf_ext_thread_ctx ctx;
	struct task_struct *task;
	const void *inside_addr;
	const void *outside_addr;
	int finished;
	bool spawn_err;

	/* An entry inside ikvf.ko must not increment the external count. */
	inside_addr = (const void *)&ikvf_driver_wait_threads;
	ikvf_thread_begin(inside_addr);
	ikvf_driver_wait_threads();
	ikvf_thread_end(inside_addr);

	/* An entry in vmlinux (schedule) lives outside ikvf.ko and must block. */
	outside_addr = (const void *)&schedule;
	ctx.entry = outside_addr;
	atomic_set(&ctx.finished, 0);
	init_completion(&ctx.done);

	ikvf_thread_begin(outside_addr);
	task = kthread_run(ikvf_ext_thread_fn, &ctx, "ikvf-ext-wait");
	spawn_err = IS_ERR(task);
	if (spawn_err) {
		ikvf_thread_end(outside_addr);
		return "kthread_run ext-wait failed";
	}

	/* Blocks until the helper finishes its delay and calls ikvf_thread_end(). */
	ikvf_driver_wait_threads();
	finished = atomic_read_acquire(&ctx.finished);
	wait_for_completion(&ctx.done);

	if (finished == 0)
		return "wait_threads returned before thread_end";

	/* Succeeded: external thread drain waited until zero. */
	return NULL;
}

/* Verifies MMIO blocking returns all-ones on reads and discards writes. */
static const char *
ikvf_test_mmio(void)
{
	u32 *fake_reg;
	ikvf_u32 value;

	/* Allocates ordinary RAM to stand in for a 32-bit register word. */
	fake_reg = kmalloc(sizeof(*fake_reg), GFP_KERNEL);
	if (fake_reg == NULL)
		return "alloc fake_reg failed";

	*fake_reg = 0x12345678U;

	/* Verifies normal read and write when MMIO is unblocked. */
	value = ikvf_kern_mmio_read32(fake_reg);
	if (value != 0x12345678U) {
		kfree(fake_reg);
		return "unblocked read mismatch";
	}

	ikvf_kern_mmio_write32(fake_reg, 0xabcdef01U);
	ikvf_kern_io_write_barrier();
	ikvf_kern_io_read_barrier();

	value = ikvf_kern_mmio_read32(fake_reg);
	if (value != 0xabcdef01U) {
		kfree(fake_reg);
		return "unblocked write mismatch";
	}

	/* Blocks MMIO and verifies reads return all-ones and writes drop. */
	ikvf_mmio_block(true);
	value = ikvf_kern_mmio_read32(fake_reg);
	ikvf_kern_mmio_write32(fake_reg, 0xdeadbeefU);
	ikvf_mmio_block(false);

	if (value != 0xffffffffU) {
		kfree(fake_reg);
		return "blocked read != 0xffffffff";
	}

	value = ikvf_kern_mmio_read32(fake_reg);
	kfree(fake_reg);

	if (value != 0xabcdef01U)
		return "write landed while MMIO blocked";

	/* Succeeded: MMIO block gate worked as specified. */
	return NULL;
}

/* Verifies console handover hooks return expected Linux port status codes. */
static const char *
ikvf_test_console(void)
{
	struct ikvf_kern_boot_framebuffer fb;
	int error;

	/* Pre-fills fb to verify kern_boot_framebuffer clears it on ENODEV. */
	memset(&fb, 0xff, sizeof(fb));
	error = ikvf_kern_boot_framebuffer("selftest", &fb);
	if (error != ENODEV)
		return "boot_framebuffer != ENODEV";

	if (fb.physical_base != 0ULL || fb.width != 0U)
		return "boot_framebuffer not cleared";

	/* Verifies text_end succeeds while leave and restart return EOPNOTSUPP. */
	error = ikvf_kern_text_end(NULL, 0U);
	if (error != 0)
		return "text_end != 0";

	error = ikvf_kern_text_leave(NULL, 0U);
	if (error != EOPNOTSUPP)
		return "text_leave != EOPNOTSUPP";

	error = ikvf_kern_text_restart(&fb);
	if (error != EOPNOTSUPP)
		return "text_restart != EOPNOTSUPP";

	/* Exercises the no-op console hooks to ensure they are safe. */
	ikvf_kern_text_progress_end();
	ikvf_kern_text_set_return(NULL);
	ikvf_tty_console_input_hold();
	ikvf_tty_console_input_unhold();

	/* Succeeded: all console hooks returned expected values. */
	return NULL;
}

/* Verifies normal refcount init, load, tryget, get, and put transitions. */
static const char *
ikvf_test_refcount_normal(void)
{
	ikvf_refcount_t count;
	unsigned value;
	int result;

	/* Steps a counter from 1 -> 2 -> 3 -> 2 -> 1 -> 0. */
	ikvf_refcount_init(&count, 1U);
	value = ikvf_refcount_load(&count);
	if (value != 1U)
		return "init/load != 1";

	result = ikvf_refcount_tryget(&count);
	if (result != 1)
		return "tryget from 1 failed";

	ikvf_refcount_get(&count);
	value = ikvf_refcount_load(&count);
	if (value != 3U)
		return "count after get != 3";

	result = ikvf_refcount_put(&count);
	if (result != 0)
		return "put 3->2 reported last";

	result = ikvf_refcount_put(&count);
	if (result != 0)
		return "put 2->1 reported last";

	result = ikvf_refcount_put(&count);
	if (result != 1)
		return "put 1->0 did not report last";

	result = ikvf_refcount_tryget(&count);
	if (result != 0)
		return "tryget from 0 succeeded";

	/* Succeeded: normal reference-counting lifecycle passed. */
	return NULL;
}

/* Exercises warning-producing refcount underflow and overflow saturation paths. */
static const char *
ikvf_test_refcount_bugs(void)
{
	ikvf_refcount_t count;
	unsigned value;
	int result;

	/* Verifies refcount_get from 0 saturates to UINT_MAX and pins puts. */
	ikvf_refcount_init(&count, 0U);
	ikvf_refcount_get(&count);
	value = ikvf_refcount_load(&count);
	if (value != ~0U)
		return "get from 0 did not saturate";

	result = ikvf_refcount_put(&count);
	value = ikvf_refcount_load(&count);
	if (result != 0 || value != ~0U)
		return "put after get saturation failed";

	result = ikvf_refcount_tryget(&count);
	if (result != 0)
		return "tryget on saturated succeeded";

	/* Verifies refcount_put from 0 saturates and returns 0. */
	ikvf_refcount_init(&count, 0U);
	result = ikvf_refcount_put(&count);
	value = ikvf_refcount_load(&count);
	if (result != 0 || value != ~0U)
		return "put from 0 did not saturate";

	result = ikvf_refcount_put(&count);
	value = ikvf_refcount_load(&count);
	if (result != 0 || value != ~0U)
		return "second put after saturation failed";

	/* Succeeded: all refcount saturation paths behaved safely. */
	return NULL;
}
