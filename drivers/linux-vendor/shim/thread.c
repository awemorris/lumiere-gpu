/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Kernel threads for mirrored driver sources.
 *
 * Thread creation runs inside a system_unbound_wq work item rather than in
 * the calling task so a pending fatal signal (such as SIGKILL during final
 * close) cannot make Linux kthread_create() return -EINTR and fault the GPU
 * device for unrelated processes.
 *
 * Thread lifetime and module text safety:
 *   - ikvf_thread_begin(entry) and __module_get(THIS_MODULE) execute BEFORE
 *     wake_up_process() so neither an external backend module nor ikvf.ko can
 *     unload before the new kthread enters the trampoline.
 *   - The trampoline copies entry into a local variable, runs entry(arg),
 *     signals completion (joinable) or releases the record (detached), calls
 *     ikvf_thread_end(entry) without touching the caller module again, and
 *     terminates in vmlinux via module_put_and_kthread_exit(0).
 *   - Every mirrored zedBSD caller (gpu.c and ghci/service.c) immediately
 *     starts every thread returned by ikvf_kthread_create() with
 *     thread_start() or kern_thread_start_detached(); no caller discards a
 *     created-but-unstarted thread, so no unstarted-thread destroy path is
 *     required.
 */

#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/pid.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/workqueue.h>

#include "ikvf-abi.h"

/*
 * Backing record for a kernel thread created through ikvf_kthread_create().
 *
 * Distinct from struct task_struct returned by ikvf_thread_current().
 * Joinable threads hold two references (one for the trampoline and one for
 * ikvf_thread_wait()); detached threads hold one reference owned by the
 * trampoline.
 */
struct ikvf_thread {
	struct task_struct *task;
	void (*entry)(void *);
	void *arg;
	bool detached;
	struct completion done;
	refcount_t refs;
};

/*
 * Stack-owned work item used to invoke Linux kthread_create() on a clean
 * worker thread unaffected by pending fatal signals on the caller task.
 */
struct ikvf_thread_create_work {
	struct work_struct work;
	struct ikvf_thread *record;
	struct task_struct *task;
};

static void ikvf_thread_create_work_fn(struct work_struct *work);
static int ikvf_thread_trampoline(void *data);
static void ikvf_thread_launch(struct ikvf_thread *thread, bool detached);
static void ikvf_thread_put(struct ikvf_thread *record);

/*
 * Creates a stopped kernel thread named after entry at default priority.
 *
 * Delegates Linux kthread_create() to system_unbound_wq and waits
 * uninterruptibly so caller fatal signals cannot abort creation.  Returns 0
 * on success or positive errno on failure.
 */
int
ikvf_kthread_create(
	void (*entry)(void *),
	void *arg,
	int priority,
	struct ikvf_thread **result)
{
	struct ikvf_thread_create_work create;
	struct ikvf_thread *record;
	int linux_error;
	bool failed;

	/* Rejects missing entry point or output pointer. */
	if (entry == NULL || result == NULL)
		return EINVAL;

	*result = NULL;

	/* Accepts only the single priority defined by the kapi contract. */
	if (priority != IKVF_SCHED_PRIORITY_DEFAULT)
		return EINVAL;

	/* Allocates and initializes the shim thread record. */
	record = kzalloc(sizeof(*record), GFP_KERNEL);
	if (record == NULL)
		return ENOMEM;

	record->task = NULL;
	record->entry = entry;
	record->arg = arg;
	record->detached = false;
	init_completion(&record->done);
	refcount_set(&record->refs, 1U);

	/* Spawns the Linux kthread from system_unbound_wq and waits uninterruptibly. */
	create.record = record;
	create.task = ERR_PTR(-ENOMEM);
	INIT_WORK_ONSTACK(&create.work, ikvf_thread_create_work_fn);
	(void)queue_work(system_unbound_wq, &create.work);
	flush_work(&create.work);
	destroy_work_on_stack(&create.work);

	/* Converts any negative Linux errno to positive kapi errno on failure. */
	failed = IS_ERR(create.task);
	if (failed) {
		linux_error = (int)PTR_ERR(create.task);
		kfree(record);
		if (linux_error < 0)
			return -linux_error;
		return ENOMEM;
	}

	/* Sets nice 0 explicitly and publishes the stopped thread record. */
	set_user_nice(create.task, 0);
	record->task = create.task;
	*result = record;

	/* Succeeded: caller owns the stopped thread until starting it. */
	return 0;
}

/*
 * Starts a joinable kernel thread created by ikvf_kthread_create().
 */
void
ikvf_thread_start(
	struct ikvf_thread *thread)
{
	/* Launches the thread in joinable mode so ikvf_thread_wait() reaps it. */
	ikvf_thread_launch(thread, false);
}

/*
 * Performs a non-blocking reap of a joinable thread.
 *
 * Returns EBUSY while the thread has not finished, EINVAL for NULL, or 0
 * after releasing the caller's record reference (storing 0 in *status when
 * non-NULL).  Relies on Linux completion_done() acquiring and releasing
 * wait.lock so complete() on the exiting thread has finished touching done.
 */
int
ikvf_thread_wait(
	struct ikvf_thread *thread,
	int *status)
{
	bool finished;

	/* Rejects a missing thread handle. */
	if (thread == NULL)
		return EINVAL;

	/* Never sleeps: reports EBUSY until complete() has finished. */
	finished = completion_done(&thread->done);
	if (!finished)
		return EBUSY;

	/* Publishes zero exit status and drops the reaper's record reference. */
	if (status != NULL)
		*status = 0;

	ikvf_thread_put(thread);

	/* Succeeded: joinable thread has finished and caller reference is released. */
	return 0;
}

/*
 * Starts a detached kernel thread whose record is freed automatically on exit.
 */
void
ikvf_kern_thread_start_detached(
	struct ikvf_thread *thread)
{
	/* Launches the thread in detached mode; caller must not touch thread again. */
	ikvf_thread_launch(thread, true);
}

/*
 * Returns the calling task cast to the opaque mirrored thread handle.
 *
 * Mirrored drivers never compare thread_current() with records created by
 * ikvf_kthread_create().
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
 * Returns the thread group ID (process ID) of a handle from thread_current().
 */
ikvf_s32
ikvf_kern_thread_pid(
	const struct ikvf_thread *thread)
{
	struct task_struct *task;
	pid_t pid;

	/* Reports zero for a missing handle. */
	if (thread == NULL)
		return 0;

	/* Reads the Linux thread group ID corresponding to POSIX PID. */
	task = (struct task_struct *)thread;
	pid = task_tgid_nr(task);

	/* Reports the task's process ID. */
	return (ikvf_s32)pid;
}

/*
 * Returns the thread ID of a handle from thread_current().
 */
ikvf_s32
ikvf_kern_thread_tid(
	const struct ikvf_thread *thread)
{
	struct task_struct *task;
	pid_t tid;

	/* Reports zero for a missing handle. */
	if (thread == NULL)
		return 0;

	/* Reads the Linux task PID corresponding to POSIX TID. */
	task = (struct task_struct *)thread;
	tid = task_pid_nr(task);

	/* Reports the task's thread ID. */
	return (ikvf_s32)tid;
}

/* Executes kthread_create() inside system_unbound_wq with entry symbol name. */
static void
ikvf_thread_create_work_fn(
	struct work_struct *work)
{
	struct ikvf_thread_create_work *create;
	const void *entry_addr;
	struct task_struct *task;

	create = container_of(work, struct ikvf_thread_create_work, work);
	entry_addr = (const void *)create->record->entry;

	/* Creates the stopped kthread named after the entry symbol. */
	task = kthread_create(ikvf_thread_trampoline,
			      create->record,
			      "%ps",
			      entry_addr);
	create->task = task;
}

/* Runs inside ikvf.ko text to wrap entry(arg), teardown, and safe exit. */
static int
ikvf_thread_trampoline(
	void *data)
{
	struct ikvf_thread *record;
	void (*entry)(void *);
	void *arg;
	const void *entry_addr;
	bool detached;

	/* Snapshots record fields into locals before entry or record teardown. */
	record = (struct ikvf_thread *)data;
	entry = record->entry;
	arg = record->arg;
	entry_addr = (const void *)entry;
	detached = record->detached;

	/* Executes the driver thread body. */
	entry(arg);

	/*
	 * Publishes exit for joinable threads and drops the trampoline's record
	 * reference before signaling external-module exit.  Detached records
	 * drop their sole reference and are freed here.
	 */
	if (!detached)
		complete(&record->done);

	ikvf_thread_put(record);

	/*
	 * Announces return from the caller module's text; nothing belonging to
	 * entry's module may be touched after this call.
	 */
	ikvf_thread_end(entry_addr);

	/* Drops ikvf.ko's reference and terminates the kthread inside vmlinux. */
	module_put_and_kthread_exit(0);
}

/* Accounts module ownership before waking a stopped thread record. */
static void
ikvf_thread_launch(
	struct ikvf_thread *thread,
	bool detached)
{
	struct task_struct *task;
	const void *entry_addr;

	/* Ignores a missing or uninitialized thread record. */
	if (thread == NULL || thread->task == NULL)
		return;

	/* Copies task and entry before wake_up_process() transfers ownership. */
	task = thread->task;
	entry_addr = (const void *)thread->entry;
	thread->detached = detached;

	/* Joinable threads retain one extra reference for ikvf_thread_wait(). */
	if (!detached)
		refcount_inc(&thread->refs);

	/* Pins external entry tracking and ikvf.ko BEFORE waking the kthread. */
	ikvf_thread_begin(entry_addr);
	__module_get(THIS_MODULE);

	/* Makes the kthread runnable; detached records may free immediately after. */
	wake_up_process(task);
}

/* Drops one reference on record and frees it when the final reference ends. */
static void
ikvf_thread_put(
	struct ikvf_thread *record)
{
	bool last;

	/* Frees the record once both trampoline and joiner (or detached trampoline) drop it. */
	last = refcount_dec_and_test(&record->refs);
	if (last)
		kfree(record);
}
