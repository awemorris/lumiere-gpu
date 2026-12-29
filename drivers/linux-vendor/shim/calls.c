/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Per-task call-context tracking for poll and mmap operations.
 *
 * Callers place a struct ikvf_call on their own stack and link it around a
 * dispatch into mirrored code so nested callbacks (poll_wait_object,
 * vm_device_create, and waitq_sleep deadlock checks) can identify the
 * active call for the current task.
 */

#include <linux/list.h>
#include <linux/sched.h>
#include <linux/spinlock.h>

#include "ikvf-abi.h"

/* Protects the active call list across tasks and IRQ-disabled lookups. */
static DEFINE_SPINLOCK(ikvf_call_lock);

/* Active stack-owned call records linked with newest entries first. */
static LIST_HEAD(ikvf_call_list);

/*
 * Links call onto the active call list for the current task.
 */
void
ikvf_call_begin(
	struct ikvf_call *call,
	enum ikvf_call_kind kind,
	void *arg)
{
	unsigned long flags;

	/* Ignores a missing call record. */
	if (call == NULL)
		return;

	/* Initializes the caller-owned stack record for current. */
	INIT_LIST_HEAD(&call->node);
	call->task = current;
	call->kind = kind;
	call->arg = arg;

	/* Inserts at the head so nested calls resolve innermost first. */
	spin_lock_irqsave(&ikvf_call_lock, flags);

	list_add(&call->node, &ikvf_call_list);

	spin_unlock_irqrestore(&ikvf_call_lock, flags);
}

/*
 * Unlinks a call record previously registered by ikvf_call_begin().
 */
void
ikvf_call_end(
	struct ikvf_call *call)
{
	unsigned long flags;

	/* Ignores a missing call record. */
	if (call == NULL)
		return;

	/* Removes the stack record before the caller returns. */
	spin_lock_irqsave(&ikvf_call_lock, flags);

	list_del_init(&call->node);

	spin_unlock_irqrestore(&ikvf_call_lock, flags);
}

/*
 * Finds the active call record matching current and kind, or returns NULL.
 */
struct ikvf_call *
ikvf_call_find(
	enum ikvf_call_kind kind)
{
	struct ikvf_call *entry;
	struct ikvf_call *found;
	struct task_struct *caller;
	unsigned long flags;

	caller = current;
	found = NULL;

	/* Scans the list under the spinlock for this task's innermost record. */
	spin_lock_irqsave(&ikvf_call_lock, flags);

	list_for_each_entry(entry, &ikvf_call_list, node) {
		if (entry->task == caller && entry->kind == kind) {
			found = entry;
			break;
		}
	}

	spin_unlock_irqrestore(&ikvf_call_lock, flags);

	/* Reports absence when this task is not inside a matching call. */
	if (found == NULL)
		return NULL;

	/* Succeeded: caller owns the returned stack record until ikvf_call_end(). */
	return found;
}
