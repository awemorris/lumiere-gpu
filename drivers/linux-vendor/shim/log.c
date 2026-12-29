/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Rate-limited kernel logging and reference-count diagnostics.
 */

#include <linux/bug.h>
#include <linux/ktime.h>
#include <linux/printk.h>
#include <linux/spinlock.h>
#include <linux/stdarg.h>
#include <linux/string.h>

#include "ikvf-abi.h"

/* Maximum bytes formatted by one ikvf_kern_logf() call including NUL. */
#define IKVF_LOG_BUFFER_BYTES	512U

/* Rate-limit window length in nanoseconds (5 seconds). */
#define IKVF_LOG_WINDOW_NS	(5ULL * NSEC_PER_SEC)

/* Maximum lines emitted within one 5-second window before suppressing. */
#define IKVF_LOG_BURST_LINES	200U

/*
 * Protects the rate-limit window state across all contexts, including hard
 * interrupts.
 */
static DEFINE_RAW_SPINLOCK(ikvf_log_lock);

/*
 * Monotonic start timestamp of the current 5-second rate-limit window, in
 * nanoseconds.  Zero until the first log line is emitted; protected by
 * ikvf_log_lock.
 */
static u64 ikvf_log_window_start;

/*
 * Number of lines emitted in the current rate-limit window; protected by
 * ikvf_log_lock.
 */
static unsigned int ikvf_log_window_lines;

/*
 * Number of lines dropped in the current rate-limit window; reported once
 * the window rolls over.  Protected by ikvf_log_lock.
 */
static unsigned long ikvf_log_window_dropped;

static void ikvf_log_emit_line(const char *line, size_t length);

/*
 * Formats a diagnostic message up to 512 bytes and prints it with an
 * "ikvf: " prefix, subject to a 200-line per 5-second rate limit.
 */
void
ikvf_kern_logf(
	const char *format,
	...)
{
	char buffer[IKVF_LOG_BUFFER_BYTES];
	va_list arguments;
	const char *cursor;
	const char *newline;
	size_t length;

	/* Ignores a missing format string. */
	if (format == NULL)
		return;

	/* Formats the message into a bounded stack buffer. */
	va_start(arguments, format);
	(void)vsnprintf(buffer, sizeof(buffer), format, arguments);
	va_end(arguments);

	/* Emits each newline-delimited segment with its own prefix. */
	cursor = buffer;
	while (*cursor != '\0') {
		newline = strchr(cursor, '\n');
		if (newline != NULL) {
			length = (size_t)(newline - cursor);
			ikvf_log_emit_line(cursor, length);
			cursor = newline + 1;
		} else {
			length = strlen(cursor);
			ikvf_log_emit_line(cursor, length);
			break;
		}
	}
}

/*
 * Reports a reference-count misuse once without halting the kernel.
 */
void
ikvf_refcount_bug(
	const char *what)
{
	const char *label;

	/* Uses a safe fallback label when none was provided. */
	label = "unknown";
	if (what != NULL)
		label = what;

	/* Emits a single stack trace on the first refcount bug seen. */
	WARN_ONCE(1, "ikvf: reference count bug in %s; count saturated\n", label);
}

/* Applies the 5-second / 200-line rate limit and prints one line. */
static void
ikvf_log_emit_line(
	const char *line,
	size_t length)
{
	unsigned long flags;
	unsigned long suppressed;
	u64 now;
	bool allowed;

	suppressed = 0UL;
	allowed = false;

	/* Evaluates and updates the rate-limit window under the raw spinlock. */
	raw_spin_lock_irqsave(&ikvf_log_lock, flags);

	now = ktime_get_ns();
	if (ikvf_log_window_start == 0ULL ||
	    now - ikvf_log_window_start >= IKVF_LOG_WINDOW_NS) {
		suppressed = ikvf_log_window_dropped;
		ikvf_log_window_start = now;
		ikvf_log_window_lines = 0U;
		ikvf_log_window_dropped = 0UL;
	}

	if (ikvf_log_window_lines < IKVF_LOG_BURST_LINES) {
		ikvf_log_window_lines++;
		allowed = true;
	} else {
		ikvf_log_window_dropped++;
	}

	raw_spin_unlock_irqrestore(&ikvf_log_lock, flags);

	/* Reports how many lines were dropped in the previous window. */
	if (suppressed > 0UL)
		printk(KERN_INFO "ikvf: suppressed %lu log lines\n", suppressed);

	/* Prints the line when permitted by the rate limit. */
	if (allowed)
		printk(KERN_INFO "ikvf: %.*s\n", (int)length, line);
}
