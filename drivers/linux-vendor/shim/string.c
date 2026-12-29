/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * String and formatting helpers for mirrored driver sources.
 */

#include <linux/kernel.h>
#include <linux/stdarg.h>
#include <linux/string.h>

#include "ikvf-abi.h"

/*
 * Compares two memory ranges byte by byte.
 *
 * Returns a negative, zero, or positive integer following memcmp().
 */
int
ikvf_kern_memcmp(
	const void *left,
	const void *right,
	ikvf_size count)
{
	int difference;

	/* Compares the requested byte range with the kernel runtime. */
	difference = memcmp(left, right, count);

	/* Reports the ordering result. */
	return difference;
}

/*
 * Measures the length of a NUL-terminated string in bytes.
 */
ikvf_size
ikvf_kern_strlen(
	const char *string)
{
	ikvf_size length;

	/* Counts the bytes preceding the terminating NUL. */
	length = strlen(string);

	/* Reports the measured length. */
	return length;
}

/*
 * Formats a string into a fixed-capacity buffer.
 *
 * Returns the full length that would have been written excluding the NUL
 * terminator, matching vsnprintf() rather than vscnprintf().
 */
int
ikvf_kern_snprintf(
	char *buffer,
	ikvf_size capacity,
	const char *format,
	...)
{
	va_list arguments;
	int length;

	/* Formats the argument list using standard snprintf length semantics. */
	va_start(arguments, format);
	length = vsnprintf(buffer, capacity, format, arguments);
	va_end(arguments);

	/* Reports the required output length. */
	return length;
}
