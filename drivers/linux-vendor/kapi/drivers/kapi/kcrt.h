/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Kernel C runtime string and memory helpers for mirrored driver sources.
 */

#ifndef IKVF_KAPI_KCRT_H
#define IKVF_KAPI_KCRT_H

#include <stdarg.h>
#include <stddef.h>

#include "../../../shim/ikvf-abi.h"

/* Copies count non-overlapping bytes using the compiler builtin. */
static __inline void *
kern_memcpy(
	void *destination,
	const void *source,
	size_t count)
{
	/* Forwards to the compiler builtin, which links against Linux memcpy(). */
	return __builtin_memcpy(destination, source, count);
}

/* Copies count possibly overlapping bytes using the compiler builtin. */
static __inline void *
kern_memmove(
	void *destination,
	const void *source,
	size_t count)
{
	/* Forwards to the compiler builtin, which links against Linux memmove(). */
	return __builtin_memmove(destination, source, count);
}

/* Fills count bytes with value using the compiler builtin. */
static __inline void *
kern_memset(
	void *destination,
	int value,
	size_t count)
{
	/* Forwards to the compiler builtin, which links against Linux memset(). */
	return __builtin_memset(destination, value, count);
}

#define kern_memcmp	ikvf_kern_memcmp
#define kern_strlen	ikvf_kern_strlen
#define kern_snprintf	ikvf_kern_snprintf

#endif
