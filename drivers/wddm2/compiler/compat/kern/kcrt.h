/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Userspace C runtime compatibility shim for the zedBSD compiler.
 */

#ifndef GHCI_COMPAT_KERN_KCRT_H
#define GHCI_COMPAT_KERN_KCRT_H

#include <stddef.h>
#include <string.h>

#define kern_memset(dst, c, n)		memset((dst), (c), (n))
#define kern_memcpy(dst, src, n)	memcpy((dst), (src), (n))
#define kern_memmove(dst, src, n)	memmove((dst), (src), (n))
#define kern_memcmp(a, b, n)		memcmp((a), (b), (n))

#endif /* GHCI_COMPAT_KERN_KCRT_H */
