/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Userspace memory allocator compatibility shim for the zedBSD compiler.
 */

#ifndef GHCI_COMPAT_KERN_KMEM_H
#define GHCI_COMPAT_KERN_KMEM_H

#include <stdlib.h>

#define kern_malloc(sz)			malloc((sz))
#define kern_calloc(n, sz)		calloc((n), (sz))
#define kern_realloc(p, sz)		realloc((p), (sz))
#define kern_free(p)			free((p))

#endif /* GHCI_COMPAT_KERN_KMEM_H */
