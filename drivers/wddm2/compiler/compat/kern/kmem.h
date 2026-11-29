/*
 * Lumiere GPU — Userspace Memory Allocator Compatibility Shim for zedBSD Compiler
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_COMPAT_KERN_KMEM_H
#define GHCI_COMPAT_KERN_KMEM_H

#include <stdlib.h>

#define kern_malloc(sz)     malloc((sz))
#define kern_calloc(n, sz)  calloc((n), (sz))
#define kern_realloc(p, sz) realloc((p), (sz))
#define kern_free(p)        free((p))

#endif /* GHCI_COMPAT_KERN_KMEM_H */
