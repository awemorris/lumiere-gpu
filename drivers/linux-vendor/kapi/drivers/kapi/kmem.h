/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Kernel heap allocation interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_KMEM_H
#define IKVF_KAPI_KMEM_H

#include <stddef.h>

#include "../../../shim/ikvf-abi.h"

#define kern_malloc	ikvf_kern_malloc
#define kern_calloc	ikvf_kern_calloc
#define kern_free	ikvf_kern_free

#endif
