/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Physical memory allocation and page protection interface for mirrored sources.
 */

#ifndef IKVF_KAPI_PMEM_H
#define IKVF_KAPI_PMEM_H

#include <stddef.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

typedef ikvf_uptr kern_physaddr_t;

#define KERN_PROT_READ		IKVF_KERN_PROT_READ
#define KERN_PROT_WRITE		IKVF_KERN_PROT_WRITE
#define KERN_PROT_EXEC		IKVF_KERN_PROT_EXEC
#define KERN_DEVICE_UNCACHED	IKVF_KERN_DEVICE_UNCACHED

#define kern_pmem_alloc_limited		ikvf_kern_pmem_alloc_limited
#define kern_pmem_free			ikvf_kern_pmem_free
#define kern_pmem_to_kernel		ikvf_kern_pmem_to_kernel
#define kern_pmem_map_uncached		ikvf_kern_pmem_map_uncached
#define kern_pmem_unmap_uncached	ikvf_kern_pmem_unmap_uncached

#endif
