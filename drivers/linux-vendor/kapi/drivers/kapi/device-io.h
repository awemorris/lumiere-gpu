/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Memory-mapped device register access for mirrored driver sources.
 */

#ifndef IKVF_KAPI_DEVICE_IO_H
#define IKVF_KAPI_DEVICE_IO_H

#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

#define kern_mmio_read32	ikvf_kern_mmio_read32
#define kern_mmio_write32	ikvf_kern_mmio_write32
#define kern_io_read_barrier	ikvf_kern_io_read_barrier
#define kern_io_write_barrier	ikvf_kern_io_write_barrier

#endif
