/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Exported kernel-handle interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_HANDLE_H
#define IKVF_KAPI_HANDLE_H

#include <stdint.h>

#include "../../../shim/ikvf-abi.h"
#include "atomic.h"

#define KERNEL_HANDLE_DRIVER	IKVF_KERNEL_HANDLE_DRIVER

#define handle_create		ikvf_handle_create
#define handle_get		ikvf_handle_get
#define handle_put		ikvf_handle_put
#define handle_fd_get		ikvf_handle_fd_get
#define handle_fd_install	ikvf_handle_fd_install

#endif
