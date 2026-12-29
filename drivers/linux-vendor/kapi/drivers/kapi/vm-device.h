/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Device memory mapping interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_VM_DEVICE_H
#define IKVF_KAPI_VM_DEVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"
#include "atomic.h"

#define VM_DEVICE_MMIO		IKVF_VM_DEVICE_MMIO
#define VM_DEVICE_UNCACHED_RAM	IKVF_VM_DEVICE_UNCACHED_RAM
#define VM_DEVICE_WRITE_COMBINE	IKVF_VM_DEVICE_WRITE_COMBINE
#define VM_DEVICE_NO_FORK	IKVF_VM_DEVICE_NO_FORK

#define vm_device_create	ikvf_vm_device_create

#endif
