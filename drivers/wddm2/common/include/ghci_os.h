/*
 * Lumiere GPU — OS Abstraction for Path A User-Mode Driver (Vulkan ICD)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_OS_H
#define GHCI_OS_H

#include <stdint.h>
#include <stddef.h>
#include "ghci_kmd_umd_iface.h"

#ifdef __cplusplus
extern "C" {
#endif

struct ghci_os_adapter;
struct ghci_os_device;
struct ghci_os_bo;
struct ghci_os_sync;

typedef struct ghci_os_bo_create_info {
	uint64_t size_bytes;
	uint32_t alloc_flags;  /* GHCI_ALLOC_FLAG_* */
	uint32_t format;       /* GhciFormat */
	uint32_t width;
	uint32_t height;
	uint32_t stride_bytes;
} ghci_os_bo_create_info;

/* Adapter discovery & device lifecycle */
int  ghci_os_adapter_open(struct ghci_os_adapter **out_adapter,
			  GhciUmdAdapterInfo *out_info);
void ghci_os_adapter_close(struct ghci_os_adapter *adapter);

int  ghci_os_device_create(struct ghci_os_adapter *adapter,
			   struct ghci_os_device **out_dev);
void ghci_os_device_destroy(struct ghci_os_device *dev);

/* Buffer Objects & GPUVA */
int  ghci_os_bo_create(struct ghci_os_device *dev,
		       const ghci_os_bo_create_info *info,
		       struct ghci_os_bo **out_bo);
void ghci_os_bo_destroy(struct ghci_os_device *dev, struct ghci_os_bo *bo);
int  ghci_os_bo_map(struct ghci_os_device *dev, struct ghci_os_bo *bo,
		    void **out_cpu_ptr);
void ghci_os_bo_unmap(struct ghci_os_device *dev, struct ghci_os_bo *bo);
uint64_t ghci_os_bo_gpu_va(const struct ghci_os_bo *bo);

/* Synchronization (Monitored Fences) */
int  ghci_os_sync_create(struct ghci_os_device *dev, uint64_t initial_val,
			 struct ghci_os_sync **out_sync);
void ghci_os_sync_destroy(struct ghci_os_device *dev, struct ghci_os_sync *sync);
int  ghci_os_sync_wait(struct ghci_os_device *dev, struct ghci_os_sync *sync,
		       uint64_t value, uint64_t timeout_ns);
int  ghci_os_sync_signal(struct ghci_os_device *dev, struct ghci_os_sync *sync,
			 uint64_t value);

/* Command Buffer Submission */
int  ghci_os_submit(struct ghci_os_device *dev,
		    struct ghci_os_bo *cmd_bo, uint32_t cmd_dwords,
		    struct ghci_os_sync *signal_sync, uint64_t signal_val);

#ifdef __cplusplus
}
#endif

#endif /* GHCI_OS_H */
