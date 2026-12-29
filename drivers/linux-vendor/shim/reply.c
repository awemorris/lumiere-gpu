/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Mirrored-world export reply inspection.
 *
 * Reads allocation sizes directly from mirrored UAPI reply structures during
 * handle publication so the Linux shim world never includes mirrored UAPI
 * headers.
 */

#include <stddef.h>
#include <stdint.h>
#include <uapi/gpu.h>
#include <uapi/gpu-allocation.h>
#include <uapi/gpu-display.h>
#include <uapi/gpu-fence.h>

#include "ikvf-abi.h"

/*
 * Keeps the fixed Linux ioctl payload sizes checked against mirrored UAPI
 * definitions so any layout change stops the build immediately.
 */
_Static_assert(sizeof(struct gpu_resource_export) == 88U, "gpu_resource_export size");
_Static_assert(sizeof(struct gpu_allocation_export) == 184U, "gpu_allocation_export size");
_Static_assert(sizeof(struct gpu_fence_create) == 32U, "gpu_fence_create size");
_Static_assert(sizeof(struct gpu_display_fence) == 40U, "gpu_display_fence size");

/*
 * Extracts the validated allocation byte size from a kernel-owned export reply
 * structure, or returns 0 when command, byte length, or size is invalid.
 */
ikvf_size
ikvf_reply_bytes(
	ikvf_u32 command,
	const void *source,
	ikvf_size bytes)
{
	const struct gpu_resource_export *image_reply;
	const struct gpu_allocation_export *alloc_reply;
	ikvf_u64 allocation_bytes;
	ikvf_size max_size;

	/* Rejects a missing kernel reply buffer. */
	if (source == NULL)
		return 0U;

	/* Extracts the allocation size only for known export ioctls of exact size. */
	allocation_bytes = 0U;
	if (command == (ikvf_u32)GPU_RESOURCE_EXPORT) {
		if (bytes != sizeof(*image_reply))
			return 0U;

		image_reply = (const struct gpu_resource_export *)source;
		allocation_bytes = image_reply->image.allocation_bytes;
	} else if (command == (ikvf_u32)GPU_ALLOCATION_EXPORT) {
		if (bytes != sizeof(*alloc_reply))
			return 0U;

		alloc_reply = (const struct gpu_allocation_export *)source;
		allocation_bytes = alloc_reply->allocation.allocation_bytes;
	} else {
		return 0U;
	}

	/* Rejects zero-byte or unrepresentable allocation sizes. */
	max_size = ~(ikvf_size)0U;
	if (allocation_bytes == 0U || allocation_bytes > (ikvf_u64)max_size)
		return 0U;

	/* Succeeded: reports the exact allocation size in bytes. */
	return (ikvf_size)allocation_bytes;
}
