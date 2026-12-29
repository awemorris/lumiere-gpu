/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Host unit test for shim/reply.c (ikvf_reply_bytes) and verification that
 * Linux-side ioctl encodings match mirrored UAPI definitions identically.
 */

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <uapi/gpu.h>
#include <uapi/gpu-allocation.h>
#include <uapi/gpu-display.h>
#include <uapi/gpu-fence.h>

#include "../../shim/ikvf-abi.h"

/* Mirrors the Linux-side fixed encodings declared in shim/internal.h. */
#define EXPECTED_IOCTL_GPU_RESOURCE_EXPORT	((ikvf_u32)_IOWR('G', 10, uint8_t[88]))
#define EXPECTED_IOCTL_GPU_ALLOCATION_EXPORT	((ikvf_u32)_IOWR('G', 14, uint8_t[184]))
#define EXPECTED_IOCTL_GPU_FENCE_CREATE		((ikvf_u32)_IOWR('G', 16, uint8_t[32]))
#define EXPECTED_IOCTL_GPU_DISPLAY_FENCE	((ikvf_u32)_IOWR('G', 54, uint8_t[40]))

static unsigned int g_passed;
static unsigned int g_failed;

static void check(const char *name, int condition);

/* Records and prints one unit test check. */
static void
check(
	const char *name,
	int condition)
{
	if (condition != 0) {
		g_passed++;
		printf("reply-unit: PASS %s\n", name);
	} else {
		g_failed++;
		printf("reply-unit: FAIL %s\n", name);
	}
}

/* Exercises ikvf_reply_bytes() across valid, mismatched, and invalid inputs. */
int
main(void)
{
	struct gpu_resource_export img_rep;
	struct gpu_allocation_export alloc_rep;
	struct gpu_fence_create fence_rep;
	ikvf_size got;

	/* Verifies mirrored UAPI ioctl encodings match Linux-side shim constants. */
	check("encoding_resource_export",
	      (ikvf_u32)GPU_RESOURCE_EXPORT == EXPECTED_IOCTL_GPU_RESOURCE_EXPORT);
	check("encoding_allocation_export",
	      (ikvf_u32)GPU_ALLOCATION_EXPORT == EXPECTED_IOCTL_GPU_ALLOCATION_EXPORT);
	check("encoding_fence_create",
	      (ikvf_u32)GPU_FENCE_CREATE == EXPECTED_IOCTL_GPU_FENCE_CREATE);
	check("encoding_display_fence",
	      (ikvf_u32)GPU_DISPLAY_FENCE == EXPECTED_IOCTL_GPU_DISPLAY_FENCE);

	/* Valid GPU_RESOURCE_EXPORT reply returns image.allocation_bytes. */
	memset(&img_rep, 0, sizeof(img_rep));
	img_rep.image.allocation_bytes = 65536ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_RESOURCE_EXPORT, &img_rep, sizeof(img_rep));
	check("resource_export_valid_size", got == 65536U);

	/* Non-page-aligned size is returned verbatim without rounding. */
	img_rep.image.allocation_bytes = 12345ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_RESOURCE_EXPORT, &img_rep, sizeof(img_rep));
	check("resource_export_unrounded_size", got == 12345U);

	/* Valid GPU_ALLOCATION_EXPORT reply returns allocation.allocation_bytes. */
	memset(&alloc_rep, 0, sizeof(alloc_rep));
	alloc_rep.allocation.allocation_bytes = 131072ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_ALLOCATION_EXPORT, &alloc_rep, sizeof(alloc_rep));
	check("allocation_export_valid_size", got == 131072U);

	/* Zero allocation_bytes returns 0 for both export ioctls. */
	img_rep.image.allocation_bytes = 0ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_RESOURCE_EXPORT, &img_rep, sizeof(img_rep));
	check("resource_export_zero_size", got == 0U);

	alloc_rep.allocation.allocation_bytes = 0ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_ALLOCATION_EXPORT, &alloc_rep, sizeof(alloc_rep));
	check("allocation_export_zero_size", got == 0U);

	/* Wrong byte length returns 0. */
	img_rep.image.allocation_bytes = 4096ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_RESOURCE_EXPORT, &img_rep, sizeof(img_rep) - 1U);
	check("resource_export_short_bytes", got == 0U);
	got = ikvf_reply_bytes((ikvf_u32)GPU_RESOURCE_EXPORT, &img_rep, sizeof(img_rep) + 1U);
	check("resource_export_long_bytes", got == 0U);

	alloc_rep.allocation.allocation_bytes = 4096ULL;
	got = ikvf_reply_bytes((ikvf_u32)GPU_ALLOCATION_EXPORT, &alloc_rep, sizeof(alloc_rep) - 1U);
	check("allocation_export_short_bytes", got == 0U);
	got = ikvf_reply_bytes((ikvf_u32)GPU_ALLOCATION_EXPORT, &alloc_rep, sizeof(alloc_rep) + 1U);
	check("allocation_export_long_bytes", got == 0U);

	/* Unknown or non-dma-buf ioctls return 0. */
	memset(&fence_rep, 0, sizeof(fence_rep));
	got = ikvf_reply_bytes((ikvf_u32)GPU_FENCE_CREATE, &fence_rep, sizeof(fence_rep));
	check("fence_create_returns_zero", got == 0U);
	got = ikvf_reply_bytes((ikvf_u32)GPU_DISPLAY_FENCE, &img_rep, sizeof(img_rep));
	check("display_fence_returns_zero", got == 0U);
	got = ikvf_reply_bytes((ikvf_u32)GPU_GET_INFO, &img_rep, sizeof(img_rep));
	check("unknown_cmd_returns_zero", got == 0U);
	got = ikvf_reply_bytes(0U, &img_rep, sizeof(img_rep));
	check("zero_cmd_returns_zero", got == 0U);

	/* NULL source returns 0. */
	got = ikvf_reply_bytes((ikvf_u32)GPU_RESOURCE_EXPORT, NULL, sizeof(img_rep));
	check("null_source_returns_zero", got == 0U);

	printf("reply-unit: total=%u passed=%u failed=%u\n",
	       g_passed + g_failed, g_passed, g_failed);

	if (g_failed != 0U)
		return 1;

	return 0;
}
