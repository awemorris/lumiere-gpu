/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Boot framebuffer query interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_PLATFORM_H
#define IKVF_KAPI_PLATFORM_H

#include <stddef.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

/*
 * Forwards kern_boot_framebuffer() as an inline wrapper instead of an
 * object-like macro so the tag "struct kern_boot_framebuffer" is not renamed.
 */
static __inline int
kern_boot_framebuffer(
	const char *prefix,
	struct kern_boot_framebuffer *framebuffer)
{
	int error;

	/* Queries the shim's boot framebuffer handler. */
	error = ikvf_kern_boot_framebuffer(prefix, framebuffer);
	if (error != 0)
		return error;

	/* Succeeded: framebuffer description was populated. */
	return 0;
}

#endif
