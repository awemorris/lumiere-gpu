/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Text-console handover interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_TEXT_DISPLAY_H
#define IKVF_KAPI_TEXT_DISPLAY_H

#include <stddef.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"
#include "platform.h"

/* Reports whether two framebuffer descriptions refer to the same screen. */
static __inline int
kern_text_surface_same(
	const struct kern_boot_framebuffer *first,
	const struct kern_boot_framebuffer *second)
{
	/* Compares the physical screen base address. */
	if (first->physical_base != second->physical_base)
		return 0;

	/* Compares the visible dimensions in pixels. */
	if (first->width != second->width)
		return 0;
	if (first->height != second->height)
		return 0;

	/* Compares the row pitch and pixel format. */
	if (first->pitch != second->pitch)
		return 0;
	if (first->format != second->format)
		return 0;

	/* Both descriptions name the same surface. */
	return 1;
}

#define kern_text_end		ikvf_kern_text_end
#define kern_text_leave		ikvf_kern_text_leave
#define kern_text_restart	ikvf_kern_text_restart
#define kern_text_progress_end	ikvf_kern_text_progress_end
#define kern_text_set_return	ikvf_kern_text_set_return

#endif
