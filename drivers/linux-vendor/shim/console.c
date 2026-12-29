/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Boot framebuffer and text-console handover hooks.
 *
 * The Linux vendor driver does not manage a kernel text console on the GPU
 * display; VT and input handling belong to user space.
 */

#include <linux/errno.h>
#include <linux/string.h>

#include "ikvf-abi.h"

/*
 * Reports that no firmware boot framebuffer is managed by the shim.
 */
int
ikvf_kern_boot_framebuffer(
	const char *prefix,
	struct ikvf_kern_boot_framebuffer *framebuffer)
{
	(void)prefix;

	/* Clears the caller's record so no stale fields remain on error. */
	if (framebuffer != NULL)
		memset(framebuffer, 0, sizeof(*framebuffer));

	/* Reports no boot framebuffer available. */
	return ENODEV;
}

/*
 * Reports that no kernel text console uses the given display ranges.
 */
int
ikvf_kern_text_end(
	const struct ikvf_kern_text_range *ranges,
	unsigned count)
{
	(void)ranges;
	(void)count;

	/* Succeeded: no text console draws on the GPU display. */
	return 0;
}

/*
 * Reports that text-console handover is unsupported in this port.
 */
int
ikvf_kern_text_leave(
	const struct ikvf_kern_text_range *ranges,
	unsigned count)
{
	(void)ranges;
	(void)count;

	/* Reports unsupported so the core records permanent console absence. */
	return EOPNOTSUPP;
}

/*
 * Reports that text-console restoration is unsupported in this port.
 */
int
ikvf_kern_text_restart(
	const struct ikvf_kern_boot_framebuffer *surface)
{
	(void)surface;

	/* Reports unsupported because no kernel text console exists. */
	return EOPNOTSUPP;
}

/*
 * Ignores boot splash progress completion.
 */
void
ikvf_kern_text_progress_end(void)
{
}

/*
 * Ignores registration of a text-console return callback.
 */
void
ikvf_kern_text_set_return(
	int (*give_back)(void))
{
	(void)give_back;
}

/*
 * Ignores console keyboard hold requests.
 */
void
ikvf_tty_console_input_hold(void)
{
}

/*
 * Ignores console keyboard release requests.
 */
void
ikvf_tty_console_input_unhold(void)
{
}
