/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Desktop thread-balancer notification interface (disabled on Linux).
 */

#ifndef IKVF_KAPI_DESKTOP_BALANCER_H
#define IKVF_KAPI_DESKTOP_BALANCER_H

#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

#ifndef CONFIG_KERN_DESKTOP_BALANCER
#define CONFIG_KERN_DESKTOP_BALANCER	0
#endif

#define KERN_DESKTOP_BALANCER_GPU_SUBMIT	IKVF_DESKTOP_BALANCER_GPU_SUBMIT
#define KERN_DESKTOP_BALANCER_GPU_PRESENT	IKVF_DESKTOP_BALANCER_GPU_PRESENT

/* No-op because the desktop thread balancer is disabled in this port. */
static __inline void
kern_desktop_balancer_note_gpu(
	uint32_t what)
{
	/* Discards the notification. */
	(void)what;
}

#endif
