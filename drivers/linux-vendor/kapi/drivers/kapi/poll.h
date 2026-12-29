/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Poll event constants and notification interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_POLL_H
#define IKVF_KAPI_POLL_H

#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

#define POLLIN		IKVF_POLLIN
#define POLLPRI		IKVF_POLLPRI
#define POLLOUT		IKVF_POLLOUT
#define POLLERR		IKVF_POLLERR
#define POLLHUP		IKVF_POLLHUP
#define POLLNVAL	IKVF_POLLNVAL
#define POLLRDNORM	IKVF_POLLRDNORM

#define poll_notify		ikvf_poll_notify
#define poll_notify_object	ikvf_poll_notify_object
#define poll_wait_object	ikvf_poll_wait_object

#endif
