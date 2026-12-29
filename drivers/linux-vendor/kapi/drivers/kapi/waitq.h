/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Wait-queue interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_WAITQ_H
#define IKVF_KAPI_WAITQ_H

#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

#define WAITQ_INTERRUPTIBLE	IKVF_WAITQ_INTERRUPTIBLE

#define waitq_init		ikvf_waitq_init
#define waitq_sequence		ikvf_waitq_sequence
#define waitq_sleep		ikvf_waitq_sleep
#define waitq_wake_all		ikvf_waitq_wake_all

#endif
