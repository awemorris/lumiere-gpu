/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Spinlock and mutex interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_LOCK_H
#define IKVF_KAPI_LOCK_H

#include "../../../shim/ikvf-abi.h"
#include "atomic.h"
#include "waitq.h"

#define LOCK_RANK_DEVICE	IKVF_LOCK_RANK_DEVICE

#define spin_init		ikvf_spin_init
#define spin_lock_irqsave	ikvf_spin_lock_irqsave
#define spin_unlock_irqrestore	ikvf_spin_unlock_irqrestore
#define mutex_init		ikvf_mutex_init
#define mutex_lock		ikvf_mutex_lock
#define mutex_trylock		ikvf_mutex_trylock
#define mutex_unlock		ikvf_mutex_unlock

#endif
