/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * User memory copy interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_UACCESS_H
#define IKVF_KAPI_UACCESS_H

#include <stddef.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

#define copyin		ikvf_copyin
#define copyout		ikvf_copyout

#endif
