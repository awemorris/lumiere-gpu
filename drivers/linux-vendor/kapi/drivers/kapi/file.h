/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Open file flags and opaque file forward declaration for mirrored sources.
 */

#ifndef IKVF_KAPI_FILE_H
#define IKVF_KAPI_FILE_H

#include "../../../shim/ikvf-abi.h"

#define O_RDONLY	IKVF_O_RDONLY
#define O_WRONLY	IKVF_O_WRONLY
#define O_RDWR		IKVF_O_RDWR
#define O_ACCMODE	IKVF_O_ACCMODE
#define O_NONBLOCK	IKVF_O_NONBLOCK
#define O_CLOEXEC	IKVF_O_CLOEXEC
#define O_CLOFORK	IKVF_O_CLOFORK

#endif
