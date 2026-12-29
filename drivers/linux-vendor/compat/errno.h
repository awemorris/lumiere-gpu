/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Linux error numbers for mirrored driver sources.
 *
 * Uses <asm-generic/errno.h> directly so that Linux kernel type headers are
 * not pulled into the mirrored compilation world.
 */

#ifndef IKVF_COMPAT_ERRNO_H
#define IKVF_COMPAT_ERRNO_H

#include <asm-generic/errno.h>

#ifndef ENOTSUP
#define ENOTSUP		EOPNOTSUPP
#endif

#ifndef EWOULDBLOCK
#define EWOULDBLOCK	EAGAIN
#endif

#endif
