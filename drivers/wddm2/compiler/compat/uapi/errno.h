/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Errno compatibility shim for the zedBSD compiler.
 */

#ifndef GHCI_COMPAT_UAPI_ERRNO_H
#define GHCI_COMPAT_UAPI_ERRNO_H

#include <errno.h>

#ifndef ENOTSUP
#ifdef EOPNOTSUPP
#define ENOTSUP				EOPNOTSUPP
#else
#define ENOTSUP				95
#endif
#endif

#endif /* GHCI_COMPAT_UAPI_ERRNO_H */
