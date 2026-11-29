/*
 * Lumiere GPU — Errno Compatibility Shim for zedBSD Compiler
 * SPDX-License-Identifier: Zlib
 */

#ifndef GHCI_COMPAT_UAPI_ERRNO_H
#define GHCI_COMPAT_UAPI_ERRNO_H

#include <errno.h>

#ifndef ENOTSUP
#ifdef EOPNOTSUPP
#define ENOTSUP EOPNOTSUPP
#else
#define ENOTSUP 95
#endif
#endif

#endif /* GHCI_COMPAT_UAPI_ERRNO_H */
