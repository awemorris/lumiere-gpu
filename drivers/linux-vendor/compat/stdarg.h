/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Minimal variable-argument definitions for mirrored driver sources.
 */

#ifndef IKVF_COMPAT_STDARG_H
#define IKVF_COMPAT_STDARG_H

typedef __builtin_va_list va_list;

#define va_start(ap, last)	__builtin_va_start((ap), (last))
#define va_end(ap)		__builtin_va_end((ap))
#define va_arg(ap, type)	__builtin_va_arg((ap), type)
#define va_copy(dst, src)	__builtin_va_copy((dst), (src))

#endif
