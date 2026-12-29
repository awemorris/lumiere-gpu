/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Minimal boolean definitions for mirrored driver sources.
 */

#ifndef IKVF_COMPAT_STDBOOL_H
#define IKVF_COMPAT_STDBOOL_H

#if !defined(__cplusplus)
#if !defined(__STDC_VERSION__) || __STDC_VERSION__ < 202311L
#define bool	_Bool
#define true	1
#define false	0
#endif
#endif

#define __bool_true_false_are_defined	1

#endif
