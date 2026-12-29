/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Credential check interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_CRED_H
#define IKVF_KAPI_CRED_H

#include "../../../shim/ikvf-abi.h"

#ifndef IKVF_KAPI_UID_T_DEFINED
#define IKVF_KAPI_UID_T_DEFINED
typedef ikvf_u32 uid_t;
#endif

#define kern_caller_is_superuser	ikvf_kern_caller_is_superuser

#endif
