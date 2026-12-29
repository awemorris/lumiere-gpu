/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Character-device interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_CDEV_H
#define IKVF_KAPI_CDEV_H

#include <stddef.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"
#include "atomic.h"

#ifndef IKVF_KAPI_DEV_T_DEFINED
#define IKVF_KAPI_DEV_T_DEFINED
typedef ikvf_u32 dev_t;
#endif

#ifndef IKVF_KAPI_OFF_T_DEFINED
#define IKVF_KAPI_OFF_T_DEFINED
typedef ikvf_s64 off_t;
#endif

#ifndef IKVF_KAPI_UID_T_DEFINED
#define IKVF_KAPI_UID_T_DEFINED
typedef ikvf_u32 uid_t;
#endif

typedef ikvf_cdev_finalizer_t cdev_finalizer_t;

#define cdev_register_managed	ikvf_cdev_register_managed
#define cdev_unregister		ikvf_cdev_unregister
#define cdev_release		ikvf_cdev_release
#define cdev_file_private	ikvf_cdev_file_private
#define cdev_file_set_private	ikvf_cdev_file_set_private
#define cdev_file_status_flags	ikvf_cdev_file_status_flags
#define cdev_caller_access	ikvf_cdev_caller_access

#endif
