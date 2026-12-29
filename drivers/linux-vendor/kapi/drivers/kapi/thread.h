/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Kernel thread interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_THREAD_H
#define IKVF_KAPI_THREAD_H

#include <stdint.h>

#include "../../../shim/ikvf-abi.h"
#include "sched-priority.h"

#ifndef IKVF_KAPI_PID_T_DEFINED
#define IKVF_KAPI_PID_T_DEFINED
typedef ikvf_s32 pid_t;
#endif

#ifndef IKVF_KAPI_TID_T_DEFINED
#define IKVF_KAPI_TID_T_DEFINED
typedef ikvf_s32 tid_t;
#endif

#define thread_current			ikvf_thread_current
#define curthread			(thread_current())
#define kthread_create			ikvf_kthread_create
#define thread_start			ikvf_thread_start
#define thread_wait			ikvf_thread_wait
#define kern_thread_sleep_until		ikvf_kern_thread_sleep_until
#define kern_thread_start_detached	ikvf_kern_thread_start_detached
#define kern_thread_pid			ikvf_kern_thread_pid
#define kern_thread_tid			ikvf_kern_thread_tid

#endif
