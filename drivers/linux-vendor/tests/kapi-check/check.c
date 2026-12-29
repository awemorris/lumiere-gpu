/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Compile-time verification that kapi/ and upstream zedBSD headers agree on
 * every constant, shared structure field, and function signature in table.h.
 */

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <drivers/kapi/atomic.h>
#include <drivers/kapi/cdev.h>
#include <drivers/kapi/clock.h>
#include <drivers/kapi/cred.h>
#include <drivers/kapi/desktop-balancer.h>
#include <drivers/kapi/device-io.h>
#include <drivers/kapi/file.h>
#include <drivers/kapi/handle.h>
#include <drivers/kapi/kcrt.h>
#include <drivers/kapi/klog.h>
#include <drivers/kapi/kmem.h>
#include <drivers/kapi/lock.h>
#include <drivers/kapi/page.h>
#include <drivers/kapi/platform.h>
#include <drivers/kapi/pmem.h>
#include <drivers/kapi/poll.h>
#include <drivers/kapi/sched-priority.h>
#include <drivers/kapi/syscall.h>
#include <drivers/kapi/text-display.h>
#include <drivers/kapi/thread.h>
#include <drivers/kapi/tty.h>
#include <drivers/kapi/uaccess.h>
#include <drivers/kapi/vm-device.h>
#include <drivers/kapi/waitq.h>

#define KAPI_CONST(name, expected) \
	_Static_assert((name) == (expected), "constant mismatch: " #name);

#define KAPI_FIELD(type, member, ...) \
	_Static_assert(__builtin_types_compatible_p( \
		__typeof__(((type *)0)->member), __VA_ARGS__), \
		"field mismatch: " #type "." #member);

#define KAPI_FUNC(name, ...) \
	_Static_assert(__builtin_types_compatible_p( \
		__typeof__(name), __VA_ARGS__), \
		"signature mismatch: " #name);

#include "table.h"

#undef KAPI_CONST
#undef KAPI_FIELD
#undef KAPI_FUNC

/* Ensures the translation unit defines at least one symbol for strict C. */
int ikvf_kapi_check_anchor(void);

/*
 * Dummy anchor function used only to validate compile-time assertions.
 */
int
ikvf_kapi_check_anchor(void)
{
	/* Succeeded: all static assertions compiled cleanly. */
	return 0;
}
