/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Internal declarations shared only among Linux-world translation units
 * linked into ikvf.ko.  Mirrored zedBSD files and backend modules never
 * include this header.
 */

#ifndef IKVF_SHIM_INTERNAL_H
#define IKVF_SHIM_INTERNAL_H

#include <linux/types.h>

/* Returns the number of lockdep class slots currently allocated in lock.c. */
unsigned int ikvf_lock_class_count(void);

/* Returns the slot index [0..63] for name in lock.c, or -1 if not present. */
int ikvf_lock_class_slot(const char *name);

/* Reports whether MMIO accesses are currently blocked. */
bool ikvf_mmio_is_blocked(void);

/* Runs the built-in kernel self-test suite (level 1=normal, 2=with WARN paths). */
int ikvf_selftest_run(int level);

/* Runs wait-queue and kernel-thread self-tests, adding counts to *total and *failed. */
void ikvf_selftest_wait_run(int level, bool skip_timed, unsigned int *total, unsigned int *failed);

#endif /* IKVF_SHIM_INTERNAL_H */
