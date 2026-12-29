/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Module entry point for ikvf.ko.
 *
 * Logs the mirrored upstream commit SHA at load time and runs the built-in
 * self-test suite when loaded with selftest=1 (or selftest=2 to exercise
 * warning-producing refcount bug paths).
 */

#include <linux/errno.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/printk.h>

#include "ikvf-abi.h"
#include "internal.h"

#ifndef IKVF_ZED_COMMIT
#define IKVF_ZED_COMMIT	"unknown"
#endif

/*
 * Controls built-in self-test execution at module load time:
 * 0 disables tests, 1 runs standard tests, 2 also runs refcount bug checks.
 */
static int ikvf_selftest_level;
module_param_named(selftest, ikvf_selftest_level, int, 0444);
MODULE_PARM_DESC(selftest, "Run built-in self-tests on load (0=off, 1=standard, 2=include refcount WARN paths)");

static int __init ikvf_init(void);
static void __exit ikvf_exit(void);

/* Initializes ikvf.ko and runs optional self-tests before accepting load. */
static int __init
ikvf_init(void)
{
	int failed;

	/* Reports the mirrored upstream commit SHA on every load. */
	pr_info("ikvf: loaded (zedBSD %s)\n", IKVF_ZED_COMMIT);

	/* Runs the built-in self-test suite when requested by module parameter. */
	if (ikvf_selftest_level > 0) {
		failed = ikvf_selftest_run(ikvf_selftest_level);
		if (failed != 0)
			return -EIO;
	}

	/* Succeeded: module is ready for backend drivers. */
	return 0;
}

/* Shuts down ikvf.ko on module unload. */
static void __exit
ikvf_exit(void)
{
	/* Logs clean module removal. */
	pr_info("ikvf: unloaded\n");
}

module_init(ikvf_init);
module_exit(ikvf_exit);

MODULE_AUTHOR("Awe Morris");
MODULE_DESCRIPTION("IKVF GPU core framework");
MODULE_LICENSE("GPL and additional rights");
