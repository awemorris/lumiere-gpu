/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Linux module entry point for ikvf_ghci.ko.
 *
 * Verifies the mirrored GHCI bridge is linked without binding any platform
 * or PCI device.
 */

#include <linux/errno.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/printk.h>

#include "bridge.h"

static int __init ikvf_ghci_init(void);
static void __exit ikvf_ghci_exit(void);

/* Initializes ikvf_ghci.ko without binding hardware devices. */
static int __init
ikvf_ghci_init(void)
{
	int present;

	/* Confirms the mirrored GHCI bridge is linked into the module. */
	present = ikvf_ghci_present();
	if (present == 0)
		return -ENODEV;

	/* Reports successful load of the GHCI backend module. */
	pr_info("ikvf_ghci: loaded\n");

	/* Succeeded: module is loaded without binding a bus device. */
	return 0;
}

/* Shuts down ikvf_ghci.ko on module unload. */
static void __exit
ikvf_ghci_exit(void)
{
	/* Reports clean module removal. */
	pr_info("ikvf_ghci: unloaded\n");
}

module_init(ikvf_ghci_init);
module_exit(ikvf_ghci_exit);

MODULE_AUTHOR("Awe Morris");
MODULE_DESCRIPTION("GHCI GPU backend driver for IKVF");
MODULE_LICENSE("GPL and additional rights");
