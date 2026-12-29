/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Mirrored-world bridge for ikvf_ghci.ko.
 *
 * Compiled with the mirrored zedBSD include paths so later bus glue can
 * construct and drive struct ghci_device without exposing zedBSD headers to
 * Linux kernel translation units.
 */

#include "bridge.h"

/*
 * Reports that the GHCI backend objects are linked into this module.
 */
int
ikvf_ghci_present(void)
{
	/* Succeeded: the GHCI backend translation units are present. */
	return 1;
}
