// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_disp.c: GHCI 1.0 display controller stub.
 *
 * The legacy DISP2 MMIO window (GHCI_DC_*) was retired in GHCI 1.0; display
 * configuration is now driven via CP ring commands (CMD_DISP_* / CMD_FLIP).
 */

#include "ghci_drv.h"

void ghci_disp_irq(struct ghci_device *gdev)
{
	(void)gdev;
}

int ghci_disp_init(struct ghci_device *gdev)
{
	gdev->has_display = false;
	return 0;
}

void ghci_disp_fini(struct ghci_device *gdev)
{
	(void)gdev;
}
