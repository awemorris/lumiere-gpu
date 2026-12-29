/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Internal Linux-world interface between the common GHCI lifecycle glue
 * (ghci/glue.c) and the platform/PCI bus bindings (platform.c, pci.c).
 */

#ifndef IKVF_GHCI_GLUE_H
#define IKVF_GHCI_GLUE_H

#include <linux/compiler_types.h>
#include <linux/interrupt.h>
#include <linux/mutex.h>
#include <linux/types.h>

#include "bridge.h"

/* Driver name registered with both platform and PCI buses. */
#define IKVF_GHCI_DRIVER_NAME	"ikvf_ghci"

struct device;
struct ikvf_ghci_dev;

/*
 * Bus-specific hardware operations implemented by platform.c and pci.c.
 */
struct ikvf_ghci_bus {
	int (*reset_pulse)(struct ikvf_ghci_dev *gdev);
	void (*reset_hold)(struct ikvf_ghci_dev *gdev);
	int (*take_irq)(struct ikvf_ghci_dev *gdev, int *polled);
	void (*release_irq)(struct ikvf_ghci_dev *gdev);
	int (*bus_master)(struct ikvf_ghci_dev *gdev, int on);
	void (*cleanup_bus)(struct ikvf_ghci_dev *gdev);
};

/*
 * Non-devm device record owned by ghci_probe/remove/shutdown.
 *
 * Kept alive when teardown cannot drain open sessions or physical memory so
 * retained file descriptors never observe unmapped registers or freed state.
 */
struct ikvf_ghci_dev {
	struct device *dev;
	void __iomem *mmio;
	void *bus_data;
	const struct ikvf_ghci_bus *bus;
	struct ikvf_ghci_bridge *bridge;
	struct mutex state_lock;
	unsigned short vendor;
	unsigned short device;
	int irq;
	bool irq_requested;
	bool pci_irq_allocated;
	bool coherent;
	bool bus_master_found;
	bool attached;
	bool mmio_open;
	struct ikvf_ghci_bar bars[IKVF_GHCI_MAX_BARS];
	unsigned int bar_count;
};

/* Runs common probe steps from attach through ghci_device_start(); returns 0 or -errno. */
int ikvf_ghci_probe_common(struct ikvf_ghci_dev *gdev);

/* Runs common removal sequence; keeps device and modules when resources remain live. */
void ikvf_ghci_remove_common(struct ikvf_ghci_dev *gdev);

/* Runs common shutdown sequence before reboot or kexec. */
void ikvf_ghci_shutdown_common(struct ikvf_ghci_dev *gdev);

/* Shared Linux IRQ handler forwarding interrupts to the mirrored bridge. */
irqreturn_t ikvf_ghci_irq_handler(int irq, void *arg);

/* Registers and unregisters the OF platform driver (ghci/platform.c). */
int ikvf_ghci_platform_register(void);
void ikvf_ghci_platform_unregister(void);

/* Registers and unregisters the PCI driver (ghci/pci.c). */
int ikvf_ghci_pci_register(void);
void ikvf_ghci_pci_unregister(void);

#endif /* IKVF_GHCI_GLUE_H */
