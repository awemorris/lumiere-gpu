// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_pci.c: the PCI driver (ghci.md 15.2).  BAR0 is the 128 KiB register
 * window.  The driver binds only to the IDs in its table (a GHCI function
 * of other IDs can be bound through the PCI driver's new_id file), so that
 * it never touches another vendor's 3D controller.
 */

#include <linux/aperture.h>
#include <linux/module.h>
#include <linux/pci.h>

#include "ghci_drv.h"

static void ghci_pci_set_master(struct ghci_device *gdev, bool on)
{
	struct pci_dev *pdev = to_pci_dev(gdev->dev);

	if (on)
		pci_set_master(pdev);
	else
		pci_clear_master(pdev);
}

static void ghci_pci_identify(struct ghci_device *gdev, u32 *vendor,
			      u32 *device)
{
	struct pci_dev *pdev = to_pci_dev(gdev->dev);

	*vendor = pdev->vendor;
	*device = pdev->device;
}

static int ghci_pci_remove_conflicting_fb(struct ghci_device *gdev)
{
	return aperture_remove_conflicting_pci_devices(to_pci_dev(gdev->dev),
						       DRM_GHCI_DRIVER_NAME);
}

static const struct ghci_bus_ops ghci_pci_bus_ops = {
	.set_master = ghci_pci_set_master,
	.identify = ghci_pci_identify,
	.remove_conflicting_fb = ghci_pci_remove_conflicting_fb,
};

static int ghci_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	int irq = 0;
	int ret;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;

	if (!(pci_resource_flags(pdev, 0) & IORESOURCE_MEM) ||
	    pci_resource_len(pdev, 0) < GHCI_WINDOW_BYTES)
		return -ENODEV;

	ret = pcim_iomap_regions(pdev, BIT(0), DRM_GHCI_DRIVER_NAME);
	if (ret)
		return ret;

	/* MSI or MSI-X, or INTx (ghci.md 15.2). */
	if (!ghci_poll) {
		irq = pci_alloc_irq_vectors(pdev, 1, 1,
					    PCI_IRQ_MSI | PCI_IRQ_MSIX |
					    PCI_IRQ_INTX);
		if (irq >= 0)
			irq = pci_irq_vector(pdev, 0);
	}

	return ghci_device_probe(&pdev->dev, pcim_iomap_table(pdev)[0], irq,
				 &ghci_pci_bus_ops);
}

static void ghci_pci_remove(struct pci_dev *pdev)
{
	ghci_device_remove(&pdev->dev);
}

static void ghci_pci_shutdown(struct pci_dev *pdev)
{
	ghci_device_shutdown(&pdev->dev);
}

/* ATG1 reference board. */
static const struct pci_device_id ghci_pci_ids[] = {
	{ PCI_DEVICE(0x10ee, 0x7024) },
	{ }
};
MODULE_DEVICE_TABLE(pci, ghci_pci_ids);

static struct pci_driver ghci_pci_driver = {
	.name = DRM_GHCI_DRIVER_NAME,
	.id_table = ghci_pci_ids,
	.probe = ghci_pci_probe,
	.remove = ghci_pci_remove,
	.shutdown = ghci_pci_shutdown,
	.driver = {
		.pm = pm_sleep_ptr(&ghci_pm_ops),
	},
};

int ghci_pci_register(void)
{
	return pci_register_driver(&ghci_pci_driver);
}

void ghci_pci_unregister(void)
{
	pci_unregister_driver(&ghci_pci_driver);
}
