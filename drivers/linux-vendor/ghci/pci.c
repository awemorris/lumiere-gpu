/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * PCIe bus binding for GHCI GPUs.
 *
 * Values referenced: drivers/linux-dri/ghci_pci.c (PCI ID 10ee:7024, BAR0
 * register window mapping, MSI-X/MSI/INTx fallback, and pci_set_master /
 * pci_clear_master).
 */

#include <linux/device.h>
#include <linux/dma-map-ops.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/slab.h>

#include "bridge.h"
#include "glue.h"

/* PCI vendor and device IDs accepted without class matching. */
#define IKVF_PCI_VENDOR_XILINX		0x10eeU
#define IKVF_PCI_DEVICE_KC705		0x7024U
#define IKVF_PCI_VENDOR_AMATERRACE	0x5441U
#define IKVF_PCI_DEVICE_AMATERRACE	0x4748U

/* PCI BAR indices for registers and optional local memory window. */
#define IKVF_PCI_BAR_REGISTERS		0
#define IKVF_PCI_BAR_WINDOW		2

/*
 * PCI-specific bus resources kept until probe failure or device removal.
 */
struct ikvf_ghci_pci {
	struct pci_dev *pdev;
	bool bar0_claimed;
	bool bar2_claimed;
	bool enabled;
};

static void pci_reset_hold(struct ikvf_ghci_dev *gdev);
static int pci_take_irq(struct ikvf_ghci_dev *gdev, int *polled);
static void pci_release_irq(struct ikvf_ghci_dev *gdev);
static int pci_bus_master(struct ikvf_ghci_dev *gdev, int on);
static void pci_cleanup_bus(struct ikvf_ghci_dev *gdev);
static int ikvf_ghci_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id);
static void ikvf_ghci_pci_remove(struct pci_dev *pdev);
static void ikvf_ghci_pci_shutdown(struct pci_dev *pdev);

/*
 * PCI bus operations table passed to common GHCI lifecycle glue.
 */
static const struct ikvf_ghci_bus ikvf_ghci_pci_bus = {
	NULL,
	pci_reset_hold,
	pci_take_irq,
	pci_release_irq,
	pci_bus_master,
	pci_cleanup_bus
};

/*
 * Explicit PCI device ID table without class wildcards so unrelated GPUs are
 * never claimed.
 */
static const struct pci_device_id ikvf_ghci_pci_ids[] = {
	{ PCI_DEVICE(IKVF_PCI_VENDOR_XILINX, IKVF_PCI_DEVICE_KC705) },
	{ PCI_DEVICE(IKVF_PCI_VENDOR_AMATERRACE, IKVF_PCI_DEVICE_AMATERRACE) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, ikvf_ghci_pci_ids);

/*
 * PCI driver registration record; suppresses sysfs bind/unbind attrs.
 */
static struct pci_driver ikvf_ghci_pci_driver = {
	.name = IKVF_GHCI_DRIVER_NAME,
	.id_table = ikvf_ghci_pci_ids,
	.probe = ikvf_ghci_pci_probe,
	.remove = ikvf_ghci_pci_remove,
	.shutdown = ikvf_ghci_pci_shutdown,
	.driver = {
		.suppress_bind_attrs = true,
	},
};

/*
 * Registers the GHCI PCI driver.
 */
int
ikvf_ghci_pci_register(void)
{
	int error;

	/* Registers the PCI driver without asynchronous probing. */
	error = pci_register_driver(&ikvf_ghci_pci_driver);
	if (error != 0)
		return error;

	/* Succeeded: matching PCI functions will probe synchronously. */
	return 0;
}

/*
 * Unregisters the GHCI PCI driver.
 */
void
ikvf_ghci_pci_unregister(void)
{
	/* Removes the PCI driver registration. */
	pci_unregister_driver(&ikvf_ghci_pci_driver);
}

/* Disables PCI bus mastering and INTx assertion during teardown or failure. */
static void
pci_reset_hold(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_pci *pdat;

	/* Clears bus master and disables legacy INTx signaling. */
	pdat = gdev->bus_data;
	if (pdat == NULL || pdat->pdev == NULL)
		return;

	pci_clear_master(pdat->pdev);
	pci_intx(pdat->pdev, 0);
}

/* Allocates MSI-X, MSI, or INTx IRQ, or falls back to polled operation. */
static int
pci_take_irq(
	struct ikvf_ghci_dev *gdev,
	int *polled)
{
	struct ikvf_ghci_pci *pdat;
	struct pci_dev *pdev;
	unsigned long irq_flags;
	int vectors;
	int irq;
	int error;

	/* Attempts MSI-X, then MSI, then legacy INTx; absence selects polling. */
	pdat = gdev->bus_data;
	pdev = pdat->pdev;
	*polled = 0;

	vectors = pci_alloc_irq_vectors(pdev,
					1,
					1,
					PCI_IRQ_MSIX | PCI_IRQ_MSI | PCI_IRQ_INTX);
	if (vectors < 0) {
		*polled = 1;
		return 0;
	}
	gdev->pci_irq_allocated = true;

	irq = pci_irq_vector(pdev, 0);
	irq_flags = 0UL;
	if (!pdev->msi_enabled && !pdev->msix_enabled)
		irq_flags = IRQF_SHARED;

	/* Installs the shared or dedicated handler depending on vector type. */
	error = request_irq(irq,
			    ikvf_ghci_irq_handler,
			    irq_flags,
			    IKVF_GHCI_DRIVER_NAME,
			    gdev);
	if (error != 0) {
		pci_free_irq_vectors(pdev);
		gdev->pci_irq_allocated = false;
		return -error;
	}

	gdev->irq = irq;
	gdev->irq_requested = true;

	/* Succeeded: PCI interrupt line or message vector is active. */
	return 0;
}

/* Releases the PCI IRQ handler and any allocated MSI/MSI-X/INTx vectors. */
static void
pci_release_irq(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_pci *pdat;

	/* Frees both the handler and the PCI IRQ vectors safely if still held. */
	pdat = gdev->bus_data;
	if (gdev->irq_requested) {
		free_irq(gdev->irq, gdev);
		gdev->irq_requested = false;
	}
	if (gdev->pci_irq_allocated && pdat != NULL && pdat->pdev != NULL) {
		pci_free_irq_vectors(pdat->pdev);
		gdev->pci_irq_allocated = false;
	}
}

/* Enables or clears PCI bus mastering via the device command register. */
static int
pci_bus_master(
	struct ikvf_ghci_dev *gdev,
	int on)
{
	struct ikvf_ghci_pci *pdat;

	/* Updates the PCI command register bus master enable bit. */
	pdat = gdev->bus_data;
	if (on != 0)
		pci_set_master(pdat->pdev);
	else
		pci_clear_master(pdat->pdev);

	/* Succeeded: PCI bus mastering state updated. */
	return 0;
}

/* Releases claimed PCI BAR regions, disables memory space, and frees bus state. */
static void
pci_cleanup_bus(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_pci *pdat;

	/* Undoes BAR claims and pci_enable_device_mem() in reverse order. */
	pdat = gdev->bus_data;
	if (pdat != NULL) {
		if (pdat->bar2_claimed) {
			pci_release_region(pdat->pdev, IKVF_PCI_BAR_WINDOW);
			pdat->bar2_claimed = false;
		}
		if (pdat->bar0_claimed) {
			pci_release_region(pdat->pdev, IKVF_PCI_BAR_REGISTERS);
			pdat->bar0_claimed = false;
		}
		if (pdat->enabled) {
			pci_disable_device(pdat->pdev);
			pdat->enabled = false;
		}
		kfree(pdat);
		gdev->bus_data = NULL;
	}
}

/* Probes a matching PCI GPU function without devm allocations or mappings. */
static int
ikvf_ghci_pci_probe(
	struct pci_dev *pdev,
	const struct pci_device_id *id)
{
	struct ikvf_ghci_pci *pdat;
	struct ikvf_ghci_dev *gdev;
	void __iomem *mmio;
	u16 command;
	int error;

	(void)id;

	/* Enables memory decoding while leaving bus mastering untouched for now. */
	error = pci_enable_device_mem(pdev);
	if (error != 0)
		return error;

	/* Verifies that BAR0 is a memory BAR covering at least 4 KiB. */
	if ((pci_resource_flags(pdev, IKVF_PCI_BAR_REGISTERS) & IORESOURCE_MEM) == 0 ||
	    pci_resource_len(pdev, IKVF_PCI_BAR_REGISTERS) < IKVF_GHCI_REG_WINDOW_BYTES) {
		pci_disable_device(pdev);
		return -ENODEV;
	}

	/* Samples whether firmware already enabled bus mastering for a boot display. */
	command = 0U;
	(void)pci_read_config_word(pdev, PCI_COMMAND, &command);

	/* Allocates non-devm PCI state and common device record. */
	pdat = kzalloc(sizeof(*pdat), GFP_KERNEL);
	if (pdat == NULL) {
		pci_disable_device(pdev);
		return -ENOMEM;
	}
	pdat->pdev = pdev;
	pdat->enabled = true;

	gdev = kzalloc(sizeof(*gdev), GFP_KERNEL);
	if (gdev == NULL) {
		kfree(pdat);
		pci_disable_device(pdev);
		return -ENOMEM;
	}

	/* Claims BAR0 and maps only its first 4 KiB register page without devm. */
	error = pci_request_region(pdev, IKVF_PCI_BAR_REGISTERS, IKVF_GHCI_DRIVER_NAME);
	if (error != 0) {
		kfree(gdev);
		kfree(pdat);
		pci_disable_device(pdev);
		return error;
	}
	pdat->bar0_claimed = true;

	mmio = ioremap(pci_resource_start(pdev, IKVF_PCI_BAR_REGISTERS),
		       IKVF_GHCI_REG_WINDOW_BYTES);
	if (mmio == NULL) {
		pci_release_region(pdev, IKVF_PCI_BAR_REGISTERS);
		kfree(gdev);
		kfree(pdat);
		pci_disable_device(pdev);
		return -ENOMEM;
	}

	/* Populates BAR0 range and claims optional BAR2 range when placed. */
	gdev->bars[0].physical = (unsigned long long)pci_resource_start(pdev, IKVF_PCI_BAR_REGISTERS);
	gdev->bars[0].bytes = (unsigned long long)pci_resource_len(pdev, IKVF_PCI_BAR_REGISTERS);
	gdev->bar_count = 1U;

	if ((pci_resource_flags(pdev, IKVF_PCI_BAR_WINDOW) & IORESOURCE_MEM) != 0 &&
	    pci_resource_len(pdev, IKVF_PCI_BAR_WINDOW) > 0 &&
	    pci_resource_start(pdev, IKVF_PCI_BAR_WINDOW) != 0) {
		if (pci_request_region(pdev, IKVF_PCI_BAR_WINDOW, IKVF_GHCI_DRIVER_NAME) == 0) {
			pdat->bar2_claimed = true;
			gdev->bars[1].physical = (unsigned long long)pci_resource_start(pdev, IKVF_PCI_BAR_WINDOW);
			gdev->bars[1].bytes = (unsigned long long)pci_resource_len(pdev, IKVF_PCI_BAR_WINDOW);
			gdev->bar_count = 2U;
		}
	}

	/* Populates PCI identity, coherency, and initial bus-master state. */
	gdev->dev = &pdev->dev;
	gdev->mmio = mmio;
	gdev->bus_data = pdat;
	gdev->bus = &ikvf_ghci_pci_bus;
	gdev->vendor = pdev->vendor;
	gdev->device = pdev->device;
	gdev->coherent = dev_is_dma_coherent(&pdev->dev);
	gdev->bus_master_found = (command & PCI_COMMAND_MASTER) != 0U;
	dev_set_drvdata(&pdev->dev, gdev);

	/* Transfers lifecycle management to common GHCI probe logic. */
	error = ikvf_ghci_probe_common(gdev);
	if (error != 0)
		return error;

	/* Succeeded: PCI GHCI GPU is attached and running. */
	return 0;
}

/* Removes a PCI GPU function using the common non-devm teardown sequence. */
static void
ikvf_ghci_pci_remove(
	struct pci_dev *pdev)
{
	struct ikvf_ghci_dev *gdev;

	/* Runs ordered withdrawal, stop, MMIO block, reset hold, and cleanup. */
	gdev = dev_get_drvdata(&pdev->dev);
	ikvf_ghci_remove_common(gdev);
}

/* Quiets and disables PCI bus mastering/INTx during system shutdown or kexec. */
static void
ikvf_ghci_pci_shutdown(
	struct pci_dev *pdev)
{
	struct ikvf_ghci_dev *gdev;

	/* Runs ordered quiet, thread stop, MMIO block, and reset hold. */
	gdev = dev_get_drvdata(&pdev->dev);
	ikvf_ghci_shutdown_common(gdev);
}
