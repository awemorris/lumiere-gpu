/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Platform (device tree) bus binding for GHCI GPUs.
 *
 * Values referenced: drivers/linux-dri/ghci_platform.c (lumiere,mp1-gpu
 * compatible string, lumiere,sysregs phandle argument, RESET_CTRL offset 0x14,
 * and 2 ms reset pulse timing).
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-map-ops.h>
#include <linux/errno.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "bridge.h"
#include "glue.h"

/* System controller reset control register offset and bit width. */
#define GHCI_SYSREGS_RESET_CTRL		0x14U
#define GHCI_SYSREGS_RESET_BITS		32U

/* Reset hold and release settling delay in microseconds. */
#define GHCI_RESET_HOLD_US		2000U

/*
 * Platform-specific bus resources kept until probe failure or device removal.
 */
struct ikvf_ghci_platform {
	struct regmap *sysregs;
	unsigned int reset_bit;
	bool has_sysregs;
	resource_size_t region_start;
	resource_size_t region_size;
	bool region_claimed;
};

static int platform_reset_pulse(struct ikvf_ghci_dev *gdev);
static void platform_reset_hold(struct ikvf_ghci_dev *gdev);
static int platform_take_irq(struct ikvf_ghci_dev *gdev, int *polled);
static void platform_release_irq(struct ikvf_ghci_dev *gdev);
static int platform_bus_master(struct ikvf_ghci_dev *gdev, int on);
static void platform_cleanup_bus(struct ikvf_ghci_dev *gdev);
static int ikvf_ghci_platform_probe(struct platform_device *pdev);
static void ikvf_ghci_platform_remove(struct platform_device *pdev);
static void ikvf_ghci_platform_shutdown(struct platform_device *pdev);

/*
 * Platform bus operations table passed to common GHCI lifecycle glue.
 */
static const struct ikvf_ghci_bus ikvf_ghci_platform_bus = {
	platform_reset_pulse,
	platform_reset_hold,
	platform_take_irq,
	platform_release_irq,
	platform_bus_master,
	platform_cleanup_bus
};

/*
 * Device tree match table for the Moonphaser platform GPU.
 */
static const struct of_device_id ikvf_ghci_of_ids[] = {
	{ .compatible = "lumiere,mp1-gpu" },
	{ }
};
MODULE_DEVICE_TABLE(of, ikvf_ghci_of_ids);

/*
 * Platform driver registration record; suppresses sysfs bind/unbind attrs.
 */
static struct platform_driver ikvf_ghci_platform_driver = {
	.driver = {
		.name = IKVF_GHCI_DRIVER_NAME,
		.of_match_table = ikvf_ghci_of_ids,
		.suppress_bind_attrs = true,
	},
	.probe = ikvf_ghci_platform_probe,
	.remove = ikvf_ghci_platform_remove,
	.shutdown = ikvf_ghci_platform_shutdown,
};

/*
 * Registers the GHCI platform driver.
 */
int
ikvf_ghci_platform_register(void)
{
	int error;

	/* Registers the OF platform driver without asynchronous probing. */
	error = platform_driver_register(&ikvf_ghci_platform_driver);
	if (error != 0)
		return error;

	/* Succeeded: matching device tree nodes will probe synchronously. */
	return 0;
}

/*
 * Unregisters the GHCI platform driver.
 */
void
ikvf_ghci_platform_unregister(void)
{
	/* Removes the platform driver registration. */
	platform_driver_unregister(&ikvf_ghci_platform_driver);
}

/* Pulses the active-low GPU reset bit in RESET_CTRL when lumiere,sysregs is present. */
static int
platform_reset_pulse(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_platform *pdat;
	unsigned int mask;
	unsigned int value;
	int error;

	/* Relies on the GPU's internal reset alone when no sysregs property exists. */
	pdat = gdev->bus_data;
	if (!pdat->has_sysregs)
		return 0;

	/* Asserts active-low GPU reset without disturbing sibling bits and reads back. */
	mask = (unsigned int)BIT(pdat->reset_bit);
	error = regmap_update_bits(pdat->sysregs, GHCI_SYSREGS_RESET_CTRL, mask, 0U);
	if (error != 0)
		return error;
	error = regmap_read(pdat->sysregs, GHCI_SYSREGS_RESET_CTRL, &value);
	if (error != 0)
		return error;
	fsleep(GHCI_RESET_HOLD_US);

	/* Deasserts GPU reset, reads back, and waits 2 ms before register access. */
	error = regmap_update_bits(pdat->sysregs, GHCI_SYSREGS_RESET_CTRL, mask, mask);
	if (error != 0)
		return error;
	error = regmap_read(pdat->sysregs, GHCI_SYSREGS_RESET_CTRL, &value);
	if (error != 0)
		return error;
	fsleep(GHCI_RESET_HOLD_US);

	/* Refuses a device whose reset bit remains cleared. */
	if ((value & mask) == 0U)
		return -ENODEV;

	/* Succeeded: GPU is out of board reset. */
	return 0;
}

/* Holds the GPU reset bit cleared so the GPU cannot access memory after teardown. */
static void
platform_reset_hold(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_platform *pdat;
	unsigned int mask;
	unsigned int value;
	int error;

	/* Skips board reset when the node specified no sysregs controller. */
	pdat = gdev->bus_data;
	if (pdat == NULL || !pdat->has_sysregs)
		return;

	/* Clears the GPU bit while keeping other bits intact and reads back. */
	mask = (unsigned int)BIT(pdat->reset_bit);
	error = regmap_update_bits(pdat->sysregs, GHCI_SYSREGS_RESET_CTRL, mask, 0U);
	if (error == 0)
		(void)regmap_read(pdat->sysregs, GHCI_SYSREGS_RESET_CTRL, &value);
}

/* Requests the platform interrupt line; returns 0 or positive errno. */
static int
platform_take_irq(
	struct ikvf_ghci_dev *gdev,
	int *polled)
{
	int error;

	/* Platform GPUs require their dedicated interrupt line without sharing. */
	*polled = 0;
	error = request_irq(gdev->irq,
			    ikvf_ghci_irq_handler,
			    0UL,
			    IKVF_GHCI_DRIVER_NAME,
			    gdev);
	if (error != 0)
		return -error;

	/* Records active registration so teardown frees it cleanly. */
	gdev->irq_requested = true;

	/* Succeeded: interrupt line is claimed. */
	return 0;
}

/* Releases the platform interrupt line if currently registered. */
static void
platform_release_irq(
	struct ikvf_ghci_dev *gdev)
{
	/* Frees the IRQ safely; already-released calls are no-ops. */
	if (gdev->irq_requested) {
		free_irq(gdev->irq, gdev);
		gdev->irq_requested = false;
	}
}

/* Reports bus mastering status; mp1 has no switch so off returns ENOTSUP. */
static int
platform_bus_master(
	struct ikvf_ghci_dev *gdev,
	int on)
{
	(void)gdev;

	/* Only reset terminates DMA on mp1; disabling bus mastering is unsupported. */
	if (on == 0)
		return EOPNOTSUPP;

	/* Succeeded: platform DMA path is always enabled. */
	return 0;
}

/* Releases claimed memory region and platform private state. */
static void
platform_cleanup_bus(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_platform *pdat;

	/* Releases the non-devm MMIO region claim and private bus record. */
	pdat = gdev->bus_data;
	if (pdat != NULL) {
		if (pdat->region_claimed) {
			release_mem_region(pdat->region_start, pdat->region_size);
			pdat->region_claimed = false;
		}
		kfree(pdat);
		gdev->bus_data = NULL;
	}
}

/* Probes a platform GPU node without devm allocations or mappings. */
static int
ikvf_ghci_platform_probe(
	struct platform_device *pdev)
{
	struct ikvf_ghci_platform *pdat;
	struct ikvf_ghci_dev *gdev;
	struct resource *res;
	struct regmap *sysregs;
	void __iomem *mmio;
	unsigned int bit;
	bool has_sysregs;
	int irq;
	int error;

	/* Validates the register resource size before claiming or mapping it. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res == NULL || resource_size(res) < IKVF_GHCI_REG_WINDOW_BYTES)
		return -ENODEV;

	/* Resolves the required GPU interrupt before touching device state. */
	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	/* Looks up the optional sysregs reset controller property. */
	bit = 0U;
	has_sysregs = false;
	sysregs = syscon_regmap_lookup_by_phandle_args(pdev->dev.of_node,
						       "lumiere,sysregs",
						       1,
						       &bit);
	if (IS_ERR(sysregs)) {
		error = PTR_ERR(sysregs);
		if (error != -ENOENT)
			return error;
		sysregs = NULL;
	} else {
		if (bit >= GHCI_SYSREGS_RESET_BITS)
			return -EINVAL;
		has_sysregs = true;
	}

	/* Allocates non-devm platform state and common device record. */
	pdat = kzalloc(sizeof(*pdat), GFP_KERNEL);
	if (pdat == NULL)
		return -ENOMEM;

	gdev = kzalloc(sizeof(*gdev), GFP_KERNEL);
	if (gdev == NULL) {
		kfree(pdat);
		return -ENOMEM;
	}

	/* Claims and maps the first 4 KiB register page without devm. */
	if (request_mem_region(res->start, IKVF_GHCI_REG_WINDOW_BYTES, IKVF_GHCI_DRIVER_NAME) == NULL) {
		kfree(gdev);
		kfree(pdat);
		return -EBUSY;
	}
	pdat->region_start = res->start;
	pdat->region_size = IKVF_GHCI_REG_WINDOW_BYTES;
	pdat->region_claimed = true;
	pdat->sysregs = sysregs;
	pdat->reset_bit = bit;
	pdat->has_sysregs = has_sysregs;

	mmio = ioremap(res->start, IKVF_GHCI_REG_WINDOW_BYTES);
	if (mmio == NULL) {
		release_mem_region(pdat->region_start, pdat->region_size);
		kfree(gdev);
		kfree(pdat);
		return -ENOMEM;
	}

	/* Populates platform GPU identity, coherency, and BAR0 range. */
	gdev->dev = &pdev->dev;
	gdev->mmio = mmio;
	gdev->bus_data = pdat;
	gdev->bus = &ikvf_ghci_platform_bus;
	gdev->vendor = IKVF_GHCI_PLATFORM_VENDOR;
	gdev->device = IKVF_GHCI_PLATFORM_DEVICE;
	gdev->irq = irq;
	if (pdev->dev.of_node != NULL)
		gdev->coherent = of_dma_is_coherent(pdev->dev.of_node);
	else
		gdev->coherent = dev_is_dma_coherent(&pdev->dev);
	gdev->bus_master_found = false;
	gdev->bars[0].physical = (unsigned long long)res->start;
	gdev->bars[0].bytes = (unsigned long long)resource_size(res);
	gdev->bar_count = 1U;
	dev_set_drvdata(&pdev->dev, gdev);

	/* Transfers lifecycle management to common GHCI probe logic. */
	error = ikvf_ghci_probe_common(gdev);
	if (error != 0)
		return error;

	/* Succeeded: platform GHCI GPU is attached and running. */
	return 0;
}

/* Removes a platform GPU device using the common non-devm teardown sequence. */
static void
ikvf_ghci_platform_remove(
	struct platform_device *pdev)
{
	struct ikvf_ghci_dev *gdev;

	/* Runs ordered withdrawal, stop, MMIO block, reset hold, and cleanup. */
	gdev = dev_get_drvdata(&pdev->dev);
	ikvf_ghci_remove_common(gdev);
}

/* Quiets and resets a platform GPU device during system shutdown or kexec. */
static void
ikvf_ghci_platform_shutdown(
	struct platform_device *pdev)
{
	struct ikvf_ghci_dev *gdev;

	/* Runs ordered quiet, thread stop, MMIO block, and reset hold. */
	gdev = dev_get_drvdata(&pdev->dev);
	ikvf_ghci_shutdown_common(gdev);
}
