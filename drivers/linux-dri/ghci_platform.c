// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_platform.c: the platform driver of a GPU the device tree names, as in
 * the Moonphaser SoC: a node compatible with lumiere,mp1-gpu, whose reg is
 * the register window, whose one interrupt is its line, and whose
 * lumiere,sysregs names the system controller and the GPU's bit in its reset
 * control register.
 *
 * The GPU is put through that reset before its registers are read: a reset
 * of the processors alone leaves the GPU running, and its own CTRL.RESET
 * then never ends.  The SoC has no bus mastering switch and no PCI IDs.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include "ghci_drv.h"

/* The system controller's reset control: a clear bit holds a block in reset. */
#define GHCI_SYSREGS_RESET_CTRL		0x14
#define GHCI_SYSREGS_RESET_BITS		32u

/* How long the GPU is held in reset, and given to leave it. */
#define GHCI_RESET_HOLD_US		2000u

static int ghci_platform_reset(struct ghci_device *gdev)
{
	struct device *dev = gdev->dev;
	struct regmap *sysregs;
	unsigned int bit;
	unsigned int value;
	int ret;

	sysregs = syscon_regmap_lookup_by_phandle_args(dev->of_node,
						       "lumiere,sysregs", 1,
						       &bit);
	if (IS_ERR(sysregs))
		return dev_err_probe(dev, PTR_ERR(sysregs),
				     "no system controller\n");
	if (bit >= GHCI_SYSREGS_RESET_BITS)
		return dev_err_probe(dev, -EINVAL, "no reset bit %u\n", bit);

	/*
	 * Only the GPU's bit changes.  Each read back makes sure the write
	 * arrived before the time is counted.
	 */
	ret = regmap_clear_bits(sysregs, GHCI_SYSREGS_RESET_CTRL, BIT(bit));
	if (ret)
		return ret;
	ret = regmap_read(sysregs, GHCI_SYSREGS_RESET_CTRL, &value);
	if (ret)
		return ret;
	fsleep(GHCI_RESET_HOLD_US);

	ret = regmap_set_bits(sysregs, GHCI_SYSREGS_RESET_CTRL, BIT(bit));
	if (ret)
		return ret;
	ret = regmap_read(sysregs, GHCI_SYSREGS_RESET_CTRL, &value);
	if (ret)
		return ret;
	fsleep(GHCI_RESET_HOLD_US);

	/* An access to a block still held in reset is a bus error. */
	if (!(value & BIT(bit)))
		return dev_err_probe(dev, -ENODEV, "the GPU stays in reset\n");

	return 0;
}

static void ghci_platform_identify(struct ghci_device *gdev, u32 *vendor,
				   u32 *device)
{
	*vendor = 0;
	*device = 0;
}

static const struct ghci_bus_ops ghci_platform_bus_ops = {
	.reset = ghci_platform_reset,
	.identify = ghci_platform_identify,
};

static int ghci_platform_probe(struct platform_device *pdev)
{
	struct resource *res;
	void __iomem *mmio;
	int irq;

	mmio = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(mmio))
		return PTR_ERR(mmio);
	if (resource_size(res) < GHCI_WINDOW_BYTES)
		return -ENODEV;

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	return ghci_device_probe(&pdev->dev, mmio, irq,
				 &ghci_platform_bus_ops);
}

static void ghci_platform_remove(struct platform_device *pdev)
{
	ghci_device_remove(&pdev->dev);
}

static void ghci_platform_shutdown(struct platform_device *pdev)
{
	ghci_device_shutdown(&pdev->dev);
}

static const struct of_device_id ghci_of_ids[] = {
	{ .compatible = "lumiere,mp1-gpu" },
	{ }
};
MODULE_DEVICE_TABLE(of, ghci_of_ids);

static struct platform_driver ghci_platform_driver = {
	.driver = {
		.name = DRM_GHCI_DRIVER_NAME,
		.of_match_table = ghci_of_ids,
		.pm = pm_sleep_ptr(&ghci_pm_ops),
	},
	.probe = ghci_platform_probe,
	.remove = ghci_platform_remove,
	.shutdown = ghci_platform_shutdown,
};

int ghci_platform_register(void)
{
	return platform_driver_register(&ghci_platform_driver);
}

void ghci_platform_unregister(void)
{
	platform_driver_unregister(&ghci_platform_driver);
}
