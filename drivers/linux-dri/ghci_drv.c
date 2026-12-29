// SPDX-License-Identifier: Zlib
/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 */

/*
 * ghci_drv.c: the module and the DRM device (ghci.md 15.2), whatever bus
 * the GPU sits on.  ghci_pci.c and ghci_platform.c bind it: each maps the
 * register window, finds the interrupt and calls ghci_device_probe().  The
 * driver identifies GHCI by GHCI_MAGIC and GHCI_VERSION.
 */

#include <linux/module.h>
#include <linux/version.h>

#include <drm/drm_atomic_helper.h>
#if __has_include(<drm/clients/drm_client_setup.h>)
#include <drm/clients/drm_client_setup.h>
#define GHCI_HAVE_CLIENT_SETUP
#elif __has_include(<drm/drm_client_setup.h>)
#include <drm/drm_client_setup.h>
#define GHCI_HAVE_CLIENT_SETUP
#endif
#include <drm/drm_drv.h>
#include <drm/drm_fbdev_ttm.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_prime.h>
#include <drm/drm_print.h>
#include <drm/drm_probe_helper.h>

#include "ghci_drv.h"

bool ghci_poll;
module_param_named(poll, ghci_poll, bool, 0444);
MODULE_PARM_DESC(poll, "Poll the GPU even when it has an interrupt");

static unsigned int ghci_ring_kib = GHCI_RING_BYTES >> 10;
module_param_named(ring_kib, ghci_ring_kib, uint, 0444);
MODULE_PARM_DESC(ring_kib, "Command ring size in KiB (a power of two, 4..16384)");

bool ghci_allow_unsafe_flat;
module_param_named(allow_unsafe_flat, ghci_allow_unsafe_flat, bool, 0444);
MODULE_PARM_DESC(allow_unsafe_flat,
		 "Allow unprivileged SUBMIT without GPU MMU or PROT (unsafe, default false)");

static void ghci_debugfs_init(struct drm_minor *minor)
{
	struct ghci_device *gdev = to_ghci(minor->dev);

	/* The capability block, for tools and for Mesa's drm-shim
	 * (GHCI_SHIM_CAPS). */
	debugfs_create_blob("ghci_caps", 0444, minor->debugfs_root,
			    &gdev->caps_blob);
	ghci_kms_debugfs_init(minor);
}

DEFINE_DRM_GEM_FOPS(ghci_fops);

static const struct drm_driver ghci_drm_driver = {
	.driver_features = DRIVER_GEM | DRIVER_RENDER | DRIVER_SYNCOBJ |
			   DRIVER_SYNCOBJ_TIMELINE | DRIVER_MODESET |
			   DRIVER_ATOMIC,
	.open = ghci_file_open,
	.postclose = ghci_file_close,
	.ioctls = ghci_ioctls,
	.num_ioctls = ARRAY_SIZE(ghci_ioctls),
	.fops = &ghci_fops,
	.gem_create_object = ghci_gem_create_object,
	.dumb_create = ghci_dumb_create,
	.gem_prime_import_sg_table = drm_gem_shmem_prime_import_sg_table,
	DRM_FBDEV_TTM_DRIVER_OPS,
	.debugfs_init = ghci_debugfs_init,
	.name = DRM_GHCI_DRIVER_NAME,
	.desc = GHCI_DRIVER_DESC,
#if LINUX_VERSION_CODE < KERNEL_VERSION(6, 14, 0)
	.date = GHCI_DRIVER_DATE,
#endif
	.major = GHCI_DRIVER_MAJOR,
	.minor = GHCI_DRIVER_MINOR,
};

/*
 * The bus gives the line, or the reason it has none; a GPU without an
 * interrupt (the KC705's PCIe IP) is polled.
 */
static void ghci_setup_irq(struct ghci_device *gdev, int irq)
{
	int ret;

	gdev->polled = true;
	if (ghci_poll)
		return;

	if (irq < 0) {
		drm_info(&gdev->drm, "no interrupt (%d); polling\n", irq);
		return;
	}

	gdev->irq = irq;

	ret = devm_request_irq(gdev->dev, gdev->irq, ghci_irq_handler,
			       IRQF_SHARED, DRM_GHCI_DRIVER_NAME, gdev);
	if (ret) {
		drm_warn(&gdev->drm, "interrupt %d not taken (%d); polling\n",
			 gdev->irq, ret);
		return;
	}

	gdev->polled = false;
}

int ghci_device_probe(struct device *dev, void __iomem *mmio, int irq,
		      const struct ghci_bus_ops *bus)
{
	struct ghci_device *gdev;
	int ret;

	gdev = devm_drm_dev_alloc(dev, &ghci_drm_driver,
				  struct ghci_device, drm);
	if (IS_ERR(gdev))
		return PTR_ERR(gdev);

	gdev->dev = dev;
	gdev->bus = bus;
	gdev->mmio = mmio;
	dev_set_drvdata(dev, gdev);

	gdev->ring_bytes = ghci_ring_kib << 10;
	if (gdev->ring_bytes < GHCI_RING_BYTES_MIN ||
	    gdev->ring_bytes > GHCI_RING_BYTES_MAX ||
	    !is_power_of_2(gdev->ring_bytes)) {
		drm_err(&gdev->drm, "ring_kib=%u is not a power of two in 4..16384\n",
			ghci_ring_kib);
		return -EINVAL;
	}

	if (bus->reset) {
		ret = bus->reset(gdev);
		if (ret)
			return ret;
	}

	ghci_setup_irq(gdev, irq);

	ret = ghci_hw_init(gdev);
	if (ret)
		return ret;

	ret = ghci_vm_init_dev(gdev);
	if (ret)
		goto err_hw;

	ret = ghci_sched_init(gdev);
	if (ret)
		goto err_hw;

	ret = ghci_disp_init(gdev);
	if (ret)
		goto err_sched;

	if (gdev->has_display) {
		if ((gdev->boot_caps & GHCI_BOOT_CAP_BOOT_DISP) &&
		    (ghci_read(gdev, GHCI_REG_BOOT_DISP_STATUS) &
		     GHCI_BOOT_DISP_STATUS_ACTIVE) &&
		    gdev->bus->remove_conflicting_fb) {
			ret = gdev->bus->remove_conflicting_fb(gdev);
			if (ret)
				drm_warn(&gdev->drm,
					 "failed to remove conflicting framebuffer (%d)\n",
					 ret);
		}

		ret = ghci_kms_init(gdev);
		if (ret) {
			drm_warn(&gdev->drm,
				 "KMS init failed (%d); continuing render-only\n",
				 ret);
			drm_kms_helper_poll_fini(&gdev->drm);
			ghci_disp_fini(gdev);
		} else {
			gdev->kms_ready = true;
		}
	}

	if (!gdev->has_display || !gdev->kms_ready)
		gdev->drm.driver_features &= ~(DRIVER_MODESET | DRIVER_ATOMIC);

	ret = drm_dev_register(&gdev->drm, 0);
	if (ret)
		goto err_disp;

	if (gdev->has_display && gdev->kms_ready) {
#ifdef GHCI_HAVE_CLIENT_SETUP
		drm_client_setup(&gdev->drm, NULL);
#else
		drm_fbdev_ttm_setup(&gdev->drm, 32);
#endif
	}

	ret = ghci_pm_init(gdev);
	if (ret)
		drm_warn(&gdev->drm, "PM notifier init failed (%d)\n", ret);

	return 0;

err_disp:
	drm_kms_helper_poll_fini(&gdev->drm);
	gdev->kms_ready = false;
	ghci_disp_fini(gdev);
err_sched:
	ghci_sched_fini(gdev);
err_hw:
	ghci_hw_fini(gdev);
	return ret;
}

void ghci_device_remove(struct device *dev)
{
	struct ghci_device *gdev = dev_get_drvdata(dev);

	ghci_pm_fini(gdev);
	drm_kms_helper_poll_fini(&gdev->drm);
	drm_dev_unplug(&gdev->drm);
	if (gdev->kms_ready) {
		drm_atomic_helper_shutdown(&gdev->drm);
		gdev->kms_ready = false;
	}
	ghci_disp_fini(gdev);
	ghci_sched_fini(gdev);
	ghci_hw_fini(gdev);
}

void ghci_device_shutdown(struct device *dev)
{
	struct ghci_device *gdev = dev_get_drvdata(dev);

	if (!gdev)
		return;

	ghci_pm_fini(gdev);
	drm_kms_helper_poll_fini(&gdev->drm);
	if (gdev->kms_ready) {
		drm_atomic_helper_shutdown(&gdev->drm);
		gdev->kms_ready = false;
	}
	ghci_disp_fini(gdev);
	ghci_sched_fini(gdev);
	ghci_hw_fini(gdev);
}

static int __init ghci_init(void)
{
	int ret;

	ret = ghci_pci_register();
	if (ret)
		return ret;

	ret = ghci_platform_register();
	if (ret)
		ghci_pci_unregister();

	return ret;
}
module_init(ghci_init);

static void __exit ghci_exit(void)
{
	ghci_platform_unregister();
	ghci_pci_unregister();
}
module_exit(ghci_exit);

/*
 * The source is under the Zlib license (see each file's SPDX line), which
 * is compatible with the GPL: the module as a whole is distributed under
 * the GPL v2 with that additional permission.
 */
MODULE_AUTHOR("Awe Morris");
MODULE_DESCRIPTION("DRM driver for GHCI 1.0/1.1 GPUs");
MODULE_LICENSE("GPL and additional rights");
