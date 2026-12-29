/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Common Linux module entry point and device lifecycle glue for ikvf_ghci.ko.
 *
 * Coordinates non-devm attach, DMA mask configuration, serialized removal,
 * MMIO blocking, hardware reset retention, and thread draining across both
 * platform and PCI GPU bindings.
 */

#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/slab.h>

#include "../shim/ikvf-abi.h"
#include "bridge.h"
#include "glue.h"

/* Maximum 32-bit DMA address space supported by the mirrored GHCI allocator. */
#define IKVF_GHCI_HOST_LIMIT_CAP	0x100000000ULL

/* Maximum wait for active sessions to close during device removal, in seconds. */
#define IKVF_GHCI_REMOVE_WAIT_SECS	30U

static int glue_set_dma_mask(struct ikvf_ghci_dev *gdev, unsigned int pa_bits, unsigned long long host_limit);
static void glue_teardown_post_attach(struct ikvf_ghci_dev *gdev, bool free_record);
static int glue_bus_irq_take(void *bus_ctx, int *polled);
static int glue_bus_irq_release(void *bus_ctx);
static int glue_bus_master(void *bus_ctx, int on);
static int __init ikvf_ghci_init(void);
static void __exit ikvf_ghci_exit(void);

/*
 * Bridge-to-glue callback table passed to ikvf_ghci_create(); lives for the
 * lifetime of ikvf_ghci.ko.
 */
static const struct ikvf_ghci_bus_ops glue_bridge_bus_ops = {
	glue_bus_irq_take,
	glue_bus_irq_release,
	glue_bus_master
};

/*
 * Executes common attach, reset, MMIO unblock, DMA mask setup, and device
 * start after bus-specific probe has mapped MMIO without devm.
 *
 * Pre-attach failures (including -EBUSY on a second GPU) never touch MMIO
 * blocking or hardware reset so an active or kept device is undisturbed.
 */
int
ikvf_ghci_probe_common(
	struct ikvf_ghci_dev *gdev)
{
	struct ikvf_ghci_params params;
	unsigned long long host_limit;
	unsigned int pa_bits;
	unsigned int index;
	int error;

	/* Initializes the serialization lock for mark_lost and stop/shutdown. */
	mutex_init(&gdev->state_lock);

	/* Claims the sole active GPU slot before touching device reset or MMIO block. */
	error = ikvf_driver_attach(gdev->dev, THIS_MODULE, gdev->coherent);
	if (error != 0) {
		iounmap(gdev->mmio);
		gdev->bus->cleanup_bus(gdev);
		dev_set_drvdata(gdev->dev, NULL);
		kfree(gdev);
		return error;
	}
	gdev->attached = true;

	/* Pulses any board-level reset before unmasking MMIO reads. */
	if (gdev->bus->reset_pulse != NULL) {
		error = gdev->bus->reset_pulse(gdev);
		if (error != 0) {
			glue_teardown_post_attach(gdev, true);
			return error;
		}
	}

	/* Opens the MMIO gate only after attach and board reset have succeeded. */
	ikvf_mmio_block(false);
	gdev->mmio_open = true;

	/* Builds creation parameters for the mirrored GHCI bridge. */
	memset(&params, 0, sizeof(params));
	params.registers = (void __force *)gdev->mmio;
	params.register_bytes = IKVF_GHCI_REG_WINDOW_BYTES;
	params.vendor = gdev->vendor;
	params.device = gdev->device;
	params.bar_count = gdev->bar_count;
	for (index = 0U; index < gdev->bar_count && index < IKVF_GHCI_MAX_BARS; index++)
		params.bars[index] = gdev->bars[index];
	params.host_uncached = gdev->coherent ? 0 : 1;
	params.bus_master_found = gdev->bus_master_found ? 1 : 0;
	params.bus_ops = &glue_bridge_bus_ops;
	params.bus_ctx = gdev;

	/* Allocates the mirrored GHCI device wrapper. */
	error = ikvf_ghci_create(&params, &gdev->bridge);
	if (error != 0) {
		glue_teardown_post_attach(gdev, true);
		return -error;
	}

	/* Validates GHCI identity and reads DMA width inputs before starting. */
	pa_bits = 0U;
	host_limit = 0ULL;
	error = ikvf_ghci_read_dma_info(gdev->bridge, &pa_bits, &host_limit);
	if (error != 0) {
		glue_teardown_post_attach(gdev, true);
		return -error;
	}

	/* Configures identical streaming and coherent DMA masks covering the limit. */
	error = glue_set_dma_mask(gdev, pa_bits, host_limit);
	if (error != 0) {
		glue_teardown_post_attach(gdev, true);
		return error;
	}

	/* Starts the mirrored GHCI device, ring, threads, and /dev/gpuN node. */
	error = ikvf_ghci_start(gdev->bridge);
	if (error != 0) {
		glue_teardown_post_attach(gdev, true);
		return -error;
	}

	/* Succeeded: GHCI GPU is online and attached. */
	return 0;
}

/*
 * Executes the ordered device removal path without freeing live resources
 * if open sessions or DMA allocations linger after the stop timeout.
 */
void
ikvf_ghci_remove_common(
	struct ikvf_ghci_dev *gdev)
{
	unsigned int second;
	unsigned long live;
	int stop_error;

	/* Ignores a device whose probe failed before storing driver data. */
	if (gdev == NULL)
		return;

	/* Withdraws new opens/handles and publishes ENODEV to retained descriptors. */
	ikvf_driver_withdraw(gdev->dev);

	/* Serializes teardown while marking lost and stopping the device. */
	mutex_lock(&gdev->state_lock);

	/* Marks the device lost while MMIO is open and service is still running. */
	if (gdev->mmio_open)
		ikvf_ghci_mark_lost(gdev->bridge);

	/* Retries ghci_device_stop() uninterruptibly for up to 30 seconds on EBUSY. */
	stop_error = ikvf_ghci_stop(gdev->bridge);
	for (second = 0U;
	     stop_error == EBUSY && second < IKVF_GHCI_REMOVE_WAIT_SECS;
	     second++) {
		msleep(1000U);
		stop_error = ikvf_ghci_stop(gdev->bridge);
	}

	/* Quiesces hardware and stops service/poll threads if stop left them running. */
	if (stop_error != 0) {
		ikvf_ghci_quiet(gdev->bridge);
		ikvf_ghci_stop_threads(gdev->bridge);
	}

	gdev->mmio_open = false;

	mutex_unlock(&gdev->state_lock);

	/* Blocks MMIO, holds GPU in reset, and always releases the IRQ before return. */
	ikvf_mmio_block(true);
	if (gdev->bus->reset_hold != NULL)
		gdev->bus->reset_hold(gdev);
	gdev->bus->release_irq(gdev);
	ikvf_driver_wait_threads();

	/* Releases window, record, and registration only when stop succeeded and pmem is empty. */
	live = ikvf_pmem_live();
	if (stop_error == 0 && live == 0UL) {
		ikvf_ghci_destroy(gdev->bridge);
		gdev->bridge = NULL;
		iounmap(gdev->mmio);
		gdev->bus->cleanup_bus(gdev);
		dev_set_drvdata(gdev->dev, NULL);
		ikvf_driver_detach(gdev->dev);
		kfree(gdev);
		return;
	}

	/* Pins modules and leaves MMIO/device state intact for lingering holders. */
	ikvf_driver_keep(gdev->dev, "device removed while sessions or DMA memory remained live");
	ikvf_pmem_abandon();
	ikvf_node_revoke();
}

/*
 * Quiesces the GPU, stops backend threads, blocks MMIO, and holds hardware
 * reset during system shutdown or kexec while user tasks may still issue ioctls.
 */
void
ikvf_ghci_shutdown_common(
	struct ikvf_ghci_dev *gdev)
{
	/* Ignores devices without active driver data. */
	if (gdev == NULL)
		return;

	/* Serializes against removal while marking lost, quieting, and stopping threads. */
	mutex_lock(&gdev->state_lock);

	/* Marks the device lost before quieting while MMIO and service remain active. */
	if (gdev->mmio_open)
		ikvf_ghci_mark_lost(gdev->bridge);

	/* Quiesces hardware and stops service and poll threads. */
	ikvf_ghci_quiet(gdev->bridge);
	ikvf_ghci_stop_threads(gdev->bridge);

	/* Blocks further MMIO accesses, asserts reset, and releases the IRQ. */
	gdev->mmio_open = false;
	ikvf_mmio_block(true);
	if (gdev->bus->reset_hold != NULL)
		gdev->bus->reset_hold(gdev);
	gdev->bus->release_irq(gdev);

	mutex_unlock(&gdev->state_lock);
}

/*
 * Forwards hardware interrupts to the mirrored command-processor handler.
 */
irqreturn_t
ikvf_ghci_irq_handler(
	int irq,
	void *arg)
{
	struct ikvf_ghci_dev *gdev;
	int handled;

	(void)irq;

	/* Dispatches to the mirrored handler and translates its return value. */
	gdev = arg;
	handled = ikvf_ghci_interrupt(gdev->bridge);
	if (handled != 0)
		return IRQ_HANDLED;

	/* Reports that the interrupt source did not belong to this device. */
	return IRQ_NONE;
}

/* Configures streaming and coherent DMA masks to cover host_limit within pa_bits. */
static int
glue_set_dma_mask(
	struct ikvf_ghci_dev *gdev,
	unsigned int pa_bits,
	unsigned long long host_limit)
{
	unsigned long long effective_limit;
	unsigned int limit_bits;
	unsigned int bits;
	int error;

	/* Clamps unlimited or >4 GiB limits to the 32-bit range used by ghci_memory_limit(). */
	effective_limit = host_limit;
	if (effective_limit == 0ULL || effective_limit > IKVF_GHCI_HOST_LIMIT_CAP)
		effective_limit = IKVF_GHCI_HOST_LIMIT_CAP;

	/* Rounds up so RAM starting above lower powers of two remains reachable. */
	limit_bits = (unsigned int)fls64(effective_limit - 1ULL);
	bits = pa_bits;
	if (limit_bits < bits)
		bits = limit_bits;
	if (bits == 0U)
		return -EIO;

	/* Sets identical streaming and coherent DMA masks. */
	error = dma_set_mask_and_coherent(gdev->dev, DMA_BIT_MASK(bits));
	if (error != 0)
		return error;

	/* Succeeded: DMA masks cover the device's reachable host range. */
	return 0;
}

/* Tears down a device whose probe failed after ikvf_driver_attach() succeeded. */
static void
glue_teardown_post_attach(
	struct ikvf_ghci_dev *gdev,
	bool free_record)
{
	unsigned long live;

	/* Blocks MMIO, asserts reset, releases any taken IRQ, and drains threads. */
	gdev->mmio_open = false;
	ikvf_mmio_block(true);
	if (gdev->bus->reset_hold != NULL)
		gdev->bus->reset_hold(gdev);
	gdev->bus->release_irq(gdev);
	ikvf_driver_wait_threads();

	/* Frees resources and detaches only when no DMA allocations remain live. */
	live = ikvf_pmem_live();
	if (free_record && live == 0UL) {
		if (gdev->bridge != NULL) {
			ikvf_ghci_destroy(gdev->bridge);
			gdev->bridge = NULL;
		}
		iounmap(gdev->mmio);
		gdev->bus->cleanup_bus(gdev);
		dev_set_drvdata(gdev->dev, NULL);
		ikvf_driver_detach(gdev->dev);
		kfree(gdev);
		return;
	}

	/* Pins modules when physical memory could not be reclaimed on failure. */
	ikvf_driver_keep(gdev->dev, "probe failure left DMA memory live");
	ikvf_pmem_abandon();
	ikvf_node_revoke();
}

/* Bridge bus_ops callback acquiring the platform or PCI interrupt. */
static int
glue_bus_irq_take(
	void *bus_ctx,
	int *polled)
{
	struct ikvf_ghci_dev *gdev;
	int error;

	/* Delegates interrupt setup to the active bus binding. */
	gdev = bus_ctx;
	error = gdev->bus->take_irq(gdev, polled);
	if (error != 0)
		return error;

	/* Succeeded: interrupt or polled mode is active. */
	return 0;
}

/* Bridge bus_ops callback releasing the platform or PCI interrupt. */
static int
glue_bus_irq_release(
	void *bus_ctx)
{
	struct ikvf_ghci_dev *gdev;

	/* Releasing a previously freed IRQ is a safe no-op returning 0. */
	gdev = bus_ctx;
	gdev->bus->release_irq(gdev);

	/* Succeeded: no IRQ handler remains registered. */
	return 0;
}

/* Bridge bus_ops callback toggling bus mastering. */
static int
glue_bus_master(
	void *bus_ctx,
	int on)
{
	struct ikvf_ghci_dev *gdev;
	int error;

	/* Delegates bus mastering control to the active bus binding. */
	gdev = bus_ctx;
	error = gdev->bus->bus_master(gdev, on);
	if (error != 0)
		return error;

	/* Succeeded: bus mastering state updated. */
	return 0;
}

/* Initializes ikvf_ghci.ko and registers both platform and PCI GPU drivers. */
static int __init
ikvf_ghci_init(void)
{
	int error;

	/* Reports missing kernel configuration options recommended for vendor GPUs. */
#if !defined(CONFIG_PREEMPT_LAZY) || !defined(CONFIG_VMAP_STACK)
	pr_warn("ikvf_ghci: kernel built without CONFIG_PREEMPT_LAZY or CONFIG_VMAP_STACK\n");
#endif

	/* Registers the platform driver first. */
	error = ikvf_ghci_platform_register();
	if (error != 0) {
		ikvf_driver_wait_threads();
		return error;
	}

	/* Registers the PCI driver; rolls back platform registration on failure. */
	error = ikvf_ghci_pci_register();
	if (error != 0) {
		ikvf_ghci_platform_unregister();
		ikvf_driver_wait_threads();
		return error;
	}

	/* Reports successful load of the GHCI backend module. */
	pr_info("ikvf_ghci: loaded\n");

	/* Succeeded: both bus drivers are registered. */
	return 0;
}

/* Unregisters both bus drivers and waits for external kernel threads before unload. */
static void __exit
ikvf_ghci_exit(void)
{
	/* Unregisters bus drivers before draining external threads in module text. */
	ikvf_ghci_pci_unregister();
	ikvf_ghci_platform_unregister();
	ikvf_driver_wait_threads();

	/* Reports clean module removal. */
	pr_info("ikvf_ghci: unloaded\n");
}

module_init(ikvf_ghci_init);
module_exit(ikvf_ghci_exit);

MODULE_AUTHOR("Awe Morris");
MODULE_DESCRIPTION("GHCI GPU backend driver for IKVF");
MODULE_LICENSE("GPL and additional rights");
