/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Mirrored-world bridge for ikvf_ghci.ko.
 *
 * Compiled with the mirrored zedBSD include paths so Linux bus glue can
 * inspect GHCI boot capabilities and drive struct ghci_device through plain
 * C interfaces without exposing zedBSD headers to Linux translation units.
 */

#include <stddef.h>
#include <stdint.h>

#include <drivers/gpu/gpu.h>
#include <drivers/kapi/kmem.h>
#include <uapi/errno.h>

#include "drivers/gpu/ghci/ghci.h"
#include "drivers/gpu/ghci/ghci-regs.h"
#include "bridge.h"

/*
 * Mirrored GHCI device record paired with its Linux bus context and callbacks.
 *
 * Allocated by ikvf_ghci_create() and freed by ikvf_ghci_destroy() once
 * teardown finishes without leaving active device sessions or threads.
 */
struct ikvf_ghci_bridge {
	struct ghci_device device;
	const struct ikvf_ghci_bus_ops *bus_ops;
	void *bus_ctx;
	int start_called;
	int started;
	int stopped;
	int quieted;
	int threads_stopped;
};

static int bridge_interrupt_take(struct ghci_device *device);
static int bridge_interrupt_release(struct ghci_device *device);
static int bridge_bus_master(struct ghci_device *device, int on);

/*
 * Bus callback table wired into struct ghci_device; lives for the lifetime
 * of the ikvf_ghci module.
 */
static const struct ghci_bus_ops bridge_bus_ops = {
	bridge_interrupt_take,
	bridge_interrupt_release,
	bridge_bus_master
};

/*
 * Allocates and initializes a mirrored GHCI bridge record from params.
 *
 * Returns 0 with the new record in *result, or positive EINVAL/ENOMEM.
 */
int
ikvf_ghci_create(
	const struct ikvf_ghci_params *params,
	struct ikvf_ghci_bridge **result)
{
	struct ikvf_ghci_bridge *bridge;
	struct ghci_device *device;
	unsigned int index;

	/* Rejects missing pointers, unmapped registers, or incomplete callback tables. */
	if (params == NULL || result == NULL)
		return EINVAL;
	*result = NULL;
	if (params->registers == NULL || params->register_bytes == 0U)
		return EINVAL;
	if (params->bus_ops == NULL ||
	    params->bus_ops->interrupt_take == NULL ||
	    params->bus_ops->interrupt_release == NULL ||
	    params->bus_ops->bus_master == NULL)
		return EINVAL;
	if (params->bar_count > IKVF_GHCI_MAX_BARS)
		return EINVAL;

	/* Allocates zero-initialized storage for the mirrored device structure. */
	bridge = kern_calloc(1U, sizeof(*bridge));
	if (bridge == NULL)
		return ENOMEM;

	/* Stores bus callbacks and initializes the embedded ghci_device fields. */
	bridge->bus_ops = params->bus_ops;
	bridge->bus_ctx = params->bus_ctx;
	device = &bridge->device;
	device->bus = bridge;
	device->bus_ops = &bridge_bus_ops;
	device->registers = (volatile uint8_t *)params->registers;
	device->register_bytes = params->register_bytes;
	device->pci_vendor = params->vendor;
	device->pci_device = params->device;
	device->host_uncached = params->host_uncached != 0 ? 1 : 0;
	device->bus_master_found = params->bus_master_found != 0 ? 1 : 0;
	device->bar_count = params->bar_count;

	/* Copies decoded BAR physical ranges for display console handover checks. */
	for (index = 0U; index < params->bar_count; index++) {
		device->bars[index].physical = params->bars[index].physical;
		device->bars[index].bytes = params->bars[index].bytes;
	}

	/* Succeeded: bridge owns the unstarted GHCI device record. */
	*result = bridge;
	return 0;
}

/*
 * Verifies GHCI 1.x identity and reads PA_BITS and MEM_HOST_LIMIT from the
 * register window after hardware reset and MMIO unblock.
 *
 * Returns 0 on success, ENODEV if the window is not a GHCI 1.x command
 * processor device or reads all-ones, or ENOMEM.
 */
int
ikvf_ghci_read_dma_info(
	struct ikvf_ghci_bridge *bridge,
	unsigned int *pa_bits,
	unsigned long long *host_limit)
{
	struct ghci_caps caps;
	uint32_t header[2];
	uint32_t *window;
	uint32_t offset;
	int has_cp;
	int error;

	/* Rejects missing bridge or output pointers. */
	if (bridge == NULL || pa_bits == NULL || host_limit == NULL)
		return EINVAL;

	/* Checks GHCI magic and major version first; all-ones returns ENODEV. */
	header[0] = ghci_read(&bridge->device, GHCI_REG_MAGIC);
	header[1] = ghci_read(&bridge->device, GHCI_REG_VERSION);
	if (header[0] == 0xffffffffU)
		return ENODEV;
	error = ghci_caps_identify(header);
	if (error != 0)
		return ENODEV;

	/* Allocates a temporary copy of the 512-byte control-path window. */
	window = kern_calloc(GHCI_WINDOW_WORDS, sizeof(*window));
	if (window == NULL)
		return ENOMEM;

	/* Copies the control-path register window for capability decoding. */
	for (offset = 0U; offset < GHCI_WINDOW_BYTES; offset += 4U)
		window[offset / 4U] = ghci_read(&bridge->device, offset);

	/* Decodes BOOT_CAPS and the MEM window through the mirrored decoder. */
	error = ghci_caps_boot(window, &caps);
	kern_free(window);
	if (error != 0)
		return error;

	/* Refuses display-only windows without a command processor. */
	has_cp = ghci_caps_has(&caps, GHCI_HAS_CP);
	if (has_cp == 0)
		return ENODEV;

	/* Publishes PA_BITS and MEM_HOST_LIMIT (0 means no GPU-imposed limit). */
	*pa_bits = caps.pa_bits;
	*host_limit = (unsigned long long)caps.host_limit;

	/* Succeeded: DMA mask inputs are valid. */
	return 0;
}

/*
 * Starts the mirrored GHCI device and publishes its /dev/gpuN node.
 */
int
ikvf_ghci_start(
	struct ikvf_ghci_bridge *bridge)
{
	int error;

	/* Rejects a missing bridge handle. */
	if (bridge == NULL)
		return EINVAL;

	/* Marks start_called before init_locks() so teardown helpers remain safe. */
	bridge->start_called = 1;
	error = ghci_device_start(&bridge->device);
	if (error != 0)
		return error;

	/* Succeeded: GHCI device is running and published. */
	bridge->started = 1;
	return 0;
}

/*
 * Attempts to stop the mirrored GHCI device once no session remains open.
 */
int
ikvf_ghci_stop(
	struct ikvf_ghci_bridge *bridge)
{
	int error;

	/* Rejects a missing bridge handle. */
	if (bridge == NULL)
		return EINVAL;

	/* Returns immediately if start never succeeded or stop already succeeded. */
	if (bridge->start_called == 0 || bridge->started == 0 || bridge->stopped != 0)
		return 0;

	/* Stops the device through the mirrored teardown path. */
	error = ghci_device_stop(&bridge->device);
	if (error != 0)
		return error;

	/* Succeeded: GHCI device has stopped cleanly. */
	bridge->stopped = 1;
	return 0;
}

/*
 * Quiesces display scan-out, interrupts, and command processor activity.
 */
void
ikvf_ghci_quiet(
	struct ikvf_ghci_bridge *bridge)
{
	/* Ignores a missing, unstarted, or already-stopped bridge handle. */
	if (bridge == NULL || bridge->start_called == 0 || bridge->stopped != 0)
		return;

	/* Stops display scan-out, interrupts, and the command processor. */
	bridge->quieted = 1;
	ghci_device_quiet(&bridge->device);
}

/*
 * Stops the GHCI service and poll threads and waits until they report exit.
 */
void
ikvf_ghci_stop_threads(
	struct ikvf_ghci_bridge *bridge)
{
	/* Ignores a missing, unstarted, or already-stopped bridge handle. */
	if (bridge == NULL || bridge->start_called == 0 || bridge->stopped != 0)
		return;

	/* Stops the service thread first, then any poll thread. */
	bridge->threads_stopped = 1;
	ghci_service_stop(&bridge->device);
	(void)ghci_poll_stop(&bridge->device);
}

/*
 * Processes one device interrupt; returns 1 if handled, 0 otherwise.
 */
int
ikvf_ghci_interrupt(
	struct ikvf_ghci_bridge *bridge)
{
	int handled;

	/* Ignores interrupts before start is entered or after stop succeeded. */
	if (bridge == NULL || bridge->start_called == 0 || bridge->stopped != 0)
		return 0;

	/* Forwards to the GHCI command processor interrupt handler. */
	handled = ghci_cp_interrupt(&bridge->device);
	if (handled != 0)
		return 1;

	/* Reports that the interrupt did not belong to this device. */
	return 0;
}

/*
 * Marks the published GPU core device and GHCI state lost with ENODEV while
 * the service thread is still running and hardware MMIO remains open.
 */
void
ikvf_ghci_mark_lost(
	struct ikvf_ghci_bridge *bridge)
{
	unsigned long irq;
	int running;

	/* Ignores a missing bridge, unstarted device, or torn-down state. */
	if (bridge == NULL ||
	    bridge->start_called == 0 ||
	    bridge->started == 0 ||
	    bridge->stopped != 0 ||
	    bridge->quieted != 0 ||
	    bridge->threads_stopped != 0)
		return;

	/* Samples service thread liveness before faulting GHCI state. */
	irq = spin_lock_irqsave(&bridge->device.irq_lock);

	running = bridge->device.service_running;

	spin_unlock_irqrestore(&bridge->device.irq_lock, irq);

	/* Refuses to mark lost once the service thread has stopped. */
	if (running == 0)
		return;

	/* Reports device loss to open core descriptors, then faults GHCI state. */
	drv_gpu_report_error(bridge->device.gpu, ENODEV);
	ghci_recover_fault(&bridge->device);
}

/*
 * Reports whether the mirrored driver holds an active interrupt registration.
 */
int
ikvf_ghci_interrupt_taken(
	const struct ikvf_ghci_bridge *bridge)
{
	/* Reports no interrupt when bridge is absent. */
	if (bridge == NULL)
		return 0;

	/* Reports whether interrupt_take succeeded and was not yet released. */
	if (bridge->device.interrupt_taken != 0)
		return 1;

	/* No active interrupt registration. */
	return 0;
}

/*
 * Releases a bridge record allocated by ikvf_ghci_create().
 */
void
ikvf_ghci_destroy(
	struct ikvf_ghci_bridge *bridge)
{
	/* Frees the mirrored wrapper record; caller must have stopped device and threads. */
	if (bridge != NULL)
		kern_free(bridge);
}

/* Acquires the bus interrupt line or selects polled mode for ghci_device_start(). */
static int
bridge_interrupt_take(
	struct ghci_device *device)
{
	struct ikvf_ghci_bridge *bridge;
	int polled;
	int error;

	/* Resolves the bridge wrapper and invokes the Linux bus callback. */
	bridge = device->bus;
	polled = 0;
	error = bridge->bus_ops->interrupt_take(bridge->bus_ctx, &polled);
	if (error != 0)
		return error;

	/* Records whether the device runs on an interrupt line or a poll thread. */
	device->polled = polled != 0 ? 1 : 0;

	/* Succeeded: interrupt or polling mode is configured. */
	return 0;
}

/* Releases the bus interrupt line; returns 0 or EBUSY. */
static int
bridge_interrupt_release(
	struct ghci_device *device)
{
	struct ikvf_ghci_bridge *bridge;
	int error;

	/* Resolves the bridge wrapper and delegates release to Linux bus glue. */
	bridge = device->bus;
	error = bridge->bus_ops->interrupt_release(bridge->bus_ctx);
	if (error != 0)
		return error;

	/* Succeeded: no interrupt handler remains registered. */
	return 0;
}

/* Enables or disables bus mastering via the Linux bus callback. */
static int
bridge_bus_master(
	struct ghci_device *device,
	int on)
{
	struct ikvf_ghci_bridge *bridge;
	int error;

	/* Resolves the bridge wrapper and delegates bus mastering control. */
	bridge = device->bus;
	error = bridge->bus_ops->bus_master(bridge->bus_ctx, on);
	if (error != 0)
		return error;

	/* Succeeded: bus mastering state matches request. */
	return 0;
}
