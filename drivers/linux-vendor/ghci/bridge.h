/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Plain-C bridge boundary between the mirrored GHCI world (ghci/bridge.c)
 * and the Linux module glue (ghci/glue.c).  Uses only standard C basic
 * types so both compilation worlds include it without header collisions.
 */

#ifndef IKVF_GHCI_BRIDGE_H
#define IKVF_GHCI_BRIDGE_H

/* Register window size mapped and handed to the mirrored GHCI driver. */
#define IKVF_GHCI_REG_WINDOW_BYTES	0x1000U

/* Maximum number of BAR physical ranges passed to the mirrored driver. */
#define IKVF_GHCI_MAX_BARS		2U

/* Platform identification reported when no PCI config space exists. */
#define IKVF_GHCI_PLATFORM_VENDOR	0x5441U
#define IKVF_GHCI_PLATFORM_DEVICE	0x4748U

/* Opaque mirrored GHCI device wrapper owned by ghci/bridge.c. */
struct ikvf_ghci_bridge;

/*
 * Physical address range of one decoded device BAR or MMIO region.
 */
struct ikvf_ghci_bar {
	unsigned long long physical;
	unsigned long long bytes;
};

/*
 * Bus-level callbacks invoked by the mirrored GHCI driver through bridge.c.
 * Return values use positive errno conventions.
 */
struct ikvf_ghci_bus_ops {
	int (*interrupt_take)(void *bus_ctx, int *polled);
	int (*interrupt_release)(void *bus_ctx);
	int (*bus_master)(void *bus_ctx, int on);
};

/*
 * Creation parameters passed from Linux bus glue to ikvf_ghci_create().
 */
struct ikvf_ghci_params {
	void *registers;
	unsigned int register_bytes;
	unsigned short vendor;
	unsigned short device;
	struct ikvf_ghci_bar bars[IKVF_GHCI_MAX_BARS];
	unsigned int bar_count;
	int host_uncached;
	int bus_master_found;
	const struct ikvf_ghci_bus_ops *bus_ops;
	void *bus_ctx;
};

/* Allocates and initializes a mirrored GHCI bridge record; returns 0 or positive errno. */
int ikvf_ghci_create(const struct ikvf_ghci_params *params, struct ikvf_ghci_bridge **result);

/* Verifies GHCI identity and reads PA_BITS and MEM_HOST_LIMIT; returns 0 or positive errno. */
int ikvf_ghci_read_dma_info(struct ikvf_ghci_bridge *bridge, unsigned int *pa_bits, unsigned long long *host_limit);

/* Starts the mirrored GHCI device; returns 0 or positive errno. */
int ikvf_ghci_start(struct ikvf_ghci_bridge *bridge);

/* Stops the mirrored GHCI device once idle; returns 0 or positive errno. */
int ikvf_ghci_stop(struct ikvf_ghci_bridge *bridge);

/* Quiesces display scan-out, interrupts, and command processor without freeing state. */
void ikvf_ghci_quiet(struct ikvf_ghci_bridge *bridge);

/* Stops the GHCI service and poll kernel threads. */
void ikvf_ghci_stop_threads(struct ikvf_ghci_bridge *bridge);

/* Handles one device interrupt; returns 1 if handled, 0 otherwise. */
int ikvf_ghci_interrupt(struct ikvf_ghci_bridge *bridge);

/* Marks the published GPU core device and GHCI state lost with ENODEV, if running. */
void ikvf_ghci_mark_lost(struct ikvf_ghci_bridge *bridge);

/* Reports nonzero when the mirrored driver still holds an active interrupt registration. */
int ikvf_ghci_interrupt_taken(const struct ikvf_ghci_bridge *bridge);

/* Releases a bridge record allocated by ikvf_ghci_create(). */
void ikvf_ghci_destroy(struct ikvf_ghci_bridge *bridge);

#endif /* IKVF_GHCI_BRIDGE_H */
