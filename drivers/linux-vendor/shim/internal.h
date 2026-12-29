/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Internal declarations shared only among Linux-world translation units
 * linked into ikvf.ko.  Mirrored zedBSD files and backend modules never
 * include this header.
 */

#ifndef IKVF_SHIM_INTERNAL_H
#define IKVF_SHIM_INTERNAL_H

#include <linux/ioctl.h>
#include <linux/poll.h>
#include <linux/types.h>

#include "ikvf-abi.h"

struct device;
struct file;
struct vm_area_struct;

/*
 * Fixed Linux ioctl encodings for the four commands permitted to install
 * exported file descriptors.  Struct sizes are static-asserted in reply.c
 * against the mirrored UAPI headers.
 */
#define IKVF_IOCTL_GPU_RESOURCE_EXPORT		((ikvf_u32)_IOWR('G', 10, u8[88]))
#define IKVF_IOCTL_GPU_ALLOCATION_EXPORT	((ikvf_u32)_IOWR('G', 14, u8[184]))
#define IKVF_IOCTL_GPU_FENCE_CREATE		((ikvf_u32)_IOWR('G', 16, u8[32]))
#define IKVF_IOCTL_GPU_DISPLAY_FENCE		((ikvf_u32)_IOWR('G', 54, u8[40]))

/*
 * Per-ioctl state carried on the caller's stack via IKVF_CALL_IOCTL so
 * copyout() and handle_fd_install() coordinate export replies without
 * exposing mirrored UAPI definitions to Linux-world code.
 */
struct ikvf_ioctl_call {
	ikvf_u32 command;
	bool in_publish;
	unsigned int copyout_count;
	ikvf_size reply_bytes;
};

/* Callback signature matching dma_mmap_attrs() for subrange mmap helper. */
typedef int (*ikvf_dma_mmap_fn)(struct device *dev, struct vm_area_struct *vma,
				void *cpu_addr, dma_addr_t dma_addr,
				size_t size, unsigned long attrs);

/* Callback signature shared by cdev poll and kernel-handle poll dispatch. */
typedef int (*ikvf_poll_fn)(void *context, short events, short *revents);

/* Returns the number of lockdep class slots currently allocated in lock.c. */
unsigned int ikvf_lock_class_count(void);

/* Returns the slot index [0..63] for name in lock.c, or -1 if not present. */
int ikvf_lock_class_slot(const char *name);

/* Reports whether MMIO accesses are currently blocked. */
bool ikvf_mmio_is_blocked(void);

/* Runs the built-in kernel self-test suite (level 1=normal, 2=with WARN paths). */
int ikvf_selftest_run(int level);

/* Runs wait-queue and kernel-thread self-tests, adding counts to *total and *failed. */
void ikvf_selftest_wait_run(int level, bool skip_timed, unsigned int *total, unsigned int *failed);

/* Dispatches a Linux .poll call into a mirrored driver or handle poll callback. */
__poll_t ikvf_poll_dispatch(struct file *linux_file, poll_table *wait,
			    ikvf_poll_fn callback, void *context);

/* Maps a page-aligned subrange of a DMA allocation into vma via map_fn. */
int ikvf_pmem_mmap_subrange(struct device *dev, struct vm_area_struct *vma,
			    void *base_cpu, dma_addr_t base_dma,
			    size_t alloc_size, u64 bus_addr,
			    size_t map_bytes, unsigned long attrs,
			    ikvf_dma_mmap_fn map_fn);

/* Maps an active physical memory run subrange into vma using dma_mmap_attrs(). */
int ikvf_pmem_mmap_vma(struct vm_area_struct *vma, u64 bus_addr, size_t map_bytes);

#ifdef IKVF_TESTS
/* Arms a one-shot simulated file creation failure inside handle_fd_install(). */
void ikvf_test_arm_handle_file_failure(void);
#endif

#endif /* IKVF_SHIM_INTERNAL_H */
