/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Control ioctl interface exposed by ikvf_test.ko through debugfs
 * (/sys/kernel/debug/ikvf_test/ctl) for guest verification programs.
 */

#ifndef IKVF_TEST_BACKEND_CTL_H
#define IKVF_TEST_BACKEND_CTL_H

#ifdef __KERNEL__
#include <linux/ioctl.h>
#include <linux/types.h>
#else
#include <stdint.h>
#include <sys/ioctl.h>
#endif

/*
 * Request/reply for testing kernel-side dma_buf_attach() on an exported fd.
 */
struct ikvf_test_attach_req {
	int32_t fd;
	int32_t result;
};

/*
 * Summary of the IOMMU DMA allocation probe performed when pci=1 binds the
 * virtual PCI device under an active IOMMU.
 */
struct ikvf_test_iommu_info {
	uint32_t pci_mode;
	uint32_t domain_type;
	uint32_t domain_is_dma;
	uint32_t vmalloc_ok;
	uint32_t discontig_ok;
	uint32_t discontig_page;
	uint64_t alloc_bytes;
};

#define IKVF_TEST_CTL_MAKE_FOREIGN_DMABUF	_IOR('T', 1, int32_t)
#define IKVF_TEST_CTL_ATTACH_DMABUF		_IOWR('T', 2, struct ikvf_test_attach_req)
#define IKVF_TEST_CTL_FAIL_NEXT_HANDLE_FILE	_IO('T', 3)
#define IKVF_TEST_CTL_SET_JOB_DELAY_MS		_IOW('T', 4, uint32_t)
#define IKVF_TEST_CTL_SET_JOB_HOLD		_IOW('T', 5, uint32_t)
#define IKVF_TEST_CTL_REPORT_ERROR		_IOW('T', 6, int32_t)
#define IKVF_TEST_CTL_DISPLAY_EVENTS_COUNT	_IOR('T', 7, uint64_t)
#define IKVF_TEST_CTL_BUMP_DISPLAY_SEQ		_IOR('T', 8, uint64_t)
#define IKVF_TEST_CTL_PMEM_LIVE			_IOR('T', 9, uint64_t)
#define IKVF_TEST_CTL_FORCE_REMOVE		_IO('T', 10)
#define IKVF_TEST_CTL_IOMMU_INFO		_IOR('T', 11, struct ikvf_test_iommu_info)
#define IKVF_TEST_CTL_UNBIND_ONLY		_IO('T', 12)

#endif /* IKVF_TEST_BACKEND_CTL_H */
