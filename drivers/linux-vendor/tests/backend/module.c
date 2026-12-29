/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Linux module wrapper for ikvf_test.ko.
 *
 * Binds either a synthetic platform_device (pci=0) or QEMU's virtual PCI edu
 * device (1234:11e8, pci=1, without touching device registers or enabling bus
 * master), exposes a debugfs control file for guest verification suites, and
 * exercises forced removal with live sessions.
 */

#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/fcntl.h>
#include <linux/fs.h>
#include <linux/gfp.h>
#include <linux/init.h>
#include <linux/iommu.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/printk.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/version.h>
#include <linux/vmalloc.h>

#include "../../shim/ikvf-abi.h"
#include "test-bridge.h"
#include "test-ctl.h"

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
MODULE_IMPORT_NS("DMA_BUF");
#else
MODULE_IMPORT_NS(DMA_BUF);
#endif

#define IKVF_TEST_EDU_VENDOR	0x1234U
#define IKVF_TEST_EDU_DEVICE	0x11e8U
#define IKVF_TEST_PROBE_SLOTS	16U

/* External test-only symbol exported by ikvf.ko when built with IKVF_TESTS=1. */
extern void ikvf_test_arm_handle_file_failure(void);

/* Selects PCI edu binding (1) for IOMMU testing instead of synthetic platform device (0). */
static int ikvf_test_pci_mode;
module_param_named(pci, ikvf_test_pci_mode, int, 0444);
MODULE_PARM_DESC(pci, "Bind QEMU PCI edu device (1234:11e8) instead of platform device");

/* Synthetic platform device registered when pci=0. */
static struct platform_device *ikvf_test_pdev;

/* Active struct device attached to ikvf core (platform or PCI). */
static struct device *ikvf_test_active_dev;

/* Set once forced removal with live sessions has been triggered. */
static bool ikvf_test_forced_remove;

/* Debugfs directory /sys/kernel/debug/ikvf_test and its ctl file. */
static struct dentry *ikvf_test_dbg_dir;

/* Cached IOMMU probe result populated during PCI probe. */
static struct ikvf_test_iommu_info ikvf_test_iommu_state;

static int ikvf_test_foreign_attach(struct dma_buf *dmabuf, struct dma_buf_attachment *att);
static struct sg_table *ikvf_test_foreign_map(struct dma_buf_attachment *att, enum dma_data_direction dir);
static void ikvf_test_foreign_unmap(struct dma_buf_attachment *att, struct sg_table *sgt, enum dma_data_direction dir);
static void ikvf_test_foreign_release(struct dma_buf *dmabuf);
static int ikvf_test_make_foreign_dmabuf(void);
static int ikvf_test_attach_dmabuf(int fd);
static void ikvf_test_do_force_remove(void);
static void ikvf_test_do_unbind_only(void);
static int ikvf_test_force_remove_param_set(const char *val, const struct kernel_param *kp);
static long ikvf_test_ctl_ioctl(struct file *file, unsigned int cmd, unsigned long arg);
static void ikvf_test_probe_iommu(struct device *dev);
static int ikvf_test_plat_probe(struct platform_device *pdev);
static void ikvf_test_plat_remove(struct platform_device *pdev);
static int ikvf_test_pci_probe(struct pci_dev *pdev, const struct pci_device_id *id);
static void ikvf_test_pci_remove(struct pci_dev *pdev);
static int __init ikvf_test_init(void);
static void __exit ikvf_test_exit(void);

/* Distinct dma_buf_ops table used to test rejection of foreign dma-buf fds. */
static const struct dma_buf_ops ikvf_test_foreign_dmabuf_ops = {
	.attach = ikvf_test_foreign_attach,
	.map_dma_buf = ikvf_test_foreign_map,
	.unmap_dma_buf = ikvf_test_foreign_unmap,
	.release = ikvf_test_foreign_release,
};

/* Parameter operations allowing sysfs-triggered forced removal. */
static const struct kernel_param_ops ikvf_test_force_remove_ops = {
	.set = ikvf_test_force_remove_param_set,
	.get = param_get_bool,
};
module_param_cb(force_remove, &ikvf_test_force_remove_ops, &ikvf_test_forced_remove, 0600);
MODULE_PARM_DESC(force_remove, "Trigger forced removal sequence with live sessions");

/* File operations for /sys/kernel/debug/ikvf_test/ctl. */
static const struct file_operations ikvf_test_ctl_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = ikvf_test_ctl_ioctl,
	.llseek = noop_llseek,
};

/* Synthetic platform driver used in default (pci=0) test mode. */
static struct platform_driver ikvf_test_plat_driver = {
	.probe = ikvf_test_plat_probe,
	.remove = ikvf_test_plat_remove,
	.driver = {
		.name = "ikvf_test_gpu",
		.suppress_bind_attrs = true,
	},
};

/* PCI ID table matching QEMU's educational PCI device (1234:11e8). */
static const struct pci_device_id ikvf_test_pci_ids[] = {
	{ PCI_DEVICE(IKVF_TEST_EDU_VENDOR, IKVF_TEST_EDU_DEVICE) },
	{ 0 }
};

/* PCI driver used when pci=1 to verify IOMMU DMA mmap paths without touching BARs. */
static struct pci_driver ikvf_test_pci_driver = {
	.name = "ikvf_test_edu",
	.id_table = ikvf_test_pci_ids,
	.probe = ikvf_test_pci_probe,
	.remove = ikvf_test_pci_remove,
	.driver = {
		.suppress_bind_attrs = true,
	},
};

/* Refuses attachment on the synthetic foreign dma-buf. */
static int
ikvf_test_foreign_attach(
	struct dma_buf *dmabuf,
	struct dma_buf_attachment *att)
{
	(void)dmabuf;
	(void)att;

	return -EOPNOTSUPP;
}

/* Required non-NULL callback for foreign dma-buf export. */
static struct sg_table *
ikvf_test_foreign_map(
	struct dma_buf_attachment *att,
	enum dma_data_direction dir)
{
	(void)att;
	(void)dir;

	return ERR_PTR(-EOPNOTSUPP);
}

/* Required non-NULL callback for foreign dma-buf export. */
static void
ikvf_test_foreign_unmap(
	struct dma_buf_attachment *att,
	struct sg_table *sgt,
	enum dma_data_direction dir)
{
	(void)att;
	(void)sgt;
	(void)dir;
}

/* Releases the private dummy allocation of a foreign dma-buf. */
static void
ikvf_test_foreign_release(
	struct dma_buf *dmabuf)
{
	kfree(dmabuf->priv);
}

/* Exports a foreign dma-buf with a distinct dma_buf_ops table and installs an fd. */
static int
ikvf_test_make_foreign_dmabuf(void)
{
	struct dma_buf_export_info exp_info;
	struct dma_buf *dmabuf;
	void *priv;
	int fd;

	priv = kzalloc(sizeof(u64), GFP_KERNEL);
	if (priv == NULL)
		return -ENOMEM;

	memset(&exp_info, 0, sizeof(exp_info));
	exp_info.exp_name = "ikvf-test-foreign";
	exp_info.owner = THIS_MODULE;
	exp_info.ops = &ikvf_test_foreign_dmabuf_ops;
	exp_info.size = PAGE_SIZE;
	exp_info.flags = O_RDWR | O_CLOEXEC;
	exp_info.priv = priv;

	dmabuf = dma_buf_export(&exp_info);
	if (IS_ERR(dmabuf)) {
		kfree(priv);
		return (int)PTR_ERR(dmabuf);
	}

	fd = dma_buf_fd(dmabuf, O_CLOEXEC);
	if (fd < 0) {
		dma_buf_put(dmabuf);
		return fd;
	}

	/* Succeeded: caller receives a foreign dma-buf fd. */
	return fd;
}

/* Attempts in-kernel dma_buf_attach() on fd against the active test device. */
static int
ikvf_test_attach_dmabuf(
	int fd)
{
	struct dma_buf *dmabuf;
	struct dma_buf_attachment *att;
	struct device *dev;
	int result;

	dev = ikvf_test_active_dev;
	if (dev == NULL)
		return -ENODEV;

	dmabuf = dma_buf_get(fd);
	if (IS_ERR(dmabuf))
		return (int)PTR_ERR(dmabuf);

	att = dma_buf_attach(dmabuf, dev);
	if (IS_ERR(att)) {
		result = (int)PTR_ERR(att);
	} else {
		dma_buf_detach(dmabuf, att);
		result = 0;
	}

	dma_buf_put(dmabuf);

	/* Reports the exact return status of dma_buf_attach(). */
	return result;
}

/*
 * Executes the live-session device removal sequence:
 *   withdraw -> report_error(ENODEV) -> keep -> pmem_abandon -> node_revoke -> unbind.
 */
static void
ikvf_test_do_force_remove(void)
{
	struct device *dev;
	struct platform_device *pdev;

	dev = ikvf_test_active_dev;
	if (dev == NULL || ikvf_test_forced_remove)
		return;

	ikvf_test_forced_remove = true;

	/* Follows the teardown-with-live-session ordering step for step. */
	ikvf_driver_withdraw(dev);
	ikvf_test_backend_report_error(ENODEV);
	ikvf_driver_keep(dev, "forced removal with live session");
	ikvf_pmem_abandon();
	ikvf_node_revoke();

	/* Unbinds the Linux device so driver core clears DMA ops while sessions stay open. */
	if (ikvf_test_pci_mode == 0) {
		pdev = ikvf_test_pdev;
		ikvf_test_pdev = NULL;
		if (pdev != NULL)
			platform_device_unregister(pdev);
	} else {
		device_release_driver(dev);
	}
}

/*
 * Performs a clean device unbind (stopping the backend and detaching from
 * ikvf_driver) without keeping the module, so standalone fence handles can
 * verify they release their recorded module owner even after detach.
 */
static void
ikvf_test_do_unbind_only(void)
{
	struct platform_device *pdev;

	if (ikvf_test_pci_mode != 0 || ikvf_test_forced_remove)
		return;

	pdev = ikvf_test_pdev;
	ikvf_test_pdev = NULL;
	if (pdev != NULL)
		platform_device_unregister(pdev);
}

/* Handles writes to /sys/module/ikvf_test/parameters/force_remove. */
static int
ikvf_test_force_remove_param_set(
	const char *val,
	const struct kernel_param *kp)
{
	bool flag;
	int err;

	(void)kp;

	err = kstrtobool(val, &flag);
	if (err != 0)
		return err;

	if (flag)
		ikvf_test_do_force_remove();

	/* Succeeded. */
	return 0;
}

/* Dispatches guest control ioctls from /sys/kernel/debug/ikvf_test/ctl. */
static long
ikvf_test_ctl_ioctl(
	struct file *file,
	unsigned int cmd,
	unsigned long arg)
{
	struct ikvf_test_attach_req attach_req;
	u64 val64;
	u32 val32;
	s32 val32s;
	int fd;

	(void)file;

	/* Routes each test control command. */
	switch (cmd) {
	case IKVF_TEST_CTL_MAKE_FOREIGN_DMABUF:
		fd = ikvf_test_make_foreign_dmabuf();
		if (fd < 0)
			return (long)fd;
		val32s = (s32)fd;
		if (copy_to_user((void __user *)arg, &val32s, sizeof(val32s)) != 0UL)
			return -EFAULT;
		return 0L;

	case IKVF_TEST_CTL_ATTACH_DMABUF:
		if (copy_from_user(&attach_req, (const void __user *)arg, sizeof(attach_req)) != 0UL)
			return -EFAULT;
		attach_req.result = ikvf_test_attach_dmabuf(attach_req.fd);
		if (copy_to_user((void __user *)arg, &attach_req, sizeof(attach_req)) != 0UL)
			return -EFAULT;
		return 0L;

	case IKVF_TEST_CTL_FAIL_NEXT_HANDLE_FILE:
		ikvf_test_arm_handle_file_failure();
		return 0L;

	case IKVF_TEST_CTL_SET_JOB_DELAY_MS:
		if (copy_from_user(&val32, (const void __user *)arg, sizeof(val32)) != 0UL)
			return -EFAULT;
		ikvf_test_backend_set_job_delay_ms(val32);
		return 0L;

	case IKVF_TEST_CTL_SET_JOB_HOLD:
		if (copy_from_user(&val32, (const void __user *)arg, sizeof(val32)) != 0UL)
			return -EFAULT;
		ikvf_test_backend_set_job_hold((int)val32);
		return 0L;

	case IKVF_TEST_CTL_REPORT_ERROR:
		if (copy_from_user(&val32s, (const void __user *)arg, sizeof(val32s)) != 0UL)
			return -EFAULT;
		ikvf_test_backend_report_error(val32s);
		return 0L;

	case IKVF_TEST_CTL_DISPLAY_EVENTS_COUNT:
		val64 = (u64)ikvf_test_backend_display_events_count();
		if (copy_to_user((void __user *)arg, &val64, sizeof(val64)) != 0UL)
			return -EFAULT;
		return 0L;

	case IKVF_TEST_CTL_BUMP_DISPLAY_SEQ:
		val64 = (u64)ikvf_test_backend_bump_display_seq();
		if (copy_to_user((void __user *)arg, &val64, sizeof(val64)) != 0UL)
			return -EFAULT;
		return 0L;

	case IKVF_TEST_CTL_PMEM_LIVE:
		val64 = (u64)ikvf_pmem_live();
		if (copy_to_user((void __user *)arg, &val64, sizeof(val64)) != 0UL)
			return -EFAULT;
		return 0L;

	case IKVF_TEST_CTL_FORCE_REMOVE:
		ikvf_test_do_force_remove();
		return 0L;

	case IKVF_TEST_CTL_IOMMU_INFO:
		if (copy_to_user((void __user *)arg,
				 &ikvf_test_iommu_state,
				 sizeof(ikvf_test_iommu_state)) != 0UL)
			return -EFAULT;
		return 0L;

	case IKVF_TEST_CTL_UNBIND_ONLY:
		ikvf_test_do_unbind_only();
		return 0L;

	default:
		return -ENOTTY;
	}
}

/*
 * Probes whether dev uses an active IOMMU_DOMAIN_DMA (or _DMA_FQ) domain and
 * produces at least one vmalloc-mapped DMA allocation with physically
 * non-contiguous PFNs so IOMMU mmap behavior is genuinely exercised.
 */
static void
ikvf_test_probe_iommu(
	struct device *dev)
{
	static const size_t probe_sizes[IKVF_TEST_PROBE_SLOTS] = {
		16U * PAGE_SIZE,  32U * PAGE_SIZE,  64U * PAGE_SIZE,  128U * PAGE_SIZE,
		16U * PAGE_SIZE,  32U * PAGE_SIZE,  64U * PAGE_SIZE,  128U * PAGE_SIZE,
		256U * PAGE_SIZE, 256U * PAGE_SIZE, 512U * PAGE_SIZE, 64U * PAGE_SIZE,
		96U * PAGE_SIZE,  160U * PAGE_SIZE, 192U * PAGE_SIZE, 256U * PAGE_SIZE
	};
	struct iommu_domain *domain;
	void *cpus[IKVF_TEST_PROBE_SLOTS];
	dma_addr_t dmas[IKVF_TEST_PROBE_SLOTS];
	size_t sizes[IKVF_TEST_PROBE_SLOTS];
	struct page *pins[IKVF_TEST_PROBE_SLOTS];
	unsigned int slot;
	unsigned int pages;
	unsigned int p;
	unsigned long prev_pfn;
	unsigned long cur_pfn;

	memset(&ikvf_test_iommu_state, 0, sizeof(ikvf_test_iommu_state));
	memset(cpus, 0, sizeof(cpus));
	memset(dmas, 0, sizeof(dmas));
	memset(sizes, 0, sizeof(sizes));
	memset(pins, 0, sizeof(pins));

	ikvf_test_iommu_state.pci_mode = 1U;

	/* Inspects the IOMMU domain attached to this PCI device. */
	domain = iommu_get_domain_for_dev(dev);
	if (domain != NULL) {
		ikvf_test_iommu_state.domain_type = domain->type;
		if (domain->type == IOMMU_DOMAIN_DMA ||
		    domain->type == IOMMU_DOMAIN_DMA_FQ) {
			ikvf_test_iommu_state.domain_is_dma = 1U;
		}
	}

	/*
	 * Interleaves single-page pins with multi-page DMA allocations to
	 * encourage physically discontiguous scatter-gather allocations under
	 * iommu-dma, then checks for is_vmalloc_addr() and non-adjacent PFNs.
	 */
	for (slot = 0U; slot < IKVF_TEST_PROBE_SLOTS; slot++) {
		pins[slot] = alloc_page(GFP_KERNEL | __GFP_NOWARN);
		sizes[slot] = probe_sizes[slot];
		cpus[slot] = dma_alloc_attrs(dev,
					     sizes[slot],
					     &dmas[slot],
					     GFP_KERNEL | __GFP_NOWARN,
					     0UL);
		if (cpus[slot] == NULL)
			continue;

		if (!is_vmalloc_addr(cpus[slot]))
			continue;

		ikvf_test_iommu_state.vmalloc_ok = 1U;
		pages = (unsigned int)(sizes[slot] >> PAGE_SHIFT);
		prev_pfn = vmalloc_to_pfn(cpus[slot]);
		for (p = 1U; p < pages; p++) {
			cur_pfn = vmalloc_to_pfn((u8 *)cpus[slot] + ((size_t)p << PAGE_SHIFT));
			if (cur_pfn != prev_pfn + 1UL) {
				ikvf_test_iommu_state.discontig_ok = 1U;
				ikvf_test_iommu_state.discontig_page = p;
				ikvf_test_iommu_state.alloc_bytes = (u64)sizes[slot];
				break;
			}
			prev_pfn = cur_pfn;
		}

		if (ikvf_test_iommu_state.discontig_ok != 0U)
			break;
	}

	/* Releases every probe allocation and helper page before returning. */
	for (slot = 0U; slot < IKVF_TEST_PROBE_SLOTS; slot++) {
		if (cpus[slot] != NULL)
			dma_free_attrs(dev, sizes[slot], cpus[slot], dmas[slot], 0UL);
		if (pins[slot] != NULL)
			__free_page(pins[slot]);
	}

	/* Logs the single-line IOMMU proof required by the x86_64 test runner. */
	pr_info("ikvf-test-iommu: domain_type=%u domain_is_dma=%u vmalloc=%u discontig=%u alloc_bytes=%llu page=%u\n",
		ikvf_test_iommu_state.domain_type,
		ikvf_test_iommu_state.domain_is_dma,
		ikvf_test_iommu_state.vmalloc_ok,
		ikvf_test_iommu_state.discontig_ok,
		(unsigned long long)ikvf_test_iommu_state.alloc_bytes,
		ikvf_test_iommu_state.discontig_page);
}

/* Probes the synthetic platform device and starts the test GPU backend. */
static int
ikvf_test_plat_probe(
	struct platform_device *pdev)
{
	int err;

	err = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (err != 0)
		return err;

	err = ikvf_driver_attach(&pdev->dev, THIS_MODULE, true);
	if (err != 0)
		return err;

	ikvf_test_active_dev = &pdev->dev;

	err = ikvf_test_backend_start(0xFFFFFFFFULL);
	if (err != 0) {
		ikvf_test_active_dev = NULL;
		ikvf_driver_wait_threads();
		ikvf_driver_detach(&pdev->dev);
		return -err;
	}

	/* Succeeded: synthetic platform GPU is live. */
	return 0;
}

/* Removes the synthetic platform device cleanly unless forced removal occurred. */
static void
ikvf_test_plat_remove(
	struct platform_device *pdev)
{
	int err;

	if (ikvf_test_forced_remove)
		return;

	err = ikvf_test_backend_stop();
	if (err != 0)
		pr_warn("ikvf-test: backend stop returned %d\n", err);

	ikvf_driver_wait_threads();
	ikvf_driver_detach(&pdev->dev);
	ikvf_test_active_dev = NULL;
}

/* Probes QEMU's PCI edu device without touching registers or enabling bus master. */
static int
ikvf_test_pci_probe(
	struct pci_dev *pdev,
	const struct pci_device_id *id)
{
	int err;

	(void)id;

	err = dma_set_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (err != 0)
		return err;

	/* Verifies genuine IOMMU DMA vmalloc discontiguous allocation path. */
	ikvf_test_probe_iommu(&pdev->dev);

	err = ikvf_driver_attach(&pdev->dev, THIS_MODULE, true);
	if (err != 0)
		return err;

	ikvf_test_active_dev = &pdev->dev;

	err = ikvf_test_backend_start(0xFFFFFFFFULL);
	if (err != 0) {
		ikvf_test_active_dev = NULL;
		ikvf_driver_wait_threads();
		ikvf_driver_detach(&pdev->dev);
		return -err;
	}

	/* Succeeded: PCI edu test GPU attached with bus master still disabled. */
	return 0;
}

/* Removes the PCI edu binding cleanly unless forced removal occurred. */
static void
ikvf_test_pci_remove(
	struct pci_dev *pdev)
{
	int err;

	if (ikvf_test_forced_remove)
		return;

	err = ikvf_test_backend_stop();
	if (err != 0)
		pr_warn("ikvf-test: PCI backend stop returned %d\n", err);

	ikvf_driver_wait_threads();
	ikvf_driver_detach(&pdev->dev);
	ikvf_test_active_dev = NULL;
}

/* Initializes ikvf_test.ko, creating debugfs controls and binding the test device. */
static int __init
ikvf_test_init(void)
{
	int err;

	ikvf_test_forced_remove = false;
	ikvf_test_active_dev = NULL;
	memset(&ikvf_test_iommu_state, 0, sizeof(ikvf_test_iommu_state));

	/* Exposes debugfs control interface when debugfs is mounted. */
	ikvf_test_dbg_dir = debugfs_create_dir("ikvf_test", NULL);
	if (!IS_ERR_OR_NULL(ikvf_test_dbg_dir)) {
		debugfs_create_file("ctl",
				    0600,
				    ikvf_test_dbg_dir,
				    NULL,
				    &ikvf_test_ctl_fops);
	}

	if (ikvf_test_pci_mode != 0) {
		err = pci_register_driver(&ikvf_test_pci_driver);
		if (err != 0) {
			debugfs_remove_recursive(ikvf_test_dbg_dir);
			ikvf_test_dbg_dir = NULL;
			return err;
		}
		return 0;
	}

	err = platform_driver_register(&ikvf_test_plat_driver);
	if (err != 0) {
		debugfs_remove_recursive(ikvf_test_dbg_dir);
		ikvf_test_dbg_dir = NULL;
		return err;
	}

	ikvf_test_pdev = platform_device_register_simple("ikvf_test_gpu", -1, NULL, 0);
	if (IS_ERR(ikvf_test_pdev)) {
		err = (int)PTR_ERR(ikvf_test_pdev);
		ikvf_test_pdev = NULL;
		platform_driver_unregister(&ikvf_test_plat_driver);
		debugfs_remove_recursive(ikvf_test_dbg_dir);
		ikvf_test_dbg_dir = NULL;
		return err;
	}

	/* Succeeded: test backend device and debugfs ctl are active. */
	return 0;
}

/* Tears down ikvf_test.ko cleanly on rmmod. */
static void __exit
ikvf_test_exit(void)
{
	debugfs_remove_recursive(ikvf_test_dbg_dir);
	ikvf_test_dbg_dir = NULL;

	if (ikvf_test_pci_mode != 0) {
		pci_unregister_driver(&ikvf_test_pci_driver);
		return;
	}

	if (ikvf_test_pdev != NULL) {
		platform_device_unregister(ikvf_test_pdev);
		ikvf_test_pdev = NULL;
	}

	platform_driver_unregister(&ikvf_test_plat_driver);
}

module_init(ikvf_test_init);
module_exit(ikvf_test_exit);

MODULE_AUTHOR("Awe Morris");
MODULE_DESCRIPTION("IKVF software GPU backend for testing");
MODULE_LICENSE("GPL and additional rights");
