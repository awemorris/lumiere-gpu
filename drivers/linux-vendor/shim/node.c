/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Character device registration, file lifecycle, credential checks, user
 * memory copies, ioctl dispatch, and device-memory mapping for /dev/gpuN.
 */

#include <linux/bug.h>
#include <linux/capability.h>
#include <linux/cdev.h>
#include <linux/cred.h>
#include <linux/device.h>
#include <linux/device/class.h>
#include <linux/errno.h>
#include <linux/fcntl.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/kdev_t.h>
#include <linux/limits.h>
#include <linux/list.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/printk.h>
#include <linux/refcount.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/uidgid.h>

#include "ikvf-abi.h"
#include "internal.h"

/*
 * One managed character-device publication owned by a mirrored GPU device.
 *
 * The embedded struct device carries the reference count for registry
 * ownership, the caller handle returned by ikvf_cdev_register_managed(), and
 * every open file.  Its release callback runs the mirrored finalizer exactly
 * once when all references drop.
 */
struct ikvf_cdev {
	struct cdev cdev;
	struct device dev;
	dev_t devt;
	const struct ikvf_cdev_ops *ops;
	void *data;
	ikvf_cdev_finalizer_t finalizer;
	spinlock_t state_lock;
	bool published;
	bool devt_allocated;
};

/*
 * Per-open file record stored in struct file.private_data and passed as the
 * opaque struct ikvf_file * to mirrored driver callbacks.
 *
 * Retains one struct device reference on cdev and one module reference on the
 * backend owner acquired at open time so module_put() always releases the
 * exact module that opened the file.
 */
struct ikvf_file {
	struct file *linux_file;
	struct ikvf_cdev *cdev;
	struct module *owner;
	void *private_data;
};

/*
 * Stack-owned record passed via IKVF_CALL_MMAP so ikvf_vm_device_create() can
 * return mapping attributes and release ownership to the enclosing .mmap call.
 */
struct ikvf_mmap_pending {
	struct ikvf_file *file;
	ikvf_u64 physical;
	void *address;
	ikvf_size bytes;
	ikvf_u32 attributes;
	ikvf_u32 max_prot;
	void (*release)(void *);
	void *owner;
	bool populated;
};

/*
 * Reference-counted VMA owner shared across VMA splits produced by partial
 * munmap().  Invokes the mirrored mapping release callback exactly once when
 * the final VMA fragment closes.
 */
struct ikvf_vma_data {
	refcount_t refs;
	void (*release)(void *);
	void *owner;
	bool is_mmio;
	struct file *linux_file;
	struct list_head mmio_node;
};

static char *ikvf_cdev_devnode(const struct device *dev, umode_t *mode);
static int ikvf_cdev_class_acquire(void);
static void ikvf_cdev_class_release(void);
static void ikvf_cdev_dev_release(struct device *dev);
static int ikvf_node_check_rawio(void);
static int ikvf_node_open(struct inode *inode, struct file *linux_file);
static int ikvf_node_release(struct inode *inode, struct file *linux_file);
static long ikvf_node_unlocked_ioctl(struct file *linux_file, unsigned int cmd, unsigned long arg);
static __poll_t ikvf_node_poll(struct file *linux_file, poll_table *wait);
static int ikvf_node_poll_bridge(void *context, short events, short *revents);
static int ikvf_node_mmap(struct file *linux_file, struct vm_area_struct *vma);
static void ikvf_vma_open(struct vm_area_struct *vma);
static void ikvf_vma_close(struct vm_area_struct *vma);

/* Serializes registration and unregistration of the shared "ikvf" device class. */
static DEFINE_MUTEX(ikvf_class_lock);

/* Number of currently published character devices using ikvf_cdev_class; protected by ikvf_class_lock. */
static unsigned int ikvf_class_users;

/*
 * Device class creating /dev/gpuN nodes with mode 0600 via devtmpfs.
 * Registered while at least one character device is published.
 */
static const struct class ikvf_cdev_class = {
	.name = "ikvf",
	.devnode = ikvf_cdev_devnode,
};

/*
 * Protects the list of active MMIO user mappings and the revocation flag.
 * Never held across unmap_mapping_range(), which may sleep.
 */
static DEFINE_SPINLOCK(ikvf_mmio_map_lock);

/* Active MMIO-backed VMAs to zap on ikvf_node_revoke(); protected by ikvf_mmio_map_lock. */
static LIST_HEAD(ikvf_mmio_map_list);

/* Set once by ikvf_node_revoke() to refuse all future MMIO mmaps; protected by ikvf_mmio_map_lock. */
static bool ikvf_mmio_revoked;

/* Linux file operations bound to every /dev/gpuN character device. */
static const struct file_operations ikvf_node_fops = {
	.owner = THIS_MODULE,
	.open = ikvf_node_open,
	.release = ikvf_node_release,
	.unlocked_ioctl = ikvf_node_unlocked_ioctl,
	.poll = ikvf_node_poll,
	.mmap = ikvf_node_mmap,
	.llseek = noop_llseek,
};

/* VMA lifecycle operations preserving a single release call across VMA splits. */
static const struct vm_operations_struct ikvf_vm_ops = {
	.open = ikvf_vma_open,
	.close = ikvf_vma_close,
};

/*
 * Publishes a managed character device node named name under class "ikvf"
 * with mode 0600.
 *
 * Returns 0 and stores one caller reference in *result, or returns positive
 * errno without invoking finalizer.
 */
int
ikvf_cdev_register_managed(
	const char *name,
	ikvf_u32 rdev,
	const struct ikvf_cdev_ops *ops,
	void *data,
	ikvf_cdev_finalizer_t finalizer,
	struct ikvf_cdev **result)
{
	struct ikvf_cdev *icdev;
	int err;

	BUILD_BUG_ON(IKVF_O_RDONLY != O_RDONLY);
	BUILD_BUG_ON(IKVF_O_WRONLY != O_WRONLY);
	BUILD_BUG_ON(IKVF_O_RDWR != O_RDWR);
	BUILD_BUG_ON(IKVF_O_ACCMODE != O_ACCMODE);
	BUILD_BUG_ON(IKVF_O_NONBLOCK != O_NONBLOCK);
	BUILD_BUG_ON(IKVF_O_CLOEXEC != O_CLOEXEC);
	BUILD_BUG_ON(IKVF_POLLIN != POLLIN);
	BUILD_BUG_ON(IKVF_POLLPRI != POLLPRI);
	BUILD_BUG_ON(IKVF_POLLOUT != POLLOUT);
	BUILD_BUG_ON(IKVF_POLLERR != POLLERR);
	BUILD_BUG_ON(IKVF_POLLHUP != POLLHUP);
	BUILD_BUG_ON(IKVF_POLLNVAL != POLLNVAL);
	BUILD_BUG_ON(IKVF_POLLRDNORM != POLLRDNORM);

	(void)rdev;

	/* Rejects missing outputs, names, or operation tables. */
	if (result == NULL)
		return EINVAL;

	*result = NULL;
	if (name == NULL || name[0] == '\0' || ops == NULL)
		return EINVAL;

	/* Ensures the "ikvf" device class exists before creating the node. */
	err = ikvf_cdev_class_acquire();
	if (err != 0)
		return -err;

	/* Allocates the managed device record. */
	icdev = kzalloc(sizeof(*icdev),
			GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL);
	if (icdev == NULL) {
		ikvf_cdev_class_release();
		return ENOMEM;
	}

	/* Allocates a dynamic Linux character-device number for this node. */
	err = alloc_chrdev_region(&icdev->devt, 0, 1, name);
	if (err != 0) {
		kfree(icdev);
		ikvf_cdev_class_release();
		return -err;
	}

	/* Initializes device state before publishing the character device. */
	icdev->ops = ops;
	icdev->data = data;
	icdev->finalizer = NULL;
	icdev->devt_allocated = true;
	spin_lock_init(&icdev->state_lock);
	icdev->published = true;

	cdev_init(&icdev->cdev, &ikvf_node_fops);
	icdev->cdev.owner = THIS_MODULE;

	device_initialize(&icdev->dev);
	icdev->dev.class = &ikvf_cdev_class;
	icdev->dev.devt = icdev->devt;
	icdev->dev.release = ikvf_cdev_dev_release;

	err = dev_set_name(&icdev->dev, "%s", name);
	if (err != 0) {
		put_device(&icdev->dev);
		ikvf_cdev_class_release();
		return -err;
	}

	/*
	 * Takes the caller's reference alongside the registry reference from
	 * device_initialize(), and arms the finalizer only once registration
	 * cannot fail after this point.
	 */
	icdev->finalizer = finalizer;
	get_device(&icdev->dev);

	/* Publishes the cdev and sysfs/devtmpfs device node together. */
	err = cdev_device_add(&icdev->cdev, &icdev->dev);
	if (err != 0) {
		/* Disarms finalizer on failed publication so caller keeps data. */
		icdev->finalizer = NULL;
		icdev->published = false;
		put_device(&icdev->dev);
		put_device(&icdev->dev);
		ikvf_cdev_class_release();
		return -err;
	}

	*result = icdev;

	/* Succeeded: node is published and caller holds one reference. */
	return 0;
}

/*
 * Unpublishes a character device so new opens fail with ENODEV and releases
 * the registry's reference on device.
 */
int
ikvf_cdev_unregister(
	struct ikvf_cdev *device)
{
	unsigned long flags;
	bool was_published;

	/* Rejects a missing device handle. */
	if (device == NULL)
		return EINVAL;

	/* Marks the node unpublished so concurrent opens refuse with ENODEV. */
	spin_lock_irqsave(&device->state_lock, flags);

	was_published = device->published;
	device->published = false;

	spin_unlock_irqrestore(&device->state_lock, flags);

	/* Reports a device already unpublished. */
	if (!was_published)
		return ENOENT;

	/* Removes the cdev and device node from devtmpfs and sysfs. */
	cdev_device_del(&device->cdev, &device->dev);
	device->dev.class = NULL;
	ikvf_cdev_class_release();

	/* Releases the registry's reference; finalizer runs when all refs drop. */
	put_device(&device->dev);

	/* Succeeded: node is unpublished while existing opens remain valid. */
	return 0;
}

/*
 * Releases one caller reference on device obtained from
 * ikvf_cdev_register_managed().
 */
void
ikvf_cdev_release(
	struct ikvf_cdev *device)
{
	/* Ignores a missing device handle. */
	if (device == NULL)
		return;

	/* Drops the caller reference; triggers finalizer if this was the last. */
	put_device(&device->dev);
}

/*
 * Returns the per-open driver private pointer stored on file, or NULL.
 */
void *
ikvf_cdev_file_private(
	const struct ikvf_file *file)
{
	/* Reports no private data for a missing file. */
	if (file == NULL)
		return NULL;

	/* Reports the driver private pointer. */
	return file->private_data;
}

/*
 * Updates the per-open driver private pointer stored on file.
 */
void
ikvf_cdev_file_set_private(
	struct ikvf_file *file,
	void *data)
{
	/* Ignores a missing file. */
	if (file == NULL)
		return;

	/* Stores the new private pointer for this open description. */
	file->private_data = data;
}

/*
 * Returns the open status flags (access mode and O_NONBLOCK) of file.
 */
int
ikvf_cdev_file_status_flags(
	const struct ikvf_file *file)
{
	unsigned int f_flags;
	int status;

	/* Reports zero flags for a missing file. */
	if (file == NULL || file->linux_file == NULL)
		return 0;

	/* Translates Linux open flags directly because IKVF_O_* match Linux values. */
	f_flags = READ_ONCE(file->linux_file->f_flags);
	status = (int)(f_flags & (O_ACCMODE | O_NONBLOCK));

	/* Reports the open status flags. */
	return status;
}

/*
 * Verifies whether the current task may access file's device node based on
 * superuser status, node ownership, or group rw permissions, and optionally
 * reports the caller's effective UID.
 */
int
ikvf_cdev_caller_access(
	const struct ikvf_file *file,
	ikvf_u32 *caller_euid)
{
	const struct cred *cred;
	struct inode *inode;
	ikvf_u32 euid;
	int is_root;
	bool is_owner;
	bool is_member;

	/* Rejects a missing file record. */
	if (file == NULL || file->linux_file == NULL)
		return EINVAL;

	/* Evaluates access against one consistent credential snapshot. */
	cred = get_current_cred();
	euid = (ikvf_u32)from_kuid(&init_user_ns, cred->euid);
	if (caller_euid != NULL)
		*caller_euid = euid;

	is_root = ikvf_kern_caller_is_superuser();
	inode = file_inode(file->linux_file);

	is_owner = false;
	if (inode != NULL && uid_eq(cred->euid, inode->i_uid))
		is_owner = true;

	is_member = false;
	if (inode != NULL && (inode->i_mode & 0060) == 0060) {
		if (in_group_p(inode->i_gid))
			is_member = true;
	}

	put_cred(cred);

	/* Denies callers not admitted by superuser, owner, or group-rw rules. */
	if (is_root == 0 && !is_owner && !is_member)
		return EACCES;

	/* Succeeded: caller is permitted to open the device node. */
	return 0;
}

/*
 * Returns 1 when the current task has init-namespace effective UID 0 and
 * CAP_SYS_ADMIN, or 0 otherwise.
 */
int
ikvf_kern_caller_is_superuser(void)
{
	bool is_root_uid;
	bool has_cap;

	/* Requires effective UID 0 in the initial user namespace. */
	is_root_uid = uid_eq(current_euid(), GLOBAL_ROOT_UID);
	if (!is_root_uid)
		return 0;

	/* Requires CAP_SYS_ADMIN so dropped-capability root containers are denied. */
	has_cap = capable(CAP_SYS_ADMIN);
	if (!has_cap)
		return 0;

	/* Succeeded: caller holds superuser authority. */
	return 1;
}

/*
 * Copies size bytes from user-space address source into kernel buffer
 * destination; returns 0 or positive EFAULT.
 */
int
ikvf_copyin(
	ikvf_uptr source,
	void *destination,
	ikvf_size size)
{
	unsigned long uncopied;

	/* Treats a zero-length copy as a trivial success. */
	if (size == 0U)
		return 0;

	/* Rejects a missing kernel destination buffer. */
	if (destination == NULL)
		return EFAULT;

	/* Copies bytes from user memory. */
	uncopied = copy_from_user(destination,
				  (const void __user *)(uintptr_t)source,
				  (size_t)size);
	if (uncopied != 0UL)
		return EFAULT;

	/* Succeeded: all requested bytes were copied from user space. */
	return 0;
}

/*
 * Copies size bytes from kernel buffer source into user-space address
 * destination; returns 0 or positive EFAULT.
 *
 * When invoked inside handle_fd_install()'s publish callback, inspects the
 * kernel-owned source buffer via ikvf_reply_bytes() and rejects a second
 * copyout within the same publication.
 */
int
ikvf_copyout(
	const void *source,
	ikvf_uptr destination,
	ikvf_size size)
{
	struct ikvf_call *call;
	struct ikvf_ioctl_call *ioctl_rec;
	unsigned long uncopied;

	/* Treats a zero-length copy as a trivial success. */
	if (size == 0U)
		return 0;

	/* Rejects a missing kernel source buffer. */
	if (source == NULL)
		return EFAULT;

	/* Records export allocation size from kernel memory during publish(). */
	call = ikvf_call_find(IKVF_CALL_IOCTL);
	if (call != NULL && call->arg != NULL) {
		ioctl_rec = (struct ikvf_ioctl_call *)call->arg;
		if (ioctl_rec->in_publish) {
			if (ioctl_rec->copyout_count != 0U)
				return EFAULT;

			ioctl_rec->copyout_count = 1U;
			ioctl_rec->reply_bytes = ikvf_reply_bytes(ioctl_rec->command,
								  source,
								  size);
		}
	}

	/* Copies bytes to user memory. */
	uncopied = copy_to_user((void __user *)(uintptr_t)destination,
				source,
				(size_t)size);
	if (uncopied != 0UL)
		return EFAULT;

	/* Succeeded: all requested bytes were copied to user space. */
	return 0;
}

/*
 * Records a device mapping descriptor for the enclosing Linux .mmap call.
 *
 * Does not install PTEs directly; ikvf_node_mmap() applies VMA flags, maps the
 * physical backing, and binds vm_ops after the mirrored driver returns.
 */
int
ikvf_vm_device_create(
	struct ikvf_file *file,
	ikvf_u64 physical,
	void *address,
	ikvf_size bytes,
	ikvf_u32 attributes,
	ikvf_u32 max_prot,
	void (*release)(void *),
	void *owner,
	struct ikvf_vm_device_mapping **result)
{
	struct ikvf_call *call;
	struct ikvf_mmap_pending *pending;

	/* Rejects missing output pointer or empty mapping length. */
	if (result == NULL || bytes == 0U)
		return EINVAL;

	*result = NULL;

	/* Must run inside an active Linux .mmap dispatch for this task. */
	call = ikvf_call_find(IKVF_CALL_MMAP);
	if (call == NULL || call->arg == NULL)
		return EINVAL;

	pending = (struct ikvf_mmap_pending *)call->arg;
	if (pending->populated)
		return EBUSY;

	/* Stores the mapping parameters for ikvf_node_mmap() to materialize. */
	pending->file = file;
	pending->physical = physical;
	pending->address = address;
	pending->bytes = bytes;
	pending->attributes = attributes;
	pending->max_prot = max_prot;
	pending->release = release;
	pending->owner = owner;
	pending->populated = true;

	/* Returns a non-NULL sentinel token confirming descriptor creation. */
	*result = (struct ikvf_vm_device_mapping *)pending;

	/* Succeeded: enclosing .mmap now owns release(owner). */
	return 0;
}

/*
 * Revokes all active MMIO user mappings by zapping their PTEs via
 * unmap_mapping_range() and refuses all subsequent MMIO mmaps.
 *
 * Note: Linux links a newly created VMA into file->f_mapping only after
 * .mmap returns, so an MMIO .mmap running concurrently with this call may
 * slip through a brief window before its VMA is visible to
 * unmap_mapping_range().
 */
void
ikvf_node_revoke(void)
{
	struct ikvf_vma_data *vdata;
	struct file *target_file;
	unsigned long flags;

	/* Marks MMIO mappings revoked and unmaps each listed file outside the spinlock. */
	for (;;) {
		target_file = NULL;

		spin_lock_irqsave(&ikvf_mmio_map_lock, flags);

		ikvf_mmio_revoked = true;
		if (!list_empty(&ikvf_mmio_map_list)) {
			vdata = list_first_entry(&ikvf_mmio_map_list,
						 struct ikvf_vma_data,
						 mmio_node);
			list_del_init(&vdata->mmio_node);
			if (vdata->linux_file != NULL)
				target_file = get_file(vdata->linux_file);
		}

		spin_unlock_irqrestore(&ikvf_mmio_map_lock, flags);

		/* Stops once every listed MMIO mapping has been processed. */
		if (target_file == NULL)
			break;

		/* Zaps all PTEs on this inode's mapping outside any spinlock. */
		if (target_file->f_mapping != NULL)
			unmap_mapping_range(target_file->f_mapping, 0, 0, 1);

		fput(target_file);
	}
}

/* Sets mode 0600 on every devtmpfs node created under class "ikvf". */
static char *
ikvf_cdev_devnode(
	const struct device *dev,
	umode_t *mode)
{
	(void)dev;

	/* Restricts device node access to root until memory isolation exists. */
	if (mode != NULL)
		*mode = 0600;

	/* Keeps the default device name in /dev. */
	return NULL;
}

/* Registers ikvf_cdev_class on first use and increments its user count. */
static int
ikvf_cdev_class_acquire(void)
{
	int err;

	err = 0;

	/* Registers the shared class while serialized by ikvf_class_lock. */
	mutex_lock(&ikvf_class_lock);

	if (ikvf_class_users == 0U) {
		err = class_register(&ikvf_cdev_class);
		if (err == 0)
			ikvf_class_users = 1U;
	} else {
		ikvf_class_users++;
	}

	mutex_unlock(&ikvf_class_lock);

	/* Propagates class registration failure. */
	if (err != 0)
		return err;

	/* Succeeded: ikvf_cdev_class is registered and retained. */
	return 0;
}

/* Decrements the class user count and unregisters ikvf_cdev_class at zero. */
static void
ikvf_cdev_class_release(void)
{
	/* Unregisters the shared class once no published cdev remains. */
	mutex_lock(&ikvf_class_lock);

	if (ikvf_class_users > 0U) {
		ikvf_class_users--;
		if (ikvf_class_users == 0U)
			class_unregister(&ikvf_cdev_class);
	}

	mutex_unlock(&ikvf_class_lock);
}

/* Finalizes a managed character device once every reference has dropped. */
static void
ikvf_cdev_dev_release(
	struct device *dev)
{
	struct ikvf_cdev *icdev;
	ikvf_cdev_finalizer_t finalizer;
	void *data;
	dev_t devt;
	bool devt_allocated;

	icdev = container_of(dev, struct ikvf_cdev, dev);
	finalizer = icdev->finalizer;
	data = icdev->data;
	devt = icdev->devt;
	devt_allocated = icdev->devt_allocated;

	/* Invokes the mirrored core's finalizer exactly once. */
	if (finalizer != NULL)
		finalizer(data);

	/* Releases the allocated character-device number and storage. */
	if (devt_allocated)
		unregister_chrdev_region(devt, 1);

	kfree(icdev);
}

/* Enforces CAP_SYS_RAWIO on open while GPUs lack hardware memory isolation. */
static int
ikvf_node_check_rawio(void)
{
	bool allowed;

	/* Requires CAP_SYS_RAWIO until hardware page-walker isolation is added. */
	allowed = capable(CAP_SYS_RAWIO);
	if (!allowed)
		return -EACCES;

	/* Succeeded: caller holds raw I/O capability. */
	return 0;
}

/* Opens a published /dev/gpuN character device and pins the backend owner. */
static int
ikvf_node_open(
	struct inode *inode,
	struct file *linux_file)
{
	struct ikvf_cdev *icdev;
	struct ikvf_file *ifile;
	struct module *owner;
	unsigned long flags;
	bool published;
	int err;

	icdev = container_of(inode->i_cdev, struct ikvf_cdev, cdev);

	/* Verifies the device is still published and retains a device reference. */
	spin_lock_irqsave(&icdev->state_lock, flags);

	published = icdev->published;
	if (published)
		get_device(&icdev->dev);

	spin_unlock_irqrestore(&icdev->state_lock, flags);

	if (!published)
		return -ENODEV;

	/* Pins the owning backend module for the lifetime of this open file. */
	owner = ikvf_driver_get_owner();
	if (owner == NULL) {
		put_device(&icdev->dev);
		return -ENODEV;
	}

	/* Enforces raw I/O capability before creating a GPU session. */
	err = ikvf_node_check_rawio();
	if (err != 0) {
		module_put(owner);
		put_device(&icdev->dev);
		return err;
	}

	/* Allocates the per-open shim file wrapper. */
	ifile = kzalloc(sizeof(*ifile),
			GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL);
	if (ifile == NULL) {
		module_put(owner);
		put_device(&icdev->dev);
		return -ENOMEM;
	}

	/* Seeds private_data with icdev->data, matching zedBSD cdev_open_file(). */
	ifile->linux_file = linux_file;
	ifile->cdev = icdev;
	ifile->owner = owner;
	ifile->private_data = icdev->data;
	linux_file->private_data = ifile;

	/* Dispatches to the mirrored driver's open callback. */
	if (icdev->ops->open != NULL) {
		err = icdev->ops->open(ifile);
		if (err != 0) {
			linux_file->private_data = NULL;
			kfree(ifile);
			module_put(owner);
			put_device(&icdev->dev);
			return -err;
		}
	}

	/* Succeeded: file holds one device reference and one owner module reference. */
	return 0;
}

/* Closes an open /dev/gpuN file and releases the recorded backend owner ref. */
static int
ikvf_node_release(
	struct inode *inode,
	struct file *linux_file)
{
	struct ikvf_file *ifile;
	struct ikvf_cdev *icdev;
	struct module *owner;
	int err;

	(void)inode;

	/* Ignores a file without shim private state. */
	ifile = linux_file->private_data;
	if (ifile == NULL)
		return 0;

	icdev = ifile->cdev;
	owner = ifile->owner;

	/* Invokes the mirrored close callback and logs any non-zero status. */
	if (icdev != NULL && icdev->ops != NULL && icdev->ops->close != NULL) {
		err = icdev->ops->close(ifile);
		if (err != 0)
			pr_warn("ikvf: device close returned %d\n", err);
	}

	/* Frees the shim wrapper, drops the device reference, then puts owner. */
	linux_file->private_data = NULL;
	kfree(ifile);

	if (icdev != NULL)
		put_device(&icdev->dev);

	if (owner != NULL)
		module_put(owner);

	/* Succeeded: all open-file references are released. */
	return 0;
}

/* Dispatches a 64-bit ioctl into the mirrored driver with call tracking. */
static long
ikvf_node_unlocked_ioctl(
	struct file *linux_file,
	unsigned int cmd,
	unsigned long arg)
{
	struct ikvf_file *ifile;
	struct ikvf_ioctl_call ioctl_rec;
	struct ikvf_call call;
	int err;

	/* Rejects ioctls on files without valid device state. */
	ifile = linux_file->private_data;
	if (ifile == NULL || ifile->cdev == NULL || ifile->cdev->ops == NULL)
		return -ENODEV;

	if (ifile->cdev->ops->ioctl == NULL)
		return -ENOTTY;

	/* Publishes the active ioctl number on the stack for export helpers. */
	ioctl_rec.command = (ikvf_u32)cmd;
	ioctl_rec.in_publish = false;
	ioctl_rec.copyout_count = 0U;
	ioctl_rec.reply_bytes = 0U;

	ikvf_call_begin(&call, IKVF_CALL_IOCTL, &ioctl_rec);
	err = ifile->cdev->ops->ioctl(ifile, (unsigned long)cmd, (ikvf_uptr)arg);
	ikvf_call_end(&call);

	/* Normalizes any internal restart error codes to EINTR. */
	if (err == ERESTARTSYS ||
	    err == ERESTARTNOINTR ||
	    err == ERESTARTNOHAND ||
	    err == ERESTART_RESTARTBLOCK) {
		err = EINTR;
	}

	/* Converts positive mirrored errno into negative Linux return value. */
	if (err > 0)
		return -(long)err;

	if (err < 0)
		return (long)err;

	/* Succeeded: ioctl completed cleanly. */
	return 0L;
}

/* Bridges cdev poll dispatch into the shared poll.c implementation. */
static int
ikvf_node_poll_bridge(
	void *context,
	short events,
	short *revents)
{
	struct ikvf_file *ifile;
	int err;

	ifile = context;
	if (ifile == NULL ||
	    ifile->cdev == NULL ||
	    ifile->cdev->ops == NULL ||
	    ifile->cdev->ops->poll == NULL) {
		*revents = 0;
		return 0;
	}

	/* Calls the mirrored driver's poll operation. */
	err = ifile->cdev->ops->poll(ifile, events, revents);
	if (err != 0)
		return err;

	/* Succeeded: driver populated revents. */
	return 0;
}

/* Polls a /dev/gpuN file descriptor via the shared poll dispatch helper. */
static __poll_t
ikvf_node_poll(
	struct file *linux_file,
	poll_table *wait)
{
	struct ikvf_file *ifile;
	__poll_t mask;

	/* Reports error/hangup when the open has no shim state. */
	ifile = linux_file->private_data;
	if (ifile == NULL)
		return EPOLLERR | EPOLLHUP;

	/* Delegates to the shared poll helper used by both node and fence fds. */
	mask = ikvf_poll_dispatch(linux_file, wait, ikvf_node_poll_bridge, ifile);

	/* Reports the resulting poll mask. */
	return mask;
}

/* Maps a session-owned GPU resource or MMIO window into user address space. */
static int
ikvf_node_mmap(
	struct file *linux_file,
	struct vm_area_struct *vma)
{
	struct ikvf_file *ifile;
	struct ikvf_mmap_pending pending;
	struct ikvf_call call;
	struct ikvf_vm_device_mapping *token;
	struct ikvf_vma_data *vdata;
	struct module *owner_check;
	unsigned long map_bytes;
	unsigned long pfn;
	unsigned long flags;
	ikvf_s64 offset;
	ikvf_u32 prot;
	bool is_mmio;
	bool revoked;
	int err;

	/* Rejects private mappings; GPU mappings are always shared. */
	if ((vma->vm_flags & VM_SHARED) == 0UL)
		return -EINVAL;

	/* Validates open state and mmap support. */
	ifile = linux_file->private_data;
	if (ifile == NULL || ifile->cdev == NULL || ifile->cdev->ops == NULL)
		return -ENODEV;

	if (ifile->cdev->ops->mmap == NULL)
		return -ENODEV;

	/* Rejects empty regions or offsets that overflow signed 64-bit bytes. */
	map_bytes = vma->vm_end - vma->vm_start;
	if (map_bytes == 0UL)
		return -EINVAL;

	if (vma->vm_pgoff > (unsigned long)(S64_MAX >> PAGE_SHIFT))
		return -EINVAL;

	offset = (ikvf_s64)((u64)vma->vm_pgoff << PAGE_SHIFT);

	/* Translates requested VMA protection bits into mirrored protection flags. */
	prot = 0U;
	if ((vma->vm_flags & VM_READ) != 0UL)
		prot |= IKVF_KERN_PROT_READ;
	if ((vma->vm_flags & VM_WRITE) != 0UL)
		prot |= IKVF_KERN_PROT_WRITE;
	if ((vma->vm_flags & VM_EXEC) != 0UL)
		prot |= IKVF_KERN_PROT_EXEC;

	/* Dispatches to mirrored mmap with IKVF_CALL_MMAP active on the stack. */
	memset(&pending, 0, sizeof(pending));
	token = NULL;
	ikvf_call_begin(&call, IKVF_CALL_MMAP, &pending);
	err = ifile->cdev->ops->mmap(ifile, offset, (ikvf_size)map_bytes, prot, &token);
	ikvf_call_end(&call);

	if (err != 0)
		return -err;

	if (!pending.populated || pending.bytes != (ikvf_size)map_bytes) {
		if (pending.populated && pending.release != NULL)
			pending.release(pending.owner);
		return -EIO;
	}

	/*
	 * Allocates the VMA owner record before installing page mappings.
	 * On any failure returned from .mmap, Linux __mmap_new_file_vma()
	 * does NOT invoke vm_ops->close(), so we release pending.owner here
	 * exactly once and install vm_ops only after mapping succeeds.
	 */
	vdata = kzalloc(sizeof(*vdata),
			GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL);
	if (vdata == NULL) {
		if (pending.release != NULL)
			pending.release(pending.owner);
		return -ENOMEM;
	}

	is_mmio = false;
	if ((pending.attributes & IKVF_VM_DEVICE_MMIO) != 0U)
		is_mmio = true;

	refcount_set(&vdata->refs, 1U);
	vdata->release = pending.release;
	vdata->owner = pending.owner;
	vdata->is_mmio = is_mmio;
	vdata->linux_file = linux_file;
	INIT_LIST_HEAD(&vdata->mmio_node);

	/* Applies immutable VMA flags and clamps mprotect ceiling before mapping. */
	vm_flags_set(vma, VM_DONTCOPY | VM_DONTEXPAND | VM_DONTDUMP | VM_IO);
	if ((pending.max_prot & IKVF_KERN_PROT_READ) == 0U)
		vm_flags_clear(vma, VM_MAYREAD);
	if ((pending.max_prot & IKVF_KERN_PROT_WRITE) == 0U)
		vm_flags_clear(vma, VM_MAYWRITE);
	if ((pending.max_prot & IKVF_KERN_PROT_EXEC) == 0U)
		vm_flags_clear(vma, VM_MAYEXEC);

	if (is_mmio) {
		/* Refuses MMIO mappings after device withdrawal or revocation. */
		owner_check = ikvf_driver_get_owner();
		if (owner_check == NULL) {
			err = -ENODEV;
		} else {
			module_put(owner_check);
			spin_lock_irqsave(&ikvf_mmio_map_lock, flags);

			revoked = ikvf_mmio_revoked;

			spin_unlock_irqrestore(&ikvf_mmio_map_lock, flags);

			if (revoked) {
				err = -ENODEV;
			} else if ((pending.physical & (u64)(PAGE_SIZE - 1UL)) != 0ULL) {
				err = -EINVAL;
			} else {
				/* Maps device BAR pages with non-cached or write-combine attributes. */
				if ((pending.attributes & IKVF_VM_DEVICE_WRITE_COMBINE) != 0U)
					vma->vm_page_prot = pgprot_writecombine(vma->vm_page_prot);
				else
					vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);

				pfn = (unsigned long)(pending.physical >> PAGE_SHIFT);
				err = io_remap_pfn_range(vma,
							 vma->vm_start,
							 pfn,
							 map_bytes,
							 vma->vm_page_prot);
				if (err == 0) {
					/* Tracks only MMIO mappings for ikvf_node_revoke(). */
					spin_lock_irqsave(&ikvf_mmio_map_lock, flags);

					if (ikvf_mmio_revoked) {
						err = -ENODEV;
					} else {
						list_add(&vdata->mmio_node, &ikvf_mmio_map_list);
					}

					spin_unlock_irqrestore(&ikvf_mmio_map_lock, flags);
				}
			}
		}
	} else {
		/* Maps DMA-coherent RAM via base addresses and page displacement. */
		err = ikvf_pmem_mmap_vma(vma, (u64)pending.physical, map_bytes);
	}

	/* Releases driver mapping ownership exactly once if mapping failed. */
	if (err != 0) {
		if (vdata->release != NULL)
			vdata->release(vdata->owner);
		kfree(vdata);
		return err;
	}

	/* Transfers VMA ownership to vm_ops only after every fallible step passed. */
	vma->vm_private_data = vdata;
	vma->vm_ops = &ikvf_vm_ops;

	/* Succeeded: VMA owns one mapping reference released on final close. */
	return 0;
}

/* Increments the VMA owner reference count when munmap() splits a VMA. */
static void
ikvf_vma_open(
	struct vm_area_struct *vma)
{
	struct ikvf_vma_data *vdata;

	vdata = vma->vm_private_data;
	if (vdata != NULL)
		refcount_inc(&vdata->refs);
}

/* Drops one VMA fragment reference and invokes driver release on the final close. */
static void
ikvf_vma_close(
	struct vm_area_struct *vma)
{
	struct ikvf_vma_data *vdata;
	unsigned long flags;
	bool last;

	vdata = vma->vm_private_data;
	if (vdata == NULL)
		return;

	last = refcount_dec_and_test(&vdata->refs);
	if (!last)
		return;

	/* Detaches from the MMIO revocation list before freeing vdata. */
	if (vdata->is_mmio) {
		spin_lock_irqsave(&ikvf_mmio_map_lock, flags);

		if (!list_empty(&vdata->mmio_node))
			list_del_init(&vdata->mmio_node);

		spin_unlock_irqrestore(&ikvf_mmio_map_lock, flags);
	}

	/* Runs the mirrored mapping release callback exactly once. */
	if (vdata->release != NULL)
		vdata->release(vdata->owner);

	kfree(vdata);
}
