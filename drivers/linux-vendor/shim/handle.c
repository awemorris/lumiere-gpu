/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Typed kernel handles and descriptor installation backed by dma-buf for
 * exported image and allocation capabilities and anonymous inodes for fences.
 */

#include <linux/anon_inodes.h>
#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/dma-buf.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/fcntl.h>
#include <linux/file.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include <linux/version.h>

#include "ikvf-abi.h"
#include "internal.h"

#if LINUX_VERSION_CODE >= KERNEL_VERSION(6, 13, 0)
MODULE_IMPORT_NS("DMA_BUF");
#else
MODULE_IMPORT_NS(DMA_BUF);
#endif

/*
 * Internal wrapper embedding the public ikvf_kernel_handle at offset zero
 * alongside the backend owner module reference captured at handle creation.
 *
 * Storing the owner per handle ensures ikvf_handle_put() always drops the
 * reference on the exact backend module even after device withdrawal.
 */
struct ikvf_handle_record {
	struct ikvf_kernel_handle base;
	struct module *owner;
};

static int ikvf_dmabuf_attach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment);
static struct sg_table *ikvf_dmabuf_map(struct dma_buf_attachment *attachment, enum dma_data_direction dir);
static void ikvf_dmabuf_unmap(struct dma_buf_attachment *attachment, struct sg_table *sgt, enum dma_data_direction dir);
static void ikvf_dmabuf_release(struct dma_buf *dmabuf);
static int ikvf_fence_release(struct inode *inode, struct file *linux_file);
static __poll_t ikvf_fence_poll(struct file *linux_file, poll_table *wait);

#ifdef IKVF_TESTS
/* One-shot fault injector armed by ikvf_test_arm_handle_file_failure(). */
static atomic_t ikvf_handle_fail_next_file = ATOMIC_INIT(0);
#endif

/*
 * dma-buf operation table for exported image and buffer capabilities.
 * Cross-driver attach is rejected with -EOPNOTSUPP and user mmap is omitted.
 */
static const struct dma_buf_ops ikvf_dmabuf_ops = {
	.attach = ikvf_dmabuf_attach,
	.map_dma_buf = ikvf_dmabuf_map,
	.unmap_dma_buf = ikvf_dmabuf_unmap,
	.release = ikvf_dmabuf_release,
};

/*
 * Anonymous-inode file operations for exported GPU fence descriptors.
 * Supplying .poll prevents Linux DEFAULT_POLLMASK from reporting pending
 * fences as permanently readable.
 */
static const struct file_operations ikvf_fence_fops = {
	.owner = THIS_MODULE,
	.release = ikvf_fence_release,
	.poll = ikvf_fence_poll,
	.llseek = noop_llseek,
};

/*
 * Allocates a typed kernel handle and pins the currently active backend owner
 * module until the final ikvf_handle_put() completes.
 */
int
ikvf_handle_create(
	ikvf_u32 type,
	const struct ikvf_kernel_handle_ops *ops,
	void *object,
	struct ikvf_kernel_handle **result)
{
	struct ikvf_handle_record *record;
	struct module *owner;

	BUILD_BUG_ON(offsetof(struct ikvf_handle_record, base) != 0);

	/* Rejects missing outputs, zero types, or missing release callbacks. */
	if (result == NULL)
		return EINVAL;

	*result = NULL;
	if (type == 0U || ops == NULL || ops->release == NULL)
		return EINVAL;

	/* Pins the owning backend module; fails once withdrawn or absent. */
	owner = ikvf_driver_get_owner();
	if (owner == NULL)
		return ENODEV;

	/* Allocates the wrapper record without invoking the OOM killer. */
	record = kzalloc(sizeof(*record),
			 GFP_KERNEL | __GFP_NOWARN | __GFP_RETRY_MAYFAIL);
	if (record == NULL) {
		module_put(owner);
		return ENOMEM;
	}

	/* Initializes handle fields and transfers one reference to the caller. */
	ikvf_refcount_init(&record->base.refcnt, 1U);
	record->base.type = type;
	record->base.ops = ops;
	record->base.object = object;
	record->owner = owner;
	*result = &record->base;

	/* Succeeded: caller owns one handle reference pinning owner. */
	return 0;
}

/*
 * Increments the reference count of handle.
 */
void
ikvf_handle_get(
	struct ikvf_kernel_handle *handle)
{
	/* Ignores a missing handle. */
	if (handle == NULL)
		return;

	/* Retains one additional reference using saturating refcount semantics. */
	ikvf_refcount_get(&handle->refcnt);
}

/*
 * Decrements the reference count of handle and destroys its payload, record,
 * and recorded backend owner reference on the final put.
 */
void
ikvf_handle_put(
	struct ikvf_kernel_handle *handle)
{
	struct ikvf_handle_record *record;
	struct module *owner;
	void (*release_fn)(void *);
	void *object;
	int last;

	/* Ignores a missing handle. */
	if (handle == NULL)
		return;

	/* Releases payload only when the final reference drops. */
	last = ikvf_refcount_put(&handle->refcnt);
	if (last == 0)
		return;

	/* Snapshots fields before invoking the backend release callback. */
	record = container_of(handle, struct ikvf_handle_record, base);
	owner = record->owner;
	release_fn = handle->ops->release;
	object = handle->object;

	/* Runs payload release while owner text is still pinned, then frees record. */
	release_fn(object);
	kfree(record);

	/* Drops the backend module reference strictly after backend text returned. */
	if (owner != NULL)
		module_put(owner);
}

/*
 * Resolves a current-process file descriptor into a referenced kernel handle
 * matching expected_type, or returns NULL for foreign or mismatched fds.
 */
struct ikvf_kernel_handle *
ikvf_handle_fd_get(
	int descriptor,
	ikvf_u32 expected_type)
{
	struct file *linux_file;
	struct dma_buf *dmabuf;
	struct ikvf_kernel_handle *handle;

	/* Rejects invalid descriptor numbers or zero type tags. */
	if (descriptor < 0 || expected_type == 0U)
		return NULL;

	/* Checks anonymous-inode fence descriptors first via fget(). */
	linux_file = fget((unsigned int)descriptor);
	if (linux_file == NULL)
		return NULL;

	if (linux_file->f_op == &ikvf_fence_fops) {
		handle = linux_file->private_data;
		if (handle != NULL && handle->type == expected_type)
			ikvf_handle_get(handle);
		else
			handle = NULL;

		fput(linux_file);
		return handle;
	}

	fput(linux_file);

	/* Checks dma-buf descriptors backed by our own dma_buf_ops table. */
	dmabuf = dma_buf_get(descriptor);
	if (IS_ERR(dmabuf))
		return NULL;

	handle = NULL;
	if (dmabuf->ops == &ikvf_dmabuf_ops) {
		handle = dmabuf->priv;
		if (handle != NULL && handle->type == expected_type)
			ikvf_handle_get(handle);
		else
			handle = NULL;
	}

	dma_buf_put(dmabuf);

	/* Reports mismatch when descriptor is not one of our typed handles. */
	if (handle == NULL)
		return NULL;

	/* Succeeded: caller holds one strong reference on handle. */
	return handle;
}

/*
 * Reserves a descriptor, publishes its number to user space, creates either a
 * dma-buf (image/allocation export) or anonymous inode (fence), installs the
 * file, and transfers the caller's handle reference on success.
 *
 * Returns the installed fd (>= 0) on success, or negative Linux errno while
 * leaving the caller's original reference intact.
 */
int
ikvf_handle_fd_install(
	struct ikvf_kernel_handle *handle,
	int flags,
	int (*publish)(void *context, int descriptor),
	void *context)
{
	struct ikvf_call *call;
	struct ikvf_ioctl_call *ioctl_rec;
	struct dma_buf_export_info exp_info;
	struct dma_buf *dmabuf;
	struct file *linux_file;
	ikvf_size alloc_bytes;
	unsigned int fd_flags;
	int fd;
	int pub_err;
	int file_flags;
	bool is_dmabuf;

	/* Rejects missing handle/publisher, unsupported O_CLOFORK, or unknown flags. */
	if (handle == NULL || publish == NULL)
		return -EINVAL;

	if ((flags & IKVF_O_CLOFORK) != 0)
		return -EINVAL;

	if ((flags & ~IKVF_O_CLOEXEC) != 0)
		return -EINVAL;

	/* Identifies the enclosing ioctl to choose between dma-buf and fence fd. */
	call = ikvf_call_find(IKVF_CALL_IOCTL);
	if (call == NULL || call->arg == NULL) {
		WARN_ONCE(1, "ikvf: handle_fd_install called outside ioctl context\n");
		return -EOPNOTSUPP;
	}

	ioctl_rec = (struct ikvf_ioctl_call *)call->arg;
	if (ioctl_rec->command == IKVF_IOCTL_GPU_RESOURCE_EXPORT ||
	    ioctl_rec->command == IKVF_IOCTL_GPU_ALLOCATION_EXPORT) {
		is_dmabuf = true;
	} else if (ioctl_rec->command == IKVF_IOCTL_GPU_FENCE_CREATE ||
		   ioctl_rec->command == IKVF_IOCTL_GPU_DISPLAY_FENCE) {
		is_dmabuf = false;
	} else {
		WARN_ONCE(1, "ikvf: handle_fd_install from unexpected ioctl 0x%x\n",
			  (unsigned int)ioctl_rec->command);
		return -EOPNOTSUPP;
	}

	/* Reserves a free descriptor slot with the requested close-on-exec policy. */
	fd_flags = 0U;
	if ((flags & IKVF_O_CLOEXEC) != 0)
		fd_flags = O_CLOEXEC;

	fd = get_unused_fd_flags(fd_flags);
	if (fd < 0)
		return fd;

	/* Runs publish() while copyout() captures any export allocation size. */
	ioctl_rec->in_publish = true;
	ioctl_rec->copyout_count = 0U;
	ioctl_rec->reply_bytes = 0U;
	pub_err = publish(context, fd);
	ioctl_rec->in_publish = false;

	if (pub_err != 0) {
		put_unused_fd((unsigned int)fd);
		return -pub_err;
	}

	/* Verifies that a dma-buf export captured a valid non-zero allocation size. */
	alloc_bytes = 0U;
	if (is_dmabuf) {
		if (ioctl_rec->copyout_count != 1U || ioctl_rec->reply_bytes == 0U) {
			put_unused_fd((unsigned int)fd);
			return -EIO;
		}
		alloc_bytes = ioctl_rec->reply_bytes;
	}

	/* Takes the file's own reference so failure unwinds cleanly without losing caller's ref. */
	ikvf_handle_get(handle);

#ifdef IKVF_TESTS
	/* Simulates a post-publish file creation failure once when armed by test. */
	if (atomic_cmpxchg(&ikvf_handle_fail_next_file, 1, 0) == 1) {
		ikvf_handle_put(handle);
		put_unused_fd((unsigned int)fd);
		return -ENOMEM;
	}
#endif

	/* Creates either a dma-buf file or an anonymous-inode fence file. */
	if (is_dmabuf) {
		memset(&exp_info, 0, sizeof(exp_info));
		exp_info.exp_name = "ikvf";
		exp_info.owner = THIS_MODULE;
		exp_info.ops = &ikvf_dmabuf_ops;
		exp_info.size = (size_t)alloc_bytes;
		exp_info.flags = O_RDWR | O_CLOEXEC;
		exp_info.resv = NULL;
		exp_info.priv = handle;

		dmabuf = dma_buf_export(&exp_info);
		if (IS_ERR(dmabuf)) {
			ikvf_handle_put(handle);
			put_unused_fd((unsigned int)fd);
			return (int)PTR_ERR(dmabuf);
		}
		linux_file = dmabuf->file;
	} else {
		file_flags = O_RDWR;
		if ((flags & IKVF_O_CLOEXEC) != 0)
			file_flags |= O_CLOEXEC;

		linux_file = anon_inode_getfile("ikvf-fence",
						&ikvf_fence_fops,
						handle,
						file_flags);
		if (IS_ERR(linux_file)) {
			ikvf_handle_put(handle);
			put_unused_fd((unsigned int)fd);
			return (int)PTR_ERR(linux_file);
		}
	}

	/* Commits the file to the reserved descriptor and drops the caller's ref. */
	fd_install((unsigned int)fd, linux_file);
	ikvf_handle_put(handle);

	/* Succeeded: descriptor owns the transferred handle reference. */
	return fd;
}

#ifdef IKVF_TESTS
/*
 * Arms a single post-publish file creation failure inside
 * ikvf_handle_fd_install() for leak verification in test builds only.
 */
void
ikvf_test_arm_handle_file_failure(void)
{
	/* Arms the one-shot failure trigger. */
	atomic_set(&ikvf_handle_fail_next_file, 1);
}
EXPORT_SYMBOL_GPL(ikvf_test_arm_handle_file_failure);
#endif

/* Refuses cross-driver dma-buf attachment until buffer sharing support is added. */
static int
ikvf_dmabuf_attach(
	struct dma_buf *dmabuf,
	struct dma_buf_attachment *attachment)
{
	(void)dmabuf;
	(void)attachment;

	/* Attachment is not supported for internal capability dma-bufs yet. */
	return -EOPNOTSUPP;
}

/* Required non-NULL callback for dma_buf_export(); unreachable while attach refuses. */
static struct sg_table *
ikvf_dmabuf_map(
	struct dma_buf_attachment *attachment,
	enum dma_data_direction dir)
{
	(void)attachment;
	(void)dir;

	/* Mapping is unreachable while attach returns -EOPNOTSUPP. */
	return ERR_PTR(-EOPNOTSUPP);
}

/* Required non-NULL callback for dma_buf_export(); unreachable while attach refuses. */
static void
ikvf_dmabuf_unmap(
	struct dma_buf_attachment *attachment,
	struct sg_table *sgt,
	enum dma_data_direction dir)
{
	(void)attachment;
	(void)sgt;
	(void)dir;
}

/* Drops the kernel handle reference owned by an exported dma-buf. */
static void
ikvf_dmabuf_release(
	struct dma_buf *dmabuf)
{
	struct ikvf_kernel_handle *handle;

	handle = dmabuf->priv;
	if (handle != NULL)
		ikvf_handle_put(handle);
}

/* Drops the kernel handle reference owned by an anonymous-inode fence file. */
static int
ikvf_fence_release(
	struct inode *inode,
	struct file *linux_file)
{
	struct ikvf_kernel_handle *handle;

	(void)inode;

	handle = linux_file->private_data;
	linux_file->private_data = NULL;
	if (handle != NULL)
		ikvf_handle_put(handle);

	/* Succeeded: fence descriptor released its handle reference. */
	return 0;
}

/* Polls an exported fence descriptor through the shared poll dispatcher. */
static __poll_t
ikvf_fence_poll(
	struct file *linux_file,
	poll_table *wait)
{
	struct ikvf_kernel_handle *handle;
	__poll_t mask;

	handle = linux_file->private_data;
	if (handle == NULL || handle->ops == NULL || handle->ops->poll == NULL)
		return 0;

	/* Uses the shared poll dispatch helper for object-bucket wakeup and masking. */
	mask = ikvf_poll_dispatch(linux_file, wait, handle->ops->poll, handle->object);

	/* Reports fence readiness mask. */
	return mask;
}
