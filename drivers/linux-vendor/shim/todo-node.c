/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Placeholder character-device, credential, user-copy, handle, poll, VM
 * device mapping, and physical-memory entry points.
 *
 * Replaced in full by the node and memory implementation without touching
 * exports.c or ikvf-abi.h.
 */

#include <linux/bug.h>
#include <linux/errno.h>
#include <linux/fcntl.h>
#include <linux/poll.h>

#include "ikvf-abi.h"

/*
 * Placeholder character-device registration.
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

	(void)name;
	(void)rdev;
	(void)ops;
	(void)data;
	(void)finalizer;
	(void)result;

	/* Reports unsupported while device nodes are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder character-device unregistration.
 */
int
ikvf_cdev_unregister(
	struct ikvf_cdev *device)
{
	(void)device;

	/* Reports unsupported while device nodes are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder character-device reference release.
 */
void
ikvf_cdev_release(
	struct ikvf_cdev *device)
{
	(void)device;

	/* Warns once if unimplemented cdev release is reached. */
	WARN_ONCE(1, "ikvf: cdev_release is not implemented\n");
}

/*
 * Placeholder per-open file private pointer lookup.
 */
void *
ikvf_cdev_file_private(
	const struct ikvf_file *file)
{
	(void)file;

	/* Reports no private data while device nodes are stubbed. */
	return NULL;
}

/*
 * Placeholder per-open file private pointer setter.
 */
void
ikvf_cdev_file_set_private(
	struct ikvf_file *file,
	void *data)
{
	(void)file;
	(void)data;

	/* Warns once if unimplemented private setter is reached. */
	WARN_ONCE(1, "ikvf: cdev_file_set_private is not implemented\n");
}

/*
 * Placeholder open file status-flags query.
 */
int
ikvf_cdev_file_status_flags(
	const struct ikvf_file *file)
{
	(void)file;

	/* Reports unsupported while device nodes are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder open access permission check.
 */
int
ikvf_cdev_caller_access(
	const struct ikvf_file *file,
	ikvf_u32 *caller_euid)
{
	(void)file;
	(void)caller_euid;

	/* Reports unsupported while device nodes are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder superuser check; denies privilege until implemented.
 */
int
ikvf_kern_caller_is_superuser(void)
{
	/* Reports unprivileged while credential checks are stubbed. */
	return 0;
}

/*
 * Placeholder copy from user space; reports EFAULT.
 */
int
ikvf_copyin(
	ikvf_uptr source,
	void *destination,
	ikvf_size size)
{
	(void)source;
	(void)destination;
	(void)size;

	/* Refuses user-memory copy while uaccess is stubbed. */
	return EFAULT;
}

/*
 * Placeholder copy to user space; reports EFAULT.
 */
int
ikvf_copyout(
	const void *source,
	ikvf_uptr destination,
	ikvf_size size)
{
	(void)source;
	(void)destination;
	(void)size;

	/* Refuses user-memory copy while uaccess is stubbed. */
	return EFAULT;
}

/*
 * Placeholder exported handle creation.
 */
int
ikvf_handle_create(
	ikvf_u32 type,
	const struct ikvf_kernel_handle_ops *ops,
	void *object,
	struct ikvf_kernel_handle **result)
{
	(void)type;
	(void)ops;
	(void)object;
	(void)result;

	/* Reports unsupported while handles are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder handle reference increment.
 */
void
ikvf_handle_get(
	struct ikvf_kernel_handle *handle)
{
	(void)handle;

	/* Warns once if unimplemented handle_get is reached. */
	WARN_ONCE(1, "ikvf: handle_get is not implemented\n");
}

/*
 * Placeholder handle reference decrement.
 */
void
ikvf_handle_put(
	struct ikvf_kernel_handle *handle)
{
	(void)handle;

	/* Warns once if unimplemented handle_put is reached. */
	WARN_ONCE(1, "ikvf: handle_put is not implemented\n");
}

/*
 * Placeholder descriptor-to-handle lookup.
 */
struct ikvf_kernel_handle *
ikvf_handle_fd_get(
	int descriptor,
	ikvf_u32 expected_type)
{
	(void)descriptor;
	(void)expected_type;

	/* Reports no matching handle while handles are stubbed. */
	return NULL;
}

/*
 * Placeholder descriptor installation; returns negative -EOPNOTSUPP.
 */
int
ikvf_handle_fd_install(
	struct ikvf_kernel_handle *handle,
	int flags,
	int (*publish)(void *context, int descriptor),
	void *context)
{
	(void)handle;
	(void)flags;
	(void)publish;
	(void)context;

	/* Reports negative errno per the handle_fd_install() contract. */
	return -EOPNOTSUPP;
}

/*
 * Placeholder global poll wakeup.
 */
void
ikvf_poll_notify(void)
{
	/* Warns once if unimplemented poll notification is reached. */
	WARN_ONCE(1, "ikvf: poll_notify is not implemented\n");
}

/*
 * Placeholder object-targeted poll wakeup.
 */
void
ikvf_poll_notify_object(
	const void *object)
{
	(void)object;

	/* Warns once if unimplemented object poll notification is reached. */
	WARN_ONCE(1, "ikvf: poll_notify_object is not implemented\n");
}

/*
 * Placeholder poll object subscription.
 */
void
ikvf_poll_wait_object(
	const void *object)
{
	(void)object;

	/* Warns once if unimplemented poll registration is reached. */
	WARN_ONCE(1, "ikvf: poll_wait_object is not implemented\n");
}

/*
 * Placeholder device mapping descriptor creation.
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
	(void)file;
	(void)physical;
	(void)address;
	(void)bytes;
	(void)attributes;
	(void)max_prot;
	(void)release;
	(void)owner;
	(void)result;

	/* Reports unsupported while device mappings are stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder contiguous physical memory allocation.
 */
int
ikvf_kern_pmem_alloc_limited(
	ikvf_size size,
	ikvf_size alignment,
	ikvf_u64 max_address,
	ikvf_size boundary,
	struct ikvf_kern_pmem *run)
{
	(void)size;
	(void)alignment;
	(void)max_address;
	(void)boundary;
	(void)run;

	/* Reports unsupported while physical memory allocation is stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder physical memory release.
 */
int
ikvf_kern_pmem_free(
	struct ikvf_kern_pmem *run)
{
	(void)run;

	/* Reports unsupported while physical memory release is stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder physical-to-kernel address translation.
 */
void *
ikvf_kern_pmem_to_kernel(
	ikvf_uptr address)
{
	(void)address;

	/* Reports no kernel mapping while physical memory is stubbed. */
	return NULL;
}

/*
 * Placeholder uncached physical memory mapping.
 */
int
ikvf_kern_pmem_map_uncached(
	const struct ikvf_kern_pmem *run,
	void **mapped)
{
	(void)run;
	(void)mapped;

	/* Reports unsupported while physical memory mapping is stubbed. */
	return EOPNOTSUPP;
}

/*
 * Placeholder uncached physical memory unmapping.
 */
int
ikvf_kern_pmem_unmap_uncached(
	void *mapped,
	ikvf_size size)
{
	(void)mapped;
	(void)size;

	/* Reports unsupported while physical memory unmapping is stubbed. */
	return EOPNOTSUPP;
}

/*
 * Reports zero live physical memory allocations while pmem is stubbed.
 */
unsigned long
ikvf_pmem_live(void)
{
	/* No physical allocations can be made by the stub layer. */
	return 0UL;
}
