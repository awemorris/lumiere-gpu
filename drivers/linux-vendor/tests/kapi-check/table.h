/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Master table of kapi constants, structure fields, and function signatures
 * checked identically against upstream zedBSD headers and local kapi/ headers.
 *
 * Intentionally excluded from this table:
 * - errno values, O_* open flags, POLL* masks, and ioctl request numbers:
 *   the Linux port deliberately compiles the mirrored sources with Linux
 *   values (KERN_UAPI_HOST_LIBC) rather than zedBSD native numbers.
 * - Internal layouts of opaque synchronization and task structures
 *   (struct spinlock, struct mutex, struct wait_queue, struct thread,
 *   struct file, struct cdev, struct vm_device_mapping): their backing
 *   representations belong to the Linux kernel and are intentionally
 *   different from zedBSD's internal definitions.
 */

/* Constants whose exact values must match upstream. */
KAPI_CONST(KERN_PAGE_SIZE, 4096U)
KAPI_CONST(KERN_PROT_READ, 1U)
KAPI_CONST(KERN_PROT_WRITE, 2U)
KAPI_CONST(KERN_PROT_EXEC, 4U)
KAPI_CONST(KERN_DEVICE_UNCACHED, 0U)
KAPI_CONST(SCHED_PRIORITY_DEFAULT, 8)
KAPI_CONST(WAITQ_INTERRUPTIBLE, 0x0001U)
KAPI_CONST(VM_DEVICE_MMIO, 1U)
KAPI_CONST(VM_DEVICE_UNCACHED_RAM, 2U)
KAPI_CONST(VM_DEVICE_WRITE_COMBINE, 4U)
KAPI_CONST(VM_DEVICE_NO_FORK, 8U)
KAPI_CONST(KERNEL_HANDLE_DRIVER, 1U)
KAPI_CONST(LOCK_RANK_DEVICE, 125)
KAPI_CONST(KERN_DESKTOP_BALANCER_GPU_SUBMIT, 1U)
KAPI_CONST(KERN_DESKTOP_BALANCER_GPU_PRESENT, 2U)

/* Structure members shared directly between driver code and the shim. */
KAPI_FIELD(struct cdev_ops, open, int (*)(struct file *))
KAPI_FIELD(struct cdev_ops, close, int (*)(struct file *))
KAPI_FIELD(struct cdev_ops, ioctl, int (*)(struct file *, unsigned long, uintptr_t))
KAPI_FIELD(struct cdev_ops, poll, int (*)(struct file *, short, short *))
KAPI_FIELD(struct cdev_ops, mmap, int (*)(struct file *, off_t, size_t, uint32_t, struct vm_device_mapping **))

KAPI_FIELD(struct kernel_handle_ops, release, void (*)(void *))
KAPI_FIELD(struct kernel_handle_ops, poll, int (*)(void *, short, short *))

KAPI_FIELD(struct kernel_handle, refcnt, refcount_t)
KAPI_FIELD(struct kernel_handle, type, uint32_t)
KAPI_FIELD(struct kernel_handle, ops, const struct kernel_handle_ops *)
KAPI_FIELD(struct kernel_handle, object, void *)

KAPI_FIELD(struct kern_pmem, paddr, kern_physaddr_t)
KAPI_FIELD(struct kern_pmem, size, size_t)

KAPI_FIELD(struct kern_boot_framebuffer, physical_base, uint64_t)
KAPI_FIELD(struct kern_boot_framebuffer, size, uint64_t)
KAPI_FIELD(struct kern_boot_framebuffer, width, uint32_t)
KAPI_FIELD(struct kern_boot_framebuffer, height, uint32_t)
KAPI_FIELD(struct kern_boot_framebuffer, pitch, uint32_t)
KAPI_FIELD(struct kern_boot_framebuffer, format, uint32_t)

KAPI_FIELD(struct kern_text_range, physical, uint64_t)
KAPI_FIELD(struct kern_text_range, bytes, uint64_t)

/* String runtime functions. */
KAPI_FUNC(kern_memcpy, void *(void *, const void *, size_t))
KAPI_FUNC(kern_memmove, void *(void *, const void *, size_t))
KAPI_FUNC(kern_memset, void *(void *, int, size_t))
KAPI_FUNC(kern_memcmp, int(const void *, const void *, size_t))
KAPI_FUNC(kern_strlen, size_t(const char *))
KAPI_FUNC(kern_snprintf, int(char *, size_t, const char *, ...))

/* Heap allocation functions. */
KAPI_FUNC(kern_malloc, void *(size_t))
KAPI_FUNC(kern_calloc, void *(size_t, size_t))
KAPI_FUNC(kern_free, void(void *))

/* Logging function. */
KAPI_FUNC(kern_logf, void(const char *, ...))

/* Clock functions. */
KAPI_FUNC(clock_ticks, uint64_t(void))
KAPI_FUNC(kern_ms_to_ticks, uint64_t(uint64_t))
KAPI_FUNC(kern_ns_to_ticks, uint64_t(uint64_t))
KAPI_FUNC(kern_ticks_to_ms, uint64_t(uint64_t))
KAPI_FUNC(kern_ticks_to_ns, uint64_t(uint64_t))
KAPI_FUNC(kern_rtc_read_counter, bool(uint64_t *, uint64_t *))

/* MMIO and barrier functions. */
KAPI_FUNC(kern_mmio_read32, uint32_t(const volatile void *))
KAPI_FUNC(kern_mmio_write32, void(volatile void *, uint32_t))
KAPI_FUNC(kern_io_read_barrier, void(void))
KAPI_FUNC(kern_io_write_barrier, void(void))

/* Lock functions. */
KAPI_FUNC(spin_init, void(struct spinlock *, enum lock_rank, const char *))
KAPI_FUNC(spin_lock_irqsave, unsigned long(struct spinlock *))
KAPI_FUNC(spin_unlock_irqrestore, void(struct spinlock *, unsigned long))
KAPI_FUNC(mutex_init, int(struct mutex *, enum lock_rank, const char *))
KAPI_FUNC(mutex_lock, void(struct mutex *))
KAPI_FUNC(mutex_trylock, int(struct mutex *))
KAPI_FUNC(mutex_unlock, void(struct mutex *))

/* Atomic and reference-count inline functions. */
KAPI_FUNC(atomic_try_acquire_zero, int(atomic_uint_t *))
KAPI_FUNC(atomic_load_acquire, unsigned(const atomic_uint_t *))
KAPI_FUNC(atomic_store_release, void(atomic_uint_t *, unsigned))
KAPI_FUNC(atomic_raw_load_acquire, unsigned(const volatile unsigned *))
KAPI_FUNC(atomic_raw_fetch_add_relaxed, unsigned(volatile unsigned *, unsigned))
KAPI_FUNC(atomic_raw_fetch_add_release, unsigned(volatile unsigned *, unsigned))
KAPI_FUNC(refcount_init, void(refcount_t *, unsigned))
KAPI_FUNC(refcount_load, unsigned(const refcount_t *))
KAPI_FUNC(refcount_tryget, int(refcount_t *))
KAPI_FUNC(refcount_get, void(refcount_t *))
KAPI_FUNC(refcount_put, int(refcount_t *))

/* Wait queue and thread functions. */
KAPI_FUNC(waitq_init, void(struct wait_queue *, const char *))
KAPI_FUNC(waitq_sequence, uint64_t(const struct wait_queue *))
KAPI_FUNC(waitq_sleep, int(struct wait_queue *, struct spinlock *, uint64_t, uint64_t, unsigned))
KAPI_FUNC(waitq_wake_all, void(struct wait_queue *))
KAPI_FUNC(kern_thread_sleep_until, void(uint64_t))
KAPI_FUNC(syscall_restart_deadline_after, int(uint64_t, uint64_t *))
KAPI_FUNC(kthread_create, int(void (*)(void *), void *, int, struct thread **))
KAPI_FUNC(thread_start, void(struct thread *))
KAPI_FUNC(thread_wait, int(struct thread *, int *))
KAPI_FUNC(kern_thread_start_detached, void(struct thread *))
KAPI_FUNC(thread_current, struct thread *(void))
KAPI_FUNC(kern_thread_pid, pid_t(const struct thread *))
KAPI_FUNC(kern_thread_tid, tid_t(const struct thread *))

/* Character device, credential, user copy, handle, poll, and VM functions. */
KAPI_FUNC(cdev_register_managed, int(const char *, dev_t, const struct cdev_ops *, void *, cdev_finalizer_t, struct cdev **))
KAPI_FUNC(cdev_unregister, int(struct cdev *))
KAPI_FUNC(cdev_release, void(struct cdev *))
KAPI_FUNC(cdev_file_private, void *(const struct file *))
KAPI_FUNC(cdev_file_set_private, void(struct file *, void *))
KAPI_FUNC(cdev_file_status_flags, int(const struct file *))
KAPI_FUNC(cdev_caller_access, int(const struct file *, uid_t *))
KAPI_FUNC(kern_caller_is_superuser, int(void))
KAPI_FUNC(copyin, int(uintptr_t, void *, size_t))
KAPI_FUNC(copyout, int(const void *, uintptr_t, size_t))
KAPI_FUNC(handle_create, int(uint32_t, const struct kernel_handle_ops *, void *, struct kernel_handle **))
KAPI_FUNC(handle_get, void(struct kernel_handle *))
KAPI_FUNC(handle_put, void(struct kernel_handle *))
KAPI_FUNC(handle_fd_get, struct kernel_handle *(int, uint32_t))
KAPI_FUNC(handle_fd_install, int(struct kernel_handle *, int, int (*)(void *, int), void *))
KAPI_FUNC(poll_notify, void(void))
KAPI_FUNC(poll_notify_object, void(const void *))
KAPI_FUNC(poll_wait_object, void(const void *))
KAPI_FUNC(vm_device_create, int(struct file *, uint64_t, void *, size_t, uint32_t, uint32_t, void (*)(void *), void *, struct vm_device_mapping **))

/* Console and display handover functions. */
KAPI_FUNC(kern_boot_framebuffer, int(const char *, struct kern_boot_framebuffer *))
KAPI_FUNC(kern_text_surface_same, int(const struct kern_boot_framebuffer *, const struct kern_boot_framebuffer *))
KAPI_FUNC(kern_text_end, int(const struct kern_text_range *, unsigned))
KAPI_FUNC(kern_text_leave, int(const struct kern_text_range *, unsigned))
KAPI_FUNC(kern_text_restart, int(const struct kern_boot_framebuffer *))
KAPI_FUNC(kern_text_progress_end, void(void))
KAPI_FUNC(kern_text_set_return, void(int (*)(void)))
KAPI_FUNC(tty_console_input_hold, void(void))
KAPI_FUNC(tty_console_input_unhold, void(void))

/* Physical memory functions. */
KAPI_FUNC(kern_pmem_alloc_limited, int(size_t, size_t, uint64_t, size_t, struct kern_pmem *))
KAPI_FUNC(kern_pmem_free, int(struct kern_pmem *))
KAPI_FUNC(kern_pmem_to_kernel, void *(kern_physaddr_t))
KAPI_FUNC(kern_pmem_map_uncached, int(const struct kern_pmem *, void **))
KAPI_FUNC(kern_pmem_unmap_uncached, int(void *, size_t))

/* Desktop balancer notification stub. */
KAPI_FUNC(kern_desktop_balancer_note_gpu, void(uint32_t))
