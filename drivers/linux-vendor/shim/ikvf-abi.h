/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Shared ABI between the mirrored driver world and the Linux shim world.
 *
 * Every shared structure, constant, and kapi prototype lives in this single
 * header so both worlds compile against identical layouts and signatures.
 */

#ifndef IKVF_SHIM_ABI_H
#define IKVF_SHIM_ABI_H

#if !defined(__SIZEOF_POINTER__) || __SIZEOF_POINTER__ != 8
#error "ikvf requires a 64-bit target"
#endif

#ifdef IKVF_WORLD_ZED
#define IKVF_TAG(name)	name
#else
#define IKVF_TAG(name)	ikvf_##name
#endif

typedef __INT32_TYPE__ ikvf_s32;
typedef __UINT32_TYPE__ ikvf_u32;
typedef __INT64_TYPE__ ikvf_s64;
typedef __UINT64_TYPE__ ikvf_u64;
typedef __SIZE_TYPE__ ikvf_size;
typedef __PTRDIFF_TYPE__ ikvf_ssize;
typedef __UINTPTR_TYPE__ ikvf_uptr;
typedef _Bool ikvf_bool;

/* Opaque lock and wait-queue storage sizes in unsigned-long words. */
#define IKVF_SPINLOCK_WORDS		16U
#define IKVF_MUTEX_WORDS		32U
#define IKVF_WAITQ_WORDS		24U

/* Hardware page geometry and memory protection flags. */
#define IKVF_PAGE_SIZE			4096U
#define IKVF_KERN_PROT_READ		1U
#define IKVF_KERN_PROT_WRITE		2U
#define IKVF_KERN_PROT_EXEC		4U
#define IKVF_KERN_DEVICE_UNCACHED	0U

/* Scheduler priority, wait queue, handle, and device-mapping constants. */
#define IKVF_SCHED_PRIORITY_DEFAULT	8
#define IKVF_WAITQ_INTERRUPTIBLE	0x0001U
#define IKVF_KERNEL_HANDLE_DRIVER	1U
#define IKVF_VM_DEVICE_MMIO		1U
#define IKVF_VM_DEVICE_UNCACHED_RAM	2U
#define IKVF_VM_DEVICE_WRITE_COMBINE	4U
#define IKVF_VM_DEVICE_NO_FORK		8U

/* Desktop balancer notification kinds. */
#define IKVF_DESKTOP_BALANCER_GPU_SUBMIT	1U
#define IKVF_DESKTOP_BALANCER_GPU_PRESENT	2U

/* Open status flags matching Linux asm-generic values, plus O_CLOFORK. */
#define IKVF_O_RDONLY			00000000
#define IKVF_O_WRONLY			00000001
#define IKVF_O_RDWR			00000002
#define IKVF_O_ACCMODE			00000003
#define IKVF_O_NONBLOCK			00004000
#define IKVF_O_CLOEXEC			02000000
#define IKVF_O_CLOFORK			0x40000000

/* Poll event bits matching Linux asm-generic values. */
#define IKVF_POLLIN			0x0001
#define IKVF_POLLPRI			0x0002
#define IKVF_POLLOUT			0x0004
#define IKVF_POLLERR			0x0008
#define IKVF_POLLHUP			0x0010
#define IKVF_POLLNVAL			0x0020
#define IKVF_POLLRDNORM			0x0040

/* Lock rank values passed by mirrored drivers at lock initialization. */
enum IKVF_TAG(lock_rank) {
	IKVF_LOCK_RANK_DEVICE = 125
};

/* Forward declarations of opaque objects owned by the shim world. */
struct IKVF_TAG(thread);
struct IKVF_TAG(file);
struct IKVF_TAG(cdev);
struct IKVF_TAG(vm_device_mapping);

/* Finalizer invoked after the last reference to a character device drops. */
typedef void (*ikvf_cdev_finalizer_t)(void *);

/*
 * Atomic unsigned word shared across the mirrored driver layer.
 */
struct IKVF_TAG(atomic_uint) {
	unsigned value;
};

typedef struct IKVF_TAG(atomic_uint) ikvf_atomic_uint_t;

/*
 * Saturating reference counter shared across the mirrored driver layer.
 */
struct IKVF_TAG(refcount) {
	unsigned value;
};

typedef struct IKVF_TAG(refcount) ikvf_refcount_t;

/*
 * Spinlock storage whose leading array matches static zero-initialization
 * in mirrored sources.  The ready field marks lazy initialization of static
 * instances.
 */
struct IKVF_TAG(spinlock) {
	unsigned long space[IKVF_SPINLOCK_WORDS];
	int rank;
	const char *name;
	unsigned ready;
	unsigned spare;
};

/*
 * Opaque sleeping mutex storage sized for debug and lockdep kernels.
 */
struct IKVF_TAG(mutex) {
	unsigned long space[IKVF_MUTEX_WORDS];
};

/*
 * Opaque wait-queue storage sized for debug and lockdep kernels.
 */
struct IKVF_TAG(wait_queue) {
	unsigned long space[IKVF_WAITQ_WORDS];
};

/*
 * Character-device operation table passed by mirrored drivers.
 */
struct IKVF_TAG(cdev_ops) {
	int (*open)(struct IKVF_TAG(file) *);
	int (*close)(struct IKVF_TAG(file) *);
	int (*ioctl)(struct IKVF_TAG(file) *, unsigned long, ikvf_uptr);
	int (*poll)(struct IKVF_TAG(file) *, short, short *);
	int (*mmap)(struct IKVF_TAG(file) *, ikvf_s64, ikvf_size, ikvf_u32,
		    struct IKVF_TAG(vm_device_mapping) **);
};

/*
 * Operations for a typed kernel handle exported through a file descriptor.
 */
struct IKVF_TAG(kernel_handle_ops) {
	void (*release)(void *object);
	int (*poll)(void *object, short events, short *revents);
};

/*
 * Immutable wrapper for an exported driver object whose lifetime is carried
 * by file descriptors and internal kernel references.
 */
struct IKVF_TAG(kernel_handle) {
	ikvf_refcount_t refcnt;
	ikvf_u32 type;
	const struct IKVF_TAG(kernel_handle_ops) *ops;
	void *object;
};

/*
 * One contiguous DMA-addressable physical memory run owned by a driver.
 */
struct IKVF_TAG(kern_pmem) {
	ikvf_uptr paddr;
	ikvf_size size;
};

/*
 * Description of a firmware-initialized boot framebuffer.
 */
struct IKVF_TAG(kern_boot_framebuffer) {
	ikvf_u64 physical_base;
	ikvf_u64 size;
	ikvf_u32 width;
	ikvf_u32 height;
	ikvf_u32 pitch;
	ikvf_u32 format;
};

/*
 * Physical address range owned by a display device for console handover.
 */
struct IKVF_TAG(kern_text_range) {
	ikvf_u64 physical;
	ikvf_u64 bytes;
};

/* Verify ABI layout identically in both compilation worlds. */
_Static_assert(sizeof(ikvf_atomic_uint_t) == 4, "atomic_uint_t size");
_Static_assert(sizeof(ikvf_refcount_t) == 4, "refcount_t size");

_Static_assert(sizeof(struct IKVF_TAG(spinlock)) == 152, "spinlock size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(spinlock), space) == 0, "spinlock.space");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(spinlock), rank) == 128, "spinlock.rank");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(spinlock), name) == 136, "spinlock.name");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(spinlock), ready) == 144, "spinlock.ready");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(spinlock), spare) == 148, "spinlock.spare");

_Static_assert(sizeof(struct IKVF_TAG(mutex)) == 256, "mutex size");
_Static_assert(sizeof(struct IKVF_TAG(wait_queue)) == 192, "wait_queue size");

_Static_assert(sizeof(struct IKVF_TAG(cdev_ops)) == 40, "cdev_ops size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(cdev_ops), open) == 0, "cdev_ops.open");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(cdev_ops), close) == 8, "cdev_ops.close");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(cdev_ops), ioctl) == 16, "cdev_ops.ioctl");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(cdev_ops), poll) == 24, "cdev_ops.poll");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(cdev_ops), mmap) == 32, "cdev_ops.mmap");

_Static_assert(sizeof(struct IKVF_TAG(kernel_handle_ops)) == 16, "kernel_handle_ops size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kernel_handle_ops), release) == 0, "kernel_handle_ops.release");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kernel_handle_ops), poll) == 8, "kernel_handle_ops.poll");

_Static_assert(sizeof(struct IKVF_TAG(kernel_handle)) == 24, "kernel_handle size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kernel_handle), refcnt) == 0, "kernel_handle.refcnt");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kernel_handle), type) == 4, "kernel_handle.type");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kernel_handle), ops) == 8, "kernel_handle.ops");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kernel_handle), object) == 16, "kernel_handle.object");

_Static_assert(sizeof(struct IKVF_TAG(kern_pmem)) == 16, "kern_pmem size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_pmem), paddr) == 0, "kern_pmem.paddr");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_pmem), size) == 8, "kern_pmem.size");

_Static_assert(sizeof(struct IKVF_TAG(kern_boot_framebuffer)) == 32, "kern_boot_framebuffer size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_boot_framebuffer), physical_base) == 0, "kern_boot_framebuffer.physical_base");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_boot_framebuffer), size) == 8, "kern_boot_framebuffer.size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_boot_framebuffer), width) == 16, "kern_boot_framebuffer.width");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_boot_framebuffer), height) == 20, "kern_boot_framebuffer.height");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_boot_framebuffer), pitch) == 24, "kern_boot_framebuffer.pitch");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_boot_framebuffer), format) == 28, "kern_boot_framebuffer.format");

_Static_assert(sizeof(struct IKVF_TAG(kern_text_range)) == 16, "kern_text_range size");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_text_range), physical) == 0, "kern_text_range.physical");
_Static_assert(__builtin_offsetof(struct IKVF_TAG(kern_text_range), bytes) == 8, "kern_text_range.bytes");

/*
 * String runtime helpers (any context; pure, never sleep).
 */

/* Compares count bytes; returns <0, 0, or >0 like memcmp(). */
int ikvf_kern_memcmp(const void *left, const void *right, ikvf_size count);

/* Returns the byte length of a NUL-terminated string. */
ikvf_size ikvf_kern_strlen(const char *string);

/* Formats into buffer of capacity bytes; returns required length like vsnprintf(). */
int ikvf_kern_snprintf(char *buffer, ikvf_size capacity, const char *format, ...)
	__attribute__((format(printf, 3, 4)));

/*
 * Kernel heap allocation (thread context; may sleep; NULL on zero or failure).
 */

/* Allocates size bytes or returns NULL for size == 0 or out of memory. */
void *ikvf_kern_malloc(ikvf_size size);

/* Allocates zeroed count * size bytes or returns NULL on zero, overflow, or OOM. */
void *ikvf_kern_calloc(ikvf_size count, ikvf_size size);

/* Releases memory from ikvf_kern_malloc() or ikvf_kern_calloc(); ignores NULL. */
void ikvf_kern_free(void *pointer);

/*
 * Logging and refcount diagnostics (any context; never sleep).
 */

/* Formats at most 512 bytes with an "ikvf: " prefix, rate-limited. */
void ikvf_kern_logf(const char *format, ...)
	__attribute__((format(printf, 1, 2)));

/* Emits a one-time warning when a reference count underflows or overflows. */
void ikvf_refcount_bug(const char *what);

/*
 * Monotonic clock and tick conversion (any context; 1 tick == 1 ns; saturates).
 */

/* Returns monotonic time in ticks (nanoseconds). */
ikvf_u64 ikvf_clock_ticks(void);

/* Converts milliseconds to ticks, rounding up and saturating at UINT64_MAX. */
ikvf_u64 ikvf_kern_ms_to_ticks(ikvf_u64 milliseconds);

/* Converts nanoseconds to ticks, rounding up and saturating at UINT64_MAX. */
ikvf_u64 ikvf_kern_ns_to_ticks(ikvf_u64 nanoseconds);

/* Converts ticks to milliseconds, rounding down. */
ikvf_u64 ikvf_kern_ticks_to_ms(ikvf_u64 ticks);

/* Converts ticks to nanoseconds, rounding down. */
ikvf_u64 ikvf_kern_ticks_to_ns(ikvf_u64 ticks);

/* Declaration only: monotonic raw counter query for optional timing paths. */
ikvf_bool ikvf_kern_rtc_read_counter(ikvf_u64 *counter, ikvf_u64 *frequency_hz);

/*
 * Memory-mapped I/O and barriers (any context; obeys ikvf_mmio_block()).
 */

/* Reads a 32-bit device register, or all-ones while MMIO is blocked. */
ikvf_u32 ikvf_kern_mmio_read32(const volatile void *address);

/* Writes a 32-bit device register, or discards while MMIO is blocked. */
void ikvf_kern_mmio_write32(volatile void *address, ikvf_u32 value);

/* Orders earlier MMIO reads before later reads. */
void ikvf_kern_io_read_barrier(void);

/* Orders earlier MMIO writes before later writes. */
void ikvf_kern_io_write_barrier(void);

/*
 * Spinlocks and mutexes.
 */

/* Initializes a spinlock (any context). */
void ikvf_spin_init(struct IKVF_TAG(spinlock) *lock, enum IKVF_TAG(lock_rank) rank,
		    const char *name);

/* Disables local IRQs and acquires lock; returns saved IRQ state (any context). */
unsigned long ikvf_spin_lock_irqsave(struct IKVF_TAG(spinlock) *lock);

/* Releases lock and restores saved IRQ state (any context). */
void ikvf_spin_unlock_irqrestore(struct IKVF_TAG(spinlock) *lock, unsigned long enabled);

/* Initializes a mutex; returns 0 or EINVAL for NULL (thread context). */
int ikvf_mutex_init(struct IKVF_TAG(mutex) *mutex, enum IKVF_TAG(lock_rank) rank,
		    const char *name);

/* Acquires a mutex, sleeping uninterruptibly (thread context). */
void ikvf_mutex_lock(struct IKVF_TAG(mutex) *mutex);

/* Attempts to acquire a mutex without sleeping; returns 1 if acquired, 0 otherwise. */
int ikvf_mutex_trylock(struct IKVF_TAG(mutex) *mutex);

/* Releases a held mutex (thread context). */
void ikvf_mutex_unlock(struct IKVF_TAG(mutex) *mutex);

/*
 * Wait queues and kernel threads.
 */

/* Initializes an empty wait queue (any context). */
void ikvf_waitq_init(struct IKVF_TAG(wait_queue) *queue, const char *name);

/* Reads the current wakeup sequence with acquire ordering (any context). */
ikvf_u64 ikvf_waitq_sequence(const struct IKVF_TAG(wait_queue) *queue);

/*
 * Sleeps until woken, deadline, or signal (thread context with condition_lock
 * held from spin_lock_irqsave; caller must not hold outer disabled IRQs).
 * Returns 0, EAGAIN, ETIMEDOUT, EINTR, EDEADLK, or EINVAL with lock held.
 */
int ikvf_waitq_sleep(struct IKVF_TAG(wait_queue) *queue,
		     struct IKVF_TAG(spinlock) *condition_lock,
		     ikvf_u64 observed,
		     ikvf_u64 deadline,
		     unsigned flags);

/* Advances the wait-queue sequence and wakes all waiters (any context). */
void ikvf_waitq_wake_all(struct IKVF_TAG(wait_queue) *queue);

/* Sleeps until absolute tick deadline (thread context, no spinlock held). */
void ikvf_kern_thread_sleep_until(ikvf_u64 deadline);

/* Computes an absolute wait deadline saturating at UINT64_MAX; returns 0 or EINVAL. */
int ikvf_syscall_restart_deadline_after(ikvf_u64 ticks, ikvf_u64 *deadline);

/* Creates a stopped kernel thread; returns 0 or positive errno (thread context). */
int ikvf_kthread_create(void (*entry)(void *), void *arg, int priority,
			struct IKVF_TAG(thread) **result);

/* Starts a joinable thread created by ikvf_kthread_create() (thread context). */
void ikvf_thread_start(struct IKVF_TAG(thread) *thread);

/* Non-blocking reap of a finished thread; returns 0, EBUSY, or EINVAL. */
int ikvf_thread_wait(struct IKVF_TAG(thread) *thread, int *status);

/* Starts a detached thread that frees itself on exit (thread context). */
void ikvf_kern_thread_start_detached(struct IKVF_TAG(thread) *thread);

/* Returns the calling thread handle (any context). */
struct IKVF_TAG(thread) *ikvf_thread_current(void);

/* Returns the thread group ID (process ID) of thread, or 0. */
ikvf_s32 ikvf_kern_thread_pid(const struct IKVF_TAG(thread) *thread);

/* Returns the thread ID of thread, or 0. */
ikvf_s32 ikvf_kern_thread_tid(const struct IKVF_TAG(thread) *thread);

/*
 * Character devices, credentials, user copies, handles, poll, and VM mappings.
 */

/* Publishes a managed character device; returns 0 or positive errno (thread context). */
int ikvf_cdev_register_managed(const char *name, ikvf_u32 rdev,
			       const struct IKVF_TAG(cdev_ops) *ops, void *data,
			       ikvf_cdev_finalizer_t finalizer,
			       struct IKVF_TAG(cdev) **result);

/* Unpublishes a character device; returns 0 or positive errno (thread context). */
int ikvf_cdev_unregister(struct IKVF_TAG(cdev) *device);

/* Releases a caller reference on a character device (thread context). */
void ikvf_cdev_release(struct IKVF_TAG(cdev) *device);

/* Returns per-open driver private data for file, or NULL. */
void *ikvf_cdev_file_private(const struct IKVF_TAG(file) *file);

/* Stores per-open driver private data on file. */
void ikvf_cdev_file_set_private(struct IKVF_TAG(file) *file, void *data);

/* Returns open status flags (O_ACCMODE, O_NONBLOCK, ...) for file. */
int ikvf_cdev_file_status_flags(const struct IKVF_TAG(file) *file);

/* Checks open access permission; returns 0, EACCES, or EINVAL (thread context). */
int ikvf_cdev_caller_access(const struct IKVF_TAG(file) *file, ikvf_u32 *caller_euid);

/* Returns 1 if the caller has root privileges, 0 otherwise (thread context). */
int ikvf_kern_caller_is_superuser(void);

/* Copies size bytes from user address source; returns 0 or EFAULT (thread context). */
int ikvf_copyin(ikvf_uptr source, void *destination, ikvf_size size);

/* Copies size bytes to user address destination; returns 0 or EFAULT (thread context). */
int ikvf_copyout(const void *source, ikvf_uptr destination, ikvf_size size);

/* Allocates a typed kernel handle; returns 0 or positive errno (thread context). */
int ikvf_handle_create(ikvf_u32 type, const struct IKVF_TAG(kernel_handle_ops) *ops,
		       void *object, struct IKVF_TAG(kernel_handle) **result);

/* Increments the reference count of handle (any context). */
void ikvf_handle_get(struct IKVF_TAG(kernel_handle) *handle);

/* Decrements the reference count of handle and releases on last put (thread context). */
void ikvf_handle_put(struct IKVF_TAG(kernel_handle) *handle);

/* Resolves descriptor to a referenced handle of expected_type, or NULL (thread context). */
struct IKVF_TAG(kernel_handle) *ikvf_handle_fd_get(int descriptor, ikvf_u32 expected_type);

/* Reserves an fd, invokes publish(context, fd), and installs handle; returns fd or -errno. */
int ikvf_handle_fd_install(struct IKVF_TAG(kernel_handle) *handle, int flags,
			   int (*publish)(void *context, int descriptor), void *context);

/* Wakes all poll waiters (any context). */
void ikvf_poll_notify(void);

/* Wakes poll waiters watching object and wildcard waiters (any context). */
void ikvf_poll_notify_object(const void *object);

/* Registers object with the current task's active poll scan (thread context). */
void ikvf_poll_wait_object(const void *object);

/* Records a device mapping descriptor for the current mmap call; returns 0 or positive errno. */
int ikvf_vm_device_create(struct IKVF_TAG(file) *file, ikvf_u64 physical, void *address,
			  ikvf_size bytes, ikvf_u32 attributes, ikvf_u32 max_prot,
			  void (*release)(void *), void *owner,
			  struct IKVF_TAG(vm_device_mapping) **result);

/* Extracts the allocation byte size from an export ioctl reply, or returns 0. */
ikvf_size ikvf_reply_bytes(ikvf_u32 command, const void *source, ikvf_size bytes);

/*
 * Boot console handover (Linux vendor driver does not manage a text console).
 */

/* Always returns ENODEV because Linux manages boot framebuffers separately. */
int ikvf_kern_boot_framebuffer(const char *prefix,
			       struct IKVF_TAG(kern_boot_framebuffer) *framebuffer);

/* Returns 0 (no text console owns the display). */
int ikvf_kern_text_end(const struct IKVF_TAG(kern_text_range) *ranges, unsigned count);

/* Returns EOPNOTSUPP (no text console to leave or restore). */
int ikvf_kern_text_leave(const struct IKVF_TAG(kern_text_range) *ranges, unsigned count);

/* Returns EOPNOTSUPP (no text console to restart). */
int ikvf_kern_text_restart(const struct IKVF_TAG(kern_boot_framebuffer) *surface);

/* No-op: no boot splash progress indicator. */
void ikvf_kern_text_progress_end(void);

/* No-op: no console return callback. */
void ikvf_kern_text_set_return(int (*give_back)(void));

/* No-op: VT keyboard handling belongs to user space. */
void ikvf_tty_console_input_hold(void);

/* No-op: VT keyboard handling belongs to user space. */
void ikvf_tty_console_input_unhold(void);

/*
 * DMA-coherent physical memory allocation (thread context).
 */

/* Allocates a contiguous DMA run below max_address; returns 0 or positive errno. */
int ikvf_kern_pmem_alloc_limited(ikvf_size size, ikvf_size alignment,
				 ikvf_u64 max_address, ikvf_size boundary,
				 struct IKVF_TAG(kern_pmem) *run);

/* Releases a physical run from ikvf_kern_pmem_alloc_limited(); returns 0 or positive errno. */
int ikvf_kern_pmem_free(struct IKVF_TAG(kern_pmem) *run);

/* Translates a physical bus address from an active run to its kernel view, or NULL. */
void *ikvf_kern_pmem_to_kernel(ikvf_uptr address);

/* Returns an uncached kernel view for run; returns 0 or positive errno. */
int ikvf_kern_pmem_map_uncached(const struct IKVF_TAG(kern_pmem) *run, void **mapped);

/* Releases an uncached view from ikvf_kern_pmem_map_uncached(); returns 0 or positive errno. */
int ikvf_kern_pmem_unmap_uncached(void *mapped, ikvf_size size);

/*
 * Shared saturating reference-counter operations.
 *
 * Underflow or overflow saturates the counter at ~0U (UINT_MAX) and calls
 * ikvf_refcount_bug() rather than trapping the kernel.  A saturated counter
 * never drops to zero, leaking the object instead of causing use-after-free.
 */

/* Initializes a reference counter to value with release ordering. */
static __inline void
ikvf_refcount_init(
	ikvf_refcount_t *count,
	unsigned value)
{
	/* Publishes the initial count. */
	__atomic_store_n(&count->value, value, __ATOMIC_RELEASE);
}

/* Reads a reference counter with acquire ordering. */
static __inline unsigned
ikvf_refcount_load(
	const ikvf_refcount_t *count)
{
	unsigned value;

	/* Reads the current count with acquire ordering. */
	value = __atomic_load_n(&count->value, __ATOMIC_ACQUIRE);

	/* Reports the observed count. */
	return value;
}

/* Increments count when nonzero and not saturated; returns 1 on success, 0 otherwise. */
static __inline int
ikvf_refcount_tryget(
	ikvf_refcount_t *count)
{
	unsigned value;
	int exchanged;

	/* Retries until the increment commits or the count is zero or saturated. */
	value = __atomic_load_n(&count->value, __ATOMIC_RELAXED);
	for (;;) {
		if (value == 0U || value == ~0U)
			return 0;

		exchanged = __atomic_compare_exchange_n(&count->value,
							&value,
							value + 1U,
							0,
							__ATOMIC_ACQUIRE,
							__ATOMIC_RELAXED);
		if (exchanged)
			return 1;
	}
}

/* Increments a live reference counter; saturates and warns on zero or overflow. */
static __inline void
ikvf_refcount_get(
	ikvf_refcount_t *count)
{
	int acquired;

	/* Attempts the normal increment first. */
	acquired = ikvf_refcount_tryget(count);
	if (acquired)
		return;

	/* Saturates the counter so a subsequent put never frees the object. */
	__atomic_store_n(&count->value, ~0U, __ATOMIC_RELEASE);
	ikvf_refcount_bug("refcount_get");
}

/* Decrements count; returns 1 only when releasing the final reference, 0 otherwise. */
static __inline int
ikvf_refcount_put(
	ikvf_refcount_t *count)
{
	unsigned value;
	int exchanged;

	/* Retries until the decrement commits, hits saturation, or detects underflow. */
	value = __atomic_load_n(&count->value, __ATOMIC_RELAXED);
	for (;;) {
		if (value == 0U) {
			/* Saturates on underflow and refuses to claim final release. */
			__atomic_store_n(&count->value, ~0U, __ATOMIC_RELEASE);
			ikvf_refcount_bug("refcount_put");
			return 0;
		}

		if (value == ~0U) {
			/* Keeps a saturated counter pinned forever. */
			return 0;
		}

		exchanged = __atomic_compare_exchange_n(&count->value,
							&value,
							value - 1U,
							0,
							__ATOMIC_RELEASE,
							__ATOMIC_RELAXED);
		if (exchanged) {
			if (value == 1U) {
				__atomic_thread_fence(__ATOMIC_ACQUIRE);
				return 1;
			}
			return 0;
		}
	}
}

#ifndef IKVF_WORLD_ZED

#include <linux/list.h>
#include <linux/types.h>

struct device;
struct module;
struct task_struct;

/*
 * Enclosing shim call kind tracked per task on the caller's stack.
 */
enum ikvf_call_kind {
	IKVF_CALL_POLL = 1,
	IKVF_CALL_MMAP = 2,
	IKVF_CALL_IOCTL = 3
};

/*
 * Stack-allocated record linking the current task into the shim's active
 * call table for poll and mmap dispatch.
 */
struct ikvf_call {
	struct list_head node;
	struct task_struct *task;
	enum ikvf_call_kind kind;
	void *arg;
};

/*
 * Linux-side coordination interfaces shared between ikvf.ko and backend modules.
 * Return values use Linux negative errno conventions where int is returned.
 */

/* Registers the sole active GPU device and takes a device reference; returns 0 or -errno. */
int ikvf_driver_attach(struct device *dev, struct module *owner, bool coherent);

/* Releases the active GPU device registration matching dev. */
void ikvf_driver_detach(struct device *dev);

/* Stops future ikvf_driver_get() calls from succeeding for dev. */
void ikvf_driver_withdraw(struct device *dev);

/* Pins owner and ikvf.ko permanently when teardown cannot reclaim resources. */
void ikvf_driver_keep(struct device *dev, const char *why);

/* Returns the registered DMA device, or NULL if none is attached. */
struct device *ikvf_driver_device(void);

/* Returns whether the registered GPU device is DMA-coherent. */
bool ikvf_driver_coherent(void);

/* Takes a module reference on the registered device's owner; returns false if withdrawn. */
bool ikvf_driver_get(void);

/* Releases a module reference acquired by ikvf_driver_get(). */
void ikvf_driver_put(void);

/* Takes a module reference on the active device's owner and returns it, or NULL. */
struct module *ikvf_driver_get_owner(void);

/* Blocks or unblocks MMIO access; blocking waits for in-flight accesses via RCU. */
void ikvf_mmio_block(bool block);

/* Returns the count of live physical memory allocations not yet freed. */
unsigned long ikvf_pmem_live(void);

/* Abandons future DMA allocations, frees, and mmaps after unbind; drains active calls. */
void ikvf_pmem_abandon(void);

/* Revokes active MMIO user mappings on device removal and refuses new ones. */
void ikvf_node_revoke(void);

/* Counts entry into a kernel thread whose entry function lives outside ikvf.ko. */
void ikvf_thread_begin(const void *entry);

/* Counts exit from a kernel thread whose entry function lives outside ikvf.ko. */
void ikvf_thread_end(const void *entry);

/* Sleeps until all tracked external kernel threads have returned to ikvf.ko. */
void ikvf_driver_wait_threads(void);

/* Links a stack-allocated call record for the current task. */
void ikvf_call_begin(struct ikvf_call *call, enum ikvf_call_kind kind, void *arg);

/* Unlinks a call record previously registered with ikvf_call_begin(). */
void ikvf_call_end(struct ikvf_call *call);

/* Finds the innermost active call record of kind for the current task, or NULL. */
struct ikvf_call *ikvf_call_find(enum ikvf_call_kind kind);

#endif /* !IKVF_WORLD_ZED */

#endif /* IKVF_SHIM_ABI_H */
