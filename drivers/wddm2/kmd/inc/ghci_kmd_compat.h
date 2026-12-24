/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x KMD OS/WDK versus host mock compatibility layer.
 */

#ifndef GHCI_KMD_COMPAT_H
#define GHCI_KMD_COMPAT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if defined(GHCI_HOST_TEST) || !defined(_KERNEL_MODE)

#include <stdlib.h>

typedef int32_t NTSTATUS;
typedef uint8_t BOOLEAN;
typedef uint32_t ULONG;
typedef uint16_t USHORT;
typedef uint8_t UCHAR;
typedef uint64_t ULONGLONG;
typedef int64_t LONGLONG;
typedef void *PVOID;
typedef void *HANDLE;

#ifndef TRUE
#define TRUE				1
#define FALSE				0
#endif

#ifndef STATUS_SUCCESS
#define STATUS_SUCCESS			((NTSTATUS)0x00000000L)
#define STATUS_UNSUCCESSFUL		((NTSTATUS)0xC0000001L)
#define STATUS_ACCESS_VIOLATION		((NTSTATUS)0xC0000005L)
#define STATUS_INVALID_PARAMETER	((NTSTATUS)0xC000000DL)
#define STATUS_NO_MEMORY		((NTSTATUS)0xC0000017L)
#define STATUS_ACCESS_DENIED		((NTSTATUS)0xC0000022L)
#define STATUS_PRIVILEGE_NOT_HELD	((NTSTATUS)0xC0000061L)
#define STATUS_INSUFFICIENT_RESOURCES	((NTSTATUS)0xC000009AL)
#define STATUS_IO_TIMEOUT		((NTSTATUS)0xC00000B5L)
#define STATUS_NOT_SUPPORTED		((NTSTATUS)0xC00000BBL)
#define STATUS_CANCELLED		((NTSTATUS)0xC0000120L)
#define STATUS_DEVICE_CONFIGURATION_ERROR ((NTSTATUS)0xC0000182L)
#define STATUS_INVALID_DEVICE_STATE	((NTSTATUS)0xC0000184L)
#define STATUS_DEVICE_HUNG		((NTSTATUS)0xC0000282L)
#define STATUS_DEVICE_BUSY		((NTSTATUS)0x80000011L)
#define STATUS_TIMEOUT			((NTSTATUS)0x00000102L)
#endif

#ifndef NT_SUCCESS
#define NT_SUCCESS(Status)		(((NTSTATUS)(Status)) >= 0)
#endif

#ifndef UNREFERENCED_PARAMETER
#define UNREFERENCED_PARAMETER(P)	((void)(P))
#endif

/*
 * Host-test lock/IRQL/sleep/order verification hooks (W-49) and simulated
 * monotonic clock (W-54), implemented in mock_ghci_hw.c.
 */
void ghci_mock_dbg_spinlock_acquire(volatile uint32_t *locked);
void ghci_mock_dbg_spinlock_release(volatile uint32_t *locked);
void ghci_mock_dbg_mutex_acquire(volatile uint32_t *locked, uint32_t rank);
void ghci_mock_dbg_mutex_release(volatile uint32_t *locked, uint32_t rank);
void ghci_mock_dbg_assert_can_sleep(void);
void ghci_mock_dbg_irq_enter(void);
void ghci_mock_dbg_irq_exit(void);

uint32_t ghci_mock_mmio_read32(volatile void *base, uint32_t offset);
void ghci_mock_mmio_write32(volatile void *base, uint32_t offset, uint32_t val);
void ghci_mock_udelay(uint32_t us);
void ghci_mock_sleep_us(uint32_t us);
uint64_t ghci_mock_monotonic_us(void);

/*
 * Host-test spinlock with strict double-acquire / unheld-release / sleep-while-held checks (W-49).
 */
typedef struct GHCI_SPINLOCK {
	volatile uint32_t locked;
} GHCI_SPINLOCK;

static inline void
ghci_lock_init(
	GHCI_SPINLOCK *l)
{
	l->locked = 0;
}

static inline void
ghci_lock_acquire(
	GHCI_SPINLOCK *l)
{
	ghci_mock_dbg_spinlock_acquire(&l->locked);
}

static inline void
ghci_lock_release(
	GHCI_SPINLOCK *l)
{
	ghci_mock_dbg_spinlock_release(&l->locked);
}

/*
 * PASSIVE_LEVEL mutex with rank-order (paging_mutex=1 -> vm_op_mutex=2) & IRQL checks (W-49).
 */
#define GHCI_MUTEX_RANK_NONE	0u
#define GHCI_MUTEX_RANK_PAGING	1u
#define GHCI_MUTEX_RANK_VM_OP	2u

typedef struct GHCI_MUTEX {
	volatile uint32_t locked;
	uint32_t rank;
} GHCI_MUTEX;

static inline void
ghci_mutex_init_ranked(
	GHCI_MUTEX *m,
	uint32_t rank)
{
	m->locked = 0;
	m->rank = rank;
}

static inline void
ghci_mutex_init(
	GHCI_MUTEX *m)
{
	ghci_mutex_init_ranked(m, GHCI_MUTEX_RANK_NONE);
}

static inline void
ghci_mutex_acquire(
	GHCI_MUTEX *m)
{
	ghci_mock_dbg_mutex_acquire(&m->locked, m->rank);
}

static inline void
ghci_mutex_release(
	GHCI_MUTEX *m)
{
	ghci_mock_dbg_mutex_release(&m->locked, m->rank);
}

/*
 * Generation-counted broadcast event for concurrent waiters without lost or
 * stolen wakeups (W-54).
 */
typedef struct GHCI_EVENT {
	volatile uint32_t gen;
} GHCI_EVENT;

static inline void
ghci_event_init(
	GHCI_EVENT *e)
{
	e->gen = 0;
}

static inline uint32_t
ghci_event_snapshot(
	const GHCI_EVENT *e)
{
	return (e != NULL) ? e->gen : 0u;
}

static inline void
ghci_event_signal(
	GHCI_EVENT *e)
{
	if (e != NULL)
		e->gen++;
}

static inline void
ghci_event_wait_since_us(
	GHCI_EVENT *e,
	uint32_t snapshot,
	uint32_t us)
{
	ghci_mock_dbg_assert_can_sleep();
	if (e != NULL && e->gen != snapshot)
		return;
	ghci_mock_sleep_us(us);
}

static inline uint64_t
ghci_monotonic_us(void)
{
	return ghci_mock_monotonic_us();
}

/* Allocates zero-initialized memory in host tests. */
static inline void *
ghci_kalloc(
	size_t sz)
{
	/* Delegates to zero-initialized host heap allocation. */
	return calloc(1, sz);
}

/* Frees memory allocated by ghci_kalloc in host tests. */
static inline void
ghci_kfree(
	void *p)
{
	free(p);
}

/* Issues a full CPU memory barrier in host tests. */
static inline void
ghci_mem_barrier(void)
{
#if defined(__GNUC__) || defined(__clang__)
	__sync_synchronize();
#endif
}

#define GHCI_MMIO_READ32(base, off)	ghci_mock_mmio_read32((base), (off))
#define GHCI_MMIO_WRITE32(base, off, val) ghci_mock_mmio_write32((base), (off), (val))
#define GHCI_UDELAY(us)			ghci_mock_udelay((us))
#define GHCI_SLEEP_US(us)		do { ghci_mock_dbg_assert_can_sleep(); ghci_mock_sleep_us((us)); } while (0)
#define GHCI_DBG_IRQ_ENTER()		ghci_mock_dbg_irq_enter()
#define GHCI_DBG_IRQ_EXIT()		ghci_mock_dbg_irq_exit()

#else /* _KERNEL_MODE (WDK) */

#include <ntddk.h>
#include <dispmprt.h>
#include <d3dkmddi.h>

typedef struct {
	KSPIN_LOCK lock;
	KIRQL irql;
} GHCI_SPINLOCK;

/* Initializes a WDK kernel spinlock. */
static inline void
ghci_lock_init(
	GHCI_SPINLOCK *l)
{
	KeInitializeSpinLock(&l->lock);
	l->irql = 0;
}

static inline void
ghci_lock_acquire(
	GHCI_SPINLOCK *l)
{
	KIRQL old_irql;
	KeAcquireSpinLock(&l->lock, &old_irql);
	l->irql = old_irql;
}

static inline void
ghci_lock_release(
	GHCI_SPINLOCK *l)
{
	KeReleaseSpinLock(&l->lock, l->irql);
}

/* PASSIVE_LEVEL WDK mutex (W-16, W-17, W-42, W-47). */
#define GHCI_MUTEX_RANK_NONE	0u
#define GHCI_MUTEX_RANK_PAGING	1u
#define GHCI_MUTEX_RANK_VM_OP	2u

typedef struct {
	KMUTEX mutex;
} GHCI_MUTEX;

static inline void
ghci_mutex_init_ranked(
	GHCI_MUTEX *m,
	uint32_t rank)
{
	UNREFERENCED_PARAMETER(rank);
	KeInitializeMutex(&m->mutex, 0);
}

static inline void
ghci_mutex_init(
	GHCI_MUTEX *m)
{
	KeInitializeMutex(&m->mutex, 0);
}

static inline void
ghci_mutex_acquire(
	GHCI_MUTEX *m)
{
	(void)KeWaitForSingleObject(&m->mutex, Executive, KernelMode, FALSE, NULL);
}

static inline void
ghci_mutex_release(
	GHCI_MUTEX *m)
{
	(void)KeReleaseMutex(&m->mutex, FALSE);
}

/*
 * Broadcast wait-queue event (W-54): every waiter uses its own stack-local
 * NotificationEvent linked under a spinlock with a generation snapshot, so
 * concurrent waiters never steal or clear each other's wakeups.
 */
typedef struct GHCI_EVENT_WAITER {
	KEVENT ev;
	struct GHCI_EVENT_WAITER *next;
} GHCI_EVENT_WAITER;

typedef struct GHCI_EVENT {
	KSPIN_LOCK lock;
	volatile uint32_t gen;
	GHCI_EVENT_WAITER *head;
} GHCI_EVENT;

static inline void
ghci_event_init(
	GHCI_EVENT *e)
{
	KeInitializeSpinLock(&e->lock);
	e->gen = 0;
	e->head = NULL;
}

static inline uint32_t
ghci_event_snapshot(
	GHCI_EVENT *e)
{
	KIRQL irql;
	uint32_t g;

	KeAcquireSpinLock(&e->lock, &irql);
	g = e->gen;
	KeReleaseSpinLock(&e->lock, irql);
	return g;
}

static inline void
ghci_event_signal(
	GHCI_EVENT *e)
{
	KIRQL irql;
	GHCI_EVENT_WAITER *w;

	KeAcquireSpinLock(&e->lock, &irql);
	e->gen++;
	for (w = e->head; w != NULL; w = w->next)
		(void)KeSetEvent(&w->ev, IO_NO_INCREMENT, FALSE);
	KeReleaseSpinLock(&e->lock, irql);
}

static inline void
ghci_event_wait_since_us(
	GHCI_EVENT *e,
	uint32_t snapshot,
	uint32_t us)
{
	GHCI_EVENT_WAITER w;
	GHCI_EVENT_WAITER **pp;
	KIRQL irql;
	LARGE_INTEGER due;

	KeInitializeEvent(&w.ev, NotificationEvent, FALSE);
	w.next = NULL;

	KeAcquireSpinLock(&e->lock, &irql);
	if (e->gen != snapshot) {
		KeReleaseSpinLock(&e->lock, irql);
		return;
	}
	w.next = e->head;
	e->head = &w;
	KeReleaseSpinLock(&e->lock, irql);

	due.QuadPart = -(LONGLONG)us * 10LL;
	(void)KeWaitForSingleObject(&w.ev, Executive, KernelMode, FALSE, &due);

	KeAcquireSpinLock(&e->lock, &irql);
	for (pp = &e->head; *pp != NULL; pp = &(*pp)->next) {
		if (*pp == &w) {
			*pp = w.next;
			break;
		}
	}
	KeReleaseSpinLock(&e->lock, irql);
}

static inline uint64_t
ghci_monotonic_us(void)
{
	return (uint64_t)KeQueryInterruptTime() / 10ULL;
}

static inline void
ghci_sleep_us(
	uint32_t us)
{
	LARGE_INTEGER due;
	due.QuadPart = -(LONGLONG)us * 10LL;
	(void)KeDelayExecutionThread(KernelMode, FALSE, &due);
}

#define GHCI_SLEEP_US(us)		ghci_sleep_us((us))
#define GHCI_DBG_IRQ_ENTER()		((void)0)
#define GHCI_DBG_IRQ_EXIT()		((void)0)

#define GHCI_POOL_TAG			'ICHG'

/* Allocates zero-initialized non-paged pool memory in the WDK kernel. */
static inline void *
ghci_kalloc(
	size_t sz)
{
	void *p;

	/* Requests non-paged pool storage for DMA or driver metadata. */
	p = ExAllocatePool2(POOL_FLAG_NON_PAGED, sz, GHCI_POOL_TAG);
	if (p != NULL)
		RtlZeroMemory(p, sz);

	/* Succeeded: returns the zeroed allocation or NULL on exhaustion. */
	return p;
}

/* Frees non-paged pool memory allocated by ghci_kalloc. */
static inline void
ghci_kfree(
	void *p)
{
	/* Releases the pool block when non-null. */
	if (p != NULL)
		ExFreePoolWithTag(p, GHCI_POOL_TAG);
}

/* Issues a WDK kernel memory barrier. */
static inline void
ghci_mem_barrier(void)
{
	KeMemoryBarrier();
}

#define GHCI_MMIO_READ32(base, off) \
	READ_REGISTER_ULONG((volatile ULONG *)((const volatile uint8_t *)(base) + (off)))
#define GHCI_MMIO_WRITE32(base, off, val) \
	WRITE_REGISTER_ULONG((volatile ULONG *)((volatile uint8_t *)(base) + (off)), (ULONG)(val))
#define GHCI_UDELAY(us)			KeStallExecutionProcessor((ULONG)(us))

#endif /* GHCI_HOST_TEST / _KERNEL_MODE */

#endif /* GHCI_KMD_COMPAT_H */
