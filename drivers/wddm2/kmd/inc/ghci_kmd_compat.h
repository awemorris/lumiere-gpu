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
 * Host-test spinlock stub used by single-threaded mock tests.
 */
typedef struct GHCI_SPINLOCK {
	volatile uint32_t locked;
} GHCI_SPINLOCK;

/* Initializes a host spinlock stub to the unlocked state. */
static inline void
ghci_lock_init(
	GHCI_SPINLOCK *l)
{
	l->locked = 0;
}

/* Acquires a host spinlock stub. */
static inline void
ghci_lock_acquire(
	GHCI_SPINLOCK *l)
{
	l->locked = 1;
}

/* Releases a host spinlock stub. */
static inline void
ghci_lock_release(
	GHCI_SPINLOCK *l)
{
	l->locked = 0;
}

/*
 * PASSIVE_LEVEL mutex stub for host-test builds (W-16, W-17, W-42, W-47).
 */
typedef struct GHCI_MUTEX {
	volatile uint32_t locked;
} GHCI_MUTEX;

static inline void
ghci_mutex_init(
	GHCI_MUTEX *m)
{
	m->locked = 0;
}

static inline void
ghci_mutex_acquire(
	GHCI_MUTEX *m)
{
	m->locked = 1;
}

static inline void
ghci_mutex_release(
	GHCI_MUTEX *m)
{
	m->locked = 0;
}

/*
 * Interrupt-signaled notification event stub for host-test builds (W-17, W-48).
 */
typedef struct GHCI_EVENT {
	volatile uint32_t signaled;
} GHCI_EVENT;

static inline void
ghci_event_init(
	GHCI_EVENT *e)
{
	e->signaled = 0;
}

static inline void
ghci_event_signal(
	GHCI_EVENT *e)
{
	e->signaled = 1;
}

static inline void
ghci_event_reset(
	GHCI_EVENT *e)
{
	e->signaled = 0;
}

/* Mock MMIO hooks implemented in mock_ghci_hw.c. */
uint32_t ghci_mock_mmio_read32(volatile void *base, uint32_t offset);
void ghci_mock_mmio_write32(volatile void *base, uint32_t offset, uint32_t val);
void ghci_mock_udelay(uint32_t us);

static inline void
ghci_event_wait_us(
	GHCI_EVENT *e,
	uint32_t us)
{
	if (e != NULL && e->signaled) {
		e->signaled = 0;
		return;
	}
	ghci_mock_udelay(us);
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
#define GHCI_SLEEP_US(us)		ghci_mock_udelay((us))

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
typedef struct {
	KMUTEX mutex;
} GHCI_MUTEX;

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

/* Interrupt-signaled WDK synchronization event (W-17, W-48). */
typedef struct {
	KEVENT event;
} GHCI_EVENT;

static inline void
ghci_event_init(
	GHCI_EVENT *e)
{
	KeInitializeEvent(&e->event, SynchronizationEvent, FALSE);
}

static inline void
ghci_event_signal(
	GHCI_EVENT *e)
{
	(void)KeSetEvent(&e->event, IO_NO_INCREMENT, FALSE);
}

static inline void
ghci_event_reset(
	GHCI_EVENT *e)
{
	KeClearEvent(&e->event);
}

static inline void
ghci_event_wait_us(
	GHCI_EVENT *e,
	uint32_t us)
{
	LARGE_INTEGER due;
	due.QuadPart = -(LONGLONG)us * 10LL;
	(void)KeWaitForSingleObject(&e->event, Executive, KernelMode, FALSE, &due);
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
