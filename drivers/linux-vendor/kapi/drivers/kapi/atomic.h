/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Atomic and reference-counting interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_ATOMIC_H
#define IKVF_KAPI_ATOMIC_H

#include <limits.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

typedef ikvf_atomic_uint_t atomic_uint_t;
typedef ikvf_refcount_t refcount_t;

/* Attempts to transition an atomic word from zero to one with acquire ordering. */
static __inline int
atomic_try_acquire_zero(
	atomic_uint_t *value)
{
	unsigned expected;
	int exchanged;

	/* Claims the word only if it currently holds zero. */
	expected = 0U;
	exchanged = __atomic_compare_exchange_n(&value->value,
						&expected,
						1U,
						0,
						__ATOMIC_ACQUIRE,
						__ATOMIC_RELAXED);
	if (exchanged)
		return 1;

	/* Reports contention because the word was nonzero. */
	return 0;
}

/* Loads an atomic word with acquire ordering. */
static __inline unsigned
atomic_load_acquire(
	const atomic_uint_t *value)
{
	unsigned current;

	/* Reads the word with acquire ordering. */
	current = __atomic_load_n(&value->value, __ATOMIC_ACQUIRE);

	/* Reports the observed value. */
	return current;
}

/* Stores next into an atomic word with release ordering. */
static __inline void
atomic_store_release(
	atomic_uint_t *value,
	unsigned next)
{
	/* Publishes the new value with release ordering. */
	__atomic_store_n(&value->value, next, __ATOMIC_RELEASE);
}

/* Loads a raw unsigned word with acquire ordering. */
static __inline unsigned
atomic_raw_load_acquire(
	const volatile unsigned *value)
{
	unsigned current;

	/* Reads the raw word with acquire ordering. */
	current = __atomic_load_n(value, __ATOMIC_ACQUIRE);

	/* Reports the observed value. */
	return current;
}

/* Adds add to a raw unsigned word with relaxed ordering and returns the old value. */
static __inline unsigned
atomic_raw_fetch_add_relaxed(
	volatile unsigned *value,
	unsigned add)
{
	unsigned previous;

	/* Atomically increments the raw word without ordering constraints. */
	previous = __atomic_fetch_add(value, add, __ATOMIC_RELAXED);

	/* Reports the value before the addition. */
	return previous;
}

/* Adds add to a raw unsigned word with release ordering and returns the old value. */
static __inline unsigned
atomic_raw_fetch_add_release(
	volatile unsigned *value,
	unsigned add)
{
	unsigned previous;

	/* Atomically adds to the raw word with release ordering. */
	previous = __atomic_fetch_add(value, add, __ATOMIC_RELEASE);

	/* Reports the value before the addition. */
	return previous;
}

/* Initializes a reference counter to value. */
static __inline void
refcount_init(
	refcount_t *count,
	unsigned value)
{
	/* Delegates to the shared ABI implementation. */
	ikvf_refcount_init(count, value);
}

/* Reads the current reference count with acquire ordering. */
static __inline unsigned
refcount_load(
	const refcount_t *count)
{
	unsigned current;

	/* Delegates to the shared ABI implementation. */
	current = ikvf_refcount_load(count);

	/* Reports the observed count. */
	return current;
}

/* Increments a nonzero, unsaturated reference counter; returns 1 on success. */
static __inline int
refcount_tryget(
	refcount_t *count)
{
	int acquired;

	/* Delegates to the shared ABI implementation. */
	acquired = ikvf_refcount_tryget(count);

	/* Reports whether a reference was acquired. */
	return acquired;
}

/* Increments a live reference counter, saturating on misuse. */
static __inline void
refcount_get(
	refcount_t *count)
{
	/* Delegates to the shared ABI implementation. */
	ikvf_refcount_get(count);
}

/* Decrements a reference counter; returns 1 only when releasing the last reference. */
static __inline int
refcount_put(
	refcount_t *count)
{
	int last;

	/* Delegates to the shared ABI implementation. */
	last = ikvf_refcount_put(count);

	/* Reports whether the final reference was released. */
	return last;
}

#endif
