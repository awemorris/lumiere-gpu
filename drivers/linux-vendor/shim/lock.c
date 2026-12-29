/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Spinlocks and mutexes for mirrored driver sources.
 *
 * Statically declared spinlocks skip spin_init() in mirrored sources and are
 * initialized lazily on first acquisition.  Lockdep classes are keyed by a
 * module-owned copy of the lock name string so reloading backend modules
 * never leaves dangling name pointers or grows the class table.
 */

#include <linux/atomic.h>
#include <linux/bug.h>
#include <linux/errno.h>
#include <linux/lockdep.h>
#include <linux/mutex.h>
#include <linux/printk.h>
#include <linux/spinlock.h>
#include <linux/string.h>

#include "ikvf-abi.h"
#include "internal.h"

/* Maximum distinct lockdep classes tracked by name before sharing fallback. */
#define IKVF_LOCK_CLASS_MAX	64U

/* Maximum bytes stored for one lock class name including NUL terminator. */
#define IKVF_LOCK_NAME_MAX	64U

/*
 * One statically owned lockdep key and copied name string.
 *
 * Entries are append-only for the lifetime of ikvf.ko so lockdep pointers
 * remain valid even after backend modules unload.
 */
struct ikvf_lock_class_entry {
	struct lock_class_key key;
	char name[IKVF_LOCK_NAME_MAX];
};

/* Protects lazy initialization of statically declared spinlocks. */
static DEFINE_RAW_SPINLOCK(ikvf_spin_init_lock);

/* Protects lookup and allocation in ikvf_lock_classes. */
static DEFINE_RAW_SPINLOCK(ikvf_lock_table_lock);

/* Static table of named lockdep classes owned by ikvf.ko. */
static struct ikvf_lock_class_entry ikvf_lock_classes[IKVF_LOCK_CLASS_MAX];

/* Number of active entries in ikvf_lock_classes; protected by ikvf_lock_table_lock. */
static unsigned int ikvf_lock_class_used;

/* Shared lockdep class used once all 64 named slots are occupied. */
static struct lock_class_key ikvf_lock_overflow_key;

/* Stable name for the shared overflow lockdep class. */
static const char ikvf_lock_overflow_name[] = "ikvf-other";

/* Fallback name for locks initialized with a null or empty name. */
static const char ikvf_lock_unnamed[] = "ikvf-unnamed";

static void ikvf_lock_copy_name(char *destination, const char *source);
static bool ikvf_lock_class_lookup(const char *name, struct lock_class_key **key_out, const char **name_out);
static void ikvf_lock_warn_overflow(void);
static void ikvf_spin_ensure_init(struct ikvf_spinlock *lock);

/*
 * Initializes a spinlock with an explicit lockdep class chosen by name.
 */
void
ikvf_spin_init(
	struct ikvf_spinlock *lock,
	enum ikvf_lock_rank rank,
	const char *name)
{
	struct lock_class_key *key;
	const char *stable_name;
	spinlock_t *native;
	bool overflowed;

	BUILD_BUG_ON(sizeof(spinlock_t) > sizeof(lock->space));
	BUILD_BUG_ON(__alignof__(spinlock_t) > __alignof__(lock->space));

	/* Ignores a missing lock pointer. */
	if (lock == NULL)
		return;

	/* Clears storage and records mirrored metadata. */
	memset(lock->space, 0, sizeof(lock->space));
	lock->rank = (int)rank;
	lock->name = name;
	lock->spare = 0U;

	/* Initializes the native spinlock and assigns its name-based lockdep class. */
	native = (spinlock_t *)lock->space;
	spin_lock_init(native);
	overflowed = ikvf_lock_class_lookup(name, &key, &stable_name);
	lockdep_set_class_and_name(native, key, stable_name);

	/* Publishes initialization before any concurrent locker reads ready. */
	smp_store_release(&lock->ready, 1U);

	/* Reports once if the named lock class table is full. */
	if (overflowed)
		ikvf_lock_warn_overflow();
}

/*
 * Disables local interrupts and acquires lock, initializing static locks on
 * first use.
 */
unsigned long
ikvf_spin_lock_irqsave(
	struct ikvf_spinlock *lock)
{
	spinlock_t *native;
	unsigned long flags;

	/* Completes one-time initialization for statically declared spinlocks. */
	ikvf_spin_ensure_init(lock);

	/* Acquires the backing Linux spinlock with local IRQs saved. */
	native = (spinlock_t *)lock->space;
	spin_lock_irqsave(native, flags);

	/* Reports the saved IRQ flags for the matching unlock. */
	return flags;
}

/*
 * Releases lock and restores the saved local interrupt state.
 */
void
ikvf_spin_unlock_irqrestore(
	struct ikvf_spinlock *lock,
	unsigned long enabled)
{
	spinlock_t *native;

	/* Releases the backing Linux spinlock and restores IRQ state. */
	native = (spinlock_t *)lock->space;
	spin_unlock_irqrestore(native, enabled);
}

/*
 * Initializes a sleeping mutex with a lockdep class chosen by name.
 *
 * Returns 0 on success or positive EINVAL when mutex is NULL.
 */
int
ikvf_mutex_init(
	struct ikvf_mutex *mutex,
	enum ikvf_lock_rank rank,
	const char *name)
{
	struct lock_class_key *key;
	const char *stable_name;
	struct mutex *native;
	bool overflowed;

	BUILD_BUG_ON(sizeof(struct mutex) > sizeof(mutex->space));
	BUILD_BUG_ON(__alignof__(struct mutex) > __alignof__(mutex->space));

	(void)rank;

	/* Rejects a missing mutex pointer. */
	if (mutex == NULL)
		return EINVAL;

	/* Initializes the backing Linux mutex and assigns its name-based class. */
	memset(mutex->space, 0, sizeof(mutex->space));
	native = (struct mutex *)mutex->space;
	mutex_init(native);
	overflowed = ikvf_lock_class_lookup(name, &key, &stable_name);
	lockdep_set_class_and_name(native, key, stable_name);

	/* Reports once if the named lock class table is full. */
	if (overflowed)
		ikvf_lock_warn_overflow();

	/* Succeeded: mutex is unlocked and ready. */
	return 0;
}

/*
 * Acquires a sleeping mutex uninterruptibly.
 */
void
ikvf_mutex_lock(
	struct ikvf_mutex *mutex)
{
	struct mutex *native;

	/* Ignores a missing mutex pointer. */
	if (mutex == NULL)
		return;

	/* Acquires the backing Linux mutex. */
	native = (struct mutex *)mutex->space;
	mutex_lock(native);
}

/*
 * Attempts to acquire a mutex without sleeping.
 *
 * Returns 1 when acquired and 0 when already held.
 */
int
ikvf_mutex_trylock(
	struct ikvf_mutex *mutex)
{
	struct mutex *native;
	int acquired;

	/* Reports failure for a missing mutex pointer. */
	if (mutex == NULL)
		return 0;

	/* Tries to claim the backing Linux mutex without blocking. */
	native = (struct mutex *)mutex->space;
	acquired = mutex_trylock(native);
	if (acquired != 0)
		return 1;

	/* Mutex is currently held by another thread. */
	return 0;
}

/*
 * Releases a held sleeping mutex.
 */
void
ikvf_mutex_unlock(
	struct ikvf_mutex *mutex)
{
	struct mutex *native;

	/* Ignores a missing mutex pointer. */
	if (mutex == NULL)
		return;

	/* Releases the backing Linux mutex. */
	native = (struct mutex *)mutex->space;
	mutex_unlock(native);
}

/*
 * Reports how many named lockdep class slots are currently allocated.
 */
unsigned int
ikvf_lock_class_count(void)
{
	unsigned long flags;
	unsigned int count;

	/* Samples the allocated slot count under the table lock. */
	raw_spin_lock_irqsave(&ikvf_lock_table_lock, flags);

	count = ikvf_lock_class_used;

	raw_spin_unlock_irqrestore(&ikvf_lock_table_lock, flags);

	/* Reports the number of active named classes. */
	return count;
}

/*
 * Finds the slot index of a lock class name, or returns -1 if not present.
 */
int
ikvf_lock_class_slot(
	const char *name)
{
	char normalized[IKVF_LOCK_NAME_MAX];
	unsigned long flags;
	unsigned int index;
	int found;
	int different;

	/* Normalizes the query name to match table storage. */
	ikvf_lock_copy_name(normalized, name);
	found = -1;

	/* Searches the named class table under the table lock. */
	raw_spin_lock_irqsave(&ikvf_lock_table_lock, flags);

	for (index = 0U; index < ikvf_lock_class_used; index++) {
		different = strcmp(ikvf_lock_classes[index].name, normalized);
		if (different == 0) {
			found = (int)index;
			break;
		}
	}

	raw_spin_unlock_irqrestore(&ikvf_lock_table_lock, flags);

	/* Reports -1 when the name is not in the table. */
	if (found < 0)
		return -1;

	/* Succeeded: reports the matching slot index. */
	return found;
}

/* Copies at most 63 characters of source into destination, falling back if empty. */
static void
ikvf_lock_copy_name(
	char *destination,
	const char *source)
{
	const char *chosen;
	size_t index;

	/* Substitutes a stable fallback for a missing or empty lock name. */
	chosen = ikvf_lock_unnamed;
	if (source != NULL && source[0] != '\0')
		chosen = source;

	/* Copies up to 63 bytes and terminates with NUL. */
	for (index = 0U; index + 1U < IKVF_LOCK_NAME_MAX; index++) {
		if (chosen[index] == '\0')
			break;
		destination[index] = chosen[index];
	}
	destination[index] = '\0';
}

/* Looks up or allocates a module-owned lockdep class entry by name string. */
static bool
ikvf_lock_class_lookup(
	const char *name,
	struct lock_class_key **key_out,
	const char **name_out)
{
	char normalized[IKVF_LOCK_NAME_MAX];
	unsigned long flags;
	unsigned int index;
	unsigned int slot;
	int different;
	bool overflowed;

	/* Normalizes the requested name to at most 63 characters. */
	ikvf_lock_copy_name(normalized, name);
	overflowed = false;

	/* Searches existing classes or claims a fresh slot under the table lock. */
	raw_spin_lock_irqsave(&ikvf_lock_table_lock, flags);

	for (index = 0U; index < ikvf_lock_class_used; index++) {
		different = strcmp(ikvf_lock_classes[index].name, normalized);
		if (different == 0) {
			*key_out = &ikvf_lock_classes[index].key;
			*name_out = ikvf_lock_classes[index].name;
			raw_spin_unlock_irqrestore(&ikvf_lock_table_lock, flags);
			return false;
		}
	}

	if (ikvf_lock_class_used < IKVF_LOCK_CLASS_MAX) {
		slot = ikvf_lock_class_used;
		memcpy(ikvf_lock_classes[slot].name, normalized, sizeof(normalized));
		ikvf_lock_class_used++;
		*key_out = &ikvf_lock_classes[slot].key;
		*name_out = ikvf_lock_classes[slot].name;
	} else {
		*key_out = &ikvf_lock_overflow_key;
		*name_out = ikvf_lock_overflow_name;
		overflowed = true;
	}

	raw_spin_unlock_irqrestore(&ikvf_lock_table_lock, flags);

	/* Reports whether the shared overflow class was used. */
	return overflowed;
}

/* Logs once when more than 64 distinct lock class names are initialized. */
static void
ikvf_lock_warn_overflow(void)
{
	/* Emits a single notice without triggering kernel oops/warning patterns. */
	pr_warn_once("ikvf: lock class table full (%u entries); sharing %s\n",
		     IKVF_LOCK_CLASS_MAX,
		     ikvf_lock_overflow_name);
}

/* Performs one-time initialization for a statically zero-initialized spinlock. */
static void
ikvf_spin_ensure_init(
	struct ikvf_spinlock *lock)
{
	struct lock_class_key *key;
	const char *stable_name;
	spinlock_t *native;
	unsigned long flags;
	unsigned ready;
	bool overflowed;

	/* Takes the fast path once initialization has been published. */
	ready = smp_load_acquire(&lock->ready);
	if (ready != 0U)
		return;

	overflowed = false;

	/* Serializes concurrent first-time initialization of the same static lock. */
	raw_spin_lock_irqsave(&ikvf_spin_init_lock, flags);

	if (lock->ready == 0U) {
		native = (spinlock_t *)lock->space;
		spin_lock_init(native);
		overflowed = ikvf_lock_class_lookup(lock->name, &key, &stable_name);
		lockdep_set_class_and_name(native, key, stable_name);
		smp_store_release(&lock->ready, 1U);
	}

	raw_spin_unlock_irqrestore(&ikvf_spin_init_lock, flags);

	/* Reports once if the named lock class table overflowed. */
	if (overflowed)
		ikvf_lock_warn_overflow();
}
