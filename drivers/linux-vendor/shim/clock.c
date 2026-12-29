/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Monotonic clock and saturating tick conversions.
 *
 * One shim tick equals one nanosecond.  Conversions into ticks round up and
 * saturate at UINT64_MAX; conversions out of ticks round down.
 */

#include <linux/ktime.h>

#include "ikvf-abi.h"

/* Number of nanoseconds (ticks) in one millisecond. */
#define IKVF_NS_PER_MS		1000000ULL

/* Maximum unsigned 64-bit tick value used for saturation. */
#define IKVF_U64_MAX		(~(ikvf_u64)0ULL)

/*
 * Reads the monotonic clock in shim ticks (nanoseconds).
 */
ikvf_u64
ikvf_clock_ticks(void)
{
	u64 nanoseconds;

	/* Samples the Linux monotonic clock in nanoseconds. */
	nanoseconds = ktime_get_ns();

	/* Reports monotonic nanoseconds directly as ticks. */
	return (ikvf_u64)nanoseconds;
}

/*
 * Converts milliseconds to ticks, saturating at UINT64_MAX on overflow.
 */
ikvf_u64
ikvf_kern_ms_to_ticks(
	ikvf_u64 milliseconds)
{
	ikvf_u64 ticks;

	/* Saturates when multiplying by 1,000,000 would overflow 64 bits. */
	if (milliseconds > IKVF_U64_MAX / IKVF_NS_PER_MS)
		return IKVF_U64_MAX;

	/* Scales milliseconds to nanosecond ticks exactly. */
	ticks = milliseconds * IKVF_NS_PER_MS;

	/* Succeeded: reports the exact tick count. */
	return ticks;
}

/*
 * Converts nanoseconds to ticks (identity at 1 tick per nanosecond).
 */
ikvf_u64
ikvf_kern_ns_to_ticks(
	ikvf_u64 nanoseconds)
{
	/* One tick equals one nanosecond, so the count is unchanged. */
	return nanoseconds;
}

/*
 * Converts ticks to whole milliseconds, rounding down.
 */
ikvf_u64
ikvf_kern_ticks_to_ms(
	ikvf_u64 ticks)
{
	ikvf_u64 milliseconds;

	/* Divides nanosecond ticks by 1,000,000 with truncation toward zero. */
	milliseconds = ticks / IKVF_NS_PER_MS;

	/* Succeeded: reports elapsed whole milliseconds. */
	return milliseconds;
}

/*
 * Converts ticks to nanoseconds (identity at 1 tick per nanosecond).
 */
ikvf_u64
ikvf_kern_ticks_to_ns(
	ikvf_u64 ticks)
{
	/* One tick equals one nanosecond, so the count is unchanged. */
	return ticks;
}
