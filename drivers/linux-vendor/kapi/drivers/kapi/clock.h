/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Clock and tick conversion interface for mirrored driver sources.
 */

#ifndef IKVF_KAPI_CLOCK_H
#define IKVF_KAPI_CLOCK_H

#include <stdbool.h>
#include <stdint.h>

#include "../../../shim/ikvf-abi.h"

#define clock_ticks		ikvf_clock_ticks
#define kern_ms_to_ticks	ikvf_kern_ms_to_ticks
#define kern_ns_to_ticks	ikvf_kern_ns_to_ticks
#define kern_ticks_to_ms	ikvf_kern_ticks_to_ms
#define kern_ticks_to_ns	ikvf_kern_ticks_to_ns
#define kern_rtc_read_counter	ikvf_kern_rtc_read_counter

#endif
