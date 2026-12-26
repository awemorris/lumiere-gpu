/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The boot parameter record the loader hands the kernel: the command line the
 * kernel reads, behind a header that says it is one.  The values and the
 * layout are the kernel's.
 */

#ifndef KERN_BOOTLOADER_MP1_BOOT_PARAMETERS_H
#define KERN_BOOTLOADER_MP1_BOOT_PARAMETERS_H

#include <stdint.h>

/* The most characters the command line holds, and the bytes its text takes with the final zero. */
#define KERN_BOOT_PARAMETERS_TEXT_MAX			3071
#define KERN_BOOT_PARAMETERS_STORAGE_SIZE		(KERN_BOOT_PARAMETERS_TEXT_MAX + 1)

/* The record's magic, its version and the flag that says the text is there. */
#define KERN_BOOT_PARAMETER_RECORD_MAGIC		0x31525042
#define KERN_BOOT_PARAMETER_RECORD_VERSION		1
#define KERN_BOOT_PARAMETER_RECORD_FLAG_TEXT		(1 << 0)

/* The bytes of the header, and of the whole record. */
#define KERN_BOOT_PARAMETER_RECORD_HEADER_SIZE		16
#define KERN_BOOT_PARAMETER_RECORD_SIZE 		(KERN_BOOT_PARAMETER_RECORD_HEADER_SIZE + KERN_BOOT_PARAMETERS_STORAGE_SIZE)

/*
 * One boot parameter record, as the loader builds it and the kernel reads it.
 * It is packed, so that the text follows the header without padding.
 */
struct kern_boot_parameter_record {
	uint32_t magic;
	uint16_t version;
	uint16_t size;
	uint16_t flags;
	uint16_t length;
	uint32_t reserved;
	char text[KERN_BOOT_PARAMETERS_STORAGE_SIZE];
} __attribute__((packed));

#endif
