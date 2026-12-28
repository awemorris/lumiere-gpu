/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Freestanding memory fill and copy routines for the UEFI driver image.
 */

#include <stddef.h>
#include <stdint.h>

void *memset(void *destination, int value, size_t size);
void *memcpy(void *destination, const void *source, size_t size);

/*
 * Fills a byte range with a repeated byte value.
 *
 * The byte-by-byte loop satisfies compiler-generated block clear calls in
 * a freestanding PE32+ image without a C library.
 */
void *
memset(
	void *destination,
	int value,
	size_t size)
{
	uint8_t *bytes;
	size_t index;

	/* Writes the byte value across the requested range. */
	bytes = (uint8_t *)destination;
	for (index = 0U; index < size; index++)
		bytes[index] = (uint8_t)value;

	/* Succeeded: returns the start of the filled buffer. */
	return destination;
}

/*
 * Copies a non-overlapping byte range from source to destination.
 *
 * The byte-by-byte loop satisfies compiler-generated structure copies in
 * a freestanding PE32+ image without a C library.
 */
void *
memcpy(
	void *destination,
	const void *source,
	size_t size)
{
	uint8_t *dst;
	const uint8_t *src;
	size_t index;

	/* Copies each byte in order. */
	dst = (uint8_t *)destination;
	src = (const uint8_t *)source;
	for (index = 0U; index < size; index++)
		dst[index] = src[index];

	/* Succeeded: returns the start of the destination buffer. */
	return destination;
}
