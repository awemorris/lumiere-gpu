/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Thin user-space kapi runtime backing the mirrored SPIR-V and GSI1 shader
 * compilers for standalone compile-time and heap-peak measurement.
 */

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Magic tag stored in allocation headers to validate tracked frees. */
#define IKVF_CT_ALLOC_MAGIC	0x494B564655535231ULL

/*
 * Header prepended to every tracked compiler heap allocation so live and
 * peak allocation sizes are measured without platform-specific hooks.
 */
struct ikvf_ct_alloc_hdr {
	size_t bytes;
	uint64_t magic;
};

/* Current live heap bytes allocated by the compiler via kapi. */
static size_t ct_heap_live;

/* Peak live heap bytes observed since the last ikvf_ct_reset_heap() call. */
static size_t ct_heap_peak;

void ikvf_ct_reset_heap(void);
size_t ikvf_ct_heap_peak(void);
int ikvf_kern_memcmp(const void *left, const void *right, size_t count);
size_t ikvf_kern_strlen(const char *string);
int ikvf_kern_snprintf(char *buffer, size_t capacity, const char *format, ...);
void *ikvf_kern_malloc(size_t size);
void *ikvf_kern_calloc(size_t count, size_t size);
void ikvf_kern_free(void *pointer);
void ikvf_kern_logf(const char *format, ...);
void ikvf_refcount_bug(const char *what);

static void ct_record_alloc(size_t bytes);
static void ct_record_free(size_t bytes);

/*
 * Resets the peak heap watermark to the currently live allocation total.
 */
void
ikvf_ct_reset_heap(void)
{
	/* Starts peak measurement from whatever remains live now. */
	ct_heap_peak = ct_heap_live;
}

/*
 * Reports the peak live heap bytes observed since the last reset.
 */
size_t
ikvf_ct_heap_peak(void)
{
	/* Returns the highest observed live allocation total. */
	return ct_heap_peak;
}

/*
 * Compares count bytes between left and right like memcmp().
 */
int
ikvf_kern_memcmp(
	const void *left,
	const void *right,
	size_t count)
{
	int diff;

	/* Delegates byte comparison to libc memcmp(). */
	diff = memcmp(left, right, count);

	/* Reports ordering result. */
	return diff;
}

/*
 * Returns the length of a NUL-terminated string.
 */
size_t
ikvf_kern_strlen(
	const char *string)
{
	size_t length;

	/* Delegates length scan to libc strlen(). */
	length = strlen(string);

	/* Reports string byte length. */
	return length;
}

/*
 * Formats a string into buffer using standard vsnprintf().
 */
int
ikvf_kern_snprintf(
	char *buffer,
	size_t capacity,
	const char *format,
	...)
{
	va_list args;
	int written;

	/* Formats variadic arguments into buffer. */
	va_start(args, format);
	written = vsnprintf(buffer, capacity, format, args);
	va_end(args);

	/* Reports required byte length. */
	return written;
}

/*
 * Allocates size bytes from the C heap and updates peak heap statistics.
 */
void *
ikvf_kern_malloc(
	size_t size)
{
	struct ikvf_ct_alloc_hdr *hdr;
	size_t total;

	/* Matches kernel kmem contract: zero-byte requests return NULL. */
	if (size == 0U)
		return NULL;
	if (size > SIZE_MAX - sizeof(*hdr))
		return NULL;

	/* Allocates header plus payload from the user C heap. */
	total = sizeof(*hdr) + size;
	hdr = malloc(total);
	if (hdr == NULL)
		return NULL;

	/* Tags header and updates live/peak watermarks. */
	hdr->bytes = size;
	hdr->magic = IKVF_CT_ALLOC_MAGIC;
	ct_record_alloc(size);

	/* Succeeded: returns aligned payload pointer past header. */
	return (void *)(hdr + 1);
}

/*
 * Allocates zeroed count * size bytes and updates peak heap statistics.
 */
void *
ikvf_kern_calloc(
	size_t count,
	size_t size)
{
	struct ikvf_ct_alloc_hdr *hdr;
	size_t payload;
	size_t total;

	/* Rejects zero size or multiplication overflow. */
	if (count == 0U || size == 0U)
		return NULL;
	if (count > (SIZE_MAX - sizeof(*hdr)) / size)
		return NULL;

	/* Allocates zeroed header plus payload. */
	payload = count * size;
	total = sizeof(*hdr) + payload;
	hdr = calloc(1U, total);
	if (hdr == NULL)
		return NULL;

	/* Tags header and updates live/peak watermarks. */
	hdr->bytes = payload;
	hdr->magic = IKVF_CT_ALLOC_MAGIC;
	ct_record_alloc(payload);

	/* Succeeded: returns zeroed payload pointer. */
	return (void *)(hdr + 1);
}

/*
 * Releases an allocation created by ikvf_kern_malloc() or ikvf_kern_calloc().
 */
void
ikvf_kern_free(
	void *pointer)
{
	struct ikvf_ct_alloc_hdr *hdr;

	/* Ignores NULL pointers per kmem contract. */
	if (pointer == NULL)
		return;

	/* Validates header magic before updating live bytes and freeing. */
	hdr = ((struct ikvf_ct_alloc_hdr *)pointer) - 1;
	if (hdr->magic == IKVF_CT_ALLOC_MAGIC) {
		ct_record_free(hdr->bytes);
		hdr->magic = 0ULL;
	}
	free(hdr);
}

/*
 * Prints diagnostic log output to stderr.
 */
void
ikvf_kern_logf(
	const char *format,
	...)
{
	va_list args;

	/* Forwards log line to stderr. */
	va_start(args, format);
	vfprintf(stderr, format, args);
	va_end(args);
}

/*
 * Reports refcount misuse if triggered during user-space compiler execution.
 */
void
ikvf_refcount_bug(
	const char *what)
{
	/* Logs refcount violation name to stderr. */
	fprintf(stderr, "ikvf-ct: refcount bug: %s\n", what != NULL ? what : "unknown");
}

/* Updates live and peak heap byte counters on allocation. */
static void
ct_record_alloc(
	size_t bytes)
{
	/* Adds allocation size and advances peak watermark if exceeded. */
	ct_heap_live += bytes;
	if (ct_heap_live > ct_heap_peak)
		ct_heap_peak = ct_heap_live;
}

/* Updates live heap byte counter on deallocation. */
static void
ct_record_free(
	size_t bytes)
{
	/* Subtracts released size while guarding against underflow. */
	if (bytes <= ct_heap_live)
		ct_heap_live -= bytes;
	else
		ct_heap_live = 0U;
}
