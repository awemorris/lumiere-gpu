/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * A small program that stands in for a kernel, to try the loader and the SBI
 * firmware without an operating system: it reports over the SBI debug console
 * what they handed it.  Built with REPORT_RATES it also reports the clock
 * rates of the tree and the counter's rate the firmware took, read from the
 * firmware's memory at FIRMWARE_TIMEBASE, and times bytes it sends on the
 * serial port itself with the counter.
 *
 * It runs at the physical address with translation off although it is linked
 * higher, so every access to its own data is relative to the program counter.
 */

#include <stddef.h>
#include <stdint.h>

/* The SBI extensions used. */
#define SBI_HSM			0x48534DUL
#define SBI_DBCN		0x4442434EUL
#define SBI_HSM_HART_START	0UL
#define SBI_DBCN_WRITE_BYTE	2UL

/* The tokens of a device tree's structure block. */
#define FDT_BEGIN_NODE		1U
#define FDT_END_NODE		2U
#define FDT_PROP		3U
#define FDT_NOP			4U

/* The bits of mtime the second hart is waited for, 20 ms at 200 MHz. */
#define HART_WAIT_TICKS		4000000UL

extern const uint8_t payload_data[];
extern const uint8_t payload_data_end[];
extern const uint8_t payload_zero[];
extern const uint8_t payload_zero_end[];
extern void payload_hart1_entry(void);

/* Written by hart 1. */
volatile uint64_t payload_hart1_flag;

/* The table of the CRC, built when first needed. */
static uint32_t crc_table[256];

/* What the walk of the tree found in /chosen. */
struct chosen {
	const uint8_t *bootargs;
	uint32_t bootargs_bytes;
	uint64_t initrd_start;
	uint64_t initrd_end;
};

void payload_main(uint64_t hart, const uint8_t *tree);

/* Calls the firmware. */
static long
sbi_call(
	unsigned long extension,
	unsigned long function,
	unsigned long argument0,
	unsigned long argument1,
	unsigned long argument2)
{
	register unsigned long a0 __asm__("a0") = argument0;
	register unsigned long a1 __asm__("a1") = argument1;
	register unsigned long a2 __asm__("a2") = argument2;
	register unsigned long a6 __asm__("a6") = function;
	register unsigned long a7 __asm__("a7") = extension;

	__asm__ volatile("ecall" : "+r"(a0), "+r"(a1) : "r"(a2), "r"(a6), "r"(a7) : "memory");
	return (long)a0;
}

/* Writes a string to the debug console, byte by byte. */
static void
put(
	const char *text)
{
	while (*text != '\0') {
		sbi_call(SBI_DBCN, SBI_DBCN_WRITE_BYTE, (uint8_t)*text, 0, 0);
		text++;
	}
}

/* Writes a number as a fixed count of hexadecimal digits. */
static void
put_hex(
	uint64_t value,
	unsigned digits)
{
	char text[17];
	unsigned index;
	unsigned digit;

	for (index = digits; index != 0U; index--) {
		digit = (unsigned)(value & 15U);
		text[index - 1U] = (char)(digit < 10U ? '0' + digit : 'a' + digit - 10U);
		value >>= 4;
	}
	text[digits] = '\0';
	put(text);
}

/* The CRC-32 of IEEE 802.3, as zlib computes it. */
static uint32_t
crc32(
	const uint8_t *bytes,
	uint64_t count)
{
	uint32_t value;
	uint32_t entry;
	uint64_t index;
	unsigned bit;

	if (crc_table[1] == 0U) {
		for (index = 0; index < 256U; index++) {
			entry = (uint32_t)index;
			for (bit = 0; bit < 8U; bit++)
				entry = (entry >> 1) ^ (0xEDB88320U & (0U - (entry & 1U)));
			crc_table[index] = entry;
		}
	}

	value = 0xFFFFFFFFU;
	for (index = 0; index < count; index++)
		value = (value >> 8) ^ crc_table[(value ^ bytes[index]) & 0xFFU];
	return value ^ 0xFFFFFFFFU;
}

/* Reads a big-endian 32-bit word. */
static uint32_t
be32(
	const uint8_t *bytes)
{
	return (uint32_t)bytes[0] << 24 | (uint32_t)bytes[1] << 16 |
	    (uint32_t)bytes[2] << 8 | bytes[3];
}

/* Whether two strings are equal. */
static int
same(
	const uint8_t *text,
	const char *other)
{
	while (*text != '\0' && (char)*text == *other) {
		text++;
		other++;
	}
	return *text == '\0' && *other == '\0';
}

/* Walks the structure block and keeps the properties of /chosen. */
static void
read_chosen(
	const uint8_t *tree,
	struct chosen *found)
{
	const uint8_t *at;
	const uint8_t *strings;
	const uint8_t *name;
	uint32_t token;
	uint32_t length;
	unsigned depth;
	int inside;
	unsigned index;
	uint64_t value;

	found->bootargs = NULL;
	found->bootargs_bytes = 0;
	found->initrd_start = 0;
	found->initrd_end = 0;
	at = tree + be32(tree + 8);
	strings = tree + be32(tree + 12);
	depth = 0;
	inside = 0;
	for (;;) {
		token = be32(at);
		at += 4;
		if (token == FDT_BEGIN_NODE) {
			depth++;
			if (depth == 2U)
				inside = same(at, "chosen");
			while (*at != '\0')
				at++;
			at = tree + (((at - tree) + 4) & ~(ptrdiff_t)3);
		} else if (token == FDT_END_NODE) {
			depth--;
			if (depth < 2U)
				inside = 0;
			if (depth == 0U)
				break;
		} else if (token == FDT_PROP) {
			length = be32(at);
			name = strings + be32(at + 4);
			at += 8;
			if (inside && depth == 2U) {
				value = 0;
				for (index = 0; index < length && index < 8U; index++)
					value = value << 8 | at[index];
				if (same(name, "bootargs")) {
					found->bootargs = at;
					found->bootargs_bytes = length;
				} else if (same(name, "linux,initrd-start")) {
					found->initrd_start = value;
				} else if (same(name, "linux,initrd-end")) {
					found->initrd_end = value;
				}
			}
			at += (length + 3U) & ~3U;
		} else if (token != FDT_NOP) {
			break;
		}
	}
}

#ifdef REPORT_RATES
/* The serial port's transmit and line status registers. */
#define UART_THR		((volatile uint32_t *)0x10000000UL)
#define UART_LSR		((volatile uint32_t *)0x10000014UL)
#define UART_LSR_THRE		0x20U
#define UART_LSR_TEMT		0x40U

/*
 * The time of 16 bytes of 10 bits at 115740 bits a second is 1382 us; the
 * counter's reading of it is taken within about one bit.
 */
#define SERIAL_US_LOW		1370UL
#define SERIAL_US_HIGH		1400UL

/*
 * Sends 16 bytes on the serial port and says whether the counter, at the rate
 * the tree gives, agrees with the time they take on the line.
 */
static void
time_serial(
	uint32_t timebase)
{
	const char *text = "0123456789abcdef";
	uint64_t begin;
	uint64_t end;
	uint64_t microseconds;

	put("payload: raw ");
	while ((*UART_LSR & UART_LSR_TEMT) == 0U)
		;
	__asm__ volatile("csrr %0, time" : "=r"(begin));
	while (*text != '\0') {
		while ((*UART_LSR & UART_LSR_THRE) == 0U)
			;
		*UART_THR = (uint8_t)*text;
		text++;
	}
	while ((*UART_LSR & UART_LSR_TEMT) == 0U)
		;
	__asm__ volatile("csrr %0, time" : "=r"(end));
	put("\r\n");

	microseconds = (end - begin) * 1000000UL / timebase;
	if (microseconds >= SERIAL_US_LOW && microseconds <= SERIAL_US_HIGH) {
		put("payload: counter agrees with the serial clock\r\n");
	} else {
		put("payload: counter disagrees with the serial clock, us ");
		put_hex(microseconds, 8);
		put("\r\n");
	}
}

/* Reports every frequency property of the tree, with its node's name. */
static void
report_rates(
	const uint8_t *tree)
{
	const uint8_t *at;
	const uint8_t *strings;
	const uint8_t *name;
	const uint8_t *node;
	uint32_t token;
	uint32_t length;
	uint32_t timebase;

	at = tree + be32(tree + 8);
	strings = tree + be32(tree + 12);
	node = (const uint8_t *)"";
	timebase = 0;
	for (;;) {
		token = be32(at);
		at += 4;
		if (token == FDT_BEGIN_NODE) {
			node = at;
			while (*at != '\0')
				at++;
			at = tree + (((at - tree) + 4) & ~(ptrdiff_t)3);
		} else if (token == FDT_PROP) {
			length = be32(at);
			name = strings + be32(at + 4);
			at += 8;
			if (length == 4U && (same(name, "timebase-frequency") ||
			    same(name, "clock-frequency"))) {
				put("payload: rate ");
				put((const char *)node);
				put(" ");
				put((const char *)name);
				put(" ");
				put_hex(be32(at), 8);
				put("\r\n");
				if (same(name, "timebase-frequency"))
					timebase = be32(at);
			}
			at += (length + 3U) & ~3U;
		} else if (token != FDT_END_NODE && token != FDT_NOP) {
			break;
		}
	}

	put("payload: firmware timebase ");
	put_hex(*(const volatile uint32_t *)(uintptr_t)FIRMWARE_TIMEBASE, 8);
	put("\r\n");
	if (timebase != 0U)
		time_serial(timebase);
}
#endif

/* Starts hart 1 and waits for it to say it came. */
static void
start_hart1(void)
{
	uint64_t begin;
	uint64_t now;
	long error;

	error = sbi_call(SBI_HSM, SBI_HSM_HART_START, 1, (unsigned long)payload_hart1_entry, 0);
	if (error != 0) {
		put("payload: hart 1 not started, error ");
		put_hex((uint64_t)error, 16);
		put("\r\n");
		return;
	}

	__asm__ volatile("csrr %0, time" : "=r"(begin));
	while (payload_hart1_flag != 2U) {
		__asm__ volatile("csrr %0, time" : "=r"(now));
		if (now - begin > HART_WAIT_TICKS) {
			put("payload: hart 1 did not come\r\n");
			return;
		}
	}
	put("payload: hart 1 up\r\n");
}

/*
 * The payload's report, one line a fact.
 */
void
payload_main(
	uint64_t hart,
	const uint8_t *tree)
{
	struct chosen found;
	const uint8_t *byte;
	uint32_t index;
	char line[2];
	int zero;

	/* Looks at bss before anything writes near it. */
	zero = 1;
	for (byte = payload_zero; byte < payload_zero_end; byte++) {
		if (*byte != 0U)
			zero = 0;
	}

	put("payload: hart ");
	line[0] = (char)('0' + hart % 10U);
	line[1] = '\0';
	put(line);
	put("\r\npayload: dtb ");
	put_hex(be32(tree), 8);
	put("\r\n");

	read_chosen(tree, &found);
	put("payload: bootargs ");
	for (index = 0; index < found.bootargs_bytes && found.bootargs[index] != '\0'; index++) {
		line[0] = (char)found.bootargs[index];
		line[1] = '\0';
		put(line);
	}
	put("\r\n");

	if (found.initrd_end > found.initrd_start) {
		put("payload: initrd 0x");
		put_hex(found.initrd_start, 16);
		put("-0x");
		put_hex(found.initrd_end, 16);
		put(" crc ");
		put_hex(crc32((const uint8_t *)(uintptr_t)found.initrd_start,
		    found.initrd_end - found.initrd_start), 8);
		put("\r\n");
	} else {
		put("payload: initrd none\r\n");
	}

	put(zero ? "payload: bss zero\r\n" : "payload: bss not zero\r\n");
	put("payload: data crc ");
	put_hex(crc32(payload_data, (uint64_t)(payload_data_end - payload_data)), 8);
	put("\r\n");

	start_hart1();
#ifdef REPORT_RATES
	report_rates(tree);
#endif
	put("payload: done\r\n");
}
