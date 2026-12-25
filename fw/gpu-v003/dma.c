/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * dma.c: line DMA and packet reader for the CP firmware (GHCI_ONLY=1).
 *
 * A write is complete when DMA_STATUS reports no busy copy and no unanswered
 * write; fw_dma_write64 waits for completion so writes are visible before
 * returning.
 */

#include "fw.h"
#include "hw.h"

static uint8_t reader_buffer[FW_READER_LINES * FW_LINE_BYTES] __attribute__((aligned(FW_LINE_BYTES)));
static uint64_t reader_base = 1;
static uint32_t reader_valid;

static uint8_t bounce_lines[FW_BOUNCE_BYTES] __attribute__((aligned(FW_LINE_BYTES)));
static uint32_t dma_mode;

static int dma_wait(void);
static uint32_t dma_go_bits(void);
static int reader_fill(struct fw_reader *reader, uint64_t address);
static void reader_bytes(struct fw_reader *reader, void *dst, uint32_t bytes) __attribute__((noinline));

int
fw_dma_read64(
	uint64_t address,
	void *dmem,
	uint32_t lines)
{
	int error;

#ifdef FW_HOST
	error = hw_host_dma(address, dmem, lines, dma_go_bits());
	return (error != 0) ? -1 : 0;
#endif

	hw_write(HW_DMA_AMB_HI, (uint32_t)(address >> 32));
	hw_write(HW_DMA_AMB, (uint32_t)address);
	hw_write(HW_DMA_MEM, (uint32_t)(uintptr_t)dmem - HW_DMEM_BASE);
	hw_write(HW_DMA_GO, dma_go_bits() | lines);

	error = dma_wait();
	return (error != 0) ? -1 : 0;
}

int
fw_dma_read(
	uint32_t address,
	void *dmem,
	uint32_t lines)
{
	return fw_dma_read64((uint64_t)address, dmem, lines);
}

int
fw_dma_write64(
	uint64_t address,
	const void *dmem,
	uint32_t lines)
{
	int error;

#ifdef FW_HOST
	error = hw_host_dma(address, (void *)(uintptr_t)dmem, lines, dma_go_bits() | HW_DMA_GO_WRITE);
	return (error != 0) ? -1 : 0;
#endif

	hw_write(HW_DMA_AMB_HI, (uint32_t)(address >> 32));
	hw_write(HW_DMA_AMB, (uint32_t)address);
	hw_write(HW_DMA_MEM, (uint32_t)(uintptr_t)dmem - HW_DMEM_BASE);
	hw_write(HW_DMA_GO, dma_go_bits() | HW_DMA_GO_WRITE | lines);

	error = dma_wait();
	return (error != 0) ? -1 : 0;
}

int
fw_dma_write(
	uint32_t address,
	const void *dmem,
	uint32_t lines)
{
	return fw_dma_write64((uint64_t)address, dmem, lines);
}

int
fw_copy_in64(
	uint64_t address,
	void *dst,
	uint32_t bytes)
{
	uint8_t *to = dst;
	uint32_t part;

	while (bytes > 0) {
		uint32_t off = (uint32_t)address & (FW_LINE_BYTES - 1u);
		uint64_t line = address & ~(uint64_t)(FW_LINE_BYTES - 1u);
		uint32_t max_part = FW_BOUNCE_BYTES - off;
		uint32_t lines;
		part = (bytes > max_part) ? max_part : bytes;
		lines = (off + part + FW_LINE_BYTES - 1u) / FW_LINE_BYTES;
		if (fw_dma_read64(line, bounce_lines, lines) != 0)
			return -1;
		memcpy(to, bounce_lines + off, part);
		to += part;
		address += part;
		bytes -= part;
	}
	return 0;
}

int
fw_copy_in(
	uint32_t address,
	void *dst,
	uint32_t bytes)
{
	return fw_copy_in64((uint64_t)address, dst, bytes);
}

int
fw_copy_in64_nc(
	uint64_t address,
	void *dst,
	uint32_t bytes)
{
	uint32_t old_mode = fw_dma_mode(FW_DMA_NOCACHE);
	int err = fw_copy_in64(address, dst, bytes);
	(void)fw_dma_mode(old_mode);
	return err;
}

int
fw_copy_out64(
	uint64_t address,
	const void *src,
	uint32_t bytes)
{
	const uint8_t *from = src;
	uint32_t part;

	while (bytes > 0) {
		uint32_t off = (uint32_t)address & (FW_LINE_BYTES - 1u);
		uint64_t line = address & ~(uint64_t)(FW_LINE_BYTES - 1u);
		uint32_t max_part = FW_BOUNCE_BYTES - off;
		uint32_t total, lines_bytes, lines;
		part = (bytes > max_part) ? max_part : bytes;
		total = off + part;
		lines_bytes = FW_ROUND_LINES(total);
		if (off != 0u) {
			if (fw_dma_read64(line, bounce_lines, 1u) != 0)
				return -1;
		}
		if ((total & (FW_LINE_BYTES - 1u)) != 0u &&
		    (off == 0u || lines_bytes > FW_LINE_BYTES)) {
			uint32_t tail_off = lines_bytes - FW_LINE_BYTES;
			if (fw_dma_read64(line + tail_off, bounce_lines + tail_off, 1u) != 0)
				return -1;
		}
		memcpy(bounce_lines + off, from, part);
		lines = (total + FW_LINE_BYTES - 1u) / FW_LINE_BYTES;
		if (fw_dma_write64(line, bounce_lines, lines) != 0)
			return -1;
		from += part;
		address += part;
		bytes -= part;
	}
	return 0;
}

int
fw_copy_out(
	uint32_t address,
	const void *src,
	uint32_t bytes)
{
	return fw_copy_out64((uint64_t)address, src, bytes);
}

int
fw_copy_out64_nc(
	uint64_t address,
	const void *src,
	uint32_t bytes)
{
	uint32_t old_mode = fw_dma_mode(FW_DMA_NOCACHE);
	int err = fw_copy_out64(address, src, bytes);
	(void)fw_dma_mode(old_mode);
	return err;
}

void
fw_reader_init(
	struct fw_reader *reader,
	uint64_t address,
	uint32_t bytes)
{
	reader_base = 1;
	reader->addr = address;
	reader->end = address + (uint64_t)bytes;
	reader->mem = NULL;
	reader->error = (reader->end < address) ? 1 : 0;
}

void
fw_reader_init_mem(
	struct fw_reader *reader,
	const void *buf,
	uint32_t bytes)
{
	reader->addr = 0ull;
	reader->end = (uint64_t)bytes;
	reader->mem = (const uint8_t *)buf;
	reader->error = (buf == NULL && bytes != 0u) ? 1 : 0;
}

uint32_t
fw_reader_u32(
	struct fw_reader *reader)
{
	uint32_t value;
	uint32_t offset;

	offset = (uint32_t)(reader->addr - reader_base);
	if (!reader->error &&
	    reader->mem == NULL &&
	    (reader->addr & 3u) == 0 &&
	    reader_base != 1 &&
	    reader->addr >= reader_base &&
	    offset + 4u <= reader_valid &&
	    reader->end - reader->addr >= 4u) {
		value = *(const uint32_t *)(const void *)&reader_buffer[offset];
		reader->addr += 4;
		return value;
	}

	value = 0;
	reader_bytes(reader, &value, 4);
	return value;
}

uint64_t
fw_reader_u64(
	struct fw_reader *reader)
{
	uint32_t low = fw_reader_u32(reader);
	uint32_t high = fw_reader_u32(reader);

	return (uint64_t)high << 32 | low;
}

void
fw_reader_words(
	struct fw_reader *reader,
	uint32_t *dst,
	uint32_t count)
{
	uint32_t index;

	for (index = 0; index < count; index++)
		dst[index] = fw_reader_u32(reader);
}

void
fw_reader_skip(
	struct fw_reader *reader,
	uint32_t bytes)
{
	if (reader->error)
		return;
	if (bytes > reader->end - reader->addr) {
		reader->error = 1;
		return;
	}
	reader->addr += bytes;
}

uint32_t
fw_dma_mode(
	uint32_t mode)
{
	uint32_t old = dma_mode;

	dma_mode = mode;
	return old;
}

uint32_t
fw_dma_mode_get(void)
{
	return dma_mode;
}

static uint32_t
dma_go_bits(void)
{
	uint32_t bits = 0;

	if ((dma_mode & FW_DMA_CHK) != 0)
		bits |= HW_DMA_GO_CHK;
	if ((dma_mode & FW_DMA_TBL) != 0)
		bits |= HW_DMA_GO_TBL;
	if ((dma_mode & FW_DMA_NOCACHE) != 0)
		bits |= HW_DMA_GO_NOCACHE;
	if ((dma_mode & FW_DMA_PROT) != 0)
		bits |= HW_DMA_GO_PROT;
	return bits;
}

static int
dma_wait(void)
{
	uint32_t status;

	do {
		status = hw_read(HW_DMA_STATUS);
	} while ((status & (HW_DMA_BUSY | HW_DMA_WRITES)) != 0);

	return ((status & HW_DMA_ERROR) != 0) ? -1 : 0;
}

static int
reader_fill(
	struct fw_reader *reader,
	uint64_t address)
{
	uint64_t line = address & ~(uint64_t)(FW_LINE_BYTES - 1u);
	uint64_t last = (reader->end - 1ull) & ~(uint64_t)(FW_LINE_BYTES - 1u);
	uint32_t lines = (uint32_t)((last - line) / FW_LINE_BYTES + 1ull);

	if (lines > FW_READER_LINES)
		lines = FW_READER_LINES;

	reader_base = 1;
	if (fw_dma_read64(line, reader_buffer, lines) != 0)
		return -1;

	reader_base = line;
	reader_valid = lines * FW_LINE_BYTES;
	return 0;
}

static void
reader_bytes(
	struct fw_reader *reader,
	void *dst,
	uint32_t bytes)
{
	uint8_t *to;
	uint32_t offset;
	uint32_t part;

	if (reader->error)
		return;
	if (bytes > reader->end - reader->addr) {
		reader->error = 1;
		return;
	}
	if (reader->mem != NULL) {
		memcpy(dst, &reader->mem[reader->addr], bytes);
		reader->addr += bytes;
		return;
	}

	to = dst;
	while (bytes > 0) {
		if (reader_base == 1 ||
		    reader->addr < reader_base ||
		    reader->addr - reader_base >= reader_valid) {
			if (reader_fill(reader, reader->addr) != 0) {
				reader->error = 1;
				return;
			}
		}

		offset = (uint32_t)(reader->addr - reader_base);
		part = reader_valid - offset;
		if (part > bytes)
			part = bytes;
		memcpy(to, &reader_buffer[offset], part);
		to += part;
		reader->addr += part;
		bytes -= part;
	}
}
