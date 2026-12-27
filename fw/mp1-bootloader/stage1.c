/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Stage 1 of the loader: initialize the SD card, load stage 2 from its slot on
 * the card (or from the copy), check it, and jump to it.
 */

#include "mp1.h"

static void stage1_quiet_devices(void);
static void stage1_delay(uint32_t milliseconds);
static const char *stage1_load(struct mp1_sd_card *card, uint32_t lba);
static const char *stage1_check_header(const struct mp1_stage2_header *header);

/* Enters stage 2 (stage1.S); it does not return. */
void mp1_jump(const struct mp1_record *record, uint64_t entry) __attribute__((noreturn));

/*
 * Loads stage 2 and enters it.
 */
void
mp1_stage1_main(void)
{
	const struct mp1_stage2_header *header;
	struct mp1_record *record;
	struct mp1_sd_card card;
	const char *failure;
	uint32_t copy;
	int error;

	/* Nothing may write to memory by itself while it is filled. */
	stage1_quiet_devices();

	/* The card is started over, because the ROM hands over nothing of it. */
	error = mp1_sd_init(&card);
	if (error != MP1_SD_OK)
		mp1_stop(MP1_LED_STAGE1_SD, "SD card", mp1_sd_result_name(error));

	/* Tries the slot, then its copy, which an interrupted update leaves intact. */
	copy = 0;
	failure = stage1_load(&card, MP1_STAGE2_LBA);
	if (failure != NULL) {
		mp1_uart_puts("loader: stage 2: ");
		mp1_uart_puts(failure);
		mp1_uart_puts("; trying the copy\n");

		failure = stage1_load(&card, MP1_STAGE2_COPY_LBA);
		if (failure != NULL)
			mp1_stop(MP1_LED_STAGE2, "stage 2 copy", failure);
		copy = 1;
	}

	/* Records what stage 2 needs to go on with the card. */
	record = (struct mp1_record *)MP1_RECORD_ADDRESS;
	record->magic = MP1_RECORD_MAGIC;
	record->version = MP1_RECORD_VERSION;
	record->size = (uint32_t)sizeof(*record);
	record->block_addressed = card.block_addressed;
	record->rca = card.rca;
	record->copy = copy;

	/* Enters the image just checked. */
	header = (const struct mp1_stage2_header *)MP1_STAGE2_LOAD;
	mp1_jump(record, MP1_STAGE2_LOAD + header->entry);
}

/*
 * Puts the GPU and the Ethernet MAC through their reset.
 *
 * The restart after a panic sends the processors back to the boot ROM while
 * both still run with the memory of the kernel before it: a frame that
 * arrives, or a drawing that goes on, would be written over what is loaded
 * now.  (A halt over JTAG resets the MAC but not the GPU.)  After this both
 * are as they are at power-on, where neither accesses memory; the bus finishes
 * the transfers that the reset cuts.  A SoC built without one of them ignores
 * its bit.  The PCIe root port is left alone: its reset would open its window
 * to memory again.
 */
static void
stage1_quiet_devices(void)
{
	uint32_t running;

	/* Holds both in reset; the read back makes sure the write has arrived. */
	running = mp1_read32(MP1_SYSREGS_RESET);
	mp1_write32(MP1_SYSREGS_RESET, running & ~(MP1_RESET_GPU | MP1_RESET_ETHERNET));
	(void)mp1_read32(MP1_SYSREGS_RESET);
	stage1_delay(MP1_RESET_HOLD_MS);

	/* Lets them go again, for the drivers of the kernel to find. */
	mp1_write32(MP1_SYSREGS_RESET, running | MP1_RESET_GPU | MP1_RESET_ETHERNET);
	(void)mp1_read32(MP1_SYSREGS_RESET);
	stage1_delay(MP1_RESET_HOLD_MS);
}

/* Waits for a number of milliseconds. */
static void
stage1_delay(
	uint32_t milliseconds)
{
	uint64_t deadline;
	uint64_t now;

	/* Spins on the counter until the time has come. */
	deadline = mp1_time() + mp1_ticks(milliseconds);
	do {
		now = mp1_time();
	} while (now < deadline);
}

/* Reads one stage 2 slot into memory and checks it; returns why it is bad, or NULL. */
static const char *
stage1_load(
	struct mp1_sd_card *card,
	uint32_t lba)
{
	const struct mp1_stage2_header *header;
	uint8_t *image;
	const char *failure;
	uint32_t blocks;
	uint32_t crc;
	int error;

	/* Reads the first block, which holds the header. */
	image = (uint8_t *)MP1_STAGE2_LOAD;
	error = mp1_sd_read(card, lba, 1U, image);
	if (error != MP1_SD_OK) {
		failure = mp1_sd_result_name(error);
		return failure;
	}

	/* Nothing of the header is used before it has been checked. */
	header = (const struct mp1_stage2_header *)image;
	failure = stage1_check_header(header);
	if (failure != NULL)
		return failure;

	/* Reads the rest, which the checked size keeps within the slot. */
	blocks = (header->size + MP1_BLOCK_BYTES - 1U) / MP1_BLOCK_BYTES;
	if (blocks > 1U) {
		error = mp1_sd_read(card, lba + 1U, blocks - 1U, image + MP1_BLOCK_BYTES);
		if (error != MP1_SD_OK) {
			failure = mp1_sd_result_name(error);
			return failure;
		}
	}

	/* The body must be what the header describes. */
	crc = mp1_crc32(image + MP1_STAGE2_HEADER_BYTES, header->size - MP1_STAGE2_HEADER_BYTES);
	if (crc != header->payload_crc)
		return "bad image checksum";

	/* Succeeded: the image is in memory. */
	return NULL;
}

/* Checks a header, its own checksum first; returns why it is bad, or NULL. */
static const char *
stage1_check_header(
	const struct mp1_stage2_header *header)
{
	uint32_t crc;

	/* A damaged header is not read field by field. */
	crc = mp1_crc32(header, MP1_STAGE2_HEADER_CRC_BYTES);
	if (crc != header->header_crc)
		return "bad header checksum";

	/* The image must be a stage 2 of a known form. */
	if (header->magic != MP1_STAGE2_MAGIC)
		return "bad magic";
	if (header->version != MP1_STAGE2_VERSION)
		return "unknown version";

	/* The size covers the header and something, and fits the slot. */
	if (header->size <= MP1_STAGE2_HEADER_BYTES || header->size > MP1_STAGE2_MAX_BYTES)
		return "bad size";

	/* The entry is an instruction after the header, inside the image. */
	if (header->entry < MP1_STAGE2_HEADER_BYTES || (header->entry & 3U) != 0U || header->entry >= header->size)
		return "bad entry";

	/* The image must have been linked for where it is loaded. */
	if (header->load_low != (uint32_t)MP1_STAGE2_LOAD || header->load_high != 0U)
		return "bad load address";

	/* Succeeded: the header can be trusted. */
	return NULL;
}
