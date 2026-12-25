/*
 * Moonphaser SoC v1 — Host <-> Bare-Metal SDIO Helper Mailbox Protocol
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#ifndef MP1_SD_HELPER_PROTO_H
#define MP1_SD_HELPER_PROTO_H

#include <stdint.h>

/* DDR4 byte offsets (CPU physical address = 0x80000000 + offset) */
#define SDH_CPU_DDR_BASE       0x80000000ULL
#define SDH_DDR_CODE_OFF       0x00000000u  /* Helper code/data (32 KiB) */
#define SDH_DDR_STACK_TOP_OFF  0x00010000u  /* Stack grows down from 0x80010000 */
#define SDH_DDR_REQ_OFF        0x00010000u  /* Host -> CPU request (64B line) */
#define SDH_DDR_RESP_OFF       0x00010040u  /* CPU -> Host response (64B line) */
#define SDH_DDR_BMAP_OFF       0x00011000u  /* Non-zero sector bitmap (64B = 512 bits) */
#define SDH_DDR_DATA_OFF       0x00020000u  /* Data buffer (256 KiB = 512 sectors) */

#define SDH_SECTOR_BYTES       512u
#define SDH_MAX_CHUNK_SECTORS  512u
#define SDH_BMAP_BYTES         64u
#define SDH_CACHE_LINE_BYTES   64u

#define SDH_READY_MAGIC        0x53444831u  /* "SDH1" */

/* Command opcodes (sdh_req_t.cmd) */
#define SDH_CMD_NONE           0u
#define SDH_CMD_INIT           1u
#define SDH_CMD_READ           2u
#define SDH_CMD_WRITE_VERIFY   3u

/* Command flags (sdh_req_t.flags) */
#define SDH_FLAG_USE_BITMAP    (1u << 0)

/* Status codes (sdh_resp_t.status) */
#define SDH_OK                 0u
#define SDH_ERR_BAD_CMD        1u
#define SDH_ERR_NOT_INIT       2u
#define SDH_ERR_SD_INIT        3u
#define SDH_ERR_CSD            4u
#define SDH_ERR_OOB            5u
#define SDH_ERR_SD_IO          6u
#define SDH_ERR_BAD_ARG        7u
#define SDH_ERR_VERIFY         8u
#define SDH_ERR_CRC            9u

/* Host -> CPU request block (exactly 64 bytes = 1 cache line) */
typedef struct {
	uint32_t seq;         /* 0x00: incremented LAST by host to ring doorbell */
	uint32_t cmd;         /* 0x04: SDH_CMD_* */
	uint64_t lba;         /* 0x08: starting 512-byte sector LBA */
	uint32_t count;       /* 0x10: sector count for this chunk (1..512) */
	uint32_t flags;       /* 0x14: command flags */
	uint32_t data_off;    /* 0x18: DDR byte offset of data buffer */
	uint32_t aux_off;     /* 0x1C: reserved / auxiliary DDR offset */
	uint32_t crc32;       /* 0x20: JTAG transfer CRC32 (host -> helper) */
	uint32_t rsvd[7];     /* 0x24..0x3F */
} sdh_req_t;

/* CPU -> Host response block (exactly 64 bytes = 1 cache line) */
typedef struct {
	uint32_t magic;       /* 0x00: SDH_READY_MAGIC once booted */
	uint32_t ack_seq;     /* 0x04: mirrors req.seq once completed */
	uint32_t status;      /* 0x08: SDH_OK or SDH_ERR_* */
	uint32_t detail;      /* 0x0C: sub-error detail (SDIO status / step) */
	uint64_t capacity;    /* 0x10: card capacity in 512-byte sectors (from CSD) */
	uint64_t aux_lba;     /* 0x18: diagnostic LBA */
	uint32_t aux_off;     /* 0x20: diagnostic byte offset */
	uint32_t aux_val;     /* 0x24: diagnostic value */
	uint32_t csd_ver;     /* 0x28: CSD structure version */
	uint32_t rca;         /* 0x2C: card RCA */
	uint32_t crc32;       /* 0x30: JTAG transfer CRC32 (helper -> host) */
	uint32_t rsvd[3];     /* 0x34..0x3F */
} sdh_resp_t;

/* IEEE 802.3 CRC-32 (shared between host and bare-metal RV64I helper) */
static inline uint32_t sdh_crc32_update(uint32_t crc, const uint8_t *buf, uint32_t len)
{
	uint32_t i, b;
	for (i = 0u; i < len; i++) {
		crc ^= (uint32_t)buf[i];
		for (b = 0u; b < 8u; b++) {
			uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
			crc = (crc >> 1) ^ (0xEDB88320u & mask);
		}
	}
	return crc;
}

static inline uint32_t sdh_crc32_buf(const uint8_t *buf, uint32_t len)
{
	return sdh_crc32_update(0xFFFFFFFFu, buf, len) ^ 0xFFFFFFFFu;
}

static inline uint32_t sdh_crc32_write_req(uint64_t lba, uint32_t count, uint32_t flags,
                                           const uint8_t *bmap, uint32_t use_bmap,
                                           const uint8_t *packed, uint32_t nz_sectors)
{
	uint8_t hdr[16];
	uint32_t i;
	for (i = 0u; i < 8u; i++)
		hdr[i] = (uint8_t)((lba >> (i * 8u)) & 0xFFu);
	for (i = 0u; i < 4u; i++)
		hdr[8u + i] = (uint8_t)((count >> (i * 8u)) & 0xFFu);
	for (i = 0u; i < 4u; i++)
		hdr[12u + i] = (uint8_t)((flags >> (i * 8u)) & 0xFFu);

	uint32_t crc = sdh_crc32_update(0xFFFFFFFFu, hdr, 16u);
	if (use_bmap && bmap)
		crc = sdh_crc32_update(crc, bmap, SDH_BMAP_BYTES);
	if (nz_sectors > 0u && packed)
		crc = sdh_crc32_update(crc, packed, nz_sectors << 9);
	return crc ^ 0xFFFFFFFFu;
}

#endif /* MP1_SD_HELPER_PROTO_H */
