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
#define SDH_DDR_DBELL_OFF      0x00010080u  /* Host -> CPU doorbell seq (64B line) */
#define SDH_DDR_BMAP_OFF       0x00011000u  /* Non-zero sector bitmap (64B = 512 bits) */
#define SDH_DDR_DATA_OFF       0x00020000u  /* Data buffer (256 KiB = 512 sectors) */

#define SDH_SECTOR_BYTES       512u
#define SDH_MAX_CHUNK_SECTORS  512u
#define SDH_BMAP_BYTES         64u
#define SDH_CACHE_LINE_BYTES   64u

#define SDH_READY_MAGIC        0x53444831u  /* "SDH1" */
#define SDH_REQ_MAGIC          0x53445251u  /* "SDRQ" */
#define SDH_RESP_MAGIC         0x53445253u  /* "SDRS" */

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
	uint32_t magic;       /* 0x00: SDH_REQ_MAGIC ("SDRQ") */
	uint32_t req_seq;     /* 0x04: must exactly match doorbell seq */
	uint32_t cmd;         /* 0x08: SDH_CMD_* */
	uint32_t flags;       /* 0x0C: command flags */
	uint64_t lba;         /* 0x10: starting 512-byte sector LBA */
	uint32_t count;       /* 0x18: sector count for this chunk (1..512) */
	uint32_t data_off;    /* 0x1C: DDR byte offset of data buffer */
	uint32_t aux_off;     /* 0x20: DDR byte offset of bitmap buffer */
	uint32_t payload_crc; /* 0x24: CRC32 over (bmap + packed data) for WRITE_VERIFY */
	uint32_t rsvd[5];     /* 0x28..0x3B: must be 0 */
	uint32_t crc32;       /* 0x3C: unified CRC32 over bytes 0x00..0x3B */
} sdh_req_t;

/* CPU -> Host response block (exactly 64 bytes = 1 cache line) */
typedef struct {
	uint32_t magic;       /* 0x00: SDH_READY_MAGIC on boot, SDH_RESP_MAGIC on resp */
	uint32_t ack_seq;     /* 0x04: echoes doorbell seq (polled as completion doorbell) */
	uint32_t cmd;         /* 0x08: echoes req.cmd */
	uint32_t count;       /* 0x0C: echoes req.count */
	uint64_t lba;         /* 0x10: echoes req.lba */
	uint32_t status;      /* 0x18: SDH_OK or SDH_ERR_* */
	uint32_t detail;      /* 0x1C: sub-error detail (or csd_ver<<16 | rca on INIT) */
	uint64_t capacity;    /* 0x20: card capacity in 512-byte sectors (from CSD) */
	uint64_t aux_lba;     /* 0x28: first mismatch LBA on SDH_ERR_VERIFY */
	uint32_t aux_off_val; /* 0x30: (off << 16) | (expected << 8) | actual */
	uint32_t data_crc32;  /* 0x34: CRC32 of all read / write-readback sectors */
	uint32_t rsvd;        /* 0x38: 0 */
	uint32_t crc32;       /* 0x3C: full response CRC32 over bytes 0x00..0x3B */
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

static inline uint32_t sdh_crc32_payload(const uint8_t *bmap, uint32_t use_bmap,
                                         const uint8_t *packed, uint32_t nz_sectors)
{
	uint32_t crc = 0xFFFFFFFFu;
	if (use_bmap && bmap)
		crc = sdh_crc32_update(crc, bmap, SDH_BMAP_BYTES);
	if (nz_sectors > 0u && packed)
		crc = sdh_crc32_update(crc, packed, nz_sectors << 9);
	return crc ^ 0xFFFFFFFFu;
}

static inline uint32_t sdh_req_calc_crc(const sdh_req_t *r)
{
	return sdh_crc32_buf((const uint8_t *)r, 60u);
}

static inline uint32_t sdh_resp_calc_crc(const sdh_resp_t *r)
{
	return sdh_crc32_buf((const uint8_t *)r, 60u);
}

#endif /* MP1_SD_HELPER_PROTO_H */
