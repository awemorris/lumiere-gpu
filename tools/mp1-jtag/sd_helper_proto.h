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

/* Host -> CPU request block (exactly 64 bytes = 1 cache line) */
typedef struct {
	uint32_t seq;         /* 0x00: incremented LAST by host to ring doorbell */
	uint32_t cmd;         /* 0x04: SDH_CMD_* */
	uint64_t lba;         /* 0x08: starting 512-byte sector LBA */
	uint32_t count;       /* 0x10: sector count for this chunk (1..512) */
	uint32_t flags;       /* 0x14: command flags */
	uint32_t data_off;    /* 0x18: DDR byte offset of data buffer */
	uint32_t aux_off;     /* 0x1C: reserved / auxiliary DDR offset */
	uint32_t rsvd[8];     /* 0x20..0x3F */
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
	uint32_t rsvd[4];     /* 0x30..0x3F */
} sdh_resp_t;

#endif /* MP1_SD_HELPER_PROTO_H */
