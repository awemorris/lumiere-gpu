/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * fwhost.h: host test bench for the pure GHCI 1.0/1.1 CP firmware (fw/atg3/).
 *
 * Emulates the control window, line DMA, sequencer µop execution (SET_REG,
 * BLIT FILL/COPY/RESOLVE/DS_RESOLVE with MMU VA->PA translation, RESULT,
 * QUERY, CMD_FENCE L2 flush, CMD_WRITE_MEM 64-bit PA write, fault µops),
 * and CAP_PROT / CAP_MMU / CAP_PROTECTED_MEMORY telemetry over a 32 MiB
 * simulated GPU memory array.
 */

#ifndef FW_CP_TESTS_FWHOST_H
#define FW_CP_TESTS_FWHOST_H

#include <stdint.h>

/* Simulated GPU memory: 32 MiB from address 0. */
#define HOST_MEM_BYTES (32u << 20)

/* Where the bench places ring packet payloads. */
#define HOST_PACKET 0x00010000u

/* The µops the firmware emitted, at most this many words per run. */
#define HOST_UOP_WORDS (1u << 20)

/* The STATE words the bench tracks (0x000..0x2FF). */
#define HOST_STATE_WORDS 0x300u

extern uint8_t host_mem[HOST_MEM_BYTES];
extern uint32_t host_uops[HOST_UOP_WORDS];
extern uint32_t host_uop_count;
extern uint32_t host_state[HOST_STATE_WORDS];
extern uint32_t host_dones;
extern int host_failures;

/* The grant entries the protection model has. */
#define HOST_PROT_CAM 64u

/* Session protection (CAP_PROT) telemetry. */
extern uint32_t host_prot_invs;
extern uint32_t host_prot_selfs;
extern uint32_t host_prot_checked;
extern uint32_t host_prot_refused;
extern uint32_t host_prot_fault;

/* v003 / GHCI 1.1 hardware telemetry & fault capture */
extern uint32_t host_dma_read_cnt;
extern uint32_t host_dma_write_cnt;
extern uint32_t host_dma_read_lines;
extern uint32_t host_dma_write_lines;
extern uint32_t host_dma_nocache_cnt;
extern uint32_t host_dma_prot_cnt;
extern uint32_t host_dma_tbl_cnt;
extern uint32_t host_last_dma_go;
extern uint32_t host_wdt_hold;
extern uint32_t host_wdt_hold_ever;
extern uint32_t host_prot_zero_done;
extern uint64_t host_pmem_tbase;
extern uint32_t host_pmem_invs;
extern uint32_t host_mmu_tlb_invs;
extern uint8_t  host_mmu_slot_prot[16];
extern uint32_t host_fw_status_last;
extern uint32_t host_fw_status_writes;
extern uint32_t host_fw_status_scrub_seen;
extern uint32_t host_fault_count;
extern uint32_t host_last_fault_kind;
extern uint32_t host_last_fault_tag;
extern uint32_t host_last_fault_syndrome;
extern uint64_t host_last_fault_va;
extern uint32_t host_fault_log_en;
extern uint32_t host_fault_log_irqs;
extern uint32_t host_async_faults;
extern uint32_t host_last_async_fault_kind;
extern uint32_t host_viewports[16][6];
extern uint32_t host_scissors[16][2];
extern uint32_t host_rt_layer_stride[8];
extern uint32_t host_lc_bank[512];
extern uint32_t host_ds_resolve_kicks;
extern uint32_t host_color_resolve_kicks;
extern uint32_t host_l2_flushes;

void host_reset(void);
void host_soft_reset(void);
void host_fault_clear(void);
void host_dma_counts_clear(void);
void host_set_v11_caps(int v11);
void host_cap_set(uint32_t idx, uint32_t value);
uint32_t host_cap_get(uint32_t idx);
void host_set_device_caps(uint32_t caps);
void host_set_units(uint32_t units);
void host_set_su_caps(uint32_t su_caps);
void host_set_boot_va_pa(uint32_t va_bits, uint32_t pa_bits);
void host_set_mem_layout(uint32_t vram_base, uint32_t vram_bytes, uint32_t host_limit);
void host_set_dma_fail_addr(uint64_t addr);
void host_set_query_val(uint32_t val);
uint32_t host_peek(uint32_t address);
void host_poke(uint32_t address, uint32_t value);

void host_raw(uint32_t tag, uint32_t hdr, const uint32_t *args, uint32_t count);
void host_bind_epoch_set(uint32_t value);
void host_bind_epoch_hold(int hold);
int host_state_written(uint32_t index);

void host_walker_enable(int enable);
void host_prot_enable(uint32_t slots, uint32_t grants);
void host_prot_table(uint32_t tbase, uint32_t g0, uint32_t g1);
uint32_t host_prot_table_bytes(void);
uint32_t host_prot_byte(uint32_t address);
uint32_t host_prot_slot(uint32_t tag);
uint32_t host_prot_cam(uint32_t slot, uint32_t address, uint32_t bytes);
int host_prot_allowed(uint32_t slot, uint32_t address, int write);

void host_check(int condition, const char *what);
uint32_t host_uop_find(uint32_t op, uint32_t from);
uint32_t host_uops_of(uint32_t op);

#endif
