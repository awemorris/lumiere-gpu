/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * fwhost.c: the host side of the firmware's test bench (fwhost.h): the
 * control window, the line DMA and a model of the sequencer for the µops
 * the tests look at (SET_REG into STATE, BLIT of linear FILL, COPY and
 * the KEEP mask on the memory, the others only kept), and the writing of
 * frames as the driver stages them, and a model of session protection
 * (host_prot_enable: the window's PROT registers, SLOT_MAP, the grant
 * CAM and the MC's judgement of the DMA's checked lines and of writes to
 * the table).  With a trace file (host_trace_open)
 * each packet the firmware runs becomes a step of a scene for the
 * Verilator firmware harness (sim/verilator/fw_harness.cpp):
 *   C              a case starts (the GPU and its memory from reset)
 *   W addr n w...  n memory words the host wrote since the last step
 *   V tag n w...   the class V packet of n dwords (the ring's payload)
 *   U n w...       the µop words the firmware gave in the step
 *   E addr w       a result word the step left
 *   S idx w        at the case's end: a STATE word a SET_REG wrote
 *   N name         the case ends
 */

#include "fwhost.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../fw.h"
#include "../hw.h"
#include "../ghci_v003.h"
#include "ghci_frame.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"

uint8_t host_mem[HOST_MEM_BYTES];
uint32_t host_uops[HOST_UOP_WORDS];
uint32_t host_uop_count;
uint32_t host_state[HOST_STATE_WORDS];
uint32_t host_results;
uint32_t host_result_uops;
uint32_t host_dones;
int host_failures;

/* The packet the window shows (PKT_ADDR, PKT_DWORDS). */
static uint64_t host_pkt_addr;
static uint32_t host_pkt_dwords;

/* The ring packet's dword0 (PKT_HDR): 0 for a class V packet (host_ring). */
static uint32_t host_pkt_hdr;

/*
 * BIND_EPOCH: counts the SET_REGs of the session register the sequencer
 * has run.  While held, a SET_REG only counts as pending: the counter moves
 * when the hold is released.
 */
#define HOST_REG_SESSION 0x1FCu
static uint32_t host_bind_epoch;
static uint32_t host_bind_pending;
static int host_bind_hold;

/* The µop packet being collected from the FIFO: where it starts in host_uops. */
static uint32_t host_uop_start;

/* The staging's write pointer, in words. */
static uint32_t host_sp;

/* The trace (NULL: none), the memory as the last step left it, the µops already traced. */
static FILE *host_trace;
static uint8_t *host_shadow;
static uint32_t host_traced_uops;

/* The STATE words a SET_REG wrote in the case. */
static uint8_t host_state_set[HOST_STATE_WORDS];

/* What session protection did (host_prot_enable). */
uint32_t host_prot_invs;
uint32_t host_prot_selfs;
uint32_t host_prot_checked;
uint32_t host_prot_refused;
uint32_t host_prot_fault;

/* v003 / GHCI 1.1 hardware telemetry & fault capture */
uint32_t host_dma_nocache_cnt;
uint32_t host_dma_prot_cnt;
uint32_t host_dma_tbl_cnt;
uint32_t host_last_dma_go;
uint32_t host_wdt_hold;
uint32_t host_wdt_hold_ever;
uint32_t host_prot_zero_done;
uint64_t host_pmem_tbase;
uint32_t host_pmem_invs;
uint32_t host_mmu_tlb_invs;
uint8_t  host_mmu_slot_prot[16];
uint32_t host_fault_count;
uint32_t host_last_fault_kind;
uint32_t host_last_fault_tag;
uint32_t host_last_fault_syndrome;
uint64_t host_last_fault_va;
uint32_t host_fault_log_en;
uint32_t host_fault_log_irqs;
uint32_t host_async_faults;
uint32_t host_last_async_fault_kind;
uint32_t host_viewports[16][6];
uint32_t host_scissors[16][2];
uint32_t host_rt_layer_stride[8];
uint32_t host_lc_bank[512];
uint32_t host_ds_resolve_kicks;
uint32_t host_l2_flushes;

/* v003 hardware config state */
static uint32_t host_caps_idx;
static uint32_t host_caps_rom[1024];
static uint32_t host_dev_caps_extra;
static uint32_t host_units_mask;
static uint32_t host_su_caps_val;
static uint32_t host_va_bits_cfg;
static uint32_t host_pa_bits_cfg;
static uint32_t host_local_base;
static uint32_t host_local_bytes;
static uint32_t host_host_limit;
static uint32_t host_fault_syndrome_reg;
static uint64_t host_fault_addr_ovr;
static uint32_t host_fault_addr_ovr_v;
static uint64_t host_dma_fail_addr;
static uint32_t host_query_val;
static uint32_t host_lc_ptr;
static uint64_t host_ts_counter;

/*
 * The protection model: the capability, the table (PROT_TABLE and the
 * granules it covers), SLOT_MAP, the CAM and the entry being written, and
 * the slot of the packet being run (latched when it is taken).
 */
struct host_grant {
	uint32_t valid;
	uint32_t slot;
	uint32_t control;
	uint32_t first;
	uint32_t end;
};
static int host_walker_has = 1;
static int host_prot_has;
static uint32_t host_prot_slots;
static uint32_t host_prot_grants;
static uint32_t host_prot_tbase;
static uint32_t host_prot_g0;
static uint32_t host_prot_g1;
static uint8_t host_slot_map[256];
static uint16_t host_slot_sess_id[64];
static struct host_grant host_cam[HOST_PROT_CAM];
static uint32_t host_gidx;
static uint32_t host_gbase;
static uint32_t host_glimit;
static uint32_t host_packet_slot;

static void host_run_uop(const uint32_t *packet, uint32_t count);
static void host_blit(void);
static void host_step(uint32_t tag);
static void host_trace_memory(void);
static void host_trace_results(void);
static int host_prot_dma(uint64_t address, uint32_t lines, uint32_t go);

void
host_set_v11_caps(
	int v11)
{
	uint32_t i;

	memset(host_caps_rom, 0, sizeof(host_caps_rom));
	if (v11) {
		host_caps_rom[GHCI_CAP_W_BLOCK_INFO] = (674u << 16) | 2u;
		host_caps_rom[GHCI_CAP_W_EXT_CAP_FEATURE] =
			GHCI_CAP_FEAT_DUAL_SOURCE | GHCI_CAP_FEAT_DYNAMIC_BLEND |
			GHCI_CAP_FEAT_INDIRECT_DRAW | GHCI_CAP_FEAT_SECONDARY_RING |
			GHCI_CAP_FEAT_BLT_SCALE | (16u << 20); /* 16 KiB LDS */
		host_caps_rom[GHCI_CAP_W_EXT_CAP_FMT0] = GHCI_CAP_FMT0_ASTC;
		host_caps_rom[GHCI_CAP_W_RESIDENT_WARPS] = 8u;
		host_caps_rom[GHCI_CAP_W_FMT_LIMITS] = (246u << 16) | (15u << 4); /* 16 viewports */
		host_caps_rom[GHCI_CAP_W_FMT_COUNT] = 214u;
		host_caps_rom[GHCI_CAP_W_EXT_CAP_FEATURE2] =
			GHCI_CAP2_VK13_PROFILE | GHCI_CAP2_SYNC2 | GHCI_CAP2_DEPTH_BOUNDS |
			GHCI_CAP2_DYNAMIC_RENDERING | GHCI_CAP2_BUFFER_DEVICE_ADDRESS |
			GHCI_CAP2_DRAW_INDIRECT_COUNT | GHCI_CAP2_MIRROR_CLAMP_TO_EDGE |
			GHCI_CAP2_SEPARATE_DS_LAYOUTS | GHCI_CAP2_SHADER_TERMINATE_INVOCATION |
			GHCI_CAP2_SHADER_DEMOTE_HELPER | GHCI_CAP2_ASTC_HDR |
			GHCI_CAP2_SAMPLER_MINMAX | GHCI_CAP2_SAMPLER_YCBCR |
			GHCI_CAP2_INLINE_UNIFORM_BLOCK | GHCI_CAP2_ZERO_INIT_WG_MEM |
			GHCI_CAP2_MULTIVIEW | GHCI_CAP2_PROTECTED_MEMORY |
			GHCI_CAP2_VULKAN_MEMORY_MODEL | GHCI_CAP2_SUBGROUP_SIZE_CONTROL;
		host_caps_rom[GHCI_CAP_W_SHADER_STAGES] = GHCI_CAP_STAGE_MESH;
		host_caps_rom[GHCI_CAP_W_TEX_LIMITS_3D] = (255u << 16) | 255u; /* 256 FB layers */
		for (i = 0u; i < 0x76u; i++) {
			if (i == 0x20u || i == 0x24u || i == 0x28u || i == 0x2Cu ||
			    i == 0x10u || i == 0x18u || i == 0x34u || i == 0x3Cu ||
			    i == 0x44u || i == 0x54u || i == 0x5Cu || i == 0x6Cu ||
			    i == 0x02u || i == 0x03u || i == 0x04u)
				host_caps_rom[GHCI_CAP_W_FMT_BASE + i] =
					(1u << 6) | (1u << 7) | (1u << 15) | (1u << 16);
		}
	} else {
		host_caps_rom[GHCI_CAP_W_BLOCK_INFO] = (192u << 16) | 1u;
		host_caps_rom[GHCI_CAP_W_EXT_CAP_FEATURE] =
			GHCI_CAP_FEAT_DUAL_SOURCE | GHCI_CAP_FEAT_DYNAMIC_BLEND |
			GHCI_CAP_FEAT_INDIRECT_DRAW | GHCI_CAP_FEAT_SECONDARY_RING |
			GHCI_CAP_FEAT_BLT_SCALE | (16u << 20);
		host_caps_rom[GHCI_CAP_W_RESIDENT_WARPS] = 8u;
		host_caps_rom[GHCI_CAP_W_FMT_COUNT] = 160u;
	}
}

void
host_cap_set(
	uint32_t idx,
	uint32_t value)
{
	if (idx < 1024u)
		host_caps_rom[idx] = value;
}

void
host_set_device_caps(
	uint32_t caps)
{
	host_dev_caps_extra = caps;
}

void
host_set_units(
	uint32_t units)
{
	host_units_mask = units;
}

void
host_set_su_caps(
	uint32_t su_caps)
{
	host_su_caps_val = su_caps;
}

void
host_set_boot_va_pa(
	uint32_t va_bits,
	uint32_t pa_bits)
{
	host_va_bits_cfg = va_bits;
	host_pa_bits_cfg = pa_bits;
}

void
host_set_mem_layout(
	uint32_t vram_base,
	uint32_t vram_bytes,
	uint32_t host_limit)
{
	host_local_base = vram_base;
	host_local_bytes = vram_bytes;
	host_host_limit = host_limit;
}

void
host_set_dma_fail_addr(
	uint64_t addr)
{
	host_dma_fail_addr = addr;
}

void
host_set_query_val(
	uint32_t val)
{
	host_query_val = val;
}

void
host_fault_clear(void)
{
	host_fault_count = 0;
	host_last_fault_kind = 0;
	host_last_fault_tag = 0;
	host_last_fault_syndrome = 0;
	host_last_fault_va = 0;
	host_fault_syndrome_reg = 0;
	host_fault_addr_ovr = 0;
	host_fault_addr_ovr_v = 0;
	host_async_faults = 0;
	host_last_async_fault_kind = 0;
}

/* Simulates CTRL.RESET: retains host_mem and host_pmem_tbase (POR-only!), resets FW & CP state. */
void
host_soft_reset(void)
{
	memset(host_state, 0, sizeof(host_state));
	memset(host_state_set, 0, sizeof(host_state_set));
	host_uop_count = 0;
	host_uop_start = 0;
	host_wdt_hold = 0;
	host_prot_zero_done = 0;
	host_fault_log_en = 0;
	host_fault_log_irqs = 0;
	host_fault_clear();
	memset(host_mmu_slot_prot, 0, sizeof(host_mmu_slot_prot));
	fw_ghci_reset_state();
	fw_mmu_init();
	fw_pmem_boot_init();
}

/* Enables or disables the simulated HW_WALKER capability. */
void
host_walker_enable(
	int enable)
{
	host_walker_has = enable ? 1 : 0;
}

/* Empties the memory, the µops and the STATE; no session protection. */
void
host_reset(void)
{
	memset(host_mem, 0, sizeof(host_mem));
	memset(host_state, 0, sizeof(host_state));
	host_uop_count = 0;
	host_uop_start = 0;
	host_results = 0;
	host_result_uops = 0;
	host_dones = 0;
	memset(host_state_set, 0, sizeof(host_state_set));
	host_traced_uops = 0;
	host_pkt_hdr = 0;
	host_bind_epoch = 0;
	host_bind_pending = 0;
	host_bind_hold = 0;
	host_walker_has = 1;
	host_prot_has = 0;
	host_prot_tbase = 0;
	host_prot_g0 = 0;
	host_prot_g1 = 0;
	memset(host_slot_map, 0, sizeof(host_slot_map));
	memset(host_slot_sess_id, 0, sizeof(host_slot_sess_id));
	memset(host_cam, 0, sizeof(host_cam));
	host_prot_invs = 0;
	host_prot_selfs = 0;
	host_prot_checked = 0;
	host_prot_refused = 0;
	host_prot_fault = 0;
	host_dma_nocache_cnt = 0;
	host_dma_prot_cnt = 0;
	host_dma_tbl_cnt = 0;
	host_last_dma_go = 0;
	host_wdt_hold = 0;
	host_wdt_hold_ever = 0;
	host_prot_zero_done = 0;
	host_pmem_tbase = 0;
	host_pmem_invs = 0;
	host_mmu_tlb_invs = 0;
	memset(host_mmu_slot_prot, 0, sizeof(host_mmu_slot_prot));
	host_fault_log_en = 0;
	host_fault_log_irqs = 0;
	host_fault_clear();
	memset(host_viewports, 0, sizeof(host_viewports));
	memset(host_scissors, 0, sizeof(host_scissors));
	memset(host_rt_layer_stride, 0, sizeof(host_rt_layer_stride));
	memset(host_lc_bank, 0, sizeof(host_lc_bank));
	host_ds_resolve_kicks = 0;
	host_l2_flushes = 0;
	host_caps_idx = 0;
	host_dev_caps_extra = GHCI_CAP_BLT | GHCI_CAP_MSAA | (1u << 28) | (1u << 16) |
			      (1u << 5) | (1u << 4) | (1u << 3); /* BLT, MSAA, MESH, NUM_SU=1, DUAL_SRC, SEC_RING, INDIRECT */
	host_units_mask = (1u << 6) | (1u << 5) | (1u << 4) | (1u << 3) | (1u << 2) | (1u << 1) | 1u;
	host_su_caps_val = (63u << 16) | 8u; /* 63 regs, 8 resident warps */
	host_va_bits_cfg = 32u;
	host_pa_bits_cfg = 40u;
	host_local_base = 0;
	host_local_bytes = 0;
	host_host_limit = 0;
	host_dma_fail_addr = ~0ull;
	host_query_val = 7u;
	host_lc_ptr = 0u;
	host_ts_counter = 1000ull;
	host_set_v11_caps(1);
	fw_ghci_reset_state();
	if (host_trace == NULL)
		return;
	memset(host_shadow, 0, HOST_MEM_BYTES);
	fprintf(host_trace, "C\n");
}

/* Writes the scene of the following cases to a file; gives 0, or -1 when it cannot. */
int
host_trace_open(
	const char *path)
{
	host_shadow = calloc(HOST_MEM_BYTES, 1);
	if (host_shadow == NULL)
		return -1;
	host_trace = fopen(path, "w");
	if (host_trace == NULL)
		return -1;
	return 0;
}

/* Ends the trace's case: the STATE words the case set, then its name. */
void
host_trace_case(
	const char *name)
{
	uint32_t index;

	if (host_trace == NULL)
		return;
	for (index = 0; index < HOST_STATE_WORDS; index++) {
		if (host_state_set[index] != 0)
			fprintf(host_trace, "S %x %x\n", index, host_state[index]);
	}
	fprintf(host_trace, "N %s\n", name);
}

/* Closes the trace; gives 0, or -1 when a write failed. */
int
host_trace_close(void)
{
	int failed;

	if (host_trace == NULL)
		return 0;
	failed = ferror(host_trace);
	if (fclose(host_trace) != 0)
		failed = 1;
	host_trace = NULL;
	free(host_shadow);
	host_shadow = NULL;
	if (failed)
		return -1;
	return 0;
}

/* Reads a word of the memory. */
uint32_t
host_peek(
	uint32_t address)
{
	uint32_t value;

	memcpy(&value, &host_mem[address], 4);
	return value;
}

/* Writes a word of the memory. */
void
host_poke(
	uint32_t address,
	uint32_t value)
{
	memcpy(&host_mem[address], &value, 4);
}

/* The window: the registers the firmware reads. */
uint32_t
hw_read(
	uint32_t index)
{
	switch (index) {
	case HW_PKT_ADDR:
		return (uint32_t)host_pkt_addr;
	case HW_PKT_ADDR_HI:
		return (uint32_t)(host_pkt_addr >> 32);
	case HW_PKT_DWORDS:
		return host_pkt_dwords;
	case HW_PKT_HDR:
		return host_pkt_hdr;
	case HW_BIND_EPOCH:
		return host_bind_epoch;
	case HW_UOP_FREE:
		return 64;
	case HW_DMA_STATUS:
		return 0;
	case HW_PROT_INFO:
		if (!host_prot_has)
			return 0;
		return HW_PROT_INFO_HAS | (host_prot_tbase != 0 ? HW_PROT_INFO_TABLE : 0) | HW_PROT_INFO_DRAINED |
		       (host_prot_slots + 1u) << 8 | host_prot_grants << 16;
	case HW_PROT_TBASE:
		return host_prot_has ? host_prot_tbase : (uint32_t)host_pmem_tbase;
	case HW_PMEM_TBASE_HI_R:
		return host_prot_has ? 0u : (uint32_t)(host_pmem_tbase >> 32);
	case HW_PROT_G0:
		return host_prot_g0;
	case HW_PROT_G1:
		return host_prot_g1;
	case HW_BOOT_CAPS: {
		uint32_t vab = (host_va_bits_cfg >= 30u) ? (host_va_bits_cfg - 30u) : 2u;
		uint32_t pab = (host_pa_bits_cfg >= 40u) ? (host_pa_bits_cfg - 40u) : 0u;
		return ((pab & 0xFu) << 12) | ((vab & 0xFu) << 8) |
		       (host_local_bytes != 0u ? (1u << 3) : 0u) |
		       (host_walker_has ? 2u : 0u) |
		       ((!host_walker_has && host_prot_has) ? 4u : 0u) | 1u;
	}
	case HW_DEVICE_CAPS:
		return host_dev_caps_extra |
		       (host_walker_has ? GHCI_CAP_MMU : 0u) |
		       ((!host_walker_has && host_prot_has) ? GHCI_CAP_PROT : 0u);
	case HW_UNITS:
		return host_units_mask;
	case HW_SU_CAPS:
		return host_su_caps_val;
	case HW_LOCAL_BASE:
		return host_local_base;
	case HW_LOCAL_BYTES:
		return host_local_bytes;
	case HW_HOST_LIMIT:
		return host_host_limit;
	case HW_CAPS_IDX:
		return host_caps_idx;
	case HW_CAPS_DATA:
		return (host_caps_idx < 1024u) ? host_caps_rom[host_caps_idx] : 0u;
	case HW_TS_LO:
		host_ts_counter += 10ull;
		return (uint32_t)host_ts_counter;
	case HW_TS_HI:
		return (uint32_t)(host_ts_counter >> 32);
	default:
		return 0;
	}
}

/* The window: the registers the firmware writes. */
void
hw_write(
	uint32_t index,
	uint32_t value)
{
	switch (index) {
	case HW_UOP:
	case HW_UOP_LAST:
		if (host_uop_count == HOST_UOP_WORDS) {
			host_check(0, "the µop log is full");
			return;
		}
		host_uops[host_uop_count++] = value;
		if (index == HW_UOP_LAST) {
			host_run_uop(&host_uops[host_uop_start], host_uop_count - host_uop_start);
			host_uop_start = host_uop_count;
		}
		return;
	case HW_DONE:
		host_dones++;
		return;
	case HW_PROT_SLOT: {
		uint32_t hw_tag = value & 0xFFu;
		uint32_t slot = (value >> 8) & 0x3Fu;
		uint16_t sid = (uint16_t)((value >> 16) & 0xFFFFu);
		if (hw_tag != 0u) {
			uint32_t old_slot = host_slot_map[hw_tag];
			if (old_slot != 0u && old_slot < 64u && slot == 0u)
				host_slot_sess_id[old_slot] = 0u;
			host_slot_map[hw_tag] = (uint8_t)slot;
			if (slot != 0u && slot < 64u)
				host_slot_sess_id[slot] = sid ? sid : (uint16_t)hw_tag;
		}
		host_slot_map[0] = 0;
		return;
	}
	case HW_PROT_INV_N:
		if (host_prot_has)
			host_prot_invs++;
		else
			host_pmem_invs++;
		return;
	case HW_UOP_SELF:
		host_prot_selfs++;
		return;
	case HW_PROT_GIDX:
		host_gidx = value;
		return;
	case HW_PROT_GBASE:
		host_gbase = value;
		return;
	case HW_PROT_GLIMIT:
		host_glimit = value;
		return;
	case HW_PROT_GCTL:
		if (host_gidx >= HOST_PROT_CAM)
			return;
		host_cam[host_gidx].valid = value & HW_PROT_GCTL_VALID;
		host_cam[host_gidx].slot = (value >> 8) & 0x3Fu;
		host_cam[host_gidx].control = value;
		host_cam[host_gidx].first = host_gbase;
		host_cam[host_gidx].end = host_glimit;
		return;
	case HW_CAPS_IDX:
		host_caps_idx = value & 0x3FFu;
		return;
	case HW_FW_PMEM_CTL:
		host_wdt_hold = value & 1u;
		if (host_wdt_hold)
			host_wdt_hold_ever = 1u;
		host_prot_zero_done = (value >> 1) & 1u;
		return;
	case HW_PMEM_TBASE_LO_W:
		host_pmem_tbase = (host_pmem_tbase & 0xFFFFFFFF00000000ull) | (uint64_t)value;
		return;
	case HW_PMEM_TBASE_HI_W:
		host_pmem_tbase = (host_pmem_tbase & 0x00000000FFFFFFFFull) | ((uint64_t)value << 32);
		return;
	case HW_MMU_SESSION: {
		uint32_t slot = value & 0xFu;
		if ((value & (1u << 8)) != 0u)
			host_mmu_slot_prot[slot] = (uint8_t)((value >> 10) & 1u);
		else if ((value & (1u << 9)) != 0u)
			host_mmu_slot_prot[slot] = 0u;
		return;
	}
	case HW_MMU_FLUSH:
		host_mmu_tlb_invs++;
		return;
	case HW_FAULT_LOG_CTL:
		host_fault_log_en = value & 1u;
		if ((value & 2u) != 0u)
			host_fault_log_irqs++;
		return;
	case HW_ASYNC_FAULT:
		host_async_faults++;
		host_last_async_fault_kind = value & 0xFu;
		return;
	case HW_FAULT_SYNDROME:
		host_fault_syndrome_reg = value & 0xFFFFu;
		return;
	case HW_FAULT_ADDR_OVR_LO:
		host_fault_addr_ovr = (host_fault_addr_ovr & 0xFFFFFFFF00000000ull) | (uint64_t)value;
		host_fault_addr_ovr_v = 1u;
		return;
	case HW_FAULT_ADDR_OVR_HI:
		host_fault_addr_ovr = (host_fault_addr_ovr & 0x00000000FFFFFFFFull) | ((uint64_t)value << 32);
		host_fault_addr_ovr_v = 1u;
		return;
	default:
		return;
	}
}

/* Gives the bench the PROT capability (the firmware reads it at fw_prot_init). */
void
host_prot_enable(
	uint32_t slots,
	uint32_t grants)
{
	host_walker_has = 0;
	host_prot_has = 1;
	host_prot_slots = slots;
	host_prot_grants = grants;
}

/* The driver writes PROT_TABLE: the table at tbase for the granules [g0, g1), zeroed. */
void
host_prot_table(
	uint32_t tbase,
	uint32_t g0,
	uint32_t g1)
{
	host_prot_tbase = tbase;
	host_prot_g0 = g0;
	host_prot_g1 = g1;
	memset(&host_mem[tbase], 0, host_prot_table_bytes());
}

/* PROT_TABLE_BYTES: a byte per granule, in whole 4 KiB. */
uint32_t
host_prot_table_bytes(void)
{
	return (host_prot_g1 - host_prot_g0 + 4095u) & ~4095u;
}

/* The table's byte of an address's granule (0 outside it). */
uint32_t
host_prot_byte(
	uint32_t address)
{
	uint32_t granule;

	granule = address >> 12;
	if (host_prot_tbase == 0 || granule < host_prot_g0 || granule >= host_prot_g1)
		return 0;
	return host_mem[host_prot_tbase + granule - host_prot_g0];
}

/* A tag's slot in SLOT_MAP. */
uint32_t
host_prot_slot(
	uint32_t tag)
{
	uint32_t s;

	if (tag == 0u)
		return 0u;
	for (s = 1u; s < 64u; s++) {
		if (host_slot_sess_id[s] == (uint16_t)tag)
			return s;
	}
	return 0u;
}

/* The valid CAM entries of a slot (0: of every slot) for exactly [address, address + bytes). */
uint32_t
host_prot_cam(
	uint32_t slot,
	uint32_t address,
	uint32_t bytes)
{
	uint32_t index;
	uint32_t found;

	found = 0;
	for (index = 0; index < HOST_PROT_CAM; index++) {
		if (!host_cam[index].valid)
			continue;
		if (slot != 0 && host_cam[index].slot != slot)
			continue;
		if (bytes != 0 && (host_cam[index].first != address >> 12 || host_cam[index].end != (address + bytes) >> 12))
			continue;
		found++;
	}
	return found;
}

/*
 * The MC's judgement of one access (docs/ghci.md section 11.6, design
 * §17.3): 1 when a checked request of the slot may make it.
 */
int
host_prot_allowed(
	uint32_t slot,
	uint32_t address,
	int write)
{
	uint32_t granule;
	uint32_t byte;
	uint32_t index;
	struct host_grant *grant;

	granule = address >> 12;
	if (host_prot_tbase == 0 || granule < host_prot_g0 || granule >= host_prot_g1)
		return 0;
	byte = host_mem[host_prot_tbase + granule - host_prot_g0];
	if (slot != 0 && (byte & 0x3Fu) == slot && (byte & 0x80u) == 0 && !(write && (byte & 0x40u) != 0))
		return 1;
	if ((byte & 0x80u) != 0 && !write)
		return 1;
	for (index = 0; index < HOST_PROT_CAM; index++) {
		grant = &host_cam[index];
		if (!grant->valid || slot == 0 || grant->slot != slot || granule < grant->first || granule >= grant->end)
			continue;
		if ((grant->control & (write ? HW_PROT_GCTL_WRITE : HW_PROT_GCTL_READ)) != 0)
			return 1;
	}
	return 0;
}

/* The MC's checks of a DMA's lines; 0, or -1 when a line is refused. */
static int
host_prot_dma(
	uint64_t address,
	uint32_t lines,
	uint32_t go)
{
	uint32_t line;
	uint32_t at;
	int write;

	if (!host_prot_has)
		return 0;
	write = (go & HW_DMA_GO_WRITE) != 0;
	if ((go & HW_DMA_GO_CHK) != 0)
		host_prot_checked++;
	for (line = 0; line < lines; line++) {
		at = (uint32_t)address + line * FW_LINE_BYTES;
		if (write && host_prot_tbase != 0 && (go & HW_DMA_GO_TBL) == 0 &&
		    at >= host_prot_tbase && at - host_prot_tbase < host_prot_table_bytes()) {
			host_prot_refused++;
			host_prot_fault = at;
			return -1;
		}
		if ((go & HW_DMA_GO_CHK) != 0 && !host_prot_allowed(host_packet_slot, at, write)) {
			host_prot_refused++;
			host_prot_fault = at;
			return -1;
		}
	}
	return 0;
}

/* The line DMA on the memory. */
int
hw_host_dma(
	uint64_t address,
	void *dmem,
	uint32_t lines,
	uint32_t go)
{
	uint32_t bytes;
	int write;
	int error;

	host_last_dma_go = go;
	if ((go & HW_DMA_GO_NOCACHE) != 0u)
		host_dma_nocache_cnt++;
	if ((go & HW_DMA_GO_PROT) != 0u)
		host_dma_prot_cnt++;
	if ((go & HW_DMA_GO_TBL) != 0u)
		host_dma_tbl_cnt++;

	bytes = lines * FW_LINE_BYTES;
	if ((address & (FW_LINE_BYTES - 1u)) != 0 || ((uintptr_t)dmem & (FW_LINE_BYTES - 1u)) != 0) {
		host_check(0, "a DMA of an unaligned line");
		return -1;
	}
	if (host_dma_fail_addr != ~0ull && address <= host_dma_fail_addr &&
	    address + bytes > host_dma_fail_addr) {
		return -1;
	}
	if (address >= HOST_MEM_BYTES || bytes > HOST_MEM_BYTES - address) {
		host_check(0, "a DMA outside the memory");
		return -1;
	}
	write = (go & HW_DMA_GO_WRITE) != 0;
	error = host_prot_dma(address, lines, go);
	if (error != 0) {
		if (!write)
			memset(dmem, 0, bytes);
		return -1;
	}
	if (write) {
		memcpy(&host_mem[address], dmem, bytes);
	} else {
		memcpy(dmem, &host_mem[address], bytes);
	}
	return 0;
}

/* Starts a frame in the staging. */
void
host_frame_begin(void)
{
	host_sp = 0;
	memset(&host_mem[HOST_RESULTS], 0xFF, 0x1000);
}

/* A staged word. */
void
host_u32(
	uint32_t value)
{
	host_poke(HOST_STAGING + host_sp * 4u, value);
	host_sp++;
}

/* A staged u64, low word first. */
void
host_u64(
	uint64_t value)
{
	host_u32((uint32_t)value);
	host_u32((uint32_t)(value >> 32));
}

/* A staged command's envelope with a result record. */
void
host_record(
	uint32_t number,
	uint32_t index)
{
	host_u32(number);
	host_u32(GHCI_V_REPLY);
	host_u32(index);
}

/* A staged recorded command's envelope (no result). */
void
host_cmd(
	uint32_t number)
{
	host_u32(number);
	host_u32(0);
	host_u32(GHCI_FRAME_NO_RESULT);
}

/* Runs the staged frame as one GHCI_FRAME packet; gives the frame's status. */
uint32_t
host_frame_run(
	uint32_t tag,
	uint32_t records)
{
	uint32_t packet[8];
	uint32_t index;

	packet[0] = GHCI_GPU_OP_FRAME;
	packet[1] = GHCI_V_RESULT;
	packet[2] = HOST_FRAME_RESULT;
	packet[3] = HOST_STAGING;
	packet[4] = 0;
	packet[5] = host_sp * 4u;
	packet[6] = HOST_RESULTS;
	packet[7] = records;
	for (index = 0; index < 8u; index++)
		host_poke(HOST_PACKET + index * 4u, packet[index]);
	host_pkt_addr = HOST_PACKET;
	host_pkt_dwords = 8;
	host_step(tag);
	return host_peek(HOST_FRAME_RESULT);
}

/* Runs one ring packet of a gpu-op with its arguments; its result goes to HOST_FRAME_RESULT + 16. */
void
host_ring(
	uint32_t tag,
	uint32_t number,
	const uint32_t *args,
	uint32_t count)
{
	uint32_t index;

	host_poke(HOST_PACKET, number);
	host_poke(HOST_PACKET + 4u, GHCI_V_RESULT);
	host_poke(HOST_PACKET + 8u, HOST_FRAME_RESULT + 16u);
	for (index = 0; index < count; index++)
		host_poke(HOST_PACKET + 12u + index * 4u, args[index]);
	host_pkt_addr = HOST_PACKET;
	host_pkt_dwords = 3u + count;
	host_step(tag);
}

/*
 * Runs a raw ring packet (a GHCI command of `hdr`: its opcode, size and
 * flags) with the dwords after the header.
 */
void
host_raw(
	uint32_t tag,
	uint32_t hdr,
	const uint32_t *args,
	uint32_t count)
{
	uint32_t index;

	for (index = 0; index < count; index++)
		host_poke(HOST_PACKET + index * 4u, args[index]);
	host_pkt_addr = HOST_PACKET;
	host_pkt_dwords = count;
	host_pkt_hdr = hdr;
	host_step(tag);
	host_pkt_hdr = 0;
}

/* Sets the BIND_EPOCH the hardware shows (a board reset, or a bind that is not the firmware's). */
void
host_bind_epoch_set(
	uint32_t value)
{
	host_bind_epoch = value;
	host_bind_pending = 0;
}

/* Holds the counter (the session SET_REGs are pending) or releases it: the pending ones count. */
void
host_bind_epoch_hold(
	int hold)
{
	host_bind_hold = hold;
	if (!hold) {
		host_bind_epoch += host_bind_pending;
		host_bind_pending = 0;
	}
}

/* Whether a SET_REG wrote the STATE word in the case. */
int
host_state_written(
	uint32_t index)
{
	return index < HOST_STATE_WORDS && host_state_set[index] != 0;
}

/* Runs the packet the window shows; with a trace, as a step of the scene. */
static void
host_step(
	uint32_t tag)
{
	uint32_t index;

	/* The packet's slot, as the CP latches it when the firmware takes the packet. */
	host_packet_slot = host_prot_slot(tag);

	if (host_trace == NULL) {
		fw_packet_run(tag);
		return;
	}

	/* What the host wrote, then the packet. */
	host_trace_memory();
	fprintf(host_trace, "V %x %x", tag, host_pkt_dwords);
	for (index = 0; index < host_pkt_dwords; index++)
		fprintf(host_trace, " %x", host_peek(host_pkt_addr + index * 4u));
	fprintf(host_trace, "\n");

	fw_packet_run(tag);

	/* The µops of the step, the results, and the memory as the step left it. */
	fprintf(host_trace, "U %x", host_uop_count - host_traced_uops);
	for (index = host_traced_uops; index < host_uop_count; index++)
		fprintf(host_trace, " %x", host_uops[index]);
	fprintf(host_trace, "\n");
	host_traced_uops = host_uop_count;
	host_trace_results();
	memcpy(host_shadow, host_mem, HOST_MEM_BYTES);
}

/* The trace's W lines: the runs of words that differ from the shadow. */
static void
host_trace_memory(void)
{
	uint32_t address;
	uint32_t end;
	uint32_t run;
	int changed;

	address = 0;
	while (address < HOST_MEM_BYTES) {
		/* The next word that differs. */
		changed = memcmp(&host_mem[address], &host_shadow[address], 4);
		if (changed == 0) {
			address += 4u;
			continue;
		}

		/* Its run, to 64 words. */
		end = address + 4u;
		while (end < HOST_MEM_BYTES && end - address < 256u) {
			changed = memcmp(&host_mem[end], &host_shadow[end], 4);
			if (changed == 0)
				break;
			end += 4u;
		}
		fprintf(host_trace, "W %x %x", address, (end - address) / 4u);
		for (run = address; run < end; run += 4u)
			fprintf(host_trace, " %x", host_peek(run));
		fprintf(host_trace, "\n");
		address = end;
	}
}

/* The trace's E lines: the packet's result record and a frame's records. */
static void
host_trace_results(void)
{
	uint32_t number;
	uint32_t result;
	uint32_t records;
	uint32_t base;
	uint32_t index;

	number = host_peek(host_pkt_addr);
	if ((host_peek(host_pkt_addr + 4u) & GHCI_V_RESULT) == 0)
		return;
	result = host_peek(host_pkt_addr + 8u);
	fprintf(host_trace, "E %x %x\nE %x %x\n", result, host_peek(result), result + 4u, host_peek(result + 4u));

	/* INIT's and the diagnostics' reply; not where INIT's packet was, which the harness's ring decides. */
	if (number == GHCI_GPU_OP_INIT ||
	    number == GHCI_GPU_OP_DIAG_ECHO ||
	    number == GHCI_GPU_OP_DIAG_WRITE ||
	    number == GHCI_GPU_OP_DIAG_SUM) {
		for (index = 2u; index < GHCI_REPLY_WORDS; index++) {
			if (number == GHCI_GPU_OP_INIT && index == GHCI_INIT_PACKET)
				continue;
			fprintf(host_trace, "E %x %x\n", result + index * 4u, host_peek(result + index * 4u));
		}
		return;
	}
	if (number != GHCI_GPU_OP_FRAME)
		return;
	base = host_peek(host_pkt_addr + 24u);
	records = host_peek(host_pkt_addr + 28u);
	for (index = 0; index < records * 2u; index++)
		fprintf(host_trace, "E %x %x\n", base + index * 4u, host_peek(base + index * 4u));
}

/* A staged command's result status. */
int32_t
host_result(
	uint32_t index)
{
	return (int32_t)host_peek(HOST_RESULTS + index * 8u);
}

/* A staged command's result aux word. */
uint32_t
host_result_aux(
	uint32_t index)
{
	return host_peek(HOST_RESULTS + index * 8u + 4u);
}

/* The last ring packet's status. */
int32_t
host_ring_result(void)
{
	return (int32_t)host_peek(HOST_FRAME_RESULT + 16u);
}

/* Counts a failed check. */
void
host_check(
	int condition,
	const char *what)
{
	if (condition)
		return;
	host_failures++;
	printf("  FAIL %s\n", what);
}

/* The index of the next µop packet header of an op (class 0) from a word, or the count. */
uint32_t
host_uop_find(
	uint32_t op,
	uint32_t from)
{
	uint32_t index;
	uint32_t word;

	index = 0;
	while (index < host_uop_count) {
		word = host_uops[index];
		if (word == 0x00000633u) {
			index += 6u;
			continue;
		}
		if (index >= from && GHCI_PKT_GET_CLASS(word) == GHCI_PKT_CLASS_STD && ((word >> 24) & 0x3Fu) == op)
			return index;
		index += 1u + (word & 0xFFu);
	}
	return host_uop_count;
}

/* The number of µop packets of an op. */
uint32_t
host_uops_of(
	uint32_t op)
{
	uint32_t index;
	uint32_t count;

	count = 0;
	index = host_uop_find(op, 0);
	while (index < host_uop_count) {
		count++;
		index = host_uop_find(op, index + 1u);
	}
	return count;
}

/* The sequencer's model of one µop packet. */
static void
host_run_uop(
	const uint32_t *packet,
	uint32_t count)
{
	uint32_t op;
	uint32_t index;

	if (packet[0] == 0x00000633u && count == 6u) {
		host_l2_flushes++;
		return;
	}
	if (GHCI_PKT_GET_CLASS(packet[0]) != GHCI_PKT_CLASS_STD) {
		host_check(0, "a µop packet of another class in the FIFO");
		return;
	}
	if ((packet[0] & 0xFFu) + 1u != count) {
		host_check(0, "a µop packet's length");
		return;
	}
	op = (packet[0] >> 24) & 0x3Fu;
	if (op == 0x3Fu) {
		host_fault_count++;
		host_last_fault_tag = (packet[0] >> 16) & 0xFFu;
		host_last_fault_kind = (packet[0] >> 8) & 0xFu;
		host_last_fault_syndrome = host_fault_syndrome_reg;
		host_last_fault_va = host_fault_addr_ovr_v ? host_fault_addr_ovr : 0ull;
		host_fault_syndrome_reg = 0u;
		host_fault_addr_ovr_v = 0u;
		return;
	}
	if (op == GHCI_OP_SET_REG) {
		for (index = 1; index + 1u < count; index += 2u) {
			uint32_t reg = packet[index];
			uint32_t val = packet[index + 1u];
			if (reg >= HOST_STATE_WORDS) {
				host_check(0, "SET_REG past the STATE");
				continue;
			}
			host_state[reg] = val;
			host_state_set[reg] = 1;
			if (reg >= GHCI_S_VIEWPORT && reg < GHCI_S_VIEWPORT + 6u) {
				uint32_t vpi = host_state[GHCI_S_VIEWPORT_IDX] & 0xFu;
				host_viewports[vpi][reg - GHCI_S_VIEWPORT] = val;
			} else if (reg == GHCI_S_SCISSOR_MIN) {
				uint32_t vpi = host_state[GHCI_S_VIEWPORT_IDX] & 0xFu;
				host_scissors[vpi][0] = val;
			} else if (reg == GHCI_S_SCISSOR_MAX) {
				uint32_t vpi = host_state[GHCI_S_VIEWPORT_IDX] & 0xFu;
				host_scissors[vpi][1] = val;
			} else if (reg == GHCI_S_RT0_LAYER_STRIDE) {
				host_rt_layer_stride[0] = val;
			} else if (reg == GHCI_S_RT_LAYER_STRIDE_DATA) {
				host_rt_layer_stride[host_state[GHCI_S_RT_LAYER_STRIDE_IDX] & 7u] = val;
			} else if (reg == GHCI_S_LC_OFFSET) {
				host_lc_ptr = val & 0x1FFu;
			} else if (reg == GHCI_S_LC_DATA) {
				host_lc_bank[host_lc_ptr & 0x1FFu] = val;
				host_lc_ptr = (host_lc_ptr + 1u) & 0x1FFu;
			}
			if (reg == HOST_REG_SESSION) {
				if (host_bind_hold)
					host_bind_pending++;
				else
					host_bind_epoch++;
			}
		}
		return;
	}
	if (op == GHCI_OP_BLIT)
		host_blit();

	/* RESULT and QUERY write their words (the counter of the model is host_query_val). */
	if (op == GHCI_OP_RESULT && count == 4u) {
		host_poke(packet[1], packet[2]);
		host_poke(packet[1] + 4u, packet[3]);
	}
	if (op == GHCI_OP_QUERY && (count == 2u || count == 3u) && (packet[0] & 0x100u) == 0) {
		host_poke(packet[1], host_query_val);
		host_poke(packet[1] + 4u, 0);
	}
}

static uint32_t
host_f32_ord(uint32_t f)
{
	return (f & 0x80000000u) ? ~f : (f | 0x80000000u);
}

/* The blitter's model: linear FILL, COPY (with KEEP), and GHCI 1.1 DS_RESOLVE. */
static void
host_blit(void)
{
	uint32_t op;
	uint32_t ps;
	uint32_t width;
	uint32_t height;
	uint32_t x;
	uint32_t y;
	uint32_t byte;
	uint32_t keep;
	uint32_t dst;
	uint32_t src;
	uint8_t pixel[16];
	uint8_t *to;

	op = host_state[GHCI_S_BLT_OP];
	ps = 4;
	switch ((op >> 8) & 3u) {
	case 1:
		ps = 2;
		break;
	case 2:
		ps = 8;
		break;
	case 3:
		ps = 1;
		break;
	default:
		if ((op >> 13) & 1u)
			ps = 16;
		break;
	}
	keep = (op >> 16) & 0xFu;
	width = host_state[GHCI_S_BLT_SIZE] & 0xFFFFu;
	height = host_state[GHCI_S_BLT_SIZE] >> 16;
	memcpy(pixel, &host_state[GHCI_S_BLT_COLOR], 4);
	memcpy(pixel + 4, &host_state[0x00C], 12);

	/* GHCI 1.1 hardware DS resolve emulation (S_BLT_DS_RESOLVE 0x1F9) */
	if ((op & 7u) == GHCI_BLT_RESOLVE && (host_state[GHCI_S_BLT_DS_RESOLVE] & (1u << 31)) != 0u) {
		uint32_t dsr = host_state[GHCI_S_BLT_DS_RESOLVE];
		uint32_t dm = dsr & 7u;
		uint32_t sm = (dsr >> 4) & 7u;
		uint32_t sl2 = (dsr >> 10) & 3u;
		uint32_t fmt = (dsr >> 12) & 0xFFu;
		uint32_t nsamp = 1u << sl2;
		uint32_t i;
		host_ds_resolve_kicks++;
		for (y = 0u; y < height; y++) {
			for (x = 0u; x < width; x++) {
				uint32_t s_off = host_state[GHCI_S_BLT_SRC_BASE] +
					(y + (host_state[GHCI_S_BLT_SRC_XY] >> 16)) * host_state[GHCI_S_BLT_SRC_STRIDE] +
					(x + (host_state[GHCI_S_BLT_SRC_XY] & 0xFFFFu)) * nsamp * ps;
				uint32_t d_off = host_state[GHCI_S_BLT_DST_BASE] +
					(y + (host_state[GHCI_S_BLT_DST_XY] >> 16)) * host_state[GHCI_S_BLT_DST_STRIDE] +
					(x + (host_state[GHCI_S_BLT_DST_XY] & 0xFFFFu)) * ps;
				uint8_t *sp = &host_mem[s_off];
				uint8_t *dp = &host_mem[d_off];
				if (fmt == GHCI_FMT_D16_UNORM) {
					uint16_t v0;
					memcpy(&v0, sp, 2u);
					for (i = 1u; i < nsamp; i++) {
						uint16_t vi;
						memcpy(&vi, sp + i * 2u, 2u);
						if ((dm == 3u && vi < v0) || (dm == 4u && vi > v0))
							v0 = vi;
					}
					memcpy(dp, &v0, 2u);
				} else if (fmt == GHCI_FMT_S8_UINT) {
					uint8_t s0 = sp[0];
					for (i = 1u; i < nsamp; i++) {
						if ((sm == 3u && sp[i] < s0) || (sm == 4u && sp[i] > s0))
							s0 = sp[i];
					}
					dp[0] = s0;
				} else if (fmt == GHCI_FMT_D24_UNORM_S8_UINT || fmt == GHCI_FMT_X8D24_UNORM_P32) {
					uint32_t v0, d0, s0, outw = 0u;
					memcpy(&v0, sp, 4u);
					d0 = v0 & 0xFFFFFFu;
					s0 = v0 >> 24;
					for (i = 1u; i < nsamp; i++) {
						uint32_t vi;
						memcpy(&vi, sp + i * 4u, 4u);
						if ((dm == 3u && (vi & 0xFFFFFFu) < d0) || (dm == 4u && (vi & 0xFFFFFFu) > d0))
							d0 = vi & 0xFFFFFFu;
						if ((sm == 3u && (vi >> 24) < s0) || (sm == 4u && (vi >> 24) > s0))
							s0 = vi >> 24;
					}
					outw = d0 | ((fmt == GHCI_FMT_D24_UNORM_S8_UINT) ? (s0 << 24) : 0u);
					memcpy(dp, &outw, 4u);
				} else {
					uint32_t d0;
					uint8_t s0 = (ps == 8u) ? sp[4] : 0u;
					memcpy(&d0, sp, 4u);
					for (i = 1u; i < nsamp; i++) {
						uint32_t di;
						memcpy(&di, sp + i * ps, 4u);
						if ((dm == 3u && host_f32_ord(di) < host_f32_ord(d0)) ||
						    (dm == 4u && host_f32_ord(di) > host_f32_ord(d0)))
							d0 = di;
						if (ps == 8u) {
							uint8_t si = sp[i * 8u + 4u];
							if ((sm == 3u && si < s0) || (sm == 4u && si > s0))
								s0 = si;
						}
					}
					memcpy(dp, &d0, 4u);
					if (ps == 8u) {
						dp[4] = s0;
						dp[5] = dp[6] = dp[7] = 0u;
					}
				}
			}
		}
		return;
	}
	if ((op & 7u) > 1u)
		return;
	for (y = 0; y < height; y++) {
		for (x = 0; x < width; x++) {
			dst = host_state[GHCI_S_BLT_DST_BASE] +
			    (y + (host_state[GHCI_S_BLT_DST_XY] >> 16)) * host_state[GHCI_S_BLT_DST_STRIDE] +
			    (x + (host_state[GHCI_S_BLT_DST_XY] & 0xFFFFu)) * ps;
			src = host_state[GHCI_S_BLT_SRC_BASE] +
			    (y + (host_state[GHCI_S_BLT_SRC_XY] >> 16)) * host_state[GHCI_S_BLT_SRC_STRIDE] +
			    (x + (host_state[GHCI_S_BLT_SRC_XY] & 0xFFFFu)) * ps;
			if (dst + ps > HOST_MEM_BYTES || src + ps > HOST_MEM_BYTES) {
				host_check(0, "a blit outside the memory");
				return;
			}
			to = &host_mem[dst];
			for (byte = 0; byte < ps; byte++) {
				if (ps == 4u && ((keep >> byte) & 1u) != 0)
					continue;
				if ((op & 7u) == GHCI_BLT_FILL) {
					to[byte] = pixel[byte];
				} else {
					to[byte] = host_mem[src + byte];
				}
			}
		}
	}
}
