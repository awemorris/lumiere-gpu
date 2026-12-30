/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The control window of atg_cpu (spec/gpu/cp/atg_cpu.md): word registers
 * at 0xF000_0000 + 4 x index.  Every window access takes two cycles (DMEM
 * accesses take three cycles); a UOP store waits while the µop FIFO is full.
 */

#ifndef FW_CP_HW_H
#define FW_CP_HW_H

#include <stdint.h>

#define HW_WINDOW 0xF0000000u

/* Window word indices. */
#define HW_PKT_ADDR 0x00u	/* R: GPU address of the class V packet's dword1 */
#define HW_PKT_ADDR_HI 0x05u	/* R: GPU address [63:32] of the class V packet's dword1 */
#define HW_PKT_DWORDS 0x01u	/* R: its n */
#define HW_PKT_INFO 0x02u	/* R: [7:0] tag, [31] waiting; the read takes it */
#define HW_PKT_HDR  0x0Eu	/* R: the ring packet's dword0 header */
#define HW_BIND_EPOCH 0x0Fu	/* R: incremented on each CMD_BIND_SESSION */
#define HW_DONE 0x03u	/* W: the packet is finished */
#define HW_UOP 0x04u	/* W: a µop dword */
#define HW_UOP_LAST 0x05u	/* W: the last dword of a µop packet */
#define HW_UOP_FREE 0x06u	/* R: free FIFO entries */
#define HW_STATE_IDX 0x07u	/* W: STATE index to read */
#define HW_STATE_DATA 0x08u	/* R: STATE[STATE_IDX] */
#define HW_FENCE_LAST 0x09u	/* R */
#define HW_CYCLE 0x0Au	/* R: cycle counter [31:0] */
#define HW_CYCLE_HI 0x04u	/* R: cycle counter [63:32] (read-only alias) */
#define HW_IRQ 0x0Cu	/* R: [0] packet, [1] fence, [2] halt request */
#define HW_IRQ_EN 0x0Du	/* RW: interrupt enables */
#define HW_DMA_AMB 0x10u	/* RW: GPU address (line aligned) */
#define HW_DMA_AMB_HI 0x14u	/* RW: GPU address [63:32] */
#define HW_FAULT_LOG_CTL 0x15u	/* W: [0] fault_log_en, [1] pulse IRQ_FAULT */
#define HW_CLI_FAULT_INFO 0x16u	/* R/W1C: [0] valid, [4:1] kind, [8:5] unit, [9] write, [31:16] sess */
#define HW_CLI_FAULT_ADDR 0x17u	/* R: faulting address [31:0] */
#define HW_ASYNC_FAULT 0x17u	/* W: trigger async Session 0 fault (bits [3:0] = fault kind) */
#define HW_CLI_FAULT_ADDR_HI 0x18u	/* R: faulting address [63:32] */
#define HW_FW_PMEM_CTL 0x18u		/* W: [0] wdt_hold_fw, [1] fw_prot_zero_done */
#define HW_FAULT_SYNDROME 0x19u	/* W: [15:0] syndrome for next UOP_LAST fault */
#define HW_TS_HI 0x19u	/* R: monotonic timestamp [63:32] */
#define HW_LOCAL_BASE 0x1Au	/* R: local VRAM physical base [31:0] */
#define HW_LOCAL_BYTES 0x1Bu	/* R: local VRAM size in bytes [31:0] */
#define HW_HOST_LIMIT 0x1Cu	/* R: host PA limit [31:0] (0 = unlimited) */
#define HW_CLI_FAULT_SESS 0x1Du	/* R: [31:16] sess, [0] valid */
#define HW_FAULT_ADDR_OVR_LO 0x1Eu	/* W: fault addr override [31:0] */
#define HW_FAULT_ADDR_OVR_HI 0x1Fu	/* W: fault addr override [63:32] */
#define HW_DMA_MEM 0x11u	/* RW: DMEM byte offset (line aligned) */
#define HW_DMA_GO 0x12u	/* W: [15:0] lines, [16] DMEM to memory */
#define HW_DMA_STATUS 0x13u	/* R: [0] busy, [1] error, [15:8] writes unanswered */
#define HW_FW_STATUS 0x20u	/* W: [15:8] state, [16] PARK; R: CPFW_STATUS */
#define HW_MBOX0 0x21u	/* RW: CPFW_MBOX0..3 at 0x21-0x24 */
#define HW_FW_VERSION 0x25u	/* RW: CPFW_VERSION */
#define HW_SU_CAPS 0x26u	/* R: [23:16] NREGS, [15:0] RESIDENT_WARPS */
#define HW_TS_LO 0x27u	/* R: monotonic timestamp [31:0] */
#define HW_PROT_SLOT 0x28u	/* W: [7:0] hw_tag, [13:8] slot (0: unmapped), [31:16] logical session_id */
#define HW_PROT_INV_G 0x29u	/* W: the first granule of an invalidation */
#define HW_PROT_GIDX 0x2Au	/* W: the CAM entry GCTL writes */
#define HW_PROT_GBASE 0x2Bu	/* W: its first granule */
#define HW_PROT_GLIMIT 0x2Cu	/* W: its end granule (exclusive) */
#define HW_PROT_GCTL 0x2Du	/* W: [0] valid, [1] read, [2] write, [13:8] slot; writes the entry */
#define HW_PROT_INFO 0x2Eu	/* R: [0] PROT, [1] a table, [2] drained, [3] invalidation pending, [13:8] slots, [31:16] grants */
#define HW_PROT_TBASE 0x2Fu	/* R: PROT_TABLE */
#define HW_PROT_G0 0x30u	/* R: the table's first granule */
#define HW_PROT_G1 0x31u	/* R: its end granule */
#define HW_PROT_G0_HI 0x29u	/* R: the table's first granule [63:32] */
#define HW_PROT_G1_HI 0x2Au	/* R: its end granule [63:32] */
#define HW_UOP_SELF 0x32u	/* W: [0] the next µop packet is the firmware's own wait */
#define HW_PROT_INV_N 0x33u	/* W: granules of the invalidation (0: all); starts it */
#define HW_PROT_TBASE_HI 0x32u	/* R: PROT_TABLE_HI */

/* PA-level protected memory bitmap sub-bus (when CAP_PROTECTED_MEMORY == 1). */
#define HW_PMEM_INV_G 0x29u	/* W: first PA granule (PA >> 12) */
#define HW_PMEM_TBASE_HI_W 0x2Eu	/* W: bitmap base PA [63:32] */
#define HW_PMEM_TBASE_LO_W 0x2Fu	/* W: bitmap base PA [31:12] */
#define HW_PMEM_INV_N 0x33u	/* W: granule count (0: all); triggers PLB inval */
#define HW_PMEM_INV_PEND 0x2Eu	/* R: [0] PLB invalidation pending */
#define HW_PMEM_TBASE_LO_R 0x2Fu	/* R: bitmap base PA [31:0] */
#define HW_PMEM_TBASE_HI_R 0x32u	/* R: bitmap base PA [63:32] */

/* Capability ROM query window (10-bit index in v003). */
#define HW_CAPS_IDX 0x34u	/* W/R: [9:0] capability dword index */
#define HW_CAPS_DATA 0x35u	/* R: capability ROM dword at HW_CAPS_IDX */

/* MMU registers (0x36-0x3F). */
#define HW_BOOT_CAPS 0x36u	/* R: BOOT_CAPS */
#define HW_MMU_FAULT_VA_HI 0x37u	/* R: faulting GPU VA [VA_BITS-1:32] */
#define HW_MMU_SESSION 0x38u	/* W: [3:0] hw_slot, [8] open, [9] close, [10] protected, [31:16] logical session_id */
#define HW_MMU_ROOT_PT 0x39u	/* W: [31:0] root PT PPN low [43:12] */
#define HW_MMU_FLUSH 0x3Au	/* W: [0] trigger, [1] all, [7:4] session */
#define HW_MMU_INFLIGHT 0x3Bu	/* R: [15:0] in-flight transaction count */
#define HW_MMU_STATUS 0x3Cu	/* R: [0] fault_valid, [4:1] fault_kind, [8:5] session, [12:9] client */
#define HW_MMU_FAULT_VA 0x3Du	/* R: [31:0] faulting GPU VA */
#define HW_DEVICE_CAPS 0x3Eu	/* R: DEVICE_CAPS */
#define HW_MMU_ROOT_PT_HI 0x3Fu	/* W: upper PPN bits [PPN_BITS-33:0] when PA > 44 */
#define HW_UNITS 0x3Fu	/* R: UNITS bitmask */

#define HW_PKT_INFO_WAITING 0x80000000u
#define HW_IRQ_HALT 0x4u
#define HW_DMA_GO_WRITE 0x10000u
#define HW_DMA_GO_CHK 0x20000u	/* the copy is checked for the packet's protected session */
#define HW_DMA_GO_TBL 0x40000u	/* the copy writes the protection table / PMEM bitmap */
#define HW_DMA_GO_NOCACHE 0x80000u	/* bypass shared L2 cache */
#define HW_DMA_GO_PROT 0x100000u	/* protected-session tagged request (c_req_prot = 1) */
#define HW_DMA_GO_VIRT 0x200000u	/* virtual-addressed DMA request (c_req_virt = 1) */
#define HW_DMA_GO_SESSION_SHIFT 22u	/* [25:22] session slot for virtual DMA */
#define HW_FW_PMEM_WDT_HOLD 0x1u
#define HW_FW_PMEM_ZERO_DONE 0x2u
#define HW_MMU_SESSION_PROT (1u << 10)
#define HW_PROT_INFO_HAS 0x1u
#define HW_PROT_INFO_TABLE 0x2u
#define HW_PROT_INFO_DRAINED 0x4u
#define HW_PROT_INFO_PENDING 0x8u
#define HW_PROT_GCTL_VALID 0x1u
#define HW_PROT_GCTL_READ 0x2u
#define HW_PROT_GCTL_WRITE 0x4u
#define HW_DMA_BUSY 0x1u
#define HW_DMA_ERROR 0x2u
#define HW_DMA_WRITES 0xFF00u
#define HW_FW_PARK 0x10000u

/* The DMEM's place in the core's address space. */
#define HW_DMEM_BASE 0x00020000u

#ifdef FW_HOST

/*
 * A host build (the firmware's tests in fw/cp/tests/): the window and the
 * line DMA are the test's functions, and the DMA takes DMEM by pointer
 * (`go`: DMA_GO's bits above the lines, the direction and the protection).
 */
uint32_t hw_read(uint32_t index);
void hw_write(uint32_t index, uint32_t value);
int hw_host_dma(uint64_t address, void *dmem, uint32_t lines, uint32_t go);

#else

/*
 * Reads one window register.
 */
static inline uint32_t
hw_read(
	uint32_t index)
{
	volatile uint32_t *word;

	/* The window decodes the word index from the address. */
	word = (volatile uint32_t *)(HW_WINDOW + index * 4u);

	/* Succeeded: the register's value. */
	return *word;
}

/*
 * Writes one window register.
 */
static inline void
hw_write(
	uint32_t index,
	uint32_t value)
{
	volatile uint32_t *word;

	/* The window decodes the word index from the address. */
	word = (volatile uint32_t *)(HW_WINDOW + index * 4u);
	*word = value;
}

#endif

#endif
