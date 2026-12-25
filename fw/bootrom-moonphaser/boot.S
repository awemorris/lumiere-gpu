/*
 * Moonphaser SoC v1 BootROM Startup (RV64I)
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * RESET_PC = 0x0001_0000
 *
 * Secondary-hart OCM Wakeup Mailbox Protocol (0x0002_7FE0 .. 0x0002_7FFF,
 * hardware-cleared to 0 on warm/cold reset in mp_ocm):
 *   0x0002_7FE0 (64b): boot-ready seal = 0x4D50574B ("MPWK"), written by Hart 0
 *                      immediately after clearing entry/arg
 *   0x0002_7FE8 (64b): reserved (0)
 *   0x0002_7FF0 (64b): secondary-hart entry PC (written last by SMP kernel)
 *   0x0002_7FF8 (64b): secondary-hart opaque arg (a1; written before entry PC)
 */

	.section .text.init, "ax"
	.global _start
	.global _trap_handler

_start:
	/* Disable all M-mode interrupts */
	csrw    mie, zero
	csrw    mip, zero

	/* Set early trap vector */
	la      t0, _trap_handler
	csrw    mtvec, t0

	/* Park secondary harts (mhartid != 0) cleanly until SMP kernel wakes them */
	csrr    t0, mhartid
	bnez    t0, _secondary_park

	/* Hart 0: clear secondary-hart wakeup mailbox FIRST before any .data/.bss work,
	 * then publish "MPWK" boot-ready seal so secondary harts never read stale data. */
	li      t0, 0x00027FE0
	sd      zero, 16(t0)    /* 0x0002_7FF0: entry PC = 0 */
	sd      zero, 24(t0)    /* 0x0002_7FF8: arg      = 0 */
	sd      zero, 8(t0)     /* 0x0002_7FE8: reserved = 0 */
	fence   rw, rw
	li      t1, 0x4D50574B  /* "MPWK" */
	sd      t1, 0(t0)       /* 0x0002_7FE0: mailbox ready seal */
	fence   rw, rw

	/* Hart 0: setup stack in OCM (0x0002_7F00) */
	la      sp, _stack_top

	/* Copy .data from BootROM to OCM */
	la      t0, _data_lma
	la      t1, _data_start
	la      t2, _data_end
1:
	bgeu    t1, t2, 2f
	ld      t3, 0(t0)
	sd      t3, 0(t1)
	addi    t0, t0, 8
	addi    t1, t1, 8
	j       1b

	/* Zero .bss in OCM */
2:
	la      t1, _bss_start
	la      t2, _bss_end
3:
	bgeu    t1, t2, 4f
	sd      zero, 0(t1)
	addi    t1, t1, 8
	j       3b

4:
	/* Enter C bootloader */
	call    bootrom_main

	/* Should not return; halt cleanly */
_halt:
	wfi
	j       _halt

_secondary_park:
	/* Wait for Hart 0's "MPWK" seal at 0x0002_7FE0 before polling entry PC
	 * (prevents stale OCM jump on warm reset even if OCM is not reset-cleared).
	 * Backoff loop avoids hammering the serialized MMIO bus when WFI is a NOP. */
	li      t1, 0x00027FE0
	li      t3, 0x4D50574B
5:
	wfi
	li      t4, 64
6:
	addi    t4, t4, -1
	bnez    t4, 6b
	ld      t2, 0(t1)
	bne     t2, t3, 5b

	/* Poll OCM wakeup mailbox (0x0002_7FF0 = entry PC, 0x0002_7FF8 = arg) */
7:
	wfi
	li      t4, 64
8:
	addi    t4, t4, -1
	bnez    t4, 8b
	ld      t2, 16(t1)
	beqz    t2, 7b
	csrr    a0, mhartid
	ld      a1, 24(t1)
	fence   rw, rw
	fence.i
	jr      t2

	.align  4
_trap_handler:
	/* Diagnostic early trap report via C helper (safe stack reset in OCM) */
	la      sp, _stack_top
	csrr    a0, mcause
	csrr    a1, mepc
	call    bootrom_trap
9:
	wfi
	j       9b
