/*
 * Moonphaser SoC v1 BootROM Startup (RV64I)
 * Copyright (C) 2026 Awe Morris
 * SPDX-License-Identifier: Zlib
 *
 * RESET_PC = 0x0001_0000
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
	/* Clear secondary-hart wakeup mailbox at 0x0002_7FF0 */
	li      t0, 0x00027FF0
	sd      zero, 0(t0)
	sd      zero, 8(t0)

	/* Enter C bootloader */
	call    bootrom_main

	/* Should not return; halt cleanly */
_halt:
	wfi
	j       _halt

_secondary_park:
	/* Poll OCM wakeup mailbox (0x0002_7FF0 = entry PC, 0x0002_7FF8 = arg) */
	li      t1, 0x00027FF0
5:
	wfi
	ld      t2, 0(t1)
	beqz    t2, 5b
	csrr    a0, mhartid
	ld      a1, 8(t1)
	fence   rw, rw
	fence.i
	jr      t2

	.align  4
_trap_handler:
	/* Simple diagnostic spin on unexpected early trap */
	wfi
	j       _trap_handler
