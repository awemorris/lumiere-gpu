/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The entry of the hello program, the entry of its second hart and its data.
 *
 * The firmware enters _start on hart 0 in S mode with translation off, a0
 * the hart and a1 the device tree.  Nothing here clears bss: that the loader
 * cleared it is one of the things the program reports.
 */

	.section .text.boot, "ax"
	.globl	_start
	.balign	4
_start:
	lla	sp, __stack_top
	call	payload_main
halt:
	wfi
	j	halt

/*
 * Hart 1 is started here with a0 the hart.  It stores the hart plus one in
 * payload_hart1_flag and sleeps.
 */
	.globl	payload_hart1_entry
	.balign	4
payload_hart1_entry:
	lla	t0, payload_hart1_flag
	addi	t1, a0, 1
	fence	rw, rw
	sd	t1, 0(t0)
	fence	rw, rw
sleep1:
	wfi
	j	sleep1

/* Initialized data the loader must have copied. */
	.section .data.payload, "aw"
	.globl	payload_data
	.globl	payload_data_end
	.balign	8
payload_data:
	.fill	4096, 4, 0x5a5a1234
payload_data_end:

/* Read-only bytes that give the kernel's file some size. */
	.section .rodata.payload, "a"
	.balign	8
	.fill	8192, 4, 0x66696c6c

/* Zeros that only the loader may have written. */
	.section .bss.check, "aw", @nobits
	.globl	payload_zero
	.globl	payload_zero_end
	.balign	8
payload_zero:
	.zero	8192
payload_zero_end:

	.section .stack, "aw", @nobits
	.balign	16
	.zero	8192
__stack_top:
