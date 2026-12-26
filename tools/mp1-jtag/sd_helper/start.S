/*
 * Moonphaser SoC v1 — Bare-Metal RV64I SDIO Helper Entry
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

	.section .text.start, "ax"
	.globl _start
_start:
	/* Park secondary harts; only hart 0 runs the SDIO helper */
	csrr	t0, mhartid
	bnez	t0, _park

	/* Set stack pointer to 0x80010000 (top of 64 KiB helper region) */
	li	sp, 0x80010000

	/* Zero .bss */
	la	t0, __bss_start
	la	t1, __bss_end
1:
	bgeu	t0, t1, 2f
	sd	zero, 0(t0)
	addi	t0, t0, 8
	j	1b
2:
	call	sd_helper_main

_park:
	j	_park
