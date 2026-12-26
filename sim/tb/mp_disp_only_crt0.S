/*
 * Moonphaser SoC v1 — Display-Only Integration Test Startup
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

	.section .text.start, "ax"
	.globl _start

_start:
	csrr	t0, mhartid
	bnez	t0, secondary_park

	la	sp, stack_hart0_top
	la	t0, __bss_start
	la	t1, __bss_end
1:
	bgeu	t0, t1, 2f
	sd	zero, 0(t0)
	addi	t0, t0, 8
	j	1b
2:
	call	disp_main
3:
	j	3b

secondary_park:
	wfi
	j	secondary_park
