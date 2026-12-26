/*
 * Moonphaser SoC v1 — Bare-Metal RV64I SDIO Helper Linker Script
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

SECTIONS
{
	. = 0x80000000;

	.text : {
		*(.text.start)
		*(.text*)
	}

	.rodata : ALIGN(8) {
		*(.rodata*)
		*(.srodata*)
		*(.got*)
	}

	/* Keep mutable globals completely isolated from the immutable code blob */
	. = 0x80007000;

	.data : ALIGN(64) {
		*(.data*)
		*(.sdata*)
	}

	.bss (NOLOAD) : ALIGN(64) {
		__bss_start = .;
		*(.bss*)
		*(.sbss*)
		*(COMMON)
		. = ALIGN(8);
		__bss_end = .;
	}

	/DISCARD/ : {
		*(.eh_frame*)
		*(.comment*)
		*(.note*)
	}
}
