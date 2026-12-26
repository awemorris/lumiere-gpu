/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The hello program is linked as the loader takes a kernel: at a virtual
 * address in the top of the address space for the physical address
 * 0x80200000, in two loaded segments, the second one with bss.
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

PHDRS
{
	text PT_LOAD FLAGS(5);
	data PT_LOAD FLAGS(6);
}

SECTIONS
{
	. = 0xffffffff80000000;

	.text : AT(0x80200000) {
		KEEP(*(.text.boot))
		*(.text .text.*)
	} :text

	.rodata ALIGN(4096) : AT(ADDR(.rodata) - 0xffffffff80000000 + 0x80200000) {
		*(.rodata .rodata.* .srodata .srodata.*)
	} :text

	.data ALIGN(4096) : AT(ADDR(.data) - 0xffffffff80000000 + 0x80200000) {
		*(.data .data.* .sdata .sdata.*)
	} :data

	.bss ALIGN(16) (NOLOAD) : AT(ADDR(.bss) - 0xffffffff80000000 + 0x80200000) {
		*(.bss.check)
		*(.sbss .sbss.* .bss .bss.* COMMON)
		*(.stack)
	} :data

	/DISCARD/ : {
		*(.eh_frame .note .note.* .comment)
	}
}
