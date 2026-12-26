/*
 * Moonphaser SoC v1 BootROM Linker Script
 *   BootROM : 0x0001_0000 - 0x0001_7FFF (32 KiB, RESET_PC = 0x0001_0000)
 *   OCM     : 0x0002_0000 - 0x0002_7FFF (32 KiB, stack + scratchpad + reset-cleared mailbox)
 */

OUTPUT_ARCH(riscv)
ENTRY(_start)

MEMORY
{
	ROM (rx)  : ORIGIN = 0x00010000, LENGTH = 32K
	OCM (rwx) : ORIGIN = 0x00020000, LENGTH = 32K
}

SECTIONS
{
	.text : ALIGN(8) {
		*(.text.init)
		*(.text .text.*)
		. = ALIGN(8);
	} > ROM

	.rodata : ALIGN(8) {
		*(.rodata .rodata.* .srodata .srodata.*)
		. = ALIGN(8);
	} > ROM

	.data : ALIGN(8) {
		_data_start = .;
		*(.data .data.* .sdata .sdata.*)
		. = ALIGN(8);
		_data_end = .;
	} > OCM AT > ROM

	_data_lma = LOADADDR(.data);

	.bss (NOLOAD) : ALIGN(8) {
		_bss_start = .;
		*(.bss .bss.* .sbss .sbss.* COMMON)
		. = ALIGN(8);
		_bss_end = .;
	} > OCM

	_stack_top = ORIGIN(OCM) + LENGTH(OCM) - 0x100;

	/DISCARD/ : {
		*(.note.*)
		*(.comment)
		*(.eh_frame*)
	}
}
