/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * PCI configuration matching, BAR attribute decoding, and GHCI BOOT_DISP
 * MMIO probing for the UEFI GOP driver.
 *
 * Only PCI configuration space and read-only BAR0 MMIO registers in the
 * identification, MEM, and BOOT_DISP windows are read; command rings,
 * interrupts, and control registers are never accessed.
 */

#include "ghci_gop.h"

static uint16_t read_le16(const uint8_t *bytes);
static uint64_t read_le64(const uint8_t *bytes);
static int is_known_pci_id(uint16_t vendor_id, uint16_t device_id);
static EFI_STATUS match_ghci_pci_capability(EFI_PCI_IO_PROTOCOL *pci_io);
static EFI_STATUS read_bar0_u32(EFI_PCI_IO_PROTOCOL *pci_io, uint32_t offset, uint32_t *value_out);
static EFI_STATUS read_bar0_u64(EFI_PCI_IO_PROTOCOL *pci_io, uint32_t offset_lo, uint64_t *value_out);
static EFI_STATUS query_bar_memory(EFI_BOOT_SERVICES *boot, EFI_PCI_IO_PROTOCOL *pci_io, uint8_t bar_index, uint64_t *base_out, uint64_t *length_out);
static EFI_STATUS wait_boot_disp_ready(EFI_BOOT_SERVICES *boot, EFI_PCI_IO_PROTOCOL *pci_io, uint32_t *status_out);
static EFI_STATUS validate_boot_geometry(uint32_t ghci_format, uint32_t width, uint32_t height, uint32_t stride, uint64_t fb_offset, uint64_t vram_base, uint64_t vram_size, uint64_t fw_vram_base, uint64_t fw_vram_size, uint64_t window_size, uint64_t bar2_base, uint64_t bar2_length, struct ghci_gop_boot_info *info);

/*
 * Determines whether a PCIe function matches a GHCI display controller using
 * PCI configuration space alone.
 *
 * MMIO registers are not read here so unrelated devices are never disturbed
 * during UEFI driver binding discovery.
 */
EFI_STATUS
ghci_gop_pci_match(
	EFI_PCI_IO_PROTOCOL *pci_io)
{
	EFI_STATUS status;
	uint16_t vendor_id;
	uint16_t device_id;
	uint16_t pci_status;
	uint8_t base_class;
	uint8_t sub_class;
	uint8_t header_type;
	int known_id;

	/* Rejects a missing PCI I/O protocol handle. */
	if (pci_io == NULL)
		return EFI_INVALID_PARAMETER;

	/* Reads the PCI header type to exclude bridges and non-endpoint functions. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint8,
				  GHCI_GOP_PCI_OFF_HEADER_TYPE,
				  1U,
				  &header_type);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Accepts only standard Type 0 PCI endpoints. */
	if ((header_type & GHCI_GOP_PCI_HEADER_TYPE_MASK) != GHCI_GOP_PCI_HEADER_TYPE_NORMAL)
		return EFI_UNSUPPORTED;

	/* Reads the PCI base class code. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint8,
				  GHCI_GOP_PCI_OFF_BASECLASS,
				  1U,
				  &base_class);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Reads the PCI subclass code. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint8,
				  GHCI_GOP_PCI_OFF_SUBCLASS,
				  1U,
				  &sub_class);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Requires Display Controller base class with 3D or Other Display subclass. */
	if (base_class != GHCI_GOP_PCI_CLASS_DISPLAY)
		return EFI_UNSUPPORTED;
	if (sub_class != GHCI_GOP_PCI_SUBCLASS_OTHER &&
	    sub_class != GHCI_GOP_PCI_SUBCLASS_3D)
		return EFI_UNSUPPORTED;

	/* Reads the PCI vendor identifier. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint16,
				  GHCI_GOP_PCI_OFF_VENDOR_ID,
				  1U,
				  &vendor_id);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Reads the PCI device identifier. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint16,
				  GHCI_GOP_PCI_OFF_DEVICE_ID,
				  1U,
				  &device_id);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Accepts known Lumiere GPU board identifiers immediately. */
	known_id = is_known_pci_id(vendor_id, device_id);
	if (known_id != 0)
		return EFI_SUCCESS;

	/* Reads the PCI status register to check whether a capability list exists. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint16,
				  GHCI_GOP_PCI_OFF_STATUS,
				  1U,
				  &pci_status);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Rejects unknown devices that have no PCI capability list. */
	if ((pci_status & GHCI_GOP_PCI_STATUS_CAP_LIST) == 0U)
		return EFI_UNSUPPORTED;

	/* Searches the PCI capability list for GHCI Vendor-Specific Capability 0x09. */
	status = match_ghci_pci_capability(pci_io);
	if (EFI_ERROR(status))
		return status;

	/* Succeeded: PCI configuration space identifies a GHCI display controller. */
	return EFI_SUCCESS;
}

/*
 * Decodes an ACPI QWord Address Space Descriptor returned by GetBarAttributes
 * into a host memory base address and byte length.
 */
EFI_STATUS
ghci_gop_decode_bar_memory(
	const uint8_t *resources,
	uint64_t *base_out,
	uint64_t *length_out)
{
	uint16_t desc_length;
	uint8_t resource_type;
	uint8_t end_tag;
	uint64_t addr_min;
	uint64_t addr_translation;
	uint64_t addr_length;

	/* Rejects missing buffer or output pointers. */
	if (resources == NULL || base_out == NULL || length_out == NULL)
		return EFI_INVALID_PARAMETER;

	/* Verifies the ACPI QWord Address Space Descriptor header tag. */
	if (resources[0] != EFI_ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR)
		return EFI_UNSUPPORTED;

	/* Verifies that the descriptor payload covers all QWord range fields. */
	desc_length = read_le16(resources + 1U);
	if (desc_length < EFI_ACPI_QWORD_DESCRIPTOR_MIN_LEN)
		return EFI_UNSUPPORTED;

	/* Verifies that the descriptor is followed by an ACPI End Tag. */
	end_tag = resources[3U + desc_length];
	if (end_tag != EFI_ACPI_END_TAG_DESCRIPTOR)
		return EFI_UNSUPPORTED;

	/* Accepts only memory BARs, rejecting I/O port and bus descriptors. */
	resource_type = resources[3];
	if (resource_type != EFI_ACPI_ADDRESS_SPACE_TYPE_MEM)
		return EFI_UNSUPPORTED;

	/* Extracts the BAR base address, bridge translation offset, and byte length. */
	addr_min = read_le64(resources + 14U);
	addr_translation = read_le64(resources + 30U);
	addr_length = read_le64(resources + 38U);

	/* Rejects an unpopulated or zero-sized BAR. */
	if (addr_length == 0ULL)
		return EFI_UNSUPPORTED;

	/* Translates the PCI address into the host physical address space. */
	*base_out = addr_min + addr_translation;
	*length_out = addr_length;

	/* Succeeded: the caller receives the BAR's host base address and length. */
	return EFI_SUCCESS;
}

/*
 * Probes BAR0 and BAR2 of a GHCI PCIe device and validates the active boot
 * display framebuffer configuration in the BOOT_DISP window.
 */
EFI_STATUS
ghci_gop_probe_boot_display(
	EFI_BOOT_SERVICES *boot,
	EFI_PCI_IO_PROTOCOL *pci_io,
	struct ghci_gop_boot_info *info)
{
	EFI_STATUS status;
	uint64_t bar0_base;
	uint64_t bar0_length;
	uint64_t bar2_base;
	uint64_t bar2_length;
	uint32_t magic;
	uint32_t version;
	uint32_t boot_caps;
	uint32_t disp_status;
	uint32_t window_ctrl;
	uint32_t format_reg;
	uint32_t width;
	uint32_t height;
	uint32_t stride;
	uint64_t fb_offset;
	uint64_t vram_base;
	uint64_t vram_size;
	uint64_t fw_vram_base;
	uint64_t fw_vram_size;
	uint64_t window_size;

	/* Rejects missing protocol or output pointers. */
	if (boot == NULL || pci_io == NULL || info == NULL)
		return EFI_INVALID_PARAMETER;

	/* Confirms that BAR0 is a memory region large enough for GHCI control MMIO. */
	status = query_bar_memory(boot,
				  pci_io,
				  GHCI_GOP_PCI_BAR_MMIO,
				  &bar0_base,
				  &bar0_length);
	if (EFI_ERROR(status))
		return status;
	if (bar0_length < (uint64_t)GHCI_CANONICAL_MMIO_BYTES)
		return EFI_UNSUPPORTED;

	/* Confirms that BAR2 is a populated memory region for the local window. */
	status = query_bar_memory(boot,
				  pci_io,
				  GHCI_GOP_PCI_BAR_LOCAL,
				  &bar2_base,
				  &bar2_length);
	if (EFI_ERROR(status))
		return status;

	/* Verifies the GHCI magic word at BAR0 offset 0x000. */
	status = read_bar0_u32(pci_io, GHCI_REG_MAGIC, &magic);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;
	if (magic != GHCI_MAGIC_VALUE)
		return EFI_UNSUPPORTED;

	/* Verifies that the GHCI major version is 1, accepting any minor version. */
	status = read_bar0_u32(pci_io, GHCI_REG_VERSION, &version);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;
	if ((version >> 16) != GHCI_VERSION_MAJOR)
		return EFI_UNSUPPORTED;

	/* Verifies that both the MEM window and the BOOT_DISP window are present. */
	status = read_bar0_u32(pci_io, GHCI_REG_BOOT_CAPS, &boot_caps);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;
	if ((boot_caps & GHCI_BOOT_CAP_BOOT_DISP) == 0U)
		return EFI_UNSUPPORTED;
	if ((boot_caps & GHCI_BOOT_CAP_MEM) == 0U)
		return EFI_UNSUPPORTED;

	/* Waits up to 1 second for hardware boot display initialization to finish. */
	status = wait_boot_disp_ready(boot, pci_io, &disp_status);
	if (EFI_ERROR(status))
		return status;

	/* Declines attach when boot display finished without an active scanout. */
	if ((disp_status & GHCI_BOOT_DISP_STATUS_ACTIVE) == 0U)
		return EFI_DEVICE_ERROR;

	/* Verifies that the BAR2 local memory window is open. */
	status = read_bar0_u32(pci_io, GHCI_REG_MEM_WINDOW_CTRL, &window_ctrl);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;
	if ((window_ctrl & GHCI_MEM_WINDOW_ENABLE) == 0U)
		return EFI_DEVICE_ERROR;

	/* Reads VRAM and firmware-reserved VRAM bounds from the MEM window. */
	status = read_bar0_u64(pci_io, GHCI_REG_MEM_VRAM_BASE_LO, &vram_base);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u64(pci_io, GHCI_REG_MEM_VRAM_SIZE_LO, &vram_size);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u64(pci_io, GHCI_REG_MEM_FW_VRAM_BASE_LO, &fw_vram_base);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u64(pci_io, GHCI_REG_MEM_FW_VRAM_SIZE_LO, &fw_vram_size);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u64(pci_io, GHCI_REG_MEM_WINDOW_SIZE_LO, &window_size);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	/* Reads the active boot display format, dimensions, stride, and offset. */
	status = read_bar0_u32(pci_io, GHCI_REG_BOOT_DISP_FORMAT, &format_reg);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u32(pci_io, GHCI_REG_BOOT_DISP_WIDTH, &width);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u32(pci_io, GHCI_REG_BOOT_DISP_HEIGHT, &height);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u32(pci_io, GHCI_REG_BOOT_DISP_STRIDE, &stride);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	status = read_bar0_u64(pci_io, GHCI_REG_BOOT_DISP_FB_OFFSET_LO, &fb_offset);
	if (EFI_ERROR(status))
		return EFI_DEVICE_ERROR;

	/* Validates format, alignment, overflow safety, and aperture containment. */
	status = validate_boot_geometry(format_reg & 0xffU,
					width,
					height,
					stride,
					fb_offset,
					vram_base,
					vram_size,
					fw_vram_base,
					fw_vram_size,
					window_size,
					bar2_base,
					bar2_length,
					info);
	if (EFI_ERROR(status))
		return status;

	/* Succeeded: info holds a validated boot display framebuffer description. */
	return EFI_SUCCESS;
}

/* Decodes a little-endian 16-bit unsigned integer from an unaligned byte pointer. */
static uint16_t
read_le16(
	const uint8_t *bytes)
{
	uint16_t result;

	/* Assembles the two bytes in little-endian order. */
	result = (uint16_t)bytes[0];
	result |= (uint16_t)((uint16_t)bytes[1] << 8);

	/* Succeeded: returns the decoded 16-bit value. */
	return result;
}

/* Decodes a little-endian 64-bit unsigned integer from an unaligned byte pointer. */
static uint64_t
read_le64(
	const uint8_t *bytes)
{
	uint64_t result;
	unsigned int index;

	/* Accumulates all eight bytes in little-endian order. */
	result = 0ULL;
	for (index = 0U; index < 8U; index++)
		result |= ((uint64_t)bytes[index]) << (index * 8U);

	/* Succeeded: returns the decoded 64-bit value. */
	return result;
}

/* Reports whether a vendor and device pair is a known GHCI PCIe board. */
static int
is_known_pci_id(
	uint16_t vendor_id,
	uint16_t device_id)
{
	/* Matches the XCKU5P discrete GPU board. */
	if (vendor_id == GHCI_GOP_PCI_VENDOR_XILINX &&
	    device_id == GHCI_GOP_PCI_DEVICE_XCKU5P)
		return 1;

	/* Matches the KC705 reference board. */
	if (vendor_id == GHCI_GOP_PCI_VENDOR_XILINX &&
	    device_id == GHCI_GOP_PCI_DEVICE_KC705)
		return 1;

	/* Matches the provisional GHCI PCI identifiers. */
	if (vendor_id == GHCI_GOP_PCI_VENDOR_PROVISIONAL &&
	    device_id == GHCI_GOP_PCI_DEVICE_PROVISIONAL)
		return 1;

	/* Reports that the vendor and device pair is not in the static board list. */
	return 0;
}

/* Walks the PCI capability chain looking for GHCI Vendor-Specific Capability 0x09. */
static EFI_STATUS
match_ghci_pci_capability(
	EFI_PCI_IO_PROTOCOL *pci_io)
{
	EFI_STATUS status;
	uint8_t cap_ptr;
	uint8_t cap_id;
	uint8_t next_ptr;
	uint8_t cap_len;
	uint32_t signature;
	uint32_t ghci_version;
	unsigned int step;

	/* Reads the head of the PCI capability list. */
	status = pci_io->Pci.Read(pci_io,
				  EfiPciIoWidthUint8,
				  GHCI_GOP_PCI_OFF_CAP_PTR,
				  1U,
				  &cap_ptr);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Walks at most 48 dword-aligned entries to guard against malformed loops. */
	cap_ptr = (uint8_t)(cap_ptr & 0xfcU);
	for (step = 0U; step < GHCI_GOP_PCI_CAP_MAX_STEPS; step++) {
		/* Stops at the end of the capability chain or an invalid pointer. */
		if (cap_ptr < GHCI_GOP_PCI_CAP_MIN_OFF)
			return EFI_UNSUPPORTED;

		/* Reads the capability identifier, next link, and vendor length bytes. */
		status = pci_io->Pci.Read(pci_io,
					  EfiPciIoWidthUint8,
					  (UINT32)cap_ptr,
					  1U,
					  &cap_id);
		if (EFI_ERROR(status))
			return EFI_UNSUPPORTED;

		status = pci_io->Pci.Read(pci_io,
					  EfiPciIoWidthUint8,
					  (UINT32)cap_ptr + 1U,
					  1U,
					  &next_ptr);
		if (EFI_ERROR(status))
			return EFI_UNSUPPORTED;

		/* Inspects vendor-specific capabilities that fit within 256-byte config space. */
		if (cap_id == GHCI_GOP_PCI_CAP_ID_VNDR &&
		    (unsigned int)cap_ptr <= (256U - GHCI_GOP_PCI_CAP_MIN_LEN)) {
			status = pci_io->Pci.Read(pci_io,
						  EfiPciIoWidthUint8,
						  (UINT32)cap_ptr + 2U,
						  1U,
						  &cap_len);
			if (EFI_ERROR(status))
				return EFI_UNSUPPORTED;

			/* Checks the GHCI signature and major version when the length suffices. */
			if (cap_len >= GHCI_GOP_PCI_CAP_MIN_LEN) {
				status = pci_io->Pci.Read(pci_io,
							  EfiPciIoWidthUint32,
							  (UINT32)cap_ptr + 4U,
							  1U,
							  &signature);
				if (EFI_ERROR(status))
					return EFI_UNSUPPORTED;

				status = pci_io->Pci.Read(pci_io,
							  EfiPciIoWidthUint32,
							  (UINT32)cap_ptr + 8U,
							  1U,
							  &ghci_version);
				if (EFI_ERROR(status))
					return EFI_UNSUPPORTED;

				if (signature == GHCI_MAGIC_VALUE &&
				    (ghci_version >> 16) == GHCI_VERSION_MAJOR)
					return EFI_SUCCESS;
			}
		}

		/* Advances to the next capability pointer. */
		cap_ptr = (uint8_t)(next_ptr & 0xfcU);
	}

	/* No matching GHCI capability was found in the chain. */
	return EFI_UNSUPPORTED;
}

/* Reads one 32-bit little-endian register from BAR0 MMIO. */
static EFI_STATUS
read_bar0_u32(
	EFI_PCI_IO_PROTOCOL *pci_io,
	uint32_t offset,
	uint32_t *value_out)
{
	EFI_STATUS status;

	/* Reads the register via the PCI I/O memory accessor. */
	status = pci_io->Mem.Read(pci_io,
				  EfiPciIoWidthUint32,
				  GHCI_GOP_PCI_BAR_MMIO,
				  (UINT64)offset,
				  1U,
				  value_out);
	if (EFI_ERROR(status))
		return status;

	/* Succeeded: value_out holds the register word. */
	return EFI_SUCCESS;
}

/* Reads a 64-bit register pair (low dword followed by high dword) from BAR0 MMIO. */
static EFI_STATUS
read_bar0_u64(
	EFI_PCI_IO_PROTOCOL *pci_io,
	uint32_t offset_lo,
	uint64_t *value_out)
{
	EFI_STATUS status;
	uint32_t low_word;
	uint32_t high_word;

	/* Reads the lower 32 bits of the register pair. */
	status = read_bar0_u32(pci_io, offset_lo, &low_word);
	if (EFI_ERROR(status))
		return status;

	/* Reads the upper 32 bits of the register pair. */
	status = read_bar0_u32(pci_io, offset_lo + 4U, &high_word);
	if (EFI_ERROR(status))
		return status;

	/* Combines both halves into one 64-bit value. */
	*value_out = ((uint64_t)high_word << 32) | (uint64_t)low_word;

	/* Succeeded: value_out holds the combined 64-bit register value. */
	return EFI_SUCCESS;
}

/* Queries one PCI BAR's attributes, decodes its memory range, and frees the descriptor. */
static EFI_STATUS
query_bar_memory(
	EFI_BOOT_SERVICES *boot,
	EFI_PCI_IO_PROTOCOL *pci_io,
	uint8_t bar_index,
	uint64_t *base_out,
	uint64_t *length_out)
{
	EFI_STATUS status;
	EFI_STATUS decode_status;
	void *resources;

	/* Requests the firmware-allocated ACPI descriptor for the BAR. */
	resources = NULL;
	status = pci_io->GetBarAttributes(pci_io, bar_index, NULL, &resources);
	if (EFI_ERROR(status))
		return EFI_UNSUPPORTED;

	/* Rejects a null resource pointer even if the firmware reported success. */
	if (resources == NULL)
		return EFI_UNSUPPORTED;

	/* Decodes the QWord memory range and releases the firmware-allocated pool buffer. */
	decode_status = ghci_gop_decode_bar_memory((const uint8_t *)resources,
						   base_out,
						   length_out);
	(void)boot->FreePool(resources);
	if (EFI_ERROR(decode_status))
		return decode_status;

	/* Succeeded: the BAR is a valid memory range. */
	return EFI_SUCCESS;
}

/* Polls BOOT_DISP_STATUS until DONE is set or the 1-second startup budget expires. */
static EFI_STATUS
wait_boot_disp_ready(
	EFI_BOOT_SERVICES *boot,
	EFI_PCI_IO_PROTOCOL *pci_io,
	uint32_t *status_out)
{
	EFI_STATUS status;
	uint32_t disp_status;
	unsigned int step;

	/* Samples BOOT_DISP_STATUS immediately, then once per millisecond up to 1 second. */
	for (step = 0U; step <= GHCI_GOP_POLL_MAX_STEPS; step++) {
		status = read_bar0_u32(pci_io, GHCI_REG_BOOT_DISP_STATUS, &disp_status);
		if (EFI_ERROR(status))
			return EFI_DEVICE_ERROR;

		/* Stops polling as soon as hardware marks boot display bring-up done. */
		if ((disp_status & GHCI_BOOT_DISP_STATUS_DONE) != 0U) {
			*status_out = disp_status;
			return EFI_SUCCESS;
		}

		/* Reports timeout once the full 1-second startup budget has elapsed. */
		if (step == GHCI_GOP_POLL_MAX_STEPS)
			return EFI_DEVICE_ERROR;

		/* Waits one millisecond before sampling BOOT_DISP_STATUS again. */
		(void)boot->Stall(GHCI_GOP_POLL_STEP_US);
	}

	/* Reports timeout if the loop exits without observing DONE. */
	return EFI_DEVICE_ERROR;
}

/* Validates BOOT_DISP geometry, pixel format, and memory bounds against BAR2 and MEM. */
static EFI_STATUS
validate_boot_geometry(
	uint32_t ghci_format,
	uint32_t width,
	uint32_t height,
	uint32_t stride,
	uint64_t fb_offset,
	uint64_t vram_base,
	uint64_t vram_size,
	uint64_t fw_vram_base,
	uint64_t fw_vram_size,
	uint64_t window_size,
	uint64_t bar2_base,
	uint64_t bar2_length,
	struct ghci_gop_boot_info *info)
{
	uint32_t pixel_format;
	uint64_t min_row_bytes;
	uint64_t fb_size;
	uint64_t fb_end_offset;
	uint64_t vram_end;
	uint64_t fw_vram_end;
	uint64_t fb_gpu_base;
	uint64_t fb_gpu_end;
	uint64_t fb_cpu_base;

	/* Accepts only the two 32-bit scanout formats permitted by GHCI BOOT_DISP. */
	if (ghci_format == GHCI_FMT_B8G8R8A8_UNORM) {
		pixel_format = PixelBlueGreenRedReserved8BitPerColor;
	} else if (ghci_format == GHCI_FMT_R8G8B8A8_UNORM) {
		pixel_format = PixelRedGreenBlueReserved8BitPerColor;
	} else {
		return EFI_UNSUPPORTED;
	}

	/* Rejects zero dimensions. */
	if (width == 0U || height == 0U)
		return EFI_UNSUPPORTED;

	/* Requires a 64-byte aligned scanline stride that covers every active pixel. */
	min_row_bytes = (uint64_t)width * 4ULL;
	if ((stride & (GHCI_GOP_STRIDE_ALIGN - 1U)) != 0U)
		return EFI_UNSUPPORTED;
	if ((uint64_t)stride < min_row_bytes)
		return EFI_UNSUPPORTED;

	/* Computes the byte extent of the boot framebuffer and checks host size limits. */
	fb_size = (uint64_t)stride * (uint64_t)height;
	if (fb_size == 0ULL || fb_size > (uint64_t)((UINTN)-1))
		return EFI_UNSUPPORTED;

	/* Checks that the framebuffer fits inside BAR2 without 64-bit wraparound. */
	if (fb_offset > (UINT64_MAX - fb_size))
		return EFI_UNSUPPORTED;
	fb_end_offset = fb_offset + fb_size;
	if (fb_end_offset > bar2_length)
		return EFI_UNSUPPORTED;

	/* Checks that the framebuffer fits inside the reported BAR2 local window size. */
	if (window_size == 0ULL || fb_end_offset > window_size)
		return EFI_UNSUPPORTED;

	/* Checks that local VRAM and firmware-reserved VRAM ranges are valid. */
	if (vram_size == 0ULL || fw_vram_size == 0ULL)
		return EFI_UNSUPPORTED;
	if (vram_base > (UINT64_MAX - vram_size))
		return EFI_UNSUPPORTED;
	if (fw_vram_base > (UINT64_MAX - fw_vram_size))
		return EFI_UNSUPPORTED;
	vram_end = vram_base + vram_size;
	fw_vram_end = fw_vram_base + fw_vram_size;
	if (fw_vram_base < vram_base || fw_vram_end > vram_end)
		return EFI_UNSUPPORTED;

	/* Checks that the boot framebuffer lies inside [MEM_FW_VRAM_BASE, end). */
	if (vram_base > (UINT64_MAX - fb_offset))
		return EFI_UNSUPPORTED;
	fb_gpu_base = vram_base + fb_offset;
	if (fb_gpu_base > (UINT64_MAX - fb_size))
		return EFI_UNSUPPORTED;
	fb_gpu_end = fb_gpu_base + fb_size;
	if (fb_gpu_base < fw_vram_base || fb_gpu_end > fw_vram_end)
		return EFI_UNSUPPORTED;

	/* Checks that the CPU physical framebuffer address range does not wrap. */
	if (bar2_base > (UINT64_MAX - fb_offset))
		return EFI_UNSUPPORTED;
	fb_cpu_base = bar2_base + fb_offset;
	if (fb_cpu_base > (UINT64_MAX - fb_size))
		return EFI_UNSUPPORTED;

	/* Populates the validated boot display geometry structure. */
	info->ghci_format = ghci_format;
	info->pixel_format = pixel_format;
	info->width = width;
	info->height = height;
	info->stride_bytes = stride;
	info->stride_pixels = stride / 4U;
	info->fb_offset = fb_offset;
	info->fb_size = fb_size;
	info->bar2_base = bar2_base;
	info->bar2_length = bar2_length;
	info->fb_cpu_base = fb_cpu_base;

	/* Succeeded: all boot display geometry and aperture invariants passed. */
	return EFI_SUCCESS;
}
