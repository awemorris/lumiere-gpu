/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Internal definitions shared across the GHCI UEFI GOP driver sources.
 */

#ifndef GHCI_GOP_INTERNAL_H
#define GHCI_GOP_INTERNAL_H

#include "uefi.h"
#include "ghci_regs.h"
#include "ghci_cmd.h"

/* Marks an intentionally unused function parameter without compiler extensions. */
#define UNUSED_PARAMETER(param) ((void)(param))

/* Driver Binding version reported to the UEFI firmware. */
#define GHCI_GOP_DRIVER_VERSION		0x00000010U

/* Known PCI vendor and device identifiers for GHCI boards. */
#define GHCI_GOP_PCI_VENDOR_XILINX	0x10eeU
#define GHCI_GOP_PCI_DEVICE_XCKU5P	0x9034U
#define GHCI_GOP_PCI_DEVICE_KC705	0x7024U
#define GHCI_GOP_PCI_VENDOR_PROVISIONAL	0x5441U
#define GHCI_GOP_PCI_DEVICE_PROVISIONAL	0x4748U

/* PCI configuration space offsets and field values (GHCI PCIe binding). */
#define GHCI_GOP_PCI_OFF_VENDOR_ID	0x00U
#define GHCI_GOP_PCI_OFF_DEVICE_ID	0x02U
#define GHCI_GOP_PCI_OFF_STATUS		0x06U
#define GHCI_GOP_PCI_OFF_SUBCLASS	0x0aU
#define GHCI_GOP_PCI_OFF_BASECLASS	0x0bU
#define GHCI_GOP_PCI_OFF_HEADER_TYPE	0x0eU
#define GHCI_GOP_PCI_OFF_CAP_PTR	0x34U
#define GHCI_GOP_PCI_STATUS_CAP_LIST	0x0010U
#define GHCI_GOP_PCI_HEADER_TYPE_MASK	0x7fU
#define GHCI_GOP_PCI_HEADER_TYPE_NORMAL	0x00U
#define GHCI_GOP_PCI_CLASS_DISPLAY	0x03U
#define GHCI_GOP_PCI_SUBCLASS_3D	0x02U
#define GHCI_GOP_PCI_SUBCLASS_OTHER	0x80U
#define GHCI_GOP_PCI_CAP_ID_VNDR	0x09U
#define GHCI_GOP_PCI_CAP_MIN_LEN	0x0cU
#define GHCI_GOP_PCI_CAP_MIN_OFF	0x40U
#define GHCI_GOP_PCI_CAP_MAX_STEPS	48U

/* PCI BAR indices defined by the GHCI PCIe binding. */
#define GHCI_GOP_PCI_BAR_MMIO		0U
#define GHCI_GOP_PCI_BAR_LOCAL		2U

/*
 * ACPI _ADR identifier for Display 0: ACPI device ID scheme (bit 31),
 * firmware-detectable (bit 16), external digital monitor (bits 11:8 = 3).
 */
#define GHCI_GOP_DISPLAY_ADR		0x80010300U

/* Boot display startup polling interval (1 ms) and timeout count (1 s). */
#define GHCI_GOP_POLL_STEP_US		1000U
#define GHCI_GOP_POLL_MAX_STEPS		1000U

/* Maximum number of simultaneous GHCI PCIe controllers tracked by this driver. */
#define GHCI_GOP_MAX_CONTROLLERS	8U

/* Required scanline stride alignment in bytes for BOOT_DISP_STRIDE. */
#define GHCI_GOP_STRIDE_ALIGN		64U

/* Signature guarding casts from EFI_GRAPHICS_OUTPUT_PROTOCOL to child state. */
#define GHCI_GOP_CHILD_SIGNATURE	0x474f5030U

/*
 * Validated boot display parameters discovered from BAR0 MMIO and BAR2
 * attributes before creating the graphics output child handle.
 */
struct ghci_gop_boot_info {
	uint32_t ghci_format;
	uint32_t pixel_format;
	uint32_t width;
	uint32_t height;
	uint32_t stride_bytes;
	uint32_t stride_pixels;
	uint64_t fb_offset;
	uint64_t fb_size;
	uint64_t bar2_base;
	uint64_t bar2_length;
	uint64_t fb_cpu_base;
};

/*
 * Per-output state published on the child handle created for Display 0.
 *
 * Lives from Start() child creation until Stop() destroys the child handle.
 * The shadow buffer holds the current framebuffer image in system memory so
 * Blt reads and VideoToVideo copies never read across PCIe.
 */
struct ghci_gop_child {
	EFI_GRAPHICS_OUTPUT_PROTOCOL gop;
	uint32_t signature;
	EFI_GRAPHICS_OUTPUT_PROTOCOL_MODE mode;
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION mode_info;
	EFI_EDID_PROTOCOL edid_discovered;
	EFI_EDID_PROTOCOL edid_active;
	EFI_DEVICE_PATH_PROTOCOL *device_path;
	EFI_HANDLE child_handle;
	EFI_HANDLE controller_handle;
	EFI_PCI_IO_PROTOCOL *pci_io;
	uint64_t fb_offset;
	uint64_t fb_size;
	uint32_t ghci_format;
	uint32_t width;
	uint32_t height;
	uint32_t stride_bytes;
	uint32_t stride_pixels;
	uint32_t *shadow;
};

/*
 * Per-PCIe-controller state owned by this driver while started.
 *
 * Lives from Start() until Stop() is called with zero children.
 */
struct ghci_gop_controller {
	EFI_HANDLE controller_handle;
	EFI_PCI_IO_PROTOCOL *pci_io;
	uint64_t saved_pci_attrs;
	int pci_attrs_saved;
	struct ghci_gop_boot_info boot_info;
	struct ghci_gop_child *child;
};

/* Boot Services pointer captured at image entry and cleared on unload. */
extern EFI_BOOT_SERVICES *ghci_gop_boot_services;

/* Hardware identification and BOOT_DISP MMIO probing (ghci_gop_hw.c). */
EFI_STATUS ghci_gop_pci_match(EFI_PCI_IO_PROTOCOL *pci_io);
EFI_STATUS ghci_gop_decode_bar_memory(const uint8_t *resources, uint64_t *base_out, uint64_t *length_out);
EFI_STATUS ghci_gop_probe_boot_display(EFI_BOOT_SERVICES *boot, EFI_PCI_IO_PROTOCOL *pci_io, struct ghci_gop_boot_info *info);

/* GOP protocol setup, screen clear, and Blt implementation (ghci_gop_blt.c). */
void ghci_gop_init_protocol(struct ghci_gop_child *child, const struct ghci_gop_boot_info *info);
EFI_STATUS ghci_gop_clear_screen(struct ghci_gop_child *child);
EFI_STATUS EFIAPI ghci_gop_query_mode(EFI_GRAPHICS_OUTPUT_PROTOCOL *self, UINT32 mode_number, UINTN *size_of_info, EFI_GRAPHICS_OUTPUT_MODE_INFORMATION **info);
EFI_STATUS EFIAPI ghci_gop_set_mode(EFI_GRAPHICS_OUTPUT_PROTOCOL *self, UINT32 mode_number);
EFI_STATUS EFIAPI ghci_gop_blt(EFI_GRAPHICS_OUTPUT_PROTOCOL *self, EFI_GRAPHICS_OUTPUT_BLT_PIXEL *blt_buffer, int blt_operation, UINTN source_x, UINTN source_y, UINTN destination_x, UINTN destination_y, UINTN width, UINTN height, UINTN delta);

/* Driver image entry point (ghci_gop_main.c). */
EFI_STATUS EFIAPI efi_main(EFI_HANDLE image_handle, EFI_SYSTEM_TABLE *system_table);

#endif /* GHCI_GOP_INTERNAL_H */
