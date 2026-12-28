/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Mock UEFI Boot Services, handle database, and GHCI PCIe device for host
 * unit tests of the UEFI GOP driver.
 */

#ifndef GHCI_GOP_MOCK_UEFI_H
#define GHCI_GOP_MOCK_UEFI_H

#include "ghci_gop.h"

/* Limits of the mock handle and protocol tables. */
#define MOCK_MAX_HANDLES		16U
#define MOCK_MAX_PROTOCOLS_PER_HANDLE	8U
#define MOCK_MAX_OPENS			32U
#define MOCK_BAR0_BYTES			512U
#define MOCK_PCI_CONFIG_BYTES		256U

/* One protocol installed on a mock handle. */
struct mock_protocol_entry {
	int used;
	EFI_GUID guid;
	void *iface;
};

/* One mock handle with its installed protocol list. */
struct mock_handle_record {
	int used;
	struct mock_protocol_entry protocols[MOCK_MAX_PROTOCOLS_PER_HANDLE];
};

/* One active OpenProtocol record tracking BY_DRIVER and BY_CHILD ownership. */
struct mock_open_record {
	int used;
	EFI_HANDLE handle;
	EFI_GUID guid;
	EFI_HANDLE agent;
	EFI_HANDLE controller;
	UINT32 attributes;
};

/* Mock PCI BAR geometry returned by PciIo->GetBarAttributes. */
struct mock_bar_config {
	int present;
	uint8_t resource_type;
	uint64_t addr_min;
	uint64_t addr_translation;
	uint64_t addr_length;
};

/* Optional callback invoked on each BootServices->Stall() call. */
struct mock_uefi_env;
typedef void (*mock_stall_hook_fn)(struct mock_uefi_env *env, UINTN stall_us);

/*
 * Complete host test environment simulating UEFI Boot Services and one
 * GHCI PCIe GPU device.
 */
struct mock_uefi_env {
	EFI_SYSTEM_TABLE system_table;
	EFI_BOOT_SERVICES boot_services;
	EFI_LOADED_IMAGE_PROTOCOL loaded_image;
	EFI_PCI_IO_PROTOCOL pci_io;
	EFI_HANDLE image_handle;
	EFI_HANDLE controller_handle;
	uint8_t parent_device_path[16];

	struct mock_handle_record handles[MOCK_MAX_HANDLES];
	struct mock_open_record opens[MOCK_MAX_OPENS];

	uint8_t pci_config[MOCK_PCI_CONFIG_BYTES];
	struct mock_bar_config bars[6];
	uint64_t pci_attrs_supported;
	uint64_t pci_attrs_current;
	uint64_t pci_attrs_ever_enabled;

	uint32_t bar0_regs[MOCK_BAR0_BYTES / 4U];
	uint8_t *bar2_mem;
	size_t bar2_backing_bytes;
	uint64_t expected_fb_offset;
	uint64_t expected_fb_size;
	int enforce_fb_bounds;
	int inject_bar2_write_error;

	uint64_t bar0_reads;
	uint64_t bar0_writes;
	uint64_t bar0_forbidden_reads;
	uint64_t bar2_reads;
	uint64_t bar2_writes;
	uint64_t bar2_oob_writes;
	uint64_t total_stall_us;
	int outstanding_allocs;
	int total_allocs;
	int fail_alloc_at;

	mock_stall_hook_fn stall_hook;
	void *stall_hook_ctx;
};

/* Lifecycle and helper routines for configuring the mock environment. */
void mock_uefi_init(struct mock_uefi_env *env, uint8_t *bar2_mem, size_t bar2_backing_bytes);
void mock_uefi_configure_default_ghci(struct mock_uefi_env *env);
void mock_uefi_set_pci_id(struct mock_uefi_env *env, uint16_t vendor_id, uint16_t device_id, uint8_t base_class, uint8_t sub_class, uint8_t prog_if);
void mock_uefi_set_bar0_u32(struct mock_uefi_env *env, uint32_t offset, uint32_t value);
void mock_uefi_set_bar0_u64(struct mock_uefi_env *env, uint32_t offset_lo, uint64_t value);
void mock_uefi_add_ghci_pci_cap(struct mock_uefi_env *env, uint8_t cap_offset, uint32_t signature, uint32_t version, uint8_t cap_len);
void *mock_uefi_find_protocol(struct mock_uefi_env *env, EFI_HANDLE handle, const EFI_GUID *guid);
EFI_HANDLE mock_uefi_find_handle_with_protocol(struct mock_uefi_env *env, const EFI_GUID *guid);
int mock_uefi_count_open_records(struct mock_uefi_env *env);
int mock_uefi_guid_equal(const EFI_GUID *left, const EFI_GUID *right);

#endif /* GHCI_GOP_MOCK_UEFI_H */
