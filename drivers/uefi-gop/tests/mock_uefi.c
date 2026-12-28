/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Host mock implementation of UEFI Boot Services and EFI_PCI_IO_PROTOCOL for
 * testing the GHCI UEFI GOP driver without firmware or hardware.
 */

#include <stdlib.h>
#include <string.h>

#include "mock_uefi.h"

/*
 * Active mock environment pointer bound by mock_uefi_init() so UEFI Boot
 * Services callbacks (which take no context pointer) locate their state.
 */
static struct mock_uefi_env *active_mock_env;

/* Forward declarations for mock UEFI protocol callbacks and helpers. */
static EFI_STATUS EFIAPI mock_allocate_pool(int pool_type, UINTN size, void **buffer);
static EFI_STATUS EFIAPI mock_free_pool(void *buffer);
static EFI_STATUS EFIAPI mock_install_protocol(EFI_HANDLE *handle, const EFI_GUID *protocol, UINT32 iface_type, void *iface);
static EFI_STATUS EFIAPI mock_uninstall_protocol(EFI_HANDLE handle, const EFI_GUID *protocol, void *iface);
static EFI_STATUS EFIAPI mock_handle_protocol(EFI_HANDLE handle, const EFI_GUID *protocol, void **iface);
static EFI_STATUS EFIAPI mock_stall(UINTN microseconds);
static EFI_STATUS EFIAPI mock_open_protocol(EFI_HANDLE handle, const EFI_GUID *protocol, void **iface, EFI_HANDLE agent, EFI_HANDLE controller, UINT32 attributes);
static EFI_STATUS EFIAPI mock_close_protocol(EFI_HANDLE handle, const EFI_GUID *protocol, EFI_HANDLE agent, EFI_HANDLE controller);
static EFI_STATUS EFIAPI mock_pci_mem_read(EFI_PCI_IO_PROTOCOL *self, int width, UINT8 bar_index, UINT64 offset, UINTN count, void *buffer);
static EFI_STATUS EFIAPI mock_pci_mem_write(EFI_PCI_IO_PROTOCOL *self, int width, UINT8 bar_index, UINT64 offset, UINTN count, void *buffer);
static EFI_STATUS EFIAPI mock_pci_cfg_read(EFI_PCI_IO_PROTOCOL *self, int width, UINT32 offset, UINTN count, void *buffer);
static EFI_STATUS EFIAPI mock_pci_cfg_write(EFI_PCI_IO_PROTOCOL *self, int width, UINT32 offset, UINTN count, void *buffer);
static EFI_STATUS EFIAPI mock_pci_get_location(EFI_PCI_IO_PROTOCOL *self, UINTN *segment, UINTN *bus, UINTN *device, UINTN *function);
static EFI_STATUS EFIAPI mock_pci_attributes(EFI_PCI_IO_PROTOCOL *self, int operation, UINT64 attributes, UINT64 *result);
static EFI_STATUS EFIAPI mock_pci_get_bar_attributes(EFI_PCI_IO_PROTOCOL *self, UINT8 bar_index, UINT64 *supports, void **resources);
static struct mock_handle_record *lookup_handle_record(struct mock_uefi_env *env, EFI_HANDLE handle);
static struct mock_protocol_entry *lookup_protocol_entry(struct mock_handle_record *record, const EFI_GUID *guid);
static int is_allowed_bar0_offset(uint32_t offset);
static void write_le16(uint8_t *bytes, uint16_t value);
static void write_le32(uint8_t *bytes, uint32_t value);
static void write_le64(uint8_t *bytes, uint64_t value);

/*
 * Initializes a clean mock UEFI environment with one image handle, one PCIe
 * controller handle, and an optional caller-owned BAR2 memory backing buffer.
 */
void
mock_uefi_init(
	struct mock_uefi_env *env,
	uint8_t *bar2_mem,
	size_t bar2_backing_bytes)
{
	EFI_STATUS status;

	/* Clears the entire environment and binds it as the active mock context. */
	memset(env, 0, sizeof(*env));
	active_mock_env = env;

	/* Populates the Boot Services function table. */
	env->boot_services.AllocatePool = mock_allocate_pool;
	env->boot_services.FreePool = mock_free_pool;
	env->boot_services.InstallProtocolInterface = mock_install_protocol;
	env->boot_services.UninstallProtocolInterface = mock_uninstall_protocol;
	env->boot_services.HandleProtocol = mock_handle_protocol;
	env->boot_services.Stall = mock_stall;
	env->boot_services.OpenProtocol = mock_open_protocol;
	env->boot_services.CloseProtocol = mock_close_protocol;

	/* Links the System Table to the mock Boot Services table. */
	env->system_table.BootServices = &env->boot_services;

	/* Populates the PCI I/O Protocol vtable for the simulated GPU endpoint. */
	env->pci_io.Mem.Read = mock_pci_mem_read;
	env->pci_io.Mem.Write = mock_pci_mem_write;
	env->pci_io.Pci.Read = mock_pci_cfg_read;
	env->pci_io.Pci.Write = mock_pci_cfg_write;
	env->pci_io.GetLocation = mock_pci_get_location;
	env->pci_io.Attributes = mock_pci_attributes;
	env->pci_io.GetBarAttributes = mock_pci_get_bar_attributes;

	/* Connects the BAR2 backing buffer and clears it to simulate zeroed VRAM. */
	env->bar2_mem = bar2_mem;
	env->bar2_backing_bytes = bar2_backing_bytes;
	if (bar2_mem != NULL && bar2_backing_bytes > 0U)
		memset(bar2_mem, 0, bar2_backing_bytes);

	/* Builds a minimal PCI parent device path: PCI(0,0) followed by End node. */
	env->parent_device_path[0] = 0x01U;
	env->parent_device_path[1] = 0x01U;
	env->parent_device_path[2] = 0x06U;
	env->parent_device_path[3] = 0x00U;
	env->parent_device_path[4] = 0x00U;
	env->parent_device_path[5] = 0x00U;
	env->parent_device_path[6] = EFI_DP_TYPE_END;
	env->parent_device_path[7] = EFI_DP_SUBTYPE_END_ENTIRE;
	env->parent_device_path[8] = 0x04U;
	env->parent_device_path[9] = 0x00U;

	/* Creates the driver image handle with Loaded Image Protocol. */
	env->loaded_image.SystemTable = &env->system_table;
	env->image_handle = NULL;
	status = mock_install_protocol(&env->image_handle,
				       &ghci_efi_loaded_image_protocol_guid,
				       EFI_NATIVE_INTERFACE,
				       &env->loaded_image);
	UNUSED_PARAMETER(status);

	/* Creates the simulated PCI controller handle with PCI I/O and Device Path. */
	env->controller_handle = NULL;
	status = mock_install_protocol(&env->controller_handle,
				       &ghci_efi_pci_io_protocol_guid,
				       EFI_NATIVE_INTERFACE,
				       &env->pci_io);
	UNUSED_PARAMETER(status);

	status = mock_install_protocol(&env->controller_handle,
				       &ghci_efi_device_path_protocol_guid,
				       EFI_NATIVE_INTERFACE,
				       env->parent_device_path);
	UNUSED_PARAMETER(status);
}

/*
 * Configures the mock PCIe controller to match a healthy XCKU5P GHCI GPU with
 * an active 640x480 B8G8R8A8_UNORM boot display in BAR2.
 */
void
mock_uefi_configure_default_ghci(
	struct mock_uefi_env *env)
{
	/* Sets XCKU5P vendor/device IDs and Display Other (03/80/00) class code. */
	mock_uefi_set_pci_id(env,
			     GHCI_GOP_PCI_VENDOR_XILINX,
			     GHCI_GOP_PCI_DEVICE_XCKU5P,
			     GHCI_GOP_PCI_CLASS_DISPLAY,
			     GHCI_GOP_PCI_SUBCLASS_OTHER,
			     0x00U);

	/* Advertises standard PCI memory, I/O, and bus-master attribute support. */
	env->pci_attrs_supported = EFI_PCI_IO_ATTRIBUTE_MEMORY |
				   EFI_PCI_IO_ATTRIBUTE_IO |
				   EFI_PCI_IO_ATTRIBUTE_BUS_MASTER;
	env->pci_attrs_current = 0ULL;
	env->pci_attrs_ever_enabled = 0ULL;

	/* Configures 128 KiB BAR0 MMIO and 64 MiB BAR2 local memory window. */
	env->bars[0].present = 1;
	env->bars[0].resource_type = EFI_ACPI_ADDRESS_SPACE_TYPE_MEM;
	env->bars[0].addr_min = 0xfe000000ULL;
	env->bars[0].addr_translation = 0ULL;
	env->bars[0].addr_length = 131072ULL;

	env->bars[2].present = 1;
	env->bars[2].resource_type = EFI_ACPI_ADDRESS_SPACE_TYPE_MEM;
	env->bars[2].addr_min = 0xe0000000ULL;
	env->bars[2].addr_translation = 0ULL;
	env->bars[2].addr_length = 67108864ULL;

	/* Populates GHCI 1.1 identification and BOOT_CAPS (CP, MEM, BOOT_DISP). */
	mock_uefi_set_bar0_u32(env, GHCI_REG_MAGIC, GHCI_MAGIC_VALUE);
	mock_uefi_set_bar0_u32(env, GHCI_REG_VERSION, GHCI_VERSION_VALUE);
	mock_uefi_set_bar0_u32(env,
			       GHCI_REG_BOOT_CAPS,
			       GHCI_BOOT_CAP_CP |
			       GHCI_BOOT_CAP_MEM |
			       GHCI_BOOT_CAP_BOOT_DISP);

	/* Populates MEM window: 1 GiB VRAM at 0x80000000, 2 MiB FW_VRAM at start, 64 MiB window. */
	mock_uefi_set_bar0_u64(env, GHCI_REG_MEM_VRAM_BASE_LO, 0x0000000080000000ULL);
	mock_uefi_set_bar0_u64(env, GHCI_REG_MEM_VRAM_SIZE_LO, 0x0000000040000000ULL);
	mock_uefi_set_bar0_u64(env, GHCI_REG_MEM_FW_VRAM_BASE_LO, 0x0000000080000000ULL);
	mock_uefi_set_bar0_u64(env, GHCI_REG_MEM_FW_VRAM_SIZE_LO, 0x0000000000200000ULL);
	mock_uefi_set_bar0_u64(env, GHCI_REG_MEM_WINDOW_SIZE_LO, 0x0000000004000000ULL);
	mock_uefi_set_bar0_u32(env, GHCI_REG_MEM_WINDOW_CTRL, GHCI_MEM_WINDOW_ENABLE);

	/* Populates BOOT_DISP window: DONE=1, ACTIVE=1, 640x480 BGRA8 at offset 0. */
	mock_uefi_set_bar0_u32(env,
			       GHCI_REG_BOOT_DISP_STATUS,
			       GHCI_BOOT_DISP_STATUS_DONE | GHCI_BOOT_DISP_STATUS_ACTIVE);
	mock_uefi_set_bar0_u32(env, GHCI_REG_BOOT_DISP_FORMAT, GHCI_FMT_B8G8R8A8_UNORM);
	mock_uefi_set_bar0_u32(env, GHCI_REG_BOOT_DISP_WIDTH, 640U);
	mock_uefi_set_bar0_u32(env, GHCI_REG_BOOT_DISP_HEIGHT, 480U);
	mock_uefi_set_bar0_u32(env, GHCI_REG_BOOT_DISP_STRIDE, 2560U);
	mock_uefi_set_bar0_u64(env, GHCI_REG_BOOT_DISP_FB_OFFSET_LO, 0ULL);

	/* Enables strict framebuffer write bounds enforcement in BAR2. */
	env->expected_fb_offset = 0ULL;
	env->expected_fb_size = 640ULL * 4ULL * 480ULL;
	env->enforce_fb_bounds = 1;
}

/*
 * Writes PCI vendor ID, device ID, class bytes, and Type 0 header type into
 * the mock PCI configuration space.
 */
void
mock_uefi_set_pci_id(
	struct mock_uefi_env *env,
	uint16_t vendor_id,
	uint16_t device_id,
	uint8_t base_class,
	uint8_t sub_class,
	uint8_t prog_if)
{
	/* Populates the standard PCI Type 0 identification header fields. */
	write_le16(&env->pci_config[0x00], vendor_id);
	write_le16(&env->pci_config[0x02], device_id);
	env->pci_config[0x09] = prog_if;
	env->pci_config[0x0a] = sub_class;
	env->pci_config[0x0b] = base_class;
	env->pci_config[0x0e] = GHCI_GOP_PCI_HEADER_TYPE_NORMAL;
}

/*
 * Sets one 32-bit BAR0 register value in the mock device.
 */
void
mock_uefi_set_bar0_u32(
	struct mock_uefi_env *env,
	uint32_t offset,
	uint32_t value)
{
	/* Ignores out-of-range or unaligned offsets safely. */
	if (offset >= MOCK_BAR0_BYTES || (offset & 3U) != 0U)
		return;

	/* Stores the 32-bit register value. */
	env->bar0_regs[offset / 4U] = value;
}

/*
 * Sets a 64-bit BAR0 register pair (low dword followed by high dword).
 */
void
mock_uefi_set_bar0_u64(
	struct mock_uefi_env *env,
	uint32_t offset_lo,
	uint64_t value)
{
	/* Stores low and high halves in little-endian dword order. */
	mock_uefi_set_bar0_u32(env, offset_lo, (uint32_t)(value & 0xffffffffULL));
	mock_uefi_set_bar0_u32(env, offset_lo + 4U, (uint32_t)(value >> 32));
}

/*
 * Adds a PCI Vendor-Specific Capability 0x09 entry at cap_offset and links it
 * at the head of the mock PCI capability chain.
 */
void
mock_uefi_add_ghci_pci_cap(
	struct mock_uefi_env *env,
	uint8_t cap_offset,
	uint32_t signature,
	uint32_t version,
	uint8_t cap_len)
{
	uint16_t status_word;
	uint8_t prev_head;

	/* Sets the PCI Status Capabilities List bit and links the new capability. */
	status_word = (uint16_t)env->pci_config[0x06] |
		      (uint16_t)((uint16_t)env->pci_config[0x07] << 8);
	status_word |= GHCI_GOP_PCI_STATUS_CAP_LIST;
	write_le16(&env->pci_config[0x06], status_word);

	prev_head = env->pci_config[GHCI_GOP_PCI_OFF_CAP_PTR];
	env->pci_config[GHCI_GOP_PCI_OFF_CAP_PTR] = cap_offset;

	/* Writes the 16-byte GHCI Vendor-Specific Capability layout. */
	env->pci_config[cap_offset + 0U] = GHCI_GOP_PCI_CAP_ID_VNDR;
	env->pci_config[cap_offset + 1U] = prev_head;
	env->pci_config[cap_offset + 2U] = cap_len;
	env->pci_config[cap_offset + 3U] = 0x01U;
	write_le32(&env->pci_config[cap_offset + 4U], signature);
	write_le32(&env->pci_config[cap_offset + 8U], version);
	write_le32(&env->pci_config[cap_offset + 12U], 0U);
}

/*
 * Returns the interface pointer for a protocol installed on handle, or NULL.
 */
void *
mock_uefi_find_protocol(
	struct mock_uefi_env *env,
	EFI_HANDLE handle,
	const EFI_GUID *guid)
{
	struct mock_handle_record *record;
	struct mock_protocol_entry *entry;

	/* Looks up the handle record in the mock database. */
	record = lookup_handle_record(env, handle);
	if (record == NULL)
		return NULL;

	/* Looks up the requested protocol GUID on that handle. */
	entry = lookup_protocol_entry(record, guid);
	if (entry == NULL)
		return NULL;

	/* Succeeded: returns the installed protocol interface pointer. */
	return entry->iface;
}

/*
 * Returns the first mock handle carrying the requested protocol GUID, or NULL.
 */
EFI_HANDLE
mock_uefi_find_handle_with_protocol(
	struct mock_uefi_env *env,
	const EFI_GUID *guid)
{
	unsigned int index;
	struct mock_protocol_entry *entry;

	/* Scans every active handle in the mock handle database. */
	for (index = 0U; index < MOCK_MAX_HANDLES; index++) {
		if (env->handles[index].used == 0)
			continue;
		entry = lookup_protocol_entry(&env->handles[index], guid);
		if (entry != NULL)
			return (EFI_HANDLE)&env->handles[index];
	}

	/* Reports that no handle currently carries the protocol. */
	return NULL;
}

/*
 * Counts active OpenProtocol records still held in the mock database.
 */
int
mock_uefi_count_open_records(
	struct mock_uefi_env *env)
{
	unsigned int index;
	int count;

	/* Counts every used OpenProtocol tracking record. */
	count = 0;
	for (index = 0U; index < MOCK_MAX_OPENS; index++) {
		if (env->opens[index].used != 0)
			count++;
	}

	/* Succeeded: returns the number of active OpenProtocol references. */
	return count;
}

/*
 * Compares two UEFI GUID structures for byte-for-byte equality.
 */
int
mock_uefi_guid_equal(
	const EFI_GUID *left,
	const EFI_GUID *right)
{
	int cmp;

	/* Compares each GUID field explicitly. */
	if (left->Data1 != right->Data1)
		return 0;
	if (left->Data2 != right->Data2)
		return 0;
	if (left->Data3 != right->Data3)
		return 0;
	cmp = memcmp(left->Data4, right->Data4, sizeof(left->Data4));
	if (cmp != 0)
		return 0;

	/* Succeeded: both GUIDs match. */
	return 1;
}

/* Allocates pool memory and tracks outstanding allocations for leak detection. */
static EFI_STATUS EFIAPI
mock_allocate_pool(
	int pool_type,
	UINTN size,
	void **buffer)
{
	void *mem;

	UNUSED_PARAMETER(pool_type);

	/* Validates the output pointer. */
	if (buffer == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;

	/* Simulates pool exhaustion on the configured 1-based allocation index. */
	if (active_mock_env->fail_alloc_at > 0 &&
	    (active_mock_env->total_allocs + 1) == active_mock_env->fail_alloc_at) {
		active_mock_env->total_allocs++;
		return EFI_OUT_OF_RESOURCES;
	}

	/* Allocates at least one byte so zero-sized requests still return a pointer. */
	mem = malloc(size > 0U ? size : 1U);
	if (mem == NULL)
		return EFI_OUT_OF_RESOURCES;

	/* Tracks the live allocation count in the mock environment. */
	active_mock_env->outstanding_allocs++;
	active_mock_env->total_allocs++;
	*buffer = mem;

	/* Succeeded: returns the allocated pool buffer. */
	return EFI_SUCCESS;
}

/* Frees pool memory allocated by mock_allocate_pool. */
static EFI_STATUS EFIAPI
mock_free_pool(
	void *buffer)
{
	/* Rejects a null free request. */
	if (buffer == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;

	/* Releases the block and updates the live allocation count. */
	free(buffer);
	active_mock_env->outstanding_allocs--;

	/* Succeeded: pool block freed. */
	return EFI_SUCCESS;
}

/* Installs a protocol interface onto an existing or newly created mock handle. */
static EFI_STATUS EFIAPI
mock_install_protocol(
	EFI_HANDLE *handle,
	const EFI_GUID *protocol,
	UINT32 iface_type,
	void *iface)
{
	struct mock_handle_record *record;
	struct mock_protocol_entry *existing;
	unsigned int index;

	/* Validates required arguments. */
	if (handle == NULL || protocol == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;
	if (iface_type != EFI_NATIVE_INTERFACE)
		return EFI_INVALID_PARAMETER;

	/* Allocates a new handle slot when *handle is NULL. */
	record = NULL;
	if (*handle == NULL) {
		for (index = 0U; index < MOCK_MAX_HANDLES; index++) {
			if (active_mock_env->handles[index].used == 0) {
				record = &active_mock_env->handles[index];
				memset(record, 0, sizeof(*record));
				record->used = 1;
				*handle = (EFI_HANDLE)record;
				break;
			}
		}
		if (record == NULL)
			return EFI_OUT_OF_RESOURCES;
	} else {
		record = lookup_handle_record(active_mock_env, *handle);
		if (record == NULL)
			return EFI_INVALID_PARAMETER;
	}

	/* Rejects duplicate installation of the same GUID on one handle. */
	existing = lookup_protocol_entry(record, protocol);
	if (existing != NULL)
		return EFI_INVALID_PARAMETER;

	/* Places the protocol interface in the first free slot on the handle. */
	for (index = 0U; index < MOCK_MAX_PROTOCOLS_PER_HANDLE; index++) {
		if (record->protocols[index].used == 0) {
			record->protocols[index].used = 1;
			record->protocols[index].guid = *protocol;
			record->protocols[index].iface = iface;
			return EFI_SUCCESS;
		}
	}

	/* Reports that the handle's protocol table is full. */
	return EFI_OUT_OF_RESOURCES;
}

/* Uninstalls a protocol interface and frees the handle when no protocols remain. */
static EFI_STATUS EFIAPI
mock_uninstall_protocol(
	EFI_HANDLE handle,
	const EFI_GUID *protocol,
	void *iface)
{
	struct mock_handle_record *record;
	struct mock_protocol_entry *entry;
	unsigned int index;
	int remaining;

	/* Validates required arguments. */
	if (handle == NULL || protocol == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;

	/* Looks up the handle and matching protocol entry. */
	record = lookup_handle_record(active_mock_env, handle);
	if (record == NULL)
		return EFI_NOT_FOUND;

	entry = lookup_protocol_entry(record, protocol);
	if (entry == NULL || entry->iface != iface)
		return EFI_NOT_FOUND;

	/* Removes the protocol entry from the handle. */
	entry->used = 0;
	entry->iface = NULL;

	/* Releases the handle record once its last protocol is uninstalled. */
	remaining = 0;
	for (index = 0U; index < MOCK_MAX_PROTOCOLS_PER_HANDLE; index++) {
		if (record->protocols[index].used != 0)
			remaining++;
	}
	if (remaining == 0)
		record->used = 0;

	/* Succeeded: protocol interface removed. */
	return EFI_SUCCESS;
}

/* Retrieves a protocol interface installed on handle without tracking ownership. */
static EFI_STATUS EFIAPI
mock_handle_protocol(
	EFI_HANDLE handle,
	const EFI_GUID *protocol,
	void **iface)
{
	void *found;

	/* Validates required pointers. */
	if (handle == NULL || protocol == NULL || iface == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;

	/* Looks up the protocol in the mock handle database. */
	found = mock_uefi_find_protocol(active_mock_env, handle, protocol);
	if (found == NULL)
		return EFI_UNSUPPORTED;

	/* Publishes the interface pointer. */
	*iface = found;

	/* Succeeded: protocol found on handle. */
	return EFI_SUCCESS;
}

/* Advances simulated boot time and invokes any test hardware hook. */
static EFI_STATUS EFIAPI
mock_stall(
	UINTN microseconds)
{
	/* Rejects calls when no mock environment is active. */
	if (active_mock_env == NULL)
		return EFI_DEVICE_ERROR;

	/* Accumulates elapsed microsecond count and triggers any hardware hook. */
	active_mock_env->total_stall_us += (uint64_t)microseconds;
	if (active_mock_env->stall_hook != NULL)
		active_mock_env->stall_hook(active_mock_env, microseconds);

	/* Succeeded: simulated delay elapsed. */
	return EFI_SUCCESS;
}

/* Opens a protocol on handle with UEFI BY_DRIVER and BY_CHILD ownership checks. */
static EFI_STATUS EFIAPI
mock_open_protocol(
	EFI_HANDLE handle,
	const EFI_GUID *protocol,
	void **iface,
	EFI_HANDLE agent,
	EFI_HANDLE controller,
	UINT32 attributes)
{
	void *found;
	unsigned int index;
	struct mock_open_record *slot;
	int equal;

	/* Validates required pointers. */
	if (handle == NULL || protocol == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;
	if (attributes != EFI_OPEN_PROTOCOL_TEST_PROTOCOL && iface == NULL)
		return EFI_INVALID_PARAMETER;

	/* Looks up the target protocol on handle. */
	found = mock_uefi_find_protocol(active_mock_env, handle, protocol);
	if (found == NULL)
		return EFI_UNSUPPORTED;

	/* Enforces BY_DRIVER exclusivity rules per UEFI 2.10 Section 7.3. */
	if ((attributes & EFI_OPEN_PROTOCOL_BY_DRIVER) != 0U) {
		for (index = 0U; index < MOCK_MAX_OPENS; index++) {
			if (active_mock_env->opens[index].used == 0)
				continue;
			if (active_mock_env->opens[index].handle != handle)
				continue;
			equal = mock_uefi_guid_equal(&active_mock_env->opens[index].guid, protocol);
			if (equal == 0)
				continue;
			if ((active_mock_env->opens[index].attributes & EFI_OPEN_PROTOCOL_BY_DRIVER) != 0U) {
				if (active_mock_env->opens[index].agent == agent)
					return EFI_ALREADY_STARTED;
				return EFI_ACCESS_DENIED;
			}
		}
	}

	/* Records BY_DRIVER and BY_CHILD_CONTROLLER openings for leak and Stop checks. */
	if ((attributes & (EFI_OPEN_PROTOCOL_BY_DRIVER | EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER)) != 0U) {
		slot = NULL;
		for (index = 0U; index < MOCK_MAX_OPENS; index++) {
			if (active_mock_env->opens[index].used == 0) {
				slot = &active_mock_env->opens[index];
				break;
			}
		}
		if (slot == NULL)
			return EFI_OUT_OF_RESOURCES;

		slot->used = 1;
		slot->handle = handle;
		slot->guid = *protocol;
		slot->agent = agent;
		slot->controller = controller;
		slot->attributes = attributes;
	}

	/* Returns the protocol interface unless only testing presence. */
	if (iface != NULL)
		*iface = found;

	/* Succeeded: protocol opened. */
	return EFI_SUCCESS;
}

/* Closes a previously opened BY_DRIVER or BY_CHILD_CONTROLLER protocol reference. */
static EFI_STATUS EFIAPI
mock_close_protocol(
	EFI_HANDLE handle,
	const EFI_GUID *protocol,
	EFI_HANDLE agent,
	EFI_HANDLE controller)
{
	unsigned int index;
	int equal;
	int closed;

	/* Validates required arguments. */
	if (handle == NULL || protocol == NULL || active_mock_env == NULL)
		return EFI_INVALID_PARAMETER;

	/* Removes matching open records from the mock tracking table. */
	closed = 0;
	for (index = 0U; index < MOCK_MAX_OPENS; index++) {
		if (active_mock_env->opens[index].used == 0)
			continue;
		if (active_mock_env->opens[index].handle != handle)
			continue;
		if (active_mock_env->opens[index].agent != agent)
			continue;
		if (active_mock_env->opens[index].controller != controller)
			continue;
		equal = mock_uefi_guid_equal(&active_mock_env->opens[index].guid, protocol);
		if (equal == 0)
			continue;

		active_mock_env->opens[index].used = 0;
		closed = 1;
	}

	/* Reports not found if no open record matched. */
	if (closed == 0)
		return EFI_NOT_FOUND;

	/* Succeeded: protocol reference closed. */
	return EFI_SUCCESS;
}

/* Handles BAR0 and BAR2 MMIO reads with strict GHCI GOP register guards. */
static EFI_STATUS EFIAPI
mock_pci_mem_read(
	EFI_PCI_IO_PROTOCOL *self,
	int width,
	UINT8 bar_index,
	UINT64 offset,
	UINTN count,
	void *buffer)
{
	struct mock_uefi_env *env;
	uint32_t *out_words;
	UINTN index;
	uint32_t reg_offset;
	int allowed;

	UNUSED_PARAMETER(self);

	/* Validates active mock context and output buffer. */
	env = active_mock_env;
	if (env == NULL || buffer == NULL)
		return EFI_INVALID_PARAMETER;

	/* Tracks any BAR2 read so tests can assert zero PCIe framebuffer reads. */
	if (bar_index == GHCI_GOP_PCI_BAR_LOCAL) {
		env->bar2_reads += (uint64_t)count;
		return EFI_ACCESS_DENIED;
	}

	/* Accepts only 32-bit reads from BAR0 when PCI memory decode is enabled. */
	if (bar_index != GHCI_GOP_PCI_BAR_MMIO || width != EfiPciIoWidthUint32)
		return EFI_UNSUPPORTED;
	if ((env->pci_attrs_current & EFI_PCI_IO_ATTRIBUTE_MEMORY) == 0ULL)
		return EFI_DEVICE_ERROR;

	/* Reads each requested 32-bit register after checking the GHCI GOP allowlist. */
	out_words = (uint32_t *)buffer;
	for (index = 0U; index < count; index++) {
		if (offset > (uint64_t)MOCK_BAR0_BYTES - 4ULL)
			return EFI_INVALID_PARAMETER;
		reg_offset = (uint32_t)(offset + (uint64_t)index * 4ULL);
		if (reg_offset >= MOCK_BAR0_BYTES || (reg_offset & 3U) != 0U)
			return EFI_INVALID_PARAMETER;

		env->bar0_reads++;
		allowed = is_allowed_bar0_offset(reg_offset);
		if (allowed == 0) {
			env->bar0_forbidden_reads++;
			return EFI_ACCESS_DENIED;
		}
		out_words[index] = env->bar0_regs[reg_offset / 4U];
	}

	/* Succeeded: allowed BAR0 registers returned. */
	return EFI_SUCCESS;
}

/* Handles BAR2 pixel writes while forbidding every BAR0 MMIO write. */
static EFI_STATUS EFIAPI
mock_pci_mem_write(
	EFI_PCI_IO_PROTOCOL *self,
	int width,
	UINT8 bar_index,
	UINT64 offset,
	UINTN count,
	void *buffer)
{
	struct mock_uefi_env *env;
	uint64_t byte_len;
	const uint32_t *words;
	UINTN index;
	uint64_t pos;

	UNUSED_PARAMETER(self);

	/* Validates active mock context and input buffer. */
	env = active_mock_env;
	if (env == NULL || buffer == NULL)
		return EFI_INVALID_PARAMETER;

	/* Forbids any write to BAR0 MMIO per GHCI 1.1 Section 13.3. */
	if (bar_index == GHCI_GOP_PCI_BAR_MMIO) {
		env->bar0_writes += (uint64_t)count;
		return EFI_ACCESS_DENIED;
	}

	/* Accepts 32-bit writes to BAR2 only while memory decode is enabled. */
	if (bar_index != GHCI_GOP_PCI_BAR_LOCAL || width != EfiPciIoWidthUint32)
		return EFI_UNSUPPORTED;
	if ((env->pci_attrs_current & EFI_PCI_IO_ATTRIBUTE_MEMORY) == 0ULL)
		return EFI_DEVICE_ERROR;
	if (env->inject_bar2_write_error != 0)
		return EFI_DEVICE_ERROR;

	/* Enforces that every pixel write stays within the active boot framebuffer. */
	byte_len = (uint64_t)count * 4ULL;
	if (env->enforce_fb_bounds != 0) {
		if (offset < env->expected_fb_offset ||
		    offset > (UINT64_MAX - byte_len) ||
		    (offset + byte_len) > (env->expected_fb_offset + env->expected_fb_size)) {
			env->bar2_oob_writes++;
			return EFI_ACCESS_DENIED;
		}
	}

	/* Checks the test host backing buffer bounds. */
	if (env->bar2_mem == NULL ||
	    offset > (uint64_t)env->bar2_backing_bytes ||
	    byte_len > ((uint64_t)env->bar2_backing_bytes - offset)) {
		env->bar2_oob_writes++;
		return EFI_DEVICE_ERROR;
	}

	/* Writes little-endian 32-bit words into the simulated BAR2 framebuffer. */
	words = (const uint32_t *)buffer;
	for (index = 0U; index < count; index++) {
		pos = offset + ((uint64_t)index * 4ULL);
		write_le32(&env->bar2_mem[pos], words[index]);
	}
	env->bar2_writes += (uint64_t)count;

	/* Succeeded: pixel span written to simulated BAR2. */
	return EFI_SUCCESS;
}

/* Reads bytes, words, or dwords from simulated PCI configuration space. */
static EFI_STATUS EFIAPI
mock_pci_cfg_read(
	EFI_PCI_IO_PROTOCOL *self,
	int width,
	UINT32 offset,
	UINTN count,
	void *buffer)
{
	struct mock_uefi_env *env;
	UINTN elem_bytes;
	UINTN total_bytes;

	UNUSED_PARAMETER(self);

	/* Validates environment and output buffer. */
	env = active_mock_env;
	if (env == NULL || buffer == NULL)
		return EFI_INVALID_PARAMETER;

	/* Computes the transfer width in bytes. */
	if (width == EfiPciIoWidthUint8) {
		elem_bytes = 1U;
	} else if (width == EfiPciIoWidthUint16) {
		elem_bytes = 2U;
	} else if (width == EfiPciIoWidthUint32) {
		elem_bytes = 4U;
	} else {
		return EFI_UNSUPPORTED;
	}

	/* Rejects out-of-range configuration space reads. */
	total_bytes = elem_bytes * count;
	if (offset >= MOCK_PCI_CONFIG_BYTES ||
	    total_bytes > (MOCK_PCI_CONFIG_BYTES - offset))
		return EFI_INVALID_PARAMETER;

	/* Copies the requested configuration space bytes. */
	memcpy(buffer, &env->pci_config[offset], total_bytes);

	/* Succeeded: configuration bytes returned. */
	return EFI_SUCCESS;
}

/* Rejects PCI configuration writes because the GOP driver only reads config space. */
static EFI_STATUS EFIAPI
mock_pci_cfg_write(
	EFI_PCI_IO_PROTOCOL *self,
	int width,
	UINT32 offset,
	UINTN count,
	void *buffer)
{
	UNUSED_PARAMETER(self);
	UNUSED_PARAMETER(width);
	UNUSED_PARAMETER(offset);
	UNUSED_PARAMETER(count);
	UNUSED_PARAMETER(buffer);

	/* Configuration writes are not used by the GOP driver. */
	return EFI_ACCESS_DENIED;
}

/* Reports a fixed PCI bus location (00:01.0) for the simulated endpoint. */
static EFI_STATUS EFIAPI
mock_pci_get_location(
	EFI_PCI_IO_PROTOCOL *self,
	UINTN *segment,
	UINTN *bus,
	UINTN *device,
	UINTN *function)
{
	UNUSED_PARAMETER(self);

	/* Rejects missing output pointers. */
	if (segment == NULL || bus == NULL || device == NULL || function == NULL)
		return EFI_INVALID_PARAMETER;

	/* Populates a synthetic PCIe location. */
	*segment = 0U;
	*bus = 0U;
	*device = 1U;
	*function = 0U;

	/* Succeeded: PCI location reported. */
	return EFI_SUCCESS;
}

/* Implements UEFI PCI I/O Attributes get, set, enable, disable, and supported queries. */
static EFI_STATUS EFIAPI
mock_pci_attributes(
	EFI_PCI_IO_PROTOCOL *self,
	int operation,
	UINT64 attributes,
	UINT64 *result)
{
	struct mock_uefi_env *env;

	UNUSED_PARAMETER(self);

	/* Validates environment pointer. */
	env = active_mock_env;
	if (env == NULL)
		return EFI_DEVICE_ERROR;

	/* Dispatches the requested attribute operation. */
	switch (operation) {
	case EfiPciIoAttributeOperationGet:
		if (result == NULL)
			return EFI_INVALID_PARAMETER;
		*result = env->pci_attrs_current;
		return EFI_SUCCESS;

	case EfiPciIoAttributeOperationSupported:
		if (result == NULL)
			return EFI_INVALID_PARAMETER;
		*result = env->pci_attrs_supported;
		return EFI_SUCCESS;

	case EfiPciIoAttributeOperationEnable:
		if ((attributes & ~env->pci_attrs_supported) != 0ULL)
			return EFI_UNSUPPORTED;
		env->pci_attrs_current |= attributes;
		env->pci_attrs_ever_enabled |= attributes;
		return EFI_SUCCESS;

	case EfiPciIoAttributeOperationDisable:
		env->pci_attrs_current &= ~attributes;
		return EFI_SUCCESS;

	case EfiPciIoAttributeOperationSet:
		if ((attributes & ~env->pci_attrs_supported) != 0ULL)
			return EFI_UNSUPPORTED;
		env->pci_attrs_current = attributes;
		env->pci_attrs_ever_enabled |= attributes;
		return EFI_SUCCESS;

	default:
		return EFI_INVALID_PARAMETER;
	}
}

/* Allocates and returns an ACPI QWord Address Space Descriptor for a mock BAR. */
static EFI_STATUS EFIAPI
mock_pci_get_bar_attributes(
	EFI_PCI_IO_PROTOCOL *self,
	UINT8 bar_index,
	UINT64 *supports,
	void **resources)
{
	struct mock_uefi_env *env;
	struct mock_bar_config *bar;
	uint8_t *desc;
	EFI_STATUS status;
	uint64_t addr_max;

	UNUSED_PARAMETER(self);

	/* Validates active mock context and BAR index. */
	env = active_mock_env;
	if (env == NULL || bar_index >= 6U)
		return EFI_INVALID_PARAMETER;

	bar = &env->bars[bar_index];
	if (bar->present == 0)
		return EFI_UNSUPPORTED;

	/* Reports optional BAR attribute support mask when requested. */
	if (supports != NULL)
		*supports = 0ULL;

	/* Returns early when caller only queried supports. */
	if (resources == NULL)
		return EFI_SUCCESS;

	/* Allocates 46-byte QWord descriptor plus 2-byte End Tag from pool. */
	desc = NULL;
	status = mock_allocate_pool(EfiBootServicesData, 48U, (void **)&desc);
	if (EFI_ERROR(status))
		return status;

	/* Encodes the ACPI 2.0 QWord Address Space Descriptor byte-for-byte. */
	memset(desc, 0, 48U);
	desc[0] = EFI_ACPI_QWORD_ADDRESS_SPACE_DESCRIPTOR;
	write_le16(&desc[1], EFI_ACPI_QWORD_DESCRIPTOR_MIN_LEN);
	desc[3] = bar->resource_type;
	desc[4] = 0x00U;
	desc[5] = 0x00U;
	write_le64(&desc[6], 64ULL);
	write_le64(&desc[14], bar->addr_min);
	addr_max = (bar->addr_length > 0ULL) ? (bar->addr_min + bar->addr_length - 1ULL) : bar->addr_min;
	write_le64(&desc[22], addr_max);
	write_le64(&desc[30], bar->addr_translation);
	write_le64(&desc[38], bar->addr_length);
	desc[46] = EFI_ACPI_END_TAG_DESCRIPTOR;
	desc[47] = 0x00U;

	/* Publishes the pool-allocated descriptor buffer. */
	*resources = desc;

	/* Succeeded: caller owns the descriptor buffer and must call FreePool. */
	return EFI_SUCCESS;
}

/* Resolves an opaque EFI_HANDLE to its active mock handle table entry. */
static struct mock_handle_record *
lookup_handle_record(
	struct mock_uefi_env *env,
	EFI_HANDLE handle)
{
	unsigned int index;

	/* Matches handle against the fixed array of handle records. */
	for (index = 0U; index < MOCK_MAX_HANDLES; index++) {
		if (env->handles[index].used != 0 &&
		    (EFI_HANDLE)&env->handles[index] == handle)
			return &env->handles[index];
	}

	/* Reports that handle is not active in the database. */
	return NULL;
}

/* Finds a protocol entry matching guid on one mock handle record. */
static struct mock_protocol_entry *
lookup_protocol_entry(
	struct mock_handle_record *record,
	const EFI_GUID *guid)
{
	unsigned int index;
	int equal;

	/* Scans every installed protocol slot on the handle. */
	for (index = 0U; index < MOCK_MAX_PROTOCOLS_PER_HANDLE; index++) {
		if (record->protocols[index].used == 0)
			continue;
		equal = mock_uefi_guid_equal(&record->protocols[index].guid, guid);
		if (equal != 0)
			return &record->protocols[index];
	}

	/* Reports that the protocol is not installed on this handle. */
	return NULL;
}

/* Reports whether a BAR0 register offset is permitted for a GHCI GOP driver. */
static int
is_allowed_bar0_offset(
	uint32_t offset)
{
	/* Allows identification and early boot capabilities registers. */
	if (offset == GHCI_REG_MAGIC ||
	    offset == GHCI_REG_VERSION ||
	    offset == GHCI_REG_BOOT_CAPS)
		return 1;

	/* Allows MEM window registers (0x100..0x130). */
	if (offset >= GHCI_REG_MEM_VRAM_BASE_LO &&
	    offset <= GHCI_REG_MEM_WINDOW_CTRL)
		return 1;

	/* Allows BOOT_DISP read-only window registers (0x140..0x15C). */
	if (offset >= GHCI_REG_BOOT_DISP_STATUS &&
	    offset <= GHCI_REG_BOOT_DISP_FB_OFFSET_HI)
		return 1;

	/* Rejects ring, control, interrupt, watchdog, CPFW, and PROT registers. */
	return 0;
}

/* Encodes a 16-bit unsigned integer in little-endian byte order. */
static void
write_le16(
	uint8_t *bytes,
	uint16_t value)
{
	/* Stores low byte followed by high byte. */
	bytes[0] = (uint8_t)(value & 0xffU);
	bytes[1] = (uint8_t)((value >> 8) & 0xffU);
}

/* Encodes a 32-bit unsigned integer in little-endian byte order. */
static void
write_le32(
	uint8_t *bytes,
	uint32_t value)
{
	/* Stores four bytes in little-endian order. */
	bytes[0] = (uint8_t)(value & 0xffU);
	bytes[1] = (uint8_t)((value >> 8) & 0xffU);
	bytes[2] = (uint8_t)((value >> 16) & 0xffU);
	bytes[3] = (uint8_t)((value >> 24) & 0xffU);
}

/* Encodes a 64-bit unsigned integer in little-endian byte order. */
static void
write_le64(
	uint8_t *bytes,
	uint64_t value)
{
	unsigned int index;

	/* Stores all eight bytes in little-endian order. */
	for (index = 0U; index < 8U; index++)
		bytes[index] = (uint8_t)((value >> (index * 8U)) & 0xffU);
}
