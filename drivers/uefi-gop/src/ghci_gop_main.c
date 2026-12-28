/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * UEFI Driver Model entry point, Driver Binding protocol (Supported, Start,
 * Stop), Component Name 2 protocol, and child handle management for the GHCI
 * PCIe GOP driver.
 */

#include "ghci_gop.h"

/* Classification of a RemainingDevicePath passed to Supported() or Start(). */
enum remaining_path_kind {
	REMAINING_PATH_ALL,
	REMAINING_PATH_END,
	REMAINING_PATH_DISPLAY0,
	REMAINING_PATH_INVALID
};

/* Standard UEFI 2.10 protocol GUID constants referenced across the driver. */
const EFI_GUID ghci_efi_loaded_image_protocol_guid = {
	0x5b1b31a1U, 0x9562U, 0x11d2U,
	{ 0x8eU, 0x3fU, 0x00U, 0xa0U, 0xc9U, 0x69U, 0x72U, 0x3bU }
};

const EFI_GUID ghci_efi_driver_binding_protocol_guid = {
	0x18a031abU, 0xb443U, 0x4d1aU,
	{ 0xa5U, 0xc0U, 0x0cU, 0x09U, 0x26U, 0x1eU, 0x9fU, 0x71U }
};

const EFI_GUID ghci_efi_component_name2_protocol_guid = {
	0x6a7a5cffU, 0xe8d9U, 0x4f70U,
	{ 0xbaU, 0xdaU, 0x75U, 0xabU, 0x30U, 0x25U, 0xceU, 0x14U }
};

const EFI_GUID ghci_efi_device_path_protocol_guid = {
	0x09576e91U, 0x6d3fU, 0x11d2U,
	{ 0x8eU, 0x39U, 0x00U, 0xa0U, 0xc9U, 0x69U, 0x72U, 0x3bU }
};

const EFI_GUID ghci_efi_pci_io_protocol_guid = {
	0x4cf5b200U, 0x68b8U, 0x4ca5U,
	{ 0x9eU, 0xecU, 0xb2U, 0x3eU, 0x3fU, 0x50U, 0x02U, 0x9aU }
};

const EFI_GUID ghci_efi_graphics_output_protocol_guid = {
	0x9042a9deU, 0x23dcU, 0x4a38U,
	{ 0x96U, 0xfbU, 0x7aU, 0xdeU, 0xd0U, 0x80U, 0x51U, 0x6aU }
};

const EFI_GUID ghci_efi_edid_discovered_protocol_guid = {
	0x1c0c34f6U, 0xd380U, 0x41faU,
	{ 0xa0U, 0x49U, 0x8aU, 0xd0U, 0x6cU, 0x1aU, 0x66U, 0xaaU }
};

const EFI_GUID ghci_efi_edid_active_protocol_guid = {
	0xbd8c1056U, 0x9f36U, 0x44ecU,
	{ 0x92U, 0xa8U, 0xa6U, 0x33U, 0x7fU, 0x81U, 0x79U, 0x86U }
};

/*
 * Boot Services pointer cached at efi_main() and cleared by ghci_gop_unload().
 * Valid only during UEFI Boot Services; never used after ExitBootServices().
 */
EFI_BOOT_SERVICES *ghci_gop_boot_services;

/* Forward declarations needed by the static protocol tables below. */
static EFI_STATUS EFIAPI ghci_gop_supported(EFI_DRIVER_BINDING_PROTOCOL *self, EFI_HANDLE controller, EFI_DEVICE_PATH_PROTOCOL *remaining_device_path);
static EFI_STATUS EFIAPI ghci_gop_start(EFI_DRIVER_BINDING_PROTOCOL *self, EFI_HANDLE controller, EFI_DEVICE_PATH_PROTOCOL *remaining_device_path);
static EFI_STATUS EFIAPI ghci_gop_stop(EFI_DRIVER_BINDING_PROTOCOL *self, EFI_HANDLE controller, UINTN number_of_children, EFI_HANDLE *child_handle_buffer);
static EFI_STATUS EFIAPI ghci_gop_get_driver_name(EFI_COMPONENT_NAME2_PROTOCOL *self, char *language, CHAR16 **driver_name);
static EFI_STATUS EFIAPI ghci_gop_get_controller_name(EFI_COMPONENT_NAME2_PROTOCOL *self, EFI_HANDLE controller, EFI_HANDLE child_handle, char *language, CHAR16 **controller_name);

/*
 * Driver Binding Protocol instance installed on this driver's image handle.
 * Its ImageHandle and DriverBindingHandle fields are populated in efi_main().
 */
static EFI_DRIVER_BINDING_PROTOCOL ghci_gop_driver_binding = {
	ghci_gop_supported,
	ghci_gop_start,
	ghci_gop_stop,
	GHCI_GOP_DRIVER_VERSION,
	NULL,
	NULL
};

/*
 * RFC 4646 language list advertised by the Component Name 2 Protocol.
 * Writable pointer type matches the UEFI specification struct field.
 */
static char ghci_gop_supported_languages[] = "en";

/*
 * Component Name 2 Protocol instance installed on this driver's image handle.
 * Lives from efi_main() until ghci_gop_unload().
 */
static EFI_COMPONENT_NAME2_PROTOCOL ghci_gop_component_name2 = {
	ghci_gop_get_driver_name,
	ghci_gop_get_controller_name,
	ghci_gop_supported_languages
};

/*
 * UTF-16 driver, controller, and Display 0 output names returned by
 * Component Name 2.  Stored as explicit CHAR16 arrays so wchar_t width
 * differences across toolchains cannot alter their encoding.
 */
static CHAR16 ghci_gop_driver_name_str[] = {
	'L', 'u', 'm', 'i', 'e', 'r', 'e', ' ',
	'G', 'P', 'U', ' ', 'G', 'O', 'P', ' ',
	'D', 'r', 'i', 'v', 'e', 'r', 0U
};

static CHAR16 ghci_gop_controller_name_str[] = {
	'L', 'u', 'm', 'i', 'e', 'r', 'e', ' ',
	'G', 'H', 'C', 'I', ' ', 'P', 'C', 'I', 'e', ' ',
	'G', 'P', 'U', 0U
};

static CHAR16 ghci_gop_child_name_str[] = {
	'L', 'u', 'm', 'i', 'e', 'r', 'e', ' ',
	'D', 'i', 's', 'p', 'l', 'a', 'y', ' ', '0', 0U
};

/*
 * Table of started controller contexts owned by this driver image.
 *
 * Each non-NULL entry corresponds to one controller handle currently bound by
 * Start() and not yet released by Stop(0).  Null entries are free slots.
 */
static struct ghci_gop_controller *ghci_gop_controllers[GHCI_GOP_MAX_CONTROLLERS];

/* Remaining static helper forward declarations. */
static EFI_STATUS EFIAPI ghci_gop_unload(EFI_HANDLE image_handle);
static struct ghci_gop_controller *find_controller(EFI_HANDLE controller);
static int register_controller(struct ghci_gop_controller *ctrl);
static void unregister_controller(struct ghci_gop_controller *ctrl);
static unsigned int count_active_controllers(void);
static int is_english_language(const char *language);
static enum remaining_path_kind classify_remaining_path(const EFI_DEVICE_PATH_PROTOCOL *path);
static EFI_STATUS build_child_device_path(EFI_HANDLE controller, EFI_DEVICE_PATH_PROTOCOL **path_out);
static EFI_STATUS create_display_child(EFI_DRIVER_BINDING_PROTOCOL *binding, struct ghci_gop_controller *ctrl);
static EFI_STATUS destroy_display_child(EFI_DRIVER_BINDING_PROTOCOL *binding, struct ghci_gop_controller *ctrl);
static void restore_pci_attributes(struct ghci_gop_controller *ctrl);

/*
 * Installs the Driver Binding and Component Name 2 protocols on the driver
 * image handle and registers the unload callback.
 */
EFI_STATUS EFIAPI
efi_main(
	EFI_HANDLE image_handle,
	EFI_SYSTEM_TABLE *system_table)
{
	EFI_STATUS status;
	EFI_LOADED_IMAGE_PROTOCOL *loaded_image;
	unsigned int index;

	/* Rejects a missing image handle or Boot Services table. */
	if (image_handle == NULL || system_table == NULL)
		return EFI_INVALID_PARAMETER;
	if (system_table->BootServices == NULL)
		return EFI_INVALID_PARAMETER;

	/* Captures Boot Services and clears the active controller table. */
	ghci_gop_boot_services = system_table->BootServices;
	for (index = 0U; index < GHCI_GOP_MAX_CONTROLLERS; index++)
		ghci_gop_controllers[index] = NULL;

	/* Binds the Driver Binding handle fields to this loaded driver image. */
	ghci_gop_driver_binding.ImageHandle = image_handle;
	ghci_gop_driver_binding.DriverBindingHandle = image_handle;

	/* Installs EFI_DRIVER_BINDING_PROTOCOL on the driver image handle. */
	status = ghci_gop_boot_services->InstallProtocolInterface(&image_handle,
								  &ghci_efi_driver_binding_protocol_guid,
								  EFI_NATIVE_INTERFACE,
								  &ghci_gop_driver_binding);
	if (EFI_ERROR(status)) {
		ghci_gop_boot_services = NULL;
		return status;
	}

	/* Installs EFI_COMPONENT_NAME2_PROTOCOL on the driver image handle. */
	status = ghci_gop_boot_services->InstallProtocolInterface(&image_handle,
								  &ghci_efi_component_name2_protocol_guid,
								  EFI_NATIVE_INTERFACE,
								  &ghci_gop_component_name2);
	if (EFI_ERROR(status)) {
		(void)ghci_gop_boot_services->UninstallProtocolInterface(image_handle,
									 &ghci_efi_driver_binding_protocol_guid,
									 &ghci_gop_driver_binding);
		ghci_gop_boot_services = NULL;
		return status;
	}

	/* Registers the unload handler when Loaded Image Protocol is present. */
	loaded_image = NULL;
	status = ghci_gop_boot_services->OpenProtocol(image_handle,
						      &ghci_efi_loaded_image_protocol_guid,
						      (void **)&loaded_image,
						      image_handle,
						      NULL,
						      EFI_OPEN_PROTOCOL_GET_PROTOCOL);
	if (!EFI_ERROR(status) && loaded_image != NULL)
		loaded_image->Unload = ghci_gop_unload;

	/* Succeeded: the driver is registered with the UEFI Driver Model. */
	return EFI_SUCCESS;
}

/* Uninstalls Driver Binding and Component Name 2 when no controllers remain bound. */
static EFI_STATUS EFIAPI
ghci_gop_unload(
	EFI_HANDLE image_handle)
{
	unsigned int active;

	/* Rejects an unload request when Boot Services are unavailable. */
	if (ghci_gop_boot_services == NULL)
		return EFI_DEVICE_ERROR;

	/* Refuses to unload while any controller handle is still started. */
	active = count_active_controllers();
	if (active != 0U)
		return EFI_ACCESS_DENIED;

	/* Removes the protocols installed by efi_main(). */
	(void)ghci_gop_boot_services->UninstallProtocolInterface(image_handle,
								 &ghci_efi_component_name2_protocol_guid,
								 &ghci_gop_component_name2);
	(void)ghci_gop_boot_services->UninstallProtocolInterface(image_handle,
								 &ghci_efi_driver_binding_protocol_guid,
								 &ghci_gop_driver_binding);

	/* Clears the cached Boot Services pointer now that the image is unloading. */
	ghci_gop_boot_services = NULL;

	/* Succeeded: the driver image can be safely freed by the firmware. */
	return EFI_SUCCESS;
}

/* Checks whether a controller handle is a supported GHCI PCIe display device. */
static EFI_STATUS EFIAPI
ghci_gop_supported(
	EFI_DRIVER_BINDING_PROTOCOL *self,
	EFI_HANDLE controller,
	EFI_DEVICE_PATH_PROTOCOL *remaining_device_path)
{
	EFI_STATUS status;
	EFI_PCI_IO_PROTOCOL *pci_io;
	enum remaining_path_kind path_kind;
	struct ghci_gop_controller *existing;

	/* Validates required inputs and cached Boot Services. */
	if (self == NULL || controller == NULL || ghci_gop_boot_services == NULL)
		return EFI_INVALID_PARAMETER;

	/* Rejects an unrecognized RemainingDevicePath before opening protocols. */
	path_kind = classify_remaining_path(remaining_device_path);
	if (path_kind == REMAINING_PATH_INVALID)
		return EFI_UNSUPPORTED;

	/* Opens PCI I/O exclusively BY_DRIVER to verify ownership availability. */
	pci_io = NULL;
	status = ghci_gop_boot_services->OpenProtocol(controller,
						      &ghci_efi_pci_io_protocol_guid,
						      (void **)&pci_io,
						      self->DriverBindingHandle,
						      controller,
						      EFI_OPEN_PROTOCOL_BY_DRIVER);
	if (status == EFI_ALREADY_STARTED) {
		/* Succeeds again only when this driver already manages the controller. */
		existing = find_controller(controller);
		if (existing == NULL)
			return EFI_ALREADY_STARTED;
		if (path_kind == REMAINING_PATH_END)
			return EFI_SUCCESS;
		if (existing->child != NULL)
			return EFI_ALREADY_STARTED;

		/* Succeeded: the started controller can still create Display 0. */
		return EFI_SUCCESS;
	}
	if (EFI_ERROR(status))
		return status;

	/* Checks PCI vendor, device, class, or GHCI capability without MMIO access. */
	status = ghci_gop_pci_match(pci_io);

	/* Closes PCI I/O immediately because Supported() must leave no state behind. */
	(void)ghci_gop_boot_services->CloseProtocol(controller,
						    &ghci_efi_pci_io_protocol_guid,
						    self->DriverBindingHandle,
						    controller);
	if (EFI_ERROR(status))
		return status;

	/* Succeeded: this controller is a supported GHCI PCIe display device. */
	return EFI_SUCCESS;
}

/* Starts a GHCI PCIe controller and publishes Display 0 GOP and EDID protocols. */
static EFI_STATUS EFIAPI
ghci_gop_start(
	EFI_DRIVER_BINDING_PROTOCOL *self,
	EFI_HANDLE controller,
	EFI_DEVICE_PATH_PROTOCOL *remaining_device_path)
{
	EFI_STATUS status;
	EFI_PCI_IO_PROTOCOL *pci_io;
	enum remaining_path_kind path_kind;
	struct ghci_gop_controller *ctrl;
	uint64_t supported_attrs;
	int registered;

	/* Validates required inputs and cached Boot Services. */
	if (self == NULL || controller == NULL || ghci_gop_boot_services == NULL)
		return EFI_INVALID_PARAMETER;

	/* Rejects an unrecognized RemainingDevicePath. */
	path_kind = classify_remaining_path(remaining_device_path);
	if (path_kind == REMAINING_PATH_INVALID)
		return EFI_UNSUPPORTED;

	/* Opens PCI I/O BY_DRIVER for exclusive control of the PCIe function. */
	pci_io = NULL;
	status = ghci_gop_boot_services->OpenProtocol(controller,
						      &ghci_efi_pci_io_protocol_guid,
						      (void **)&pci_io,
						      self->DriverBindingHandle,
						      controller,
						      EFI_OPEN_PROTOCOL_BY_DRIVER);
	if (status == EFI_ALREADY_STARTED) {
		ctrl = find_controller(controller);
		if (ctrl == NULL)
			return EFI_ALREADY_STARTED;
		if (path_kind == REMAINING_PATH_END)
			return EFI_SUCCESS;
		if (ctrl->child != NULL)
			return EFI_SUCCESS;

		/* Creates Display 0 on a controller previously started with an end path. */
		status = create_display_child(self, ctrl);
		if (EFI_ERROR(status))
			return status;

		/* Succeeded: Display 0 child handle is now published. */
		return EFI_SUCCESS;
	}
	if (EFI_ERROR(status))
		return status;

	/* Allocates the per-controller state record. */
	ctrl = NULL;
	status = ghci_gop_boot_services->AllocatePool(EfiBootServicesData,
						      sizeof(*ctrl),
						      (void **)&ctrl);
	if (EFI_ERROR(status) || ctrl == NULL) {
		(void)ghci_gop_boot_services->CloseProtocol(controller,
							    &ghci_efi_pci_io_protocol_guid,
							    self->DriverBindingHandle,
							    controller);
		return EFI_OUT_OF_RESOURCES;
	}

	/* Initializes the controller record before touching PCI attributes or MMIO. */
	ctrl->controller_handle = controller;
	ctrl->pci_io = pci_io;
	ctrl->saved_pci_attrs = 0ULL;
	ctrl->pci_attrs_saved = 0;
	ctrl->child = NULL;

	/* Saves current PCI attributes so Stop() and failure paths can restore them. */
	status = pci_io->Attributes(pci_io,
				    EfiPciIoAttributeOperationGet,
				    0ULL,
				    &ctrl->saved_pci_attrs);
	if (EFI_ERROR(status))
		goto fail;
	ctrl->pci_attrs_saved = 1;

	/* Confirms that the platform supports PCI memory space decoding. */
	supported_attrs = 0ULL;
	status = pci_io->Attributes(pci_io,
				    EfiPciIoAttributeOperationSupported,
				    0ULL,
				    &supported_attrs);
	if (EFI_ERROR(status))
		goto fail;
	if ((supported_attrs & EFI_PCI_IO_ATTRIBUTE_MEMORY) == 0ULL) {
		status = EFI_UNSUPPORTED;
		goto fail;
	}

	/* Enables memory decode only; Bus Master is never enabled because GOP does no DMA. */
	status = pci_io->Attributes(pci_io,
				    EfiPciIoAttributeOperationEnable,
				    EFI_PCI_IO_ATTRIBUTE_MEMORY,
				    NULL);
	if (EFI_ERROR(status))
		goto fail;

	/* Probes BAR0 and BAR2 to validate GHCI identity and active boot display state. */
	status = ghci_gop_probe_boot_display(ghci_gop_boot_services,
					     pci_io,
					     &ctrl->boot_info);
	if (EFI_ERROR(status))
		goto fail;

	/* Records the controller in the driver's active table. */
	registered = register_controller(ctrl);
	if (registered == 0) {
		status = EFI_OUT_OF_RESOURCES;
		goto fail;
	}

	/* Creates the Display 0 child handle unless RemainingDevicePath is an end node. */
	if (path_kind != REMAINING_PATH_END) {
		status = create_display_child(self, ctrl);
		if (EFI_ERROR(status)) {
			unregister_controller(ctrl);
			goto fail;
		}
	}

	/* Succeeded: the GHCI controller is bound and ready. */
	return EFI_SUCCESS;

fail:
	restore_pci_attributes(ctrl);
	(void)ghci_gop_boot_services->CloseProtocol(controller,
						    &ghci_efi_pci_io_protocol_guid,
						    self->DriverBindingHandle,
						    controller);
	(void)ghci_gop_boot_services->FreePool(ctrl);
	return status;
}

/* Stops Display 0 child handles or releases the bound GHCI PCIe controller. */
static EFI_STATUS EFIAPI
ghci_gop_stop(
	EFI_DRIVER_BINDING_PROTOCOL *self,
	EFI_HANDLE controller,
	UINTN number_of_children,
	EFI_HANDLE *child_handle_buffer)
{
	struct ghci_gop_controller *ctrl;
	EFI_STATUS status;
	UINTN index;
	int all_stopped;

	/* Validates required inputs and cached Boot Services. */
	if (self == NULL || controller == NULL || ghci_gop_boot_services == NULL)
		return EFI_INVALID_PARAMETER;
	if (number_of_children > 0U && child_handle_buffer == NULL)
		return EFI_INVALID_PARAMETER;

	/* Looks up the active controller record owned by this driver. */
	ctrl = find_controller(controller);
	if (ctrl == NULL)
		return EFI_SUCCESS;

	/* Stops the controller itself when zero children are specified. */
	if (number_of_children == 0U) {
		if (ctrl->child != NULL)
			return EFI_DEVICE_ERROR;

		unregister_controller(ctrl);
		restore_pci_attributes(ctrl);
		(void)ghci_gop_boot_services->CloseProtocol(controller,
							    &ghci_efi_pci_io_protocol_guid,
							    self->DriverBindingHandle,
							    controller);
		(void)ghci_gop_boot_services->FreePool(ctrl);

		/* Succeeded: controller resources are released. */
		return EFI_SUCCESS;
	}

	/* Stops every requested child handle belonging to this controller. */
	all_stopped = 1;
	for (index = 0U; index < number_of_children; index++) {
		if (ctrl->child != NULL &&
		    child_handle_buffer[index] == ctrl->child->child_handle) {
			status = destroy_display_child(self, ctrl);
			if (EFI_ERROR(status))
				all_stopped = 0;
		} else {
			all_stopped = 0;
		}
	}

	/* Reports a device error if any requested child handle failed to stop. */
	if (all_stopped == 0)
		return EFI_DEVICE_ERROR;

	/* Succeeded: every requested child handle was stopped and freed. */
	return EFI_SUCCESS;
}

/* Reports the human-readable driver name in English. */
static EFI_STATUS EFIAPI
ghci_gop_get_driver_name(
	EFI_COMPONENT_NAME2_PROTOCOL *self,
	char *language,
	CHAR16 **driver_name)
{
	int matched;

	/* Validates required pointers. */
	if (self == NULL || language == NULL || driver_name == NULL)
		return EFI_INVALID_PARAMETER;

	/* Accepts English RFC 4646 language tags. */
	matched = is_english_language(language);
	if (matched == 0)
		return EFI_UNSUPPORTED;

	/* Returns the static driver name string. */
	*driver_name = ghci_gop_driver_name_str;

	/* Succeeded: caller receives the driver name pointer. */
	return EFI_SUCCESS;
}

/* Reports the human-readable controller or Display 0 child name in English. */
static EFI_STATUS EFIAPI
ghci_gop_get_controller_name(
	EFI_COMPONENT_NAME2_PROTOCOL *self,
	EFI_HANDLE controller,
	EFI_HANDLE child_handle,
	char *language,
	CHAR16 **controller_name)
{
	struct ghci_gop_controller *ctrl;
	int matched;

	/* Validates required pointers. */
	if (self == NULL || controller == NULL || language == NULL || controller_name == NULL)
		return EFI_INVALID_PARAMETER;

	/* Accepts English RFC 4646 language tags. */
	matched = is_english_language(language);
	if (matched == 0)
		return EFI_UNSUPPORTED;

	/* Declines handles not currently managed by this driver. */
	ctrl = find_controller(controller);
	if (ctrl == NULL)
		return EFI_UNSUPPORTED;

	/* Returns the controller name when no child handle was requested. */
	if (child_handle == NULL) {
		*controller_name = ghci_gop_controller_name_str;
		return EFI_SUCCESS;
	}

	/* Returns the Display 0 name when the requested child matches. */
	if (ctrl->child != NULL && ctrl->child->child_handle == child_handle) {
		*controller_name = ghci_gop_child_name_str;
		return EFI_SUCCESS;
	}

	/* Rejects an unrecognized child handle. */
	return EFI_UNSUPPORTED;
}

/* Finds the active controller record for a PCIe controller handle, or NULL. */
static struct ghci_gop_controller *
find_controller(
	EFI_HANDLE controller)
{
	unsigned int index;

	/* Scans the fixed controller table for a matching handle. */
	for (index = 0U; index < GHCI_GOP_MAX_CONTROLLERS; index++) {
		if (ghci_gop_controllers[index] != NULL &&
		    ghci_gop_controllers[index]->controller_handle == controller)
			return ghci_gop_controllers[index];
	}

	/* Reports that this controller handle is not currently started. */
	return NULL;
}

/* Inserts a started controller record into the first free table slot. */
static int
register_controller(
	struct ghci_gop_controller *ctrl)
{
	unsigned int index;

	/* Places the record in the first empty slot. */
	for (index = 0U; index < GHCI_GOP_MAX_CONTROLLERS; index++) {
		if (ghci_gop_controllers[index] == NULL) {
			ghci_gop_controllers[index] = ctrl;
			return 1;
		}
	}

	/* Reports that the controller table is full. */
	return 0;
}

/* Removes a controller record from the active controller table. */
static void
unregister_controller(
	struct ghci_gop_controller *ctrl)
{
	unsigned int index;

	/* Clears the slot holding ctrl. */
	for (index = 0U; index < GHCI_GOP_MAX_CONTROLLERS; index++) {
		if (ghci_gop_controllers[index] == ctrl) {
			ghci_gop_controllers[index] = NULL;
			return;
		}
	}
}

/* Counts how many controllers are currently bound by this driver. */
static unsigned int
count_active_controllers(void)
{
	unsigned int index;
	unsigned int count;

	/* Counts non-NULL entries in the controller table. */
	count = 0U;
	for (index = 0U; index < GHCI_GOP_MAX_CONTROLLERS; index++) {
		if (ghci_gop_controllers[index] != NULL)
			count++;
	}

	/* Succeeded: returns the number of active controllers. */
	return count;
}

/* Reports whether an RFC 4646 language tag selects English ("en" or "en-..."). */
static int
is_english_language(
	const char *language)
{
	char first;
	char second;
	char third;

	/* Checks the two-letter primary language subtag case-insensitively. */
	first = language[0];
	if (first != 'e' && first != 'E')
		return 0;
	second = language[1];
	if (second != 'n' && second != 'N')
		return 0;

	/* Accepts exact "en" or any regional variant such as "en-US". */
	third = language[2];
	if (third == '\0' || third == '-')
		return 1;

	/* Rejects longer primary subtags such as "eng". */
	return 0;
}

/* Classifies RemainingDevicePath according to UEFI Driver Binding rules. */
static enum remaining_path_kind
classify_remaining_path(
	const EFI_DEVICE_PATH_PROTOCOL *path)
{
	uint16_t node_length;
	const uint8_t *bytes;
	uint32_t adr;

	/* A null remaining path requests creation of all output children. */
	if (path == NULL)
		return REMAINING_PATH_ALL;

	/* Reads the node byte length and rejects truncated headers. */
	node_length = (uint16_t)path->Length[0];
	node_length |= (uint16_t)((uint16_t)path->Length[1] << 8);
	if (node_length < 4U)
		return REMAINING_PATH_INVALID;

	/* Recognizes an End-of-Device-Path node (manage controller without children). */
	if (path->Type == EFI_DP_TYPE_END &&
	    path->SubType == EFI_DP_SUBTYPE_END_ENTIRE)
		return REMAINING_PATH_END;

	/* Recognizes our ACPI _ADR node for Display 0. */
	if (path->Type == EFI_DP_TYPE_ACPI &&
	    path->SubType == EFI_DP_SUBTYPE_ACPI_ADR &&
	    node_length == (uint16_t)sizeof(ACPI_ADR_DEVICE_PATH)) {
		bytes = (const uint8_t *)path;
		adr = (uint32_t)bytes[4];
		adr |= ((uint32_t)bytes[5]) << 8;
		adr |= ((uint32_t)bytes[6]) << 16;
		adr |= ((uint32_t)bytes[7]) << 24;
		if (adr == GHCI_GOP_DISPLAY_ADR)
			return REMAINING_PATH_DISPLAY0;
	}

	/* Rejects any other child device path node. */
	return REMAINING_PATH_INVALID;
}

/* Builds a child device path by appending Display 0's ACPI _ADR node to the parent path. */
static EFI_STATUS
build_child_device_path(
	EFI_HANDLE controller,
	EFI_DEVICE_PATH_PROTOCOL **path_out)
{
	EFI_STATUS status;
	EFI_DEVICE_PATH_PROTOCOL *parent_path;
	const uint8_t *cursor;
	UINTN prefix_bytes;
	UINTN total_bytes;
	uint16_t node_length;
	uint8_t *buffer;
	UINTN index;
	ACPI_ADR_DEVICE_PATH *adr_node;
	EFI_DEVICE_PATH_PROTOCOL *end_node;

	/* Opens the parent controller's device path without changing ownership. */
	parent_path = NULL;
	status = ghci_gop_boot_services->OpenProtocol(controller,
						      &ghci_efi_device_path_protocol_guid,
						      (void **)&parent_path,
						      ghci_gop_driver_binding.DriverBindingHandle,
						      controller,
						      EFI_OPEN_PROTOCOL_GET_PROTOCOL);
	if (EFI_ERROR(status) || parent_path == NULL)
		return EFI_UNSUPPORTED;

	/* Measures the parent device path up to its End-Entire-Device-Path node. */
	prefix_bytes = 0U;
	cursor = (const uint8_t *)parent_path;
	for (;;) {
		node_length = (uint16_t)cursor[2];
		node_length |= (uint16_t)((uint16_t)cursor[3] << 8);
		if (node_length < 4U)
			return EFI_DEVICE_ERROR;
		if (cursor[0] == EFI_DP_TYPE_END &&
		    cursor[1] == EFI_DP_SUBTYPE_END_ENTIRE)
			break;
		prefix_bytes += (UINTN)node_length;
		cursor += node_length;
	}

	/* Allocates the parent prefix plus the ACPI _ADR node and End node. */
	total_bytes = prefix_bytes + sizeof(ACPI_ADR_DEVICE_PATH) + sizeof(EFI_DEVICE_PATH_PROTOCOL);
	buffer = NULL;
	status = ghci_gop_boot_services->AllocatePool(EfiBootServicesData,
						      total_bytes,
						      (void **)&buffer);
	if (EFI_ERROR(status) || buffer == NULL)
		return EFI_OUT_OF_RESOURCES;

	/* Copies all parent device path nodes verbatim. */
	cursor = (const uint8_t *)parent_path;
	for (index = 0U; index < prefix_bytes; index++)
		buffer[index] = cursor[index];

	/* Appends the ACPI _ADR node identifying Display 0. */
	adr_node = (ACPI_ADR_DEVICE_PATH *)(buffer + prefix_bytes);
	adr_node->Header.Type = EFI_DP_TYPE_ACPI;
	adr_node->Header.SubType = EFI_DP_SUBTYPE_ACPI_ADR;
	adr_node->Header.Length[0] = (UINT8)(sizeof(ACPI_ADR_DEVICE_PATH) & 0xffU);
	adr_node->Header.Length[1] = (UINT8)((sizeof(ACPI_ADR_DEVICE_PATH) >> 8) & 0xffU);
	adr_node->ADR = GHCI_GOP_DISPLAY_ADR;

	/* Appends the terminating End-Entire-Device-Path node. */
	end_node = (EFI_DEVICE_PATH_PROTOCOL *)(buffer + prefix_bytes + sizeof(ACPI_ADR_DEVICE_PATH));
	end_node->Type = EFI_DP_TYPE_END;
	end_node->SubType = EFI_DP_SUBTYPE_END_ENTIRE;
	end_node->Length[0] = (UINT8)sizeof(EFI_DEVICE_PATH_PROTOCOL);
	end_node->Length[1] = 0U;

	/* Returns the newly allocated child device path. */
	*path_out = (EFI_DEVICE_PATH_PROTOCOL *)buffer;

	/* Succeeded: caller owns the child device path buffer. */
	return EFI_SUCCESS;
}

/* Creates the Display 0 child handle with shadow buffer, device path, GOP, and EDID. */
static EFI_STATUS
create_display_child(
	EFI_DRIVER_BINDING_PROTOCOL *binding,
	struct ghci_gop_controller *ctrl)
{
	EFI_STATUS status;
	struct ghci_gop_child *child;
	EFI_PCI_IO_PROTOCOL *child_pci_io;
	uint64_t total_pixels;
	uint64_t index;
	int dp_installed;
	int gop_installed;
	int edid_disc_installed;
	int edid_act_installed;

	/* Allocates the Display 0 child state structure. */
	child = NULL;
	status = ghci_gop_boot_services->AllocatePool(EfiBootServicesData,
						      sizeof(*child),
						      (void **)&child);
	if (EFI_ERROR(status) || child == NULL)
		return EFI_OUT_OF_RESOURCES;

	/* Clears ownership fields so the failure unwind path is exact. */
	child->device_path = NULL;
	child->child_handle = NULL;
	child->controller_handle = ctrl->controller_handle;
	child->pci_io = ctrl->pci_io;
	child->shadow = NULL;
	dp_installed = 0;
	gop_installed = 0;
	edid_disc_installed = 0;
	edid_act_installed = 0;

	/* Allocates the system-memory shadow framebuffer matching the boot framebuffer size. */
	status = ghci_gop_boot_services->AllocatePool(EfiBootServicesData,
						      (UINTN)ctrl->boot_info.fb_size,
						      (void **)&child->shadow);
	if (EFI_ERROR(status) || child->shadow == NULL) {
		status = EFI_OUT_OF_RESOURCES;
		goto fail;
	}

	/* Zeroes the shadow buffer to match the hardware-cleared black boot framebuffer. */
	total_pixels = ctrl->boot_info.fb_size / 4ULL;
	for (index = 0ULL; index < total_pixels; index++)
		child->shadow[index] = 0U;

	/* Builds the Display 0 child device path from the parent PCI device path. */
	status = build_child_device_path(ctrl->controller_handle, &child->device_path);
	if (EFI_ERROR(status))
		goto fail;

	/* Populates GOP, mode descriptor, and empty EDID protocol instances. */
	ghci_gop_init_protocol(child, &ctrl->boot_info);

	/* Installs EFI_DEVICE_PATH_PROTOCOL to create the new child handle. */
	status = ghci_gop_boot_services->InstallProtocolInterface(&child->child_handle,
								  &ghci_efi_device_path_protocol_guid,
								  EFI_NATIVE_INTERFACE,
								  child->device_path);
	if (EFI_ERROR(status))
		goto fail;
	dp_installed = 1;

	/* Installs EFI_GRAPHICS_OUTPUT_PROTOCOL on the Display 0 child handle. */
	status = ghci_gop_boot_services->InstallProtocolInterface(&child->child_handle,
								  &ghci_efi_graphics_output_protocol_guid,
								  EFI_NATIVE_INTERFACE,
								  &child->gop);
	if (EFI_ERROR(status))
		goto fail;
	gop_installed = 1;

	/* Installs zero-length EFI_EDID_DISCOVERED_PROTOCOL on the child handle. */
	status = ghci_gop_boot_services->InstallProtocolInterface(&child->child_handle,
								  &ghci_efi_edid_discovered_protocol_guid,
								  EFI_NATIVE_INTERFACE,
								  &child->edid_discovered);
	if (EFI_ERROR(status))
		goto fail;
	edid_disc_installed = 1;

	/* Installs zero-length EFI_EDID_ACTIVE_PROTOCOL on the child handle. */
	status = ghci_gop_boot_services->InstallProtocolInterface(&child->child_handle,
								  &ghci_efi_edid_active_protocol_guid,
								  EFI_NATIVE_INTERFACE,
								  &child->edid_active);
	if (EFI_ERROR(status))
		goto fail;
	edid_act_installed = 1;

	/* Records the parent-child relationship by opening parent PCI I/O BY_CHILD_CONTROLLER. */
	child_pci_io = NULL;
	status = ghci_gop_boot_services->OpenProtocol(ctrl->controller_handle,
						      &ghci_efi_pci_io_protocol_guid,
						      (void **)&child_pci_io,
						      binding->DriverBindingHandle,
						      child->child_handle,
						      EFI_OPEN_PROTOCOL_BY_CHILD_CONTROLLER);
	if (EFI_ERROR(status))
		goto fail;

	/* Attaches the completed child handle to the controller state. */
	ctrl->child = child;

	/* Succeeded: Display 0 child handle is live and linked to the parent controller. */
	return EFI_SUCCESS;

fail:
	if (edid_act_installed != 0) {
		(void)ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
									 &ghci_efi_edid_active_protocol_guid,
									 &child->edid_active);
	}
	if (edid_disc_installed != 0) {
		(void)ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
									 &ghci_efi_edid_discovered_protocol_guid,
									 &child->edid_discovered);
	}
	if (gop_installed != 0) {
		(void)ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
									 &ghci_efi_graphics_output_protocol_guid,
									 &child->gop);
	}
	if (dp_installed != 0) {
		(void)ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
									 &ghci_efi_device_path_protocol_guid,
									 child->device_path);
	}
	if (child->device_path != NULL)
		(void)ghci_gop_boot_services->FreePool(child->device_path);
	if (child->shadow != NULL)
		(void)ghci_gop_boot_services->FreePool(child->shadow);
	(void)ghci_gop_boot_services->FreePool(child);
	return status;
}

/* Destroys the Display 0 child handle and frees its device path and shadow buffer. */
static EFI_STATUS
destroy_display_child(
	EFI_DRIVER_BINDING_PROTOCOL *binding,
	struct ghci_gop_controller *ctrl)
{
	struct ghci_gop_child *child;
	EFI_STATUS status;
	EFI_STATUS final_status;

	/* Captures the active child state before tearing it down. */
	child = ctrl->child;
	final_status = EFI_SUCCESS;

	/* Releases the BY_CHILD_CONTROLLER reference on the parent PCI I/O protocol. */
	status = ghci_gop_boot_services->CloseProtocol(ctrl->controller_handle,
						       &ghci_efi_pci_io_protocol_guid,
						       binding->DriverBindingHandle,
						       child->child_handle);
	if (EFI_ERROR(status))
		final_status = status;

	/* Uninstalls every protocol published on the child handle. */
	status = ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
								    &ghci_efi_edid_active_protocol_guid,
								    &child->edid_active);
	if (EFI_ERROR(status))
		final_status = status;

	status = ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
								    &ghci_efi_edid_discovered_protocol_guid,
								    &child->edid_discovered);
	if (EFI_ERROR(status))
		final_status = status;

	status = ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
								    &ghci_efi_graphics_output_protocol_guid,
								    &child->gop);
	if (EFI_ERROR(status))
		final_status = status;

	status = ghci_gop_boot_services->UninstallProtocolInterface(child->child_handle,
								    &ghci_efi_device_path_protocol_guid,
								    child->device_path);
	if (EFI_ERROR(status))
		final_status = status;

	/* Leaves the controller record untouched if protocol uninstall failed. */
	if (EFI_ERROR(final_status))
		return final_status;

	/* Frees the child's shadow buffer, device path, and context structure. */
	ctrl->child = NULL;
	child->signature = 0U;
	(void)ghci_gop_boot_services->FreePool(child->device_path);
	(void)ghci_gop_boot_services->FreePool(child->shadow);
	(void)ghci_gop_boot_services->FreePool(child);

	/* Succeeded: Display 0 child handle is fully removed. */
	return EFI_SUCCESS;
}

/* Restores the PCI attributes captured before enabling memory decoding. */
static void
restore_pci_attributes(
	struct ghci_gop_controller *ctrl)
{
	/* Restores attributes only when Start() successfully saved the original mask. */
	if (ctrl->pci_attrs_saved == 0)
		return;

	(void)ctrl->pci_io->Attributes(ctrl->pci_io,
				       EfiPciIoAttributeOperationSet,
				       ctrl->saved_pci_attrs,
				       NULL);
	ctrl->pci_attrs_saved = 0;
}
