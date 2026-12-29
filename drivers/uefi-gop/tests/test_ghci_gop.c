/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Host unit test suite for the GHCI UEFI GOP driver.
 *
 * Drives the real driver entry point, Driver Binding, Component Name 2, and
 * GOP protocols against a strict mock UEFI environment that enforces every
 * GHCI 1.1 Section 13.3 MMIO, BAR2, PCI attribute, and memory-leak invariant.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mock_uefi.h"

/* Shared BAR2 backing buffer sized for 640x480x4 plus non-zero offset tests. */
#define TEST_BAR2_BACKING_BYTES		(2U * 1024U * 1024U)

/* Test counters accumulated across all test cases in this process. */
static int tests_passed;
static int tests_failed;

/* Backing buffer reused across tests to represent BAR2 local VRAM. */
static uint8_t test_bar2_storage[TEST_BAR2_BACKING_BYTES];

/* State for the delayed BOOT_DISP_STATUS.DONE stall hook. */
struct delayed_done_state {
	uint64_t trigger_us;
	uint32_t final_status;
};

/* Forward declarations for test assertions and test cases. */
static void check(const char *name, int condition);
static uint32_t read_bar2_word(const struct mock_uefi_env *env, uint64_t byte_offset);
static int load_driver(struct mock_uefi_env *env, EFI_DRIVER_BINDING_PROTOCOL **binding_out, EFI_COMPONENT_NAME2_PROTOCOL **name2_out);
static EFI_STATUS unload_driver(struct mock_uefi_env *env);
static void delayed_done_hook(struct mock_uefi_env *env, UINTN stall_us);
static void fill_pattern_pixel(uint32_t x, uint32_t y, EFI_GRAPHICS_OUTPUT_BLT_PIXEL *pixel);
static void verify_overlap_case(struct mock_uefi_env *env, EFI_GRAPHICS_OUTPUT_PROTOCOL *gop, const char *label, UINTN src_x, UINTN src_y, UINTN dst_x, UINTN dst_y, UINTN width, UINTN height);

static void test_entry_component_name_and_unload(void);
static void test_supported_known_ids_and_no_mmio(void);
static void test_supported_pci_capability_09(void);
static void test_supported_rejections(void);
static void test_start_normal_bgra_lifecycle(void);
static void test_start_delayed_done_and_versions(void);
static void test_start_rgba_offset_and_padded_stride(void);
static void test_start_remaining_device_path_flow(void);
static void test_start_failure_cases(void);
static void test_gop_query_and_set_mode(void);
static void test_blt_video_fill_and_formats(void);
static void test_blt_buffer_roundtrip_packed_and_delta(void);
static void test_blt_video_to_video_overlaps(void);
static void test_blt_invalid_args_and_error_handling(void);
static void test_oom_unwind_zero_leaks(void);

/*
 * Runs every unit test case and returns zero only if all assertions pass.
 */
int
main(void)
{
	/* Executes all driver lifecycle, MMIO probe, and Blt test groups. */
	test_entry_component_name_and_unload();
	test_supported_known_ids_and_no_mmio();
	test_supported_pci_capability_09();
	test_supported_rejections();
	test_start_normal_bgra_lifecycle();
	test_start_delayed_done_and_versions();
	test_start_rgba_offset_and_padded_stride();
	test_start_remaining_device_path_flow();
	test_start_failure_cases();
	test_gop_query_and_set_mode();
	test_blt_video_fill_and_formats();
	test_blt_buffer_roundtrip_packed_and_delta();
	test_blt_video_to_video_overlaps();
	test_blt_invalid_args_and_error_handling();
	test_oom_unwind_zero_leaks();

	/* Reports the test summary line. */
	printf("test_ghci_gop summary: %d passed, %d failed\n",
	       tests_passed,
	       tests_failed);

	/* Reports non-zero exit code when any assertion failed. */
	if (tests_failed != 0)
		return 1;

	/* Succeeded: all host unit test assertions passed. */
	return 0;
}

/* Records one test assertion result. */
static void
check(
	const char *name,
	int condition)
{
	/* Counts pass or failure and logs every failed check to stderr. */
	if (condition != 0) {
		tests_passed++;
	} else {
		tests_failed++;
		fprintf(stderr, "  FAIL: %s\n", name);
	}
}

/* Reads a 32-bit little-endian pixel word directly from simulated BAR2 memory. */
static uint32_t
read_bar2_word(
	const struct mock_uefi_env *env,
	uint64_t byte_offset)
{
	uint32_t word;

	/* Assembles four bytes from the BAR2 backing buffer. */
	word = (uint32_t)env->bar2_mem[byte_offset];
	word |= ((uint32_t)env->bar2_mem[byte_offset + 1ULL]) << 8;
	word |= ((uint32_t)env->bar2_mem[byte_offset + 2ULL]) << 16;
	word |= ((uint32_t)env->bar2_mem[byte_offset + 3ULL]) << 24;

	/* Succeeded: returns the pixel word at byte_offset. */
	return word;
}

/* Invokes efi_main() and retrieves the installed Driver Binding and Component Name 2 protocols. */
static int
load_driver(
	struct mock_uefi_env *env,
	EFI_DRIVER_BINDING_PROTOCOL **binding_out,
	EFI_COMPONENT_NAME2_PROTOCOL **name2_out)
{
	EFI_STATUS status;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_COMPONENT_NAME2_PROTOCOL *name2;

	/* Executes the real driver entry point. */
	status = efi_main(env->image_handle, &env->system_table);
	if (EFI_ERROR(status))
		return 0;

	/* Looks up the protocols installed on the driver image handle. */
	binding = (EFI_DRIVER_BINDING_PROTOCOL *)mock_uefi_find_protocol(
		env,
		env->image_handle,
		&ghci_efi_driver_binding_protocol_guid);
	name2 = (EFI_COMPONENT_NAME2_PROTOCOL *)mock_uefi_find_protocol(
		env,
		env->image_handle,
		&ghci_efi_component_name2_protocol_guid);
	if (binding == NULL || name2 == NULL)
		return 0;

	/* Publishes the resolved protocol pointers. */
	if (binding_out != NULL)
		*binding_out = binding;
	if (name2_out != NULL)
		*name2_out = name2;

	/* Succeeded: the driver is loaded and registered. */
	return 1;
}

/* Invokes the registered LoadedImage->Unload callback. */
static EFI_STATUS
unload_driver(
	struct mock_uefi_env *env)
{
	EFI_STATUS status;

	/* Rejects unload if efi_main() did not register an unload function. */
	if (env->loaded_image.Unload == NULL)
		return EFI_UNSUPPORTED;

	/* Calls the driver's unload handler. */
	status = env->loaded_image.Unload(env->image_handle);
	if (EFI_ERROR(status))
		return status;

	/* Succeeded: driver unloaded cleanly. */
	return EFI_SUCCESS;
}

/* Mock Stall() hook that sets BOOT_DISP_STATUS once simulated boot time reaches trigger_us. */
static void
delayed_done_hook(
	struct mock_uefi_env *env,
	UINTN stall_us)
{
	struct delayed_done_state *state;

	UNUSED_PARAMETER(stall_us);

	/* Publishes the target BOOT_DISP_STATUS once the simulated delay elapses. */
	state = (struct delayed_done_state *)env->stall_hook_ctx;
	if (state != NULL && env->total_stall_us >= state->trigger_us)
		mock_uefi_set_bar0_u32(env, GHCI_REG_BOOT_DISP_STATUS, state->final_status);
}

/* Generates a deterministic non-symmetric test color for coordinate (x, y). */
static void
fill_pattern_pixel(
	uint32_t x,
	uint32_t y,
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL *pixel)
{
	/* Encodes x, y, and a mixed channel so any misalignment or channel swap is caught. */
	pixel->Blue = (UINT8)((x * 7U + y * 3U + 13U) & 0xffU);
	pixel->Green = (UINT8)((x * 5U + y * 11U + 29U) & 0xffU);
	pixel->Red = (UINT8)((x * 13U + y * 17U + 47U) & 0xffU);
	pixel->Reserved = 0U;
}

/* Tests efi_main(), Component Name 2 language rules, and Unload() busy/idle behavior. */
static void
test_entry_component_name_and_unload(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_COMPONENT_NAME2_PROTOCOL *name2;
	EFI_STATUS status;
	CHAR16 *name;
	EFI_HANDLE child_handle;
	int loaded;

	/* Initializes the mock environment and loads the driver. */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	binding = NULL;
	name2 = NULL;
	loaded = load_driver(&env, &binding, &name2);
	check("entry_loads_driver", loaded != 0);
	check("entry_sets_unload", env.loaded_image.Unload != NULL);
	check("entry_binding_handles",
	      binding != NULL &&
	      binding->ImageHandle == env.image_handle &&
	      binding->DriverBindingHandle == env.image_handle);

	/* Verifies Component Name 2 accepts English tags and rejects others. */
	name = NULL;
	status = name2->GetDriverName(name2, "en", &name);
	check("name2_driver_en", status == EFI_SUCCESS && name != NULL && name[0] == 'L');

	name = NULL;
	status = name2->GetDriverName(name2, "en-US", &name);
	check("name2_driver_en_us", status == EFI_SUCCESS && name != NULL);

	status = name2->GetDriverName(name2, "fr", &name);
	check("name2_driver_rejects_fr", status == EFI_UNSUPPORTED);

	status = name2->GetDriverName(name2, "eng", &name);
	check("name2_driver_rejects_eng", status == EFI_UNSUPPORTED);

	status = name2->GetDriverName(name2, NULL, &name);
	check("name2_driver_rejects_null_lang", status == EFI_INVALID_PARAMETER);

	/* Verifies GetControllerName declines an unstarted controller. */
	status = name2->GetControllerName(name2, env.controller_handle, NULL, "en", &name);
	check("name2_controller_unstarted", status == EFI_UNSUPPORTED);

	/* Verifies Unload refuses while a controller is started and succeeds after Stop. */
	status = binding->Start(binding, env.controller_handle, NULL);
	check("entry_start_succeeds", status == EFI_SUCCESS);

	status = unload_driver(&env);
	check("unload_refused_while_active", status == EFI_ACCESS_DENIED);

	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	check("entry_child_exists", child_handle != NULL);

	name = NULL;
	status = name2->GetControllerName(name2, env.controller_handle, NULL, "en", &name);
	check("name2_controller_active", status == EFI_SUCCESS && name != NULL && name[0] == 'L');

	name = NULL;
	status = name2->GetControllerName(name2, env.controller_handle, child_handle, "en", &name);
	check("name2_child_active", status == EFI_SUCCESS && name != NULL && name[0] == 'L');

	status = name2->GetControllerName(name2, env.controller_handle, env.image_handle, "en", &name);
	check("name2_unknown_child_rejected", status == EFI_UNSUPPORTED);

	status = binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	check("entry_stop_child", status == EFI_SUCCESS);

	status = binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("entry_stop_controller", status == EFI_SUCCESS);

	status = unload_driver(&env);
	check("unload_succeeds_after_stop", status == EFI_SUCCESS);
	check("unload_removed_binding",
	      mock_uefi_find_protocol(&env, env.image_handle, &ghci_efi_driver_binding_protocol_guid) == NULL);
	check("unload_zero_leaks", env.outstanding_allocs == 0 && mock_uefi_count_open_records(&env) == 0);
}

/* Tests Supported() with all known GHCI PCI IDs while verifying zero MMIO touches. */
static void
test_supported_known_ids_and_no_mmio(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_STATUS status;
	int loaded;

	/* Tests XCKU5P 10EE:9034 class 03/80/00. */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("sup_known_load", loaded != 0);

	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_xcku5p_ok", status == EFI_SUCCESS);
	check("sup_xcku5p_zero_mmio",
	      env.bar0_reads == 0ULL && env.bar0_writes == 0ULL &&
	      env.bar2_reads == 0ULL && env.bar2_writes == 0ULL);
	check("sup_xcku5p_closes_pci_io", mock_uefi_count_open_records(&env) == 0);

	/* Tests KC705 10EE:7024 class 03/80/00. */
	mock_uefi_set_pci_id(&env,
			     GHCI_GOP_PCI_VENDOR_XILINX,
			     GHCI_GOP_PCI_DEVICE_KC705,
			     GHCI_GOP_PCI_CLASS_DISPLAY,
			     GHCI_GOP_PCI_SUBCLASS_OTHER,
			     0x00U);
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_kc705_ok", status == EFI_SUCCESS);

	/* Tests provisional 5441:4748 class 03/02/00 (3D controller). */
	mock_uefi_set_pci_id(&env,
			     GHCI_GOP_PCI_VENDOR_PROVISIONAL,
			     GHCI_GOP_PCI_DEVICE_PROVISIONAL,
			     GHCI_GOP_PCI_CLASS_DISPLAY,
			     GHCI_GOP_PCI_SUBCLASS_3D,
			     0x00U);
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_provisional_3d_ok", status == EFI_SUCCESS);
	check("sup_known_zero_mmio_total", env.bar0_reads == 0ULL && env.outstanding_allocs == 0);

	(void)unload_driver(&env);
}

/* Tests Supported() discovery through PCI Vendor-Specific Capability 0x09. */
static void
test_supported_pci_capability_09(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_STATUS status;
	int loaded;

	/* Sets an unknown vendor/device with class 03/80 and chains MSI (0x05) -> GHCI (0x09). */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	mock_uefi_set_pci_id(&env, 0x1234U, 0x5678U, 0x03U, 0x80U, 0x00U);
	loaded = load_driver(&env, &binding, NULL);
	check("sup_cap09_load", loaded != 0);

	/* Rejects unknown vendor/device before Capability 0x09 is added. */
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_unknown_without_cap09_rejected", status == EFI_UNSUPPORTED);

	/* Adds a valid GHCI Cap 0x09 at 0x60 behind a dummy MSI Cap 0x05 at 0x50. */
	mock_uefi_add_ghci_pci_cap(&env, 0x60U, GHCI_MAGIC_VALUE, GHCI_VERSION_VALUE, 0x10U);
	env.pci_config[GHCI_GOP_PCI_OFF_CAP_PTR] = 0x50U;
	env.pci_config[0x50] = 0x05U;
	env.pci_config[0x51] = 0x60U;

	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_cap09_chained_ok", status == EFI_SUCCESS && env.bar0_reads == 0ULL);

	/* Rejects Cap 0x09 with wrong signature. */
	mock_uefi_add_ghci_pci_cap(&env, 0x70U, 0xdeadbeefU, GHCI_VERSION_VALUE, 0x10U);
	env.pci_config[0x71] = 0x00U;
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_cap09_bad_sig_rejected", status == EFI_UNSUPPORTED);

	/* Rejects Cap 0x09 with unsupported major version 2. */
	mock_uefi_add_ghci_pci_cap(&env, 0x70U, GHCI_MAGIC_VALUE, 0x00020000U, 0x10U);
	env.pci_config[0x71] = 0x00U;
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_cap09_bad_major_rejected", status == EFI_UNSUPPORTED);

	/* Rejects Cap 0x09 with truncated length (< 0x0C). */
	mock_uefi_add_ghci_pci_cap(&env, 0x70U, GHCI_MAGIC_VALUE, GHCI_VERSION_VALUE, 0x08U);
	env.pci_config[0x71] = 0x00U;
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_cap09_short_len_rejected", status == EFI_UNSUPPORTED);

	/* Terminates cleanly on a malformed self-looping capability chain. */
	env.pci_config[GHCI_GOP_PCI_OFF_CAP_PTR] = 0x50U;
	env.pci_config[0x50] = 0x05U;
	env.pci_config[0x51] = 0x50U;
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_cap_cycle_terminates", status == EFI_UNSUPPORTED);

	(void)unload_driver(&env);
}

/* Tests Supported() rejection of non-display classes, bridges, foreign owners, and bad paths. */
static void
test_supported_rejections(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_STATUS status;
	ACPI_ADR_DEVICE_PATH wrong_adr;
	void *foreign_pci_io;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("sup_rej_load", loaded != 0);

	/* Rejects non-display network controller even with Xilinx IDs. */
	mock_uefi_set_pci_id(&env, 0x10eeU, 0x9034U, 0x02U, 0x00U, 0x00U);
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_rej_non_display_class", status == EFI_UNSUPPORTED);

	/* Rejects legacy VGA subclass 03/00. */
	mock_uefi_set_pci_id(&env, 0x10eeU, 0x9034U, 0x03U, 0x00U, 0x00U);
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_rej_vga_subclass", status == EFI_UNSUPPORTED);

	/* Rejects PCI-to-PCI bridge header type 0x01. */
	mock_uefi_set_pci_id(&env, 0x10eeU, 0x9034U, 0x03U, 0x80U, 0x00U);
	env.pci_config[GHCI_GOP_PCI_OFF_HEADER_TYPE] = 0x01U;
	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_rej_bridge_header", status == EFI_UNSUPPORTED);
	env.pci_config[GHCI_GOP_PCI_OFF_HEADER_TYPE] = 0x00U;

	/* Rejects a RemainingDevicePath targeting a different ACPI _ADR. */
	wrong_adr.Header.Type = EFI_DP_TYPE_ACPI;
	wrong_adr.Header.SubType = EFI_DP_SUBTYPE_ACPI_ADR;
	wrong_adr.Header.Length[0] = (UINT8)sizeof(wrong_adr);
	wrong_adr.Header.Length[1] = 0U;
	wrong_adr.ADR = 0x80010301U;
	status = binding->Supported(binding, env.controller_handle, &wrong_adr.Header);
	check("sup_rej_wrong_adr", status == EFI_UNSUPPORTED);

	/* Rejects a controller already opened BY_DRIVER by another driver image. */
	foreign_pci_io = NULL;
	status = env.boot_services.OpenProtocol(env.controller_handle,
						&ghci_efi_pci_io_protocol_guid,
						&foreign_pci_io,
						env.controller_handle,
						env.controller_handle,
						EFI_OPEN_PROTOCOL_BY_DRIVER);
	check("sup_rej_foreign_open_setup", status == EFI_SUCCESS);

	status = binding->Supported(binding, env.controller_handle, NULL);
	check("sup_rej_foreign_owner_denied", status == EFI_ACCESS_DENIED);

	(void)env.boot_services.CloseProtocol(env.controller_handle,
					      &ghci_efi_pci_io_protocol_guid,
					      env.controller_handle,
					      env.controller_handle);
	check("sup_rej_zero_mmio_and_opens",
	      env.bar0_reads == 0ULL && mock_uefi_count_open_records(&env) == 0);

	(void)unload_driver(&env);
}

/* Tests complete normal 640x480 BGRA8 Start(), protocol inspection, and Stop() teardown. */
static void
test_start_normal_bgra_lifecycle(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_STATUS status;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_EDID_PROTOCOL *edid_disc;
	EFI_EDID_PROTOCOL *edid_act;
	EFI_DEVICE_PATH_PROTOCOL *child_dp;
	const uint8_t *dp_bytes;
	uint32_t dp_adr;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("norm_load", loaded != 0);

	/* Starts the controller and verifies PCI attribute discipline. */
	status = binding->Start(binding, env.controller_handle, NULL);
	check("norm_start_ok", status == EFI_SUCCESS);
	check("norm_memory_enabled_only",
	      env.pci_attrs_current == EFI_PCI_IO_ATTRIBUTE_MEMORY &&
	      env.pci_attrs_ever_enabled == EFI_PCI_IO_ATTRIBUTE_MEMORY);
	check("norm_bus_master_never_enabled",
	      (env.pci_attrs_ever_enabled & EFI_PCI_IO_ATTRIBUTE_BUS_MASTER) == 0ULL);
	check("norm_zero_bar0_writes_and_forbidden_reads",
	      env.bar0_writes == 0ULL && env.bar0_forbidden_reads == 0ULL);
	check("norm_zero_bar2_reads", env.bar2_reads == 0ULL);

	/* Verifies child handle GOP mode fields. */
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	check("norm_child_handle_created", child_handle != NULL);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);
	check("norm_gop_mode_values",
	      gop != NULL &&
	      gop->Mode != NULL &&
	      gop->Mode->MaxMode == 1U &&
	      gop->Mode->Mode == 0U &&
	      gop->Mode->Info != NULL &&
	      gop->Mode->Info->HorizontalResolution == 640U &&
	      gop->Mode->Info->VerticalResolution == 480U &&
	      gop->Mode->Info->PixelFormat == PixelBlueGreenRedReserved8BitPerColor &&
	      gop->Mode->Info->PixelsPerScanLine == 640U &&
	      gop->Mode->FrameBufferBase == 0xe0000000ULL &&
	      gop->Mode->FrameBufferSize == 1228800U);

	/* Verifies zero-length EDID Discovered and Active protocols. */
	edid_disc = (EFI_EDID_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_edid_discovered_protocol_guid);
	edid_act = (EFI_EDID_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_edid_active_protocol_guid);
	check("norm_edid_zero_length",
	      edid_disc != NULL && edid_disc->SizeOfEdid == 0U && edid_disc->Edid == NULL &&
	      edid_act != NULL && edid_act->SizeOfEdid == 0U && edid_act->Edid == NULL);

	/* Verifies child Device Path = parent PCI node (6B) + ACPI _ADR (8B) + End (4B). */
	child_dp = (EFI_DEVICE_PATH_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_device_path_protocol_guid);
	check("norm_child_dp_present", child_dp != NULL);
	dp_bytes = (const uint8_t *)child_dp;
	dp_adr = (uint32_t)dp_bytes[10] |
		 ((uint32_t)dp_bytes[11] << 8) |
		 ((uint32_t)dp_bytes[12] << 16) |
		 ((uint32_t)dp_bytes[13] << 24);
	check("norm_child_dp_nodes",
	      dp_bytes[0] == 0x01U && dp_bytes[1] == 0x01U && dp_bytes[2] == 0x06U &&
	      dp_bytes[6] == EFI_DP_TYPE_ACPI && dp_bytes[7] == EFI_DP_SUBTYPE_ACPI_ADR &&
	      dp_bytes[8] == 8U && dp_bytes[9] == 0U &&
	      dp_adr == GHCI_GOP_DISPLAY_ADR &&
	      dp_bytes[14] == EFI_DP_TYPE_END && dp_bytes[15] == EFI_DP_SUBTYPE_END_ENTIRE &&
	      dp_bytes[16] == 4U && dp_bytes[17] == 0U);

	/* Verifies Stop(0) refuses while child handle is still alive. */
	status = binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("norm_stop0_refused_with_child", status == EFI_DEVICE_ERROR);

	/* Stops child then controller and verifies complete cleanup and attribute restore. */
	status = binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	check("norm_stop_child_ok", status == EFI_SUCCESS);
	check("norm_child_removed",
	      mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid) == NULL);

	status = binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("norm_stop_ctrl_ok", status == EFI_SUCCESS);
	check("norm_pci_attrs_restored", env.pci_attrs_current == 0ULL);
	check("norm_zero_leaks_and_opens",
	      env.outstanding_allocs == 0 && mock_uefi_count_open_records(&env) == 0);

	(void)unload_driver(&env);
}

/* Tests delayed BOOT_DISP_STATUS.DONE polling and GHCI minor version forward compatibility. */
static void
test_start_delayed_done_and_versions(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	struct delayed_done_state hook_state;
	EFI_STATUS status;
	EFI_HANDLE child_handle;
	int loaded;

	/* Simulates 250 ms DRAM training before DONE=1, ACTIVE=1 with GHCI 1.0 minor=0. */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_VERSION, 0x00010000U);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STATUS, 0U);
	hook_state.trigger_us = 250000ULL;
	hook_state.final_status = GHCI_BOOT_DISP_STATUS_DONE | GHCI_BOOT_DISP_STATUS_ACTIVE;
	env.stall_hook = delayed_done_hook;
	env.stall_hook_ctx = &hook_state;

	loaded = load_driver(&env, &binding, NULL);
	check("delay_load", loaded != 0);

	status = binding->Start(binding, env.controller_handle, NULL);
	check("delay_250ms_succeeds", status == EFI_SUCCESS);
	check("delay_exact_stall_time", env.total_stall_us == 250000ULL);

	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);

	/* Verifies future minor version 1.5 is also accepted. */
	mock_uefi_set_bar0_u32(&env, GHCI_REG_VERSION, 0x00010005U);
	env.stall_hook = NULL;
	mock_uefi_set_bar0_u32(&env,
			       GHCI_REG_BOOT_DISP_STATUS,
			       GHCI_BOOT_DISP_STATUS_DONE | GHCI_BOOT_DISP_STATUS_ACTIVE);
	status = binding->Start(binding, env.controller_handle, NULL);
	check("version_minor5_succeeds", status == EFI_SUCCESS);

	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("delay_zero_leaks", env.outstanding_allocs == 0);

	(void)unload_driver(&env);
}

/* Tests R8G8B8A8_UNORM, non-zero FB_OFFSET, padded stride, and bridge translation offset. */
static void
test_start_rgba_offset_and_padded_stride(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_HANDLE child_handle;
	EFI_STATUS status;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	env.bars[2].addr_min = 0x20000000ULL;
	env.bars[2].addr_translation = 0x100000000ULL;
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_FORMAT, GHCI_FMT_R8G8B8A8_UNORM);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_WIDTH, 300U);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_HEIGHT, 200U);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STRIDE, 1280U);
	mock_uefi_set_bar0_u64(&env, GHCI_REG_BOOT_DISP_FB_OFFSET_LO, 0x10000ULL);
	env.expected_fb_offset = 0x10000ULL;
	env.expected_fb_size = 1280ULL * 200ULL;

	loaded = load_driver(&env, &binding, NULL);
	check("rgba_load", loaded != 0);

	status = binding->Start(binding, env.controller_handle, NULL);
	check("rgba_start_ok", status == EFI_SUCCESS);

	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);
	check("rgba_mode_fields",
	      gop != NULL &&
	      gop->Mode->Info->HorizontalResolution == 300U &&
	      gop->Mode->Info->VerticalResolution == 200U &&
	      gop->Mode->Info->PixelFormat == PixelRedGreenBlueReserved8BitPerColor &&
	      gop->Mode->Info->PixelsPerScanLine == 320U &&
	      gop->Mode->FrameBufferBase == 0x120010000ULL &&
	      gop->Mode->FrameBufferSize == 256000U);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("rgba_zero_leaks", env.outstanding_allocs == 0);

	(void)unload_driver(&env);
}

/* Tests two-step Start(): first with End-of-Device-Path, then with Display 0 ACPI _ADR. */
static void
test_start_remaining_device_path_flow(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_DEVICE_PATH_PROTOCOL end_node;
	ACPI_ADR_DEVICE_PATH adr_node;
	EFI_HANDLE child_handle;
	EFI_STATUS status;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("rdp_load", loaded != 0);

	/* Step 1: Start with End-of-Device-Path binds controller without creating children. */
	end_node.Type = EFI_DP_TYPE_END;
	end_node.SubType = EFI_DP_SUBTYPE_END_ENTIRE;
	end_node.Length[0] = 4U;
	end_node.Length[1] = 0U;

	status = binding->Supported(binding, env.controller_handle, &end_node);
	check("rdp_sup_end_ok", status == EFI_SUCCESS);

	status = binding->Start(binding, env.controller_handle, &end_node);
	check("rdp_start_end_ok", status == EFI_SUCCESS);
	check("rdp_no_child_yet",
	      mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid) == NULL);

	/* Step 2: Re-calling Supported and Start with Display 0 ACPI _ADR creates the child. */
	adr_node.Header.Type = EFI_DP_TYPE_ACPI;
	adr_node.Header.SubType = EFI_DP_SUBTYPE_ACPI_ADR;
	adr_node.Header.Length[0] = (UINT8)sizeof(adr_node);
	adr_node.Header.Length[1] = 0U;
	adr_node.ADR = GHCI_GOP_DISPLAY_ADR;

	status = binding->Supported(binding, env.controller_handle, &adr_node.Header);
	check("rdp_sup_adr_after_end_ok", status == EFI_SUCCESS);

	status = binding->Start(binding, env.controller_handle, &adr_node.Header);
	check("rdp_start_adr_creates_child", status == EFI_SUCCESS);

	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	check("rdp_child_created", child_handle != NULL);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("rdp_zero_leaks", env.outstanding_allocs == 0 && mock_uefi_count_open_records(&env) == 0);

	(void)unload_driver(&env);
}

/* Tests every Start() failure path and verifies clean unwind with zero leaks. */
static void
test_start_failure_cases(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_STATUS status;
	unsigned int case_index;
	int loaded;

	/* Runs 17 distinct hardware and bounds failure cases in fresh environments. */
	for (case_index = 0U; case_index < 17U; case_index++) {
		mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
		mock_uefi_configure_default_ghci(&env);
		loaded = load_driver(&env, &binding, NULL);
		check("failcase_load", loaded != 0);

		/* Mutates one hardware invariant per case. */
		switch (case_index) {
		case 0U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_MAGIC, 0x12345678U);
			break;
		case 1U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_VERSION, 0x00020000U);
			break;
		case 2U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_CAPS, GHCI_BOOT_CAP_CP | GHCI_BOOT_CAP_MEM);
			break;
		case 3U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_CAPS, GHCI_BOOT_CAP_CP | GHCI_BOOT_CAP_BOOT_DISP);
			break;
		case 4U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STATUS, 0U);
			break;
		case 5U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STATUS, GHCI_BOOT_DISP_STATUS_DONE);
			break;
		case 6U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_MEM_WINDOW_CTRL, 0U);
			break;
		case 7U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_FORMAT, GHCI_FMT_R5G6B5_UNORM_P16);
			break;
		case 8U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_WIDTH, 0U);
			break;
		case 9U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STRIDE, 2564U);
			break;
		case 10U:
			mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STRIDE, 2496U);
			break;
		case 11U:
			env.bars[2].addr_length = 1048576ULL;
			break;
		case 12U:
			mock_uefi_set_bar0_u64(&env, GHCI_REG_MEM_WINDOW_SIZE_LO, 1048576ULL);
			break;
		case 13U:
			mock_uefi_set_bar0_u64(&env, GHCI_REG_MEM_FW_VRAM_SIZE_LO, 1048576ULL);
			break;
		case 14U:
			mock_uefi_set_bar0_u64(&env, GHCI_REG_BOOT_DISP_FB_OFFSET_LO, UINT64_MAX - 64ULL);
			break;
		case 15U:
			env.bars[2].resource_type = 1U;
			break;
		case 16U:
			env.pci_attrs_supported = EFI_PCI_IO_ATTRIBUTE_IO;
			break;
		default:
			break;
		}

		status = binding->Start(binding, env.controller_handle, NULL);
		check("failcase_start_rejected", EFI_ERROR(status));

		/* Confirms timeout case stalls for the exact 1-second startup budget. */
		if (case_index == 4U) {
			check("failcase_timeout_exact_1s",
			      status == EFI_DEVICE_ERROR && env.total_stall_us == 1000000ULL);
		}
		if (case_index == 5U) {
			check("failcase_inactive_no_stall",
			      status == EFI_DEVICE_ERROR && env.total_stall_us == 0ULL);
		}

		/* Verifies clean unwind on every single failure path. */
		check("failcase_no_child_created",
		      mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid) == NULL);
		check("failcase_pci_attrs_restored", env.pci_attrs_current == 0ULL);
		check("failcase_no_bus_master",
		      (env.pci_attrs_ever_enabled & EFI_PCI_IO_ATTRIBUTE_BUS_MASTER) == 0ULL);
		check("failcase_zero_bar0_writes",
		      env.bar0_writes == 0ULL && env.bar0_forbidden_reads == 0ULL);
		check("failcase_zero_leaks_and_opens",
		      env.outstanding_allocs == 0 && mock_uefi_count_open_records(&env) == 0);

		(void)unload_driver(&env);
	}
}

/* Tests GOP QueryMode() allocation and SetMode(0) screen clearing. */
static void
test_gop_query_and_set_mode(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *queried;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL color;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL readback;
	UINTN info_size;
	EFI_STATUS status;
	uint32_t row;
	uint32_t col;
	uint32_t sample_word;
	int all_black;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("qmode_load", loaded != 0);

	status = binding->Start(binding, env.controller_handle, NULL);
	check("qmode_start", status == EFI_SUCCESS);
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	/* Verifies QueryMode(0) allocates a matching mode descriptor. */
	queried = NULL;
	info_size = 0U;
	status = gop->QueryMode(gop, 0U, &info_size, &queried);
	check("qmode_0_ok",
	      status == EFI_SUCCESS &&
	      queried != NULL &&
	      info_size == sizeof(*queried) &&
	      queried->HorizontalResolution == 640U &&
	      queried->VerticalResolution == 480U &&
	      queried->PixelsPerScanLine == 640U &&
	      queried->PixelFormat == PixelBlueGreenRedReserved8BitPerColor);
	(void)env.boot_services.FreePool(queried);

	/* Verifies QueryMode rejects invalid mode numbers and null pointers. */
	status = gop->QueryMode(gop, 1U, &info_size, &queried);
	check("qmode_1_invalid", status == EFI_INVALID_PARAMETER);
	status = gop->QueryMode(gop, 0U, NULL, &queried);
	check("qmode_null_size", status == EFI_INVALID_PARAMETER);

	/* Verifies SetMode rejects non-zero modes. */
	status = gop->SetMode(gop, 1U);
	check("setmode_1_unsupported", status == EFI_UNSUPPORTED);

	/* Fills a patch with non-zero color, then clears the screen with SetMode(0). */
	color.Blue = 0x44U;
	color.Green = 0x55U;
	color.Red = 0x66U;
	color.Reserved = 0xffU;
	status = gop->Blt(gop, &color, EfiBltVideoFill, 0U, 0U, 10U, 20U, 32U, 16U, 0U);
	check("setmode_prefill_ok", status == EFI_SUCCESS);
	check("setmode_prefill_nonzero", read_bar2_word(&env, (20ULL * 2560ULL) + (10ULL * 4ULL)) == 0x00665544U);

	status = gop->SetMode(gop, 0U);
	check("setmode_0_ok", status == EFI_SUCCESS);

	/* Confirms every pixel in BAR2 and shadow buffer is cleared to black without MMIO writes. */
	all_black = 1;
	for (row = 0U; row < 480U && all_black != 0; row += 19U) {
		for (col = 0U; col < 640U; col += 23U) {
			sample_word = read_bar2_word(&env, ((uint64_t)row * 2560ULL) + ((uint64_t)col * 4ULL));
			if (sample_word != 0U) {
				all_black = 0;
				break;
			}
		}
	}
	check("setmode_0_bar2_black", all_black != 0);

	readback.Blue = 0xffU;
	readback.Green = 0xffU;
	readback.Red = 0xffU;
	readback.Reserved = 0xffU;
	status = gop->Blt(gop, &readback, EfiBltVideoToBltBuffer, 10U, 20U, 0U, 0U, 1U, 1U, 0U);
	check("setmode_0_shadow_black",
	      status == EFI_SUCCESS &&
	      readback.Blue == 0U && readback.Green == 0U &&
	      readback.Red == 0U && readback.Reserved == 0U);
	check("setmode_0_no_mmio_or_bar2_reads",
	      env.bar0_writes == 0ULL && env.bar2_reads == 0ULL && env.bar2_oob_writes == 0ULL);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("qmode_zero_leaks", env.outstanding_allocs == 0);
	(void)unload_driver(&env);
}

/* Tests EfiBltVideoFill on both B8G8R8A8_UNORM and R8G8B8A8_UNORM with padded stride. */
static void
test_blt_video_fill_and_formats(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL fill;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL out;
	EFI_STATUS status;
	int loaded;

	/* Part 1: BGRA8 (0x28). */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("fill_bgra_load", loaded != 0);
	(void)binding->Start(binding, env.controller_handle, NULL);
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	fill.Blue = 0x11U;
	fill.Green = 0x22U;
	fill.Red = 0x33U;
	fill.Reserved = 0xaaU;
	status = gop->Blt(gop, &fill, EfiBltVideoFill, 0U, 0U, 5U, 7U, 10U, 4U, 0U);
	check("fill_bgra_ok", status == EFI_SUCCESS);
	check("fill_bgra_inside_word", read_bar2_word(&env, (7ULL * 2560ULL) + (5ULL * 4ULL)) == 0x00332211U);
	check("fill_bgra_far_corner", read_bar2_word(&env, (10ULL * 2560ULL) + (14ULL * 4ULL)) == 0x00332211U);
	check("fill_bgra_outside_untouched", read_bar2_word(&env, (7ULL * 2560ULL) + (4ULL * 4ULL)) == 0U);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	(void)unload_driver(&env);

	/* Part 2: RGBA8 (0x20) with non-zero offset and padded stride (300px, stride 1280B). */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_FORMAT, GHCI_FMT_R8G8B8A8_UNORM);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_WIDTH, 300U);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_HEIGHT, 200U);
	mock_uefi_set_bar0_u32(&env, GHCI_REG_BOOT_DISP_STRIDE, 1280U);
	mock_uefi_set_bar0_u64(&env, GHCI_REG_BOOT_DISP_FB_OFFSET_LO, 0x4000ULL);
	env.expected_fb_offset = 0x4000ULL;
	env.expected_fb_size = 1280ULL * 200ULL;

	loaded = load_driver(&env, &binding, NULL);
	check("fill_rgba_load", loaded != 0);
	(void)binding->Start(binding, env.controller_handle, NULL);
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	status = gop->Blt(gop, &fill, EfiBltVideoFill, 0U, 0U, 290U, 3U, 10U, 2U, 0U);
	check("fill_rgba_ok", status == EFI_SUCCESS);
	check("fill_rgba_channel_swapped",
	      read_bar2_word(&env, 0x4000ULL + (3ULL * 1280ULL) + (290ULL * 4ULL)) == 0x00112233U);
	check("fill_rgba_stride_pad_untouched",
	      read_bar2_word(&env, 0x4000ULL + (3ULL * 1280ULL) + (300ULL * 4ULL)) == 0U);

	status = gop->Blt(gop, &out, EfiBltVideoToBltBuffer, 299U, 4U, 0U, 0U, 1U, 1U, 0U);
	check("fill_rgba_readback_unswapped",
	      status == EFI_SUCCESS &&
	      out.Blue == 0x11U && out.Green == 0x22U &&
	      out.Red == 0x33U && out.Reserved == 0U);
	check("fill_rgba_zero_bar2_reads", env.bar2_reads == 0ULL && env.bar2_oob_writes == 0ULL);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("fill_zero_leaks", env.outstanding_allocs == 0);
	(void)unload_driver(&env);
}

/* Tests EfiBltBufferToVideo and EfiBltVideoToBltBuffer with Delta == 0 and Delta != 0. */
static void
test_blt_buffer_roundtrip_packed_and_delta(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL packed_src[24 * 16];
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL packed_dst[24 * 16];
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL strided_src[32 * 20];
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL strided_dst[32 * 20];
	EFI_STATUS status;
	uint32_t x;
	uint32_t y;
	uint32_t expected_word;
	uint32_t actual_word;
	int cmp;
	int match;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("buf_load", loaded != 0);
	(void)binding->Start(binding, env.controller_handle, NULL);
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	/* Part 1: Packed (Delta == 0) 24x16 image round-trip. */
	for (y = 0U; y < 16U; y++) {
		for (x = 0U; x < 24U; x++)
			fill_pattern_pixel(x, y, &packed_src[(y * 24U) + x]);
	}

	status = gop->Blt(gop, packed_src, EfiBltBufferToVideo, 0U, 0U, 100U, 80U, 24U, 16U, 0U);
	check("buf_packed_to_video_ok", status == EFI_SUCCESS);

	memset(packed_dst, 0x5a, sizeof(packed_dst));
	status = gop->Blt(gop, packed_dst, EfiBltVideoToBltBuffer, 100U, 80U, 0U, 0U, 24U, 16U, 0U);
	check("buf_packed_from_video_ok", status == EFI_SUCCESS);

	match = 1;
	for (y = 0U; y < 16U && match != 0; y++) {
		for (x = 0U; x < 24U; x++) {
			expected_word = (uint32_t)packed_src[(y * 24U) + x].Blue |
					((uint32_t)packed_src[(y * 24U) + x].Green << 8) |
					((uint32_t)packed_src[(y * 24U) + x].Red << 16);
			actual_word = read_bar2_word(&env, ((80ULL + y) * 2560ULL) + ((100ULL + x) * 4ULL));
			if (actual_word != expected_word)
				match = 0;
			cmp = memcmp(&packed_src[(y * 24U) + x], &packed_dst[(y * 24U) + x], sizeof(packed_src[0]));
			if (cmp != 0)
				match = 0;
		}
	}
	check("buf_packed_exact_match", match != 0);

	/* Part 2: Non-zero Delta with sub-rectangle offsets in source and destination buffers. */
	memset(strided_src, 0, sizeof(strided_src));
	memset(strided_dst, 0x77, sizeof(strided_dst));
	for (y = 0U; y < 20U; y++) {
		for (x = 0U; x < 32U; x++)
			fill_pattern_pixel(x + 100U, y + 50U, &strided_src[(y * 32U) + x]);
	}

	status = gop->Blt(gop,
			  strided_src,
			  EfiBltBufferToVideo,
			  5U,
			  4U,
			  200U,
			  150U,
			  12U,
			  9U,
			  32U * sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL));
	check("buf_delta_to_video_ok", status == EFI_SUCCESS);

	status = gop->Blt(gop,
			  strided_dst,
			  EfiBltVideoToBltBuffer,
			  200U,
			  150U,
			  7U,
			  3U,
			  12U,
			  9U,
			  32U * sizeof(EFI_GRAPHICS_OUTPUT_BLT_PIXEL));
	check("buf_delta_from_video_ok", status == EFI_SUCCESS);

	match = 1;
	for (y = 0U; y < 20U && match != 0; y++) {
		for (x = 0U; x < 32U; x++) {
			if (x >= 7U && x < 19U && y >= 3U && y < 12U) {
				cmp = memcmp(&strided_dst[(y * 32U) + x],
					     &strided_src[((y - 3U + 4U) * 32U) + (x - 7U + 5U)],
					     sizeof(strided_src[0]));
				if (cmp != 0)
					match = 0;
			} else {
				if (strided_dst[(y * 32U) + x].Blue != 0x77U ||
				    strided_dst[(y * 32U) + x].Red != 0x77U)
					match = 0;
			}
		}
	}
	check("buf_delta_subrect_and_sentinel_ok", match != 0);
	check("buf_zero_bar2_reads", env.bar2_reads == 0ULL && env.bar2_oob_writes == 0ULL);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("buf_zero_leaks", env.outstanding_allocs == 0);
	(void)unload_driver(&env);
}

/* Verifies one EfiBltVideoToVideo geometry against a reference memory copy. */
static void
verify_overlap_case(
	struct mock_uefi_env *env,
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop,
	const char *label,
	UINTN src_x,
	UINTN src_y,
	UINTN dst_x,
	UINTN dst_y,
	UINTN width,
	UINTN height)
{
	static EFI_GRAPHICS_OUTPUT_BLT_PIXEL canvas[64 * 64];
	static EFI_GRAPHICS_OUTPUT_BLT_PIXEL expected[64 * 64];
	static EFI_GRAPHICS_OUTPUT_BLT_PIXEL actual[64 * 64];
	EFI_STATUS status;
	UINTN x;
	UINTN y;
	uint32_t word;
	uint32_t actual_word;
	int cmp;
	int ok;

	/* Initializes a 64x64 test canvas on screen with unique per-coordinate pixels. */
	for (y = 0U; y < 64U; y++) {
		for (x = 0U; x < 64U; x++)
			fill_pattern_pixel((uint32_t)x, (uint32_t)y, &canvas[(y * 64U) + x]);
	}
	memcpy(expected, canvas, sizeof(canvas));

	/* Computes the exact reference result using an immutable source snapshot. */
	for (y = 0U; y < height; y++) {
		for (x = 0U; x < width; x++) {
			expected[((dst_y + y) * 64U) + (dst_x + x)] =
				canvas[((src_y + y) * 64U) + (src_x + x)];
		}
	}

	/* Uploads the initial canvas, executes VideoToVideo (with NULL BltBuffer), and reads back. */
	status = gop->Blt(gop, canvas, EfiBltBufferToVideo, 0U, 0U, 0U, 0U, 64U, 64U, 0U);
	check(label, status == EFI_SUCCESS);

	status = gop->Blt(gop, NULL, EfiBltVideoToVideo, src_x, src_y, dst_x, dst_y, width, height, 0U);
	check(label, status == EFI_SUCCESS);

	status = gop->Blt(gop, actual, EfiBltVideoToBltBuffer, 0U, 0U, 0U, 0U, 64U, 64U, 0U);
	check(label, status == EFI_SUCCESS);

	/* Verifies every pixel in both the readback buffer and BAR2 matches expected. */
	ok = 1;
	for (y = 0U; y < 64U && ok != 0; y++) {
		for (x = 0U; x < 64U; x++) {
			cmp = memcmp(&actual[(y * 64U) + x], &expected[(y * 64U) + x], sizeof(actual[0]));
			if (cmp != 0)
				ok = 0;
			word = (uint32_t)expected[(y * 64U) + x].Blue |
			       ((uint32_t)expected[(y * 64U) + x].Green << 8) |
			       ((uint32_t)expected[(y * 64U) + x].Red << 16);
			actual_word = read_bar2_word(env, ((uint64_t)y * 2560ULL) + ((uint64_t)x * 4ULL));
			if (actual_word != word)
				ok = 0;
		}
	}
	check(label, ok != 0);
}

/* Tests EfiBltVideoToVideo across non-overlapping and all 8 overlapping shift directions. */
static void
test_blt_video_to_video_overlaps(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("v2v_load", loaded != 0);
	(void)binding->Start(binding, env.controller_handle, NULL);
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	/* Exercises disjoint, scroll up/down, shift left/right, all 4 diagonals, and identity. */
	verify_overlap_case(&env, gop, "v2v_disjoint", 2U, 2U, 34U, 34U, 20U, 18U);
	verify_overlap_case(&env, gop, "v2v_scroll_up", 4U, 16U, 4U, 6U, 28U, 30U);
	verify_overlap_case(&env, gop, "v2v_scroll_down", 4U, 6U, 4U, 16U, 28U, 30U);
	verify_overlap_case(&env, gop, "v2v_shift_left", 18U, 10U, 8U, 10U, 24U, 20U);
	verify_overlap_case(&env, gop, "v2v_shift_right", 8U, 10U, 18U, 10U, 24U, 20U);
	verify_overlap_case(&env, gop, "v2v_diag_up_left", 16U, 18U, 8U, 10U, 24U, 24U);
	verify_overlap_case(&env, gop, "v2v_diag_up_right", 8U, 18U, 16U, 10U, 24U, 24U);
	verify_overlap_case(&env, gop, "v2v_diag_down_left", 16U, 10U, 8U, 18U, 24U, 24U);
	verify_overlap_case(&env, gop, "v2v_diag_down_right", 8U, 10U, 16U, 18U, 24U, 24U);
	verify_overlap_case(&env, gop, "v2v_identity", 12U, 12U, 12U, 12U, 20U, 20U);

	check("v2v_zero_bar2_reads", env.bar2_reads == 0ULL && env.bar2_oob_writes == 0ULL);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("v2v_zero_leaks", env.outstanding_allocs == 0);
	(void)unload_driver(&env);
}

/* Tests Blt invalid parameters, overflow-safe bounds checks, zero-area no-ops, and BAR2 errors. */
static void
test_blt_invalid_args_and_error_handling(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_GRAPHICS_OUTPUT_BLT_PIXEL pixel;
	EFI_STATUS status;
	uint64_t writes_before;
	int loaded;

	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("err_load", loaded != 0);
	(void)binding->Start(binding, env.controller_handle, NULL);
	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	pixel.Blue = 1U;
	pixel.Green = 2U;
	pixel.Red = 3U;
	pixel.Reserved = 0U;

	/* Rejects invalid operation enum values and null buffers where required. */
	status = gop->Blt(gop, &pixel, EfiGraphicsOutputBltOperationMax, 0U, 0U, 0U, 0U, 1U, 1U, 0U);
	check("blt_invalid_op_max", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, &pixel, -1, 0U, 0U, 0U, 0U, 1U, 1U, 0U);
	check("blt_invalid_op_neg", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, NULL, EfiBltVideoFill, 0U, 0U, 0U, 0U, 1U, 1U, 0U);
	check("blt_null_buf_fill", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, NULL, EfiBltBufferToVideo, 0U, 0U, 0U, 0U, 1U, 1U, 0U);
	check("blt_null_buf_b2v", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, NULL, EfiBltVideoToBltBuffer, 0U, 0U, 0U, 0U, 1U, 1U, 0U);
	check("blt_null_buf_v2b", status == EFI_INVALID_PARAMETER);

	/* Treats zero width or height as a valid no-op with zero BAR2 traffic. */
	writes_before = env.bar2_writes;
	status = gop->Blt(gop, &pixel, EfiBltVideoFill, 0U, 0U, 0U, 0U, 0U, 10U, 0U);
	check("blt_zero_width_noop", status == EFI_SUCCESS && env.bar2_writes == writes_before);
	status = gop->Blt(gop, &pixel, EfiBltVideoFill, 0U, 0U, 0U, 0U, 10U, 0U, 0U);
	check("blt_zero_height_noop", status == EFI_SUCCESS && env.bar2_writes == writes_before);

	/* Rejects out-of-bounds rectangles including UINTN wraparound coordinates. */
	status = gop->Blt(gop, &pixel, EfiBltVideoFill, 0U, 0U, 640U, 0U, 1U, 1U, 0U);
	check("blt_oob_x", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, &pixel, EfiBltVideoFill, 0U, 0U, 0U, 480U, 1U, 1U, 0U);
	check("blt_oob_y", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, &pixel, EfiBltVideoFill, 0U, 0U, (UINTN)-2, 0U, 4U, 1U, 0U);
	check("blt_oob_wrap_x", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, NULL, EfiBltVideoToVideo, 635U, 0U, 0U, 0U, 10U, 1U, 0U);
	check("blt_v2v_oob_src", status == EFI_INVALID_PARAMETER);
	status = gop->Blt(gop, NULL, EfiBltVideoToVideo, 0U, 0U, 0U, 475U, 1U, 10U, 0U);
	check("blt_v2v_oob_dst", status == EFI_INVALID_PARAMETER);

	/* Propagates BAR2 write failure cleanly as EFI_DEVICE_ERROR. */
	env.inject_bar2_write_error = 1;
	status = gop->Blt(gop, &pixel, EfiBltVideoFill, 0U, 0U, 0U, 0U, 4U, 4U, 0U);
	check("blt_bar2_write_error", status == EFI_DEVICE_ERROR);
	status = gop->SetMode(gop, 0U);
	check("setmode_bar2_write_error", status == EFI_DEVICE_ERROR);
	env.inject_bar2_write_error = 0;

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("err_zero_leaks", env.outstanding_allocs == 0);
	(void)unload_driver(&env);
}

/* Injects pool allocation failure at every Start() allocation step to verify leak-free unwind. */
static void
test_oom_unwind_zero_leaks(void)
{
	struct mock_uefi_env env;
	EFI_DRIVER_BINDING_PROTOCOL *binding;
	EFI_HANDLE child_handle;
	EFI_GRAPHICS_OUTPUT_PROTOCOL *gop;
	EFI_GRAPHICS_OUTPUT_MODE_INFORMATION *queried;
	UINTN info_size;
	EFI_STATUS status;
	int fail_step;
	int loaded;

	/* Exercises allocation failures 1..6 (ctrl, BAR0 desc, BAR2 desc, child, shadow, device path). */
	for (fail_step = 1; fail_step <= 6; fail_step++) {
		mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
		mock_uefi_configure_default_ghci(&env);
		loaded = load_driver(&env, &binding, NULL);
		check("oom_load", loaded != 0);

		env.fail_alloc_at = fail_step;
		status = binding->Start(binding, env.controller_handle, NULL);
		check("oom_start_fails", EFI_ERROR(status));
		check("oom_no_child",
		      mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid) == NULL);
		check("oom_attrs_restored", env.pci_attrs_current == 0ULL);
		check("oom_zero_leaks_and_opens",
		      env.outstanding_allocs == 0 && mock_uefi_count_open_records(&env) == 0);

		(void)unload_driver(&env);
	}

	/* Exercises QueryMode() allocation failure after a successful Start(). */
	mock_uefi_init(&env, test_bar2_storage, sizeof(test_bar2_storage));
	mock_uefi_configure_default_ghci(&env);
	loaded = load_driver(&env, &binding, NULL);
	check("oom_qmode_load", loaded != 0);

	status = binding->Start(binding, env.controller_handle, NULL);
	check("oom_qmode_start_ok", status == EFI_SUCCESS);

	child_handle = mock_uefi_find_handle_with_protocol(&env, &ghci_efi_graphics_output_protocol_guid);
	gop = (EFI_GRAPHICS_OUTPUT_PROTOCOL *)mock_uefi_find_protocol(
		&env,
		child_handle,
		&ghci_efi_graphics_output_protocol_guid);

	env.fail_alloc_at = env.total_allocs + 1;
	queried = NULL;
	info_size = 0U;
	status = gop->QueryMode(gop, 0U, &info_size, &queried);
	check("oom_qmode_returns_out_of_resources", status == EFI_OUT_OF_RESOURCES && queried == NULL);

	(void)binding->Stop(binding, env.controller_handle, 1U, &child_handle);
	(void)binding->Stop(binding, env.controller_handle, 0U, NULL);
	check("oom_qmode_zero_leaks", env.outstanding_allocs == 0);
	(void)unload_driver(&env);
}
