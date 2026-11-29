/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x KMD DriverEntry and DXGKDDI dispatch table.
 */

#include "ghci_kmd.h"
#include "ghci_hw.h"
#include "ghci_sched.h"
#include "ghci_vidmm.h"
#include "ghci_disp.h"

#ifdef _KERNEL_MODE

extern NTSTATUS GhciDdiSetPowerState(
	_In_ PVOID MiniportDeviceContext,
	_In_ ULONG DeviceUid,
	_In_ DEVICE_POWER_STATE DevicePowerState,
	_In_ POWER_ACTION ActionType);

static NTSTATUS GhciDdiAddDevice(_In_ PDEVICE_OBJECT PhysicalDeviceObject, _Outptr_ PVOID *MiniportDeviceContext);
static NTSTATUS GhciDdiRemoveDevice(_In_ PVOID MiniportDeviceContext);
static NTSTATUS GhciDdiStartDevice(_In_ PVOID MiniportDeviceContext, _In_ PDXGK_START_INFO DxgkStartInfo, _In_ PDXGKRNL_INTERFACE DxgkInterface, _Out_ PULONG NumberOfVideoPresentSources, _Out_ PULONG NumberOfChildren);
static NTSTATUS GhciDdiStopDevice(_In_ PVOID MiniportDeviceContext);
static VOID GhciDdiUnload(VOID);

/*
 * Registers the GHCI WDDM 2.0 DXGKDDI callbacks with dxgkrnl.
 */
NTSTATUS
DriverEntry(
	_In_ PDRIVER_OBJECT DriverObject,
	_In_ PUNICODE_STRING RegistryPath)
{
	DRIVER_INITIALIZATION_DATA initData;
	NTSTATUS status;

	/* Populates the WDDM 2.0 miniport callback table. */
	RtlZeroMemory(&initData, sizeof(initData));
	initData.Version = DXGKDDI_INTERFACE_VERSION_WDDM2_0;
	initData.DxgkDdiAddDevice = GhciDdiAddDevice;
	initData.DxgkDdiStartDevice = GhciDdiStartDevice;
	initData.DxgkDdiStopDevice = GhciDdiStopDevice;
	initData.DxgkDdiRemoveDevice = GhciDdiRemoveDevice;
	initData.DxgkDdiSetPowerState = GhciDdiSetPowerState;
	initData.DxgkDdiUnload = GhciDdiUnload;

	/* Hands driver initialization over to dxgkrnl. */
	status = DxgkInitialize(DriverObject, RegistryPath, &initData);
	if (!NT_SUCCESS(status))
		return status;

	/* Succeeded: WDDM2 miniport driver registered. */
	return STATUS_SUCCESS;
}

/* Allocates the per-adapter GHCI_ADAPTER context for a PnP device. */
static NTSTATUS
GhciDdiAddDevice(
	_In_ PDEVICE_OBJECT PhysicalDeviceObject,
	_Outptr_ PVOID *MiniportDeviceContext)
{
	GHCI_ADAPTER *a;

	UNREFERENCED_PARAMETER(PhysicalDeviceObject);

	/* Allocates zero-initialized adapter state. */
	a = (GHCI_ADAPTER *)ghci_kalloc(sizeof(*a));
	if (a == NULL)
		return STATUS_NO_MEMORY;

	*MiniportDeviceContext = a;

	/* Succeeded: adapter context published to dxgkrnl. */
	return STATUS_SUCCESS;
}

/* Tears down hardware state and frees the per-adapter context. */
static NTSTATUS
GhciDdiRemoveDevice(
	_In_ PVOID MiniportDeviceContext)
{
	GHCI_ADAPTER *a;

	a = (GHCI_ADAPTER *)MiniportDeviceContext;

	/* Releases hardware resources and frees the adapter context. */
	if (a != NULL) {
		ghci_hw_fini(a);
		ghci_kfree(a);
	}

	/* Succeeded: adapter context removed. */
	return STATUS_SUCCESS;
}

/* Initializes the GHCI hardware and reports display source/child counts. */
static NTSTATUS
GhciDdiStartDevice(
	_In_ PVOID MiniportDeviceContext,
	_In_ PDXGK_START_INFO DxgkStartInfo,
	_In_ PDXGKRNL_INTERFACE DxgkInterface,
	_Out_ PULONG NumberOfVideoPresentSources,
	_Out_ PULONG NumberOfChildren)
{
	GHCI_ADAPTER *a;
	NTSTATUS st;

	a = (GHCI_ADAPTER *)MiniportDeviceContext;
	UNREFERENCED_PARAMETER(DxgkStartInfo);
	UNREFERENCED_PARAMETER(DxgkInterface);

	/* Brings up the GHCI command ring, capabilities, and display state. */
	st = ghci_hw_init(a);
	if (!NT_SUCCESS(st))
		return st;

	/* Reports the number of active VidPn sources and children. */
	*NumberOfVideoPresentSources = 0;
	*NumberOfChildren = 0;
	if (a->cap_disp) {
		*NumberOfVideoPresentSources = a->disp->display_count;
		*NumberOfChildren = a->disp->display_count;
	}

	/* Succeeded: GHCI adapter started. */
	return STATUS_SUCCESS;
}

/* Stops the GHCI hardware in response to a PnP stop request. */
static NTSTATUS
GhciDdiStopDevice(
	_In_ PVOID MiniportDeviceContext)
{
	GHCI_ADAPTER *a;

	a = (GHCI_ADAPTER *)MiniportDeviceContext;

	/* Halts the device and releases runtime DMA allocations. */
	ghci_hw_fini(a);

	/* Succeeded: GHCI adapter stopped. */
	return STATUS_SUCCESS;
}

/* Handles driver unload notification from dxgkrnl. */
static VOID
GhciDdiUnload(VOID)
{
}

#else

/*
 * Returns the WDDM interface version for host-build syntax verification.
 */
int
ghci_kmd_driver_entry_version(void)
{
	/* Succeeded: reports WDDM 2.0 (200). */
	return 200;
}

#endif /* _KERNEL_MODE */
