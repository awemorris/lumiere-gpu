/*
 * Lumiere GPU — WDDM 2.x KMD DriverEntry & DXGKDDI Dispatch Table
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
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

static NTSTATUS
GhciDdiAddDevice(
	_In_ PDEVICE_OBJECT PhysicalDeviceObject,
	_Outptr_ PVOID *MiniportDeviceContext)
{
	GHCI_ADAPTER *a;
	UNREFERENCED_PARAMETER(PhysicalDeviceObject);

	a = (GHCI_ADAPTER *)ghci_kalloc(sizeof(*a));
	if (!a)
		return STATUS_NO_MEMORY;
	*MiniportDeviceContext = a;
	return STATUS_SUCCESS;
}

static NTSTATUS
GhciDdiRemoveDevice(_In_ PVOID MiniportDeviceContext)
{
	GHCI_ADAPTER *a = (GHCI_ADAPTER *)MiniportDeviceContext;
	if (a) {
		ghci_hw_fini(a);
		ghci_kfree(a);
	}
	return STATUS_SUCCESS;
}

static NTSTATUS
GhciDdiStartDevice(
	_In_ PVOID MiniportDeviceContext,
	_In_ PDXGK_START_INFO DxgkStartInfo,
	_In_ PDXGKRNL_INTERFACE DxgkInterface,
	_Out_ PULONG NumberOfVideoPresentSources,
	_Out_ PULONG NumberOfChildren)
{
	GHCI_ADAPTER *a = (GHCI_ADAPTER *)MiniportDeviceContext;
	NTSTATUS st;
	UNREFERENCED_PARAMETER(DxgkStartInfo);
	UNREFERENCED_PARAMETER(DxgkInterface);

	st = ghci_hw_init(a);
	if (!NT_SUCCESS(st))
		return st;

	*NumberOfVideoPresentSources = a->cap_disp ? a->disp->display_count : 0;
	*NumberOfChildren = a->cap_disp ? a->disp->display_count : 0;
	return STATUS_SUCCESS;
}

static NTSTATUS
GhciDdiStopDevice(_In_ PVOID MiniportDeviceContext)
{
	GHCI_ADAPTER *a = (GHCI_ADAPTER *)MiniportDeviceContext;
	ghci_hw_fini(a);
	return STATUS_SUCCESS;
}

static VOID
GhciDdiUnload(VOID)
{
}

NTSTATUS
DriverEntry(
	_In_ PDRIVER_OBJECT DriverObject,
	_In_ PUNICODE_STRING RegistryPath)
{
	DRIVER_INITIALIZATION_DATA initData;

	RtlZeroMemory(&initData, sizeof(initData));
	initData.Version = DXGKDDI_INTERFACE_VERSION_WDDM2_0;
	initData.DxgkDdiAddDevice = GhciDdiAddDevice;
	initData.DxgkDdiStartDevice = GhciDdiStartDevice;
	initData.DxgkDdiStopDevice = GhciDdiStopDevice;
	initData.DxgkDdiRemoveDevice = GhciDdiRemoveDevice;
	initData.DxgkDdiSetPowerState = GhciDdiSetPowerState;
	initData.DxgkDdiUnload = GhciDdiUnload;

	return DxgkInitialize(DriverObject, RegistryPath, &initData);
}

#else

/* Host-build stub symbol so driver_entry.c can be syntax-checked */
int ghci_kmd_driver_entry_version(void)
{
	return 200;
}

#endif /* _KERNEL_MODE */
