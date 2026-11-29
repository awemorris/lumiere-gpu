/*
 * Lumiere GPU — WDDM 2.x PnP & Power Management
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_kmd.h"
#include "ghci_hw.h"

#ifdef _KERNEL_MODE

NTSTATUS
GhciDdiSetPowerState(
	_In_ PVOID MiniportDeviceContext,
	_In_ ULONG DeviceUid,
	_In_ DEVICE_POWER_STATE DevicePowerState,
	_In_ POWER_ACTION ActionType)
{
	GHCI_ADAPTER *a = (GHCI_ADAPTER *)MiniportDeviceContext;
	UNREFERENCED_PARAMETER(DeviceUid);
	UNREFERENCED_PARAMETER(ActionType);

	if (!a || !a->mmio_base)
		return STATUS_INVALID_PARAMETER;

	if (DevicePowerState == PowerDeviceD3) {
		uint32_t spin;
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, GHCI_CTRL_HALT);
		for (spin = 0; spin < 100000u; spin++) {
			uint32_t st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
			if (st & GHCI_STATUS_HALTED)
				break;
			GHCI_UDELAY(10);
		}
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
	} else if (DevicePowerState == PowerDeviceD0) {
		uint32_t magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
		uint32_t st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if (magic == GHCI_MAGIC_VALUE && (st & GHCI_STATUS_RUNNING) == 0)
			return ghci_hw_reset_and_reinit(a);
	}

	return STATUS_SUCCESS;
}

#else

NTSTATUS
ghci_pnp_set_power_state(GHCI_ADAPTER *a, uint32_t d_state)
{
	if (!a || !a->mmio_base)
		return STATUS_INVALID_PARAMETER;
	if (d_state == 3u) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, GHCI_CTRL_HALT);
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
	} else if (d_state == 0u) {
		uint32_t st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((st & GHCI_STATUS_RUNNING) == 0)
			return ghci_hw_reset_and_reinit(a);
	}
	return STATUS_SUCCESS;
}

#endif /* _KERNEL_MODE */
