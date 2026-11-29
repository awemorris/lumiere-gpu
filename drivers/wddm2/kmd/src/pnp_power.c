/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * WDDM 2.x PnP and power management transitions.
 */

#include "ghci_kmd.h"
#include "ghci_hw.h"

#ifdef _KERNEL_MODE

/*
 * Transitions the GHCI adapter between D0 and D3 power states.
 */
NTSTATUS
GhciDdiSetPowerState(
	_In_ PVOID MiniportDeviceContext,
	_In_ ULONG DeviceUid,
	_In_ DEVICE_POWER_STATE DevicePowerState,
	_In_ POWER_ACTION ActionType)
{
	GHCI_ADAPTER *a;
	uint32_t spin;
	uint32_t st;
	uint32_t magic;
	NTSTATUS status;

	a = (GHCI_ADAPTER *)MiniportDeviceContext;
	UNREFERENCED_PARAMETER(DeviceUid);
	UNREFERENCED_PARAMETER(ActionType);

	/* Rejects transitions on adapters without a mapped MMIO window. */
	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Halts the command processor and masks interrupts on D3 entry. */
	if (DevicePowerState == PowerDeviceD3) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, GHCI_CTRL_HALT);

		/* Waits for the hardware to report the halted state. */
		for (spin = 0; spin < 100000u; spin++) {
			st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
			if ((st & GHCI_STATUS_HALTED) != 0)
				break;

			GHCI_UDELAY(10);
		}

		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
	} else if (DevicePowerState == PowerDeviceD0) {
		/* Reinitializes the hardware if returning to D0 from a stopped state. */
		magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
		st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if (magic == GHCI_MAGIC_VALUE && (st & GHCI_STATUS_RUNNING) == 0) {
			status = ghci_hw_reset_and_reinit(a);
			if (!NT_SUCCESS(status))
				return status;
		}
	}

	/* Succeeded: power state transition complete. */
	return STATUS_SUCCESS;
}

#else

/*
 * Transitions the GHCI adapter between D0 and D3 in host-test builds.
 */
NTSTATUS
ghci_pnp_set_power_state(
	GHCI_ADAPTER *a,
	uint32_t d_state)
{
	uint32_t st;
	NTSTATUS status;

	/* Rejects transitions on adapters without a mapped MMIO window. */
	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	/* Halts the command processor on D3 or reinitializes on D0. */
	if (d_state == 3u) {
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, GHCI_CTRL_HALT);
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
	} else if (d_state == 0u) {
		st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
		if ((st & GHCI_STATUS_RUNNING) == 0) {
			status = ghci_hw_reset_and_reinit(a);
			if (!NT_SUCCESS(status))
				return status;
		}
	}

	/* Succeeded: power state transition complete. */
	return STATUS_SUCCESS;
}

#endif /* _KERNEL_MODE */
