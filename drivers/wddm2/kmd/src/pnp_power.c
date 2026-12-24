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
#include "ghci_disp.h"
#include "ghci_ring.h"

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
	uint64_t start_us;
	uint32_t st;
	uint32_t magic;
	NTSTATUS status;

	a = (GHCI_ADAPTER *)MiniportDeviceContext;
	UNREFERENCED_PARAMETER(DeviceUid);
	UNREFERENCED_PARAMETER(ActionType);

	/* Rejects transitions on adapters without a mapped MMIO window. */
	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	/* W-33: Disable displays, drain work, preserve CTRL bits on HALT, then mask IRQs. */
	if (DevicePowerState == PowerDeviceD3) {
		uint32_t ctrl;

		if (a->hw_running && !a->device_faulted && !a->reset_required) {
			ghci_disp_disable_all(a);
			(void)ghci_ring_emit_fence_and_wait_ms(a, 200u, NULL);
		}
		ctrl = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CTRL);
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, ctrl | GHCI_CTRL_HALT);

		/* Waits at PASSIVE_LEVEL with real-time sleep polling (W-48, W-54, W-61). */
		start_us = ghci_monotonic_us();
		for (;;) {
			st = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_STATUS);
			if ((st & GHCI_STATUS_HALTED) != 0)
				break;
			if (ghci_monotonic_us() - start_us >= 1000000ULL)
				break;
			GHCI_SLEEP_US(1000u);
		}

		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
	} else if (DevicePowerState == PowerDeviceD0) {
		/* W-33 (§15.2): Unconditionally reset and reinitialize on D0 resume. */
		magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
		if (magic == GHCI_MAGIC_VALUE) {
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
	NTSTATUS status;

	/* Rejects transitions on adapters without a mapped MMIO window. */
	if (a == NULL || a->mmio_base == NULL)
		return STATUS_INVALID_PARAMETER;

	/* W-33: Disable displays, preserve CTRL bits on HALT, and unconditionally reinit on D0. */
	if (d_state == 3u) {
		uint32_t ctrl;

		if (a->hw_running && !a->device_faulted && !a->reset_required) {
			ghci_disp_disable_all(a);
			(void)ghci_ring_emit_fence_and_wait_ms(a, 200u, NULL);
		}
		ctrl = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_CTRL);
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_CTRL, ctrl | GHCI_CTRL_HALT);
		GHCI_MMIO_WRITE32(a->mmio_base, GHCI_REG_IRQ_ENABLE, 0);
	} else if (d_state == 0u) {
		uint32_t magic = GHCI_MMIO_READ32(a->mmio_base, GHCI_REG_MAGIC);
		if (magic == GHCI_MAGIC_VALUE) {
			status = ghci_hw_reset_and_reinit(a);
			if (!NT_SUCCESS(status))
				return status;
		}
	}

	/* Succeeded: power state transition complete. */
	return STATUS_SUCCESS;
}

#endif /* _KERNEL_MODE */
