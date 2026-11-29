/*
 * Lumiere GPU — Host Mock dxgkrnl Environment
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "mock_dxgkrnl.h"
#include <stdlib.h>
#include <string.h>

static int
mock_alloc_dma(GHCI_ADAPTER *a, uint32_t bytes, uint32_t align,
	       uint64_t max_pa, GHCI_DMA_BUF *out)
{
	void *p = NULL;
	(void)a;
	(void)max_pa;
	if (align < sizeof(void *))
		align = sizeof(void *);
	if (posix_memalign(&p, align, bytes) != 0 || !p)
		return -1;
	memset(p, 0, bytes);
	out->cpu_va = p;
	out->dma_pa = (uint64_t)(uintptr_t)p;
	out->size_bytes = bytes;
	return 0;
}

static void
mock_free_dma(GHCI_ADAPTER *a, GHCI_DMA_BUF *buf)
{
	(void)a;
	if (buf && buf->cpu_va) {
		free(buf->cpu_va);
		memset(buf, 0, sizeof(*buf));
	}
}

static void
mock_notify_dma_completed(GHCI_ADAPTER *a, uint32_t node, uint64_t fence_id)
{
	MockDxgkrnl *m = (MockDxgkrnl *)((uint8_t *)a - offsetof(MockDxgkrnl, adapter));
	if (node < 4u && fence_id > m->completed_fences[node])
		m->completed_fences[node] = fence_id;
	m->dma_completed_events++;
}

static void
mock_notify_vsync(GHCI_ADAPTER *a, uint32_t display_id)
{
	MockDxgkrnl *m = (MockDxgkrnl *)((uint8_t *)a - offsetof(MockDxgkrnl, adapter));
	(void)display_id;
	m->vsync_events++;
}

int
mock_dxgkrnl_init(MockDxgkrnl *m, const MockGhciHwConfig *cfg)
{
	NTSTATUS st;

	memset(m, 0, sizeof(*m));
	mock_ghci_hw_init(&m->hw, cfg);
	mock_ghci_hw_bind(&m->hw);

	m->adapter.mmio_base = (volatile void *)m->hw.regs;
	m->adapter.mmio_bytes = sizeof(m->hw.regs);
	m->adapter.alloc_dma_fn = mock_alloc_dma;
	m->adapter.free_dma_fn = mock_free_dma;
	m->adapter.notify_dma_completed_fn = mock_notify_dma_completed;
	m->adapter.notify_vsync_fn = mock_notify_vsync;

	st = ghci_hw_init(&m->adapter);
	return NT_SUCCESS(st) ? 0 : -1;
}

void
mock_dxgkrnl_fini(MockDxgkrnl *m)
{
	ghci_hw_fini(&m->adapter);
	mock_ghci_hw_bind(NULL);
}
