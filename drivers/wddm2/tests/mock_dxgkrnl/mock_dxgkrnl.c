/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Host mock dxgkrnl environment.
 */

#include "mock_dxgkrnl.h"

#include <stdlib.h>
#include <string.h>

static int mock_alloc_dma(GHCI_ADAPTER *a, uint32_t bytes, uint32_t align, uint64_t max_pa, GHCI_DMA_BUF *out);
static void mock_free_dma(GHCI_ADAPTER *a, GHCI_DMA_BUF *buf);
static void mock_notify_dma_completed(GHCI_ADAPTER *a, uint32_t node, uint64_t fence_id);
static void mock_notify_vsync(GHCI_ADAPTER *a, uint32_t display_id);

/*
 * Initializes the mock hardware, binds MMIO hooks, and starts the KMD adapter.
 */
int
mock_dxgkrnl_init(
	MockDxgkrnl *m,
	const MockGhciHwConfig *cfg)
{
	NTSTATUS st;

	/* Resets the mock environment and binds the simulated MMIO target. */
	memset(m, 0, sizeof(*m));
	mock_ghci_hw_init(&m->hw, cfg);
	mock_ghci_hw_bind(&m->hw);

	/* Wires the adapter callbacks to the host mock allocator and hooks. */
	m->adapter.mmio_base = (volatile void *)m->hw.regs;
	m->adapter.mmio_bytes = sizeof(m->hw.regs);
	m->adapter.alloc_dma_fn = mock_alloc_dma;
	m->adapter.free_dma_fn = mock_free_dma;
	m->adapter.notify_dma_completed_fn = mock_notify_dma_completed;
	m->adapter.notify_vsync_fn = mock_notify_vsync;

	/* Runs KMD hardware initialization against the simulated device. */
	st = ghci_hw_init(&m->adapter);
	if (!NT_SUCCESS(st))
		return -1;

	/* Succeeded: mock dxgkrnl and adapter initialized. */
	return 0;
}

/*
 * Tears down the KMD adapter and unbinds the mock MMIO target.
 */
void
mock_dxgkrnl_fini(
	MockDxgkrnl *m)
{
	ghci_hw_fini(&m->adapter);
	mock_ghci_hw_bind(NULL);
}

/* Allocates zeroed aligned host memory for mock DMA buffers. */
static int
mock_alloc_dma(
	GHCI_ADAPTER *a,
	uint32_t bytes,
	uint32_t align,
	uint64_t max_pa,
	GHCI_DMA_BUF *out)
{
	MockDxgkrnl *m;
	void *p;
	int rc;

	p = NULL;
	m = (MockDxgkrnl *)((uint8_t *)a - offsetof(MockDxgkrnl, adapter));

	/* W-25: verify every host DMA allocation passes a valid effective_host_limit. */
	if (a != NULL && a->effective_host_limit != 0 &&
	    (max_pa == 0 || max_pa > a->effective_host_limit)) {
		m->alloc_max_pa_violations++;
		return -1;
	}

	/* Ensures alignment meets posix_memalign's sizeof(void *) minimum. */
	if (align < sizeof(void *))
		align = sizeof(void *);

	rc = posix_memalign(&p, align, bytes);
	if (rc != 0 || p == NULL)
		return -1;

	memset(p, 0, bytes);
	out->cpu_va = p;
	out->dma_pa = (uint64_t)(uintptr_t)p;
	out->size_bytes = bytes;
	out->is_vram = 0u;
	m->alloc_count++;

	/* Succeeded: host-backed DMA buffer allocated. */
	return 0;
}

/* Frees a mock DMA buffer allocated by mock_alloc_dma. */
static void
mock_free_dma(
	GHCI_ADAPTER *a,
	GHCI_DMA_BUF *buf)
{
	MockDxgkrnl *m;

	/* Frees the host heap block and clears the descriptor. */
	if (buf != NULL && buf->cpu_va != NULL) {
		free(buf->cpu_va);
		memset(buf, 0, sizeof(*buf));
		if (a != NULL) {
			m = (MockDxgkrnl *)((uint8_t *)a - offsetof(MockDxgkrnl, adapter));
			m->free_count++;
		}
	}
}

/* Records a completed submission fence notification from the KMD. */
static void
mock_notify_dma_completed(
	GHCI_ADAPTER *a,
	uint32_t node,
	uint64_t fence_id)
{
	MockDxgkrnl *m;

	m = (MockDxgkrnl *)((uint8_t *)a - offsetof(MockDxgkrnl, adapter));

	/* Updates the highest completed fence observed for the node. */
	if (node < 4u && fence_id > m->completed_fences[node])
		m->completed_fences[node] = fence_id;

	m->dma_completed_events++;
}

/* Increments the VSync event counter when notified by the KMD. */
static void
mock_notify_vsync(
	GHCI_ADAPTER *a,
	uint32_t display_id)
{
	MockDxgkrnl *m;

	m = (MockDxgkrnl *)((uint8_t *)a - offsetof(MockDxgkrnl, adapter));
	(void)display_id;

	m->vsync_events++;
}
