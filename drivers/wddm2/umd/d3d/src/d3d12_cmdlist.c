/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 command list to GHCI packet encoder.
 */

#include "ghci_d3d12_device.h"

#include <stdlib.h>

/*
 * Creates a D3D12 command list backed by a GHCI packet writer buffer.
 */
int
ghci_d3d12_cmdlist_create(
	GhciD3d12Device *dev,
	uint32_t capacity_dwords,
	GhciD3d12CmdList **out_cl)
{
	GhciD3d12CmdList *cl;

	/* Rejects invalid device handles or undersized command buffers. */
	if (dev == NULL || out_cl == NULL || capacity_dwords < 16u)
		return -1;

	/* Allocates the command list tracking struct. */
	cl = (GhciD3d12CmdList *)calloc(1, sizeof(*cl));
	if (cl == NULL)
		return -1;

	/* Allocates the backing dword command buffer. */
	cl->storage = (uint32_t *)calloc(capacity_dwords, sizeof(uint32_t));
	if (cl->storage == NULL) {
		free(cl);
		return -1;
	}

	/* Initializes the packet writer over the backing storage. */
	cl->device = dev;
	cl->capacity_dwords = capacity_dwords;
	ghci_pkt_writer_init(&cl->writer, cl->storage, capacity_dwords);
	*out_cl = cl;

	/* Succeeded: command list ready for recording. */
	return 0;
}

/*
 * Frees a D3D12 command list and its backing dword storage.
 */
void
ghci_d3d12_cmdlist_destroy(
	GhciD3d12CmdList *cl)
{
	/* Ignores a null command list pointer. */
	if (cl == NULL)
		return;

	free(cl->storage);
	free(cl);
}

/*
 * Encodes a non-indexed instanced draw into the command list as CMD_DRAW.
 */
int
ghci_d3d12_cmdlist_draw_instanced(
	GhciD3d12CmdList *cl,
	uint32_t vtx_count,
	uint32_t inst_count,
	uint32_t start_vtx,
	uint32_t start_inst)
{
	GhciCmdDraw *p;

	/* Rejects null or already-closed command lists. */
	if (cl == NULL || cl->closed)
		return -1;

	/* Reserves a CMD_DRAW packet in the command buffer. */
	p = (GhciCmdDraw *)ghci_pkt_alloc(&cl->writer, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the draw geometry parameters. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW, sizeof(*p) / 4u, 0);
	p->vertex_count = vtx_count;
	p->instance_count = inst_count;
	p->first_vertex = start_vtx;
	p->first_instance = start_inst;

	/* Succeeded: draw packet recorded. */
	return 0;
}

/*
 * Encodes a compute thread-group dispatch into the command list as CMD_DISPATCH.
 */
int
ghci_d3d12_cmdlist_dispatch(
	GhciD3d12CmdList *cl,
	uint32_t x,
	uint32_t y,
	uint32_t z)
{
	GhciCmdDispatch *p;

	/* Rejects null or already-closed command lists. */
	if (cl == NULL || cl->closed)
		return -1;

	/* Reserves a CMD_DISPATCH packet in the command buffer. */
	p = (GhciCmdDispatch *)ghci_pkt_alloc(&cl->writer, sizeof(*p) / 4u);
	if (p == NULL)
		return -1;

	/* Populates the 3D workgroup dispatch dimensions. */
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH, sizeof(*p) / 4u, 0);
	p->group_count_x = x;
	p->group_count_y = y;
	p->group_count_z = z;

	/* Succeeded: dispatch packet recorded. */
	return 0;
}

/*
 * Closes a D3D12 command list so no further packets may be recorded.
 */
int
ghci_d3d12_cmdlist_close(
	GhciD3d12CmdList *cl)
{
	/* Rejects null or already-closed command lists. */
	if (cl == NULL || cl->closed)
		return -1;

	cl->closed = 1;

	/* Succeeded: command list closed. */
	return 0;
}
