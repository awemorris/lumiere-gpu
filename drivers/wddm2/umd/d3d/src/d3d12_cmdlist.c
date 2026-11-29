/*
 * Lumiere GPU — D3D12 Command List -> GHCI Packet Encoder
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_d3d12_device.h"
#include <stdlib.h>

int
ghci_d3d12_cmdlist_create(GhciD3d12Device *dev, uint32_t capacity_dwords,
			  GhciD3d12CmdList **out_cl)
{
	GhciD3d12CmdList *cl;

	if (!dev || !out_cl || capacity_dwords < 16u)
		return -1;
	cl = (GhciD3d12CmdList *)calloc(1, sizeof(*cl));
	if (!cl)
		return -1;
	cl->storage = (uint32_t *)calloc(capacity_dwords, sizeof(uint32_t));
	if (!cl->storage) {
		free(cl);
		return -1;
	}
	cl->device = dev;
	cl->capacity_dwords = capacity_dwords;
	ghci_pkt_writer_init(&cl->writer, cl->storage, capacity_dwords);
	*out_cl = cl;
	return 0;
}

void
ghci_d3d12_cmdlist_destroy(GhciD3d12CmdList *cl)
{
	if (!cl)
		return;
	free(cl->storage);
	free(cl);
}

int
ghci_d3d12_cmdlist_draw_instanced(GhciD3d12CmdList *cl, uint32_t vtx_count,
				  uint32_t inst_count, uint32_t start_vtx,
				  uint32_t start_inst)
{
	GhciCmdDraw *p;
	if (!cl || cl->closed)
		return -1;
	p = (GhciCmdDraw *)ghci_pkt_alloc(&cl->writer, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW, sizeof(*p) / 4u, 0);
	p->vertex_count = vtx_count;
	p->instance_count = inst_count;
	p->first_vertex = start_vtx;
	p->first_instance = start_inst;
	return 0;
}

int
ghci_d3d12_cmdlist_dispatch(GhciD3d12CmdList *cl, uint32_t x, uint32_t y, uint32_t z)
{
	GhciCmdDispatch *p;
	if (!cl || cl->closed)
		return -1;
	p = (GhciCmdDispatch *)ghci_pkt_alloc(&cl->writer, sizeof(*p) / 4u);
	if (!p)
		return -1;
	p->header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH, sizeof(*p) / 4u, 0);
	p->group_count_x = x;
	p->group_count_y = y;
	p->group_count_z = z;
	return 0;
}

int
ghci_d3d12_cmdlist_close(GhciD3d12CmdList *cl)
{
	if (!cl || cl->closed)
		return -1;
	cl->closed = 1;
	return 0;
}
