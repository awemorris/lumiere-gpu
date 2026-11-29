/*
 * Lumiere GPU — D3D12 Pipeline State Object & Shader Compilation
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_d3d12_device.h"
#include "ghci_dxil_compiler.h"
#include <stdlib.h>
#include <string.h>

int
ghci_d3d12_pso_create_graphics(GhciD3d12Device *dev,
			       const void *vs_bytecode, size_t vs_bytes,
			       const void *ps_bytecode, size_t ps_bytes,
			       GhciD3d12PipelineState **out_pso)
{
	GhciD3d12PipelineState *pso;
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_bindings bindings;
	int rc;

	if (!dev || !out_pso || !vs_bytecode || !ps_bytecode)
		return -1;

	pso = (GhciD3d12PipelineState *)calloc(1, sizeof(*pso));
	if (!pso)
		return -1;

	memset(&opts, 0, sizeof(opts));
	opts.registers = 63u;
	memset(&bindings, 0, sizeof(bindings));

	rc = ghci_d3d_compile_shader(vs_bytecode, vs_bytes, &opts, &bindings, &pso->vs);
	if (rc != 0) {
		free(pso);
		return rc;
	}

	rc = ghci_d3d_compile_shader(ps_bytecode, ps_bytes, &opts, &bindings, &pso->fs);
	if (rc != 0) {
		ghci_gsi1_program_free(pso->vs);
		free(pso);
		return rc;
	}

	pso->hw_pso.flags = GHCI_TOPOLOGY_TRIANGLE;
	pso->hw_pso.raster_state = GHCI_CULL_BACK;
	pso->hw_pso.shader_resource_limits =
		((uint32_t)(pso->vs->used_regs & 0xFFu)) |
		(((uint32_t)(pso->fs->used_regs & 0xFFu)) << 8) |
		(((uint32_t)(pso->fs->varying_count & 0xFFu)) << 24);

	*out_pso = pso;
	return 0;
}

void
ghci_d3d12_pso_destroy(GhciD3d12PipelineState *pso)
{
	if (!pso)
		return;
	if (pso->vs)
		ghci_gsi1_program_free(pso->vs);
	if (pso->fs)
		ghci_gsi1_program_free(pso->fs);
	if (pso->cs)
		ghci_gsi1_program_free(pso->cs);
	free(pso);
}
