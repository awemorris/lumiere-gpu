/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * D3D12 pipeline state object and shader compilation.
 */

#include "ghci_d3d12_device.h"
#include "ghci_dxil_compiler.h"

#include <stdlib.h>
#include <string.h>

/*
 * Compiles vertex and pixel DXBC/DXIL shaders and builds a graphics PSO.
 */
int
ghci_d3d12_pso_create_graphics(
	GhciD3d12Device *dev,
	const void *vs_bytecode,
	size_t vs_bytes,
	const void *ps_bytecode,
	size_t ps_bytes,
	GhciD3d12PipelineState **out_pso)
{
	GhciD3d12PipelineState *pso;
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_bindings bindings;
	int rc;

	/* Rejects missing device, shader bytecode, or output PSO pointers. */
	if (dev == NULL || out_pso == NULL || vs_bytecode == NULL || ps_bytecode == NULL)
		return -1;

	/* Allocates the pipeline state object. */
	pso = (GhciD3d12PipelineState *)calloc(1, sizeof(*pso));
	if (pso == NULL)
		return -1;

	/* Compiles the vertex shader stage to GSI1 machine code. */
	memset(&opts, 0, sizeof(opts));
	opts.registers = 63u;
	memset(&bindings, 0, sizeof(bindings));
	rc = ghci_d3d_compile_shader(vs_bytecode, vs_bytes, &opts, &bindings, &pso->vs);
	if (rc != 0) {
		free(pso);
		return rc;
	}

	/* Compiles the pixel shader stage to GSI1 machine code. */
	rc = ghci_d3d_compile_shader(ps_bytecode, ps_bytes, &opts, &bindings, &pso->fs);
	if (rc != 0) {
		ghci_gsi1_program_free(pso->vs);
		free(pso);
		return rc;
	}

	/* Encodes the fixed-function rasterizer (1.0f = 16 in 4.4 fp line width)
	 * and shader resource limits. */
	uint32_t fs_regs = pso->fs->used_regs < 10u ? 10u : pso->fs->used_regs;
	pso->hw_pso.flags = GHCI_TOPOLOGY_TRIANGLE;
	pso->hw_pso.raster_state = GHCI_CULL_BACK | (16u << 6);
	pso->hw_pso.shader_resource_limits =
		((uint32_t)(pso->vs->used_regs & 0xFFu)) |
		(((uint32_t)(fs_regs & 0xFFu)) << 8) |
		(((uint32_t)(pso->vs->varying_count & 0xFFu)) << 24);

	*out_pso = pso;

	/* Succeeded: graphics pipeline state created. */
	return 0;
}

/*
 * Frees a D3D12 pipeline state object and its compiled GSI1 shader programs.
 */
void
ghci_d3d12_pso_destroy(
	GhciD3d12PipelineState *pso)
{
	/* Ignores a null PSO pointer. */
	if (pso == NULL)
		return;

	/* Releases each compiled shader program owned by the PSO. */
	if (pso->vs != NULL)
		ghci_gsi1_program_free(pso->vs);

	if (pso->fs != NULL)
		ghci_gsi1_program_free(pso->fs);

	if (pso->cs != NULL)
		ghci_gsi1_program_free(pso->cs);

	free(pso);
}
