/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXIL (SM6.x) validation, lowering entry point, and end-to-end D3D compiler.
 */

#include "ghci_dxil_compiler.h"
#include "drivers/gpu/compiler/optimize.h"
#include "drivers/gpu/compiler/spirv.h"

#include <errno.h>
#include <stdlib.h>
#include <string.h>

static enum drv_gpu_shader_stage dxil_kind_to_stage(uint32_t kind);

/*
 * Frees heap-allocated arrays inside a drv_gpu_shader_ir structure.
 */
void
ghci_dx_ir_free(
	struct drv_gpu_shader_ir *ir)
{
	if (ir == NULL)
		return;

	free(ir->inputs);
	free(ir->outputs);
	free(ir->uniforms);
	free(ir->instructions);
	memset(ir, 0, sizeof(*ir));
}

/*
 * Validates a parsed DXIL container header and LLVM 3.7 bitcode magic.
 * W-21 / C-20: Returns -EINVAL on malformed input and -ENOTSUP for valid
 * headers until full LLVM 3.7 DXIL bitcode lowering (U-10) is implemented.
 */
int
ghci_dxil_to_ir(
	const GhciDxbcContainer *c,
	struct drv_gpu_shader_ir *out_ir)
{
	GhciDxilBitcodeInfo info;
	enum drv_gpu_shader_stage stage;
	int rc;

	if (c == NULL || out_ir == NULL || c->dxil.data == NULL)
		return -EINVAL;

	rc = ghci_dxil_inspect_bitcode(c->dxil.data, c->dxil.size, &info);
	if (rc != 0)
		return -EINVAL;

	stage = dxil_kind_to_stage(info.shader_kind);
	if (stage == DRV_GPU_STAGE_COUNT)
		return -EINVAL;

	memset(out_ir, 0, sizeof(*out_ir));
	/* Full DXIL LLVM bitcode-to-IR lowering is not yet implemented (W-21, U-10). */
	return -ENOTSUP;
}

/*
 * Compiles a DXBC or DXIL shader container end-to-end into GSI1 machine code.
 */
int
ghci_d3d_compile_shader(
	const void *bytecode,
	size_t bytecode_len,
	const struct ghci_gsi1_options *opts,
	struct ghci_gsi1_bindings *bindings,
	struct ghci_gsi1_program **out_prog)
{
	GhciDxbcContainer cont;
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir opt_ir;
	struct drv_gpu_shader_optimize_options opt_opts;
	struct ghci_gsi1_diagnostic diag;
	const struct drv_gpu_shader_ir *compile_ir;
	int rc;

	(void)bindings;

	if (bytecode == NULL || out_prog == NULL)
		return -EINVAL;

	rc = ghci_dxbc_parse_container(bytecode, bytecode_len, &cont);
	if (rc != 0)
		return -EINVAL;

	if (cont.dxil.data != NULL) {
		rc = ghci_dxil_to_ir(&cont, &ir);
	} else if (cont.shex.data != NULL) {
		rc = ghci_dxbc_to_ir(&cont, &ir);
	} else {
		return -EINVAL;
	}

	if (rc != 0)
		return rc;

	memset(&opt_ir, 0, sizeof(opt_ir));
	memset(&opt_opts, 0, sizeof(opt_opts));
	memset(&diag, 0, sizeof(diag));
	rc = drv_gpu_shader_optimize(&ir, &opt_opts, &opt_ir);
	if (rc == 0) {
		compile_ir = &ir;
		if (opt_ir.instructions != NULL)
			compile_ir = &opt_ir;

		rc = ghci_gsi1_compile_ir(compile_ir, opts, out_prog, &diag);
		if (opt_ir.instructions != NULL)
			drv_gpu_shader_ir_free(&opt_ir);
	} else {
		rc = ghci_gsi1_compile_ir(&ir, opts, out_prog, &diag);
	}

	ghci_dx_ir_free(&ir);
	return rc;
}

/* Maps a DXIL program kind value to drv_gpu_shader_stage. */
static enum drv_gpu_shader_stage
dxil_kind_to_stage(
	uint32_t kind)
{
	switch (kind) {
	case 0:
		return DRV_GPU_STAGE_FRAGMENT;
	case 1:
		return DRV_GPU_STAGE_VERTEX;
	case 2:
		return DRV_GPU_STAGE_GEOMETRY;
	case 5:
		return DRV_GPU_STAGE_COMPUTE;
	default:
		return DRV_GPU_STAGE_COUNT;
	}
}
