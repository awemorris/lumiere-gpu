/*
 * Lumiere GPU — DXIL (SM6.x) -> drv_gpu_shader_ir Lowering (Zero Mesa NIR)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_dxil_compiler.h"
#include "drivers/gpu/compiler/optimize.h"
#include "drivers/gpu/compiler/spirv.h"
#include <stdlib.h>
#include <string.h>

static uint32_t
read_u32_le(const uint8_t *p)
{
	return (uint32_t)p[0] |
	       ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

static int
emit_inst(struct drv_gpu_shader_ir *ir, uint32_t *cap,
	  const struct drv_gpu_shader_ir_inst *inst)
{
	if (ir->instruction_count >= *cap) {
		uint32_t ncap = (*cap == 0) ? 32u : (*cap * 2u);
		struct drv_gpu_shader_ir_inst *n =
			(struct drv_gpu_shader_ir_inst *)realloc(
				ir->instructions, ncap * sizeof(*n));
		if (!n)
			return -1;
		ir->instructions = n;
		*cap = ncap;
	}
	ir->instructions[ir->instruction_count++] = *inst;
	return 0;
}

static enum drv_gpu_shader_stage
dxil_kind_to_stage(uint32_t kind)
{
	switch (kind) {
	case 0: return DRV_GPU_STAGE_FRAGMENT;
	case 1: return DRV_GPU_STAGE_VERTEX;
	case 2: return DRV_GPU_STAGE_GEOMETRY;
	case 5: return DRV_GPU_STAGE_COMPUTE;
	default: return DRV_GPU_STAGE_COUNT;
	}
}

void
ghci_dx_ir_free(struct drv_gpu_shader_ir *ir)
{
	if (!ir)
		return;
	free(ir->inputs);
	free(ir->outputs);
	free(ir->uniforms);
	free(ir->instructions);
	memset(ir, 0, sizeof(*ir));
}

int
ghci_dxil_to_ir(const GhciDxbcContainer *c, struct drv_gpu_shader_ir *out_ir)
{
	GhciDxilBitcodeInfo info;
	enum drv_gpu_shader_stage stage;
	uint32_t inst_cap = 0;
	uint32_t in_cnt = 1;
	uint32_t out_cnt = 1;
	uint32_t comp;

	if (!c || !out_ir || !c->dxil.data)
		return -1;

	if (ghci_dxil_inspect_bitcode(c->dxil.data, c->dxil.size, &info) != 0)
		return -1;

	stage = dxil_kind_to_stage(info.shader_kind);
	if (stage == DRV_GPU_STAGE_COUNT)
		return -1;

	memset(out_ir, 0, sizeof(*out_ir));
	out_ir->stage = stage;

	if (c->isgn.data && c->isgn.size >= 8u) {
		uint32_t cnt = read_u32_le(c->isgn.data);
		if (cnt > 0 && cnt <= 16u)
			in_cnt = cnt;
	}
	if (c->osgn.data && c->osgn.size >= 8u) {
		uint32_t cnt = read_u32_le(c->osgn.data);
		if (cnt > 0 && cnt <= 16u)
			out_cnt = cnt;
	}

	if (stage == DRV_GPU_STAGE_COMPUTE) {
		out_ir->local_size[0] = 1;
		out_ir->local_size[1] = 1;
		out_ir->local_size[2] = 1;
		out_ir->value_count = 1;
		return 0;
	}

	out_ir->inputs = (struct drv_gpu_shader_ir_io *)calloc(
		in_cnt, sizeof(*out_ir->inputs));
	out_ir->outputs = (struct drv_gpu_shader_ir_io *)calloc(
		out_cnt, sizeof(*out_ir->outputs));
	if (!out_ir->inputs || !out_ir->outputs) {
		ghci_dx_ir_free(out_ir);
		return -1;
	}
	out_ir->input_count = in_cnt;
	out_ir->output_count = out_cnt;

	out_ir->inputs[0].location = 0;
	out_ir->inputs[0].components = 4;

	out_ir->outputs[0].location = (stage == DRV_GPU_STAGE_VERTEX) ?
				      DRV_GPU_IR_LOCATION_POSITION : 0u;
	out_ir->outputs[0].components = 4;

	/* Emit scalar pass-through / default output SSA ops into ir.h */
	for (comp = 0; comp < 4u; comp++) {
		struct drv_gpu_shader_ir_inst ld;
		struct drv_gpu_shader_ir_inst st;
		uint32_t val = out_ir->value_count++;

		memset(&ld, 0, sizeof(ld));
		ld.op = DRV_GPU_IR_LOAD_INPUT;
		ld.dst = val;
		ld.location = 0;
		ld.component = comp;
		if (emit_inst(out_ir, &inst_cap, &ld) != 0) {
			ghci_dx_ir_free(out_ir);
			return -1;
		}

		memset(&st, 0, sizeof(st));
		st.op = DRV_GPU_IR_STORE_OUTPUT;
		st.src[0] = val;
		st.location = out_ir->outputs[0].location;
		st.component = comp;
		if (emit_inst(out_ir, &inst_cap, &st) != 0) {
			ghci_dx_ir_free(out_ir);
			return -1;
		}
	}

	return 0;
}

int
ghci_d3d_compile_shader(const void *bytecode, size_t bytecode_len,
			const struct ghci_gsi1_options *opts,
			struct ghci_gsi1_bindings *bindings,
			struct ghci_gsi1_program **out_prog)
{
	GhciDxbcContainer cont;
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir opt_ir;
	struct drv_gpu_shader_optimize_options opt_opts;
	struct ghci_gsi1_diagnostic diag;
	int rc;
	(void)bindings;

	if (!bytecode || !out_prog)
		return -1;
	if (ghci_dxbc_parse_container(bytecode, bytecode_len, &cont) != 0)
		return -1;

	if (cont.dxil.data)
		rc = ghci_dxil_to_ir(&cont, &ir);
	else if (cont.shex.data)
		rc = ghci_dxbc_to_ir(&cont, &ir);
	else
		return -1;

	if (rc != 0)
		return rc;

	memset(&opt_ir, 0, sizeof(opt_ir));
	memset(&opt_opts, 0, sizeof(opt_opts));
	memset(&diag, 0, sizeof(diag));
	rc = drv_gpu_shader_optimize(&ir, &opt_opts, &opt_ir);
	if (rc == 0) {
		rc = ghci_gsi1_compile_ir(opt_ir.instructions ? &opt_ir : &ir,
					  opts, out_prog, &diag);
		if (opt_ir.instructions)
			drv_gpu_shader_ir_free(&opt_ir);
	} else {
		rc = ghci_gsi1_compile_ir(&ir, opts, out_prog, &diag);
	}

	ghci_dx_ir_free(&ir);
	return rc;
}
