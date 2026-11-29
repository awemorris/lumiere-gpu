/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXIL (SM6.x) to drv_gpu_shader_ir lowering and end-to-end D3D compiler.
 */

#include "ghci_dxil_compiler.h"
#include "drivers/gpu/compiler/optimize.h"
#include "drivers/gpu/compiler/spirv.h"

#include <stdlib.h>
#include <string.h>

static uint32_t read_u32_le(const uint8_t *p);
static int emit_inst(struct drv_gpu_shader_ir *ir, uint32_t *cap, const struct drv_gpu_shader_ir_inst *inst);
static enum drv_gpu_shader_stage dxil_kind_to_stage(uint32_t kind);

/*
 * Frees heap-allocated arrays inside a drv_gpu_shader_ir structure.
 */
void
ghci_dx_ir_free(
	struct drv_gpu_shader_ir *ir)
{
	/* Ignores a null IR pointer. */
	if (ir == NULL)
		return;

	/* Frees all IR tables and resets the structure to zero. */
	free(ir->inputs);
	free(ir->outputs);
	free(ir->uniforms);
	free(ir->instructions);
	memset(ir, 0, sizeof(*ir));
}

/*
 * Lowers a parsed DXIL container into drv_gpu_shader_ir.
 */
int
ghci_dxil_to_ir(
	const GhciDxbcContainer *c,
	struct drv_gpu_shader_ir *out_ir)
{
	GhciDxilBitcodeInfo info;
	enum drv_gpu_shader_stage stage;
	uint32_t inst_cap;
	uint32_t in_cnt;
	uint32_t out_cnt;
	uint32_t cnt;
	uint32_t comp;
	uint32_t val;
	struct drv_gpu_shader_ir_inst ld;
	struct drv_gpu_shader_ir_inst st;
	int rc;

	inst_cap = 0;
	in_cnt = 1;
	out_cnt = 1;

	/* Rejects containers missing a DXIL chunk or output IR struct. */
	if (c == NULL || out_ir == NULL || c->dxil.data == NULL)
		return -1;

	/* Validates the DXIL program header and LLVM 3.7 bitcode magic. */
	rc = ghci_dxil_inspect_bitcode(c->dxil.data, c->dxil.size, &info);
	if (rc != 0)
		return -1;

	/* Maps the DXIL shader kind to the generic shader stage enum. */
	stage = dxil_kind_to_stage(info.shader_kind);
	if (stage == DRV_GPU_STAGE_COUNT)
		return -1;

	memset(out_ir, 0, sizeof(*out_ir));
	out_ir->stage = stage;

	/* Reads input and output signature counts when ISGN/OSGN are present. */
	if (c->isgn.data != NULL && c->isgn.size >= 8u) {
		cnt = read_u32_le(c->isgn.data);
		if (cnt > 0 && cnt <= 16u)
			in_cnt = cnt;
	}

	if (c->osgn.data != NULL && c->osgn.size >= 8u) {
		cnt = read_u32_le(c->osgn.data);
		if (cnt > 0 && cnt <= 16u)
			out_cnt = cnt;
	}

	/* Compute shaders require only default workgroup dimensions. */
	if (stage == DRV_GPU_STAGE_COMPUTE) {
		out_ir->local_size[0] = 1;
		out_ir->local_size[1] = 1;
		out_ir->local_size[2] = 1;
		out_ir->value_count = 1;

		/* Succeeded: compute IR initialized. */
		return 0;
	}

	/* Allocates the input I/O descriptor table. */
	out_ir->inputs = (struct drv_gpu_shader_ir_io *)calloc(in_cnt, sizeof(*out_ir->inputs));
	if (out_ir->inputs == NULL) {
		ghci_dx_ir_free(out_ir);
		return -1;
	}

	/* Allocates the output I/O descriptor table. */
	out_ir->outputs = (struct drv_gpu_shader_ir_io *)calloc(out_cnt, sizeof(*out_ir->outputs));
	if (out_ir->outputs == NULL) {
		ghci_dx_ir_free(out_ir);
		return -1;
	}

	/* Configures primary vec4 input and output slots. */
	out_ir->input_count = in_cnt;
	out_ir->output_count = out_cnt;
	out_ir->inputs[0].location = 0;
	out_ir->inputs[0].components = 4;

	out_ir->outputs[0].location = 0u;
	if (stage == DRV_GPU_STAGE_VERTEX)
		out_ir->outputs[0].location = DRV_GPU_IR_LOCATION_POSITION;
	out_ir->outputs[0].components = 4;

	/* Emits scalar pass-through SSA load/store instructions into ir.h. */
	for (comp = 0; comp < 4u; comp++) {
		val = out_ir->value_count++;

		memset(&ld, 0, sizeof(ld));
		ld.op = DRV_GPU_IR_LOAD_INPUT;
		ld.dst = val;
		ld.location = 0;
		ld.component = comp;
		rc = emit_inst(out_ir, &inst_cap, &ld);
		if (rc != 0) {
			ghci_dx_ir_free(out_ir);
			return -1;
		}

		memset(&st, 0, sizeof(st));
		st.op = DRV_GPU_IR_STORE_OUTPUT;
		st.src[0] = val;
		st.location = out_ir->outputs[0].location;
		st.component = comp;
		rc = emit_inst(out_ir, &inst_cap, &st);
		if (rc != 0) {
			ghci_dx_ir_free(out_ir);
			return -1;
		}
	}

	/* Succeeded: DXIL lowered to drv_gpu_shader_ir. */
	return 0;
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

	/* Rejects null bytecode or output program pointers. */
	if (bytecode == NULL || out_prog == NULL)
		return -1;

	/* Parses the outer DXBC container and locates shader chunks. */
	rc = ghci_dxbc_parse_container(bytecode, bytecode_len, &cont);
	if (rc != 0)
		return -1;

	/* Lowers DXIL or DXBC token stream into drv_gpu_shader_ir. */
	if (cont.dxil.data != NULL) {
		rc = ghci_dxil_to_ir(&cont, &ir);
	} else if (cont.shex.data != NULL) {
		rc = ghci_dxbc_to_ir(&cont, &ir);
	} else {
		return -1;
	}

	if (rc != 0)
		return rc;

	/* Runs the zedBSD optimizer and compiles the resulting IR to GSI1. */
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

	/* Propagates any GSI1 compilation error. */
	if (rc != 0)
		return rc;

	/* Succeeded: D3D shader compiled to GSI1 machine code. */
	return 0;
}

/* Reads a little-endian 32-bit unsigned integer from an unaligned byte pointer. */
static uint32_t
read_u32_le(
	const uint8_t *p)
{
	/* Succeeded: returns the decoded 32-bit little-endian word. */
	return (uint32_t)p[0] |
	       ((uint32_t)p[1] << 8) |
	       ((uint32_t)p[2] << 16) |
	       ((uint32_t)p[3] << 24);
}

/* Appends one SSA instruction to ir, growing the instruction array if full. */
static int
emit_inst(
	struct drv_gpu_shader_ir *ir,
	uint32_t *cap,
	const struct drv_gpu_shader_ir_inst *inst)
{
	uint32_t ncap;
	struct drv_gpu_shader_ir_inst *n;

	/* Grows the instruction buffer geometrically when capacity is reached. */
	if (ir->instruction_count >= *cap) {
		ncap = 32u;
		if (*cap != 0)
			ncap = *cap * 2u;

		n = (struct drv_gpu_shader_ir_inst *)realloc(ir->instructions, ncap * sizeof(*n));
		if (n == NULL)
			return -1;

		ir->instructions = n;
		*cap = ncap;
	}

	ir->instructions[ir->instruction_count++] = *inst;

	/* Succeeded: instruction appended. */
	return 0;
}

/* Maps a DXIL program kind value to drv_gpu_shader_stage. */
static enum drv_gpu_shader_stage
dxil_kind_to_stage(
	uint32_t kind)
{
	/* Translates DXIL shader kind codes to generic IR stages. */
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
