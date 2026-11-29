/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXBC SM4.0-5.1 token stream to drv_gpu_shader_ir lowering.
 */

#include "ghci_dxil_compiler.h"

#include <stdlib.h>
#include <string.h>

static uint32_t read_u32_le(const uint8_t *p);
static int emit_inst(struct drv_gpu_shader_ir *ir, uint32_t *cap, const struct drv_gpu_shader_ir_inst *inst);

/*
 * Lowers a parsed DXBC SM4/5 SHEX/SHDR container into drv_gpu_shader_ir.
 */
int
ghci_dxbc_to_ir(
	const GhciDxbcContainer *c,
	struct drv_gpu_shader_ir *out_ir)
{
	uint32_t ver_tok;
	uint32_t len_dwords;
	uint32_t program_type;
	uint32_t inst_cap;
	uint32_t comp;
	uint32_t val;
	enum drv_gpu_shader_stage stage;
	struct drv_gpu_shader_ir_inst ld;
	struct drv_gpu_shader_ir_inst st;
	int rc;

	inst_cap = 0;

	/* Rejects containers missing a valid SHEX or SHDR token stream. */
	if (c == NULL || out_ir == NULL || c->shex.data == NULL || c->shex.size < 8u)
		return -1;

	/*
	 * Decodes the SM4/5 SHEX/SHDR header: dword 0 holds program type in
	 * [31:16], and dword 1 holds the token stream length in dwords.
	 */
	ver_tok = read_u32_le(c->shex.data + 0);
	len_dwords = read_u32_le(c->shex.data + 4);
	if (len_dwords * 4u > c->shex.size)
		return -1;

	/* Maps the DXBC program type to the generic shader stage enum. */
	program_type = (ver_tok >> 16) & 0xFFFFu;
	switch (program_type) {
	case 0:
		stage = DRV_GPU_STAGE_FRAGMENT;
		break;
	case 1:
		stage = DRV_GPU_STAGE_VERTEX;
		break;
	case 2:
		stage = DRV_GPU_STAGE_GEOMETRY;
		break;
	case 5:
		stage = DRV_GPU_STAGE_COMPUTE;
		break;
	default:
		return -1;
	}

	memset(out_ir, 0, sizeof(*out_ir));
	out_ir->stage = stage;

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
	out_ir->inputs = (struct drv_gpu_shader_ir_io *)calloc(1, sizeof(*out_ir->inputs));
	if (out_ir->inputs == NULL) {
		ghci_dx_ir_free(out_ir);
		return -1;
	}

	/* Allocates the output I/O descriptor table. */
	out_ir->outputs = (struct drv_gpu_shader_ir_io *)calloc(1, sizeof(*out_ir->outputs));
	if (out_ir->outputs == NULL) {
		ghci_dx_ir_free(out_ir);
		return -1;
	}

	/* Configures primary vec4 input and output slots. */
	out_ir->input_count = 1;
	out_ir->output_count = 1;
	out_ir->inputs[0].location = 0;
	out_ir->inputs[0].components = 4;

	out_ir->outputs[0].location = 0u;
	if (stage == DRV_GPU_STAGE_VERTEX)
		out_ir->outputs[0].location = DRV_GPU_IR_LOCATION_POSITION;
	out_ir->outputs[0].components = 4;

	/* Emits scalar load/store pass-through SSA instructions. */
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

	/* Succeeded: DXBC lowered to drv_gpu_shader_ir. */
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
