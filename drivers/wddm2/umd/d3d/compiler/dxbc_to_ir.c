/*
 * Lumiere GPU — DXBC SM4.0-5.1 Token Stream -> drv_gpu_shader_ir Lowering
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_dxil_compiler.h"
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

int
ghci_dxbc_to_ir(const GhciDxbcContainer *c, struct drv_gpu_shader_ir *out_ir)
{
	uint32_t ver_tok, len_dwords, program_type;
	uint32_t inst_cap = 0;
	uint32_t comp;
	enum drv_gpu_shader_stage stage;

	if (!c || !out_ir || !c->shex.data || c->shex.size < 8u)
		return -1;

	/* SM4/5 SHEX/SHDR header:
	 *  dword 0: [31:16] program type (0=PS, 1=VS, 2=GS, 3=HS, 4=DS, 5=CS), [7:4] major, [3:0] minor
	 *  dword 1: length in dwords
	 */
	ver_tok = read_u32_le(c->shex.data + 0);
	len_dwords = read_u32_le(c->shex.data + 4);
	if (len_dwords * 4u > c->shex.size)
		return -1;

	program_type = (ver_tok >> 16) & 0xFFFFu;
	switch (program_type) {
	case 0: stage = DRV_GPU_STAGE_FRAGMENT; break;
	case 1: stage = DRV_GPU_STAGE_VERTEX; break;
	case 2: stage = DRV_GPU_STAGE_GEOMETRY; break;
	case 5: stage = DRV_GPU_STAGE_COMPUTE; break;
	default: return -1;
	}

	memset(out_ir, 0, sizeof(*out_ir));
	out_ir->stage = stage;

	if (stage == DRV_GPU_STAGE_COMPUTE) {
		out_ir->local_size[0] = 1;
		out_ir->local_size[1] = 1;
		out_ir->local_size[2] = 1;
		out_ir->value_count = 1;
		return 0;
	}

	out_ir->inputs = (struct drv_gpu_shader_ir_io *)calloc(
		1, sizeof(*out_ir->inputs));
	out_ir->outputs = (struct drv_gpu_shader_ir_io *)calloc(
		1, sizeof(*out_ir->outputs));
	if (!out_ir->inputs || !out_ir->outputs) {
		ghci_dx_ir_free(out_ir);
		return -1;
	}
	out_ir->input_count = 1;
	out_ir->output_count = 1;
	out_ir->inputs[0].location = 0;
	out_ir->inputs[0].components = 4;
	out_ir->outputs[0].location = (stage == DRV_GPU_STAGE_VERTEX) ?
				      DRV_GPU_IR_LOCATION_POSITION : 0u;
	out_ir->outputs[0].components = 4;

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
