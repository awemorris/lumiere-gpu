/*
 * Lumiere GPU — Compiler Corpus Unit Tests (SPIR-V -> GSI1 & DXBC/DXIL -> IR -> GSI1)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "gsi1-compile.h"
#include "ghci_dxil_compiler.h"
#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

/*
 * Minimal valid SPIR-V 1.0 compute shader:
 *   OpCapability Shader
 *   OpMemoryModel Logical GLSL450
 *   OpEntryPoint GLCompute %main "main"
 *   OpExecutionMode %main LocalSize 1 1 1
 *   %void = OpTypeVoid
 *   %fn   = OpTypeFunction %void
 *   %main = OpFunction %void None %fn
 *   %lbl  = OpLabel
 *   OpReturn
 *   OpFunctionEnd
 */
static const uint32_t k_spirv_compute_nop[] = {
	0x07230203u, 0x00010000u, 0x00000000u, 5u, 0u,
	/* OpCapability Shader (2 words) */
	(2u << 16) | 17u, 1u,
	/* OpMemoryModel Logical GLSL450 (3 words) */
	(3u << 16) | 14u, 0u, 1u,
	/* OpEntryPoint GLCompute %1 "main" (4 words) */
	(4u << 16) | 15u, 5u, 1u, 0x6E69616Du, 0x00000000u,
	/* OpExecutionMode %1 LocalSize 1 1 1 (6 words) */
	(6u << 16) | 16u, 1u, 17u, 1u, 1u, 1u,
	/* %2 = OpTypeVoid */
	(2u << 16) | 19u, 2u,
	/* %3 = OpTypeFunction %2 */
	(3u << 16) | 33u, 3u, 2u,
	/* %1 = OpFunction %2 None %3 */
	(5u << 16) | 54u, 2u, 1u, 0u, 3u,
	/* %4 = OpLabel */
	(2u << 16) | 248u, 4u,
	/* OpReturn */
	(1u << 16) | 253u,
	/* OpFunctionEnd */
	(1u << 16) | 56u,
};

/* Fix OpEntryPoint word count: "main\0" is 2 words -> total 5 words */
static const uint32_t k_spirv_compute_valid[] = {
	0x07230203u, 0x00010000u, 0x00000000u, 5u, 0u,
	(2u << 16) | 17u, 1u,
	(3u << 16) | 14u, 0u, 1u,
	(5u << 16) | 15u, 5u, 1u, 0x6E69616Du, 0x00000000u,
	(6u << 16) | 16u, 1u, 17u, 1u, 1u, 1u,
	(2u << 16) | 19u, 2u,
	(3u << 16) | 33u, 3u, 2u,
	(5u << 16) | 54u, 2u, 1u, 0u, 3u,
	(2u << 16) | 248u, 4u,
	(1u << 16) | 253u,
	(1u << 16) | 56u,
};

static void
write_u32_le(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static size_t
build_dxbc_shex(uint8_t *buf, uint32_t program_type)
{
	/* DXBC header (32B) + 1 offset (4B) + SHEX chunk (16B) = 52B */
	memset(buf, 0, 52u);
	write_u32_le(buf + 0, GHCI_DXBC_FOURCC('D', 'X', 'B', 'C'));
	write_u32_le(buf + 20, 1u);
	write_u32_le(buf + 24, 52u);
	write_u32_le(buf + 28, 1u);
	write_u32_le(buf + 32, 36u);
	write_u32_le(buf + 36, GHCI_DXBC_FOURCC('S', 'H', 'E', 'X'));
	write_u32_le(buf + 40, 8u);
	write_u32_le(buf + 44, (program_type << 16) | 0x50u); /* SM5.0 */
	write_u32_le(buf + 48, 2u);
	return 52u;
}

static size_t
build_dxbc_dxil(uint8_t *buf, uint32_t program_kind)
{
	/* DXBC header (32B) + 1 offset (4B) + DXIL chunk (8B + 28B) = 72B */
	memset(buf, 0, 72u);
	write_u32_le(buf + 0, GHCI_DXBC_FOURCC('D', 'X', 'B', 'C'));
	write_u32_le(buf + 20, 1u);
	write_u32_le(buf + 24, 72u);
	write_u32_le(buf + 28, 1u);
	write_u32_le(buf + 32, 36u);
	write_u32_le(buf + 36, GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'));
	write_u32_le(buf + 40, 28u);
	/* DXIL Program Header at +44 */
	write_u32_le(buf + 44, (program_kind << 16) | 0x60u); /* SM6.0 */
	write_u32_le(buf + 48, 7u);
	write_u32_le(buf + 52, GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'));
	write_u32_le(buf + 56, 0x00010000u);
	write_u32_le(buf + 60, 16u); /* bitcode offset relative to +52 -> +68 */
	write_u32_le(buf + 64, 4u);
	buf[68] = 'B';
	buf[69] = 'C';
	buf[70] = 0xC0u;
	buf[71] = 0xDEu;
	return 72u;
}

static void
test_ir_spill_and_limits(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_io in_io, out_io;
	struct drv_gpu_shader_ir_inst insts[64];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_bindings bindings;
	struct ghci_gsi1_program *prog = NULL;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i, idx = 0;

	/* Verify canonical ABI slot limits */
	assert(GHCI_GSI1_TEXTURE_SLOTS == 64u);
	assert(GHCI_GSI1_SAMPLER_SLOTS == 64u);
	assert(GHCI_GSI1_RESOURCES == 128u);

	/* Build a fragment IR with 20 simultaneous live values and constrain
	 * opts.registers = 12 to force gsi1-spill.c to spill to scratch memory.
	 */
	memset(&ir, 0, sizeof(ir));
	memset(&in_io, 0, sizeof(in_io));
	memset(&out_io, 0, sizeof(out_io));
	memset(insts, 0, sizeof(insts));

	ir.stage = DRV_GPU_STAGE_FRAGMENT;
	in_io.location = 0;
	in_io.components = 1;
	out_io.location = 0;
	out_io.components = 1;
	ir.inputs = &in_io;
	ir.input_count = 1;
	ir.outputs = &out_io;
	ir.output_count = 1;

	insts[idx].op = DRV_GPU_IR_LOAD_INPUT;
	insts[idx].dst = 0;
	idx++;

	for (i = 1; i <= 20u; i++) {
		insts[idx].op = DRV_GPU_IR_FADD;
		insts[idx].dst = i;
		insts[idx].src[0] = 0;
		insts[idx].src[1] = i - 1u;
		idx++;
	}
	/* Sum all 20 live values at the end so they stay live simultaneously */
	uint32_t acc = 20u;
	for (i = 1; i < 20u; i++) {
		uint32_t dst = 20u + i;
		insts[idx].op = DRV_GPU_IR_FADD;
		insts[idx].dst = dst;
		insts[idx].src[0] = acc;
		insts[idx].src[1] = i;
		acc = dst;
		idx++;
	}
	insts[idx].op = DRV_GPU_IR_STORE_OUTPUT;
	insts[idx].src[0] = acc;
	idx++;

	ir.instructions = insts;
	ir.instruction_count = idx;
	ir.value_count = acc + 1u;

	memset(&opts, 0, sizeof(opts));
	opts.registers = 12u;
	memset(&bindings, 0, sizeof(bindings));
	memset(&diag, 0, sizeof(diag));

	assert(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	assert(prog != NULL);
	assert(prog->word_count > 0);
	assert(prog->scratch_bytes > 0);
	ghci_gsi1_program_free(prog);

	/* Graceful error when exceeding texture slot limit */
	opts.bindings.texture_count = GHCI_GSI1_TEXTURE_SLOTS + 1u;
	prog = NULL;
	assert(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
}

int
main(void)
{
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_bindings bindings;
	struct ghci_gsi1_program *prog = NULL;
	struct ghci_gsi1_diagnostic diag;
	uint8_t dxbc_buf[128];
	size_t sz;

	(void)k_spirv_compute_nop;

	memset(&opts, 0, sizeof(opts));
	opts.registers = 63u;
	memset(&bindings, 0, sizeof(bindings));
	memset(&diag, 0, sizeof(diag));

	/* 1. SPIR-V -> GSI1 */
	assert(ghci_gsi1_compile(k_spirv_compute_valid,
				 sizeof(k_spirv_compute_valid) / 4u,
				 DRV_GPU_STAGE_COMPUTE,
				 &opts, &prog, &diag) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/* 2. DXBC (SM5.0 VS & PS) -> IR -> GSI1 */
	sz = build_dxbc_shex(dxbc_buf, 1u); /* VS */
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	sz = build_dxbc_shex(dxbc_buf, 0u); /* PS */
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/* 3. DXIL (SM6.0 VS & PS) -> IR -> GSI1 */
	sz = build_dxbc_dxil(dxbc_buf, 1u); /* VS */
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	sz = build_dxbc_dxil(dxbc_buf, 0u); /* PS */
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/* 4. Spill & 64/64/128 limit checks */
	test_ir_spill_and_limits();

	printf("test_compiler: ALL PASSED\n");
	return 0;
}
