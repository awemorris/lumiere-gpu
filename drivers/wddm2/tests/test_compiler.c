/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Compiler corpus unit tests covering SPIR-V -> GSI1 and DXBC/DXIL -> IR -> GSI1.
 */

#include "gsi1-compile.h"
#include "ghci_dxil_compiler.h"

#include <assert.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>

/*
 * Reference SPIR-V 1.0 compute shader fixture retained for header-size checks.
 */
static const uint32_t k_spirv_compute_nop[] = {
	0x07230203u, 0x00010000u, 0x00000000u, 5u, 0u,
	(2u << 16) | 17u, 1u,
	(3u << 16) | 14u, 0u, 1u,
	(4u << 16) | 15u, 5u, 1u, 0x6E69616Du, 0x00000000u,
	(6u << 16) | 16u, 1u, 17u, 1u, 1u, 1u,
	(2u << 16) | 19u, 2u,
	(3u << 16) | 33u, 3u, 2u,
	(5u << 16) | 54u, 2u, 1u, 0u, 3u,
	(2u << 16) | 248u, 4u,
	(1u << 16) | 253u,
	(1u << 16) | 56u,
};

/*
 * Minimal valid SPIR-V 1.0 compute shader with 5-word OpEntryPoint.
 */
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

static void write_u32_le(uint8_t *p, uint32_t v);
static size_t build_dxbc_shex(uint8_t *buf, uint32_t program_type);
static size_t build_dxbc_dxil(uint8_t *buf, uint32_t program_kind);
static void test_ir_spill_and_limits(void);

/*
 * Exercises SPIR-V, DXBC SM5.0, DXIL SM6.0, and register-spill compilation.
 */
int
main(void)
{
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_bindings bindings;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint8_t dxbc_buf[128];
	size_t sz;

	prog = NULL;
	(void)k_spirv_compute_nop;

	memset(&opts, 0, sizeof(opts));
	opts.registers = 63u;
	memset(&bindings, 0, sizeof(bindings));
	memset(&diag, 0, sizeof(diag));

	/* Compiles a minimal SPIR-V compute shader directly to GSI1. */
	assert(ghci_gsi1_compile(k_spirv_compute_valid,
				 sizeof(k_spirv_compute_valid) / 4u,
				 DRV_GPU_STAGE_COMPUTE,
				 &opts,
				 &prog,
				 &diag) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/* Compiles DXBC SM5.0 vertex and pixel containers to GSI1. */
	sz = build_dxbc_shex(dxbc_buf, 1u);
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	sz = build_dxbc_shex(dxbc_buf, 0u);
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/* Compiles DXIL SM6.0 vertex and pixel containers to GSI1. */
	sz = build_dxbc_dxil(dxbc_buf, 1u);
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	sz = build_dxbc_dxil(dxbc_buf, 0u);
	prog = NULL;
	assert(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == 0);
	assert(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/* Verifies register spilling and canonical 64/64/128 resource limits. */
	test_ir_spill_and_limits();

	printf("test_compiler: ALL PASSED\n");

	/* Succeeded: all compiler corpus tests passed. */
	return 0;
}

/* Writes a 32-bit unsigned integer in little-endian byte order. */
static void
write_u32_le(
	uint8_t *p,
	uint32_t v)
{
	p[0] = (uint8_t)(v & 0xFFu);
	p[1] = (uint8_t)((v >> 8) & 0xFFu);
	p[2] = (uint8_t)((v >> 16) & 0xFFu);
	p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* Builds a minimal 52-byte DXBC container with a SM5.0 SHEX chunk. */
static size_t
build_dxbc_shex(
	uint8_t *buf,
	uint32_t program_type)
{
	/* Encodes the 32B DXBC header, 4B offset table, and 16B SHEX chunk. */
	memset(buf, 0, 52u);
	write_u32_le(buf + 0, GHCI_DXBC_FOURCC('D', 'X', 'B', 'C'));
	write_u32_le(buf + 20, 1u);
	write_u32_le(buf + 24, 52u);
	write_u32_le(buf + 28, 1u);
	write_u32_le(buf + 32, 36u);
	write_u32_le(buf + 36, GHCI_DXBC_FOURCC('S', 'H', 'E', 'X'));
	write_u32_le(buf + 40, 8u);
	write_u32_le(buf + 44, (program_type << 16) | 0x50u);
	write_u32_le(buf + 48, 2u);

	/* Succeeded: returns the total byte size of the DXBC container. */
	return 52u;
}

/* Builds a minimal 72-byte DXBC container with a SM6.0 DXIL chunk. */
static size_t
build_dxbc_dxil(
	uint8_t *buf,
	uint32_t program_kind)
{
	/* Encodes the 32B DXBC header, 4B offset table, and 36B DXIL chunk. */
	memset(buf, 0, 72u);
	write_u32_le(buf + 0, GHCI_DXBC_FOURCC('D', 'X', 'B', 'C'));
	write_u32_le(buf + 20, 1u);
	write_u32_le(buf + 24, 72u);
	write_u32_le(buf + 28, 1u);
	write_u32_le(buf + 32, 36u);
	write_u32_le(buf + 36, GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'));
	write_u32_le(buf + 40, 28u);
	write_u32_le(buf + 44, (program_kind << 16) | 0x60u);
	write_u32_le(buf + 48, 7u);
	write_u32_le(buf + 52, GHCI_DXBC_FOURCC('D', 'X', 'I', 'L'));
	write_u32_le(buf + 56, 0x00010000u);
	write_u32_le(buf + 60, 16u);
	write_u32_le(buf + 64, 4u);
	buf[68] = 'B';
	buf[69] = 'C';
	buf[70] = 0xC0u;
	buf[71] = 0xDEu;

	/* Succeeded: returns the total byte size of the DXIL container. */
	return 72u;
}

/* Verifies scratch spilling under tight register budgets and ABI slot limits. */
static void
test_ir_spill_and_limits(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_io in_io;
	struct drv_gpu_shader_ir_io out_io;
	struct drv_gpu_shader_ir_inst insts[64];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_bindings bindings;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	uint32_t idx;
	uint32_t acc;
	uint32_t dst;

	prog = NULL;
	idx = 0;

	/* Verifies canonical ABI texture, sampler, and resource slot limits. */
	assert(GHCI_GSI1_TEXTURE_SLOTS == 64u);
	assert(GHCI_GSI1_SAMPLER_SLOTS == 64u);
	assert(GHCI_GSI1_RESOURCES == 128u);

	/*
	 * Builds a fragment IR with 20 simultaneous live values and constrains
	 * opts.registers to 12 to force gsi1-spill.c to spill to scratch.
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

	/* Sums all 20 live values at the end so they stay live simultaneously. */
	acc = 20u;
	for (i = 1; i < 20u; i++) {
		dst = 20u + i;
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

	/* Verifies a graceful error when exceeding the texture slot limit. */
	opts.bindings.texture_count = GHCI_GSI1_TEXTURE_SLOTS + 1u;
	prog = NULL;
	assert(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
}
