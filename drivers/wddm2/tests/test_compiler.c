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
#include "gsi1_isa.h"
#include "drivers/gpu/compiler/optimize.h"
#include "ghci_dxil_compiler.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TEST_CHECK(cond) do { \
	if (!(cond)) { \
		fprintf(stderr, "TEST_CHECK failed at %s:%d: %s\n", \
			__FILE__, __LINE__, #cond); \
		abort(); \
	} \
} while (0)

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
static void test_load_ubo_indirect_and_large_offset(void);
static void test_image_read_predicate_and_bounds(void);
static void test_fragment_many_constant_exports(void);
static void test_loop_end_retire(void);
static void test_padded_compute_barrier_and_hw_size(void);
static void test_optimize_kill_and_pow2_imul(void);
static void test_local_id_move_register(void);
static void test_padded_compute_predicated_load_storage(void);
static void test_padded_compute_barrier_outside_loop(void);
static void test_padded_compute_local_id_modulo(void);
static void test_compute_workgroup_256_limit(void);
static void test_constant_shift_mask(void);
static void test_storage_robust_size0_guard(void);

/*
 * Exercises SPIR-V lowering, DXBC/DXIL header & overflow validation (rejecting
 * unimplemented lowering with -ENOTSUP until U-10), and register spilling.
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
	TEST_CHECK(ghci_gsi1_compile(k_spirv_compute_valid,
				 sizeof(k_spirv_compute_valid) / 4u,
				 DRV_GPU_STAGE_COMPUTE,
				 &opts,
				 &prog,
				 &diag) == 0);
	TEST_CHECK(prog != NULL && prog->word_count > 0);
	ghci_gsi1_program_free(prog);

	/*
	 * W-21 + W-22 + C-20: DXBC container & DXIL bitcode header validation must
	 * distinguish malformed/overflowing headers (-EINVAL) from valid containers
	 * awaiting U-10 IR lowering (-ENOTSUP), and never emit fake machine code.
	 */
	{
		GhciDxbcContainer cont;
		GhciDxilBitcodeInfo bc_info;
		struct drv_gpu_shader_ir tmp_ir;
		uint8_t hostile[128];

		sz = build_dxbc_shex(dxbc_buf, 1u);
		TEST_CHECK(ghci_dxbc_parse_container(dxbc_buf, sz, &cont) == 0);
		TEST_CHECK(cont.shex.data != NULL && cont.shex.size == 8u);
		TEST_CHECK(ghci_dxbc_to_ir(&cont, &tmp_ir) == -ENOTSUP);
		prog = NULL;
		TEST_CHECK(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == -ENOTSUP);
		TEST_CHECK(prog == NULL);

		sz = build_dxbc_dxil(dxbc_buf, 1u);
		TEST_CHECK(ghci_dxbc_parse_container(dxbc_buf, sz, &cont) == 0);
		TEST_CHECK(cont.dxil.data != NULL);
		TEST_CHECK(ghci_dxil_inspect_bitcode(cont.dxil.data, cont.dxil.size, &bc_info) == 0);
		TEST_CHECK(bc_info.shader_kind == 1u && bc_info.bitcode_bytes == 4u);
		TEST_CHECK(ghci_dxil_to_ir(&cont, &tmp_ir) == -ENOTSUP);
		prog = NULL;
		TEST_CHECK(ghci_d3d_compile_shader(dxbc_buf, sz, &opts, &bindings, &prog) == -ENOTSUP);
		TEST_CHECK(prog == NULL);

		/* W-22: chunk offset overflow (off = 0xFFFFFFFC -> off + 8 wraps). */
		sz = build_dxbc_shex(hostile, 1u);
		write_u32_le(hostile + 32, 0xFFFFFFFCu);
		TEST_CHECK(ghci_dxbc_parse_container(hostile, sz, &cont) == -1);
		TEST_CHECK(ghci_d3d_compile_shader(hostile, sz, &opts, &bindings, &prog) == -EINVAL);

		/* W-22: chunk size overflow (csz = 0xFFFFFFF8 -> off + 8 + csz wraps). */
		sz = build_dxbc_shex(hostile, 1u);
		write_u32_le(hostile + 40, 0xFFFFFFF8u);
		TEST_CHECK(ghci_dxbc_parse_container(hostile, sz, &cont) == -1);

		/* W-22: DXIL bitcode offset overflow (raw_off = 0xFFFFFFFC -> 8 + raw_off wraps). */
		sz = build_dxbc_dxil(hostile, 1u);
		TEST_CHECK(ghci_dxbc_parse_container(hostile, sz, &cont) == 0);
		write_u32_le(hostile + 60, 0xFFFFFFFCu);
		TEST_CHECK(ghci_dxil_inspect_bitcode(cont.dxil.data, cont.dxil.size, &bc_info) == -1);
		TEST_CHECK(ghci_dxil_to_ir(&cont, &tmp_ir) == -EINVAL);

		/* W-22: DXIL bitcode size overflow (bc_size = 0xFFFFFFFF). */
		sz = build_dxbc_dxil(hostile, 1u);
		TEST_CHECK(ghci_dxbc_parse_container(hostile, sz, &cont) == 0);
		write_u32_le(hostile + 64, 0xFFFFFFFFu);
		TEST_CHECK(ghci_dxil_inspect_bitcode(cont.dxil.data, cont.dxil.size, &bc_info) == -1);
		TEST_CHECK(ghci_dxil_to_ir(&cont, &tmp_ir) == -EINVAL);

		/* W-22 + C-20: SHEX len_dwords * 4 overflow (len_dwords = 0x40000001) -> -EINVAL (NOT -ENOTSUP!). */
		sz = build_dxbc_shex(hostile, 1u);
		write_u32_le(hostile + 48, 0x40000001u);
		TEST_CHECK(ghci_dxbc_parse_container(hostile, sz, &cont) == 0);
		TEST_CHECK(ghci_dxbc_to_ir(&cont, &tmp_ir) == -EINVAL);
		TEST_CHECK(ghci_d3d_compile_shader(hostile, sz, &opts, &bindings, &prog) == -EINVAL);

		/* C-20: Unknown SHEX program_type -> -EINVAL. */
		sz = build_dxbc_shex(hostile, 99u);
		TEST_CHECK(ghci_dxbc_parse_container(hostile, sz, &cont) == 0);
		TEST_CHECK(ghci_dxbc_to_ir(&cont, &tmp_ir) == -EINVAL);
	}

	/* Verifies register spilling and canonical 64/64/128 resource limits. */
	test_ir_spill_and_limits();

	/* Regression tests for compiler bug fixes and optimizations. */
	test_load_ubo_indirect_and_large_offset();
	test_image_read_predicate_and_bounds();
	test_fragment_many_constant_exports();
	test_loop_end_retire();
	test_padded_compute_barrier_and_hw_size();
	test_optimize_kill_and_pow2_imul();
	test_local_id_move_register();
	test_padded_compute_predicated_load_storage();
	test_padded_compute_barrier_outside_loop();
	test_padded_compute_local_id_modulo();
	test_compute_workgroup_256_limit();
	test_constant_shift_mask();
	test_storage_robust_size0_guard();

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
	TEST_CHECK(GHCI_GSI1_TEXTURE_SLOTS == 64u);
	TEST_CHECK(GHCI_GSI1_SAMPLER_SLOTS == 64u);
	TEST_CHECK(GHCI_GSI1_RESOURCES == 128u);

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

	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);
	TEST_CHECK(prog->word_count > 0);
	TEST_CHECK(prog->scratch_bytes > 0);
	ghci_gsi1_program_free(prog);

	/* Verifies a graceful error when exceeding the texture slot limit. */
	opts.bindings.texture_count = GHCI_GSI1_TEXTURE_SLOTS + 1u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
}

/* Verifies OPT-01 (LOAD_UBO_INDIRECT) and BUG-11 (>22-bit UBO offset). */
static void
test_load_ubo_indirect_and_large_offset(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_uniform ubo;
	struct drv_gpu_shader_ir_io out_io;
	struct drv_gpu_shader_ir_inst insts[5];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;

	memset(&ir, 0, sizeof(ir));
	memset(&ubo, 0, sizeof(ubo));
	memset(&out_io, 0, sizeof(out_io));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ubo.set = 0u;
	ubo.binding = 0u;
	ubo.kind = DRV_GPU_IR_UNIFORM_BLOCK;
	ubo.size = 0x500000u;

	out_io.location = 0u;
	out_io.components = 1u;

	ir.stage = DRV_GPU_STAGE_FRAGMENT;
	ir.uniforms = &ubo;
	ir.uniform_count = 1u;
	ir.outputs = &out_io;
	ir.output_count = 1u;

	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[0].immediate = 16u;

	insts[1].op = DRV_GPU_IR_LOAD_UBO_INDIRECT;
	insts[1].dst = 1u;
	insts[1].src[0] = 0u;
	insts[1].location = 0u;
	insts[1].immediate = 0x400000u;

	insts[2].op = DRV_GPU_IR_LOAD_UBO;
	insts[2].dst = 2u;
	insts[2].location = 0u;
	insts[2].immediate = 0x400004u;

	insts[3].op = DRV_GPU_IR_IADD;
	insts[3].dst = 3u;
	insts[3].src[0] = 1u;
	insts[3].src[1] = 2u;

	insts[4].op = DRV_GPU_IR_STORE_OUTPUT;
	insts[4].src[0] = 3u;

	ir.instructions = insts;
	ir.instruction_count = 5u;
	ir.value_count = 4u;

	opts.registers = 32u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL && prog->word_count > 0u);
	ghci_gsi1_program_free(prog);

	opts.robust_buffer_access = 1u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL && prog->word_count > 0u);
	ghci_gsi1_program_free(prog);
}

/* Verifies BUG-02: predicated IMAGE_READ with src[1]=3 succeeds and src[1]=11 is rejected cleanly. */
static void
test_image_read_predicate_and_bounds(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_uniform img;
	struct drv_gpu_shader_ir_inst insts[7];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;

	memset(&ir, 0, sizeof(ir));
	memset(&img, 0, sizeof(img));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	img.set = 0u;
	img.binding = 0u;
	img.kind = DRV_GPU_IR_UNIFORM_STORAGE_IMAGE;
	img.format = 37u; /* VK_FORMAT_R8G8B8A8_UNORM */

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 1u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	ir.uniforms = &img;
	ir.uniform_count = 1u;

	/* Values 0..2: x, y, layer; value 3: predicate; values 4..7: dst. */
	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[1].op = DRV_GPU_IR_ICONST;
	insts[1].dst = 1u;
	insts[2].op = DRV_GPU_IR_ICONST;
	insts[2].dst = 2u;
	insts[3].op = DRV_GPU_IR_BOOL;
	insts[3].dst = 3u;
	insts[3].immediate = 0xffffffffu;

	insts[4].op = DRV_GPU_IR_IMAGE_READ;
	insts[4].dst = 4u;
	insts[4].src[0] = 0u;
	insts[4].src[1] = 3u;
	insts[4].src[2] = 3u;
	insts[4].location = 0u;
	insts[4].component = 1u;

	/* Keep dst[0] live so IMAGE_READ is not dead-eliminated. */
	insts[5].op = DRV_GPU_IR_STORE_SHARED;
	insts[5].src[0] = 0u;
	insts[5].src[1] = 4u;
	ir.shared_bytes = 16u;

	ir.instructions = insts;
	ir.instruction_count = 6u;
	ir.value_count = 8u;

	opts.registers = 32u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL && prog->word_count > 0u);
	ghci_gsi1_program_free(prog);

	/* Invalid param count (11) with predicate must be refused, not overflow sources[11]. */
	insts[4].src[1] = 11u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
}

/* Verifies BUG-07: >32 constant fragment output channels do not exhaust GSI1_SCRATCH_MAX. */
static void
test_fragment_many_constant_exports(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_io outs[9];
	struct drv_gpu_shader_ir_inst insts[40];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	uint32_t idx = 0u;

	memset(&ir, 0, sizeof(ir));
	memset(outs, 0, sizeof(outs));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	for (i = 0u; i < 8u; i++) {
		outs[i].location = i;
		outs[i].components = 4u;
	}
	outs[8].location = DRV_GPU_IR_LOCATION_FRAG_DEPTH;
	outs[8].components = 1u;

	ir.stage = DRV_GPU_STAGE_FRAGMENT;
	ir.outputs = outs;
	ir.output_count = 9u;

	/* Value 0: non-special constant requiring a scratch reload on every export. */
	insts[idx].op = DRV_GPU_IR_CONST;
	insts[idx].dst = 0u;
	insts[idx].immediate = 0x3e800000u; /* 0.25f */
	idx++;

	for (i = 0u; i < 8u; i++) {
		uint32_t c;
		for (c = 0u; c < 4u; c++) {
			insts[idx].op = DRV_GPU_IR_STORE_OUTPUT;
			insts[idx].location = i;
			insts[idx].component = c;
			insts[idx].src[0] = 0u;
			idx++;
		}
	}
	insts[idx].op = DRV_GPU_IR_STORE_OUTPUT;
	insts[idx].location = DRV_GPU_IR_LOCATION_FRAG_DEPTH;
	insts[idx].component = 0u;
	insts[idx].src[0] = 0u;
	idx++;

	/* Dual-source attachment 0 index 1 (4 more channels -> 37 total). */
	for (i = 0u; i < 4u; i++) {
		insts[idx].op = DRV_GPU_IR_STORE_OUTPUT;
		insts[idx].location = DRV_GPU_IR_LOCATION_SECOND_COLOR;
		insts[idx].component = i;
		insts[idx].src[0] = 0u;
		idx++;
	}

	ir.instructions = insts;
	ir.instruction_count = idx;
	ir.value_count = 1u;

	opts.registers = 32u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL && prog->word_count > 0u);
	ghci_gsi1_program_free(prog);
}

/* Verifies BUG-04: registers extended by extend_body() are retired at LOOP_END. */
static void
test_loop_end_retire(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_io in_io;
	struct drv_gpu_shader_ir_io out_io;
	struct drv_gpu_shader_ir_inst insts[32];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	uint32_t idx = 0u;
	uint32_t val = 0u;

	memset(&ir, 0, sizeof(ir));
	memset(&in_io, 0, sizeof(in_io));
	memset(&out_io, 0, sizeof(out_io));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	in_io.location = 0u;
	in_io.components = 1u;
	out_io.location = 0u;
	out_io.components = 1u;

	ir.stage = DRV_GPU_STAGE_FRAGMENT;
	ir.inputs = &in_io;
	ir.input_count = 1u;
	ir.outputs = &out_io;
	ir.output_count = 1u;

	insts[idx].op = DRV_GPU_IR_LOAD_INPUT;
	insts[idx].dst = val++;
	idx++;

	/* Define 6 independent values before the loop. */
	for (i = 0u; i < 6u; i++) {
		insts[idx].op = DRV_GPU_IR_FADD;
		insts[idx].dst = val++;
		insts[idx].src[0] = 0u;
		insts[idx].src[1] = 0u;
		idx++;
	}

	/* False loop condition so body runs once. */
	insts[idx].op = DRV_GPU_IR_BOOL;
	insts[idx].dst = val++; /* val 7 */
	insts[idx].immediate = 0u;
	idx++;

	insts[idx++].op = DRV_GPU_IR_LOOP_BEGIN;

	/* Read all 6 pre-loop values inside the loop, then never again. */
	uint32_t loop_acc = 1u;
	for (i = 2u; i <= 6u; i++) {
		insts[idx].op = DRV_GPU_IR_FADD;
		insts[idx].dst = val;
		insts[idx].src[0] = loop_acc;
		insts[idx].src[1] = i;
		loop_acc = val++;
		idx++;
	}

	insts[idx].op = DRV_GPU_IR_LOOP_END;
	insts[idx].src[0] = 7u;
	idx++;

	/* After the loop, define 5 new values chained from loop_acc. */
	uint32_t post_acc = loop_acc;
	for (i = 0u; i < 5u; i++) {
		insts[idx].op = DRV_GPU_IR_FADD;
		insts[idx].dst = val;
		insts[idx].src[0] = post_acc;
		insts[idx].src[1] = 0u;
		post_acc = val++;
		idx++;
	}

	insts[idx].op = DRV_GPU_IR_STORE_OUTPUT;
	insts[idx].src[0] = post_acc;
	idx++;

	ir.instructions = insts;
	ir.instruction_count = idx;
	ir.value_count = val;

	/* With 12 registers and no spilling, failing to retire at LOOP_END would run out. */
	opts.registers = 12u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL && prog->scratch_bytes == 0u);
	ghci_gsi1_program_free(prog);
}

/* Verifies BUG-01 (padded compute with barrier keeps EXEC alive) and BUG-08 (hardware_size factoring). */
static void
test_padded_compute_barrier_and_hw_size(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_uniform ssbo;
	struct drv_gpu_shader_ir_inst insts[8];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_bar = 0;
	int found_exec_and_before_bar = 0;

	memset(&ir, 0, sizeof(ir));
	memset(&ssbo, 0, sizeof(ssbo));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ssbo.set = 0u;
	ssbo.binding = 0u;
	ssbo.kind = DRV_GPU_IR_UNIFORM_STORAGE;

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 16u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 256u;
	ir.uses_barrier = 1u;
	ir.uniforms = &ssbo;
	ir.uniform_count = 1u;

	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[0].immediate = 0u;
	insts[1].op = DRV_GPU_IR_BOOL;
	insts[1].dst = 1u;
	insts[1].immediate = 0u;

	insts[2].op = DRV_GPU_IR_LOOP_BEGIN;
	insts[3].op = DRV_GPU_IR_BARRIER;
	insts[3].immediate = DRV_GPU_IR_FENCE_SHARED;
	insts[4].op = DRV_GPU_IR_LOOP_END;
	insts[4].src[0] = 1u;
	insts[5].op = DRV_GPU_IR_STORE_STORAGE;
	insts[5].location = 0u;
	insts[5].src[0] = 0u;
	insts[5].src[1] = 0u;

	ir.instructions = insts;
	ir.instruction_count = 6u;
	ir.value_count = 2u;

	opts.registers = 32u;
	opts.unit_lanes = 64u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);
	TEST_CHECK(prog->hardware_size[0] == 33u);
	TEST_CHECK(prog->hardware_size[1] == 1u);
	TEST_CHECK(prog->hardware_size[2] == 1u);

	/* Prologue must NOT emit exec.and before the loop/barrier. */
	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t w1 = prog->words[2u * i + 1u];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		uint32_t sub = (w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu;

		if (op == GSI1_OP_CUSTOM0 && f3 == GSI1_F3_BAR) {
			found_bar = 1;
			break;
		}
		if (op == GSI1_OP_CUSTOM3 && f3 == GSI1_F3_EXEC && sub == GSI1_EXEC_AND)
			found_exec_and_before_bar = 1;
	}
	TEST_CHECK(found_bar == 1);
	TEST_CHECK(found_exec_and_before_bar == 0);
	ghci_gsi1_program_free(prog);

	/* C-09: GHCI 1.0 padded workgroup factoring must fit product <= 256 (fw/gpu-v001). */
	opts.ghci_minor = 0u;
	opts.unit_lanes = 256u; /* gpu-v001 max 8 warps/SU: need = 225 <= 256 */
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);
	TEST_CHECK(prog->hardware_size[0] <= 256u);
	TEST_CHECK(prog->hardware_size[1] <= 256u);
	TEST_CHECK(prog->hardware_size[2] <= 64u);
	TEST_CHECK((uint64_t)prog->hardware_size[0] * prog->hardware_size[1] * prog->hardware_size[2] >= 225u);
	TEST_CHECK((uint64_t)prog->hardware_size[0] * prog->hardware_size[1] * prog->hardware_size[2] <= 256u);

	/* C-12: Program ends with `end` followed by 8 `nop` (64B padding per §12.3). */
	TEST_CHECK(prog->instruction_count >= 9u);
	{
		uint32_t end_idx = prog->instruction_count - 9u;
		uint32_t end_w0 = prog->words[2u * end_idx];
		uint32_t pad;

		TEST_CHECK((end_w0 & 0x7fu) == GSI1_OP_CUSTOM0);
		TEST_CHECK(((end_w0 >> 12) & 0x7u) == GSI1_F3_END);
		for (pad = 0u; pad < 8u; pad++) {
			uint32_t nw0 = prog->words[2u * (end_idx + 1u + pad)];
			uint32_t nw1 = prog->words[2u * (end_idx + 1u + pad) + 1u];
			TEST_CHECK((nw0 & 0x7fu) == GSI1_OP_CUSTOM3);
			TEST_CHECK(((nw0 >> 12) & 0x7u) == GSI1_F3_NOP);
			TEST_CHECK(nw1 == 0u);
		}
	}
	ghci_gsi1_program_free(prog);

	/* C-12: ghci_gsi1_empty_fragment() must ALSO include 8 trailing NOPs (64B). */
	{
		struct ghci_gsi1_program *ef = NULL;
		uint32_t pad;

		TEST_CHECK(ghci_gsi1_empty_fragment(&ef) == 0 && ef != NULL);
		TEST_CHECK(ef->instruction_count == 11u);
		TEST_CHECK((ef->words[2u * 2u] & 0x7fu) == GSI1_OP_CUSTOM0);
		TEST_CHECK(((ef->words[2u * 2u] >> 12) & 0x7u) == GSI1_F3_END);
		for (pad = 0u; pad < 8u; pad++) {
			uint32_t nw0 = ef->words[2u * (3u + pad)];
			uint32_t nw1 = ef->words[2u * (3u + pad) + 1u];
			TEST_CHECK((nw0 & 0x7fu) == GSI1_OP_CUSTOM3);
			TEST_CHECK(((nw0 >> 12) & 0x7u) == GSI1_F3_NOP);
			TEST_CHECK(nw1 == 0u);
		}
		ghci_gsi1_program_free(ef);
	}

	/* C-09: GHCI 1.0 with unit_lanes = 1088 cannot fit product <= 256 -> refused. */
	opts.ghci_minor = 0u;
	opts.unit_lanes = 1088u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
	TEST_CHECK(prog == NULL);

	/* C-09: GHCI 1.1+ must NOT pad compute workgroups even when unit_lanes > local_size. */
	opts.ghci_minor = 1u;
	opts.unit_lanes = 1088u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);
	TEST_CHECK(prog->hardware_size[0] == 16u);
	TEST_CHECK(prog->hardware_size[1] == 1u);
	TEST_CHECK(prog->hardware_size[2] == 1u);
	ghci_gsi1_program_free(prog);

	/* N-C1: Boundary constants 0x1FF7FF (addi), 0x1FF800..0x1FFFFF (must use movi,
	 * never wrap by -2^22!), -2099200 (addi), -2099201 (movi). */
	{
		static const uint32_t k_imm_vals[] = {
			0x001FF7FFu, 0x001FF800u, 0x001FFFFFu,
			(uint32_t)-2099200, (uint32_t)-2099201
		};
		static const int k_expect_movi[] = { 0, 1, 1, 0, 1 };
		size_t ci;

		for (ci = 0; ci < sizeof(k_imm_vals) / sizeof(k_imm_vals[0]); ci++) {
			struct drv_gpu_shader_ir cir;
			struct drv_gpu_shader_ir_uniform cssbo;
			struct drv_gpu_shader_ir_inst cinsts[3];
			struct ghci_gsi1_options copts;
			struct ghci_gsi1_program *cprog = NULL;
			uint32_t idx;
			int saw_exact = 0;

			memset(&cir, 0, sizeof(cir));
			memset(&cssbo, 0, sizeof(cssbo));
			memset(cinsts, 0, sizeof(cinsts));
			memset(&copts, 0, sizeof(copts));
			cssbo.set = 0u;
			cssbo.binding = 0u;
			cssbo.kind = DRV_GPU_IR_UNIFORM_STORAGE;
			cinsts[0].op = DRV_GPU_IR_CONST;
			cinsts[0].dst = 1u;
			cinsts[0].immediate = k_imm_vals[ci];
			cinsts[1].op = DRV_GPU_IR_CONST;
			cinsts[1].dst = 2u;
			cinsts[1].immediate = 0u;
			cinsts[2].op = DRV_GPU_IR_STORE_STORAGE;
			cinsts[2].location = 0u;
			cinsts[2].src[0] = 2u;
			cinsts[2].src[1] = 1u;
			cir.stage = DRV_GPU_STAGE_COMPUTE;
			cir.local_size[0] = 1u;
			cir.local_size[1] = 1u;
			cir.local_size[2] = 1u;
			cir.value_count = 3u;
			cir.uniform_count = 1u;
			cir.uniforms = &cssbo;
			cir.instruction_count = 3u;
			cir.instructions = cinsts;
			copts.registers = 32u;
			copts.ghci_minor = 1u;

			TEST_CHECK(ghci_gsi1_compile_ir(&cir, &copts, &cprog, &diag) == 0 && cprog != NULL);
			for (idx = 0u; idx < cprog->instruction_count; idx++) {
				uint32_t w0 = cprog->words[2u * idx];
				uint32_t w1 = cprog->words[2u * idx + 1u];
				uint32_t op = w0 & 0x7fu;
				if (k_expect_movi[ci]) {
					if (op == GSI1_OP_LUI) {
						uint32_t dec = (w0 & ~0xfffu) | ((w1 >> GSI1_W1_MOVI_SHIFT) & 0xfffu);
						if (dec == k_imm_vals[ci])
							saw_exact = 1;
					}
				} else if (op == GSI1_OP_OPIMM && ((w0 >> 12) & 0x7u) == GSI1_F3_ADD) {
					int32_t lo = (int32_t)((w0 >> 20) & 0xfffu);
					int32_t hi = (int32_t)((w1 >> 22) & 0x3ffu);
					if (lo >= 0x800)
						lo -= 0x1000;
					if (hi >= 0x200)
						hi -= 0x400;
					if ((uint32_t)(lo + (hi << 12)) == k_imm_vals[ci])
						saw_exact = 1;
				}
			}
			TEST_CHECK(saw_exact == 1);
			ghci_gsi1_program_free(cprog);
		}
	}

	/* C-15: Program exceeding 2^pc_bits instructions is refused cleanly. */
	opts.pc_bits = 3u; /* 2^3 = 8 instructions, cannot fit end + 8 nop */
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
	TEST_CHECK(prog == NULL);

	/* C-08 + C-13: SAMPLE_MASK export sets DISCARD; EarlyFragmentTests suppresses DEPTH_EXPORT;
	 * SSBO store in fragment shader sets SIDE_EFFECTS. */
	{
		struct drv_gpu_shader_ir fir;
		struct drv_gpu_shader_ir_uniform fssbo;
		struct drv_gpu_shader_ir_io fout[2];
		struct drv_gpu_shader_ir_inst finsts[6];
		struct ghci_gsi1_options fopts;

		memset(&fir, 0, sizeof(fir));
		memset(&fssbo, 0, sizeof(fssbo));
		memset(fout, 0, sizeof(fout));
		memset(finsts, 0, sizeof(finsts));
		memset(&fopts, 0, sizeof(fopts));

		fssbo.set = 0u;
		fssbo.binding = 0u;
		fssbo.kind = DRV_GPU_IR_UNIFORM_STORAGE;
		fout[0].location = DRV_GPU_IR_LOCATION_FRAG_DEPTH;
		fout[0].components = 1u;
		fout[1].location = DRV_GPU_IR_LOCATION_SAMPLE_MASK;
		fout[1].components = 1u;

		fir.stage = DRV_GPU_STAGE_FRAGMENT;
		fir.early_fragment_tests = 1u;
		fir.uniforms = &fssbo;
		fir.uniform_count = 1u;
		fir.outputs = fout;
		fir.output_count = 2u;
		fir.instructions = finsts;
		fir.instruction_count = 5u;
		fir.value_count = 2u;

		finsts[0].op = DRV_GPU_IR_ICONST;
		finsts[0].dst = 0u;
		finsts[0].immediate = 0u;
		finsts[1].op = DRV_GPU_IR_ICONST;
		finsts[1].dst = 1u;
		finsts[1].immediate = 1u;
		finsts[2].op = DRV_GPU_IR_STORE_STORAGE;
		finsts[2].location = 0u;
		finsts[2].src[0] = 0u;
		finsts[2].src[1] = 1u;
		finsts[3].op = DRV_GPU_IR_STORE_OUTPUT;
		finsts[3].location = DRV_GPU_IR_LOCATION_FRAG_DEPTH;
		finsts[3].src[0] = 0u;
		finsts[4].op = DRV_GPU_IR_STORE_OUTPUT;
		finsts[4].location = DRV_GPU_IR_LOCATION_SAMPLE_MASK;
		finsts[4].src[0] = 1u;

		fopts.registers = 32u;
		fopts.ghci_minor = 1u;
		prog = NULL;
		TEST_CHECK(ghci_gsi1_compile_ir(&fir, &fopts, &prog, &diag) == 0);
		TEST_CHECK(prog != NULL);
		TEST_CHECK((prog->flags & GHCI_GSI1_FLAG_DISCARD) != 0u);
		TEST_CHECK((prog->flags & GHCI_GSI1_FLAG_SIDE_EFFECTS) != 0u);
		TEST_CHECK((prog->flags & GHCI_GSI1_FLAG_FORCE_EARLY_TESTS) != 0u);
		TEST_CHECK((prog->flags & GHCI_GSI1_FLAG_DEPTH_EXPORT) == 0u);
		ghci_gsi1_program_free(prog);
	}
}

/* Verifies OPT-04 (KILL kept, IMUL/IEQ/SIN optimized) and OPT-06 (large pow2 IMUL -> slli). */
static void
test_optimize_kill_and_pow2_imul(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir optimized;
	struct drv_gpu_shader_optimize_options opt_opts;
	struct drv_gpu_shader_ir_io in_io;
	struct drv_gpu_shader_ir_io out_io;
	struct drv_gpu_shader_ir_inst insts[8];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_kill = 0;

	memset(&ir, 0, sizeof(ir));
	memset(&optimized, 0, sizeof(optimized));
	memset(&opt_opts, 0, sizeof(opt_opts));
	memset(&in_io, 0, sizeof(in_io));
	memset(&out_io, 0, sizeof(out_io));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	in_io.location = 0u;
	in_io.components = 1u;
	out_io.location = 0u;
	out_io.components = 1u;

	ir.stage = DRV_GPU_STAGE_FRAGMENT;
	ir.inputs = &in_io;
	ir.input_count = 1u;
	ir.outputs = &out_io;
	ir.output_count = 1u;

	insts[0].op = DRV_GPU_IR_LOAD_INPUT;
	insts[0].dst = 0u;
	insts[1].op = DRV_GPU_IR_ICONST;
	insts[1].dst = 1u;
	insts[1].immediate = 0x40000000u; /* 2^30 > 22-bit signed imm */
	insts[2].op = DRV_GPU_IR_IMUL;
	insts[2].dst = 2u;
	insts[2].src[0] = 0u;
	insts[2].src[1] = 1u;
	insts[3].op = DRV_GPU_IR_IEQ;
	insts[3].dst = 3u;
	insts[3].src[0] = 2u;
	insts[3].src[1] = 1u;
	insts[4].op = DRV_GPU_IR_KILL;
	insts[4].src[0] = 3u;
	insts[5].op = DRV_GPU_IR_SIN;
	insts[5].dst = 4u;
	insts[5].src[0] = 0u;
	insts[6].op = DRV_GPU_IR_STORE_OUTPUT;
	insts[6].src[0] = 4u;

	ir.instructions = insts;
	ir.instruction_count = 7u;
	ir.value_count = 5u;

	opt_opts.runs_every_block = 1u;
	opt_opts.simplify = 1u;
	memset(opt_opts.needed, 1u, sizeof(opt_opts.needed));
	TEST_CHECK(drv_gpu_shader_optimize(&ir, &opt_opts, &optimized) == 0);
	TEST_CHECK(optimized.instructions != NULL);
	for (i = 0u; i < optimized.instruction_count; i++) {
		if (optimized.instructions[i].op == DRV_GPU_IR_KILL)
			found_kill = 1;
	}
	TEST_CHECK(found_kill == 1);
	free(optimized.instructions);

	opts.registers = 32u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);
	TEST_CHECK((prog->flags & GHCI_GSI1_FLAG_DISCARD) != 0u);
	ghci_gsi1_program_free(prog);
}

/* Verifies RC-02: LOAD_SYSTEM(LOCAL_ID_Y) forced to a register via MOVE in (1, 16, 1) writes dst. */
static void
test_local_id_move_register(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_inst insts[7];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_lidn_mov = 0;

	memset(&ir, 0, sizeof(ir));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 1u;
	ir.local_size[1] = 16u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 16u;

	/* Value 0 defined by LOAD_SYSTEM(LOCAL_ID_Y) and rewritten by MOVE -> GSI1_VALUE_REGISTER. */
	insts[0].op = DRV_GPU_IR_LOAD_SYSTEM;
	insts[0].dst = 0u;
	insts[0].component = DRV_GPU_IR_SYSTEM_LOCAL_ID_Y;
	insts[1].op = DRV_GPU_IR_ICONST;
	insts[1].dst = 1u;
	insts[1].immediate = 0u;
	insts[2].op = DRV_GPU_IR_BOOL;
	insts[2].dst = 2u;
	insts[2].immediate = 0u;
	insts[3].op = DRV_GPU_IR_LOOP_BEGIN;
	insts[4].op = DRV_GPU_IR_STORE_SHARED;
	insts[4].src[0] = 1u;
	insts[4].src[1] = 0u;
	insts[5].op = DRV_GPU_IR_MOVE;
	insts[5].dst = 0u;
	insts[5].src[0] = 1u;
	insts[6].op = DRV_GPU_IR_LOOP_END;
	insts[6].src[0] = 2u;

	ir.instructions = insts;
	ir.instruction_count = 7u;
	ir.value_count = 3u;

	opts.registers = 32u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL && prog->instruction_count > 0u);

	/* First instruction must copy GSI1_LIDN into r0 (addi r0, lidn, 0). */
	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t w1 = prog->words[2u * i + 1u];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		uint32_t rs1 = ((w0 >> GSI1_W0_RS1_SHIFT) & 0x1fu) |
			       ((((w1 >> GSI1_W1_RS1_SHIFT) & 0x3u)) << 5);

		if (op == GSI1_OP_OPIMM && f3 == GSI1_F3_ADD && rs1 == GSI1_LIDN) {
			found_lidn_mov = 1;
			break;
		}
	}
	TEST_CHECK(found_lidn_mov == 1);
	ghci_gsi1_program_free(prog);
}

/* Verifies RC-03: predicated LOAD_STORAGE in a padded compute shader with barrier in loop clamps when robust_buffer_access == 0. */
static void
test_padded_compute_predicated_load_storage(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_uniform ssbo;
	struct drv_gpu_shader_ir_inst insts[8];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_minu = 0;

	memset(&ir, 0, sizeof(ir));
	memset(&ssbo, 0, sizeof(ssbo));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ssbo.set = 0u;
	ssbo.binding = 0u;
	ssbo.kind = DRV_GPU_IR_UNIFORM_STORAGE;

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 16u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 256u;
	ir.uses_barrier = 1u;
	ir.uniforms = &ssbo;
	ir.uniform_count = 1u;

	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[0].immediate = 0u;
	insts[1].op = DRV_GPU_IR_BOOL;
	insts[1].dst = 1u;
	insts[1].immediate = 0xffffffffu;
	insts[2].op = DRV_GPU_IR_BOOL;
	insts[2].dst = 3u;
	insts[2].immediate = 0u;
	insts[3].op = DRV_GPU_IR_LOAD_STORAGE;
	insts[3].dst = 2u;
	insts[3].location = 0u;
	insts[3].component = 1u; /* predicated */
	insts[3].src[0] = 0u;
	insts[3].src[1] = 1u;
	insts[4].op = DRV_GPU_IR_LOOP_BEGIN;
	insts[5].op = DRV_GPU_IR_BARRIER;
	insts[5].immediate = DRV_GPU_IR_FENCE_SHARED;
	insts[6].op = DRV_GPU_IR_LOOP_END;
	insts[6].src[0] = 3u;
	insts[7].op = DRV_GPU_IR_STORE_SHARED;
	insts[7].src[0] = 0u;
	insts[7].src[1] = 2u;

	ir.instructions = insts;
	ir.instruction_count = 8u;
	ir.value_count = 4u;

	opts.registers = 32u;
	opts.unit_lanes = 64u;
	opts.robust_buffer_access = 0u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);

	/* Clamping emits minu (GSI1_OP_OP, GSI1_F3_MINU, GSI1_F7_MINMAX). */
	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		uint32_t f7 = (w0 >> 25) & 0x7fu;

		if (op == GSI1_OP_OP && f3 == GSI1_F3_MINU && f7 == GSI1_F7_MINMAX) {
			found_minu = 1;
			break;
		}
	}
	TEST_CHECK(found_minu == 1);
	ghci_gsi1_program_free(prog);
}

/* Verifies L2: padded compute with barrier outside loop uses exec.and and does not clamp LOAD_STORAGE. */
static void
test_padded_compute_barrier_outside_loop(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_uniform ssbo;
	struct drv_gpu_shader_ir_inst insts[5];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_exec_and_before_bar = 0;
	int found_minu = 0;

	memset(&ir, 0, sizeof(ir));
	memset(&ssbo, 0, sizeof(ssbo));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ssbo.set = 0u;
	ssbo.binding = 0u;
	ssbo.kind = DRV_GPU_IR_UNIFORM_STORAGE;

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 16u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 256u;
	ir.uses_barrier = 1u;
	ir.uniforms = &ssbo;
	ir.uniform_count = 1u;

	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[0].immediate = 0u;
	insts[1].op = DRV_GPU_IR_BOOL;
	insts[1].dst = 1u;
	insts[1].immediate = 0xffffffffu;
	insts[2].op = DRV_GPU_IR_LOAD_STORAGE;
	insts[2].dst = 2u;
	insts[2].location = 0u;
	insts[2].component = 1u;
	insts[2].src[0] = 0u;
	insts[2].src[1] = 1u;
	insts[3].op = DRV_GPU_IR_BARRIER;
	insts[3].immediate = DRV_GPU_IR_FENCE_SHARED;
	insts[4].op = DRV_GPU_IR_STORE_SHARED;
	insts[4].src[0] = 0u;
	insts[4].src[1] = 2u;

	ir.instructions = insts;
	ir.instruction_count = 5u;
	ir.value_count = 3u;

	opts.registers = 32u;
	opts.unit_lanes = 64u;
	opts.robust_buffer_access = 0u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);

	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t w1 = prog->words[2u * i + 1u];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		uint32_t f7 = (w0 >> 25) & 0x7fu;
		uint32_t sub = (w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu;

		if (op == GSI1_OP_CUSTOM3 && f3 == GSI1_F3_EXEC && sub == GSI1_EXEC_AND)
			found_exec_and_before_bar = 1;
		if (op == GSI1_OP_OP && f3 == GSI1_F3_MINU && f7 == GSI1_F7_MINMAX)
			found_minu = 1;
	}
	TEST_CHECK(found_exec_and_before_bar == 1);
	TEST_CHECK(found_minu == 0);
	ghci_gsi1_program_free(prog);
}

/* Verifies R2 / L3: padded_active applies modulo on the last axis (y in 2D, z in 3D). */
static void
test_padded_compute_local_id_modulo(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_inst insts[7];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_and_mask = 0;

	memset(&ir, 0, sizeof(ir));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	/* 2D group {8, 4, 1} with barrier in loop: y must be masked/modulo'd by 4. */
	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 8u;
	ir.local_size[1] = 4u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 256u;
	ir.uses_barrier = 1u;

	insts[0].op = DRV_GPU_IR_LOAD_SYSTEM;
	insts[0].dst = 0u;
	insts[0].component = DRV_GPU_IR_SYSTEM_LOCAL_ID_Y;
	insts[1].op = DRV_GPU_IR_ICONST;
	insts[1].dst = 1u;
	insts[1].immediate = 0u;
	insts[2].op = DRV_GPU_IR_BOOL;
	insts[2].dst = 2u;
	insts[2].immediate = 0u;
	insts[3].op = DRV_GPU_IR_LOOP_BEGIN;
	insts[4].op = DRV_GPU_IR_BARRIER;
	insts[4].immediate = DRV_GPU_IR_FENCE_SHARED;
	insts[5].op = DRV_GPU_IR_LOOP_END;
	insts[5].src[0] = 2u;
	insts[6].op = DRV_GPU_IR_STORE_SHARED;
	insts[6].src[0] = 1u;
	insts[6].src[1] = 0u;

	ir.instructions = insts;
	ir.instruction_count = 7u;
	ir.value_count = 3u;

	opts.registers = 32u;
	opts.unit_lanes = 64u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);

	/* emit_divide_constant(remainder=1) for pow2 4 emits ANDI(..., 3). */
	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		int32_t imm = (int32_t)w0 >> 20;

		if (op == GSI1_OP_OPIMM && f3 == GSI1_F3_AND && imm == 3) {
			found_and_mask = 1;
			break;
		}
	}
	TEST_CHECK(found_and_mask == 1);
	ghci_gsi1_program_free(prog);

	/* 3D group {4, 4, 2} with barrier in loop: z must be masked/modulo'd by 2. */
	ir.local_size[0] = 4u;
	ir.local_size[1] = 4u;
	ir.local_size[2] = 2u;
	insts[0].component = DRV_GPU_IR_SYSTEM_LOCAL_ID_Z;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);
	found_and_mask = 0;
	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		int32_t imm = (int32_t)w0 >> 20;

		if (op == GSI1_OP_OPIMM && f3 == GSI1_F3_AND && imm == 1) {
			found_and_mask = 1;
			break;
		}
	}
	TEST_CHECK(found_and_mask == 1);
	ghci_gsi1_program_free(prog);
}

/* Verifies compute workgroup limits: {256, 256, 64} and <= 256 total invocations. */
static void
test_compute_workgroup_256_limit(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_inst insts[1];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;

	memset(&ir, 0, sizeof(ir));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[0].immediate = 0u;
	ir.instructions = insts;
	ir.instruction_count = 1u;
	ir.value_count = 1u;
	opts.registers = 32u;

	/* {16, 16, 1} = 256 invocations -> allowed. */
	ir.local_size[0] = 16u;
	ir.local_size[1] = 16u;
	ir.local_size[2] = 1u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	ghci_gsi1_program_free(prog);

	/* {16, 16, 2} = 512 invocations -> refused. */
	ir.local_size[0] = 16u;
	ir.local_size[1] = 16u;
	ir.local_size[2] = 2u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
	TEST_CHECK(prog == NULL);

	/* {1, 1, 65} -> z > 64 -> refused. */
	ir.local_size[0] = 1u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 65u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
	TEST_CHECK(prog == NULL);

	/* {257, 1, 1} -> x > 256 -> refused. */
	ir.local_size[0] = 257u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) != 0);
	TEST_CHECK(prog == NULL);
}

/* Verifies constant shift amounts >= 32 (and >= 2048) are masked to 5 bits in immediate form. */
static void
test_constant_shift_mask(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_inst insts[6];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_slli_5 = 0;
	int found_srli_5 = 0;
	int found_srai_5 = 0;

	memset(&ir, 0, sizeof(ir));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 1u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 16u;

	insts[0].op = DRV_GPU_IR_LOAD_SYSTEM;
	insts[0].dst = 0u;
	insts[0].component = DRV_GPU_IR_SYSTEM_LOCAL_ID_X;
	insts[1].op = DRV_GPU_IR_ICONST;
	insts[1].dst = 1u;
	insts[1].immediate = 0x1005u; /* >= 2048, masked to 5 */
	insts[2].op = DRV_GPU_IR_SHL;
	insts[2].dst = 2u;
	insts[2].src[0] = 0u;
	insts[2].src[1] = 1u;
	insts[3].op = DRV_GPU_IR_SHR;
	insts[3].dst = 3u;
	insts[3].src[0] = 2u;
	insts[3].src[1] = 1u;
	insts[4].op = DRV_GPU_IR_ASR;
	insts[4].dst = 4u;
	insts[4].src[0] = 3u;
	insts[4].src[1] = 1u;
	insts[5].op = DRV_GPU_IR_STORE_SHARED;
	insts[5].src[0] = 0u;
	insts[5].src[1] = 4u;

	ir.instructions = insts;
	ir.instruction_count = 6u;
	ir.value_count = 5u;

	opts.registers = 32u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);

	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		uint32_t shamt = (w0 >> 20) & 0x1fu;
		uint32_t f7 = (w0 >> 25) & 0x7fu;

		if (op == GSI1_OP_OPIMM && shamt == 5u) {
			if (f3 == GSI1_F3_SLL && f7 == GSI1_F7_BASE)
				found_slli_5 = 1;
			else if (f3 == GSI1_F3_SRL && f7 == GSI1_F7_BASE)
				found_srli_5 = 1;
			else if (f3 == GSI1_F3_SRL && f7 == GSI1_F7_ALT)
				found_srai_5 = 1;
		}
	}
	TEST_CHECK(found_slli_5 == 1);
	TEST_CHECK(found_srli_5 == 1);
	TEST_CHECK(found_srai_5 == 1);
	ghci_gsi1_program_free(prog);
}

/* Verifies robust_buffer_access guards LOAD_STORAGE with SLTU + EXEC_AND so bytes < 4 never faults. */
static void
test_storage_robust_size0_guard(void)
{
	struct drv_gpu_shader_ir ir;
	struct drv_gpu_shader_ir_uniform ssbo;
	struct drv_gpu_shader_ir_inst insts[3];
	struct ghci_gsi1_options opts;
	struct ghci_gsi1_program *prog;
	struct ghci_gsi1_diagnostic diag;
	uint32_t i;
	int found_sltu_4 = 0;
	int found_exec_and = 0;

	memset(&ir, 0, sizeof(ir));
	memset(&ssbo, 0, sizeof(ssbo));
	memset(insts, 0, sizeof(insts));
	memset(&opts, 0, sizeof(opts));
	memset(&diag, 0, sizeof(diag));

	ssbo.set = 0u;
	ssbo.binding = 0u;
	ssbo.kind = DRV_GPU_IR_UNIFORM_STORAGE;

	ir.stage = DRV_GPU_STAGE_COMPUTE;
	ir.local_size[0] = 1u;
	ir.local_size[1] = 1u;
	ir.local_size[2] = 1u;
	ir.shared_bytes = 16u;
	ir.uniforms = &ssbo;
	ir.uniform_count = 1u;

	insts[0].op = DRV_GPU_IR_ICONST;
	insts[0].dst = 0u;
	insts[0].immediate = 0u;
	insts[1].op = DRV_GPU_IR_LOAD_STORAGE;
	insts[1].dst = 1u;
	insts[1].location = 0u;
	insts[1].src[0] = 0u;
	insts[2].op = DRV_GPU_IR_STORE_SHARED;
	insts[2].src[0] = 0u;
	insts[2].src[1] = 1u;

	ir.instructions = insts;
	ir.instruction_count = 3u;
	ir.value_count = 2u;

	opts.registers = 32u;
	opts.robust_buffer_access = 1u;
	prog = NULL;
	TEST_CHECK(ghci_gsi1_compile_ir(&ir, &opts, &prog, &diag) == 0);
	TEST_CHECK(prog != NULL);

	for (i = 0u; i < prog->instruction_count; i++) {
		uint32_t w0 = prog->words[2u * i];
		uint32_t w1 = prog->words[2u * i + 1u];
		uint32_t op = w0 & 0x7fu;
		uint32_t f3 = (w0 >> 12) & 0x7u;
		int32_t imm = (int32_t)w0 >> 20;
		uint32_t sub = (w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu;

		if (op == GSI1_OP_OPIMM && f3 == GSI1_F3_SLTU && imm == 4)
			found_sltu_4 = 1;
		if (op == GSI1_OP_CUSTOM3 && f3 == GSI1_F3_EXEC && sub == GSI1_EXEC_AND)
			found_exec_and = 1;
	}
	TEST_CHECK(found_sltu_4 == 1);
	TEST_CHECK(found_exec_and == 1);
	ghci_gsi1_program_free(prog);
}
