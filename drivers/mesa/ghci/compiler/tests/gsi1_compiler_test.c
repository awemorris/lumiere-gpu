/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1_compiler_test.c: host unit tests for the Mesa NIR -> GSI1 compiler
 * backend, decoding and verifying generated 64-bit GSI1 machine words.
 */

#include <stdio.h>
#include <stdlib.h>

#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "ghci/gsi1_isa.h"

#include "gsi1.h"

#define TEST_CHECK(cond) do { \
   if (!(cond)) { \
      fprintf(stderr, "TEST_CHECK failed at %s:%d: %s\n", \
              __FILE__, __LINE__, #cond); \
      abort(); \
   } \
} while (0)

static uint32_t
dec_rd(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   return ((w0 >> GSI1_W0_RD_SHIFT) & 0x1fu) |
          (((w1 >> GSI1_W1_RD_SHIFT) & 0x3u) << 5);
}

static uint32_t
dec_rs1(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   return ((w0 >> GSI1_W0_RS1_SHIFT) & 0x1fu) |
          (((w1 >> GSI1_W1_RS1_SHIFT) & 0x3u) << 5);
}

static uint32_t
dec_rs2(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   return ((w0 >> GSI1_W0_RS2_SHIFT) & 0x1fu) |
          (((w1 >> GSI1_W1_RS2_SHIFT) & 0x3u) << 5);
}

/*
 * C-01 regression test: software zero_initialize_shared_memory prologue must
 * register its loop in p.loops so cond never aliases lds_lim or off or step.
 */
static void
test_c01_zero_init_workgroup_mem(uint32_t unit_lanes)
{
   const nir_shader_compiler_options *nir_opts = gsi1_nir_options_ex(true);
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                  nir_opts, "zero_init_cs");
   b.shader->info.workgroup_size[0] = 8;
   b.shader->info.workgroup_size[1] = 1;
   b.shader->info.workgroup_size[2] = 1;
   b.shader->info.shared_size = 256;
   b.shader->info.zero_initialize_shared_memory = true;

   /* Read shared[0] so the shader is non-trivial. */
   nir_def *off = nir_imm_int(&b, 0);
   nir_def *val = nir_load_shared(&b, 1, 32, off);
   nir_store_shared(&b, val, off, .write_mask = 1);

   struct gsi1_compile_options opts = {
      .max_regs = 32,
      .is_v11 = true,
      .has_zero_init_wg_mem = false,
      .unit_lanes = unit_lanes,
      .max_wg_invocations = 256,
   };

   TEST_CHECK(gsi1_lower_nir(b.shader, &opts));

   struct gsi1_binary bin = {0};
   char *err = NULL;
   bool ok = gsi1_compile(b.shader, &opts, &bin, &err);
   if (!ok) {
      fprintf(stderr, "compile failed: %s\n", err ? err : "(null)");
      free(err);
   }
   TEST_CHECK(ok);
   TEST_CHECK(bin.code != NULL && bin.info.instr_count > 8);

   /* Locate the zero-init loop pattern: sltu cond, off, lds_lim -> exec.and -> bexz -> sts -> add -> j */
   bool found_loop = false;
   for (unsigned i = 0; i + 5 < bin.info.instr_count; i++) {
      uint64_t i_sltu = bin.code[i];
      uint64_t i_and  = bin.code[i + 1];
      uint64_t i_bexz = bin.code[i + 2];
      uint64_t i_sts  = bin.code[i + 3];
      uint64_t i_add  = bin.code[i + 4];
      uint64_t i_j    = bin.code[i + 5];

      uint32_t op0 = (uint32_t)i_sltu & 0x7fu;
      uint32_t f30 = ((uint32_t)i_sltu >> 12) & 0x7u;
      uint32_t op1 = (uint32_t)i_and & 0x7fu;
      uint32_t op2 = (uint32_t)i_bexz & 0x7fu;
      uint32_t op3 = (uint32_t)i_sts & 0x7fu;
      uint32_t op4 = (uint32_t)i_add & 0x7fu;
      uint32_t op5 = (uint32_t)i_j & 0x7fu;

      if (op0 == GSI1_OP_OP && f30 == GSI1_F3_SLTU &&
          op1 == GSI1_OP_CUSTOM3 &&
          op2 == GSI1_OP_BRANCH &&
          op3 == GSI1_OP_CUSTOM0 &&
          op4 == GSI1_OP_OP &&
          op5 == GSI1_OP_BRANCH) {
         uint32_t r_cond = dec_rd(i_sltu);
         uint32_t r_off = dec_rs1(i_sltu);
         uint32_t r_lim = dec_rs2(i_sltu);
         uint32_t r_add_rd = dec_rd(i_add);
         uint32_t r_add_rs1 = dec_rs1(i_add);
         uint32_t r_step = dec_rs2(i_add);

         /* C-01: cond MUST NOT alias lds_lim, off, or step! */
         TEST_CHECK(r_cond != r_lim);
         TEST_CHECK(r_cond != r_off);
         TEST_CHECK(r_cond != r_step);
         TEST_CHECK(r_off != r_lim);
         TEST_CHECK(r_off != r_step);
         TEST_CHECK(r_lim != r_step);
         TEST_CHECK(r_add_rd == r_off);
         TEST_CHECK(r_add_rs1 == r_off);
         found_loop = true;
         break;
      }
   }
   TEST_CHECK(found_loop);

   gsi1_binary_finish(&bin);
   ralloc_free(b.shader);
}

int
main(void)
{
   glsl_type_singleton_init_or_ref();
   test_c01_zero_init_workgroup_mem(0);
   test_c01_zero_init_workgroup_mem(64);
   glsl_type_singleton_decref();
   printf("gsi1_compiler_test: ALL PASSED\n");
   return 0;
}
