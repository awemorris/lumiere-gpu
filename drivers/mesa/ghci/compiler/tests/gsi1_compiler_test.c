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

static int32_t
sext22(uint32_t lo, uint32_t hi)
{
   int32_t l = (int32_t)(lo & 0xfffu);
   if (l >= 0x800)
      l -= 0x1000;
   int32_t h = (int32_t)(hi & 0x3ffu);
   if (h >= 0x200)
      h -= 0x400;
   return l + (h << 12);
}

static int32_t
dec_imm_i(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   return sext22((w0 >> GSI1_W0_IMM_SHIFT) & 0xfffu,
                 (w1 >> GSI1_W1_IMM_HI_SHIFT) & 0x3ffu);
}

static int32_t
dec_imm_s(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   uint32_t lo = ((w0 >> GSI1_W0_RD_SHIFT) & 0x1fu) |
                 (((w0 >> 25) & 0x7fu) << 5);
   return sext22(lo, (w1 >> GSI1_W1_IMM_HI_SHIFT) & 0x3ffu);
}

static int32_t
dec_imm_b(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   uint32_t lo = (((w0 >> 8) & 0xfu) << 0) |
                 (((w0 >> 25) & 0x3fu) << 4) |
                 (((w0 >> 7) & 0x1u) << 10) |
                 (((w0 >> 31) & 0x1u) << 11);
   return sext22(lo, (w1 >> GSI1_W1_IMM_HI_SHIFT) & 0x3ffu);
}

static uint32_t
dec_imm_u(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   return (w0 & ~0xfffu) | ((w1 >> GSI1_W1_MOVI_SHIFT) & 0xfffu);
}

/*
 * C-01 / C-19 regression test: software zero_initialize_shared_memory prologue
 * must:
 *  1. Run BEFORE any padded-workgroup exec.and mask.
 *  2. Never alias cond/off/lds_lim/step/saved_ex registers.
 *  3. Restore saved_ex with exec.set, then emit fence GSI1_FENCE_SHARED + bar.
 *  4. When executed across all hardware lanes, zero every 4-byte word in
 *     [0, lds_bytes) with zero out-of-bounds writes and clean termination.
 */
static void
test_c01_zero_init_workgroup_mem(uint32_t wg_x, uint32_t wg_y, uint32_t wg_z,
                                 uint32_t shared_bytes, bool is_v11,
                                 uint32_t unit_lanes, uint32_t max_regs)
{
   const nir_shader_compiler_options *nir_opts = gsi1_nir_options_ex(true);
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                  nir_opts, "zero_init_cs");
   b.shader->info.workgroup_size[0] = wg_x;
   b.shader->info.workgroup_size[1] = wg_y;
   b.shader->info.workgroup_size[2] = wg_z;
   b.shader->info.shared_size = shared_bytes;
   b.shader->info.zero_initialize_shared_memory = true;

   /* Read shared[0] so the shader is non-trivial. */
   nir_def *off = nir_imm_int(&b, 0);
   nir_def *val = nir_load_shared(&b, 1, 32, off);
   nir_store_shared(&b, val, off, .write_mask = 1);

   struct gsi1_compile_options opts = {
      .max_regs = max_regs,
      .is_v11 = is_v11,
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
   TEST_CHECK(bin.code != NULL && bin.info.instr_count > 10);

   /* Locate the zero-init loop pattern: sltu cond, off, lds_lim -> exec.and -> bexz -> sts -> add -> j */
   unsigned loop_idx = UINT32_MAX;
   for (unsigned i = 0; i + 8 < bin.info.instr_count; i++) {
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

         /* C-19 (3): Verify exec.set saved_ex -> fence SHARED -> bar follow loop. */
         uint64_t i_set   = bin.code[i + 6];
         uint64_t i_fence = bin.code[i + 7];
         uint64_t i_bar   = bin.code[i + 8];
         TEST_CHECK(((uint32_t)i_set & 0x7fu) == GSI1_OP_CUSTOM3);
         TEST_CHECK((((uint32_t)i_set >> 12) & 0x7u) == 1u);
         TEST_CHECK((((uint32_t)(i_set >> 32) >> GSI1_W1_SUB_SHIFT) & 0x1fu) == 0u); /* EXEC_SET */
         TEST_CHECK(((uint32_t)i_fence & 0x7fu) == GSI1_OP_CUSTOM0);
         TEST_CHECK((((uint32_t)i_fence >> 12) & 0x7u) == 4u); /* FENCE */
         TEST_CHECK((dec_imm_i(i_fence) & GSI1_FENCE_SHARED) == GSI1_FENCE_SHARED);
         TEST_CHECK(((uint32_t)i_bar & 0x7fu) == GSI1_OP_CUSTOM0);
         TEST_CHECK((((uint32_t)i_bar >> 12) & 0x7u) == 5u); /* BAR */

         uint32_t r_saved = dec_rs1(i_set);
         TEST_CHECK(r_saved != r_cond && r_saved != r_off &&
                    r_saved != r_lim && r_saved != r_step);
         loop_idx = i;
         break;
      }
   }
   TEST_CHECK(loop_idx != UINT32_MAX);

   /* C-19 (1): No exec.and (e.g. padded-group lane mask) may precede the loop! */
   for (unsigned i = 0; i < loop_idx; i++) {
      uint32_t w0 = (uint32_t)bin.code[i];
      uint32_t w1 = (uint32_t)(bin.code[i] >> 32);
      uint32_t op = w0 & 0x7fu;
      uint32_t f3 = (w0 >> 12) & 0x7u;
      uint32_t sub = (w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu;
      TEST_CHECK(!(op == GSI1_OP_CUSTOM3 && f3 == 1u && sub == 1u)); /* EXEC_AND */
   }

   /* C-19 (2)/(4): Execute the compiled prologue across all hardware lanes up
    * to BAR and verify every 4-byte word in [0, lds_bytes) is zeroed cleanly. */
   uint32_t hw_lanes = bin.info.hardware_size[0] *
                       bin.info.hardware_size[1] *
                       bin.info.hardware_size[2];
   uint32_t logical_lanes = wg_x * wg_y * wg_z;
   if (!is_v11 && unit_lanes > 32u && logical_lanes <= unit_lanes - 32u)
      TEST_CHECK(hw_lanes > logical_lanes);
   else
      TEST_CHECK(hw_lanes == logical_lanes);

   uint32_t lds_words = bin.info.lds_bytes / 4u;
   TEST_CHECK(lds_words == shared_bytes / 4u);
   uint32_t *lds = malloc(lds_words * sizeof(uint32_t));
   uint32_t *written = calloc(lds_words, sizeof(uint32_t));
   TEST_CHECK(lds != NULL && written != NULL);
   for (uint32_t w = 0; w < lds_words; w++)
      lds[w] = 0xDEADBEEFu;

   /* Simulate warp-by-warp (32 lanes/warp) so SIMT exec & bexz match HW. */
   for (uint32_t wbase = 0; wbase < hw_lanes; wbase += 32u) {
      uint32_t active_lanes = MIN2(32u, hw_lanes - wbase);
      uint32_t init_exec = (active_lanes == 32u) ? 0xFFFFFFFFu : ((1u << active_lanes) - 1u);
      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      for (uint32_t l = 0; l < active_lanes; l++)
         regs[l][GSI1_LIDN] = wbase + l;

      uint32_t exec = init_exec;
      unsigned pc = 0;
      unsigned steps = 0;
      bool reached_bar = false;
      while (pc < bin.info.instr_count && steps++ < 4096u) {
         uint64_t insn = bin.code[pc];
         uint32_t w0 = (uint32_t)insn;
         uint32_t w1 = (uint32_t)(insn >> 32);
         uint32_t op = w0 & 0x7fu;
         uint32_t f3 = (w0 >> 12) & 0x7u;
         uint32_t rd = dec_rd(insn);
         uint32_t rs1 = dec_rs1(insn);
         uint32_t rs2 = dec_rs2(insn);

         if (op == GSI1_OP_LUI) {
            uint32_t imm = dec_imm_u(insn);
            for (uint32_t l = 0; l < active_lanes; l++)
               if (exec & (1u << l))
                  regs[l][rd] = imm;
            pc++;
         } else if (op == GSI1_OP_OPIMM) {
            int32_t imm = dec_imm_i(insn);
            uint32_t sh = (w0 >> GSI1_W0_IMM_SHIFT) & 0x1fu;
            for (uint32_t l = 0; l < active_lanes; l++) {
               if (!(exec & (1u << l)))
                  continue;
               uint32_t a = (rs1 == GSI1_ZERO) ? 0u : regs[l][rs1];
               if (f3 == GSI1_F3_ADD)
                  regs[l][rd] = a + (uint32_t)imm;
               else if (f3 == GSI1_F3_SLL)
                  regs[l][rd] = a << sh;
               else if (f3 == GSI1_F3_SLTU)
                  regs[l][rd] = (a < (uint32_t)imm) ? 1u : 0u;
               else
                  TEST_CHECK(0);
            }
            pc++;
         } else if (op == GSI1_OP_OP) {
            for (uint32_t l = 0; l < active_lanes; l++) {
               if (!(exec & (1u << l)))
                  continue;
               uint32_t a = (rs1 == GSI1_ZERO) ? 0u : regs[l][rs1];
               uint32_t bv = (rs2 == GSI1_ZERO) ? 0u : regs[l][rs2];
               if (f3 == GSI1_F3_ADD)
                  regs[l][rd] = a + bv;
               else if (f3 == GSI1_F3_SLTU)
                  regs[l][rd] = (a < bv) ? 1u : 0u;
               else
                  TEST_CHECK(0);
            }
            pc++;
         } else if (op == GSI1_OP_CUSTOM3) {
            uint32_t sub = (w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu;
            TEST_CHECK(f3 == 1u);
            if (sub == 3u) { /* EXEC_SAVE */
               for (uint32_t l = 0; l < active_lanes; l++)
                  regs[l][rd] = exec;
            } else if (sub == 0u) { /* EXEC_SET */
               exec = regs[0][rs1];
            } else if (sub == 1u) { /* EXEC_AND */
               uint32_t mask = 0u;
               for (uint32_t l = 0; l < active_lanes; l++)
                  if (regs[l][rs1] != 0u)
                     mask |= (1u << l);
               exec &= mask;
            } else {
               TEST_CHECK(0);
            }
            pc++;
         } else if (op == GSI1_OP_BRANCH) {
            int32_t boff = dec_imm_b(insn);
            if (f3 == GSI1_F3_BEXZ) {
               pc = (exec == 0u) ? (unsigned)((int32_t)pc + boff) : (pc + 1u);
            } else if (f3 == GSI1_F3_J) {
               pc = (unsigned)((int32_t)pc + boff);
            } else {
               TEST_CHECK(0);
            }
         } else if (op == GSI1_OP_CUSTOM0) {
            if (f3 == 1u) { /* STS */
               int32_t soff = dec_imm_s(insn);
               for (uint32_t l = 0; l < active_lanes; l++) {
                  if (!(exec & (1u << l)))
                     continue;
                  uint32_t addr = regs[l][rs1] + (uint32_t)soff;
                  uint32_t v = (rs2 == GSI1_ZERO) ? 0u : regs[l][rs2];
                  TEST_CHECK((addr & 3u) == 0u && addr / 4u < lds_words);
                  lds[addr / 4u] = v;
                  written[addr / 4u]++;
               }
               pc++;
            } else if (f3 == 4u) { /* FENCE */
               pc++;
            } else if (f3 == 5u) { /* BAR */
               reached_bar = true;
               break;
            } else {
               TEST_CHECK(0);
            }
         } else {
            TEST_CHECK(0);
         }
      }
      TEST_CHECK(reached_bar);
      TEST_CHECK(exec == init_exec);
   }

   for (uint32_t w = 0; w < lds_words; w++) {
      TEST_CHECK(lds[w] == 0u);
      TEST_CHECK(written[w] == 1u);
   }
   free(lds);
   free(written);

   gsi1_binary_finish(&bin);
   ralloc_free(b.shader);
}

/*
 * C-02 regression test: a value defined inside a loop that crosses the loop
 * end (used after the loop) must stay live over the ENTIRE loop so an earlier
 * all-lane writer (exec.save) cannot share its register.
 */
static void
test_c02_loop_exit_live_range(void)
{
   const nir_shader_compiler_options *nir_opts = gsi1_nir_options_ex(true);
   nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                  nir_opts, "c02_loop");
   b.shader->info.workgroup_size[0] = 32;
   b.shader->info.workgroup_size[1] = 1;
   b.shader->info.workgroup_size[2] = 1;
   b.shader->info.shared_size = 64;

   nir_variable *v_out = nir_local_variable_create(b.impl, glsl_uint_type(), "out");
   nir_store_var(&b, v_out, nir_imm_int(&b, 0), 1);
   nir_def *lid = nir_channel(&b, nir_load_local_invocation_id(&b), 0);

   nir_loop *loop = nir_push_loop(&b);
   /* Inner if before x is defined -> generates exec.save inside the loop. */
   nir_push_if(&b, nir_ieq_imm(&b, nir_iand_imm(&b, lid, 1), 0));
   nir_store_shared(&b, lid, nir_imm_int(&b, 0), .write_mask = 1);
   nir_pop_if(&b, NULL);

   /* x defined inside loop, used after loop via break. */
   nir_def *x = nir_iadd_imm(&b, lid, 7);
   nir_store_var(&b, v_out, x, 1);
   nir_push_if(&b, nir_ine_imm(&b, x, 0));
   nir_jump(&b, nir_jump_break);
   nir_pop_if(&b, NULL);
   nir_pop_loop(&b, loop);

   nir_def *res = nir_load_var(&b, v_out);
   nir_store_shared(&b, res, nir_imm_int(&b, 4), .write_mask = 1);

   struct gsi1_compile_options opts = {
      .max_regs = 32,
      .is_v11 = true,
      .max_wg_invocations = 256,
   };
   TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
   struct gsi1_binary bin = {0};
   char *err = NULL;
   TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, &err));
   TEST_CHECK(bin.code != NULL && bin.info.instr_count > 8);
   gsi1_binary_finish(&bin);
   ralloc_free(b.shader);
}

/*
 * C-03 + C-04 + C-08 + C-09 + C-11 + C-15 tests.
 */
static void
test_c03_c04_c08_c09_c11_c15(void)
{
   const nir_shader_compiler_options *nir_opts = gsi1_nir_options_ex(true);

   /* C-04 + C-08: FS with EarlyFragmentTests + FragDepth + SampleMask ->
    * fs_force_early_tests=true, fs_depth_export=false, fs_discard=true. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                     nir_opts, "c04_c08_fs");
      b.shader->info.fs.early_fragment_tests = true;
      nir_variable *v_depth = nir_variable_create(b.shader, nir_var_shader_out,
                                                  glsl_float_type(), "depth");
      v_depth->data.location = FRAG_RESULT_DEPTH;
      nir_variable *v_sm = nir_variable_create(b.shader, nir_var_shader_out,
                                               glsl_uint_type(), "sm");
      v_sm->data.location = FRAG_RESULT_SAMPLE_MASK;
      nir_store_var(&b, v_depth, nir_imm_float(&b, 0.5f), 1);
      nir_store_var(&b, v_sm, nir_imm_int(&b, 1), 1);

      struct gsi1_compile_options opts = { .max_regs = 32, .is_v11 = true };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      char *err = NULL;
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, &err));
      TEST_CHECK(bin.info.fs_force_early_tests == true);
      TEST_CHECK(bin.info.fs_depth_export == false);
      TEST_CHECK(bin.info.fs_discard == true);

      /* C-15: pc_bits=3 (max 8 insts) must fail cleanly. */
      struct gsi1_binary bin_fail = {0};
      opts.pc_bits = 3;
      TEST_CHECK(!gsi1_compile(b.shader, &opts, &bin_fail, &err));
      free(err);
      err = NULL;

      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* C-09: GHCI 1.1 does NOT pad workgroups; GHCI 1.0 pads within 256x256x64. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                     nir_opts, "c09_pad");
      b.shader->info.workgroup_size[0] = 16;
      b.shader->info.workgroup_size[1] = 1;
      b.shader->info.workgroup_size[2] = 1;
      b.shader->info.shared_size = 128;
      nir_store_shared(&b, nir_imm_int(&b, 1), nir_imm_int(&b, 0), .write_mask = 1);

      struct gsi1_compile_options opts = {
         .max_regs = 32,
         .is_v11 = true,
         .unit_lanes = 1088,
         .max_wg_invocations = 256,
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));

      struct gsi1_binary bin11 = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin11, NULL));
      TEST_CHECK(bin11.info.hardware_size[0] == 16);
      gsi1_binary_finish(&bin11);

      opts.is_v11 = false;
      struct gsi1_binary bin10 = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin10, NULL));
      TEST_CHECK(bin10.info.hardware_size[0] <= 256);
      TEST_CHECK(bin10.info.hardware_size[1] <= 256);
      TEST_CHECK(bin10.info.hardware_size[2] <= 64);
      gsi1_binary_finish(&bin10);
      ralloc_free(b.shader);
   }

   /* C-11: quad_broadcast(val, 2) must save EXEC, set all lanes for qswap, restore EXEC. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                     nir_opts, "c11_qbcast");
      nir_variable *v_out = nir_variable_create(b.shader, nir_var_shader_out,
                                                glsl_vec4_type(), "col");
      v_out->data.location = FRAG_RESULT_DATA0;
      nir_def *fc = nir_channel(&b, nir_load_frag_coord(&b), 0);
      nir_def *qb = nir_quad_broadcast(&b, fc, nir_imm_int(&b, 2));
      nir_store_var(&b, v_out, nir_vec4(&b, qb, qb, qb, qb), 0xf);

      struct gsi1_compile_options opts = {
         .max_regs = 32, .is_v11 = true, .has_subgroup = true
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      /* Verify exec.save -> exec.set -> qswap2 -> exec.set -> qbcast sequence exists. */
      bool found_exec_set_before_qswap = false;
      for (unsigned i = 1; i + 2 < bin.info.instr_count; i++) {
         uint32_t w0 = (uint32_t)bin.code[i];
         uint32_t w1 = (uint32_t)(bin.code[i] >> 32);
         if ((w0 & 0x7fu) == GSI1_OP_CUSTOM1 &&
             ((w0 >> 12) & 0x7u) == GSI1_F3_QD &&
             ((w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu) == GSI1_QD_SWAP2) {
            uint32_t pw0 = (uint32_t)bin.code[i - 1];
            uint32_t nw0 = (uint32_t)bin.code[i + 1];
            if ((pw0 & 0x7fu) == GSI1_OP_CUSTOM3 &&
                (nw0 & 0x7fu) == GSI1_OP_CUSTOM3)
               found_exec_set_before_qswap = true;
         }
      }
      TEST_CHECK(found_exec_set_before_qswap);
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* C-03: 8-bit signed compare (int8_t(-1) < 0) must compile with sign-extend. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                     nir_opts, "c03_int8");
      b.shader->info.workgroup_size[0] = 1;
      b.shader->info.workgroup_size[1] = 1;
      b.shader->info.workgroup_size[2] = 1;
      b.shader->info.shared_size = 16;
      nir_def *raw = nir_load_shared(&b, 1, 8, nir_imm_int(&b, 0));
      nir_def *cmp = nir_ilt(&b, raw, nir_imm_intN_t(&b, 0, 8));
      nir_store_shared(&b, nir_b2i32(&b, cmp), nir_imm_int(&b, 4), .write_mask = 1);

      struct gsi1_compile_options opts = {
         .max_regs = 32, .is_v11 = true, .has_storage_8bit = true,
         .has_int8 = true, .max_wg_invocations = 256,
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }
}

int
main(void)
{
   glsl_type_singleton_init_or_ref();
   test_c01_zero_init_workgroup_mem(8, 1, 1, 256, true, 0, 32);
   test_c01_zero_init_workgroup_mem(8, 1, 1, 256, false, 64, 32);
   test_c01_zero_init_workgroup_mem(8, 8, 2, 1024, true, 0, 16);
   test_c02_loop_exit_live_range();
   test_c03_c04_c08_c09_c11_c15();
   glsl_type_singleton_decref();
   printf("gsi1_compiler_test: ALL PASSED\n");
   return 0;
}
