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

static uint32_t
dec_rs3(uint64_t insn)
{
   uint32_t w0 = (uint32_t)insn;
   uint32_t w1 = (uint32_t)(insn >> 32);
   return ((w0 >> GSI1_W0_RS3_SHIFT) & 0x1fu) |
          (((w1 >> GSI1_W1_RS3_SHIFT) & 0x3u) << 5);
}

static uint32_t
read_src(const uint32_t regs[32][128], uint32_t l, uint32_t r)
{
   if (r == GSI1_ZERO)
      return 0u;
   if (r == GSI1_ONEI)
      return 1u;
   if (r == GSI1_ONE)
      return 0x3f800000u;
   if (r == GSI1_HALF)
      return 0x3f000000u;
   return regs[l][r];
}

/*
 * General single-warp GSI1 interpreter matching spec §12.4..§12.7:
 *  - EXEC_SAVE writes per-lane Boolean (1 if lane in EXEC else 0) to ALL 32 lanes.
 *  - EXEC_SET reads per-lane Boolean from ALL 32 lanes (and asserts non-existent
 *    lanes >= active_lanes are never enabled, §12.2 l.2822).
 *  - Distinguishes ADD vs SUB (funct7), SLL/SRL/SRA, XOR/AND/OR/SLT/SLTU,
 *    SEL, QD (qswap1..3, qbcast), LDS/STS/STSB/STSH, BRANCH, EXP, END.
 */
static bool
exec_warp(const uint64_t *code, unsigned instr_count,
          uint32_t active_lanes, uint32_t init_exec,
          uint32_t regs[32][128],
          uint32_t *lds, uint32_t *written, uint32_t lds_words,
          uint32_t *exp_out, bool stop_at_bar, uint32_t *final_exec)
{
   uint32_t exec = init_exec;
   unsigned pc = 0;
   unsigned steps = 0;
   bool stopped = false;

   for (uint32_t l = 0; l < 32u; l++)
      regs[l][GSI1_LANE] = l;

   while (pc < instr_count && steps++ < 8192u) {
      uint64_t insn = code[pc];
      uint32_t w0 = (uint32_t)insn;
      uint32_t w1 = (uint32_t)(insn >> 32);
      uint32_t op = w0 & 0x7fu;
      uint32_t f3 = (w0 >> 12) & 0x7u;
      uint32_t f7 = (w0 >> GSI1_W0_FUNCT7_SHIFT) & 0x7fu;
      uint32_t sub = (w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu;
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
            uint32_t a = read_src(regs, l, rs1);
            if (f3 == GSI1_F3_ADD)
               regs[l][rd] = a + (uint32_t)imm;
            else if (f3 == GSI1_F3_SLL)
               regs[l][rd] = a << sh;
            else if (f3 == GSI1_F3_SRL)
               regs[l][rd] = (f7 == GSI1_F7_ALT) ? (uint32_t)((int32_t)a >> sh)
                                                 : (a >> sh);
            else if (f3 == GSI1_F3_SLT)
               regs[l][rd] = ((int32_t)a < imm) ? 0xFFFFFFFFu : 0u;
            else if (f3 == GSI1_F3_SLTU)
               regs[l][rd] = (a < (uint32_t)imm) ? 0xFFFFFFFFu : 0u;
            else if (f3 == GSI1_F3_XOR)
               regs[l][rd] = a ^ (uint32_t)imm;
            else if (f3 == GSI1_F3_OR)
               regs[l][rd] = a | (uint32_t)imm;
            else if (f3 == GSI1_F3_AND)
               regs[l][rd] = a & (uint32_t)imm;
            else
               TEST_CHECK(0);
         }
         pc++;
      } else if (op == GSI1_OP_OP) {
         for (uint32_t l = 0; l < active_lanes; l++) {
            if (!(exec & (1u << l)))
               continue;
            uint32_t a = read_src(regs, l, rs1);
            uint32_t bv = read_src(regs, l, rs2);
            if (f7 == GSI1_F7_MULDIV) {
               if (f3 == GSI1_F3_MUL)
                  regs[l][rd] = a * bv;
               else
                  TEST_CHECK(0);
            } else if (f3 == GSI1_F3_ADD)
               regs[l][rd] = (f7 == GSI1_F7_ALT) ? (a - bv) : (a + bv);
            else if (f3 == GSI1_F3_SLT)
               regs[l][rd] = ((int32_t)a < (int32_t)bv) ? 0xFFFFFFFFu : 0u;
            else if (f3 == GSI1_F3_SLTU)
               regs[l][rd] = (a < bv) ? 0xFFFFFFFFu : 0u;
            else if (f3 == GSI1_F3_XOR)
               regs[l][rd] = (f7 == GSI1_F7_ALT) ? ~(a ^ bv) : (a ^ bv);
            else if (f3 == GSI1_F3_OR)
               regs[l][rd] = (f7 == GSI1_F7_ALT) ? (a | ~bv) : (a | bv);
            else if (f3 == GSI1_F3_AND)
               regs[l][rd] = (f7 == GSI1_F7_ALT) ? (a & ~bv) : (a & bv);
            else if (f3 == GSI1_F3_SLL)
               regs[l][rd] = a << (bv & 31u);
            else if (f3 == GSI1_F3_SRL)
               regs[l][rd] = (f7 == GSI1_F7_ALT)
                                ? (uint32_t)((int32_t)a >> (bv & 31u))
                                : (a >> (bv & 31u));
            else
               TEST_CHECK(0);
         }
         pc++;
      } else if (op == GSI1_OP_CUSTOM2) {
         /* Packed / byte sign/zero extend (sext.b / zext.b). */
         TEST_CHECK(f3 == 7u && (f7 == 3u || f7 == 4u));
         unsigned byte_lane = sub & 3u;
         for (uint32_t l = 0; l < active_lanes; l++) {
            if (!(exec & (1u << l)))
               continue;
            uint32_t a = read_src(regs, l, rs1);
            uint8_t bv = (uint8_t)((a >> (byte_lane * 8u)) & 0xffu);
            regs[l][rd] = (f7 == 3u) ? (uint32_t)(int32_t)(int8_t)bv : (uint32_t)bv;
         }
         pc++;
      } else if (op == GSI1_OP_CUSTOM1) {
         if (f3 == GSI1_F3_QD) {
            uint32_t snap[32];
            for (uint32_t l = 0; l < 32u; l++)
               snap[l] = read_src(regs, l, rs1);
            for (uint32_t l = 0; l < active_lanes; l++) {
               if (!(exec & (1u << l)))
                  continue;
               if (sub == GSI1_QD_SWAP1)
                  regs[l][rd] = snap[l ^ 1u];
               else if (sub == GSI1_QD_SWAP2)
                  regs[l][rd] = snap[l ^ 2u];
               else if (sub == GSI1_QD_SWAP3)
                  regs[l][rd] = snap[l ^ 3u];
               else if (sub == GSI1_QD_BCAST)
                  regs[l][rd] = snap[l & ~3u];
               else
                  TEST_CHECK(0);
            }
            pc++;
         } else if (f3 == GSI1_F3_EXP) {
            int32_t target = dec_imm_s(insn);
            if (exp_out && target == (int32_t)GSI1_EXP_COLOR(0, 0)) {
               for (uint32_t l = 0; l < active_lanes; l++)
                  if (exec & (1u << l))
                     exp_out[l] = read_src(regs, l, rs2);
            }
            pc++;
         } else {
            TEST_CHECK(0);
         }
      } else if (op == GSI1_OP_CUSTOM3) {
         if (f3 == 0u) { /* SEL: bitwise (rs1 & rs2) | (~rs1 & rs3) */
            uint32_t rs3 = dec_rs3(insn);
            for (uint32_t l = 0; l < active_lanes; l++) {
               if (!(exec & (1u << l)))
                  continue;
               uint32_t m = read_src(regs, l, rs1);
               uint32_t a = read_src(regs, l, rs2);
               uint32_t b = read_src(regs, l, rs3);
               regs[l][rd] = (m & a) | (~m & b);
            }
         } else if (f3 == 1u) {
            if (sub == 3u) { /* EXEC_SAVE: per-lane Boolean (0xFFFFFFFF / 0) to ALL 32 lanes */
               for (uint32_t l = 0; l < 32u; l++)
                  regs[l][rd] = (exec & (1u << l)) ? 0xFFFFFFFFu : 0u;
            } else if (sub == 0u) { /* EXEC_SET: per-lane Boolean read from ALL 32 lanes */
               uint32_t mask = 0u;
               for (uint32_t l = 0; l < 32u; l++) {
                  if (read_src(regs, l, rs1) != 0u) {
                     /* §12.2 l.2822: MUST NOT enable non-existent lanes. */
                     TEST_CHECK(l < active_lanes);
                     mask |= (1u << l);
                  }
               }
               exec = mask;
            } else if (sub == 1u) { /* EXEC_AND: reads EXEC lanes */
               uint32_t mask = 0u;
               for (uint32_t l = 0; l < active_lanes; l++)
                  if ((exec & (1u << l)) && read_src(regs, l, rs1) != 0u)
                     mask |= (1u << l);
               exec &= mask;
            } else if (sub == 2u) { /* EXEC_OR: reads all 32 lanes */
               uint32_t mask = 0u;
               for (uint32_t l = 0; l < 32u; l++) {
                  if (read_src(regs, l, rs1) != 0u) {
                     TEST_CHECK(l < active_lanes);
                     mask |= (1u << l);
                  }
               }
               exec |= mask;
            } else {
               TEST_CHECK(0);
            }
         } else if (f3 == 7u) { /* NOP */
            /* no-op */
         } else {
            TEST_CHECK(0);
         }
         pc++;
      } else if (op == GSI1_OP_BRANCH) {
         int32_t boff = dec_imm_b(insn);
         if (f3 == GSI1_F3_BEXZ) {
            pc = (exec == 0u) ? (unsigned)((int32_t)pc + boff) : (pc + 1u);
         } else if (f3 == GSI1_F3_BEXNZ) {
            pc = (exec != 0u) ? (unsigned)((int32_t)pc + boff) : (pc + 1u);
         } else if (f3 == GSI1_F3_J) {
            pc = (unsigned)((int32_t)pc + boff);
         } else {
            TEST_CHECK(0);
         }
      } else if (op == GSI1_OP_LOAD) {
         int32_t loff = dec_imm_i(insn);
         for (uint32_t l = 0; l < active_lanes; l++) {
            if (!(exec & (1u << l)))
               continue;
            if (f3 == GSI1_F3_LWC) {
               /* Constant bank word load: set 0 base = VA 0 in unit tests. */
               regs[l][rd] = 0u;
               continue;
            }
            uint32_t addr = read_src(regs, l, rs1) + (uint32_t)loff;
            TEST_CHECK(lds != NULL && (addr / 4u) < lds_words);
            uint32_t w = lds[addr / 4u];
            if (f3 == GSI1_F3_LW) {
               TEST_CHECK((addr & 3u) == 0u);
               regs[l][rd] = w;
            } else if (f3 == GSI1_F3_LBU) {
               regs[l][rd] = (w >> ((addr & 3u) * 8u)) & 0xffu;
            } else if (f3 == GSI1_F3_LHU) {
               regs[l][rd] = (w >> ((addr & 2u) * 8u)) & 0xffffu;
            } else {
               TEST_CHECK(0);
            }
         }
         pc++;
      } else if (op == GSI1_OP_CUSTOM0) {
         if (f3 == 0u) { /* LDS / LDSB / LDSBU / LDSH / LDSHU */
            int32_t loff = dec_imm_i(insn);
            for (uint32_t l = 0; l < active_lanes; l++) {
               if (!(exec & (1u << l)))
                  continue;
               uint32_t addr = read_src(regs, l, rs1) + (uint32_t)loff;
               TEST_CHECK(lds != NULL && addr / 4u < lds_words);
               uint32_t w = lds[addr / 4u];
               if (sub == 0u) {
                  TEST_CHECK((addr & 3u) == 0u);
                  regs[l][rd] = w;
               } else if (sub == 1u || sub == 2u) {
                  uint8_t bv = (uint8_t)((w >> ((addr & 3u) * 8u)) & 0xffu);
                  regs[l][rd] = (sub == 1u) ? (uint32_t)(int32_t)(int8_t)bv : (uint32_t)bv;
               } else {
                  TEST_CHECK(0);
               }
            }
            pc++;
         } else if (f3 == 1u) { /* STS / STSB / STSH */
            int32_t soff = dec_imm_s(insn);
            for (uint32_t l = 0; l < active_lanes; l++) {
               if (!(exec & (1u << l)))
                  continue;
               uint32_t addr = read_src(regs, l, rs1) + (uint32_t)soff;
               uint32_t v = read_src(regs, l, rs2);
               TEST_CHECK(lds != NULL && addr / 4u < lds_words);
               if (sub == 0u) {
                  TEST_CHECK((addr & 3u) == 0u);
                  lds[addr / 4u] = v;
                  if (written)
                     written[addr / 4u]++;
               } else if (sub == 1u) {
                  uint32_t sh = (addr & 3u) * 8u;
                  lds[addr / 4u] = (lds[addr / 4u] & ~(0xffu << sh)) | ((v & 0xffu) << sh);
                  if (written)
                     written[addr / 4u]++;
               } else {
                  TEST_CHECK(0);
               }
            }
            pc++;
         } else if (f3 == 2u) { /* LC: push/set constant load (test returns 0) */
            for (uint32_t l = 0; l < active_lanes; l++)
               if (exec & (1u << l))
                  regs[l][rd] = 0u;
            pc++;
         } else if (f3 == 4u) { /* FENCE */
            pc++;
         } else if (f3 == 5u) { /* BAR */
            if (stop_at_bar) {
               stopped = true;
               break;
            }
            pc++;
         } else if (f3 == 7u) { /* END */
            stopped = true;
            break;
         } else {
            TEST_CHECK(0);
         }
      } else {
         TEST_CHECK(0);
      }
   }

   if (final_exec)
      *final_exec = exec;
   return stopped;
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

   /* Simulate warp-by-warp (32 lanes/warp) using spec-exact per-lane Boolean
    * EXEC_SAVE/EXEC_SET semantics so SIMT exec & bexz match HW. */
   for (uint32_t wbase = 0; wbase < hw_lanes; wbase += 32u) {
      uint32_t active_lanes = MIN2(32u, hw_lanes - wbase);
      uint32_t init_exec = (active_lanes == 32u) ? 0xFFFFFFFFu : ((1u << active_lanes) - 1u);
      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      for (uint32_t l = 0; l < active_lanes; l++)
         regs[l][GSI1_LIDN] = wbase + l;

      uint32_t final_exec = 0u;
      bool reached_bar = exec_warp(bin.code, bin.info.instr_count,
                                   active_lanes, init_exec, regs,
                                   lds, written, lds_words,
                                   NULL, true, &final_exec);
      TEST_CHECK(reached_bar);
      TEST_CHECK(final_exec == init_exec);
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
 * C-02 / N-4 regression test: execute a divergent loop where even lanes break
 * on iteration 0 and odd lanes continue to iteration 1 (running an inner if /
 * exec.save earlier in the loop body), verifying every lane's post-loop value
 * stored to shared[lane] is uncorrupted.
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
   b.shader->info.shared_size = 256;

   nir_variable *v_iter = nir_local_variable_create(b.impl, glsl_uint_type(), "iter");
   nir_variable *v_out = nir_local_variable_create(b.impl, glsl_uint_type(), "out");
   nir_store_var(&b, v_iter, nir_imm_int(&b, 0), 1);
   nir_store_var(&b, v_out, nir_imm_int(&b, 0), 1);
   nir_def *lid = nir_load_local_invocation_index(&b);

   nir_loop *loop = nir_push_loop(&b);
   nir_def *it = nir_load_var(&b, v_iter);
   /* Inner if before x is defined -> generates exec.save at top of loop. */
   nir_push_if(&b, nir_ieq_imm(&b, nir_iand_imm(&b, lid, 2), 0));
   nir_store_shared(&b, it, nir_imm_int(&b, 128), .write_mask = 1);
   nir_pop_if(&b, NULL);

   /* x defined inside loop, saved to v_out on break. */
   nir_def *x = nir_iadd(&b, nir_iadd_imm(&b, lid, 100), nir_imul_imm(&b, it, 1000));
   nir_def *even = nir_ieq_imm(&b, nir_iand_imm(&b, lid, 1), 0);
   nir_def *done = nir_ior(&b, even, nir_ige_imm(&b, it, 1));
   nir_push_if(&b, done);
   nir_store_var(&b, v_out, x, 1);
   nir_jump(&b, nir_jump_break);
   nir_pop_if(&b, NULL);

   nir_store_var(&b, v_iter, nir_iadd_imm(&b, it, 1), 1);
   nir_pop_loop(&b, loop);

   nir_def *res = nir_load_var(&b, v_out);
   nir_store_shared(&b, res, nir_ishl_imm(&b, lid, 2), .write_mask = 1);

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

   uint32_t lds[64];
   memset(lds, 0, sizeof(lds));
   uint32_t regs[32][128];
   memset(regs, 0, sizeof(regs));
   for (uint32_t l = 0; l < 32u; l++)
      regs[l][GSI1_LIDN] = l;
   TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 32u, 0xFFFFFFFFu,
                        regs, lds, NULL, 64u, NULL, false, NULL));
   for (uint32_t l = 0; l < 32u; l++) {
      uint32_t expected = (l + 100u) + ((l & 1u) ? 1000u : 0u);
      TEST_CHECK(lds[l] == expected);
   }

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

   /* C-09: GHCI 1.1 does NOT pad workgroups; GHCI 1.0 pads within product <= 256
    * (ATG1 firmware) and refuses unit_lanes > 288 when padding. */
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

      /* GHCI 1.0 with unit_lanes = 256 (ATG1 max 8 warps/SU) pads to 225 <= 256. */
      opts.is_v11 = false;
      opts.unit_lanes = 256;
      struct gsi1_binary bin10 = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin10, NULL));
      uint32_t prod10 = (uint32_t)bin10.info.hardware_size[0] *
                        (uint32_t)bin10.info.hardware_size[1] *
                        (uint32_t)bin10.info.hardware_size[2];
      TEST_CHECK(prod10 >= 225u && prod10 <= 256u);
      gsi1_binary_finish(&bin10);

      /* GHCI 1.0 with unit_lanes = 1088 cannot satisfy product <= 256 -> must fail cleanly. */
      opts.unit_lanes = 1088;
      struct gsi1_binary bin10_fail = {0};
      TEST_CHECK(!gsi1_compile(b.shader, &opts, &bin10_fail, NULL));
      ralloc_free(b.shader);
   }

   /* C-11 / N-3: quad_broadcast(val, 0..3) executes WITHOUT touching EXEC and
    * returns exact partner lane values even when lane 0 of every quad is OFF! */
   for (uint32_t qidx = 0u; qidx < 4u; qidx++) {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                     nir_opts, "c11_qbcast");
      nir_variable *v_out = nir_variable_create(b.shader, nir_var_shader_out,
                                                glsl_uint_type(), "col");
      v_out->data.location = FRAG_RESULT_DATA0;
      nir_def *fc = nir_channel(&b, nir_load_frag_coord(&b), 0);
      nir_def *qb = nir_quad_broadcast(&b, fc, nir_imm_int(&b, (int)qidx));
      nir_store_var(&b, v_out, qb, 1);

      struct gsi1_compile_options opts = {
         .max_regs = 32, .is_v11 = true, .has_subgroup = true
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      /* Must NOT emit EXEC_SET at all (never enables inactive/non-existent lanes). */
      for (unsigned i = 0; i < bin.info.instr_count; i++) {
         uint32_t w0 = (uint32_t)bin.code[i];
         uint32_t w1 = (uint32_t)(bin.code[i] >> 32);
         if ((w0 & 0x7fu) == GSI1_OP_CUSTOM3 &&
             ((w0 >> 12) & 0x7u) == 1u &&
             ((w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu) == 0u)
            TEST_CHECK(0);
      }

      /* Execute with lane 0 of every quad INACTIVE (0xEEEEEEEE) and only 20 active lanes. */
      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      for (uint32_t l = 0; l < 32u; l++)
         regs[l][GSI1_IN_X] = 0x1000u + l * 17u;
      uint32_t exp_out[32];
      memset(exp_out, 0, sizeof(exp_out));
      uint32_t init_exec = 0x000EEEEEu;
      uint32_t final_exec = 0u;
      TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 20u, init_exec,
                           regs, NULL, NULL, 0u, exp_out, false, &final_exec));
      TEST_CHECK(final_exec == init_exec);
      for (uint32_t l = 0; l < 20u; l++) {
         if (init_exec & (1u << l)) {
            uint32_t partner = (l & ~3u) | qidx;
            TEST_CHECK(exp_out[l] == 0x1000u + partner * 17u);
         }
      }
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* C-03 / N-4: 8-bit signed compare (int8_t(-1) < 0) executed in interpreter:
    * byte 0xFF must evaluate to 1 (true), byte 0x01 must evaluate to 0 (false). */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                     nir_opts, "c03_int8");
      b.shader->info.workgroup_size[0] = 2;
      b.shader->info.workgroup_size[1] = 1;
      b.shader->info.workgroup_size[2] = 1;
      b.shader->info.shared_size = 16;
      nir_def *lid = nir_load_local_invocation_index(&b);
      nir_def *raw = nir_load_shared(&b, 1, 8, lid);
      nir_def *cmp = nir_ilt(&b, raw, nir_imm_intN_t(&b, 0, 8));
      nir_store_shared(&b, nir_b2i32(&b, cmp),
                       nir_iadd_imm(&b, nir_ishl_imm(&b, lid, 2), 4),
                       .write_mask = 1);

      struct gsi1_compile_options opts = {
         .max_regs = 32, .is_v11 = true, .has_storage_8bit = true,
         .has_int8 = true, .max_wg_invocations = 256,
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      uint32_t lds[4] = { 0x000001FFu, 0u, 0u, 0u }; /* byte0 = -1 (0xFF), byte1 = +1 (0x01) */
      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      regs[0][GSI1_LIDN] = 0u;
      regs[1][GSI1_LIDN] = 1u;
      TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 2u, 0x3u,
                           regs, lds, NULL, 4u, NULL, false, NULL));
      TEST_CHECK(lds[1] == 1u); /* int8_t(-1) < 0 == true */
      TEST_CHECK(lds[2] == 0u); /* int8_t(+1) < 0 == false */
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* N-C1: Boundary immediates around 0x1FF7FF..0x1FFFFF and -2099201..-2099200.
    * 0x1FF800..0x1FFFFF must NOT wrap by -2^22 when used in ALU ops! */
   {
      const uint32_t cases[] = {
         0x001FF7FFu, /* GSI1_IMM_MAX: fits I-form */
         0x001FF800u, /* first value above GSI1_IMM_MAX: must use movi + OP */
         0x001FFFFFu, /* 21-bit mask: must NOT wrap to 0xFFDFFFFF */
         (uint32_t)-2099200, /* GSI1_IMM_MIN: fits I-form */
         (uint32_t)-2099201, /* below GSI1_IMM_MIN: must use movi + OP */
      };
      for (unsigned ci = 0; ci < ARRAY_SIZE(cases); ci++) {
         nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                        nir_opts, "nc1_imm");
         b.shader->info.workgroup_size[0] = 1;
         b.shader->info.workgroup_size[1] = 1;
         b.shader->info.workgroup_size[2] = 1;
         b.shader->info.shared_size = 16;
         nir_def *in = nir_load_shared(&b, 1, 32, nir_imm_int(&b, 0));
         nir_def *masked = nir_iand_imm(&b, in, cases[ci]);
         nir_def *summed = nir_iadd_imm(&b, in, cases[ci]);
         nir_store_shared(&b, masked, nir_imm_int(&b, 4), .write_mask = 1);
         nir_store_shared(&b, summed, nir_imm_int(&b, 8), .write_mask = 1);

         struct gsi1_compile_options opts = {
            .max_regs = 32, .is_v11 = true, .max_wg_invocations = 256,
         };
         TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
         struct gsi1_binary bin = {0};
         TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

         uint32_t lds[4] = { 0xFFFFFFFFu, 0u, 0u, 0u };
         uint32_t regs[32][128];
         memset(regs, 0, sizeof(regs));
         TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 1u, 1u,
                              regs, lds, NULL, 4u, NULL, false, NULL));
         TEST_CHECK(lds[1] == (0xFFFFFFFFu & cases[ci]));
         TEST_CHECK(lds[2] == (0xFFFFFFFFu + cases[ci]));
         gsi1_binary_finish(&bin);
         ralloc_free(b.shader);
      }
   }

   /* N-2: GHCI 1.0 texf bounds check must add constant texel offset BEFORE SLTU. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_COMPUTE,
                                                     nir_opts, "n2_texf_off");
      b.shader->info.workgroup_size[0] = 1;
      b.shader->info.workgroup_size[1] = 1;
      b.shader->info.workgroup_size[2] = 1;
      b.shader->info.shared_size = 16;

      nir_tex_instr *tex = nir_tex_instr_create(b.shader, 3);
      tex->op = nir_texop_txf;
      tex->sampler_dim = GLSL_SAMPLER_DIM_2D;
      tex->dest_type = nir_type_float32;
      tex->coord_components = 2;
      tex->texture_index = 0;
      tex->sampler_index = 0;
      tex->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord,
                                        nir_vec2(&b, nir_load_shared(&b, 1, 32, nir_imm_int(&b, 0)),
                                                 nir_load_shared(&b, 1, 32, nir_imm_int(&b, 4))));
      tex->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_int(&b, 0));
      tex->src[2] = nir_tex_src_for_ssa(nir_tex_src_offset,
                                        nir_vec2(&b, nir_imm_int(&b, 3), nir_imm_int(&b, -2)));
      nir_def_init(&tex->instr, &tex->def, 4, 32);
      nir_builder_instr_insert(&b, &tex->instr);
      nir_store_shared(&b, nir_channel(&b, &tex->def, 0), nir_imm_int(&b, 8), .write_mask = 1);

      struct gsi1_compile_options opts = {
         .max_regs = 32, .is_v11 = false, .max_wg_invocations = 256,
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      /* Verify addi +3 and addi -2 appear before the TEXF instruction. */
      bool found_plus3 = false, found_minus2 = false, found_texf = false;
      for (unsigned i = 0; i < bin.info.instr_count; i++) {
         uint32_t w0 = (uint32_t)bin.code[i];
         uint32_t op = w0 & 0x7fu;
         uint32_t f3 = (w0 >> 12) & 0x7u;
         if (op == GSI1_OP_CUSTOM1 && f3 == GSI1_F3_TEXF) {
            found_texf = true;
            break;
         }
         if (op == GSI1_OP_OPIMM && f3 == GSI1_F3_ADD) {
            int32_t imm = dec_imm_i(bin.code[i]);
            if (imm == 3)
               found_plus3 = true;
            if (imm == -2)
               found_minus2 = true;
         }
      }
      TEST_CHECK(found_texf && found_plus3 && found_minus2);
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* V17-C1(a): GHCI 1.0 FS constant-descriptor UBO load MUST execute in helper
    * lanes (r6 == 0) so derivatives (dFdx/dFdy) and implicit LOD see real UBO
    * values instead of 0 at primitive edges! */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                     nir_opts, "v17_c1_ubo");
      nir_variable *v_out = nir_variable_create(b.shader, nir_var_shader_out,
                                                glsl_uint_type(), "col");
      v_out->data.location = FRAG_RESULT_DATA0;
      nir_def *desc = nir_vulkan_resource_index(&b, 1, 32, nir_imm_int(&b, 0),
                                                .desc_set = 0, .binding = 0);
      nir_def *val = nir_load_ubo(&b, 1, 32, desc, nir_imm_int(&b, 0),
                                  .align_mul = 4, .range_base = 0, .range = 16);
      /* Quad-swap horizontal pulls helper lane 1's UBO value into covered lane 0. */
      nir_def *partner = nir_quad_swap_horizontal(&b, val);
      nir_store_var(&b, v_out, partner, 1);

      struct gsi1_compile_options opts = { .max_regs = 32, .is_v11 = false };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      /* Descriptor at VA 0: base=16, size=16; UBO data at VA 16 = 0xCAFEBABE. */
      uint32_t mem[8] = { 16u, 0u, 16u, 0u, 0xCAFEBABEu, 0u, 0u, 0u };
      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      regs[0][GSI1_IN_SAMPLE_MASK] = 1u; /* covered */
      regs[1][GSI1_IN_SAMPLE_MASK] = 0u; /* helper lane! */
      regs[2][GSI1_IN_SAMPLE_MASK] = 1u;
      regs[3][GSI1_IN_SAMPLE_MASK] = 0u;
      uint32_t exp_out[32] = {0};
      TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 4u, 0xFu,
                           regs, mem, NULL, 8u, exp_out, false, NULL));
      /* Lane 0 received helper lane 1's loaded UBO value -> MUST be 0xCAFEBABE! */
      TEST_CHECK(exp_out[0] == 0xCAFEBABEu);
      TEST_CHECK(exp_out[1] == 0xCAFEBABEu);
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* V17-C1(b) / C-07(b): GHCI 1.0 FS unguarded pointer (BDA) load_global MUST
    * still be guarded against helper lanes (r6 == 0) so garbage addresses in
    * helper lanes do not fault and instead yield 0. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                     nir_opts, "v17_c1_bda");
      nir_variable *v_out = nir_variable_create(b.shader, nir_var_shader_out,
                                                glsl_uint_type(), "col");
      v_out->data.location = FRAG_RESULT_DATA0;
      nir_def *ptr = nir_channel(&b, nir_load_frag_coord(&b), 0);
      nir_def *val = nir_load_global(&b, 1, 32, ptr, .align_mul = 4);
      nir_store_var(&b, v_out, val, 1);

      struct gsi1_compile_options opts = { .max_regs = 32, .is_v11 = false };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      uint32_t mem[8] = { 0u, 0u, 0u, 0u, 0x12345678u, 0u, 0u, 0u };
      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      regs[0][GSI1_IN_SAMPLE_MASK] = 1u;       /* covered */
      regs[0][GSI1_IN_X]           = 16u;      /* valid VA */
      regs[1][GSI1_IN_SAMPLE_MASK] = 0u;       /* helper */
      regs[1][GSI1_IN_X]           = 0xDEADBEEFu; /* unmapped garbage! */
      uint32_t exp_out[32] = { 0xFFFFFFFFu, 0xFFFFFFFFu };
      TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 2u, 0x3u,
                           regs, mem, NULL, 8u, exp_out, false, NULL));
      TEST_CHECK(exp_out[0] == 0x12345678u);
      TEST_CHECK(exp_out[1] == 0u);
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }

   /* C-17(a) Minor: Dynamic quad_broadcast(val, dyn_idx) lowers via
    * lower_quad_broadcast_dynamic and executes with exact per-lane results. */
   {
      nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                     nir_opts, "c17_dyn_qb");
      nir_variable *v_out = nir_variable_create(b.shader, nir_var_shader_out,
                                                glsl_uint_type(), "col");
      v_out->data.location = FRAG_RESULT_DATA0;
      nir_def *fc = nir_load_frag_coord(&b);
      nir_def *val = nir_channel(&b, fc, 0);
      nir_def *dyn_idx = nir_iand_imm(&b, nir_channel(&b, fc, 1), 3);
      nir_def *qb = nir_quad_broadcast(&b, val, dyn_idx);
      nir_store_var(&b, v_out, qb, 1);

      struct gsi1_compile_options opts = {
         .max_regs = 32, .is_v11 = true, .has_subgroup = true
      };
      TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
      struct gsi1_binary bin = {0};
      TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

      uint32_t regs[32][128];
      memset(regs, 0, sizeof(regs));
      for (uint32_t l = 0; l < 8u; l++) {
         regs[l][GSI1_IN_X] = 100u + l;
         regs[l][GSI1_IN_Y] = (l + 1u) & 3u;
      }
      uint32_t exp_out[32] = {0};
      TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 8u, 0xFFu,
                           regs, NULL, NULL, 0u, exp_out, false, NULL));
      for (uint32_t l = 0; l < 8u; l++) {
         uint32_t partner = (l & ~3u) | ((l + 1u) & 3u);
         TEST_CHECK(exp_out[l] == 100u + partner);
      }
      gsi1_binary_finish(&bin);
      ralloc_free(b.shader);
   }
}

/*
 * CAP_LOAD_EXEC: with has_load_exec a fragment program's global loads that
 * carry ACCESS_INCLUDE_HELPERS are lw.x (an 8 or 16-bit one through the
 * word that holds it) and its texf is texf.x; without it, and in a compute
 * program, they are the plain forms.  The values loaded are the same.
 */
static void
test_load_exec(const struct nir_shader_compiler_options *nir_opts)
{
   /* Little endian: byte 7 is 0x44, the halfword at 10 is 0x8877. */
   static const unsigned bit_sizes[3] = { 32, 16, 8 };
   static const uint32_t addresses[3] = { 12u, 10u, 7u };
   static const uint32_t values[3] = { 0xccbbaa99u, 0x8877u, 0x44u };

   for (unsigned size = 0; size < 3; size++) {
      for (unsigned cap = 0; cap < 2; cap++) {
         nir_builder b = nir_builder_init_simple_shader(MESA_SHADER_FRAGMENT,
                                                        nir_opts, "load_x");
         nir_variable *v_out = nir_variable_create(b.shader, nir_var_shader_out,
                                                   glsl_uint_type(), "col");
         v_out->data.location = FRAG_RESULT_DATA0;
         nir_def *val = nir_load_global(&b, 1, bit_sizes[size],
                                        nir_imm_int(&b, addresses[size]),
                                        .align_mul = bit_sizes[size] / 8,
                                        .access = ACCESS_INCLUDE_HELPERS);
         nir_store_var(&b, v_out, nir_u2u32(&b, val), 1);

         struct gsi1_compile_options opts = {
            .max_regs = 32, .is_v11 = true, .has_storage_8bit = true,
            .has_storage_16bit = true, .has_load_exec = cap != 0,
         };
         TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
         struct gsi1_binary bin = {0};
         TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

         unsigned loads = 0;
         for (unsigned i = 0; i < bin.info.instr_count; i++) {
            uint32_t w0 = (uint32_t)bin.code[i];
            uint32_t w1 = (uint32_t)(bin.code[i] >> 32);
            uint32_t f3 = (w0 >> 12) & 0x7u;
            if ((w0 & 0x7fu) != GSI1_OP_LOAD || f3 == GSI1_F3_LWC)
               continue;
            loads++;
            TEST_CHECK(((w1 >> GSI1_W1_SUB_SHIFT) & 0x1fu) ==
                       (cap ? GSI1_LD_X : 0u));
            if (cap)
               TEST_CHECK(f3 == GSI1_F3_LW);
         }
         TEST_CHECK(loads == 1);

         uint32_t regs[32][128];
         memset(regs, 0, sizeof(regs));
         uint32_t mem[4] = { 0u, 0x44332211u, 0x88776655u, 0xccbbaa99u };
         uint32_t exp_out[32] = {0};
         TEST_CHECK(exec_warp(bin.code, bin.info.instr_count, 4u, 0xFu,
                              regs, mem, NULL, 4u, exp_out, false, NULL));
         for (unsigned l = 0; l < 4; l++)
            TEST_CHECK(exp_out[l] == values[size]);
         gsi1_binary_finish(&bin);
         ralloc_free(b.shader);
      }
   }

   /* texelFetch: texf.x in a fragment program with the capability alone. */
   for (unsigned cap = 0; cap < 2; cap++) {
      for (unsigned stage = 0; stage < 2; stage++) {
         nir_builder b = nir_builder_init_simple_shader(
            stage ? MESA_SHADER_COMPUTE : MESA_SHADER_FRAGMENT, nir_opts,
            "texf_x");
         nir_tex_instr *tex = nir_tex_instr_create(b.shader, 2);
         tex->op = nir_texop_txf;
         tex->sampler_dim = GLSL_SAMPLER_DIM_2D;
         tex->dest_type = nir_type_float32;
         tex->coord_components = 2;
         tex->src[0] = nir_tex_src_for_ssa(nir_tex_src_coord,
                                           nir_imm_ivec2(&b, 1, 2));
         tex->src[1] = nir_tex_src_for_ssa(nir_tex_src_lod, nir_imm_int(&b, 0));
         nir_def_init(&tex->instr, &tex->def, 4, 32);
         nir_builder_instr_insert(&b, &tex->instr);
         if (stage) {
            b.shader->info.workgroup_size[0] = 1;
            b.shader->info.workgroup_size[1] = 1;
            b.shader->info.workgroup_size[2] = 1;
            b.shader->info.shared_size = 16;
            nir_store_shared(&b, nir_channel(&b, &tex->def, 0),
                             nir_imm_int(&b, 0), .write_mask = 1);
         } else {
            nir_variable *v_out = nir_variable_create(
               b.shader, nir_var_shader_out, glsl_vec4_type(), "col");
            v_out->data.location = FRAG_RESULT_DATA0;
            nir_store_var(&b, v_out, &tex->def, 0xf);
         }

         struct gsi1_compile_options opts = {
            .max_regs = 32, .is_v11 = true, .has_load_exec = cap != 0,
            .max_wg_invocations = 256,
         };
         TEST_CHECK(gsi1_lower_nir(b.shader, &opts));
         struct gsi1_binary bin = {0};
         TEST_CHECK(gsi1_compile(b.shader, &opts, &bin, NULL));

         unsigned fetches = 0;
         for (unsigned i = 0; i < bin.info.instr_count; i++) {
            uint32_t w0 = (uint32_t)bin.code[i];
            if ((w0 & 0x7fu) != GSI1_OP_CUSTOM1 ||
                ((w0 >> 12) & 0x7u) != GSI1_F3_TEXF)
               continue;
            fetches++;
            TEST_CHECK(((w0 >> GSI1_W0_FUNCT7_SHIFT) & GSI1_TEX_F7_FETCH_X) ==
                       ((cap && !stage) ? GSI1_TEX_F7_FETCH_X : 0u));
         }
         TEST_CHECK(fetches == 1);
         gsi1_binary_finish(&bin);
         ralloc_free(b.shader);
      }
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
   test_load_exec(gsi1_nir_options_ex(true));
   glsl_type_singleton_decref();
   printf("gsi1_compiler_test: ALL PASSED\n");
   return 0;
}
