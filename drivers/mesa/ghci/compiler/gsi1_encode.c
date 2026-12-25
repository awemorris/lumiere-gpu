/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1_encode.c: the 64-bit GSI1 instructions of a program (ghci.md 12.4).
 * word0 is the RISC-V layout of the instruction's form; word1 holds the
 * high two bits of each register operand, the source modifiers, sat, hsel,
 * sub and the high part of the immediate.  Branch offsets count
 * instructions.
 *
 * The field placement follows the GSI1 encoder of zedBSD
 * (src/drivers/gpu/ghci/compiler/gsi1-encode.c, Zlib, same author) and is
 * checked against mk/gsi1asm.py.
 */

#include <assert.h>
#include <stdlib.h>

#include "util/macros.h"

#include "ghci/gsi1_isa.h"

#include "gsi1_ir.h"

static uint32_t
reg_lo(uint32_t r)
{
   return r == GSI1_NONE ? 0 : r & 0x1f;
}

static uint32_t
reg_hi(uint32_t r)
{
   return r == GSI1_NONE ? 0 : (r >> 5) & 0x3;
}

/* C-15 / N-C1: An I, S or B immediate encoded as
 * sext12(imm12) + (sext10(imm_hi10) << 12) has exact representable range
 * [GSI1_IMM_MIN, GSI1_IMM_MAX] = [-2099200, 2095103] (-0x200800 .. 0x1FF7FF). */
static bool
imm22_fits(int32_t imm)
{
   return imm >= (int32_t)GSI1_IMM_MIN && imm <= (int32_t)GSI1_IMM_MAX;
}

/* An I, S or B immediate: sext(imm[11:0]) + (sext(imm_hi[9:0]) << 12). */
static bool
split_imm(int32_t imm, uint32_t *lo, uint32_t *hi)
{
   if (!imm22_fits(imm))
      return false;

   int32_t l = imm & 0xfff;

   if (l >= 0x800)
      l -= 0x1000;
   *lo = (uint32_t)l & 0xfff;
   *hi = (uint32_t)((imm - l) / 0x1000) & 0x3ff;
   return true;
}

static bool
encode_one(const struct gsi1_instr *in, int32_t branch_offset, uint64_t *out)
{
   const uint32_t rd = in->dst, rs1 = in->srcs[0], rs2 = in->srcs[1],
                  rs3 = in->srcs[2];
   uint32_t w0 = in->opcode & 0x7f;
   uint32_t w1 = reg_hi(rd) << GSI1_W1_RD_SHIFT |
                 reg_hi(rs1) << GSI1_W1_RS1_SHIFT |
                 reg_hi(rs2) << GSI1_W1_RS2_SHIFT | in->w1;
   uint32_t lo, hi;

   switch (in->form) {
   case GSI1_FORM_R:
      w0 |= reg_lo(rd) << GSI1_W0_RD_SHIFT | (uint32_t)in->funct3 << 12 |
            reg_lo(rs1) << GSI1_W0_RS1_SHIFT |
            reg_lo(rs2) << GSI1_W0_RS2_SHIFT |
            (uint32_t)in->funct7 << GSI1_W0_FUNCT7_SHIFT;
      break;
   case GSI1_FORM_R4:
      w0 |= reg_lo(rd) << GSI1_W0_RD_SHIFT | (uint32_t)in->funct3 << 12 |
            reg_lo(rs1) << GSI1_W0_RS1_SHIFT |
            reg_lo(rs2) << GSI1_W0_RS2_SHIFT |
            ((uint32_t)in->funct7 & 0x3u) << 25 |
            reg_lo(rs3) << GSI1_W0_RS3_SHIFT;
      w1 |= reg_hi(rs3) << GSI1_W1_RS3_SHIFT;
      break;
   case GSI1_FORM_I:
      if (!split_imm(in->imm, &lo, &hi))
         return false;
      w0 |= reg_lo(rd) << GSI1_W0_RD_SHIFT | (uint32_t)in->funct3 << 12 |
            reg_lo(rs1) << GSI1_W0_RS1_SHIFT | lo << GSI1_W0_IMM_SHIFT;
      w1 |= hi << GSI1_W1_IMM_HI_SHIFT;
      break;
   case GSI1_FORM_SHIFT:
      w0 |= reg_lo(rd) << GSI1_W0_RD_SHIFT | (uint32_t)in->funct3 << 12 |
            reg_lo(rs1) << GSI1_W0_RS1_SHIFT |
            (((uint32_t)in->imm & 0x1f) | (uint32_t)in->funct7 << 5)
               << GSI1_W0_IMM_SHIFT;
      break;
   case GSI1_FORM_S:
      if (!split_imm(in->imm, &lo, &hi))
         return false;
      w0 |= (lo & 0x1f) << GSI1_W0_RD_SHIFT | (uint32_t)in->funct3 << 12 |
            reg_lo(rs1) << GSI1_W0_RS1_SHIFT |
            reg_lo(rs2) << GSI1_W0_RS2_SHIFT | (lo >> 5) << 25;
      w1 |= hi << GSI1_W1_IMM_HI_SHIFT;
      break;
   case GSI1_FORM_B:
      if (!split_imm(branch_offset, &lo, &hi))
         return false;
      w0 |= ((lo >> 11) & 1) << 31 | ((lo >> 4) & 0x3f) << 25 |
            reg_lo(rs1) << GSI1_W0_RS1_SHIFT | (uint32_t)in->funct3 << 12 |
            (lo & 0xf) << 8 | ((lo >> 10) & 1) << 7;
      w1 |= hi << GSI1_W1_IMM_HI_SHIFT;
      break;
   case GSI1_FORM_U:
      /* movi: imm[31:12] in word0, imm[11:0] in word1[13:2]. */
      w0 |= reg_lo(rd) << GSI1_W0_RD_SHIFT |
            ((uint32_t)in->imm >> 12) << GSI1_W0_UIMM_SHIFT;
      w1 = reg_hi(rd) | ((uint32_t)in->imm & 0xfff) << GSI1_W1_MOVI_SHIFT;
      break;
   case GSI1_FORM_LABEL:
      UNREACHABLE("labels are not encoded");
   }

   *out = (uint64_t)w1 << 32 | w0;
   return true;
}

uint64_t *
gsi1_encode(const struct gsi1_program *p, unsigned pc_bits, unsigned *count)
{
   const unsigned n = gsi1_instr_count(p);
   unsigned eff_pc_bits = pc_bits ? pc_bits : 16u;
   if (eff_pc_bits > 30u)
      eff_pc_bits = 30u;
   const uint64_t max_insts = 1ull << eff_pc_bits;

   int32_t *label_pc = calloc(p->label_count + 1, sizeof(*label_pc));
   /* Append 8 trailing NOPs (64 B) so I-cache prefetch past the last
    * instruction never reads unmapped/adjacent memory. */
   uint64_t *code = malloc(sizeof(*code) * (n + 8u));
   unsigned pc = 0;

   if (!label_pc || !code) {
      free(label_pc);
      free(code);
      return NULL;
   }

   /* Where each label is: the index of the next instruction. */
   util_dynarray_foreach(&p->instrs, struct gsi1_instr, in) {
      if (in->form == GSI1_FORM_LABEL)
         label_pc[in->imm] = pc;
      else
         pc++;
   }

   /* C-15 (§3.2.5 l.471, §16.1 l.3678): refuse programs > 2^PC_BITS instructions. */
   if ((uint64_t)pc + 8ull > max_insts) {
      free(label_pc);
      free(code);
      return NULL;
   }

   pc = 0;
   util_dynarray_foreach(&p->instrs, struct gsi1_instr, in) {
      if (in->form == GSI1_FORM_LABEL)
         continue;
      int32_t off = in->form == GSI1_FORM_B ? label_pc[in->imm] - (int32_t)pc
                                            : 0;
      if (!encode_one(in, off, &code[pc++])) {
         free(label_pc);
         free(code);
         return NULL;
      }
   }

   const uint64_t nop_insn =
      (uint64_t)((GSI1_F3_NOP << 12) | GSI1_OP_CUSTOM3);
   for (unsigned i = 0; i < 8u; i++)
      code[pc++] = nop_insn;

   free(label_pc);
   *count = pc;
   return code;
}

void
gsi1_encode_null_fs(uint64_t out[GSI1_NULL_FS_INSTR_COUNT])
{
   /* Spec §12.11: movi r0, 0xFFFFFFFF; exp r0, 0x105 (SAMPLE_MASK); end; 8x nop. */
   const struct gsi1_instr insns[3] = {
      {
         .form = GSI1_FORM_U,
         .opcode = GSI1_OP_LUI,
         .dst = 0,
         .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE },
         .imm = -1,
      },
      {
         .form = GSI1_FORM_S,
         .opcode = GSI1_OP_CUSTOM1,
         .funct3 = 4,
         .dst = GSI1_NONE,
         .srcs = { GSI1_NONE, 0, GSI1_NONE },
         .imm = GSI1_EXP_SAMPLE_MASK,
      },
      {
         .form = GSI1_FORM_R,
         .opcode = GSI1_OP_CUSTOM0,
         .funct3 = 7,
         .dst = GSI1_NONE,
         .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE },
      },
   };
   const uint64_t nop_insn =
      (uint64_t)((GSI1_F3_NOP << 12) | GSI1_OP_CUSTOM3);

   for (unsigned i = 0; i < 3u; i++) {
      bool ok = encode_one(&insns[i], 0, &out[i]);
      assert(ok);
      (void)ok;
   }
   for (unsigned i = 3u; i < GSI1_NULL_FS_INSTR_COUNT; i++)
      out[i] = nop_insn;
}
