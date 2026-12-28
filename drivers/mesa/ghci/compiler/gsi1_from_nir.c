/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1_from_nir.c: GSI1 instruction selection from lowered NIR
 * (gsi1_lower_nir()), then register allocation and encoding.
 *
 * Values.  Every scalar of a NIR def is a reference: a virtual value, or a
 * physical operand (c0..c31, the special operands, ghci.md 12.3) when the
 * def is one, as a constant 0, 1.0 or a workgroup ID is.  A NIR Boolean is
 * a 32-bit word that is all ones or zero, which is what the GSI1 compares
 * write and what sel needs.
 *
 * Control flow (ghci.md 12.2: branches are per warp and the hardware does
 * not reconverge).  Every if is divergent:
 *
 *      s = exec.save; exec.and c; bexz else
 *      then ...
 *   else:
 *      exec.set s; exec.and !c; bexz end
 *      else ...
 *   end:
 *      exec.set s
 *
 * A loop keeps the lanes it started with in s, and two lane flags: live
 * (cleared by break) and cont (cleared by continue); an if inside a loop
 * masks EXEC with them again when it restores EXEC, so that a lane that
 * left stays out.  The loop repeats while a live lane is left.
 *
 * The approach and the I/O conventions follow the GSI1 compiler of zedBSD
 * (src/drivers/gpu/ghci/compiler, Zlib, same author), rewritten on NIR.
 */

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ghci/gsi1_isa.h"
#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"
#include "compiler/nir/nir.h"
#include "util/u_math.h"

#include "gsi1_ir.h"

struct gsi1_loop {
   struct gsi1_loop *outer;
   uint32_t live;
   uint32_t cont;
   bool has_continue;
};

struct ctx {
   nir_shader *nir;
   const struct gsi1_compile_options *o;
   struct gsi1_program p;
   struct gsi1_shader_info *info;

   /* NIR def index -> the references of its components. */
   uint32_t *defs;
   /* NIR barycentric defs: 0 none, 1 pixel, 2 centroid. */
   uint8_t *bary;

   struct gsi1_loop *loop;

   /* Registers the hardware fills before the start: register -> value. */
   uint32_t fixed_values[GSI1_MAX_REGS];

   /* Vertex attributes: the first register and the components. */
   uint8_t attr_base[16];
   uint8_t attr_comps[16];

   uint32_t padded_active;
   uint32_t fs_alive;
   uint32_t sample_mask_ref;
   bool wrote_sample_mask;
   char *error;
};

static void PRINTFLIKE(2, 3)
fail(struct ctx *c, const char *fmt, ...)
{
   if (c->error)
      return;
   va_list ap;
   va_start(ap, fmt);
   if (vasprintf(&c->error, fmt, ap) < 0)
      c->error = NULL;
   va_end(ap);
   if (!c->error)
      c->error = strdup("gsi1: error");
}

/* Instructions --------------------------------------------------------- */

static uint32_t
new_value(struct ctx *c)
{
   int8_t none = -1;
   uint32_t no_head = GSI1_NONE;
   uint8_t one = 1;
   util_dynarray_append_typed(&c->p.fixed, int8_t, none);
   util_dynarray_append_typed(&c->p.tuple_head, uint32_t, no_head);
   util_dynarray_append_typed(&c->p.tuple_len, uint8_t, one);
   return GSI1_VALUE_BASE + c->p.value_count++;
}

static uint32_t
new_tuple(struct ctx *c, unsigned n)
{
   uint32_t head = GSI1_VALUE_BASE + c->p.value_count;
   for (unsigned i = 0; i < n; i++) {
      int8_t none = -1;
      uint32_t th = i == 0 ? GSI1_NONE : head;
      uint8_t len = i == 0 ? (uint8_t)n : 1;
      util_dynarray_append_typed(&c->p.fixed, int8_t, none);
      util_dynarray_append_typed(&c->p.tuple_head, uint32_t, th);
      util_dynarray_append_typed(&c->p.tuple_len, uint8_t, len);
      c->p.value_count++;
   }
   return head;
}

static uint32_t
fixed_value(struct ctx *c, unsigned reg)
{
   if (c->fixed_values[reg] == GSI1_NONE) {
      uint32_t v = new_value(c);
      *util_dynarray_element(&c->p.fixed, int8_t, v - GSI1_VALUE_BASE) = reg;
      c->fixed_values[reg] = v;
   }
   return c->fixed_values[reg];
}

static void
emit(struct ctx *c, struct gsi1_instr in)
{
   util_dynarray_append_typed(&c->p.instrs, struct gsi1_instr, in);
}

static void
emit_r(struct ctx *c, unsigned opcode, unsigned f3, unsigned f7, uint32_t d,
       uint32_t a, uint32_t b, uint32_t w1)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_R, .opcode = opcode, .funct3 = f3, .funct7 = f7,
      .dst = d, .srcs = { a, b, GSI1_NONE }, .w1 = w1,
   });
}

static void
emit_r4_fmt(struct ctx *c, unsigned opcode, unsigned f3, unsigned fmt,
            uint32_t d, uint32_t a, uint32_t b, uint32_t s3, uint32_t w1)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_R4, .opcode = opcode, .funct3 = f3, .funct7 = fmt,
      .dst = d, .srcs = { a, b, s3 }, .w1 = w1,
   });
}

static void
emit_r4(struct ctx *c, unsigned opcode, unsigned f3, uint32_t d, uint32_t a,
        uint32_t b, uint32_t s3, uint32_t w1)
{
   emit_r4_fmt(c, opcode, f3, 0, d, a, b, s3, w1);
}

static void
emit_i(struct ctx *c, unsigned opcode, unsigned f3, uint32_t d, uint32_t a,
       int32_t imm, uint32_t w1)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_I, .opcode = opcode, .funct3 = f3,
      .dst = d, .srcs = { a, GSI1_NONE, GSI1_NONE }, .imm = imm, .w1 = w1,
   });
}

static void
emit_s(struct ctx *c, unsigned opcode, unsigned f3, uint32_t base,
       uint32_t value, int32_t imm, uint32_t w1)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_S, .opcode = opcode, .funct3 = f3,
      .dst = GSI1_NONE, .srcs = { base, value, GSI1_NONE }, .imm = imm,
      .w1 = w1,
   });
}

static unsigned
new_label(struct ctx *c)
{
   return c->p.label_count++;
}

static void
emit_label(struct ctx *c, unsigned label)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_LABEL, .dst = GSI1_NONE,
      .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE }, .imm = label,
   });
}

static void
emit_branch(struct ctx *c, unsigned f3, uint32_t cond, unsigned label)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_B, .opcode = GSI1_OP_BRANCH, .funct3 = f3,
      .dst = GSI1_NONE, .srcs = { cond, GSI1_NONE, GSI1_NONE },
      .imm = label,
   });
}

#define SUB(s) ((uint32_t)(s) << GSI1_W1_SUB_SHIFT)

/* custom-3 with funct3 and sub (exec.*, kill, transcendentals, sel). */
static void
emit_c3(struct ctx *c, unsigned f3, unsigned sub, uint32_t d, uint32_t a)
{
   emit_r(c, GSI1_OP_CUSTOM3, f3, 0, d, a, GSI1_NONE, SUB(sub));
}

static void
emit_exec(struct ctx *c, unsigned sub, uint32_t a)
{
   emit_c3(c, 1, sub, GSI1_NONE, a);
}

enum { EXEC_SET = 0, EXEC_AND = 1, EXEC_OR = 2, EXEC_SAVE = 3 };

static void
emit_mov(struct ctx *c, uint32_t d, uint32_t a)
{
   emit_i(c, GSI1_OP_OPIMM, GSI1_F3_ADD, d, a, 0, 0);
}

static bool
imm_fits(int64_t imm)
{
   return imm >= (int64_t)GSI1_IMM_MIN && imm <= (int64_t)GSI1_IMM_MAX;
}

static uint32_t
padded_guard_begin(struct ctx *c)
{
   if (c->padded_active == GSI1_NONE)
      return GSI1_NONE;
   uint32_t saved = new_value(c);
   emit_c3(c, 1, EXEC_SAVE, saved, GSI1_NONE);
   emit_exec(c, EXEC_AND, c->padded_active);
   return saved;
}

static void
padded_guard_end(struct ctx *c, uint32_t saved)
{
   if (saved != GSI1_NONE)
      emit_exec(c, EXEC_SET, saved);
}

static uint32_t
special_for(uint32_t bits)
{
   switch (bits) {
   case 0x00000000: return GSI1_ZERO;
   case 0x3f800000: return GSI1_ONE;
   case 0x00000001: return GSI1_ONEI;
   case 0x3f000000: return GSI1_HALF;
   case 0x40000000: return GSI1_TWO;
   case 0xbf800000: return GSI1_MONE;
   default: return GSI1_NONE;
   }
}

static uint32_t
imm32(struct ctx *c, uint32_t bits)
{
   uint32_t s = special_for(bits);
   if (s != GSI1_NONE)
      return s;
   uint32_t v = new_value(c);
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_U, .opcode = GSI1_OP_LUI, .dst = v,
      .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE }, .imm = (int32_t)bits,
   });
   return v;
}

/* References ------------------------------------------------------------ */

static uint32_t *
def_refs(struct ctx *c, const nir_def *def)
{
   return &c->defs[def->index * NIR_MAX_VEC_COMPONENTS];
}

static uint32_t
src_ref(struct ctx *c, nir_src src, unsigned comp)
{
   uint32_t r = def_refs(c, src.ssa)[comp];
   if (r == GSI1_NONE)
      fail(c, "gsi1: a source without a value");
   return r;
}

static uint32_t
alu_src(struct ctx *c, const nir_alu_instr *alu, unsigned i)
{
   return src_ref(c, alu->src[i].src, alu->src[i].swizzle[0]);
}

/* Each component of a def gets a new value. */
static uint32_t
def_value(struct ctx *c, const nir_def *def, unsigned comp)
{
   uint32_t v = new_value(c);
   def_refs(c, def)[comp] = v;
   return v;
}

/* ALU ------------------------------------------------------------------ */

static void
emit_op(struct ctx *c, unsigned f3, unsigned f7, uint32_t d, uint32_t a,
        uint32_t b)
{
   emit_r(c, GSI1_OP_OP, f3, f7, d, a, b, 0);
}

static void
emit_fp(struct ctx *c, unsigned f7, unsigned f3, uint32_t d, uint32_t a,
        uint32_t b, uint32_t w1)
{
   emit_r(c, GSI1_OP_OPFP, f3, f7, d, a, b, w1);
}

/* rm 0: round to nearest even (ghci.md 12.7). */
#define RM_RNE 0
#define RM_RTZ 1
#define RM_RDN 2
#define RM_RUP 3

#define GSI1_FLOAT_MIN_NORMAL 0x00800000u
#define GSI1_FLOAT_RCP_LIMIT  0x7e800000u
#define GSI1_FLOAT_MAX        0x7f7fffffu
#define GSI1_RCP_GUESS        0x7ef311c7u
#define GSI1_RSQ_GUESS        0x5f375a86u
#define GSI1_RCP_STEPS        3u
#define GSI1_ROOT_STEPS       2u
#define GSI1_UNIT_WARP_LANES  32u

static void
emit_reciprocal(struct ctx *c, uint32_t d, uint32_t a)
{
   uint32_t mag0 = new_value(c);
   uint32_t mag1 = new_value(c);
   uint32_t mag = new_value(c);
   uint32_t bound = imm32(c, GSI1_FLOAT_MIN_NORMAL);
   uint32_t limit = imm32(c, GSI1_FLOAT_RCP_LIMIT);
   uint32_t rcp_guess = imm32(c, GSI1_RCP_GUESS);

   emit_fp(c, GSI1_F7_FSGNJ, 0, mag0, a, a, GSI1_W1_A1 | GSI1_W1_A2);
   emit_fp(c, GSI1_F7_FMINMAX, 1, mag1, mag0, bound, 0);
   emit_fp(c, GSI1_F7_FMINMAX, 0, mag, mag1, limit, 0);

   uint32_t guess0 = new_value(c);
   uint32_t guess = new_value(c);
   emit_op(c, GSI1_F3_ADD, GSI1_F7_ALT, guess0, rcp_guess, mag);
   emit_op(c, GSI1_F3_MAX, GSI1_F7_MINMAX, guess, guess0, bound);

   for (unsigned step = 0; step < GSI1_RCP_STEPS; step++) {
      uint32_t err = new_value(c);
      uint32_t next = new_value(c);
      emit_r4(c, GSI1_OP_NMSUB, RM_RNE, err, mag, guess, GSI1_ONE, 0);
      emit_r4(c, GSI1_OP_MADD, RM_RNE, next, guess, err, guess, 0);
      guess = next;
   }

   emit_fp(c, GSI1_F7_FSGNJ, 0, d, guess, a, 0);
}

static void
emit_root(struct ctx *c, bool inverse, uint32_t d, uint32_t a)
{
   uint32_t fmax = imm32(c, GSI1_FLOAT_MAX);
   uint32_t clamped = new_value(c);
   emit_fp(c, GSI1_F7_FMINMAX, 0, clamped, a, fmax, 0);

   uint32_t shifted = new_value(c);
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_SHIFT, .opcode = GSI1_OP_OPIMM, .funct3 = GSI1_F3_SRL,
      .dst = shifted, .srcs = { clamped, GSI1_NONE, GSI1_NONE }, .imm = 1,
   });
   uint32_t y0 = new_value(c);
   emit_op(c, GSI1_F3_ADD, GSI1_F7_ALT, y0, imm32(c, GSI1_RSQ_GUESS), shifted);

   uint32_t product = new_value(c);
   uint32_t half = new_value(c);
   emit_fp(c, GSI1_F7_FMUL, RM_RNE, product, clamped, y0, 0);
   emit_fp(c, GSI1_F7_FMUL, RM_RNE, half, y0, GSI1_HALF, 0);

   for (unsigned step = 0; step < GSI1_ROOT_STEPS; step++) {
      uint32_t err = new_value(c);
      emit_r4(c, GSI1_OP_NMSUB, RM_RNE, err, product, half, GSI1_HALF, 0);
      if (step + 1u < GSI1_ROOT_STEPS) {
         uint32_t next_prod = new_value(c);
         emit_r4(c, GSI1_OP_MADD, RM_RNE, next_prod, product, err, product, 0);
         product = next_prod;
      }
      uint32_t next_half = new_value(c);
      emit_r4(c, GSI1_OP_MADD, RM_RNE, next_half, half, err, half, 0);
      half = next_half;
   }

   uint32_t y = new_value(c);
   uint32_t xy = new_value(c);
   emit_fp(c, GSI1_F7_FADD, RM_RNE, y, half, half, 0);
   emit_fp(c, GSI1_F7_FMUL, RM_RNE, xy, clamped, y, 0);

   if (inverse) {
      uint32_t err = new_value(c);
      emit_r4(c, GSI1_OP_NMSUB, RM_RNE, err, xy, y, GSI1_ONE, 0);
      emit_r4(c, GSI1_OP_MADD, RM_RNE, d, half, err, y, 0);
   } else {
      uint32_t err = new_value(c);
      uint32_t xhalf = new_value(c);
      emit_r4(c, GSI1_OP_NMSUB, RM_RNE, err, xy, y, GSI1_ONE, 0);
      emit_fp(c, GSI1_F7_FMUL, RM_RNE, xhalf, clamped, half, 0);
      emit_r4(c, GSI1_OP_MADD, RM_RNE, d, xhalf, err, xy, 0);
   }
}

static void
emit_not(struct ctx *c, uint32_t d, uint32_t a)
{
   emit_i(c, GSI1_OP_OPIMM, GSI1_F3_XOR, d, a, -1, 0);
}

static bool
alu_src_const(const nir_alu_instr *alu, unsigned i, uint32_t *val)
{
   if (!nir_src_is_const(alu->src[i].src))
      return false;
   unsigned comp = alu->src[i].swizzle[0];
   if (alu->src[i].src.ssa->bit_size == 1)
      *val = nir_src_comp_as_bool(alu->src[i].src, comp) ? ~0u : 0u;
   else
      *val = nir_src_comp_as_uint(alu->src[i].src, comp);
   return true;
}

static void
emit_shift_imm(struct ctx *c, unsigned f3, unsigned f7, uint32_t d,
               uint32_t a, uint32_t shamt)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_SHIFT, .opcode = GSI1_OP_OPIMM, .funct3 = f3,
      .funct7 = f7, .dst = d, .srcs = { a, GSI1_NONE, GSI1_NONE },
      .imm = (int32_t)(shamt & 0x1fu),
   });
}

static bool
try_emit_alu_imm(struct ctx *c, const nir_alu_instr *alu, uint32_t d)
{
   uint32_t cval = 0;
   unsigned other = 0;

   switch (alu->op) {
   case nir_op_iadd:
   case nir_op_iand:
   case nir_op_ior:
   case nir_op_ixor: {
      if (alu_src_const(alu, 1, &cval))
         other = 0;
      else if (alu_src_const(alu, 0, &cval))
         other = 1;
      else
         return false;
      if (!imm_fits((int64_t)(int32_t)cval))
         return false;
      unsigned f3 = GSI1_F3_ADD;
      if (alu->op == nir_op_iand)
         f3 = GSI1_F3_AND;
      else if (alu->op == nir_op_ior)
         f3 = GSI1_F3_OR;
      else if (alu->op == nir_op_ixor)
         f3 = GSI1_F3_XOR;
      emit_i(c, GSI1_OP_OPIMM, f3, d, alu_src(c, alu, other),
             (int32_t)cval, 0);
      return true;
   }
   case nir_op_isub: {
      if (!alu_src_const(alu, 1, &cval))
         return false;
      int64_t neg = -(int64_t)(int32_t)cval;
      if (!imm_fits(neg))
         return false;
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_ADD, d, alu_src(c, alu, 0),
             (int32_t)neg, 0);
      return true;
   }
   case nir_op_ishl:
   case nir_op_ishr:
   case nir_op_ushr: {
      if (!alu_src_const(alu, 1, &cval))
         return false;
      unsigned f3 = (alu->op == nir_op_ishl) ? GSI1_F3_SLL : GSI1_F3_SRL;
      unsigned f7 = (alu->op == nir_op_ishr) ? GSI1_F7_ALT : 0;
      emit_shift_imm(c, f3, f7, d, alu_src(c, alu, 0), cval);
      return true;
   }
   case nir_op_imul: {
      if (alu_src_const(alu, 1, &cval))
         other = 0;
      else if (alu_src_const(alu, 0, &cval))
         other = 1;
      else
         return false;
      if (cval == 0u || (cval & (cval - 1u)) != 0u)
         return false;
      unsigned shift = 0;
      while ((1u << shift) != cval)
         shift++;
      emit_shift_imm(c, GSI1_F3_SLL, 0, d, alu_src(c, alu, other), shift);
      return true;
   }
   case nir_op_ilt:
   case nir_op_ult: {
      if (alu->src[0].src.ssa->bit_size < 32u)
         return false;
      if (!alu_src_const(alu, 1, &cval) || !imm_fits((int64_t)(int32_t)cval))
         return false;
      unsigned f3 = (alu->op == nir_op_ilt) ? GSI1_F3_SLT : GSI1_F3_SLTU;
      emit_i(c, GSI1_OP_OPIMM, f3, d, alu_src(c, alu, 0), (int32_t)cval, 0);
      return true;
   }
   case nir_op_ige:
   case nir_op_uge: {
      if (alu->src[0].src.ssa->bit_size < 32u)
         return false;
      if (!alu_src_const(alu, 1, &cval) || !imm_fits((int64_t)(int32_t)cval))
         return false;
      unsigned f3 = (alu->op == nir_op_ige) ? GSI1_F3_SLT : GSI1_F3_SLTU;
      uint32_t t = new_value(c);
      emit_i(c, GSI1_OP_OPIMM, f3, t, alu_src(c, alu, 0), (int32_t)cval, 0);
      emit_not(c, d, t);
      return true;
   }
   case nir_op_ieq:
   case nir_op_ine: {
      if (alu->src[0].src.ssa->bit_size < 32u)
         return false;
      if (alu_src_const(alu, 1, &cval))
         other = 0;
      else if (alu_src_const(alu, 0, &cval))
         other = 1;
      else
         return false;
      uint32_t x = alu_src(c, alu, other);
      if (cval == 0u) {
         if (alu->op == nir_op_ieq)
            emit_i(c, GSI1_OP_OPIMM, GSI1_F3_SLTU, d, x, 1, 0);
         else
            emit_op(c, GSI1_F3_SLTU, 0, d, GSI1_ZERO, x);
         return true;
      }
      if (!imm_fits((int64_t)(int32_t)cval))
         return false;
      uint32_t t = new_value(c);
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_XOR, t, x, (int32_t)cval, 0);
      if (alu->op == nir_op_ieq)
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_SLTU, d, t, 1, 0);
      else
         emit_op(c, GSI1_F3_SLTU, 0, d, GSI1_ZERO, t);
      return true;
   }
   default:
      return false;
   }
}

static void
emit_alu(struct ctx *c, nir_alu_instr *alu)
{
   const nir_def *def = &alu->def;
   const unsigned bits = def->bit_size;

   switch (alu->op) {
   case nir_op_vec2:
   case nir_op_vec3:
   case nir_op_vec4:
      for (unsigned i = 0; i < def->num_components; i++)
         def_refs(c, def)[i] = alu_src(c, alu, i);
      return;
   default:
      break;
   }

   if (def->num_components != 1) {
      fail(c, "gsi1: vector %s", nir_op_infos[alu->op].name);
      return;
   }
   if (bits != 32 && bits != 16 && bits != 8 && bits != 1) {
      fail(c, "gsi1: %u-bit %s", bits, nir_op_infos[alu->op].name);
      return;
   }
   for (unsigned i = 0; i < nir_op_infos[alu->op].num_inputs; i++) {
      unsigned sb = alu->src[i].src.ssa->bit_size;
      if (sb != 32 && sb != 16 && sb != 8 && sb != 1) {
         fail(c, "gsi1: %s with a %u-bit source", nir_op_infos[alu->op].name,
              sb);
         return;
      }
   }

   uint32_t a = nir_op_infos[alu->op].num_inputs > 0 ? alu_src(c, alu, 0)
                                                      : GSI1_NONE;
   uint32_t b = nir_op_infos[alu->op].num_inputs > 1 ? alu_src(c, alu, 1)
                                                      : GSI1_NONE;
   uint32_t s3 = nir_op_infos[alu->op].num_inputs > 2 ? alu_src(c, alu, 2)
                                                       : GSI1_NONE;
   unsigned sb0 = nir_op_infos[alu->op].num_inputs > 0
                     ? alu->src[0].src.ssa->bit_size
                     : 32u;

   /* Copies of a reference need no instruction when bit width matches. */
   switch (alu->op) {
   case nir_op_mov:
   case nir_op_b2b1:
   case nir_op_b2b32:
      def_refs(c, def)[0] = a;
      return;
   case nir_op_i2i32:
      if (sb0 == 32) {
         def_refs(c, def)[0] = a;
         return;
      }
      break;
   case nir_op_u2u32:
      if (sb0 == 32) {
         def_refs(c, def)[0] = a;
         return;
      }
      break;
   case nir_op_f2f32:
      if (sb0 == 32) {
         def_refs(c, def)[0] = a;
         return;
      }
      break;
   default:
      break;
   }

   uint32_t d = def_value(c, def, 0);
   uint32_t t;

   /* 8/16-bit <-> 32-bit integer and fp16 <-> fp32 conversions. */
   switch (alu->op) {
   case nir_op_i2i32:
      t = new_value(c);
      emit_shift_imm(c, GSI1_F3_SLL, 0, t, a, 32u - sb0);
      emit_shift_imm(c, GSI1_F3_SRL, GSI1_F7_ALT, d, t, 32u - sb0);
      return;
   case nir_op_u2u32:
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, d, a,
             sb0 == 8 ? 0xff : 0xffff, 0);
      return;
   case nir_op_i2i8:
   case nir_op_u2u8:
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, d, a, 0xff, 0);
      return;
   case nir_op_i2i16:
   case nir_op_u2u16:
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, d, a, 0xffff, 0);
      return;
   case nir_op_f2f16:
   case nir_op_f2f16_rtne:
   case nir_op_f2f16_rtz:
      emit_r(c, GSI1_OP_CUSTOM2, GSI1_F3_PACK, GSI1_F7_PACKH, d, a, GSI1_ZERO,
             0);
      return;
   case nir_op_f2f32:
      emit_r(c, GSI1_OP_CUSTOM2, GSI1_F3_PACK, GSI1_F7_UNPACKH, d, a, GSI1_NONE,
             SUB(0));
      return;
   default:
      break;
   }

   if (try_emit_alu_imm(c, alu, d))
      return;

   switch (alu->op) {
   case nir_op_iadd: emit_op(c, GSI1_F3_ADD, 0, d, a, b); break;
   case nir_op_isub: emit_op(c, GSI1_F3_ADD, GSI1_F7_ALT, d, a, b); break;
   case nir_op_ineg: emit_op(c, GSI1_F3_ADD, GSI1_F7_ALT, d, GSI1_ZERO, a); break;
   case nir_op_iabs:
      t = new_value(c);
      emit_op(c, GSI1_F3_ADD, GSI1_F7_ALT, t, GSI1_ZERO, a);
      emit_op(c, GSI1_F3_MAX, GSI1_F7_MINMAX, d, a, t);
      break;
   case nir_op_imul: emit_op(c, GSI1_F3_MUL, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_imul_high: emit_op(c, GSI1_F3_MULH, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_umul_high: emit_op(c, GSI1_F3_MULHU, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_idiv: emit_op(c, GSI1_F3_DIV, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_udiv: emit_op(c, GSI1_F3_DIVU, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_irem: emit_op(c, GSI1_F3_REM, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_imod: {
      /* C-17: OpSMod = r + ((r != 0 && (r ^ b) < 0) ? b : 0). */
      uint32_t r = new_value(c);
      uint32_t nz = new_value(c);
      uint32_t xb = new_value(c);
      uint32_t ds = new_value(c);
      uint32_t fix = new_value(c);
      uint32_t adj = new_value(c);
      emit_op(c, GSI1_F3_REM, GSI1_F7_MULDIV, r, a, b);
      emit_op(c, GSI1_F3_SLTU, 0, nz, GSI1_ZERO, r);
      emit_op(c, GSI1_F3_XOR, 0, xb, r, b);
      emit_op(c, GSI1_F3_SLT, 0, ds, xb, GSI1_ZERO);
      emit_op(c, GSI1_F3_AND, 0, fix, nz, ds);
      emit_op(c, GSI1_F3_AND, 0, adj, fix, b);
      emit_op(c, GSI1_F3_ADD, 0, d, r, adj);
      break;
   }
   case nir_op_umod: emit_op(c, GSI1_F3_REMU, GSI1_F7_MULDIV, d, a, b); break;
   case nir_op_imin: emit_op(c, GSI1_F3_MIN, GSI1_F7_MINMAX, d, a, b); break;
   case nir_op_imax: emit_op(c, GSI1_F3_MAX, GSI1_F7_MINMAX, d, a, b); break;
   case nir_op_umin: emit_op(c, GSI1_F3_MINU, GSI1_F7_MINMAX, d, a, b); break;
   case nir_op_umax: emit_op(c, GSI1_F3_MAXU, GSI1_F7_MINMAX, d, a, b); break;
   case nir_op_iand: emit_op(c, GSI1_F3_AND, 0, d, a, b); break;
   case nir_op_ior: emit_op(c, GSI1_F3_OR, 0, d, a, b); break;
   case nir_op_ixor: emit_op(c, GSI1_F3_XOR, 0, d, a, b); break;
   case nir_op_inot: emit_not(c, d, a); break;
   case nir_op_ishl: emit_op(c, GSI1_F3_SLL, 0, d, a, b); break;
   case nir_op_ishr: emit_op(c, GSI1_F3_SRL, GSI1_F7_ALT, d, a, b); break;
   case nir_op_ushr: emit_op(c, GSI1_F3_SRL, 0, d, a, b); break;

   /* Compares write all ones or zero (ghci.md 12.2).
    * C-03: Sign-/zero-extend 8/16-bit integer sources before comparing. */
   case nir_op_ilt:
   case nir_op_ige: {
      uint32_t sa = a, sb = b;
      if (sb0 == 8 || sb0 == 16) {
         uint32_t ta = new_value(c), tb = new_value(c);
         sa = new_value(c);
         sb = new_value(c);
         emit_shift_imm(c, GSI1_F3_SLL, 0, ta, a, 32u - sb0);
         emit_shift_imm(c, GSI1_F3_SRL, GSI1_F7_ALT, sa, ta, 32u - sb0);
         emit_shift_imm(c, GSI1_F3_SLL, 0, tb, b, 32u - sb0);
         emit_shift_imm(c, GSI1_F3_SRL, GSI1_F7_ALT, sb, tb, 32u - sb0);
      }
      if (alu->op == nir_op_ilt) {
         emit_op(c, GSI1_F3_SLT, 0, d, sa, sb);
      } else {
         t = new_value(c);
         emit_op(c, GSI1_F3_SLT, 0, t, sa, sb);
         emit_not(c, d, t);
      }
      break;
   }
   case nir_op_ult:
   case nir_op_uge: {
      uint32_t sa = a, sb = b;
      if (sb0 == 8 || sb0 == 16) {
         int32_t mask = (sb0 == 8) ? 0xff : 0xffff;
         sa = new_value(c);
         sb = new_value(c);
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, sa, a, mask, 0);
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, sb, b, mask, 0);
      }
      if (alu->op == nir_op_ult) {
         emit_op(c, GSI1_F3_SLTU, 0, d, sa, sb);
      } else {
         t = new_value(c);
         emit_op(c, GSI1_F3_SLTU, 0, t, sa, sb);
         emit_not(c, d, t);
      }
      break;
   }
   case nir_op_ine:
   case nir_op_ieq: {
      uint32_t sa = a, sb = b;
      if (sb0 == 8 || sb0 == 16) {
         int32_t mask = (sb0 == 8) ? 0xff : 0xffff;
         sa = new_value(c);
         sb = new_value(c);
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, sa, a, mask, 0);
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, sb, b, mask, 0);
      }
      t = new_value(c);
      emit_op(c, GSI1_F3_XOR, 0, t, sa, sb);
      if (alu->op == nir_op_ine)
         emit_op(c, GSI1_F3_SLTU, 0, d, GSI1_ZERO, t);
      else
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_SLTU, d, t, 1, 0);
      break;
   }

   case nir_op_fadd: emit_fp(c, GSI1_F7_FADD, RM_RNE, d, a, b, 0); break;
   case nir_op_fsub: emit_fp(c, GSI1_F7_FSUB, RM_RNE, d, a, b, 0); break;
   case nir_op_fmul: emit_fp(c, GSI1_F7_FMUL, RM_RNE, d, a, b, 0); break;
   case nir_op_fmin: emit_fp(c, GSI1_F7_FMINMAX, 0, d, a, b, 0); break;
   case nir_op_fmax: emit_fp(c, GSI1_F7_FMINMAX, 1, d, a, b, 0); break;
   case nir_op_fneg:
      /* The sign of -a, the magnitude of a. */
      emit_fp(c, GSI1_F7_FSGNJ, 0, d, a, a, GSI1_W1_N2);
      break;
   case nir_op_fabs:
      emit_fp(c, GSI1_F7_FSGNJ, 0, d, a, GSI1_ZERO, 0);
      break;
   case nir_op_fsat:
      emit_fp(c, GSI1_F7_FADD, RM_RNE, d, a, GSI1_ZERO, GSI1_W1_SAT);
      break;
   case nir_op_ffma:
      emit_r4(c, GSI1_OP_MADD, RM_RNE, d, a, b, s3, 0);
      break;
   case nir_op_fsqrt:
      emit_root(c, false, d, a);
      break;
   case nir_op_frcp:
      emit_reciprocal(c, d, a);
      break;
   case nir_op_frsq:
      emit_root(c, true, d, a);
      break;
   case nir_op_fexp2:
      if (c->o->no_transcendental) {
         fail(c, "gsi1: exp2 needs the transcendental unit");
         return;
      }
      emit_c3(c, 3, 2, d, a);
      break;
   case nir_op_flog2:
      if (c->o->no_transcendental) {
         fail(c, "gsi1: log2 needs the transcendental unit");
         return;
      }
      emit_c3(c, 3, 3, d, a);
      break;
   case nir_op_fsin:
      if (c->o->no_transcendental) {
         fail(c, "gsi1: sin needs the transcendental unit");
         return;
      }
      emit_c3(c, 3, 4, d, a);
      break;
   case nir_op_fcos:
      if (c->o->no_transcendental) {
         fail(c, "gsi1: cos needs the transcendental unit");
         return;
      }
      emit_c3(c, 3, 5, d, a);
      break;
   case nir_op_ffract: emit_c3(c, 3, 6, d, a); break;
   case nir_op_ffloor:
      emit_fp(c, GSI1_F7_FROUND, RM_RDN, d, a, GSI1_RS2_FROUND, 0);
      break;
   case nir_op_fceil:
      emit_fp(c, GSI1_F7_FROUND, RM_RUP, d, a, GSI1_RS2_FROUND, 0);
      break;
   case nir_op_ftrunc:
      emit_fp(c, GSI1_F7_FROUND, RM_RTZ, d, a, GSI1_RS2_FROUND, 0);
      break;
   case nir_op_fround_even:
      emit_fp(c, GSI1_F7_FROUND, RM_RNE, d, a, GSI1_RS2_FROUND, 0);
      break;
   /* C-03: Unpack fp16 / sign- or zero-extend 8/16-bit integer sources cleanly. */
   case nir_op_f2i32:
   case nir_op_f2u32: {
      uint32_t sa = a;
      if (sb0 == 16) {
         sa = new_value(c);
         emit_r(c, GSI1_OP_CUSTOM2, GSI1_F3_PACK, GSI1_F7_UNPACKH, sa, a,
                GSI1_NONE, SUB(0));
      }
      emit_fp(c, GSI1_F7_FCVT_W_S, RM_RTZ, d, sa,
              alu->op == nir_op_f2u32 ? 1 : 0, 0);
      break;
   }
   case nir_op_i2f32: {
      uint32_t sa = a;
      if (sb0 == 8 || sb0 == 16) {
         uint32_t ta = new_value(c);
         sa = new_value(c);
         emit_shift_imm(c, GSI1_F3_SLL, 0, ta, a, 32u - sb0);
         emit_shift_imm(c, GSI1_F3_SRL, GSI1_F7_ALT, sa, ta, 32u - sb0);
      }
      emit_fp(c, GSI1_F7_FCVT_S_W, RM_RNE, d, sa, 0, 0);
      break;
   }
   case nir_op_u2f32: {
      uint32_t sa = a;
      if (sb0 == 8 || sb0 == 16) {
         sa = new_value(c);
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, sa, a,
                sb0 == 8 ? 0xff : 0xffff, 0);
      }
      emit_fp(c, GSI1_F7_FCVT_S_W, RM_RNE, d, sa, 1, 0);
      break;
   }

   case nir_op_feq:
   case nir_op_fneu:
   case nir_op_flt:
   case nir_op_fge: {
      uint32_t sa = a, sb = b;
      if (sb0 == 16) {
         sa = new_value(c);
         sb = new_value(c);
         emit_r(c, GSI1_OP_CUSTOM2, GSI1_F3_PACK, GSI1_F7_UNPACKH, sa, a,
                GSI1_NONE, SUB(0));
         emit_r(c, GSI1_OP_CUSTOM2, GSI1_F3_PACK, GSI1_F7_UNPACKH, sb, b,
                GSI1_NONE, SUB(0));
      }
      if (alu->op == nir_op_feq)
         emit_fp(c, GSI1_F7_FCMP, 2, d, sa, sb, 0);
      else if (alu->op == nir_op_fneu)
         emit_fp(c, GSI1_F7_FCMP, 3, d, sa, sb, 0);
      else if (alu->op == nir_op_flt)
         emit_fp(c, GSI1_F7_FCMP, 1, d, sa, sb, 0);
      else
         emit_fp(c, GSI1_F7_FCMP, 0, d, sb, sa, 0);
      break;
   }

   case nir_op_bcsel:
   case nir_op_bitfield_select:
      /* sel: (a & b) | (~a & c), bitwise. */
      emit_r4(c, GSI1_OP_CUSTOM3, 0, d, a, b, s3, 0);
      break;
   case nir_op_b2f32: emit_op(c, GSI1_F3_AND, 0, d, a, GSI1_ONE); break;
   case nir_op_b2i32: emit_op(c, GSI1_F3_AND, 0, d, a, GSI1_ONEI); break;

   /* GHCI 1.1 native integer dot product (CAP_SHADER_INT_DOT_PRODUCT). */
   case nir_op_sdot_4x8_iadd:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_SDOT4));
      break;
   case nir_op_udot_4x8_uadd:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_UDOT4));
      break;
   case nir_op_sudot_4x8_iadd:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_SUDOT4));
      break;
   case nir_op_sdot_4x8_iadd_sat:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_SDOT4) | GSI1_W1_SAT);
      break;
   case nir_op_udot_4x8_uadd_sat:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_UDOT4) | GSI1_W1_SAT);
      break;
   case nir_op_sudot_4x8_iadd_sat:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_SUDOT4) | GSI1_W1_SAT);
      break;
   case nir_op_sdot_2x16_iadd:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_SDOT2));
      break;
   case nir_op_udot_2x16_uadd:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_UDOT2));
      break;
   case nir_op_sdot_2x16_iadd_sat:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_SDOT2) | GSI1_W1_SAT);
      break;
   case nir_op_udot_2x16_uadd_sat:
      emit_r4_fmt(c, GSI1_OP_CUSTOM2, GSI1_F3_DOT, 1, d, a, b, s3,
                  SUB(GSI1_DOT_UDOT2) | GSI1_W1_SAT);
      break;
   default:
      fail(c, "gsi1: ALU op %s", nir_op_infos[alu->op].name);
      break;
   }
}

static void
emit_load_const(struct ctx *c, nir_load_const_instr *lc)
{
   for (unsigned i = 0; i < lc->def.num_components; i++) {
      uint32_t bits;
      switch (lc->def.bit_size) {
      case 1: bits = lc->value[i].b ? ~0u : 0; break;
      case 8: bits = lc->value[i].u8; break;
      case 16: bits = lc->value[i].u16; break;
      case 32: bits = lc->value[i].u32; break;
      default:
         fail(c, "gsi1: %u-bit constant", lc->def.bit_size);
         return;
      }
      def_refs(c, &lc->def)[i] = imm32(c, bits);
   }
}

static void
emit_undef(struct ctx *c, nir_undef_instr *u)
{
   for (unsigned i = 0; i < u->def.num_components; i++)
      def_refs(c, &u->def)[i] = GSI1_ZERO;
}

/* I/O ------------------------------------------------------------------ */

static void
setup_attributes(struct ctx *c)
{
   uint8_t comps[16];
   bool given = false;

   memcpy(comps, c->o->attribute_components, sizeof(comps));
   for (unsigned i = 0; i < 16; i++)
      given |= comps[i] != 0;

   if (!given) {
      /* The attribute formats are not known: take the shader's types. */
      nir_foreach_function_impl(impl, c->nir) {
         nir_foreach_block(block, impl) {
            nir_foreach_instr(instr, block) {
               if (instr->type != nir_instr_type_intrinsic)
                  continue;
               nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
               if (intr->intrinsic != nir_intrinsic_load_input)
                  continue;
               unsigned loc = nir_intrinsic_io_semantics(intr).location -
                              VERT_ATTRIB_GENERIC0;
               unsigned need = nir_intrinsic_component(intr) +
                               intr->def.num_components;
               if (loc < 16)
                  comps[loc] = MAX2(comps[loc], need);
            }
         }
      }
   }

   unsigned base = 0;
   for (unsigned i = 0; i < 16; i++) {
      c->attr_base[i] = base;
      c->attr_comps[i] = MIN2(comps[i], 4);
      base += c->attr_comps[i];
   }
   unsigned reg_limit = MIN2(c->o->max_regs ? c->o->max_regs : 60u, 60u);
   if (base > reg_limit)
      fail(c, "gsi1: %u attribute registers; at most %u", base, reg_limit);
   c->info->used_regs = MAX2(c->info->used_regs, base);
}

/* An interpolated input: b0 lda(w,0) + b1 lda(w,1) + b2 lda(w,2), with the
 * perspective-correct barycentrics the rasterizer leaves in r0..r2 (or the
 * centroid ones in r7..r9), ghci.md 12.10.3. */
static uint32_t
lda(struct ctx *c, unsigned word, unsigned vertex)
{
   uint32_t v = new_value(c);
   emit_i(c, GSI1_OP_CUSTOM1, 5, v, GSI1_NONE,
          GSI1_LDA(GSI1_PT_VARYING(word), vertex), 0);
   return v;
}

static void
emit_fs_input(struct ctx *c, nir_intrinsic_instr *intr, bool interpolated)
{
   nir_io_semantics sem = nir_intrinsic_io_semantics(intr);
   unsigned first_reg = 0;

   /* GHCI 1.1: fragment-shader lda of PT words 68 (LAYER) and 69 (VIEWPORT). */
   if (c->o->is_v11 &&
       (sem.location == VARYING_SLOT_LAYER ||
        sem.location == VARYING_SLOT_VIEWPORT)) {
      unsigned pt_word = (sem.location == VARYING_SLOT_LAYER)
                            ? GSI1_PT_LAYER
                            : GSI1_PT_VIEWPORT_INDEX;
      uint32_t v = new_value(c);
      emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_LDA, v, GSI1_NONE,
             GSI1_LDA(pt_word, 0u), 0);
      def_refs(c, &intr->def)[0] = v;
      return;
   }

   if (sem.location < VARYING_SLOT_VAR0 ||
       sem.location >= VARYING_SLOT_VAR0 + 16) {
      fail(c, "gsi1: fragment input %s",
           gl_varying_slot_name_for_stage(sem.location, MESA_SHADER_FRAGMENT));
      return;
   }
   if (interpolated) {
      nir_def *bary = intr->src[0].ssa;
      if (c->bary[bary->index] == 0) {
         fail(c, "gsi1: an interpolation the rasterizer does not give");
         return;
      }
      first_reg = c->bary[bary->index] == 2 ? GSI1_IN_CENTROID_B0 : GSI1_IN_B0;
   }

   unsigned loc = sem.location - VARYING_SLOT_VAR0;
   for (unsigned i = 0; i < intr->def.num_components; i++) {
      unsigned word = 4 * loc + nir_intrinsic_component(intr) + i;
      if (!interpolated) {
         /* Flat: the provoking vertex, vertex 0. */
         def_refs(c, &intr->def)[i] = lda(c, word, 0);
         continue;
      }
      uint32_t acc = new_value(c);
      emit_fp(c, GSI1_F7_FMUL, RM_RNE, acc, fixed_value(c, first_reg),
              lda(c, word, 0), 0);
      for (unsigned k = 1; k < 3; k++) {
         uint32_t n = new_value(c);
         emit_r4(c, GSI1_OP_MADD, RM_RNE, n, fixed_value(c, first_reg + k),
                 lda(c, word, k), acc, 0);
         acc = n;
      }
      def_refs(c, &intr->def)[i] = acc;
   }
}

static void
emit_exp(struct ctx *c, uint32_t value, unsigned target)
{
   emit_s(c, GSI1_OP_CUSTOM1, 4, GSI1_NONE, value, target, 0);
}

static void
emit_store_output(struct ctx *c, nir_intrinsic_instr *intr)
{
   nir_io_semantics sem = nir_intrinsic_io_semantics(intr);
   unsigned comp = nir_intrinsic_component(intr);
   unsigned mask = nir_intrinsic_write_mask(intr);
   unsigned n = intr->src[0].ssa->num_components;

   for (unsigned i = 0; i < n; i++) {
      if (!(mask & (1u << i)))
         continue;
      uint32_t v = src_ref(c, intr->src[0], i);
      unsigned cc = comp + i;
      int target = -1;

      if (c->nir->info.stage == MESA_SHADER_VERTEX) {
         if (sem.location == VARYING_SLOT_POS) {
            target = GSI1_EXP_POS(cc);
         } else if (sem.location == VARYING_SLOT_PSIZ) {
            /* The point size is fixed at 1.0 (ghci.md 12.10.3). */
            continue;
         } else if (sem.location == VARYING_SLOT_LAYER) {
            target = GSI1_EXP_LAYER;
         } else if (sem.location == VARYING_SLOT_VIEWPORT) {
            target = GSI1_EXP_VIEWPORT_INDEX;
         } else if (sem.location >= VARYING_SLOT_VAR0 &&
                    sem.location < VARYING_SLOT_VAR0 + 16) {
            unsigned loc = sem.location - VARYING_SLOT_VAR0;
            target = GSI1_EXP_VARYING(4 * loc + cc);
            c->info->varying_count = MAX2(c->info->varying_count, loc + 1);
         }
      } else if (c->nir->info.stage == MESA_SHADER_FRAGMENT) {
         if (sem.location >= FRAG_RESULT_DATA0 &&
             sem.location < FRAG_RESULT_DATA0 + GSI1_COLOR_ATTACHMENTS) {
            unsigned k = sem.location - FRAG_RESULT_DATA0;
            if (sem.dual_source_blend_index)
               target = k == 0 ? (int)GSI1_EXP_COLOR0_SRC1(cc) : -1;
            else
               target = GSI1_EXP_COLOR(k, cc);
         } else if (sem.location == FRAG_RESULT_DEPTH) {
            /* C-04 (§8.1/§12.11): EarlyFragmentTests + fs_depth_export is
             * INVALID_OP; Vulkan ignores written FragDepth when early tests
             * are forced, so drop the depth export and flag. */
            if (c->nir->info.fs.early_fragment_tests)
               continue;
            target = GSI1_EXP_DEPTH;
            c->info->fs_depth_export = true;
         } else if (sem.location == FRAG_RESULT_SAMPLE_MASK) {
            /* C-08 (§8.1/§12.11): exporting SAMPLE_MASK can clear covered
             * samples, so fs_discard must be set. */
            c->info->fs_discard = true;
            c->sample_mask_ref = v;
            c->wrote_sample_mask = true;
            continue;
         }
      }

      if (target < 0) {
         fail(c, "gsi1: output %s",
              gl_varying_slot_name_for_stage(sem.location,
                                             c->nir->info.stage));
         return;
      }
      emit_exp(c, v, target);
   }
}

/* Memory --------------------------------------------------------------- */

/*
 * A load with ACCESS_INCLUDE_HELPERS in a fragment program on a GPU with
 * CAP_LOAD_EXEC: lw.x, which the helper and killed lanes make too (a plain
 * load gives them 0).  lbu and lhu have no .x form, so an 8 or 16-bit value
 * is taken out of the word that holds it; it does not cross the word, since
 * 16-bit accesses are 2-byte aligned.
 */
static void
emit_load_global_exec(struct ctx *c, uint32_t d, unsigned bits, uint32_t addr)
{
   if (bits == 32) {
      emit_i(c, GSI1_OP_LOAD, GSI1_F3_LW, d, addr, 0, SUB(GSI1_LD_X));
      return;
   }

   uint32_t word_addr = new_value(c);
   uint32_t word = new_value(c);
   uint32_t byte = new_value(c);
   uint32_t shift = new_value(c);
   uint32_t value = new_value(c);
   emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, word_addr, addr, -4, 0);
   emit_i(c, GSI1_OP_LOAD, GSI1_F3_LW, word, word_addr, 0, SUB(GSI1_LD_X));
   emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, byte, addr, 3, 0);
   emit_shift_imm(c, GSI1_F3_SLL, 0, shift, byte, 3);
   emit_op(c, GSI1_F3_SRL, 0, value, word, shift);
   emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, d, value,
          bits == 8 ? 0xff : 0xffff, 0);
}

static void
emit_load_global(struct ctx *c, nir_intrinsic_instr *intr)
{
   unsigned bits = intr->def.bit_size;
   unsigned f3 = GSI1_F3_LW;
   if (bits == 8) {
      if (!c->o->has_storage_8bit) {
         fail(c, "gsi1: 8-bit global load without CAP_STORAGE_8BIT");
         return;
      }
      f3 = GSI1_F3_LBU;
   } else if (bits == 16) {
      if (!c->o->has_storage_16bit) {
         fail(c, "gsi1: 16-bit global load without CAP_STORAGE_16BIT");
         return;
      }
      f3 = GSI1_F3_LHU;
   }
   uint32_t d = def_value(c, &intr->def, 0);
   if (c->nir->info.stage == MESA_SHADER_FRAGMENT && c->o->has_load_exec &&
       (nir_intrinsic_access(intr) & ACCESS_INCLUDE_HELPERS)) {
      emit_load_global_exec(c, d, bits, src_ref(c, intr->src[0], 0));
      return;
   }
   if (c->fs_alive != GSI1_NONE &&
       !(nir_intrinsic_access(intr) & ACCESS_INCLUDE_HELPERS)) {
      /* C-07(b) / V17-C1 (§16.1 rule 3): On GHCI 1.0 fragment shaders, guard
       * ONLY global loads whose address is not statically guaranteed mapped in
       * helper lanes (dynamic descriptor array indices, BDA / pointer loads),
       * leaving constant-descriptor robust UBO/SSBO loads (ACCESS_INCLUDE_HELPERS)
       * intact so helper-lane derivatives and implicit texture LOD stay exact. */
      uint32_t saved_ex = new_value(c);
      uint32_t raw = new_value(c);
      emit_c3(c, 1, EXEC_SAVE, saved_ex, GSI1_NONE);
      emit_exec(c, EXEC_AND, c->fs_alive);
      emit_i(c, GSI1_OP_LOAD, f3, raw, src_ref(c, intr->src[0], 0), 0, 0);
      emit_exec(c, EXEC_SET, saved_ex);
      /* fs_alive is a GSI1 Boolean (0xFFFFFFFF or 0x00000000 per §12.2). */
      emit_op(c, GSI1_F3_AND, 0, d, raw, c->fs_alive);
      return;
   }
   emit_i(c, GSI1_OP_LOAD, f3, d, src_ref(c, intr->src[0], 0), 0, 0);
}

static void
emit_store_global(struct ctx *c, nir_intrinsic_instr *intr)
{
   unsigned bits = intr->src[0].ssa->bit_size;
   unsigned f3 = GSI1_F3_SW;
   if (bits == 8) {
      if (!c->o->has_storage_8bit) {
         fail(c, "gsi1: 8-bit global store without CAP_STORAGE_8BIT");
         return;
      }
      f3 = GSI1_F3_SB;
   } else if (bits == 16) {
      if (!c->o->has_storage_16bit) {
         fail(c, "gsi1: 16-bit global store without CAP_STORAGE_16BIT");
         return;
      }
      f3 = GSI1_F3_SH;
   }
   if (c->nir->info.stage == MESA_SHADER_FRAGMENT)
      c->info->fs_side_effects = true;
   uint32_t saved = padded_guard_begin(c);
   emit_s(c, GSI1_OP_STORE, f3, src_ref(c, intr->src[1], 0),
          src_ref(c, intr->src[0], 0), 0, SUB(GSI1_SW_PLAIN));
   padded_guard_end(c, saved);
}

static void
emit_load_push_constant(struct ctx *c, nir_intrinsic_instr *intr)
{
   unsigned base = nir_intrinsic_base(intr);

   if (nir_src_is_const(intr->src[0])) {
      unsigned word = (base + nir_src_as_uint(intr->src[0])) / 4;
      if (word < GSI1_C_COUNT) {
         def_refs(c, &intr->def)[0] = GSI1_C(word);
         return;
      }
      uint32_t d = def_value(c, &intr->def, 0);
      emit_i(c, GSI1_OP_LOAD, GSI1_F3_LWC, d, GSI1_ZERO, word, 0);
      return;
   }

   /* lwc reads word rs1 + imm of the bank. */
   uint32_t idx = new_value(c);
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_SHIFT, .opcode = GSI1_OP_OPIMM, .funct3 = GSI1_F3_SRL,
      .dst = idx, .srcs = { src_ref(c, intr->src[0], 0), GSI1_NONE, GSI1_NONE },
      .imm = 2,
   });
   uint32_t d = def_value(c, &intr->def, 0);
   emit_i(c, GSI1_OP_LOAD, GSI1_F3_LWC, d, idx, base / 4, 0);
}

static void
emit_load_shared(struct ctx *c, nir_intrinsic_instr *intr)
{
   unsigned bits = intr->def.bit_size;
   unsigned sub = 0;
   if (bits == 8) {
      if (!c->o->has_storage_8bit) {
         fail(c, "gsi1: 8-bit shared load without CAP_STORAGE_8BIT");
         return;
      }
      sub = 2u; /* ldsbu */
   } else if (bits == 16) {
      if (!c->o->has_storage_16bit) {
         fail(c, "gsi1: 16-bit shared load without CAP_STORAGE_16BIT");
         return;
      }
      sub = 4u; /* ldshu */
   }
   uint32_t d = def_value(c, &intr->def, 0);
   emit_i(c, GSI1_OP_CUSTOM0, 0, d, src_ref(c, intr->src[0], 0),
          nir_intrinsic_base(intr), SUB(sub));
}

static void
emit_store_shared(struct ctx *c, nir_intrinsic_instr *intr)
{
   unsigned bits = intr->src[0].ssa->bit_size;
   unsigned sub = 0;
   if (bits == 8) {
      if (!c->o->has_storage_8bit) {
         fail(c, "gsi1: 8-bit shared store without CAP_STORAGE_8BIT");
         return;
      }
      sub = 1u; /* stsb */
   } else if (bits == 16) {
      if (!c->o->has_storage_16bit) {
         fail(c, "gsi1: 16-bit shared store without CAP_STORAGE_16BIT");
         return;
      }
      sub = 2u; /* stsh */
   }
   uint32_t saved = padded_guard_begin(c);
   emit_s(c, GSI1_OP_CUSTOM0, 1, src_ref(c, intr->src[1], 0),
          src_ref(c, intr->src[0], 0), nir_intrinsic_base(intr), SUB(sub));
   padded_guard_end(c, saved);
}

static int
atomic_sub(nir_atomic_op op)
{
   /* ghci.md 12.5: the atom sub-operations. */
   switch (op) {
   case nir_atomic_op_iand: return 0;
   case nir_atomic_op_ior: return 1;
   case nir_atomic_op_ixor: return 2;
   case nir_atomic_op_xchg: return 3;
   case nir_atomic_op_iadd: return 4;
   case nir_atomic_op_isub: return 5;
   case nir_atomic_op_imax: return 6;
   case nir_atomic_op_imin: return 7;
   case nir_atomic_op_umax: return 8;
   case nir_atomic_op_umin: return 9;
   case nir_atomic_op_cmpxchg: return 10;
   default: return -1;
   }
}

static void
emit_atomic(struct ctx *c, nir_intrinsic_instr *intr, bool shared, bool swap)
{
   int sub = atomic_sub(nir_intrinsic_atomic_op(intr));
   if (sub < 0) {
      fail(c, "gsi1: atomic operation %d", nir_intrinsic_atomic_op(intr));
      return;
   }
   if (shared && nir_intrinsic_base(intr) != 0) {
      fail(c, "gsi1: a shared atomic with a base");
      return;
   }
   if (!shared && c->nir->info.stage == MESA_SHADER_FRAGMENT)
      c->info->fs_side_effects = true;
   uint32_t d = def_value(c, &intr->def, 0);
   uint32_t addr = src_ref(c, intr->src[0], 0);
   /* cmpxchg: the new value in rs2, the compare value in rs3. */
   uint32_t data = src_ref(c, intr->src[swap ? 2 : 1], 0);
   uint32_t cmp = swap ? src_ref(c, intr->src[1], 0) : GSI1_NONE;
   uint32_t saved = padded_guard_begin(c);
   emit_r4(c, GSI1_OP_CUSTOM0, 2, d, addr, data, cmp,
           SUB(sub | (shared ? 16 : 0)));
   padded_guard_end(c, saved);
}

/* Intrinsics ------------------------------------------------------------ */

static void
set_operand(struct ctx *c, nir_intrinsic_instr *intr, const uint32_t *ops)
{
   for (unsigned i = 0; i < intr->def.num_components; i++)
      def_refs(c, &intr->def)[i] = ops[i];
}

static void emit_jump_flags(struct ctx *c, uint32_t flag);

static void
emit_intrinsic(struct ctx *c, nir_intrinsic_instr *intr)
{
   const mesa_shader_stage stage = c->nir->info.stage;

   switch (intr->intrinsic) {
   case nir_intrinsic_decl_reg: {
      unsigned rbits = nir_intrinsic_bit_size(intr);
      if (rbits != 32 && rbits != 16 && rbits != 8 && rbits != 1) {
         fail(c, "gsi1: a %u-bit register", rbits);
         return;
      }
      for (unsigned i = 0; i < nir_intrinsic_num_components(intr); i++)
         def_refs(c, &intr->def)[i] = new_value(c);
      return;
   }
   case nir_intrinsic_load_reg:
      for (unsigned i = 0; i < intr->def.num_components; i++)
         emit_mov(c, def_value(c, &intr->def, i), src_ref(c, intr->src[0], i));
      return;
   case nir_intrinsic_store_reg: {
      unsigned mask = nir_intrinsic_write_mask(intr);
      for (unsigned i = 0; i < intr->src[0].ssa->num_components; i++)
         if (mask & (1u << i))
            emit_mov(c, src_ref(c, intr->src[1], i),
                     src_ref(c, intr->src[0], i));
      return;
   }

   case nir_intrinsic_load_input:
      if (stage == MESA_SHADER_VERTEX) {
         unsigned loc = nir_intrinsic_io_semantics(intr).location -
                        VERT_ATTRIB_GENERIC0;
         if (loc >= 16) {
            fail(c, "gsi1: vertex input %u", loc);
            return;
         }
         for (unsigned i = 0; i < intr->def.num_components; i++) {
            unsigned cc = nir_intrinsic_component(intr) + i;
            if (cc < c->attr_comps[loc])
               def_refs(c, &intr->def)[i] =
                  fixed_value(c, c->attr_base[loc] + cc);
            else
               /* What the format does not have: (0, 0, 0, 1). */
               def_refs(c, &intr->def)[i] = cc == 3 ? GSI1_ONE : GSI1_ZERO;
         }
      } else if (stage == MESA_SHADER_FRAGMENT) {
         emit_fs_input(c, intr, false);
      } else {
         fail(c, "gsi1: load_input in this stage");
      }
      return;
   case nir_intrinsic_load_interpolated_input:
      emit_fs_input(c, intr, true);
      return;
   case nir_intrinsic_load_barycentric_pixel:
   case nir_intrinsic_load_barycentric_sample:
   case nir_intrinsic_load_barycentric_centroid:
      if (nir_intrinsic_interp_mode(intr) == INTERP_MODE_NOPERSPECTIVE) {
         /* The rasterizer gives perspective-correct barycentrics only. */
         fail(c, "gsi1: noperspective interpolation");
         return;
      }
      if (intr->intrinsic == nir_intrinsic_load_barycentric_centroid) {
         c->bary[intr->def.index] = 2;
         c->info->fs_centroid = true;
      } else {
         c->bary[intr->def.index] = 1;
      }
      for (unsigned i = 0; i < intr->def.num_components; i++)
         def_refs(c, &intr->def)[i] = GSI1_ZERO;
      return;
   case nir_intrinsic_store_output:
      emit_store_output(c, intr);
      return;

   case nir_intrinsic_load_frag_coord: {
      uint32_t w_ref = GSI1_ONE;
      if (nir_def_components_read(&intr->def) & 0x8) {
         /* PT word 3 stores clip-space POS.w; sum(b_k * w_k) = w, so
          * gl_FragCoord.w = 1 / w = rcp(sum(b_k * lda(3, k))). */
         uint32_t acc = new_value(c);
         uint32_t w0 = new_value(c);
         emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_LDA, w0, GSI1_NONE,
                GSI1_LDA(3u, 0u), 0);
         emit_fp(c, GSI1_F7_FMUL, RM_RNE, acc, fixed_value(c, GSI1_IN_B0),
                 w0, 0);
         for (unsigned k = 1; k < 3; k++) {
            uint32_t wk = new_value(c);
            uint32_t n = new_value(c);
            emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_LDA, wk, GSI1_NONE,
                   GSI1_LDA(3u, k), 0);
            emit_r4(c, GSI1_OP_MADD, RM_RNE, n,
                    fixed_value(c, GSI1_IN_B0 + k), wk, acc, 0);
            acc = n;
         }
         w_ref = new_value(c);
         emit_reciprocal(c, w_ref, acc);
      }
      uint32_t z_ref = fixed_value(c, GSI1_IN_Z);
      if (nir_def_components_read(&intr->def) & 0x4) {
         z_ref = new_value(c);
         emit_fp(c, GSI1_F7_FADD, RM_RNE, z_ref, fixed_value(c, GSI1_IN_Z),
                 GSI1_ZERO, GSI1_W1_SAT);
      }
      uint32_t ops[4] = { fixed_value(c, GSI1_IN_X), fixed_value(c, GSI1_IN_Y),
                          z_ref, w_ref };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_point_coord: {
      uint32_t ops[2] = { fixed_value(c, GSI1_IN_POINT_S),
                          fixed_value(c, GSI1_IN_POINT_T) };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_primitive_id: {
      uint32_t ops[1] = { GSI1_PRIM };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_front_face: {
      uint32_t ops[1] = { GSI1_FRONT };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_sample_mask_in: {
      uint32_t ops[1] = { fixed_value(c, GSI1_IN_SAMPLE_MASK) };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_vertex_id: {
      uint32_t ops[1] = { GSI1_VTX_INDEX };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_instance_id: {
      uint32_t ops[1] = { GSI1_INST_INDEX };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_view_index: {
      uint32_t ops[1] = { c->o->has_multiview ? GSI1_VIEW_IDX : GSI1_ZERO };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_subgroup_size: {
      uint32_t ops[1] = { imm32(c, 32u) };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_is_helper_invocation: {
      if (stage != MESA_SHADER_FRAGMENT) {
         uint32_t ops[1] = { GSI1_ZERO };
         set_operand(c, intr, ops);
         return;
      }
      uint32_t cov0 = new_value(c);
      uint32_t d = def_value(c, &intr->def, 0);
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_SLTU, cov0,
             fixed_value(c, GSI1_IN_SAMPLE_MASK), 1, 0);
      emit_op(c, GSI1_F3_OR, 0, d, cov0, GSI1_KILLED);
      return;
   }
   case nir_intrinsic_elect: {
      /* lowest active lane: ((EXEC & -EXEC) & (1 << LANE)) != 0 */
      uint32_t neg_ex = new_value(c);
      uint32_t lsb = new_value(c);
      uint32_t bit = new_value(c);
      uint32_t hit = new_value(c);
      uint32_t d = def_value(c, &intr->def, 0);
      emit_op(c, GSI1_F3_ADD, GSI1_F7_ALT, neg_ex, GSI1_ZERO, GSI1_EXEC);
      emit_op(c, GSI1_F3_AND, 0, lsb, GSI1_EXEC, neg_ex);
      emit_op(c, GSI1_F3_SLL, 0, bit, GSI1_ONEI, GSI1_LANE);
      emit_op(c, GSI1_F3_AND, 0, hit, lsb, bit);
      emit_op(c, GSI1_F3_SLTU, 0, d, GSI1_ZERO, hit);
      return;
   }
   case nir_intrinsic_quad_swap_horizontal:
   case nir_intrinsic_quad_swap_vertical:
   case nir_intrinsic_quad_swap_diagonal: {
      unsigned qsub =
         (intr->intrinsic == nir_intrinsic_quad_swap_horizontal)
            ? GSI1_QD_SWAP1
            : ((intr->intrinsic == nir_intrinsic_quad_swap_vertical)
                  ? GSI1_QD_SWAP2
                  : GSI1_QD_SWAP3);
      for (unsigned i = 0; i < intr->def.num_components; i++) {
         uint32_t d = def_value(c, &intr->def, i);
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, d,
                src_ref(c, intr->src[0], i), GSI1_NONE, SUB(qsub));
      }
      return;
   }
   case nir_intrinsic_quad_broadcast: {
      if (!nir_src_is_const(intr->src[1])) {
         fail(c, "gsi1: non-constant quad_broadcast index");
         return;
      }
      uint32_t qidx = nir_src_as_uint(intr->src[1]) & 3u;
      if (qidx == 0u) {
         for (unsigned i = 0; i < intr->def.num_components; i++) {
            uint32_t s = src_ref(c, intr->src[0], i);
            uint32_t d = def_value(c, &intr->def, i);
            emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, d, s, GSI1_NONE,
                   SUB(GSI1_QD_BCAST));
         }
         return;
      }
      /* C-11 / N-3 (§12.2 l.2822, §12.5 l.2927): Never modify EXEC (avoids
       * reading stale inactive registers or enabling non-existent lanes).
       * qswap1..3 read partner lane (lane ^ N) regardless of EXEC; select
       * according to k = (lane & 3) ^ qidx so every active lane receives
       * s[(lane & ~3) | qidx]. */
      uint32_t k = new_value(c);
      uint32_t sh0 = new_value(c);
      uint32_t m0 = new_value(c);
      uint32_t sh1 = new_value(c);
      uint32_t m1 = new_value(c);
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_XOR, k, GSI1_LANE, (int32_t)qidx, 0);
      emit_shift_imm(c, GSI1_F3_SLL, 0, sh0, k, 31u);
      emit_shift_imm(c, GSI1_F3_SRL, GSI1_F7_ALT, m0, sh0, 31u);
      emit_shift_imm(c, GSI1_F3_SLL, 0, sh1, k, 30u);
      emit_shift_imm(c, GSI1_F3_SRL, GSI1_F7_ALT, m1, sh1, 31u);
      for (unsigned i = 0; i < intr->def.num_components; i++) {
         uint32_t s = src_ref(c, intr->src[0], i);
         uint32_t t1 = new_value(c);
         uint32_t t2 = new_value(c);
         uint32_t t3 = new_value(c);
         uint32_t lo = new_value(c);
         uint32_t hi = new_value(c);
         uint32_t d = def_value(c, &intr->def, i);
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, t1, s, GSI1_NONE,
                SUB(GSI1_QD_SWAP1));
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, t2, s, GSI1_NONE,
                SUB(GSI1_QD_SWAP2));
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, t3, s, GSI1_NONE,
                SUB(GSI1_QD_SWAP3));
         emit_r4(c, GSI1_OP_CUSTOM3, 0, lo, m0, t1, s, 0);
         emit_r4(c, GSI1_OP_CUSTOM3, 0, hi, m0, t3, t2, 0);
         emit_r4(c, GSI1_OP_CUSTOM3, 0, d, m1, hi, lo, 0);
      }
      return;
   }
   case nir_intrinsic_load_workgroup_id: {
      if (!c->o->is_v11 && c->o->dispatch_base_const_bytes != 0u) {
         /* M-14: GHCI 1.0 vkCmdDispatchBase adds base {bx,by,bz} loaded into
          * constant bank words [dispatch_base_const_bytes/4 .. +2]. */
         uint32_t base_w = c->o->dispatch_base_const_bytes / 4u;
         uint32_t hw_wg[3] = { GSI1_WGX, GSI1_WGY, GSI1_WGZ };
         for (unsigned i = 0; i < intr->def.num_components && i < 3u; i++) {
            uint32_t bw = new_value(c);
            uint32_t d = def_value(c, &intr->def, i);
            emit_i(c, GSI1_OP_LOAD, GSI1_F3_LWC, bw, GSI1_ZERO,
                   (int32_t)(base_w + i), 0);
            emit_op(c, GSI1_F3_ADD, 0, d, hw_wg[i], bw);
         }
         return;
      }
      uint32_t ops[3] = { GSI1_WGX, GSI1_WGY, GSI1_WGZ };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_local_invocation_id: {
      const uint16_t *sz = c->nir->info.workgroup_size;
      uint32_t sx = sz[0] ? sz[0] : 1u;
      uint32_t sy = sz[1] ? sz[1] : 1u;
      uint32_t szz = sz[2] ? sz[2] : 1u;
      uint32_t ops[3] = { GSI1_ZERO, GSI1_ZERO, GSI1_ZERO };
      bool padded = (c->padded_active != GSI1_NONE);

      if (sx > 1u) {
         if (sy <= 1u && szz <= 1u && !padded) {
            ops[0] = GSI1_LIDN;
         } else {
            ops[0] = new_value(c);
            if ((sx & (sx - 1u)) == 0u)
               emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, ops[0], GSI1_LIDN,
                      (int32_t)(sx - 1u), 0);
            else
               emit_op(c, GSI1_F3_REMU, GSI1_F7_MULDIV, ops[0], GSI1_LIDN,
                       imm32(c, sx));
         }
      }
      if (sy > 1u) {
         if (sx <= 1u && szz <= 1u && !padded) {
            ops[1] = GSI1_LIDN;
         } else {
            uint32_t q = GSI1_LIDN;
            if (sx > 1u) {
               q = new_value(c);
               if ((sx & (sx - 1u)) == 0u) {
                  unsigned shift = 0;
                  while ((1u << shift) != sx)
                     shift++;
                  emit(c, (struct gsi1_instr) {
                     .form = GSI1_FORM_SHIFT, .opcode = GSI1_OP_OPIMM,
                     .funct3 = GSI1_F3_SRL, .dst = q,
                     .srcs = { GSI1_LIDN, GSI1_NONE, GSI1_NONE },
                     .imm = (int32_t)shift,
                  });
               } else {
                  emit_op(c, GSI1_F3_DIVU, GSI1_F7_MULDIV, q, GSI1_LIDN,
                          imm32(c, sx));
               }
            }
            if (szz > 1u || padded) {
               ops[1] = new_value(c);
               if ((sy & (sy - 1u)) == 0u)
                  emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, ops[1], q,
                         (int32_t)(sy - 1u), 0);
               else
                  emit_op(c, GSI1_F3_REMU, GSI1_F7_MULDIV, ops[1], q,
                          imm32(c, sy));
            } else {
               ops[1] = q;
            }
         }
      }
      if (szz > 1u) {
         uint32_t q;
         if (sx <= 1u && sy <= 1u) {
            q = GSI1_LIDN;
         } else {
            uint32_t xy = sx * sy;
            q = new_value(c);
            if ((xy & (xy - 1u)) == 0u) {
               unsigned shift = 0;
               while ((1u << shift) != xy)
                  shift++;
               emit(c, (struct gsi1_instr) {
                  .form = GSI1_FORM_SHIFT, .opcode = GSI1_OP_OPIMM,
                  .funct3 = GSI1_F3_SRL, .dst = q,
                  .srcs = { GSI1_LIDN, GSI1_NONE, GSI1_NONE },
                  .imm = (int32_t)shift,
               });
            } else {
               emit_op(c, GSI1_F3_DIVU, GSI1_F7_MULDIV, q, GSI1_LIDN,
                       imm32(c, xy));
            }
         }
         if (padded) {
            ops[2] = new_value(c);
            if ((szz & (szz - 1u)) == 0u)
               emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, ops[2], q,
                      (int32_t)(szz - 1u), 0);
            else
               emit_op(c, GSI1_F3_REMU, GSI1_F7_MULDIV, ops[2], q,
                       imm32(c, szz));
         } else {
            ops[2] = q;
         }
      }
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_local_invocation_index: {
      uint32_t ops[1] = { GSI1_LIDN };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_load_num_workgroups: {
      uint32_t ops[3] = { GSI1_NWGX, GSI1_NWGY, GSI1_NWGZ };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_ddx:
   case nir_intrinsic_ddx_fine:
   case nir_intrinsic_ddx_coarse:
      for (unsigned i = 0; i < intr->def.num_components; i++) {
         uint32_t d = def_value(c, &intr->def, i);
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, d,
                src_ref(c, intr->src[0], i), GSI1_NONE, SUB(GSI1_QD_DX));
      }
      return;
   case nir_intrinsic_ddy:
   case nir_intrinsic_ddy_fine:
   case nir_intrinsic_ddy_coarse:
      for (unsigned i = 0; i < intr->def.num_components; i++) {
         uint32_t d = def_value(c, &intr->def, i);
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_QD, 0, d,
                src_ref(c, intr->src[0], i), GSI1_NONE, SUB(GSI1_QD_DY));
      }
      return;
   case nir_intrinsic_load_subgroup_invocation: {
      uint32_t ops[1] = { GSI1_LANE };
      set_operand(c, intr, ops);
      return;
   }
   case nir_intrinsic_vote_any: {
      if (!c->o->has_subgroup) {
         fail(c, "gsi1: subgroup vote without CAP_SUBGROUP");
         return;
      }
      uint32_t d = def_value(c, &intr->def, 0);
      emit_c3(c, GSI1_F3_VOTE, 0, d, src_ref(c, intr->src[0], 0));
      return;
   }
   case nir_intrinsic_vote_all: {
      if (!c->o->has_subgroup) {
         fail(c, "gsi1: subgroup vote without CAP_SUBGROUP");
         return;
      }
      uint32_t d = def_value(c, &intr->def, 0);
      emit_c3(c, GSI1_F3_VOTE, 1, d, src_ref(c, intr->src[0], 0));
      return;
   }
   case nir_intrinsic_ballot: {
      if (!c->o->has_subgroup || intr->def.num_components != 1) {
         fail(c, "gsi1: ballot requires CAP_SUBGROUP and 1 component");
         return;
      }
      uint32_t d = def_value(c, &intr->def, 0);
      emit_c3(c, GSI1_F3_BALLOT, 0, d, src_ref(c, intr->src[0], 0));
      return;
   }
   case nir_intrinsic_shuffle:
   case nir_intrinsic_read_invocation:
   case nir_intrinsic_shuffle_xor:
   case nir_intrinsic_shuffle_up:
   case nir_intrinsic_shuffle_down: {
      if (!c->o->has_subgroup) {
         fail(c, "gsi1: subgroup shuffle without CAP_SUBGROUP");
         return;
      }
      unsigned sub = 0;
      if (intr->intrinsic == nir_intrinsic_shuffle_xor)
         sub = 1;
      else if (intr->intrinsic == nir_intrinsic_shuffle_up)
         sub = 2;
      else if (intr->intrinsic == nir_intrinsic_shuffle_down)
         sub = 3;
      for (unsigned i = 0; i < intr->def.num_components; i++) {
         uint32_t d = def_value(c, &intr->def, i);
         emit_r(c, GSI1_OP_CUSTOM1, GSI1_F3_SHFL, 0, d,
                src_ref(c, intr->src[0], i), src_ref(c, intr->src[1], 0),
                SUB(sub));
      }
      return;
   }

   case nir_intrinsic_load_global:
   case nir_intrinsic_load_global_constant:
      emit_load_global(c, intr);
      return;
   case nir_intrinsic_store_global:
      emit_store_global(c, intr);
      return;
   case nir_intrinsic_load_push_constant:
      emit_load_push_constant(c, intr);
      return;
   case nir_intrinsic_load_shared:
      emit_load_shared(c, intr);
      return;
   case nir_intrinsic_store_shared:
      emit_store_shared(c, intr);
      return;
   case nir_intrinsic_global_atomic:
      emit_atomic(c, intr, false, false);
      return;
   case nir_intrinsic_global_atomic_swap:
      emit_atomic(c, intr, false, true);
      return;
   case nir_intrinsic_shared_atomic:
      emit_atomic(c, intr, true, false);
      return;
   case nir_intrinsic_shared_atomic_swap:
      emit_atomic(c, intr, true, true);
      return;

   case nir_intrinsic_barrier: {
      unsigned modes = nir_intrinsic_memory_modes(intr);
      unsigned sem = nir_intrinsic_memory_semantics(intr);
      mesa_scope mscope = nir_intrinsic_memory_scope(intr);
      bool has_global =
         (modes & (nir_var_mem_ssbo | nir_var_mem_global | nir_var_image)) != 0;
      bool has_shared = (modes & nir_var_mem_shared) != 0;
      bool has_acq = (sem & NIR_MEMORY_ACQUIRE) != 0;
      bool has_rel = (sem & NIR_MEMORY_RELEASE) != 0;
      bool has_bar = nir_intrinsic_execution_scope(intr) >= SCOPE_WORKGROUP &&
                     stage == MESA_SHADER_COMPUTE;
      unsigned fence = (has_global ? GSI1_FENCE_GLOBAL : 0u) |
                       (has_shared ? GSI1_FENCE_SHARED : 0u);
      unsigned vmm_bits = 0u;
      if (c->o->has_vmm && fence) {
         unsigned sc = 1u; /* workgroup */
         if (mscope <= SCOPE_SUBGROUP)
            sc = 0u;
         else if (mscope >= SCOPE_QUEUE_FAMILY)
            sc = 3u;
         else if (mscope >= SCOPE_DEVICE)
            sc = 2u;
         vmm_bits = (sc << 3) |
                    (has_rel ? (1u << 5) : 0u) |
                    (has_acq ? (1u << 6) : 0u) |
                    (has_global ? (1u << 7) : 0u);
      }
      if (has_bar) {
         if (fence)
            emit_i(c, GSI1_OP_CUSTOM0, 4, GSI1_NONE, GSI1_NONE,
                   fence | vmm_bits, 0);
         emit_r(c, GSI1_OP_CUSTOM0, 5, 0, GSI1_NONE, GSI1_NONE, GSI1_NONE, 0);
         if (has_global && has_acq)
            emit_i(c, GSI1_OP_CUSTOM0, 4, GSI1_NONE, GSI1_NONE,
                   GSI1_FENCE_ACQUIRE | (c->o->has_vmm ? vmm_bits : 0u), 0);
      } else if (fence) {
         if (has_acq)
            fence |= GSI1_FENCE_ACQUIRE;
         emit_i(c, GSI1_OP_CUSTOM0, 4, GSI1_NONE, GSI1_NONE,
                fence | vmm_bits, 0);
      }
      return;
   }

   case nir_intrinsic_terminate:
   case nir_intrinsic_demote:
      c->info->fs_discard = true;
      emit_c3(c, 2, 0, GSI1_NONE, GSI1_ONEI);
      if (c->fs_alive != GSI1_NONE)
         emit_mov(c, c->fs_alive, GSI1_ZERO);
      return;
   case nir_intrinsic_terminate_if:
   case nir_intrinsic_demote_if: {
      uint32_t cond = src_ref(c, intr->src[0], 0);
      c->info->fs_discard = true;
      emit_c3(c, 2, 0, GSI1_NONE, cond);
      if (c->fs_alive != GSI1_NONE) {
         uint32_t killed_nz = new_value(c);
         emit_op(c, GSI1_F3_SLTU, 0, killed_nz, GSI1_ZERO, cond);
         emit_op(c, GSI1_F3_AND, GSI1_F7_ALT, c->fs_alive, c->fs_alive,
                 killed_nz);
      }
      return;
   }

   default:
      fail(c, "gsi1: intrinsic %s", nir_intrinsic_infos[intr->intrinsic].name);
      return;
   }
}

/* Textures -------------------------------------------------------------- */

static void
emit_tex(struct ctx *c, nir_tex_instr *tex)
{
   if (tex->texture_index >= 16 || tex->sampler_index >= 16) {
      fail(c, "gsi1: texture/sampler slot %u/%u >= 16",
           tex->texture_index, tex->sampler_index);
      return;
   }

   bool no_sampler = (tex->op == nir_texop_txf || tex->op == nir_texop_txf_ms);
   uint32_t samp_slot = no_sampler ? 0u : (tex->sampler_index & 0xfu);
   c->info->tex_slots_used |= 1u << tex->texture_index;
   uint32_t base_w1 = ((tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT) |
                      (samp_slot << GSI1_W1_SAMP_SLOT_SHIFT);

   nir_src *coord_src = NULL;
   uint32_t lod_ref = GSI1_ZERO;
   uint32_t bias_ref = GSI1_ZERO;
   uint32_t dref_ref = GSI1_NONE;
   uint32_t ms_ref = GSI1_ZERO;
   int8_t du = 0, dv = 0, dw = 0;

   for (unsigned i = 0; i < tex->num_srcs; i++) {
      switch (tex->src[i].src_type) {
      case nir_tex_src_coord:
         coord_src = &tex->src[i].src;
         break;
      case nir_tex_src_lod:
         lod_ref = src_ref(c, tex->src[i].src, 0);
         break;
      case nir_tex_src_bias:
         bias_ref = src_ref(c, tex->src[i].src, 0);
         break;
      case nir_tex_src_comparator:
         dref_ref = src_ref(c, tex->src[i].src, 0);
         break;
      case nir_tex_src_ms_index:
         ms_ref = src_ref(c, tex->src[i].src, 0);
         break;
      case nir_tex_src_offset: {
         if (!nir_src_is_const(tex->src[i].src)) {
            fail(c, "gsi1: non-constant texel offset");
            return;
         }
         unsigned nc = tex->src[i].src.ssa->num_components;
         int64_t u = nir_src_comp_as_int(tex->src[i].src, 0);
         int64_t v = nc >= 2 ? nir_src_comp_as_int(tex->src[i].src, 1) : 0;
         int64_t w = nc >= 3 ? nir_src_comp_as_int(tex->src[i].src, 2) : 0;
         if (u < -8 || u > 7 || v < -8 || v > 7 || w < -8 || w > 7) {
            fail(c, "gsi1: texel offset out of range [-8, 7]");
            return;
         }
         du = (int8_t)u;
         dv = (int8_t)v;
         dw = (int8_t)w;
         break;
      }
      case nir_tex_src_min_lod:
         /* C-17: Do not silently drop min_lod. */
         fail(c, "gsi1: tex min_lod is not supported");
         return;
      default:
         fail(c, "gsi1: unsupported tex src type %d", tex->src[i].src_type);
         return;
      }
   }

   /* C-17 (§8.3 l.1890): Cube arrays are not supported; refuse cleanly rather
    * than silently dropping the layer coordinate. */
   if (tex->sampler_dim == GLSL_SAMPLER_DIM_CUBE && tex->is_array) {
      fail(c, "gsi1: cube array textures are not supported");
      return;
   }

   if (tex->sampler_dim == GLSL_SAMPLER_DIM_BUF && !c->o->is_v11) {
      fail(c, "gsi1: texel buffers require GHCI 1.1");
      return;
   }

   switch (tex->op) {
   case nir_texop_txs: {
      if (tex->sampler_dim == GLSL_SAMPLER_DIM_BUF) {
         /* GHCI 1.1 TEXEL_BUFFER: texsz returns 32-bit element count directly. */
         uint32_t d = def_value(c, &tex->def, 0);
         emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, d, GSI1_ZERO,
                GSI1_TEXSZ_SIZE,
                (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT);
         return;
      }
      uint32_t wh = new_value(c);
      emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, wh, lod_ref,
             GSI1_TEXSZ_SIZE,
             (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT);
      uint32_t w = def_value(c, &tex->def, 0);
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, w, wh, 0xffff, 0);
      if (tex->def.num_components >= 2) {
         if (tex->sampler_dim == GLSL_SAMPLER_DIM_1D && tex->is_array) {
            uint32_t d = def_value(c, &tex->def, 1);
            emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, d, lod_ref,
                   GSI1_TEXSZ_DEPTH,
                   (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT);
         } else {
            uint32_t h = def_value(c, &tex->def, 1);
            emit(c, (struct gsi1_instr) {
               .form = GSI1_FORM_SHIFT, .opcode = GSI1_OP_OPIMM,
               .funct3 = GSI1_F3_SRL, .dst = h,
               .srcs = { wh, GSI1_NONE, GSI1_NONE }, .imm = 16,
            });
         }
      }
      if (tex->def.num_components >= 3) {
         uint32_t d = def_value(c, &tex->def, 2);
         emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, d, lod_ref,
                GSI1_TEXSZ_DEPTH,
                (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT);
      }
      return;
   }
   case nir_texop_query_levels: {
      uint32_t d = def_value(c, &tex->def, 0);
      emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, d, GSI1_ZERO,
             GSI1_TEXSZ_LEVELS,
             (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT);
      return;
   }
   case nir_texop_texture_samples: {
      if (!c->o->has_msaa) {
         fail(c, "gsi1: textureSamples without CAP_MSAA");
         return;
      }
      uint32_t d = def_value(c, &tex->def, 0);
      emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, d, GSI1_ZERO,
             GSI1_TEXSZ_SAMPLES,
             (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT);
      return;
   }
   default:
      break;
   }

   if (!coord_src) {
      fail(c, "gsi1: tex op %d without coordinates", tex->op);
      return;
   }

   if (!no_sampler)
      c->info->sampler_slots_used |= 1u << tex->sampler_index;

   unsigned f3 = GSI1_F3_TEXB;
   unsigned f7 = 0;
   uint32_t rs2 = GSI1_ZERO;

   switch (tex->op) {
   case nir_texop_tex:
      f3 = GSI1_F3_TEXB;
      rs2 = GSI1_ZERO;
      break;
   case nir_texop_txb:
      f3 = GSI1_F3_TEXB;
      rs2 = bias_ref;
      break;
   case nir_texop_txl:
      f3 = GSI1_F3_TEXL;
      rs2 = lod_ref;
      break;
   case nir_texop_txf:
   case nir_texop_txf_ms:
      f3 = GSI1_F3_TEXF;
      rs2 = (tex->op == nir_texop_txf_ms)
               ? ms_ref
               : ((tex->sampler_dim == GLSL_SAMPLER_DIM_BUF) ? GSI1_ZERO
                                                             : lod_ref);
      break;
   case nir_texop_tg4:
      /* C-17(b): textureGatherOffsets (4 explicit per-channel offsets) is not
       * supported by single-offset GSI1 texg; refuse cleanly instead of
       * silently dropping the offsets. */
      if (nir_tex_instr_has_explicit_tg4_offsets(tex)) {
         fail(c, "gsi1: textureGatherOffsets is not supported");
         return;
      }
      f3 = GSI1_F3_TEXL;
      f7 |= GSI1_TEX_F7_GATHER |
            ((tex->component & 3u) << GSI1_TEX_F7_COMPONENT_SHIFT);
      rs2 = GSI1_ZERO;
      break;
   case nir_texop_lod:
      f3 = GSI1_F3_TEXB;
      f7 |= GSI1_TEX_F7_QUERY_LOD;
      rs2 = GSI1_ZERO;
      break;
   default:
      fail(c, "gsi1: unsupported tex op %d", tex->op);
      return;
   }

   /* A fetch of a fragment program is texf.x on a GPU with CAP_LOAD_EXEC, so
    * that the helper and killed lanes get the texel too; a coordinate outside
    * the texture does not fault. */
   if (f3 == GSI1_F3_TEXF && c->o->has_load_exec &&
       c->nir->info.stage == MESA_SHADER_FRAGMENT)
      f7 |= GSI1_TEX_F7_FETCH_X;

   uint32_t coord_vals[4] = { GSI1_ZERO, GSI1_ZERO, GSI1_ZERO, GSI1_ZERO };
   unsigned n_coords = 2;

   if (tex->sampler_dim == GLSL_SAMPLER_DIM_BUF) {
      coord_vals[0] = src_ref(c, *coord_src, 0);
      coord_vals[1] = GSI1_ZERO;
      du = dv = dw = 0;
   } else if (tex->sampler_dim == GLSL_SAMPLER_DIM_1D) {
      coord_vals[0] = src_ref(c, *coord_src, 0);
      coord_vals[1] = (tex->op == nir_texop_txf) ? GSI1_ZERO : GSI1_HALF;
      if (tex->is_array) {
         coord_vals[2] = src_ref(c, *coord_src, 1);
         n_coords = 3;
         f7 |= GSI1_TEX_F7_THREE;
      }
   } else {
      coord_vals[0] = src_ref(c, *coord_src, 0);
      coord_vals[1] = src_ref(c, *coord_src, 1);
      if (tex->is_array || tex->sampler_dim == GLSL_SAMPLER_DIM_3D ||
          tex->sampler_dim == GLSL_SAMPLER_DIM_CUBE) {
         coord_vals[2] = src_ref(c, *coord_src, 2);
         n_coords = 3;
         f7 |= GSI1_TEX_F7_THREE;
      }
   }

   if (dref_ref != GSI1_NONE) {
      coord_vals[n_coords++] = dref_ref;
      f7 |= GSI1_TEX_F7_COMPARE;
   }

   uint32_t rs1_head = new_tuple(c, n_coords);
   for (unsigned k = 0; k < n_coords; k++)
      emit_mov(c, rs1_head + k, coord_vals[k]);

   uint32_t rd_head = new_tuple(c, 4);
   uint32_t w1 = base_w1 |
                 (((uint32_t)du & 0xfu) << GSI1_W1_TEX_DU_SHIFT) |
                 (((uint32_t)dv & 0xfu) << GSI1_W1_TEX_DV_SHIFT) |
                 (((uint32_t)dw & 0xfu) << GSI1_W1_TEX_DW_SHIFT);

   /* C-07 (§16.1 rule 3, §12.9 l.3091): On GHCI 1.0, bound-check texf
    * coordinates and level/sample, narrow EXEC around texf, and zero
    * out-of-bounds lanes so robust texelFetch returns 0 instead of clamped
    * texels and helper/killed lanes cannot fault. */
   if (!c->o->is_v11 &&
       (tex->op == nir_texop_txf || tex->op == nir_texop_txf_ms)) {
      bool is_ms = (tex->op == nir_texop_txf_ms);
      uint32_t slot_w1 = (tex->texture_index & 0xfu) << GSI1_W1_TEX_SLOT_SHIFT;
      uint32_t lim = new_value(c);
      uint32_t ok = new_value(c);
      uint32_t wh = new_value(c);
      uint32_t w_dim = new_value(c);
      uint32_t cmp = new_value(c);
      uint32_t ok2 = new_value(c);
      uint32_t level_q = is_ms ? GSI1_ZERO : rs2;

      emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, lim, GSI1_ZERO,
             is_ms ? GSI1_TEXSZ_SAMPLES : GSI1_TEXSZ_LEVELS, slot_w1);
      emit_op(c, GSI1_F3_SLTU, 0, ok, rs2, lim);

      /* N-2 (§12.9 l.3109): Bounds apply AFTER adding constant texel offsets
       * (for non-cube spatial axes x, y, and 3D z — never array layer). */
      bool apply_off = (tex->sampler_dim != GLSL_SAMPLER_DIM_CUBE &&
                        tex->sampler_dim != GLSL_SAMPLER_DIM_BUF);
      uint32_t cx = coord_vals[0];
      if (apply_off && du != 0) {
         cx = new_value(c);
         emit_i(c, GSI1_OP_OPIMM, GSI1_F3_ADD, cx, coord_vals[0], du, 0);
      }
      emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, wh, level_q,
             GSI1_TEXSZ_SIZE, slot_w1);
      emit_i(c, GSI1_OP_OPIMM, GSI1_F3_AND, w_dim, wh, 0xffff, 0);
      emit_op(c, GSI1_F3_SLTU, 0, cmp, cx, w_dim);
      emit_op(c, GSI1_F3_AND, 0, ok2, ok, cmp);
      ok = ok2;

      if (tex->sampler_dim != GLSL_SAMPLER_DIM_1D) {
         uint32_t h_dim = new_value(c);
         uint32_t hcmp = new_value(c);
         uint32_t ok3 = new_value(c);
         uint32_t cy = coord_vals[1];
         if (apply_off && dv != 0) {
            cy = new_value(c);
            emit_i(c, GSI1_OP_OPIMM, GSI1_F3_ADD, cy, coord_vals[1], dv, 0);
         }
         emit_shift_imm(c, GSI1_F3_SRL, 0, h_dim, wh, 16u);
         emit_op(c, GSI1_F3_SLTU, 0, hcmp, cy, h_dim);
         emit_op(c, GSI1_F3_AND, 0, ok3, ok, hcmp);
         ok = ok3;
      }
      if (f7 & GSI1_TEX_F7_THREE) {
         uint32_t d_dim = new_value(c);
         uint32_t dcmp = new_value(c);
         uint32_t ok4 = new_value(c);
         uint32_t cz = coord_vals[2];
         if (tex->sampler_dim == GLSL_SAMPLER_DIM_3D && dw != 0) {
            cz = new_value(c);
            emit_i(c, GSI1_OP_OPIMM, GSI1_F3_ADD, cz, coord_vals[2], dw, 0);
         }
         emit_i(c, GSI1_OP_CUSTOM1, GSI1_F3_TEXSZ, d_dim, level_q,
                GSI1_TEXSZ_DEPTH, slot_w1);
         emit_op(c, GSI1_F3_SLTU, 0, dcmp, cz, d_dim);
         emit_op(c, GSI1_F3_AND, 0, ok4, ok, dcmp);
         ok = ok4;
      }

      uint32_t saved_ex = new_value(c);
      emit_c3(c, 1, EXEC_SAVE, saved_ex, GSI1_NONE);
      emit_exec(c, EXEC_AND, ok);
      emit(c, (struct gsi1_instr) {
         .form = GSI1_FORM_R,
         .opcode = GSI1_OP_CUSTOM1,
         .funct3 = f3,
         .funct7 = f7,
         .dst = rd_head,
         .srcs = { rs1_head, rs2, GSI1_NONE },
         .w1 = w1,
         .dst_regs = 4,
         .src0_regs = (uint8_t)n_coords,
      });
      emit_exec(c, EXEC_SET, saved_ex);

      for (unsigned i = 0; i < tex->def.num_components; i++) {
         uint32_t masked = new_value(c);
         emit_op(c, GSI1_F3_AND, 0, masked, rd_head + i, ok);
         def_refs(c, &tex->def)[i] = masked;
      }
      return;
   }

   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_R,
      .opcode = GSI1_OP_CUSTOM1,
      .funct3 = f3,
      .funct7 = f7,
      .dst = rd_head,
      .srcs = { rs1_head, rs2, GSI1_NONE },
      .w1 = w1,
      .dst_regs = 4,
      .src0_regs = (uint8_t)n_coords,
   });

   for (unsigned i = 0; i < tex->def.num_components; i++)
      def_refs(c, &tex->def)[i] = rd_head + i;
}

/* Control flow ---------------------------------------------------------- */

static void emit_cf_list(struct ctx *c, struct exec_list *list);

/* Clears a lane flag (live or cont) for the lanes in EXEC and takes them
 * out of EXEC. */
static void
emit_jump_flags(struct ctx *c, uint32_t flag)
{
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_U, .opcode = GSI1_OP_LUI, .dst = flag,
      .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE }, .imm = 0,
   });
   emit_exec(c, EXEC_AND, flag);
}

static void
emit_jump(struct ctx *c, nir_jump_instr *jump)
{
   if (!c->loop) {
      fail(c, "gsi1: a jump outside a loop");
      return;
   }
   switch (jump->type) {
   case nir_jump_break:
      emit_jump_flags(c, c->loop->live);
      break;
   case nir_jump_continue:
      emit_jump_flags(c, c->loop->cont);
      break;
   default:
      fail(c, "gsi1: jump type %d", jump->type);
      break;
   }
}

static void
emit_block(struct ctx *c, nir_block *block)
{
   nir_foreach_instr(instr, block) {
      if (c->error)
         return;
      switch (instr->type) {
      case nir_instr_type_alu:
         emit_alu(c, nir_instr_as_alu(instr));
         break;
      case nir_instr_type_load_const:
         emit_load_const(c, nir_instr_as_load_const(instr));
         break;
      case nir_instr_type_undef:
         emit_undef(c, nir_instr_as_undef(instr));
         break;
      case nir_instr_type_intrinsic:
         emit_intrinsic(c, nir_instr_as_intrinsic(instr));
         break;
      case nir_instr_type_tex:
         emit_tex(c, nir_instr_as_tex(instr));
         break;
      case nir_instr_type_jump:
         emit_jump(c, nir_instr_as_jump(instr));
         break;
      default:
         fail(c, "gsi1: NIR instruction type %d", instr->type);
         break;
      }
   }
}

/* EXEC = s, then without the lanes that left the enclosing loop. */
static void
restore_exec(struct ctx *c, uint32_t saved)
{
   emit_exec(c, EXEC_SET, saved);
   if (c->loop) {
      emit_exec(c, EXEC_AND, c->loop->live);
      if (c->loop->has_continue)
         emit_exec(c, EXEC_AND, c->loop->cont);
   }
}

static void
emit_if(struct ctx *c, nir_if *nif)
{
   uint32_t cond = src_ref(c, nif->condition, 0);
   bool has_else = !nir_cf_list_is_empty_block(&nif->else_list);
   uint32_t saved = new_value(c);
   uint32_t not_cond = GSI1_NONE;
   unsigned l_else = new_label(c);

   if (has_else) {
      not_cond = new_value(c);
      emit_not(c, not_cond, cond);
   }
   emit_c3(c, 1, EXEC_SAVE, saved, GSI1_NONE);
   emit_exec(c, EXEC_AND, cond);
   emit_branch(c, GSI1_F3_BEXZ, GSI1_NONE, l_else);
   emit_cf_list(c, &nif->then_list);
   emit_label(c, l_else);
   restore_exec(c, saved);

   if (has_else) {
      unsigned l_end = new_label(c);
      emit_exec(c, EXEC_AND, not_cond);
      emit_branch(c, GSI1_F3_BEXZ, GSI1_NONE, l_end);
      emit_cf_list(c, &nif->else_list);
      emit_label(c, l_end);
      restore_exec(c, saved);
   }
}

static bool
list_has_continue(struct exec_list *list)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      switch (node->type) {
      case nir_cf_node_block:
         nir_foreach_instr(instr, nir_cf_node_as_block(node)) {
            if (instr->type == nir_instr_type_jump &&
                nir_instr_as_jump(instr)->type == nir_jump_continue)
               return true;
         }
         break;
      case nir_cf_node_if: {
         nir_if *nif = nir_cf_node_as_if(node);
         if (list_has_continue(&nif->then_list) ||
             list_has_continue(&nif->else_list))
            return true;
         break;
      }
      default:
         /* A nested loop's continues are its own. */
         break;
      }
   }
   return false;
}

static void
emit_loop(struct ctx *c, nir_loop *nloop)
{
   struct gsi1_loop loop = {
      .outer = c->loop,
      .live = new_value(c),
      .cont = new_value(c),
      .has_continue = list_has_continue(&nloop->body),
   };
   uint32_t saved = new_value(c);
   unsigned l_top = new_label(c);
   unsigned first = gsi1_instr_count(&c->p);

   if (nir_loop_has_continue_construct(nloop)) {
      fail(c, "gsi1: a loop continue construct");
      return;
   }

   emit_c3(c, 1, EXEC_SAVE, saved, GSI1_NONE);
   emit(c, (struct gsi1_instr) {
      .form = GSI1_FORM_U, .opcode = GSI1_OP_LUI, .dst = loop.live,
      .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE }, .imm = -1,
   });
   emit_label(c, l_top);
   if (loop.has_continue)
      emit(c, (struct gsi1_instr) {
         .form = GSI1_FORM_U, .opcode = GSI1_OP_LUI, .dst = loop.cont,
         .srcs = { GSI1_NONE, GSI1_NONE, GSI1_NONE }, .imm = -1,
      });

   c->loop = &loop;
   emit_cf_list(c, &nloop->body);
   c->loop = loop.outer;

   /* The lanes still in the loop go round again. */
   emit_exec(c, EXEC_SET, saved);
   emit_exec(c, EXEC_AND, loop.live);
   emit_branch(c, GSI1_F3_BEXNZ, GSI1_NONE, l_top);
   unsigned last = gsi1_instr_count(&c->p) - 1;
   emit_exec(c, EXEC_SET, saved);

   struct gsi1_loop_range range = { first, last };
   util_dynarray_append_typed(&c->p.loops, struct gsi1_loop_range, range);
}

static void
emit_cf_list(struct ctx *c, struct exec_list *list)
{
   foreach_list_typed(nir_cf_node, node, node, list) {
      if (c->error)
         return;
      switch (node->type) {
      case nir_cf_node_block:
         emit_block(c, nir_cf_node_as_block(node));
         break;
      case nir_cf_node_if:
         emit_if(c, nir_cf_node_as_if(node));
         break;
      case nir_cf_node_loop:
         emit_loop(c, nir_cf_node_as_loop(node));
         break;
      default:
         fail(c, "gsi1: control flow node %d", node->type);
         break;
      }
   }
}

static bool
compute_barrier_in_loop(const nir_shader *nir)
{
   nir_foreach_function_impl(impl, nir) {
      nir_foreach_block(block, impl) {
         bool in_loop = false;
         for (nir_cf_node *p = block->cf_node.parent; p; p = p->parent) {
            if (p->type == nir_cf_node_loop) {
               in_loop = true;
               break;
            }
         }
         if (!in_loop)
            continue;
         nir_foreach_instr(instr, block) {
            if (instr->type != nir_instr_type_intrinsic)
               continue;
            nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
            if (intr->intrinsic == nir_intrinsic_barrier &&
                nir_intrinsic_execution_scope(intr) >= SCOPE_WORKGROUP)
               return true;
         }
      }
   }
   return false;
}

static bool
factor_hardware_size(uint32_t need, uint32_t unit, uint32_t max_inv,
                     uint16_t hw[3])
{
   /* C-09 (§8.6 l.2305, ATG1 firmware): Hardware limit is
    * {256, 256, 64} AND product lx*ly*lz <= max_inv (256 on GHCI 1.0). */
   uint32_t lim = MIN2(unit, max_inv);
   if (need > lim)
      return false;
   if (need <= 256u) {
      hw[0] = (uint16_t)need;
      hw[1] = 1;
      hw[2] = 1;
      return true;
   }
   for (uint32_t lanes = need; lanes <= lim; lanes++) {
      uint32_t rem = lanes;
      uint32_t x = 1u, y = 1u;
      for (uint32_t f = (rem < 256u ? rem : 256u); f >= 1u; f--) {
         if (rem % f == 0u) {
            x = f;
            rem /= f;
            break;
         }
      }
      for (uint32_t f = (rem < 256u ? rem : 256u); f >= 1u; f--) {
         if (rem % f == 0u) {
            y = f;
            rem /= f;
            break;
         }
      }
      if (rem <= 64u) {
         hw[0] = (uint16_t)x;
         hw[1] = (uint16_t)y;
         hw[2] = (uint16_t)rem;
         return true;
      }
   }
   return false;
}

/* The program ----------------------------------------------------------- */

bool
gsi1_compile(nir_shader *nir, const struct gsi1_compile_options *options,
             struct gsi1_binary *binary, char **error)
{
   nir_function_impl *impl = nir_shader_get_entrypoint(nir);
   struct ctx c = {
      .nir = nir,
      .o = options,
      .info = &binary->info,
      .padded_active = GSI1_NONE,
      .fs_alive = GSI1_NONE,
      .sample_mask_ref = GSI1_NONE,
   };
   const unsigned max_regs =
      MIN2(options->max_regs ? options->max_regs : 32, GSI1_MAX_REGS);
   bool ok = false;

   memset(binary, 0, sizeof(*binary));
   binary->info.stage = nir->info.stage;
   for (unsigned i = 0; i < GSI1_MAX_REGS; i++)
      c.fixed_values[i] = GSI1_NONE;

   util_dynarray_init(&c.p.instrs, NULL);
   util_dynarray_init(&c.p.fixed, NULL);
   util_dynarray_init(&c.p.tuple_head, NULL);
   util_dynarray_init(&c.p.tuple_len, NULL);
   util_dynarray_init(&c.p.loops, NULL);

   nir_index_ssa_defs(impl);
   c.defs = malloc(sizeof(*c.defs) * NIR_MAX_VEC_COMPONENTS *
                   MAX2(impl->ssa_alloc, 1));
   c.bary = calloc(MAX2(impl->ssa_alloc, 1), 1);
   if (!c.defs || !c.bary) {
      fail(&c, "gsi1: out of memory");
      goto out;
   }
   for (unsigned i = 0; i < NIR_MAX_VEC_COMPONENTS * impl->ssa_alloc; i++)
      c.defs[i] = GSI1_NONE;

   if (nir->info.stage == MESA_SHADER_VERTEX)
      setup_attributes(&c);
   if (nir->info.stage == MESA_SHADER_FRAGMENT) {
      binary->info.fs_force_early_tests = nir->info.fs.early_fragment_tests;
      if (!options->is_v11) {
         bool has_unguarded_global_load = false;
         nir_foreach_block(block, impl) {
            nir_foreach_instr(instr, block) {
               if (instr->type == nir_instr_type_intrinsic) {
                  nir_intrinsic_instr *gi = nir_instr_as_intrinsic(instr);
                  if (gi->intrinsic == nir_intrinsic_load_global &&
                      !(nir_intrinsic_access(gi) & ACCESS_INCLUDE_HELPERS)) {
                     has_unguarded_global_load = true;
                     break;
                  }
               }
            }
            if (has_unguarded_global_load)
               break;
         }
         if (has_unguarded_global_load) {
            c.fs_alive = new_value(&c);
            emit_op(&c, GSI1_F3_SLTU, 0, c.fs_alive, GSI1_ZERO,
                    fixed_value(&c, GSI1_IN_SAMPLE_MASK));
         }
      }
   }
   if (nir->info.stage == MESA_SHADER_COMPUTE) {
      uint32_t lds = nir->info.shared_size;
      if (lds != 0u) {
         uint32_t p2 = 1u;
         while (p2 < lds && p2 < (1u << 31))
            p2 <<= 1;
         lds = p2;
      }
      binary->info.lds_bytes = lds;
      for (unsigned i = 0; i < 3; i++) {
         binary->info.local_size[i] = nir->info.workgroup_size[i];
         binary->info.hardware_size[i] = nir->info.workgroup_size[i];
      }
      uint64_t inv = (uint64_t)nir->info.workgroup_size[0] *
                     nir->info.workgroup_size[1] *
                     nir->info.workgroup_size[2];
      uint32_t max_inv =
         options->max_wg_invocations ? options->max_wg_invocations : 256u;
      if (nir->info.workgroup_size[0] > 256u ||
          nir->info.workgroup_size[1] > 256u ||
          nir->info.workgroup_size[2] > 64u ||
          inv > max_inv) {
         fail(&c, "gsi1: compute workgroup size exceeds {256, 256, 64} / %u invocations limit",
              max_inv);
         goto out;
      }
      /* C-09 (§12.2 l.2806, §12.8 l.3040): Workgroup padding is a GHCI 1.0
       * workaround only; GHCI 1.1+ never needs padding. */
      uint32_t unit = options->unit_lanes;
      bool need_pad = (!options->is_v11 && lds != 0u &&
                       unit > GSI1_UNIT_WARP_LANES && inv > 0u &&
                       inv <= (uint64_t)(unit - GSI1_UNIT_WARP_LANES));
      if (need_pad) {
         if (!factor_hardware_size(unit - GSI1_UNIT_WARP_LANES + 1u, unit,
                                   max_inv, binary->info.hardware_size)) {
            fail(&c, "gsi1: padded workgroup size does not fit hardware 256x256x64 / %u invocations limit",
                 max_inv);
            goto out;
         }
      }

      /* VK_KHR_zero_initialize_workgroup_memory software prologue when HW
       * CAP2_ZERO_INIT_WORKGROUP_MEM == 0 (§16.2).
       * Runs BEFORE padded-group lane masking so all wg_lanes hardware lanes
       * cooperatively zero every word [0, lds), and registers the loop in
       * c.p.loops so gsi1_ra keeps lds_lim/step/off live across the back edge
       * (C-01). */
      if (lds != 0u && nir->info.zero_initialize_shared_memory &&
          !options->has_zero_init_wg_mem) {
         uint32_t wg_lanes = (uint32_t)binary->info.hardware_size[0] *
                             (uint32_t)binary->info.hardware_size[1] *
                             (uint32_t)binary->info.hardware_size[2];
         uint32_t stride_bytes = MAX2(wg_lanes, 1u) * 4u;
         uint32_t saved_ex = new_value(&c);
         uint32_t off = new_value(&c);
         uint32_t cond = new_value(&c);
         uint32_t lds_lim = imm32(&c, lds);
         uint32_t step = imm32(&c, stride_bytes);
         unsigned l_zloop = new_label(&c);
         unsigned l_zdone = new_label(&c);
         int loop_first;
         int loop_last;

         emit_c3(&c, 1, EXEC_SAVE, saved_ex, GSI1_NONE);
         emit_shift_imm(&c, GSI1_F3_SLL, 0, off, GSI1_LIDN, 2u);
         loop_first = (int)gsi1_instr_count(&c.p);
         emit_label(&c, l_zloop);
         emit_op(&c, GSI1_F3_SLTU, 0, cond, off, lds_lim);
         emit_exec(&c, EXEC_AND, cond);
         emit_branch(&c, GSI1_F3_BEXZ, GSI1_NONE, l_zdone);
         emit_s(&c, GSI1_OP_CUSTOM0, 1, off, GSI1_ZERO, 0, 0);
         emit_op(&c, GSI1_F3_ADD, 0, off, off, step);
         emit_branch(&c, GSI1_F3_J, GSI1_NONE, l_zloop);
         loop_last = (int)gsi1_instr_count(&c.p) - 1;
         struct gsi1_loop_range zlr = { .first = loop_first, .last = loop_last };
         util_dynarray_append(&c.p.loops, zlr);
         emit_label(&c, l_zdone);
         emit_exec(&c, EXEC_SET, saved_ex);
         emit_i(&c, GSI1_OP_CUSTOM0, 4, GSI1_NONE, GSI1_NONE,
                GSI1_FENCE_SHARED, 0);
         emit_r(&c, GSI1_OP_CUSTOM0, 5, 0, GSI1_NONE, GSI1_NONE, GSI1_NONE, 0);
      }

      if (need_pad) {
         uint32_t keep = new_value(&c);
         if (inv <= (uint64_t)INT32_MAX && imm_fits((int64_t)inv))
            emit_i(&c, GSI1_OP_OPIMM, GSI1_F3_SLTU, keep, GSI1_LIDN,
                   (int32_t)inv, 0);
         else
            emit_op(&c, GSI1_F3_SLTU, 0, keep, GSI1_LIDN,
                    imm32(&c, (uint32_t)inv));
         if (compute_barrier_in_loop(nir))
            c.padded_active = keep;
         else
            emit_exec(&c, EXEC_AND, keep);
      }
   }

   emit_cf_list(&c, &impl->body);

   if (nir->info.stage == MESA_SHADER_FRAGMENT) {
      /* Every fragment shader exports a sample mask last (ghci.md 12.10.3);
       * the rasterizer's coverage ANDs it. */
      uint32_t mask = c.wrote_sample_mask ? c.sample_mask_ref
                                          : imm32(&c, ~0u);
      emit_exp(&c, mask, GSI1_EXP_SAMPLE_MASK);
   }
   emit_r(&c, GSI1_OP_CUSTOM0, 7, 0, GSI1_NONE, GSI1_NONE, GSI1_NONE, 0);

   if (c.error)
      goto out;

   unsigned regs = gsi1_ra(&c.p, max_regs);
   if (!regs) {
      fail(&c, "gsi1: the program needs more than %u registers "
               "(there is no spilling yet)", max_regs);
      goto out;
   }
   binary->info.used_regs = MAX2(binary->info.used_regs, regs);

   binary->code = gsi1_encode(&c.p, options->pc_bits, &binary->info.instr_count);
   if (!binary->code) {
      fail(&c, "gsi1: encode failed (immediate/branch range or 2^PC_BITS exceeded)");
      goto out;
   }
   ok = true;

out:
   if (error)
      *error = c.error;
   else
      free(c.error);
   free(c.defs);
   free(c.bary);
   util_dynarray_fini(&c.p.instrs);
   util_dynarray_fini(&c.p.fixed);
   util_dynarray_fini(&c.p.tuple_head);
   util_dynarray_fini(&c.p.tuple_len);
   util_dynarray_fini(&c.p.loops);
   return ok;
}

void
gsi1_binary_finish(struct gsi1_binary *binary)
{
   free(binary->code);
   binary->code = NULL;
}
