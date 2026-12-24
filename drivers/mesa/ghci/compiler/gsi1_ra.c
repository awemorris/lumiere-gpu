/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1_ra.c: register allocation on the linear program.
 *
 * Every value gets one register for its live range, the instructions from
 * its first definition or use to its last.  A value that a loop reads but
 * that was defined before the loop, and a value with several definitions
 * (a NIR register after nir_convert_from_ssa()), stays live over the whole
 * loop.  Ranges are given registers first fit, in the order they start.
 *
 * GSI1 masks lanes with EXEC instead of branching per lane (ghci.md 12.2):
 * an instruction writes the lanes in EXEC only.  The ranges above stay
 * correct under that: a value is read only by the lanes that wrote it, and
 * a lane that leaves a loop early keeps its registers, because a value
 * that is used after the loop is defined before every break.
 *
 * There is no spilling yet: a program that needs more than max_regs
 * registers fails.
 */

#include <stdlib.h>
#include <string.h>

#include "util/macros.h"

#include "gsi1_ir.h"

struct range {
   int first;
   int last;
   int first_def;
   int defs;
   int reg;
};

static void
touch(struct range *r, int i, bool def)
{
   if (r->first < 0 || i < r->first)
      r->first = i;
   if (i > r->last)
      r->last = i;
   if (def) {
      if (r->first_def < 0 || i < r->first_def)
         r->first_def = i;
      r->defs++;
   }
}

static bool
overlaps(const struct range *a, const struct range *b)
{
   /* A value may take the register of one whose last use is the
    * instruction that defines it. */
   return a->first < b->last && b->first < a->last;
}

unsigned
gsi1_ra(struct gsi1_program *p, unsigned max_regs)
{
   const unsigned nv = p->value_count;
   const unsigned ni = gsi1_instr_count(p);
   struct range *ranges = calloc(nv ? nv : 1, sizeof(*ranges));
   unsigned *order = calloc(nv ? nv : 1, sizeof(*order));
   unsigned used = 0;

   if (!ranges || !order)
      goto fail;

   for (unsigned v = 0; v < nv; v++)
      ranges[v] = (struct range) {
         .first = -1, .last = -1, .first_def = -1, .reg = -1
      };

   for (unsigned i = 0; i < ni; i++) {
      struct gsi1_instr *in = gsi1_instr_at(p, i);
      if (in->form == GSI1_FORM_LABEL)
         continue;
      if (gsi1_is_value(in->dst)) {
         unsigned cnt = in->dst_regs ? in->dst_regs : 1;
         for (unsigned k = 0; k < cnt; k++)
            touch(&ranges[(in->dst - GSI1_VALUE_BASE) + k], i, true);
      }
      for (unsigned s = 0; s < 3; s++) {
         if (gsi1_is_value(in->srcs[s])) {
            unsigned cnt = (s == 0 && in->src0_regs) ? in->src0_regs : 1;
            for (unsigned k = 0; k < cnt; k++)
               touch(&ranges[(in->srcs[s] - GSI1_VALUE_BASE) + k], i, false);
         }
      }
   }

   /* Registers filled before the start are live from it. */
   unsigned nfixed = util_dynarray_num_elements(&p->fixed, int8_t);
   for (unsigned v = 0; v < nv && v < nfixed; v++) {
      int8_t reg = *util_dynarray_element(&p->fixed, int8_t, v);
      if (reg >= 0 && ranges[v].first >= 0) {
         ranges[v].first = -1;
         ranges[v].reg = reg;
      }
   }

   /* Loops: extend the ranges of the values the next iteration needs.
    * Nested loops can extend a range twice, so repeat until stable. */
   bool progress = true;
   while (progress) {
      progress = false;
      util_dynarray_foreach(&p->loops, struct gsi1_loop_range, l) {
         const int a = l->first, b = l->last;
         for (unsigned v = 0; v < nv; v++) {
            struct range *r = &ranges[v];
            if (r->last < 0 && r->first < 0)
               continue;
            if (r->last < a || r->first > b)
               continue;
            if (r->first < a && r->last < b) {
               r->last = b;
               progress = true;
            }
            /* C-02 (§12.2 l.2792-2796): any value defined inside a loop that
             * crosses the loop's end must stay live over the entire loop so
             * all-lane writers (exec.save, vote, ballot) earlier in the body
             * cannot overwrite registers held by lanes that broke out early. */
            if (r->last > b && r->first > a) {
               r->first = a;
               progress = true;
            }
            if ((r->defs > 1 || (r->first_def >= 0 && r->first < r->first_def)) &&
                (r->first > a || r->last < b)) {
               r->first = MIN2(r->first, a);
               r->last = MAX2(r->last, b);
               progress = true;
            }
         }
      }
   }

   /* First fit, by start (allocating tuple heads with their members). */
   unsigned nheads = util_dynarray_num_elements(&p->tuple_head, uint32_t);
   unsigned n = 0;
   for (unsigned v = 0; v < nv; v++) {
      if (v < nheads &&
          *util_dynarray_element(&p->tuple_head, uint32_t, v) != GSI1_NONE)
         continue;
      uint8_t len = v < nheads
                       ? *util_dynarray_element(&p->tuple_len, uint8_t, v)
                       : 1;
      bool used_any = false;
      for (unsigned k = 0; k < len && v + k < nv; k++) {
         if (ranges[v + k].first >= 0 || ranges[v + k].last >= 0)
            used_any = true;
      }
      if (used_any)
         order[n++] = v;
   }
   for (unsigned i = 1; i < n; i++) {
      unsigned v = order[i], j = i;
      while (j > 0 && ranges[order[j - 1]].first > ranges[v].first) {
         order[j] = order[j - 1];
         j--;
      }
      order[j] = v;
   }

   for (unsigned i = 0; i < n; i++) {
      unsigned v = order[i];
      struct range *r = &ranges[v];
      if (r->reg >= 0) {
         if ((unsigned)r->reg >= max_regs)
            goto fail;
         used = MAX2(used, (unsigned)r->reg + 1);
         continue;
      }
      uint8_t len = v < nheads
                       ? *util_dynarray_element(&p->tuple_len, uint8_t, v)
                       : 1;
      if (len == 0)
         len = 1;
      if (len > max_regs)
         goto fail;

      uint64_t busy[4] = { 0 };
      for (unsigned c = 0; c < len; c++) {
         const struct range *rc = &ranges[v + c];
         for (unsigned j = 0; j < nv; j++) {
            const struct range *o = &ranges[j];
            if (o->reg >= 0 && overlaps(rc, o))
               busy[c] |= 1ull << o->reg;
         }
      }
      int reg = -1;
      for (unsigned k = 0; k <= max_regs - len; k++) {
         bool ok = true;
         for (unsigned c = 0; c < len; c++) {
            if (busy[c] & (1ull << (k + c))) {
               ok = false;
               break;
            }
         }
         if (ok) {
            reg = k;
            break;
         }
      }
      if (reg < 0)
         goto fail;
      for (unsigned c = 0; c < len; c++)
         ranges[v + c].reg = reg + c;
      used = MAX2(used, (unsigned)reg + len);
   }

   for (unsigned i = 0; i < ni; i++) {
      struct gsi1_instr *in = gsi1_instr_at(p, i);
      if (gsi1_is_value(in->dst))
         in->dst = ranges[in->dst - GSI1_VALUE_BASE].reg;
      for (unsigned s = 0; s < 3; s++)
         if (gsi1_is_value(in->srcs[s]))
            in->srcs[s] = ranges[in->srcs[s] - GSI1_VALUE_BASE].reg;
   }

   free(ranges);
   free(order);
   return MAX2(used, 1);

fail:
   free(ranges);
   free(order);
   return 0;
}
