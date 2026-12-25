/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1_nir.c: the NIR options of the GSI1 back end and the lowering from
 * spirv_to_nir() to the form gsi1_compile() takes: scalar 32-bit ALU,
 * shader I/O as load_input/store_output with I/O semantics, memory as
 * 32-bit scalar load_global/store_global (buffers), load_shared/
 * store_shared (LDS) and load_push_constant (the constant bank), and the
 * phi webs out of SSA.
 *
 * Descriptors (ghci.md 12.10.2): set s's base address is in the constant
 * bank at word (set_base_const_bytes / 4 + 2 s, default 24 + 2 s), and
 * a buffer descriptor is 16 bytes with the buffer's base address in its
 * first word.  A resource index is the address of its descriptor; loading
 * the descriptor gives the buffer's address.
 */

#include "gsi1.h"

#include "compiler/nir/nir.h"
#include "compiler/nir/nir_builder.h"
#include "compiler/nir/nir_deref.h"
#include "compiler/spirv/nir_spirv.h"

static const nir_shader_compiler_options gsi1_options = {
   .lower_fdiv = true,
   .lower_fpow = true,
   .lower_fmod = true,
   .lower_flrp32 = true,
   .lower_fsign = true,
   .lower_isign = true,
   .lower_bitfield_extract = true,
   .lower_bitfield_insert = true,
   .lower_bitfield_reverse = true,
   .lower_bit_count = true,
   .lower_ifind_msb = true,
   .lower_ufind_msb = true,
   .lower_find_lsb = true,
   .lower_uadd_carry = true,
   .lower_usub_borrow = true,
   .lower_hadd = true,
   .lower_uadd_sat = true,
   .lower_iadd_sat = true,
   .lower_scmp = true,
   .lower_extract_byte = true,
   .lower_extract_word = true,
   .lower_insert_byte = true,
   .lower_insert_word = true,
   .lower_pack_half_2x16 = true,
   .lower_pack_unorm_2x16 = true,
   .lower_pack_snorm_2x16 = true,
   .lower_pack_unorm_4x8 = true,
   .lower_pack_snorm_4x8 = true,
   .lower_unpack_half_2x16 = true,
   .lower_unpack_unorm_2x16 = true,
   .lower_unpack_snorm_2x16 = true,
   .lower_unpack_unorm_4x8 = true,
   .lower_unpack_snorm_4x8 = true,
   .lower_pack_split = true,
   .lower_to_scalar = true,
   .lower_int64_options = ~0,
   .lower_doubles_options = ~0,
   .vertex_id_zero_based = false,
   .max_unroll_iterations = 0,
};

static const nir_shader_compiler_options gsi1_options_dot = {
   .lower_fdiv = true,
   .lower_fpow = true,
   .lower_fmod = true,
   .lower_flrp32 = true,
   .lower_fsign = true,
   .lower_isign = true,
   .lower_bitfield_extract = true,
   .lower_bitfield_insert = true,
   .lower_bitfield_reverse = true,
   .lower_bit_count = true,
   .lower_ifind_msb = true,
   .lower_ufind_msb = true,
   .lower_find_lsb = true,
   .lower_uadd_carry = true,
   .lower_usub_borrow = true,
   .lower_hadd = true,
   .lower_uadd_sat = true,
   .lower_iadd_sat = true,
   .lower_scmp = true,
   .lower_extract_byte = true,
   .lower_extract_word = true,
   .lower_insert_byte = true,
   .lower_insert_word = true,
   .lower_pack_half_2x16 = true,
   .lower_pack_unorm_2x16 = true,
   .lower_pack_snorm_2x16 = true,
   .lower_pack_unorm_4x8 = true,
   .lower_pack_snorm_4x8 = true,
   .lower_unpack_half_2x16 = true,
   .lower_unpack_unorm_2x16 = true,
   .lower_unpack_snorm_2x16 = true,
   .lower_unpack_unorm_4x8 = true,
   .lower_unpack_snorm_4x8 = true,
   .lower_pack_split = true,
   .lower_to_scalar = true,
   .lower_int64_options = ~0,
   .lower_doubles_options = ~0,
   .has_sdot_4x8 = true,
   .has_udot_4x8 = true,
   .has_sudot_4x8 = true,
   .has_sdot_4x8_sat = true,
   .has_udot_4x8_sat = true,
   .has_sudot_4x8_sat = true,
   .has_dot_2x16 = true,
   .vertex_id_zero_based = false,
   .max_unroll_iterations = 0,
};

const nir_shader_compiler_options *
gsi1_nir_options(void)
{
   return &gsi1_options;
}

const nir_shader_compiler_options *
gsi1_nir_options_ex(bool has_int_dot_product)
{
   return has_int_dot_product ? &gsi1_options_dot : &gsi1_options;
}

void
gsi1_spirv_options(struct spirv_to_nir_options *o)
{
   *o = (struct spirv_to_nir_options) {
      .environment = NIR_SPIRV_VULKAN,
      .ubo_addr_format = nir_address_format_32bit_index_offset,
      .ssbo_addr_format = nir_address_format_32bit_index_offset,
      .phys_ssbo_addr_format = nir_address_format_32bit_global,
      .push_const_addr_format = nir_address_format_32bit_offset,
      .shared_addr_format = nir_address_format_32bit_offset,
      .global_addr_format = nir_address_format_32bit_global,
      .temp_addr_format = nir_address_format_32bit_offset,
      .constant_addr_format = nir_address_format_32bit_global,
   };
}

/* Constant-bank bytes: push constants (128B), then the set base addresses (C-14). */
#define GSI1_SET_BASE_BYTES 128u
#define GSI1_DYN_OFFSET_BASE_BYTES 160u

static uint32_t
binding_offset(const struct gsi1_compile_options *o, unsigned set,
               unsigned binding)
{
   if (o->binding_offset)
      return o->binding_offset(o->binding_offset_data, set, binding);
   return binding * 16;
}

struct gsi1_lower_ctx {
   const struct gsi1_compile_options *o;
   bool failed;
};

static bool
resolve_dynamic_offset(nir_def *def, unsigned comp,
                       const struct gsi1_compile_options *o,
                       int *dyn_idx_out, nir_instr **visited,
                       unsigned visited_count)
{
   if (!def)
      return false;

   nir_instr *instr = nir_def_instr(def);
   switch (instr->type) {
   case nir_instr_type_intrinsic: {
      nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
      if (intr->intrinsic == nir_intrinsic_vulkan_resource_index) {
         unsigned set = nir_intrinsic_desc_set(intr);
         unsigned binding = nir_intrinsic_binding(intr);
         *dyn_idx_out = o->dynamic_offset_index(o->slot_data, set, binding);
         return true;
      }
      if (intr->intrinsic == nir_intrinsic_vulkan_resource_reindex)
         return resolve_dynamic_offset(intr->src[0].ssa, 0u, o, dyn_idx_out,
                                       visited, visited_count);
      return false;
   }
   case nir_instr_type_alu: {
      nir_alu_instr *alu = nir_instr_as_alu(instr);
      if (alu->op == nir_op_mov)
         return resolve_dynamic_offset(alu->src[0].src.ssa,
                                       alu->src[0].swizzle[comp],
                                       o, dyn_idx_out, visited, visited_count);
      if (alu->op == nir_op_vec2 || alu->op == nir_op_vec3 ||
          alu->op == nir_op_vec4) {
         if (comp >= nir_op_infos[alu->op].num_inputs)
            return false;
         return resolve_dynamic_offset(alu->src[comp].src.ssa,
                                       alu->src[comp].swizzle[0],
                                       o, dyn_idx_out, visited, visited_count);
      }
      if (alu->op == nir_op_bcsel) {
         int idx1 = -2, idx2 = -2;
         if (!resolve_dynamic_offset(alu->src[1].src.ssa,
                                     alu->src[1].swizzle[comp],
                                     o, &idx1, visited, visited_count) ||
             !resolve_dynamic_offset(alu->src[2].src.ssa,
                                     alu->src[2].swizzle[comp],
                                     o, &idx2, visited, visited_count))
            return false;
         if (idx1 == -2) {
            *dyn_idx_out = idx2;
            return idx2 != -2;
         }
         if (idx2 == -2 || idx1 == idx2) {
            *dyn_idx_out = idx1;
            return true;
         }
         return false;
      }
      return false;
   }
   case nir_instr_type_phi: {
      for (unsigned i = 0; i < visited_count; i++) {
         if (visited[i] == instr) {
            *dyn_idx_out = -2;
            return true;
         }
      }
      if (visited_count >= 16u)
         return false;
      visited[visited_count] = instr;
      nir_phi_instr *phi = nir_instr_as_phi(instr);
      int concrete = -2;
      nir_foreach_phi_src(psrc, phi) {
         int idx = -2;
         if (!resolve_dynamic_offset(psrc->src.ssa, comp, o, &idx,
                                     visited, visited_count + 1u))
            return false;
         if (idx == -2)
            continue;
         if (concrete == -2)
            concrete = idx;
         else if (concrete != idx)
            return false;
      }
      if (concrete == -2)
         return false;
      *dyn_idx_out = concrete;
      return true;
   }
   default:
      return false;
   }
}

/* V17-C1: Returns true iff a descriptor handle traces strictly to constant
 * vulkan_resource_index / vulkan_resource_reindex indices (so the descriptor
 * slot and its robustly clamped buffer address are guaranteed mapped even in
 * fragment shader helper lanes). */
static bool
desc_is_const_index(nir_def *def, unsigned comp, unsigned depth)
{
   if (!def || depth >= 16u)
      return false;

   nir_instr *instr = nir_def_instr(def);
   switch (instr->type) {
   case nir_instr_type_intrinsic: {
      nir_intrinsic_instr *intr = nir_instr_as_intrinsic(instr);
      if (intr->intrinsic == nir_intrinsic_vulkan_resource_index)
         return nir_src_is_const(intr->src[0]);
      if (intr->intrinsic == nir_intrinsic_vulkan_resource_reindex)
         return nir_src_is_const(intr->src[1]) &&
                desc_is_const_index(intr->src[0].ssa, 0u, depth + 1u);
      return false;
   }
   case nir_instr_type_alu: {
      nir_alu_instr *alu = nir_instr_as_alu(instr);
      if (alu->op == nir_op_mov)
         return desc_is_const_index(alu->src[0].src.ssa,
                                    alu->src[0].swizzle[comp], depth + 1u);
      if (alu->op == nir_op_vec2 || alu->op == nir_op_vec3 ||
          alu->op == nir_op_vec4) {
         if (comp >= nir_op_infos[alu->op].num_inputs)
            return false;
         return desc_is_const_index(alu->src[comp].src.ssa,
                                    alu->src[comp].swizzle[0], depth + 1u);
      }
      return false;
   }
   default:
      return false;
   }
}

static bool
lower_descriptor_loads(nir_builder *b, nir_intrinsic_instr *intr, void *data)
{
   nir_def *res;

   b->cursor = nir_before_instr(&intr->instr);

   switch (intr->intrinsic) {
   case nir_intrinsic_load_vulkan_descriptor:
      if (intr->def.num_components == 2) {
         /* nir_address_format_32bit_index_offset: {desc_va, byte_offset=0}. */
         res = nir_vec2(b, intr->src[0].ssa, nir_imm_int(b, 0));
      } else {
         /* The buffer's address, the first word of its descriptor. */
         enum gl_access_qualifier acc =
            desc_is_const_index(intr->src[0].ssa, 0u, 0u)
               ? ACCESS_INCLUDE_HELPERS
               : 0;
         res = nir_load_global(b, 1, 32, intr->src[0].ssa,
                               .align_mul = 4, .access = acc);
      }
      break;
   default:
      return false;
   }

   nir_def_replace(&intr->def, res);
   return true;
}

static nir_def *
load_buffer_base(nir_builder *b, nir_def *desc_va,
                 struct gsi1_lower_ctx *ctx, bool safe_in_helpers)
{
   const struct gsi1_compile_options *o = ctx->o;
   enum gl_access_qualifier acc = safe_in_helpers ? ACCESS_INCLUDE_HELPERS : 0;
   nir_def *base = nir_load_global(b, 1, 32, desc_va,
                                   .align_mul = 4, .access = acc);
   if (o && o->dynamic_offset_index) {
      nir_instr *visited[16];
      int dyn_idx = -1;
      if (!resolve_dynamic_offset(desc_va, 0u, o, &dyn_idx, visited, 0u)) {
         ctx->failed = true;
         return base;
      }
      if (dyn_idx >= 0) {
         uint32_t dyn_base = o->dynamic_offset_const_bytes
                                ? o->dynamic_offset_const_bytes
                                : GSI1_DYN_OFFSET_BASE_BYTES;
         nir_def *dyn_off =
            nir_load_push_constant(b, 1, 32, nir_imm_int(b, 0),
                                   .base = dyn_base + 4u * dyn_idx,
                                   .range = 4);
         base = nir_iadd(b, base, dyn_off);
      }
   }
   return base;
}

static bool
lower_descriptor(nir_builder *b, nir_intrinsic_instr *intr, void *data)
{
   const struct gsi1_compile_options *o = data;
   nir_def *res;

   b->cursor = nir_before_instr(&intr->instr);

   switch (intr->intrinsic) {
   case nir_intrinsic_vulkan_resource_index: {
      unsigned set = nir_intrinsic_desc_set(intr);
      unsigned binding = nir_intrinsic_binding(intr);
      uint32_t set_base = o->set_base_const_bytes ? o->set_base_const_bytes
                                                  : GSI1_SET_BASE_BYTES;
      nir_def *base =
         nir_load_push_constant(b, 1, 32, nir_imm_int(b, 0),
                                .base = set_base + 8 * set,
                                .range = 4);
      res = nir_iadd(b, base,
                     nir_iadd_imm(b, nir_imul_imm(b, intr->src[0].ssa, 16),
                                  binding_offset(o, set, binding)));
      if (intr->def.num_components == 2)
         res = nir_vec2(b, res, nir_imm_int(b, 0));
      break;
   }
   case nir_intrinsic_vulkan_resource_reindex:
      res = nir_iadd(b, nir_channel(b, intr->src[0].ssa, 0),
                     nir_imul_imm(b, intr->src[1].ssa, 16));
      if (intr->def.num_components == 2)
         res = nir_vec2(b, res, nir_imm_int(b, 0));
      break;
   default:
      return false;
   }

   nir_def_replace(&intr->def, res);
   return true;
}

static bool
resolve_tex_deref(nir_deref_instr *deref, unsigned *set_out,
                  unsigned *binding_out, unsigned *arr_out)
{
   nir_deref_path path;
   nir_deref_path_init(&path, deref, NULL);

   bool ok = false;
   if (path.path[0] && path.path[0]->deref_type == nir_deref_type_var &&
       path.path[0]->var) {
      *set_out = path.path[0]->var->data.descriptor_set;
      *binding_out = path.path[0]->var->data.binding;
      *arr_out = 0;
      if (path.path[1]) {
         /* C-10: Refuse non-constant or non-array texture/sampler derefs
          * instead of silently aliasing element 0. */
         if (path.path[1]->deref_type != nir_deref_type_array ||
             !nir_src_is_const(path.path[1]->arr.index)) {
            nir_deref_path_finish(&path);
            return false;
         }
         *arr_out = nir_src_as_uint(path.path[1]->arr.index);
      }
      ok = true;
   }

   nir_deref_path_finish(&path);
   return ok;
}

static bool
lower_tex_derefs(nir_builder *b, nir_tex_instr *tex, void *data)
{
   struct gsi1_lower_ctx *ctx = data;
   const struct gsi1_compile_options *o = ctx->o;
   bool progress = false;

   int tex_src_idx = nir_tex_instr_src_index(tex, nir_tex_src_texture_deref);
   if (tex_src_idx >= 0) {
      nir_deref_instr *deref = nir_src_as_deref(tex->src[tex_src_idx].src);
      unsigned set = 0, binding = 0, arr = 0;
      if (deref && resolve_tex_deref(deref, &set, &binding, &arr)) {
         int slot = o->tex_slot
                       ? o->tex_slot(o->slot_data, set, binding, arr)
                       : (int)(binding + arr);
         if (slot >= 0)
            tex->texture_index = (unsigned)slot;
         else
            ctx->failed = true;
      } else {
         ctx->failed = true;
      }
      nir_tex_instr_remove_src(tex, tex_src_idx);
      progress = true;
   }

   int samp_src_idx = nir_tex_instr_src_index(tex, nir_tex_src_sampler_deref);
   if (samp_src_idx >= 0) {
      nir_deref_instr *deref = nir_src_as_deref(tex->src[samp_src_idx].src);
      unsigned set = 0, binding = 0, arr = 0;
      if (deref && resolve_tex_deref(deref, &set, &binding, &arr)) {
         int slot = o->sampler_slot
                       ? o->sampler_slot(o->slot_data, set, binding, arr)
                       : (int)(binding + arr);
         if (slot >= 0)
            tex->sampler_index = (unsigned)slot;
         else
            ctx->failed = true;
      } else {
         ctx->failed = true;
      }
      nir_tex_instr_remove_src(tex, samp_src_idx);
      progress = true;
   }

   return progress;
}

static bool
lower_tex_derefs_instr(nir_builder *b, nir_instr *instr, void *data)
{
   if (instr->type != nir_instr_type_tex)
      return false;
   return lower_tex_derefs(b, nir_instr_as_tex(instr), data);
}

static unsigned
type_size_vec4(const struct glsl_type *type, bool bindless)
{
   return glsl_count_attribute_slots(type, false);
}

static nir_mem_access_size_align
mem_access_size_align(nir_intrinsic_op intrin, uint8_t bytes,
                      uint8_t bit_size, uint32_t align_mul,
                      uint32_t align_offset, bool offset_is_const,
                      enum gl_access_qualifier access, const void *cb_data)
{
   const struct gsi1_compile_options *o = cb_data;
   bool is_push = (intrin == nir_intrinsic_load_push_constant);

   if (!is_push && o) {
      if (bit_size == 8 && o->has_storage_8bit) {
         return (nir_mem_access_size_align) {
            .num_components = 1,
            .bit_size = 8,
            .align = 1,
            .shift = nir_mem_access_shift_method_scalar,
         };
      }
      if (bit_size == 16 && o->has_storage_16bit) {
         return (nir_mem_access_size_align) {
            .num_components = 1,
            .bit_size = 16,
            .align = 2,
            .shift = nir_mem_access_shift_method_scalar,
         };
      }
   }

   /* GSI1 memory instructions move one 32-bit word (ghci.md 12.8). */
   return (nir_mem_access_size_align) {
      .num_components = 1,
      .bit_size = 32,
      .align = 4,
      .shift = nir_mem_access_shift_method_scalar,
   };
}

static unsigned
lower_alu_bit_size_cb(const nir_instr *instr, void *data)
{
   (void)data;
   if (instr->type != nir_instr_type_alu)
      return 0;
   const nir_alu_instr *alu = nir_instr_as_alu(instr);
   unsigned bits = alu->def.bit_size;
   if (bits == 8 || bits == 16)
      return 32;
   /* C-03: Also lower 1-bit comparisons (ilt/ige/feq/flt/...) whose sources
    * are 8-bit or 16-bit so NIR inserts proper sign/zero/fp16 extensions. */
   if (bits == 1 && nir_op_infos[alu->op].num_inputs > 0) {
      unsigned sb = alu->src[0].src.ssa->bit_size;
      if (sb == 8 || sb == 16)
         return 32;
   }
   return 0;
}

static void
optimize(nir_shader *nir)
{
   bool progress;

   do {
      progress = false;
      NIR_PASS(progress, nir, nir_opt_copy_prop);
      NIR_PASS(progress, nir, nir_opt_dce);
      NIR_PASS(progress, nir, nir_opt_cse);
      NIR_PASS(progress, nir, nir_opt_dead_cf);
      NIR_PASS(progress, nir, nir_opt_remove_phis);
      NIR_PASS(progress, nir, nir_opt_if, 0);
      NIR_PASS(progress, nir, nir_opt_algebraic);
      NIR_PASS(progress, nir, nir_opt_constant_folding);
      NIR_PASS(progress, nir, nir_opt_undef);
      NIR_PASS(progress, nir, nir_lower_alu_to_scalar, NULL, NULL);
      NIR_PASS(progress, nir, nir_lower_phis_to_scalar, NULL, NULL);
   } while (progress);
}

static bool
robust_access_filter(const nir_intrinsic_instr *intr, const void *data)
{
   (void)data;
   switch (intr->intrinsic) {
   case nir_intrinsic_load_ubo:
   case nir_intrinsic_load_ssbo:
   case nir_intrinsic_store_ssbo:
   case nir_intrinsic_ssbo_atomic:
   case nir_intrinsic_ssbo_atomic_swap:
      return true;
   default:
      return false;
   }
}

static bool
lower_ubo_ssbo_to_global(nir_builder *b, nir_intrinsic_instr *intr, void *data)
{
   struct gsi1_lower_ctx *ctx = data;
   b->cursor = nir_before_instr(&intr->instr);
   nir_def *res = NULL;

   switch (intr->intrinsic) {
   case nir_intrinsic_get_ubo_size:
   case nir_intrinsic_get_ssbo_size: {
      /* GhciBufferDescriptor.size_bytes is at byte offset 8. */
      bool safe_helpers = desc_is_const_index(intr->src[0].ssa, 0u, 0u);
      res = nir_load_global(b, 1, 32, nir_iadd_imm(b, intr->src[0].ssa, 8),
                            .align_mul = 4,
                            .access = safe_helpers ? ACCESS_INCLUDE_HELPERS : 0);
      break;
   }
   case nir_intrinsic_load_ubo:
   case nir_intrinsic_load_ssbo: {
      enum gl_access_qualifier acc = nir_intrinsic_access(intr);
      bool safe_helpers = !(acc & ACCESS_NON_UNIFORM) &&
                          desc_is_const_index(intr->src[0].ssa, 0u, 0u);
      if (safe_helpers)
         acc |= ACCESS_INCLUDE_HELPERS;
      nir_def *base = load_buffer_base(b, intr->src[0].ssa, ctx, safe_helpers);
      nir_def *addr = nir_iadd(b, base, intr->src[1].ssa);
      uint32_t align = nir_intrinsic_align_mul(intr);
      res = nir_load_global(b, intr->def.num_components, intr->def.bit_size,
                            addr,
                            .align_mul = align ? align : 4,
                            .align_offset = nir_intrinsic_align_offset(intr),
                            .access = acc);
      break;
   }
   case nir_intrinsic_store_ssbo: {
      bool safe_helpers = desc_is_const_index(intr->src[1].ssa, 0u, 0u);
      nir_def *base = load_buffer_base(b, intr->src[1].ssa, ctx, safe_helpers);
      nir_def *addr = nir_iadd(b, base, intr->src[2].ssa);
      uint32_t align = nir_intrinsic_align_mul(intr);
      nir_store_global(b, intr->src[0].ssa, addr,
                       .write_mask = nir_intrinsic_write_mask(intr),
                       .align_mul = align ? align : 4,
                       .align_offset = nir_intrinsic_align_offset(intr),
                       .access = nir_intrinsic_access(intr));
      nir_instr_remove(&intr->instr);
      return true;
   }
   case nir_intrinsic_ssbo_atomic: {
      bool safe_helpers = desc_is_const_index(intr->src[0].ssa, 0u, 0u);
      nir_def *base = load_buffer_base(b, intr->src[0].ssa, ctx, safe_helpers);
      nir_def *addr = nir_iadd(b, base, intr->src[1].ssa);
      res = nir_global_atomic(b, intr->def.bit_size, addr, intr->src[2].ssa,
                              .atomic_op = nir_intrinsic_atomic_op(intr));
      break;
   }
   case nir_intrinsic_ssbo_atomic_swap: {
      bool safe_helpers = desc_is_const_index(intr->src[0].ssa, 0u, 0u);
      nir_def *base = load_buffer_base(b, intr->src[0].ssa, ctx, safe_helpers);
      nir_def *addr = nir_iadd(b, base, intr->src[1].ssa);
      res = nir_global_atomic_swap(b, intr->def.bit_size, addr,
                                   intr->src[2].ssa, intr->src[3].ssa,
                                   .atomic_op = nir_intrinsic_atomic_op(intr));
      break;
   }
   default:
      return false;
   }

   nir_def_rewrite_uses(&intr->def, res);
   nir_instr_remove(&intr->instr);
   return true;
}

bool
gsi1_lower_nir(nir_shader *nir, const struct gsi1_compile_options *o)
{
   NIR_PASS(_, nir, nir_lower_variable_initializers, nir_var_function_temp);
   NIR_PASS(_, nir, nir_lower_returns);
   NIR_PASS(_, nir, nir_inline_functions);
   nir_remove_non_entrypoints(nir);
   NIR_PASS(_, nir, nir_opt_copy_prop);
   NIR_PASS(_, nir, nir_opt_deref);
   NIR_PASS(_, nir, nir_lower_variable_initializers, ~0);
   NIR_PASS(_, nir, nir_split_var_copies);
   NIR_PASS(_, nir, nir_lower_var_copies);
   NIR_PASS(_, nir, nir_lower_global_vars_to_local);
   NIR_PASS(_, nir, nir_split_struct_vars, nir_var_function_temp);
   NIR_PASS(_, nir, nir_lower_vars_to_ssa);
   NIR_PASS(_, nir, nir_remove_dead_variables,
            nir_var_shader_in | nir_var_shader_out | nir_var_function_temp,
            NULL);

   /* Shader I/O by location; the back end reads the I/O semantics. */
   nir_foreach_variable_with_modes(var, nir,
                                   nir_var_shader_in | nir_var_shader_out)
      var->data.driver_location = var->data.location;
   NIR_PASS(_, nir, nir_lower_io_vars_to_temporaries,
            nir_shader_get_entrypoint(nir), nir_var_shader_out);
   NIR_PASS(_, nir, nir_split_var_copies);
   NIR_PASS(_, nir, nir_lower_var_copies);
   NIR_PASS(_, nir, nir_lower_global_vars_to_local);
   NIR_PASS(_, nir, nir_lower_vars_to_ssa);
   NIR_PASS(_, nir, nir_lower_io, nir_var_shader_in | nir_var_shader_out,
            type_size_vec4, nir_lower_io_use_interpolated_input_intrinsics);

   NIR_PASS(_, nir, nir_lower_system_values);
   const nir_lower_compute_system_values_options csv = {
      .global_id_is_32bit = true,
   };
   NIR_PASS(_, nir, nir_lower_compute_system_values, &csv);

   /* C-17(a): Lower subgroup intrinsics (uvec4 ballot, vote_feq/ieq,
    * read_first_invocation, elect, masks, dynamic quad_broadcast) to the
    * scalar 32-bit primitives the GSI1 backend emits. */
   const nir_lower_subgroups_options sg_opts = {
      .subgroup_size = 32,
      .ballot_bit_size = 32,
      .ballot_components = 1,
      .lower_to_scalar = true,
      .lower_vote_feq = true,
      .lower_vote_ieq = true,
      .lower_vote_bool_eq = true,
      .lower_first_invocation_to_ballot = true,
      .lower_read_first_invocation = true,
      .lower_subgroup_masks = true,
      .lower_shuffle_to_32bit = true,
      .lower_elect = true,
      .lower_inverse_ballot = true,
      .lower_quad_broadcast_dynamic = true,
      .lower_quad_broadcast_dynamic_to_const = true,
   };
   NIR_PASS(_, nir, nir_lower_subgroups, &sg_opts);

   /* Textures. */
   const nir_lower_tex_options tex_opts = {
      .lower_txp = ~0u,
      .lower_txp_array = true,
      .lower_1d = true,
      .lower_rect = true,
      .lower_txd = true,
      .lower_txs_lod = true,
      .lower_txs_cube_array = true,
      .lower_invalid_implicit_lod = true,
   };
   NIR_PASS(_, nir, nir_lower_tex, &tex_opts);
   struct gsi1_lower_ctx ctx = { .o = o, .failed = false };
   NIR_PASS(_, nir, nir_shader_instructions_pass, lower_tex_derefs_instr,
            nir_metadata_control_flow, &ctx);

   /* Memory. */
   NIR_PASS(_, nir, nir_lower_vars_to_explicit_types, nir_var_mem_shared,
            glsl_get_natural_size_align_bytes);
   NIR_PASS(_, nir, nir_shader_intrinsics_pass, lower_descriptor_loads,
            nir_metadata_control_flow, (void *)o);
   NIR_PASS(_, nir, nir_lower_explicit_io,
            nir_var_mem_ubo | nir_var_mem_ssbo,
            nir_address_format_32bit_index_offset);
   NIR_PASS(_, nir, nir_opt_copy_prop);
   /* Each uniform loaded where it is first used, not all at the start:
    * a shader that loads all of a block first (Zink's fixed-function
    * lighting loads about 50) otherwise keeps them all in registers. */
   NIR_PASS(_, nir, nir_opt_move,
            nir_move_load_ubo | nir_move_load_input | nir_move_const_undef |
            nir_move_comparisons | nir_move_copies | nir_move_alu);
   NIR_PASS(_, nir, nir_lower_robust_access, robust_access_filter, NULL);
   NIR_PASS(_, nir, nir_shader_intrinsics_pass, lower_ubo_ssbo_to_global,
            nir_metadata_control_flow, &ctx);
   NIR_PASS(_, nir, nir_shader_intrinsics_pass, lower_descriptor,
            nir_metadata_control_flow, (void *)o);
   NIR_PASS(_, nir, nir_lower_explicit_io, nir_var_mem_global,
            nir_address_format_32bit_global);
   NIR_PASS(_, nir, nir_lower_explicit_io,
            nir_var_mem_push_const | nir_var_mem_shared,
            nir_address_format_32bit_offset);
   const nir_lower_mem_access_bit_sizes_options mem = {
      .callback = mem_access_size_align,
      .cb_data = (void *)o,
      .modes = nir_var_mem_global | nir_var_mem_shared |
               nir_var_mem_push_const | nir_var_mem_ubo | nir_var_mem_ssbo,
   };
   NIR_PASS(_, nir, nir_lower_mem_access_bit_sizes, &mem);
   NIR_PASS(_, nir, nir_lower_io_to_scalar,
            nir_var_shader_in | nir_var_shader_out, NULL, NULL);

   NIR_PASS(_, nir, nir_lower_continue_constructs);
   NIR_PASS(_, nir, nir_lower_bit_size, lower_alu_bit_size_cb, NULL);
   NIR_PASS(_, nir, nir_lower_fp16_casts, nir_lower_fp16_all);
   NIR_PASS(_, nir, nir_lower_alu_to_scalar, NULL, NULL);
   NIR_PASS(_, nir, nir_lower_load_const_to_scalar);
   optimize(nir);
   NIR_PASS(_, nir, nir_opt_algebraic_late);
   NIR_PASS(_, nir, nir_lower_bit_size, lower_alu_bit_size_cb, NULL);
   optimize(nir);

   NIR_PASS(_, nir, nir_opt_move,
            nir_move_const_undef | nir_move_comparisons | nir_move_copies |
            nir_move_alu);
   NIR_PASS(_, nir, nir_convert_from_ssa, true, false);
   NIR_PASS(_, nir, nir_opt_dce);
   nir_index_ssa_defs(nir_shader_get_entrypoint(nir));
   return !ctx.failed;
}
