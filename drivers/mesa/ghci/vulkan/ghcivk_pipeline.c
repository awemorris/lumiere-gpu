/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <math.h>
#include <string.h>

#include "ghcivk_private.h"

#include "compiler/nir/nir.h"
#include "compiler/spirv/nir_spirv.h"
#include "drm-uapi/ghci_drm.h"
#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"
#include "util/format/u_format.h"
#include "util/ralloc.h"
#include "util/u_math.h"
#include "vk_format.h"
#include "vk_graphics_state.h"
#include "vk_pipeline.h"
#include "vk_pipeline_layout.h"

struct ghcivk_compile_ctx {
   const struct vk_pipeline_layout *layout;
   struct ghcivk_pipeline *pipeline;
};

static uint32_t
ghcivk_cb_binding_offset(void *data, unsigned set, unsigned binding)
{
   struct ghcivk_compile_ctx *ctx = data;
   if (!ctx->layout || set >= ctx->layout->set_count ||
       !ctx->layout->set_layouts[set])
      return binding * 16u;

   const struct ghcivk_descriptor_set_layout *sl = container_of(
      ctx->layout->set_layouts[set], struct ghcivk_descriptor_set_layout, vk);
   const struct ghcivk_descriptor_binding *b =
      ghcivk_descriptor_set_layout_find(sl, binding);
   return b ? b->offset_bytes : binding * 16u;
}

static int
ghcivk_cb_dynamic_offset_index(void *data, unsigned set, unsigned binding)
{
   struct ghcivk_compile_ctx *ctx = data;
   if (!ctx->layout || set >= ctx->layout->set_count ||
       !ctx->layout->set_layouts[set])
      return -1;

   const struct ghcivk_descriptor_set_layout *sl = container_of(
      ctx->layout->set_layouts[set], struct ghcivk_descriptor_set_layout, vk);
   const struct ghcivk_descriptor_binding *b =
      ghcivk_descriptor_set_layout_find(sl, binding);
   if (!b || b->dynamic_offset_index < 0)
      return -1;
   return (int)(ctx->layout->dynamic_descriptor_offset[set] +
                (uint32_t)b->dynamic_offset_index);
}

static int
ghcivk_cb_alloc_slot(struct ghcivk_tex_slot_map *slots, uint32_t *count,
                     uint32_t limit, unsigned set, unsigned binding,
                     unsigned array_idx)
{
   for (uint32_t i = 0; i < *count; i++) {
      if (slots[i].set == set && slots[i].binding == binding &&
          slots[i].array_idx == array_idx)
         return (int)i;
   }
   if (*count >= limit)
      return -1;
   uint32_t idx = (*count)++;
   slots[idx] = (struct ghcivk_tex_slot_map) {
      .set = (uint8_t)set,
      .binding = binding,
      .array_idx = array_idx,
   };
   return (int)idx;
}

static int
ghcivk_cb_tex_slot(void *data, unsigned set, unsigned binding,
                   unsigned array_idx)
{
   struct ghcivk_compile_ctx *ctx = data;
   return ghcivk_cb_alloc_slot(ctx->pipeline->tex_slots,
                               &ctx->pipeline->tex_count, GHCIVK_MAX_HW_TEX,
                               set, binding, array_idx);
}

static int
ghcivk_cb_sampler_slot(void *data, unsigned set, unsigned binding,
                       unsigned array_idx)
{
   struct ghcivk_compile_ctx *ctx = data;
   return ghcivk_cb_alloc_slot(ctx->pipeline->samp_slots,
                               &ctx->pipeline->samp_count, GHCIVK_MAX_HW_SAMP,
                               set, binding, array_idx);
}

static void
ghcivk_init_compile_options(struct ghcivk_device *device,
                            struct ghcivk_compile_ctx *ctx,
                            struct gsi1_compile_options *opts)
{
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   uint32_t dev_caps = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t ext_feat = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);
   uint32_t reg_word = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_RESIDENT_WARPS);
   uint32_t max_regs = ghci_bits(reg_word, 23, 16);
   uint32_t pc_bits = ghci_bits(reg_word, 31, 24);
   uint32_t res_warps = reg_word & 0xFFFFu;
   uint32_t num_su = GHCI_DEV_CAP_NUM_SU(dev_caps);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t warps_per_su = (num_su > 0 && res_warps > 0) ? (res_warps / num_su) : 0u;
   uint32_t max_wg_inv = 256u;
   if (warps_per_su > 0)
      max_wg_inv = MIN2(256u, MAX2(32u * warps_per_su, 32u));

   if (max_regs == 0 || max_regs > GSI1_MAX_REGS)
      max_regs = GSI1_MAX_REGS;

   memset(opts, 0, sizeof(*opts));
   opts->max_regs = max_regs;
   /* C-09: Derive unit_lanes from RESIDENT_WARPS / NUM_SU on GHCI 1.0 only;
    * GHCI 1.1 never pads compute workgroups. */
   opts->unit_lanes = is_v11 ? 0u : (warps_per_su * 32u);
   opts->pc_bits = pc_bits;
   opts->binding_offset = ghcivk_cb_binding_offset;
   opts->binding_offset_data = ctx;
   opts->set_base_const_bytes = GHCIVK_MAX_PUSH_BYTES;
   opts->dynamic_offset_const_bytes =
      GHCIVK_MAX_PUSH_BYTES + GHCIVK_MAX_SETS * 8u;
   opts->dispatch_base_const_bytes = is_v11 ? 0u : GHCIVK_DISPATCH_BASE_BYTES;
   opts->dynamic_offset_index = ghcivk_cb_dynamic_offset_index;
   opts->tex_slot = ghcivk_cb_tex_slot;
   opts->sampler_slot = ghcivk_cb_sampler_slot;
   opts->slot_data = ctx;
   opts->has_subgroup = (ext_feat & GHCI_EXT_FEAT_SUBGROUP) != 0;
   opts->has_msaa = (dev_caps & GHCI_DEV_CAP_MSAA) != 0;
   /* All GHCI shader units include the hardware transcendental unit (XU). */
   opts->no_transcendental = false;
   opts->is_v11 = is_v11;
   opts->has_storage_8bit = (cap2 & GHCI_CAP2_STORAGE_8BIT) != 0;
   opts->has_storage_16bit = (cap2 & GHCI_CAP2_STORAGE_16BIT) != 0;
   opts->has_int8 = (cap2 & GHCI_CAP2_SHADER_INT8) != 0;
   opts->has_int64_atomic = (cap2 & GHCI_CAP2_SHADER_INT64_ATOMIC) != 0;
   opts->has_int_dot_product = (cap2 & GHCI_CAP2_SHADER_INT_DOT_PRODUCT) != 0;
   opts->has_vmm = (cap2 & GHCI_CAP2_VULKAN_MEMORY_MODEL) != 0;
   opts->has_multiview = (cap2 & GHCI_CAP2_MULTIVIEW) != 0;
   opts->has_zero_init_wg_mem =
      (cap2 & GHCI_CAP2_ZERO_INIT_WORKGROUP_MEM) != 0;
   opts->has_fp16 = (dev_caps & GHCI_DEV_CAP_FP16) != 0;
   opts->has_load_exec = (cap2 & GHCI_CAP2_LOAD_EXEC) != 0;
   opts->max_wg_invocations = max_wg_inv;
}

static VkResult
ghcivk_compile_stage(struct ghcivk_device *device,
                     VkPipelineCreateFlags2KHR pipeline_flags,
                     const VkPipelineShaderStageCreateInfo *stage_info,
                     const struct gsi1_compile_options *opts,
                     struct gsi1_binary *out_bin)
{
   struct spirv_to_nir_options spirv_opts;
   gsi1_spirv_options(&spirv_opts);

   void *mem_ctx = ralloc_context(NULL);
   if (!mem_ctx)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   nir_shader *nir = NULL;
   VkResult res = vk_pipeline_shader_stage_to_nir(
      &device->vk, pipeline_flags, stage_info, &spirv_opts,
      gsi1_nir_options_ex(opts->has_int_dot_product), mem_ctx, &nir);
   if (res != VK_SUCCESS) {
      ralloc_free(mem_ctx);
      return res;
   }

   if (!gsi1_lower_nir(nir, opts)) {
      ralloc_free(mem_ctx);
      return vk_error(device, VK_ERROR_INITIALIZATION_FAILED);
   }

   char *err = NULL;
   if (!gsi1_compile(nir, opts, out_bin, &err)) {
      vk_loge(VK_LOG_OBJS(&device->vk), "gsi1_compile failed: %s",
              err ? err : "unknown error");
      free(err);
      ralloc_free(mem_ctx);
      return vk_error(device, VK_ERROR_INITIALIZATION_FAILED);
   }

   ralloc_free(mem_ctx);
   return VK_SUCCESS;
}

static uint32_t
ghcivk_hw_topology(VkPrimitiveTopology topo, bool is_v11, bool *is_fan)
{
   *is_fan = false;
   switch (topo) {
   case VK_PRIMITIVE_TOPOLOGY_POINT_LIST:
      return 0;
   case VK_PRIMITIVE_TOPOLOGY_LINE_LIST:
      return 1;
   case VK_PRIMITIVE_TOPOLOGY_LINE_STRIP:
      return 2;
   case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST:
      return 3;
   case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP:
      return 4;
   case VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN:
      if (is_v11)
         return GHCI_TOPOLOGY_TRIANGLE_FAN;
      *is_fan = true;
      return 3;
   case VK_PRIMITIVE_TOPOLOGY_PATCH_LIST:
      return 7;
   default:
      return 3;
   }
}

uint32_t
ghcivk_encode_blend_attachment(const struct vk_color_blend_attachment_state *a)
{
   uint32_t v = 0;
   if (a->blend_enable)
      v |= 1u << 0;
   v |= ((uint32_t)a->src_color_blend_factor & 0x1Fu) << 1;
   v |= ((uint32_t)a->dst_color_blend_factor & 0x1Fu) << 6;
   v |= ((uint32_t)a->color_blend_op & 0x7u) << 11;
   v |= ((uint32_t)a->src_alpha_blend_factor & 0x1Fu) << 14;
   v |= ((uint32_t)a->dst_alpha_blend_factor & 0x1Fu) << 19;
   v |= ((uint32_t)a->alpha_blend_op & 0x7u) << 24;
   v |= ((uint32_t)a->write_mask & 0xFu) << 27;
   return v;
}

static uint32_t
ghcivk_encode_depth_stencil(const struct vk_depth_stencil_state *ds, bool is_v11)
{
   uint32_t v = 0;
   if (ds->depth.test_enable)
      v |= 1u << 0;
   /* ATG1 erratum (§8.2): depth_write_enable must be 0 when depth_test_enable == 0. */
   if (ds->depth.write_enable && (is_v11 || ds->depth.test_enable))
      v |= 1u << 1;
   v |= ((uint32_t)ds->depth.compare_op & 0x7u) << 2;
   if (ds->stencil.test_enable)
      v |= 1u << 5;
   v |= ((uint32_t)ds->stencil.front.op.fail & 0x7u) << 6;
   v |= ((uint32_t)ds->stencil.front.op.pass & 0x7u) << 9;
   v |= ((uint32_t)ds->stencil.front.op.depth_fail & 0x7u) << 12;
   v |= ((uint32_t)ds->stencil.front.op.compare & 0x7u) << 15;
   v |= ((uint32_t)ds->stencil.back.op.fail & 0x7u) << 18;
   v |= ((uint32_t)ds->stencil.back.op.pass & 0x7u) << 21;
   v |= ((uint32_t)ds->stencil.back.op.depth_fail & 0x7u) << 24;
   v |= ((uint32_t)ds->stencil.back.op.compare & 0x7u) << 27;
   v |= 1u << 30; /* separate back stencil enable */
   return v;
}

static VkResult
ghcivk_create_graphics_pipeline(struct ghcivk_device *device,
                                const VkGraphicsPipelineCreateInfo *pCreateInfo,
                                const VkAllocationCallbacks *pAllocator,
                                VkPipeline *pPipeline)
{
   struct ghcivk_pipeline *pipeline =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*pipeline),
                       VK_OBJECT_TYPE_PIPELINE);
   if (!pipeline)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   pipeline->bind_point = VK_PIPELINE_BIND_POINT_GRAPHICS;

   struct vk_graphics_pipeline_all_state all = {0};
   struct vk_graphics_pipeline_state state = {0};
   VkResult res = vk_graphics_pipeline_state_fill(
      &device->vk, &state, pCreateInfo, NULL, NULL, 0, &all, NULL, 0, NULL);
   if (res != VK_SUCCESS) {
      vk_object_free(&device->vk, pAllocator, pipeline);
      return res;
   }

   BITSET_COPY(pipeline->dynamic, state.dynamic);
   if (state.vp)
      pipeline->vp = *state.vp;
   if (state.rs)
      pipeline->rs = *state.rs;
   else
      pipeline->rs.line.width = 1.0f;
   const bool has_non_solid =
      (ghci_dev_cap2(&ghcivk_device_physical(device)->dev) &
       GHCI_CAP2_FILL_MODE_NON_SOLID) != 0;
   if (pipeline->rs.polygon_mode != VK_POLYGON_MODE_FILL &&
       (!has_non_solid ||
        (pipeline->rs.polygon_mode != VK_POLYGON_MODE_LINE &&
         pipeline->rs.polygon_mode != VK_POLYGON_MODE_POINT))) {
      vk_object_free(&device->vk, pAllocator, pipeline);
      return vk_error(device, VK_ERROR_FEATURE_NOT_PRESENT);
   }
   if (state.ds)
      pipeline->ds = *state.ds;
   if (state.cb)
      pipeline->cb = *state.cb;
   else {
      pipeline->cb.attachment_count = 1;
      pipeline->cb.attachments[0].write_mask = 0xFu;
   }

   VK_FROM_HANDLE(vk_pipeline_layout, layout, pCreateInfo->layout);
   if (layout) {
      for (uint32_t s = 0; s < MIN2(layout->set_count, GHCIVK_MAX_SETS); s++)
         pipeline->dynamic_offset_base[s] = layout->dynamic_descriptor_offset[s];
   }

   struct ghcivk_compile_ctx ctx = {
      .layout = layout,
      .pipeline = pipeline,
   };
   struct gsi1_compile_options opts;
   ghcivk_init_compile_options(device, &ctx, &opts);

   if (state.vi) {
      for (uint32_t loc = 0; loc < 16; loc++) {
         if (!(state.vi->attributes_valid & BITFIELD_BIT(loc)))
            continue;
         const struct vk_vertex_attribute_state *a = &state.vi->attributes[loc];
         const struct vk_vertex_binding_state *b =
            &state.vi->bindings[a->binding];
         enum pipe_format pf = vk_format_to_pipe_format(a->format);
         opts.attribute_components[loc] =
            (uint8_t)MAX2(util_format_get_nr_components(pf), 1);

         uint32_t rate = b->input_rate
                            ? GHCI_VERTEX_INPUT_RATE_INSTANCE
                            : GHCI_VERTEX_INPUT_RATE_VERTEX;
         pipeline->pso.attributes[loc] =
            GHCI_VERTEX_ATTR_PACK(ghcivk_vk_to_ghci_format(a->format),
                                  a->binding, rate, a->offset);
      }

      uint32_t strides_dw = 0;
      for (uint32_t b = 0; b < 16; b++) {
         if (!(state.vi->bindings_valid & BITFIELD_BIT(b)))
            continue;
         uint16_t stride = state.vi->bindings[b].stride;
         pipeline->vi_strides[b] = stride;
         if (b < 4)
            strides_dw |= ((uint32_t)MIN2(stride, 255u)) << (b * 8u);
      }
      pipeline->pso.vertex_strides = strides_dw;
   }

   const VkPipelineShaderStageCreateInfo *vs_stage = NULL;
   const VkPipelineShaderStageCreateInfo *fs_stage = NULL;
   for (uint32_t i = 0; i < pCreateInfo->stageCount; i++) {
      if (pCreateInfo->pStages[i].stage == VK_SHADER_STAGE_VERTEX_BIT)
         vs_stage = &pCreateInfo->pStages[i];
      else if (pCreateInfo->pStages[i].stage == VK_SHADER_STAGE_FRAGMENT_BIT)
         fs_stage = &pCreateInfo->pStages[i];
   }

   VkPipelineCreateFlags2KHR flags2 =
      vk_graphics_pipeline_create_flags(pCreateInfo);

   struct gsi1_binary vs_bin = {0};
   struct gsi1_binary fs_bin = {0};
   if (vs_stage) {
      res = ghcivk_compile_stage(device, flags2, vs_stage, &opts, &vs_bin);
      if (res != VK_SUCCESS)
         goto fail;
   }
   if (fs_stage) {
      res = ghcivk_compile_stage(device, flags2, fs_stage, &opts, &fs_bin);
      if (res != VK_SUCCESS)
         goto fail;
   }

   /* M-07 (§8.2 / §12.11): Supply the null fragment program whenever no FS
    * stage is given and rasterizer discard is off or dynamic. */
   bool need_null_fs =
      !fs_stage &&
      (!pipeline->rs.rasterizer_discard_enable ||
       BITSET_TEST(pipeline->dynamic,
                   MESA_VK_DYNAMIC_RS_RASTERIZER_DISCARD_ENABLE));
   uint64_t null_fs_code[GSI1_NULL_FS_INSTR_COUNT];
   if (need_null_fs)
      gsi1_encode_null_fs(null_fs_code);

   uint32_t pso_bytes = sizeof(GhciPipelineState);
   uint32_t vs_bytes = vs_bin.info.instr_count * sizeof(uint64_t);
   uint32_t fs_bytes = fs_stage
                          ? (fs_bin.info.instr_count * sizeof(uint64_t))
                          : (need_null_fs ? sizeof(null_fs_code) : 0u);
   uint32_t vs_off = align(pso_bytes, 64u);
   uint32_t fs_off = align(vs_off + vs_bytes, 64u);
   uint32_t total_bytes = fs_off + fs_bytes;

   res = ghcivk_priv_bo_create(
      device, total_bytes, 0,
      DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_EXEC, true, &pipeline->bo);
   if (res != VK_SUCCESS)
      goto fail;
   p_atomic_inc(&device->pipeline_gen);

   pipeline->pso_va = pipeline->bo.gpu_va;
   pipeline->pso.vs_code_va = vs_bytes ? (pipeline->bo.gpu_va + vs_off) : 0;
   pipeline->pso.fs_code_va = fs_bytes ? (pipeline->bo.gpu_va + fs_off) : 0;

   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);

   VkPrimitiveTopology topo = state.ia
                                 ? (VkPrimitiveTopology)state.ia->primitive_topology
                                 : VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
   pipeline->topology = topo;
   uint32_t hw_topo =
      ghcivk_hw_topology(topo, is_v11, &pipeline->is_triangle_fan);

   uint32_t pso_flags = hw_topo & 0x7u;
   if (state.ia && state.ia->primitive_restart_enable)
      pso_flags |= 1u << 3;
   if (pipeline->rs.depth_clamp_enable)
      pso_flags |= 1u << 4;
   if (pipeline->cb.logic_op_enable)
      pso_flags |= 1u << 5;
   pso_flags |= ((uint32_t)pipeline->cb.logic_op & 0xFu) << 6;
   if (state.ms) {
      if (state.ms->alpha_to_coverage_enable)
         pso_flags |= 1u << 10;
      if (state.ms->sample_shading_enable)
         pso_flags |= 1u << 11;
      pso_flags |= ((uint32_t)state.ms->sample_mask & 0xFu) << 12;
   } else {
      pso_flags |= 0xFu << 12;
   }
   pipeline->pso.flags = pso_flags;

   float clamped_lw = pipeline->rs.line.width;
   if (!(clamped_lw >= 1.0f))
      clamped_lw = 1.0f;
   else if (clamped_lw > 15.9375f)
      clamped_lw = 15.9375f;
   int lw_fx = (int)roundf(clamped_lw * 16.0f);
   uint32_t poly_mode = 0u;
   if (pipeline->rs.polygon_mode == VK_POLYGON_MODE_LINE)
      poly_mode = 1u;
   else if (pipeline->rs.polygon_mode == VK_POLYGON_MODE_POINT)
      poly_mode = 2u;
   uint32_t raster_state = ((uint32_t)pipeline->rs.cull_mode & 0x3u);
   if (pipeline->rs.front_face == VK_FRONT_FACE_CLOCKWISE)
      raster_state |= 1u << 2;
   raster_state |= (poly_mode & 0x3u) << 3;
   if (pipeline->rs.depth_bias.enable)
      raster_state |= 1u << 5;
   raster_state |= ((uint32_t)CLAMP(lw_fx, 16, 255) & 0xFFu) << 6;
   if (pipeline->rs.rasterizer_discard_enable)
      raster_state |= 1u << 14;
   pipeline->pso.raster_state = raster_state;

   pipeline->pso.depth_stencil_state =
      ghcivk_encode_depth_stencil(&pipeline->ds, is_v11);

   if (pipeline->cb.attachment_count > 0)
      pipeline->pso.blend_state =
         ghcivk_encode_blend_attachment(&pipeline->cb.attachments[0]);
   else
      pipeline->pso.blend_state = 0xFu << 27;

   uint32_t vs_regs = vs_bin.info.used_regs ? CLAMP(vs_bin.info.used_regs, 1u, 63u) : 1u;
   uint32_t min_fs_regs = fs_bin.info.fs_centroid ? 10u : 7u;
   uint32_t fs_regs = CLAMP(MAX2(fs_bin.info.used_regs, min_fs_regs),
                            min_fs_regs, 63u);
   uint32_t varyings = MIN2(vs_bin.info.varying_count, 16u);
   pipeline->pso.shader_resource_limits =
      (vs_regs & 0xFFu) | ((fs_regs & 0xFFu) << 8) | ((varyings & 0xFFu) << 24);

   uint32_t lds_flags = 0;
   if (fs_bin.info.fs_centroid)
      lds_flags |= 1u << 16;
   if (fs_bin.info.fs_depth_export)
      lds_flags |= 1u << 17;
   if (fs_bin.info.fs_discard)
      lds_flags |= 1u << 18;
   if (is_v11) {
      if (fs_bin.info.fs_side_effects)
         lds_flags |= GHCI_PSO_FLAG_FS_SIDE_EFFECTS;
      if (fs_bin.info.fs_force_early_tests)
         lds_flags |= GHCI_PSO_FLAG_FS_FORCE_EARLY_TESTS;
   }
   pipeline->pso.compute_lds_and_flags = lds_flags;

   uint8_t *dst = pipeline->bo.bo.map;
   memset(dst, 0, total_bytes);
   memcpy(dst, &pipeline->pso, sizeof(pipeline->pso));
   if (vs_bytes)
      memcpy(dst + vs_off, vs_bin.code, vs_bytes);
   if (fs_stage && fs_bytes)
      memcpy(dst + fs_off, fs_bin.code, fs_bytes);
   else if (need_null_fs)
      memcpy(dst + fs_off, null_fs_code, sizeof(null_fs_code));

   gsi1_binary_finish(&vs_bin);
   gsi1_binary_finish(&fs_bin);

   *pPipeline = ghcivk_pipeline_to_handle(pipeline);
   return VK_SUCCESS;

fail:
   if (pipeline->bo.gpu_va)
      ghcivk_priv_bo_destroy(device, &pipeline->bo);
   gsi1_binary_finish(&vs_bin);
   gsi1_binary_finish(&fs_bin);
   vk_object_free(&device->vk, pAllocator, pipeline);
   return res;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateGraphicsPipelines(
   VkDevice _device, VkPipelineCache pipelineCache, uint32_t createInfoCount,
   const VkGraphicsPipelineCreateInfo *pCreateInfos,
   const VkAllocationCallbacks *pAllocator, VkPipeline *pPipelines)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VkResult result = VK_SUCCESS;

   for (uint32_t i = 0; i < createInfoCount; i++) {
      VkResult res = ghcivk_create_graphics_pipeline(
         device, &pCreateInfos[i], pAllocator, &pPipelines[i]);
      if (res != VK_SUCCESS) {
         pPipelines[i] = VK_NULL_HANDLE;
         if (result == VK_SUCCESS)
            result = res;
      }
   }

   return result;
}

static VkResult
ghcivk_create_compute_pipeline(struct ghcivk_device *device,
                               const VkComputePipelineCreateInfo *pCreateInfo,
                               const VkAllocationCallbacks *pAllocator,
                               VkPipeline *pPipeline)
{
   struct ghcivk_pipeline *pipeline =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*pipeline),
                       VK_OBJECT_TYPE_PIPELINE);
   if (!pipeline)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   pipeline->bind_point = VK_PIPELINE_BIND_POINT_COMPUTE;

   VK_FROM_HANDLE(vk_pipeline_layout, layout, pCreateInfo->layout);
   if (layout) {
      for (uint32_t s = 0; s < MIN2(layout->set_count, GHCIVK_MAX_SETS); s++)
         pipeline->dynamic_offset_base[s] = layout->dynamic_descriptor_offset[s];
   }

   struct ghcivk_compile_ctx ctx = {
      .layout = layout,
      .pipeline = pipeline,
   };
   struct gsi1_compile_options opts;
   ghcivk_init_compile_options(device, &ctx, &opts);

   struct gsi1_binary cs_bin = {0};
   VkResult res = ghcivk_compile_stage(
      device, vk_compute_pipeline_create_flags(pCreateInfo),
      &pCreateInfo->stage, &opts, &cs_bin);
   if (res != VK_SUCCESS) {
      vk_object_free(&device->vk, pAllocator, pipeline);
      return res;
   }

   uint32_t lds_bytes = cs_bin.info.lds_bytes
                             ? util_next_power_of_two(cs_bin.info.lds_bytes)
                             : 0u;
   uint32_t feature = ghci_dev_caps(&ghcivk_device_physical(device)->dev,
                                    GHCI_CAPS_WORD_EXT_CAP_FEATURE);
   uint32_t lds_kb = GHCI_EXT_FEAT_LDS_KB(feature);
   uint32_t max_lds = lds_kb * 1024u;
   if (lds_bytes > max_lds || lds_bytes > 0xFFFFu) {
      gsi1_binary_finish(&cs_bin);
      vk_object_free(&device->vk, pAllocator, pipeline);
      return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
   }

   uint16_t *hw_sz = cs_bin.info.hardware_size[0] ? cs_bin.info.hardware_size
                                                 : cs_bin.info.local_size;
   if (hw_sz[0] > 0x3FFu || hw_sz[1] > 0x3FFu || hw_sz[2] > 0x3FFu) {
      gsi1_binary_finish(&cs_bin);
      vk_object_free(&device->vk, pAllocator, pipeline);
      return vk_error(device, VK_ERROR_INITIALIZATION_FAILED);
   }

   uint32_t cs_off = align(sizeof(GhciPipelineState), 64u);
   uint32_t cs_bytes = cs_bin.info.instr_count * sizeof(uint64_t);
   uint32_t total_bytes = cs_off + cs_bytes;

   res = ghcivk_priv_bo_create(
      device, total_bytes, 0,
      DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_EXEC, true, &pipeline->bo);
   if (res != VK_SUCCESS) {
      gsi1_binary_finish(&cs_bin);
      vk_object_free(&device->vk, pAllocator, pipeline);
      return res;
   }
   p_atomic_inc(&device->pipeline_gen);

   pipeline->pso_va = pipeline->bo.gpu_va;
   pipeline->pso.cs_code_va = cs_bytes ? (pipeline->bo.gpu_va + cs_off) : 0;

   uint32_t cs_regs = cs_bin.info.used_regs ? CLAMP(cs_bin.info.used_regs, 1u, 63u) : 1u;
   pipeline->pso.shader_resource_limits = (cs_regs & 0xFFu) << 16;
   pipeline->pso.compute_local_size =
      ((uint32_t)MAX2(hw_sz[0], 1u) & 0x3FFu) |
      (((uint32_t)MAX2(hw_sz[1], 1u) & 0x3FFu) << 10) |
      (((uint32_t)MAX2(hw_sz[2], 1u) & 0x3FFu) << 20);
   pipeline->pso.compute_lds_and_flags = lds_bytes & 0xFFFFu;

   uint8_t *dst = pipeline->bo.bo.map;
   memset(dst, 0, total_bytes);
   memcpy(dst, &pipeline->pso, sizeof(pipeline->pso));
   if (cs_bytes)
      memcpy(dst + cs_off, cs_bin.code, cs_bytes);

   gsi1_binary_finish(&cs_bin);

   *pPipeline = ghcivk_pipeline_to_handle(pipeline);
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateComputePipelines(
   VkDevice _device, VkPipelineCache pipelineCache, uint32_t createInfoCount,
   const VkComputePipelineCreateInfo *pCreateInfos,
   const VkAllocationCallbacks *pAllocator, VkPipeline *pPipelines)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VkResult result = VK_SUCCESS;

   for (uint32_t i = 0; i < createInfoCount; i++) {
      VkResult res = ghcivk_create_compute_pipeline(
         device, &pCreateInfos[i], pAllocator, &pPipelines[i]);
      if (res != VK_SUCCESS) {
         pPipelines[i] = VK_NULL_HANDLE;
         if (result == VK_SUCCESS)
            result = res;
      }
   }

   return result;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyPipeline(VkDevice _device, VkPipeline _pipeline,
                       const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_pipeline, pipeline, _pipeline);

   if (!pipeline)
      return;

   ghcivk_priv_bo_destroy(device, &pipeline->bo);
   vk_object_free(&device->vk, pAllocator, pipeline);
}
