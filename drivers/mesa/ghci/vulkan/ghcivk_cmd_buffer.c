/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ghcivk_private.h"

#include "drm-uapi/ghci_drm.h"
#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"
#include "util/format/u_format.h"
#include "util/u_math.h"
#include "vk_buffer.h"
#include "vk_command_buffer.h"
#include "vk_command_pool.h"
#include "vk_common_entrypoints.h"
#include "vk_format.h"
#include "vk_util.h"
#include "vk_ycbcr_conversion.h"

#define GHCIVK_CHUNK_DWORDS  16384u
#define GHCIVK_UPLOAD_BO_SZ  65536u

void
ghcivk_cmd_buffer_add_bo(struct ghcivk_cmd_buffer *cmd, uint32_t handle,
                         uint32_t flags)
{
   if (!handle)
      return;

   util_dynarray_foreach(&cmd->bos, struct drm_ghci_submit_bo, bo) {
      if (bo->handle == handle) {
         bo->flags |= flags;
         return;
      }
   }

   struct drm_ghci_submit_bo entry = {
      .handle = handle,
      .flags = flags,
   };
   util_dynarray_append(&cmd->bos, entry);
}

static VkResult
ghcivk_cmd_alloc_upload(struct ghcivk_cmd_buffer *cmd, uint64_t size,
                        uint64_t align_bytes, void **cpu_out, uint64_t *va_out)
{
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   uint64_t al = MAX2(align_bytes, 64u);
   struct ghcivk_cmd_upload_bo *ubo = NULL;

   if (!list_is_empty(&cmd->upload_bos)) {
      struct ghcivk_cmd_upload_bo *tail = list_last_entry(
         &cmd->upload_bos, struct ghcivk_cmd_upload_bo, link);
      uint64_t off = align64(tail->used, al);
      if (off + size <= tail->bo.bo.size)
         ubo = tail;
   }

   if (!ubo) {
      uint64_t alloc_sz = align64(MAX2(size, GHCIVK_UPLOAD_BO_SZ), 4096u);
      ubo = calloc(1, sizeof(*ubo));
      if (!ubo)
         return vk_command_buffer_set_error(&cmd->vk,
                                            VK_ERROR_OUT_OF_HOST_MEMORY);

      VkResult res = ghcivk_priv_bo_create(
         device, alloc_sz, 0,
         DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_WRITE, true, &ubo->bo);
      if (res != VK_SUCCESS) {
         free(ubo);
         return vk_command_buffer_set_error(&cmd->vk, res);
      }
      list_addtail(&ubo->link, &cmd->upload_bos);
   }

   uint64_t off = align64(ubo->used, al);
   ubo->used = off + size;
   ghcivk_cmd_buffer_add_bo(cmd, ubo->bo.bo.handle, DRM_GHCI_SUBMIT_BO_READ);

   if (cpu_out)
      *cpu_out = (uint8_t *)ubo->bo.bo.map + off;
   if (va_out)
      *va_out = ubo->bo.gpu_va + off;
   return VK_SUCCESS;
}

static struct ghcivk_cmd_chunk *
ghcivk_cmd_new_chunk(struct ghcivk_cmd_buffer *cmd, uint32_t min_dwords)
{
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   uint32_t default_cap = GHCIVK_CHUNK_DWORDS;
   /* M-35: On inline-submit devices, keep chunk size within kernel's
    * max_chunk_dwords so even small ring_kib configurations never fail. */
   if (!device->use_secondary_ring && pdev->dev.info.max_chunk_dwords > 0)
      default_cap = MIN2(default_cap, pdev->dev.info.max_chunk_dwords);
   uint32_t cap = MAX2(min_dwords, default_cap);
   bool split_outside_rp =
      util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) > 0 &&
      !cmd->in_render_pass && !cmd->has_active_query;
   struct ghcivk_cmd_chunk chunk = {
      .cap_dwords = cap,
      .ends_in_render_pass = cmd->in_render_pass,
      .ends_in_query = cmd->has_active_query,
   };

   if (device->is_mmu) {
      void *cpu = NULL;
      uint64_t va = 0;
      if (ghcivk_cmd_alloc_upload(cmd, (uint64_t)cap * 4u, 64u, &cpu, &va) !=
          VK_SUCCESS)
         return NULL;
      chunk.cpu = cpu;
      chunk.gpu_va = va;
   } else {
      chunk.cpu = calloc(cap, sizeof(uint32_t));
      if (!chunk.cpu) {
         vk_command_buffer_set_error(&cmd->vk, VK_ERROR_OUT_OF_HOST_MEMORY);
         return NULL;
      }
      chunk.gpu_va = (uint64_t)(uintptr_t)chunk.cpu;
   }

   util_dynarray_append(&cmd->chunks, chunk);
   if (split_outside_rp) {
      /* M-35 / M-19 / N-M1: If ghcivk_queue_submit() splits across this chunk
       * boundary, kernel CMD_BIND_SESSION resets all HW state. Mark ONLY
       * dynamic states actually set by the app (dyn->set, filtered by
       * pipeline->dynamic on flush) dirty so static pipeline state is NEVER
       * clobbered with defaults (N-M1). */
      if (cmd->gfx.pipeline)
         cmd->reemit_gfx_pso = true;
      if (cmd->compute.pipeline)
         cmd->reemit_cs_pso = true;
      cmd->reemit_vb_ib = true;
      cmd->gfx.desc_dirty = true;
      cmd->compute.desc_dirty = true;
      cmd->push_dirty = true;
      cmd->disp_base_loaded = false;
      cmd->needs_icache_inval = true;
      cmd->needs_l1d_inval = true;
      BITSET_OR(cmd->vk.dynamic_graphics_state.dirty,
                cmd->vk.dynamic_graphics_state.dirty,
                cmd->vk.dynamic_graphics_state.set);
   }
   return util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
}

/*
 * N-M2: Reserve room for an entire atomic work item (state re-emit + flush +
 * work packet) BEFORE flushing so chunk switches happen prior to state
 * emission rather than mid-flush or right before CMD_DISPATCH / CMD_BEGIN_QUERY.
 */
static void
ghcivk_cmd_reserve_space(struct ghcivk_cmd_buffer *cmd, uint32_t max_dwords)
{
   if (cmd->vk.record_result != VK_SUCCESS ||
       cmd->in_render_pass || cmd->has_active_query)
      return;
   if (util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) == 0)
      return;

   struct ghcivk_cmd_chunk *cur =
      util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
   if (cmd->seal_chunk ||
       (cur->dwords > 0 && cur->dwords + max_dwords > cur->cap_dwords)) {
      cmd->seal_chunk = false;
      (void)ghcivk_cmd_new_chunk(cmd, max_dwords);
   }
}

static void
ghcivk_cmd_emit_dwords(struct ghcivk_cmd_buffer *cmd, const uint32_t *dwords,
                       uint32_t count)
{
   if (cmd->vk.record_result != VK_SUCCESS)
      return;

   struct ghcivk_cmd_chunk *chunk = NULL;
   if (!cmd->seal_chunk &&
       util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) > 0) {
      struct ghcivk_cmd_chunk *cur =
         util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
      if (cur->dwords + count <= cur->cap_dwords)
         chunk = cur;
   }
   cmd->seal_chunk = false;

   if (!chunk) {
      chunk = ghcivk_cmd_new_chunk(cmd, count);
      if (!chunk)
         return;
   }

   memcpy(chunk->cpu + chunk->dwords, dwords, count * sizeof(uint32_t));
   chunk->dwords += count;
   chunk->ends_in_render_pass = cmd->in_render_pass;
   chunk->ends_in_query = cmd->has_active_query;
}

static void
ghcivk_cmd_emit_pkt(struct ghcivk_cmd_buffer *cmd, const void *pkt,
                    uint32_t dwords)
{
   ghcivk_cmd_emit_dwords(cmd, (const uint32_t *)pkt, dwords);
}

static void
ghcivk_cmd_reset_storage(struct ghcivk_cmd_buffer *cmd)
{
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);

   if (!device->is_mmu) {
      util_dynarray_foreach(&cmd->chunks, struct ghcivk_cmd_chunk, chunk)
         free(chunk->cpu);
   }
   util_dynarray_clear(&cmd->chunks);
   util_dynarray_clear(&cmd->bos);
   util_dynarray_clear(&cmd->sec_clears);

   list_for_each_entry_safe(struct ghcivk_cmd_upload_bo, ubo, &cmd->upload_bos,
                            link) {
      list_del(&ubo->link);
      ghcivk_priv_bo_destroy(device, &ubo->bo);
      free(ubo);
   }

   memset(&cmd->gfx, 0, sizeof(cmd->gfx));
   memset(&cmd->compute, 0, sizeof(cmd->compute));
   cmd->has_prev_gfx_pipeline = false;
   BITSET_ZERO(cmd->prev_gfx_dynamic);
   memset(cmd->push_constants, 0, sizeof(cmd->push_constants));
   cmd->push_dirty = false;
   cmd->last_bind_point = 0;
   cmd->seal_chunk = false;
   cmd->needs_icache_inval = false;
   cmd->needs_l1d_inval = false;
   cmd->has_active_query = false;
   cmd->active_query_flags = 0;
   cmd->active_query_type = 0;
   cmd->disp_base_loaded = false;
   cmd->disp_base_nonzero = false;
   cmd->rp_skipped = false;
   cmd->reemit_gfx_pso = false;
   cmd->reemit_cs_pso = false;
   cmd->reemit_vb_ib = false;
   memset(&cmd->vi_state, 0, sizeof(cmd->vi_state));
   cmd->in_render_pass = false;
   memset(&cmd->rp, 0, sizeof(cmd->rp));
   memset(&cmd->index_buf, 0, sizeof(cmd->index_buf));
   memset(cmd->vb_state, 0, sizeof(cmd->vb_state));
}

static VkResult
ghcivk_cmd_create(struct vk_command_pool *pool, VkCommandBufferLevel level,
                  struct vk_command_buffer **cmd_out)
{
   struct ghcivk_device *device =
      container_of(pool->base.device, struct ghcivk_device, vk);

   struct ghcivk_cmd_buffer *cmd = vk_zalloc2(
      &device->vk.alloc, &pool->alloc, sizeof(*cmd), 8,
      VK_SYSTEM_ALLOCATION_SCOPE_OBJECT);
   if (!cmd)
      return vk_error(pool, VK_ERROR_OUT_OF_HOST_MEMORY);

   VkResult res = vk_command_buffer_init(pool, &cmd->vk,
                                         &ghcivk_cmd_buffer_ops, level);
   if (res != VK_SUCCESS) {
      vk_free2(&device->vk.alloc, &pool->alloc, cmd);
      return res;
   }

   cmd->chunks = UTIL_DYNARRAY_INIT;
   cmd->bos = UTIL_DYNARRAY_INIT;
   cmd->sec_clears = UTIL_DYNARRAY_INIT;
   list_inithead(&cmd->upload_bos);

   *cmd_out = &cmd->vk;
   return VK_SUCCESS;
}

static void
ghcivk_cmd_reset(struct vk_command_buffer *vk_cmd,
                 VkCommandBufferResetFlags flags)
{
   struct ghcivk_cmd_buffer *cmd =
      container_of(vk_cmd, struct ghcivk_cmd_buffer, vk);
   ghcivk_cmd_reset_storage(cmd);
   vk_command_buffer_reset(vk_cmd);
}

static void
ghcivk_cmd_destroy(struct vk_command_buffer *vk_cmd)
{
   struct ghcivk_cmd_buffer *cmd =
      container_of(vk_cmd, struct ghcivk_cmd_buffer, vk);
   struct ghcivk_device *device =
      container_of(vk_cmd->base.device, struct ghcivk_device, vk);

   ghcivk_cmd_reset_storage(cmd);
   util_dynarray_fini(&cmd->chunks);
   util_dynarray_fini(&cmd->bos);
   util_dynarray_fini(&cmd->sec_clears);
   vk_command_buffer_finish(&cmd->vk);
   vk_free2(&device->vk.alloc, &vk_cmd->pool->alloc, cmd);
}

const struct vk_command_buffer_ops ghcivk_cmd_buffer_ops = {
   .create = ghcivk_cmd_create,
   .reset = ghcivk_cmd_reset,
   .destroy = ghcivk_cmd_destroy,
};

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateCommandPool(VkDevice _device,
                         const VkCommandPoolCreateInfo *pCreateInfo,
                         const VkAllocationCallbacks *pAllocator,
                         VkCommandPool *pCommandPool)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   struct ghcivk_cmd_pool *pool =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*pool),
                       VK_OBJECT_TYPE_COMMAND_POOL);
   if (!pool)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   VkResult res = vk_command_pool_init(&device->vk, &pool->vk, pCreateInfo,
                                       pAllocator);
   if (res != VK_SUCCESS) {
      vk_object_free(&device->vk, pAllocator, pool);
      return res;
   }

   *pCommandPool = ghcivk_cmd_pool_to_handle(pool);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyCommandPool(VkDevice _device, VkCommandPool _pool,
                          const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_cmd_pool, pool, _pool);

   if (!pool)
      return;

   vk_command_pool_finish(&pool->vk);
   vk_object_free(&device->vk, pAllocator, pool);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_ResetCommandPool(VkDevice _device, VkCommandPool commandPool,
                        VkCommandPoolResetFlags flags)
{
   return vk_common_ResetCommandPool(_device, commandPool, flags);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_TrimCommandPool(VkDevice _device, VkCommandPool _pool,
                       VkCommandPoolTrimFlags flags)
{
   VK_FROM_HANDLE(ghcivk_cmd_pool, pool, _pool);
   vk_command_pool_trim(&pool->vk, flags);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_BeginCommandBuffer(VkCommandBuffer commandBuffer,
                          const VkCommandBufferBeginInfo *pBeginInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   ghcivk_cmd_reset_storage(cmd);
   vk_command_buffer_begin(&cmd->vk, pBeginInfo);
   /* M-09: Invalidate I$ and L1D/T$/Descriptor (+L2 on GHCI 1.1 UMA+L2)
    * once before first GPU work in each primary CB so reused shader VAs and
    * host-written buffers are always visible without requiring an app barrier. */
   if (cmd->vk.level == VK_COMMAND_BUFFER_LEVEL_PRIMARY) {
      cmd->needs_icache_inval = true;
      cmd->needs_l1d_inval = true;
   }
   return VK_SUCCESS;
}

/* M-09: Emit cache-invalidation preamble barrier outside any render pass.
 * Never emit from a secondary CB (which may be flattened inside a primary's
 * active render pass); primary CmdExecuteCommands / CmdBeginRendering flush
 * preamble invalidation cleanly outside any render pass. */
static void
ghcivk_emit_preamble_inval(struct ghcivk_cmd_buffer *cmd,
                           bool need_icache, bool need_data)
{
   if (cmd->in_render_pass ||
       cmd->vk.level == VK_COMMAND_BUFFER_LEVEL_SECONDARY)
      return;
   bool do_ic = need_icache && cmd->needs_icache_inval;
   bool do_d = need_data && cmd->needs_l1d_inval;
   if (!do_ic && !do_d)
      return;

   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cache_cfg =
      ghci_dev_caps(&pdev->dev, GHCI_CAP_WORD_MEM_CACHE_CFG);
   uint32_t flags = 0u;
   if (do_ic)
      flags |= GHCI_BARRIER_FLAG_INVAL_ICACHE;
   if (do_d) {
      flags |= GHCI_BARRIER_FLAG_INVAL_L1_DATA |
               GHCI_BARRIER_FLAG_INVAL_TEX |
               GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR;
      if (is_v11 && pdev->dev.info.local_size == 0 &&
          GHCI_MEM_CACHE_L2_SIZE_KB(cache_cfg) > 0u)
         flags |= GHCI_BARRIER_FLAG_INVAL_L2;
   }

   GhciCmdBarrier bar = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0),
      .src_stage_mask = GHCI_STAGE_VS | GHCI_STAGE_FS | GHCI_STAGE_CS |
                        GHCI_STAGE_ROP | GHCI_STAGE_BLT,
      .dst_stage_mask = GHCI_STAGE_VF | GHCI_STAGE_VS | GHCI_STAGE_FS |
                        GHCI_STAGE_CS | GHCI_STAGE_ROP | GHCI_STAGE_BLT,
      .flags = flags,
   };
   ghcivk_cmd_emit_pkt(cmd, &bar, 4u);
   if (do_ic)
      cmd->needs_icache_inval = false;
   if (do_d)
      cmd->needs_l1d_inval = false;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_EndCommandBuffer(VkCommandBuffer commandBuffer)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   return vk_command_buffer_end(&cmd->vk);
}

static void
ghcivk_emit_load_const(struct ghcivk_cmd_buffer *cmd, uint32_t offset_dwords,
                       uint32_t count_dwords, const uint32_t *data)
{
   while (count_dwords > 0) {
      uint32_t n = MIN2(count_dwords, 32u);
      uint32_t pkt[35];
      pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_LOAD_CONST, 3u + n, 0);
      pkt[1] = offset_dwords;
      pkt[2] = n;
      memcpy(&pkt[3], data, n * sizeof(uint32_t));
      ghcivk_cmd_emit_dwords(cmd, pkt, 3u + n);

      offset_dwords += n;
      data += n;
      count_dwords -= n;
   }
}

static void
ghcivk_emit_viewports(struct ghcivk_cmd_buffer *cmd, uint32_t first,
                      uint32_t count, const VkViewport *vps, bool set_count)
{
   if (count == 0)
      return;

   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);

   if (!is_v11) {
      if (first > 0)
         return;
      GhciCmdSetViewport pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_VIEWPORT, 7u, 0),
         .x = vps[0].x,
         .y = vps[0].y,
         .width = vps[0].width,
         .height = vps[0].height,
         .min_depth = vps[0].minDepth,
         .max_depth = vps[0].maxDepth,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 7u);
      return;
   }

   if (first >= 16u)
      return;
   count = MIN2(count, 16u - first);
   uint32_t pkt[1 + 6 * 16];
   uint16_t hdr_flags = (first == 0 && count == 1 && !set_count)
                           ? 0u
                           : GHCI_VP_HDR_FLAGS(first, count, set_count);
   pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_SET_VIEWPORT, 1u + 6u * count, hdr_flags);
   for (uint32_t i = 0; i < count; i++) {
      float vals[6] = {
         vps[i].x, vps[i].y, vps[i].width, vps[i].height,
         vps[i].minDepth, vps[i].maxDepth,
      };
      memcpy(&pkt[1u + 6u * i], vals, sizeof(vals));
   }
   ghcivk_cmd_emit_dwords(cmd, pkt, 1u + 6u * count);
}

static void
ghcivk_emit_scissors(struct ghcivk_cmd_buffer *cmd, uint32_t first,
                     uint32_t count, const VkRect2D *scs, bool set_count)
{
   if (count == 0)
      return;

   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);

   if (!is_v11) {
      if (first > 0)
         return;
      GhciCmdSetScissor pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_SCISSOR, 5u, 0),
         .x = scs[0].offset.x,
         .y = scs[0].offset.y,
         .width = scs[0].extent.width,
         .height = scs[0].extent.height,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
      return;
   }

   if (first >= 16u)
      return;
   count = MIN2(count, 16u - first);
   uint32_t pkt[1 + 4 * 16];
   uint16_t hdr_flags = (first == 0 && count == 1 && !set_count)
                           ? 0u
                           : GHCI_VP_HDR_FLAGS(first, count, set_count);
   pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_SET_SCISSOR, 1u + 4u * count, hdr_flags);
   for (uint32_t i = 0; i < count; i++) {
      pkt[1u + 4u * i + 0] = (uint32_t)scs[i].offset.x;
      pkt[1u + 4u * i + 1] = (uint32_t)scs[i].offset.y;
      pkt[1u + 4u * i + 2] = scs[i].extent.width;
      pkt[1u + 4u * i + 3] = scs[i].extent.height;
   }
   ghcivk_cmd_emit_dwords(cmd, pkt, 1u + 4u * count);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBindPipeline(VkCommandBuffer commandBuffer,
                       VkPipelineBindPoint pipelineBindPoint,
                       VkPipeline _pipeline)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_pipeline, pipeline, _pipeline);

   struct ghcivk_cmd_bind_state *b =
      (pipelineBindPoint == VK_PIPELINE_BIND_POINT_COMPUTE) ? &cmd->compute
                                                            : &cmd->gfx;
   b->pipeline = pipeline;
   b->desc_dirty = true;

   ghcivk_cmd_buffer_add_bo(cmd, pipeline->bo.bo.handle,
                            DRM_GHCI_SUBMIT_BO_READ);

   /* N-M8: Emit preamble L1/I$/L2 invalidation before PSO fetch when outside RP. */
   if (!cmd->in_render_pass)
      ghcivk_emit_preamble_inval(cmd, true, true);

   GhciCmdBindPipeline pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_PIPELINE, 3u, 0),
      .pso_gpu_va_lo = (uint32_t)pipeline->pso_va,
      .pso_gpu_va_hi = (uint32_t)(pipeline->pso_va >> 32),
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 3u);
   if (pipelineBindPoint == VK_PIPELINE_BIND_POINT_COMPUTE)
      cmd->reemit_cs_pso = false;
   else
      cmd->reemit_gfx_pso = false;

   if (pipelineBindPoint == VK_PIPELINE_BIND_POINT_GRAPHICS) {
      struct vk_dynamic_graphics_state *dyn_sw = &cmd->vk.dynamic_graphics_state;
      /* N-M6: On static -> dynamic transitions (or first bind after secondary CB),
       * re-dirty any dynamic state previously set by the app so Mesa's
       * deduplication in SET_DYN_ARRAY does not leave the previous pipeline's
       * static HW state active. */
      for (unsigned s = 0; s < MESA_VK_DYNAMIC_GRAPHICS_STATE_ENUM_MAX; s++) {
         if (BITSET_TEST(pipeline->dynamic, s) && BITSET_TEST(dyn_sw->set, s) &&
             (!cmd->has_prev_gfx_pipeline ||
              !BITSET_TEST(cmd->prev_gfx_dynamic, s)))
            BITSET_SET(dyn_sw->dirty, s);
      }
      BITSET_COPY(cmd->prev_gfx_dynamic, pipeline->dynamic);
      cmd->has_prev_gfx_pipeline = true;
      for (uint32_t vb = 0; vb < 16u; vb++) {
         if (!cmd->vb_state[vb].needs_pso_stride)
            continue;
         uint32_t new_stride = GHCI_STRIDE_FROM_PSO;
         bool emit = false;
         if (vb >= 4u || pipeline->vi_strides[vb] > 255u) {
            new_stride = pipeline->vi_strides[vb];
            cmd->vb_state[vb].concrete_stride = true;
            emit = true;
         } else if (cmd->vb_state[vb].concrete_stride) {
            cmd->vb_state[vb].concrete_stride = false;
            emit = true;
         }
         if (emit) {
            uint32_t vbpkt[6] = {
               GHCI_MAKE_HEADER(GHCI_CMD_BIND_VERTEX_BUFFERS, 6u, 0),
               (vb & 0xFFFFu) | (1u << 16),
               (uint32_t)cmd->vb_state[vb].va,
               (uint32_t)(cmd->vb_state[vb].va >> 32),
               cmd->vb_state[vb].size,
               new_stride,
            };
            ghcivk_cmd_emit_pkt(cmd, vbpkt, 6u);
         }
      }
      struct vk_dynamic_graphics_state *dyn = &cmd->vk.dynamic_graphics_state;
      /* M-01: Seed static viewport/scissor counts into dyn state so
       * vkCmdSetViewport / vkCmdSetScissor (which do not set counts in Mesa
       * common code) always flush before draw. */
      if (!BITSET_TEST(pipeline->dynamic, MESA_VK_DYNAMIC_VP_VIEWPORT_COUNT) &&
          pipeline->vp.viewport_count > 0) {
         uint32_t prev_cnt = dyn->vp.viewport_count;
         dyn->vp.viewport_count = pipeline->vp.viewport_count;
         if (!BITSET_TEST(pipeline->dynamic, MESA_VK_DYNAMIC_VP_VIEWPORTS)) {
            ghcivk_emit_viewports(cmd, 0, pipeline->vp.viewport_count,
                                  pipeline->vp.viewports,
                                  pipeline->vp.viewport_count > 1);
         } else if (prev_cnt != pipeline->vp.viewport_count) {
            BITSET_SET(dyn->dirty, MESA_VK_DYNAMIC_VP_VIEWPORTS);
         }
      }
      if (!BITSET_TEST(pipeline->dynamic, MESA_VK_DYNAMIC_VP_SCISSOR_COUNT) &&
          pipeline->vp.scissor_count > 0) {
         uint32_t prev_cnt = dyn->vp.scissor_count;
         dyn->vp.scissor_count = pipeline->vp.scissor_count;
         if (!BITSET_TEST(pipeline->dynamic, MESA_VK_DYNAMIC_VP_SCISSORS)) {
            ghcivk_emit_scissors(cmd, 0, pipeline->vp.scissor_count,
                                 pipeline->vp.scissors,
                                 pipeline->vp.scissor_count > 1);
         } else if (prev_cnt != pipeline->vp.scissor_count) {
            BITSET_SET(dyn->dirty, MESA_VK_DYNAMIC_VP_SCISSORS);
         }
      }

      struct ghcivk_device *device =
         container_of(cmd->vk.base.device, struct ghcivk_device, vk);
      struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
      bool is_v11 = ghci_dev_is_v11(&pdev->dev);
      uint32_t cap2 = ghci_dev_cap2(&pdev->dev);

      if (is_v11 && (cap2 & GHCI_CAP2_DEPTH_BOUNDS)) {
         bool static_en = !BITSET_TEST(pipeline->dynamic,
                                       MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_ENABLE);
         bool static_b = !BITSET_TEST(pipeline->dynamic,
                                      MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_BOUNDS);
         bool want_en = pipeline->ds.depth.bounds_test.enable;
         if ((static_en && want_en) || (static_b && (!static_en || want_en))) {
            GhciCmdSetDynamicState dbt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
               .state_id = GHCI_DYNAMIC_STATE_DEPTH_BOUNDS,
            };
            uint32_t upd = 0u;
            if (static_en)
               upd |= (1u << 1) | (want_en ? (1u << 8) : 0u);
            if (static_b) {
               memcpy(&dbt.data.raw_payload[0],
                      &pipeline->ds.depth.bounds_test.min, sizeof(float));
               memcpy(&dbt.data.raw_payload[1],
                      &pipeline->ds.depth.bounds_test.max, sizeof(float));
               upd |= (1u << 0);
            }
            dbt.data.raw_payload[2] = upd;
            ghcivk_cmd_emit_pkt(cmd, &dbt, 6u);
         }
      }

      /* Graphics CMD_BIND_PIPELINE overwrites PSO-backed dynamic states on HW
       * (§7.3); re-mark any dynamic EDS1/EDS2 states so they flush before draw. */
      if (is_v11) {
         static const enum mesa_vk_dynamic_graphics_state pso_backed[] = {
            MESA_VK_DYNAMIC_IA_PRIMITIVE_TOPOLOGY,
            MESA_VK_DYNAMIC_IA_PRIMITIVE_RESTART_ENABLE,
            MESA_VK_DYNAMIC_RS_CULL_MODE,
            MESA_VK_DYNAMIC_RS_FRONT_FACE,
            MESA_VK_DYNAMIC_RS_RASTERIZER_DISCARD_ENABLE,
            MESA_VK_DYNAMIC_RS_DEPTH_BIAS_ENABLE,
            MESA_VK_DYNAMIC_RS_LINE_WIDTH,
            MESA_VK_DYNAMIC_DS_DEPTH_TEST_ENABLE,
            MESA_VK_DYNAMIC_DS_DEPTH_WRITE_ENABLE,
            MESA_VK_DYNAMIC_DS_DEPTH_COMPARE_OP,
            MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_ENABLE,
            MESA_VK_DYNAMIC_DS_STENCIL_TEST_ENABLE,
            MESA_VK_DYNAMIC_DS_STENCIL_OP,
         };
         for (uint32_t di = 0; di < ARRAY_SIZE(pso_backed); di++) {
            if (BITSET_TEST(pipeline->dynamic, pso_backed[di]))
               BITSET_SET(dyn->dirty, pso_backed[di]);
         }
      }

      /* M-21: Emit static depth-bias factors even when depth-bias enable is dynamic. */
      if ((pipeline->rs.depth_bias.enable ||
           BITSET_TEST(pipeline->dynamic,
                       MESA_VK_DYNAMIC_RS_DEPTH_BIAS_ENABLE)) &&
          !BITSET_TEST(pipeline->dynamic,
                       MESA_VK_DYNAMIC_RS_DEPTH_BIAS_FACTORS)) {
         GhciCmdSetDynamicState db = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_DEPTH_BIAS,
            .data.depth_bias = {
               .constant_factor = pipeline->rs.depth_bias.constant_factor,
               .slope_factor = pipeline->rs.depth_bias.slope_factor,
               .clamp = pipeline->rs.depth_bias.clamp,
            },
         };
         ghcivk_cmd_emit_pkt(cmd, &db, 6u);
      }

      if (!BITSET_TEST(pipeline->dynamic, MESA_VK_DYNAMIC_CB_BLEND_CONSTANTS)) {
         GhciCmdSetDynamicState bc = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_BLEND_CONSTANTS,
         };
         memcpy(bc.data.blend_constants.rgba, pipeline->cb.blend_constants,
                sizeof(bc.data.blend_constants.rgba));
         ghcivk_cmd_emit_pkt(cmd, &bc, 6u);
      }

      /* M-21: Emit static stencil masks/reference even when stencil test enable is dynamic. */
      if ((pipeline->ds.stencil.test_enable ||
           BITSET_TEST(pipeline->dynamic,
                       MESA_VK_DYNAMIC_DS_STENCIL_TEST_ENABLE)) &&
          (!BITSET_TEST(pipeline->dynamic,
                        MESA_VK_DYNAMIC_DS_STENCIL_COMPARE_MASK) ||
           !BITSET_TEST(pipeline->dynamic,
                        MESA_VK_DYNAMIC_DS_STENCIL_WRITE_MASK) ||
           !BITSET_TEST(pipeline->dynamic,
                        MESA_VK_DYNAMIC_DS_STENCIL_REFERENCE))) {
         if (!BITSET_TEST(pipeline->dynamic,
                          MESA_VK_DYNAMIC_DS_STENCIL_COMPARE_MASK)) {
            cmd->vk.dynamic_graphics_state.ds.stencil.front.compare_mask =
               pipeline->ds.stencil.front.compare_mask;
            cmd->vk.dynamic_graphics_state.ds.stencil.back.compare_mask =
               pipeline->ds.stencil.back.compare_mask;
         }
         if (!BITSET_TEST(pipeline->dynamic,
                          MESA_VK_DYNAMIC_DS_STENCIL_WRITE_MASK)) {
            cmd->vk.dynamic_graphics_state.ds.stencil.front.write_mask =
               pipeline->ds.stencil.front.write_mask;
            cmd->vk.dynamic_graphics_state.ds.stencil.back.write_mask =
               pipeline->ds.stencil.back.write_mask;
         }
         if (!BITSET_TEST(pipeline->dynamic,
                          MESA_VK_DYNAMIC_DS_STENCIL_REFERENCE)) {
            cmd->vk.dynamic_graphics_state.ds.stencil.front.reference =
               pipeline->ds.stencil.front.reference;
            cmd->vk.dynamic_graphics_state.ds.stencil.back.reference =
               pipeline->ds.stencil.back.reference;
         }
         GhciCmdSetDynamicState st = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_STENCIL_PARAMS,
            .data.stencil_params = {
               .front = (uint32_t)cmd->vk.dynamic_graphics_state.ds.stencil.front.compare_mask |
                        ((uint32_t)cmd->vk.dynamic_graphics_state.ds.stencil.front.write_mask << 8) |
                        ((uint32_t)cmd->vk.dynamic_graphics_state.ds.stencil.front.reference << 16),
               .back = (uint32_t)cmd->vk.dynamic_graphics_state.ds.stencil.back.compare_mask |
                       ((uint32_t)cmd->vk.dynamic_graphics_state.ds.stencil.back.write_mask << 8) |
                       ((uint32_t)cmd->vk.dynamic_graphics_state.ds.stencil.back.reference << 16),
            },
         };
         ghcivk_cmd_emit_pkt(cmd, &st, 6u);
      }

      uint32_t ext_feat =
         ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
      if ((ext_feat & GHCI_EXT_FEAT_MRT_BLEND) &&
          pipeline->cb.attachment_count > 1) {
         for (uint32_t i = 0; i < MIN2(pipeline->cb.attachment_count, 8u);
              i++) {
            GhciCmdSetDynamicState mrt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
               .state_id = 0x07u + i,
            };
            mrt.data.raw_payload[0] =
               ghcivk_encode_blend_attachment(&pipeline->cb.attachments[i]);
            ghcivk_cmd_emit_pkt(cmd, &mrt, 6u);
         }
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBindDescriptorSets(VkCommandBuffer commandBuffer,
                             VkPipelineBindPoint pipelineBindPoint,
                             VkPipelineLayout layout, uint32_t firstSet,
                             uint32_t descriptorSetCount,
                             const VkDescriptorSet *pDescriptorSets,
                             uint32_t dynamicOffsetCount,
                             const uint32_t *pDynamicOffsets)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   struct ghcivk_cmd_bind_state *b =
      (pipelineBindPoint == VK_PIPELINE_BIND_POINT_COMPUTE) ? &cmd->compute
                                                            : &cmd->gfx;

   uint32_t dyn_cursor = 0;
   for (uint32_t i = 0; i < descriptorSetCount; i++) {
      uint32_t s = firstSet + i;
      if (s >= GHCIVK_MAX_SETS)
         continue;

      VK_FROM_HANDLE(ghcivk_descriptor_set, set, pDescriptorSets[i]);
      b->sets[s] = set;

      uint32_t need = set ? set->layout->dynamic_offset_count : 0;
      uint32_t copy = MIN2(need, GHCIVK_MAX_DYN_OFFSETS);
      b->dynamic_offset_count[s] = copy;
      for (uint32_t d = 0; d < copy && dyn_cursor < dynamicOffsetCount; d++)
         b->dynamic_offsets[s][d] = pDynamicOffsets[dyn_cursor++];
   }
   b->desc_dirty = true;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdPushConstants(VkCommandBuffer commandBuffer, VkPipelineLayout layout,
                        VkShaderStageFlags stageFlags, uint32_t offset,
                        uint32_t size, const void *pValues)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   if (offset >= GHCIVK_MAX_PUSH_BYTES)
      return;

   uint32_t copy = MIN2(size, GHCIVK_MAX_PUSH_BYTES - offset);
   memcpy(cmd->push_constants + offset, pValues, copy);
   cmd->push_dirty = true;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBindVertexBuffers(VkCommandBuffer commandBuffer,
                            uint32_t firstBinding, uint32_t bindingCount,
                            const VkBuffer *pBuffers,
                            const VkDeviceSize *pOffsets)
{
   ghcivk_CmdBindVertexBuffers2(commandBuffer, firstBinding, bindingCount,
                                pBuffers, pOffsets, NULL, NULL);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBindVertexBuffers2(VkCommandBuffer commandBuffer,
                             uint32_t firstBinding, uint32_t bindingCount,
                             const VkBuffer *pBuffers,
                             const VkDeviceSize *pOffsets,
                             const VkDeviceSize *pSizes,
                             const VkDeviceSize *pStrides)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   if (pStrides)
      vk_cmd_set_vertex_binding_strides(&cmd->vk, firstBinding, bindingCount,
                                        pStrides);

   if (bindingCount == 0 || firstBinding >= 16u)
      return;

   uint32_t count = MIN2(bindingCount, 16u - firstBinding);
   uint32_t total_dwords = 2u + 4u * count;
   uint32_t pkt[2 + 4 * 16];

   pkt[0] = GHCI_MAKE_HEADER(GHCI_CMD_BIND_VERTEX_BUFFERS, total_dwords, 0);
   pkt[1] = (firstBinding & 0xFFFFu) | ((count & 0xFFFFu) << 16);

   for (uint32_t i = 0; i < count; i++) {
      uint64_t va = 0;
      uint32_t size = 0;
      if (pBuffers[i] != VK_NULL_HANDLE) {
         VK_FROM_HANDLE(ghcivk_buffer, buf, pBuffers[i]);
         uint64_t off = pOffsets[i];
         va = buf->gpu_va + off;
         uint64_t avail = buf->vk.size > off ? buf->vk.size - off : 0;
         if (pSizes && pSizes[i] != VK_WHOLE_SIZE)
            avail = MIN2(avail, pSizes[i]);
         size = (uint32_t)MIN2(avail, UINT32_MAX);
         if (buf->mem)
            ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                                     DRM_GHCI_SUBMIT_BO_READ);
      }
      uint32_t stride = GHCI_STRIDE_FROM_PSO;
      if (pStrides)
         stride = (uint32_t)pStrides[i];
      else if (firstBinding + i >= 4u ||
               (cmd->gfx.pipeline &&
                cmd->gfx.pipeline->vi_strides[firstBinding + i] > 255u))
         stride = cmd->gfx.pipeline
                     ? cmd->gfx.pipeline->vi_strides[firstBinding + i]
                     : 0u;
      cmd->vb_state[firstBinding + i].va = va;
      cmd->vb_state[firstBinding + i].size = size;
      cmd->vb_state[firstBinding + i].stride = stride;
      cmd->vb_state[firstBinding + i].needs_pso_stride = (pStrides == NULL);
      cmd->vb_state[firstBinding + i].concrete_stride =
         (stride != GHCI_STRIDE_FROM_PSO);

      pkt[2u + 4u * i + 0] = (uint32_t)va;
      pkt[2u + 4u * i + 1] = (uint32_t)(va >> 32);
      pkt[2u + 4u * i + 2] = size;
      pkt[2u + 4u * i + 3] = stride;
   }

   ghcivk_cmd_emit_dwords(cmd, pkt, total_dwords);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBindIndexBuffer(VkCommandBuffer commandBuffer, VkBuffer _buffer,
                          VkDeviceSize offset, VkIndexType indexType)
{
   ghcivk_CmdBindIndexBuffer2(commandBuffer, _buffer, offset, VK_WHOLE_SIZE,
                              indexType);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBindIndexBuffer2(VkCommandBuffer commandBuffer, VkBuffer _buffer,
                           VkDeviceSize offset, VkDeviceSize size,
                           VkIndexType indexType)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   uint64_t va = 0;
   uint32_t bytes = 0;
   const uint8_t *cpu_ptr = NULL;
   if (_buffer != VK_NULL_HANDLE) {
      VK_FROM_HANDLE(ghcivk_buffer, buf, _buffer);
      va = buf->gpu_va + offset;
      uint64_t avail = buf->vk.size > offset ? buf->vk.size - offset : 0;
      if (size != VK_WHOLE_SIZE)
         avail = MIN2(avail, size);
      bytes = (uint32_t)MIN2(avail, UINT32_MAX);
      if (buf->mem) {
         ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                                  DRM_GHCI_SUBMIT_BO_READ);
         struct ghcivk_device *device =
            container_of(cmd->vk.base.device, struct ghcivk_device, vk);
         struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
         /* M-24: Serialize lazy index-buffer mmap against concurrent CB recording. */
         simple_mtx_lock(&device->va_lock);
         if (!buf->mem->bo.map && buf->mem->bo.size > 0)
            (void)ghci_bo_map(&pdev->dev, &buf->mem->bo);
         if (buf->mem->bo.map)
            cpu_ptr = (const uint8_t *)buf->mem->bo.map + buf->offset + offset;
         simple_mtx_unlock(&device->va_lock);
      }
   }

   uint16_t hw_type = (indexType == VK_INDEX_TYPE_UINT32) ? 1u : 0u;
   cmd->index_buf.va = va;
   cmd->index_buf.size = bytes;
   cmd->index_buf.index_type = (uint8_t)hw_type;
   cmd->index_buf.cpu_ptr = cpu_ptr;

   GhciCmdBindIndexBuffer pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0),
      .buffer_va_lo = (uint32_t)va,
      .buffer_va_hi = (uint32_t)(va >> 32),
      .index_type = hw_type,
      .reserved = 0,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
}

static void
ghcivk_flush_descriptors(struct ghcivk_cmd_buffer *cmd,
                         struct ghcivk_cmd_bind_state *b)
{
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);

   /* M-35: Re-bind PSO / VB / IB if an inline chunk split may have inserted
    * CMD_BIND_SESSION since the previous bind. */
   if (b == &cmd->compute) {
      if (cmd->reemit_cs_pso && cmd->compute.pipeline) {
         cmd->reemit_cs_pso = false;
         ghcivk_CmdBindPipeline(ghcivk_cmd_buffer_to_handle(cmd),
                                VK_PIPELINE_BIND_POINT_COMPUTE,
                                ghcivk_pipeline_to_handle(cmd->compute.pipeline));
      }
   } else {
      if (cmd->reemit_gfx_pso && cmd->gfx.pipeline) {
         cmd->reemit_gfx_pso = false;
         ghcivk_CmdBindPipeline(ghcivk_cmd_buffer_to_handle(cmd),
                                VK_PIPELINE_BIND_POINT_GRAPHICS,
                                ghcivk_pipeline_to_handle(cmd->gfx.pipeline));
      }
      if (cmd->reemit_vb_ib) {
         cmd->reemit_vb_ib = false;
         for (uint32_t vb = 0; vb < 16u; vb++) {
            if (!cmd->vb_state[vb].va && !cmd->vb_state[vb].size)
               continue;
            uint32_t stride = GHCI_STRIDE_FROM_PSO;
            if (!cmd->vb_state[vb].needs_pso_stride)
               stride = cmd->vb_state[vb].stride;
            else if (cmd->vb_state[vb].concrete_stride && cmd->gfx.pipeline)
               stride = cmd->gfx.pipeline->vi_strides[vb];
            uint32_t vbpkt[6] = {
               GHCI_MAKE_HEADER(GHCI_CMD_BIND_VERTEX_BUFFERS, 6u, 0),
               (vb & 0xFFFFu) | (1u << 16),
               (uint32_t)cmd->vb_state[vb].va,
               (uint32_t)(cmd->vb_state[vb].va >> 32),
               cmd->vb_state[vb].size,
               stride,
            };
            ghcivk_cmd_emit_pkt(cmd, vbpkt, 6u);
         }
         if (cmd->index_buf.va) {
            GhciCmdBindIndexBuffer ibpkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0),
               .buffer_va_lo = (uint32_t)cmd->index_buf.va,
               .buffer_va_hi = (uint32_t)(cmd->index_buf.va >> 32),
               .index_type = cmd->index_buf.index_type,
               .reserved = 0,
            };
            ghcivk_cmd_emit_pkt(cmd, &ibpkt, 4u);
         }
      }
   }

   if (cmd->push_dirty) {
      ghcivk_emit_load_const(cmd, 0, GHCIVK_MAX_PUSH_BYTES / 4u,
                             (const uint32_t *)cmd->push_constants);
      cmd->push_dirty = false;
   }

   uint8_t bp = (b == &cmd->compute) ? 2u : 1u;
   if (cmd->last_bind_point != 0 && cmd->last_bind_point != bp)
      b->desc_dirty = true;

   if (!b->desc_dirty || !b->pipeline)
      return;

   cmd->last_bind_point = bp;

   uint32_t set_bases[GHCIVK_MAX_SETS * 2] = {0};
   uint32_t dyn_offsets[GHCIVK_MAX_DYN_OFFSETS] = {0};
   bool has_dyn = false;

   for (uint32_t s = 0; s < GHCIVK_MAX_SETS; s++) {
      struct ghcivk_descriptor_set *set = b->sets[s];
      if (!set)
         continue;

      set_bases[2u * s + 0] = (uint32_t)set->table_va;
      set_bases[2u * s + 1] = (uint32_t)(set->table_va >> 32);

      ghcivk_cmd_buffer_add_bo(cmd, set->pool->bo.bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
      for (uint32_t r = 0; r < set->bo_ref_count; r++) {
         ghcivk_cmd_buffer_add_bo(cmd, set->bo_refs[r].handle,
                                  set->bo_refs[r].flags);
      }

      uint32_t base_idx = b->pipeline->dynamic_offset_base[s];
      for (uint32_t d = 0; d < b->dynamic_offset_count[s]; d++) {
         if (base_idx + d < GHCIVK_MAX_DYN_OFFSETS) {
            dyn_offsets[base_idx + d] = b->dynamic_offsets[s][d];
            has_dyn = true;
         }
      }
   }

   ghcivk_emit_load_const(cmd, GHCIVK_MAX_PUSH_BYTES / 4u,
                          GHCIVK_MAX_SETS * 2u, set_bases);
   if (has_dyn) {
      ghcivk_emit_load_const(cmd,
                             (GHCIVK_MAX_PUSH_BYTES + GHCIVK_MAX_SETS * 8u) / 4u,
                             GHCIVK_MAX_DYN_OFFSETS, dyn_offsets);
   }

   if (b->pipeline->tex_count > 0) {
      void *cpu = NULL;
      uint64_t va = 0;
      uint32_t bytes = b->pipeline->tex_count * sizeof(GhciTextureDescriptor);
      if (ghcivk_cmd_alloc_upload(cmd, bytes, 64u, &cpu, &va) == VK_SUCCESS) {
         GhciTextureDescriptor *tbl = cpu;
         memset(tbl, 0, bytes);
         for (uint32_t i = 0; i < b->pipeline->tex_count; i++) {
            const struct ghcivk_tex_slot_map *slot = &b->pipeline->tex_slots[i];
            struct ghcivk_descriptor_set *set =
               slot->set < GHCIVK_MAX_SETS ? b->sets[slot->set] : NULL;
            if (!set)
               continue;
            const struct ghcivk_descriptor_binding *db =
               ghcivk_descriptor_set_layout_find(set->layout, slot->binding);
            if (!db || slot->array_idx >= db->descriptor_count)
               continue;
            uint32_t entry_idx = db->offset_bytes + slot->array_idx;
            if (entry_idx >= set->image_entry_count)
               continue;
            const struct ghcivk_image_view *view =
               set->image_entries[entry_idx].view;
            const struct ghcivk_buffer_view *bview =
               set->image_entries[entry_idx].buf_view;
            if (view) {
               tbl[i] = view->tex_desc;
               if (!tbl[i].base_address && view->image && view->image->gpu_va) {
                  const struct ghcivk_image *img = view->image;
                  const struct ghcivk_image_level *lv =
                     &img->levels[view->vk.base_mip_level];
                  tbl[i].base_address =
                     img->gpu_va +
                     img->layer_stride * view->vk.base_array_layer +
                     lv->offset +
                     ((img->vk.image_type == VK_IMAGE_TYPE_3D)
                         ? lv->slice_size * view->vk.storage.z_slice_offset
                         : 0ull);
               }
            } else if (bview) {
               tbl[i] = bview->tex_desc;
               if (!tbl[i].base_address && bview->buffer &&
                   bview->buffer->gpu_va)
                  tbl[i].base_address = bview->buffer->gpu_va + bview->offset;
            } else if (!is_v11) {
               tbl[i].base_address = device->null_bo.gpu_va;
               tbl[i].width = 1;
               tbl[i].height = 1;
               tbl[i].depth = 1;
               tbl[i].format = GHCI_FMT_R8G8B8A8_UNORM;
               tbl[i].mip_levels = 1;
               tbl[i].row_pitch_bytes = 4;
               tbl[i].slice_pitch_bytes = 64;
               tbl[i].sample_count = 1;
               tbl[i].dimension = GHCI_TEX_DIM_2D;
               tbl[i].component_swizzle =
                  0u | (0u << 3) | (0u << 6) | (1u << 9);
            }
            /* On GHCI 1.1 an all-zero 32B GhciTextureDescriptor is a native
             * null descriptor (§8.3). */
         }
         bool is_compute = (b == &cmd->compute);
         uint8_t desc_flags = GHCI_BIND_DESC_FLAG_INVAL_CACHE |
                              (is_compute ? GHCI_BIND_DESC_FLAG_BIND_POINT : 0u);
         GhciCmdBindDescriptorTable pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_DESCRIPTOR_TABLE, 4u,
                                       desc_flags),
            .table_va_lo = (uint32_t)va,
            .table_va_hi = (uint32_t)(va >> 32),
            .set_index = 0,
            .table_size_16b = (uint16_t)(b->pipeline->tex_count * 2u),
         };
         ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
      }
   }

   if (b->pipeline->samp_count > 0) {
      void *cpu = NULL;
      uint64_t va = 0;
      uint32_t bytes = b->pipeline->samp_count * sizeof(GhciSamplerDescriptor);
      VkClearColorValue custom_borders[16];
      uint32_t custom_count = 0;
      GhciYcbcrConversionDesc ycbcr_table[16];
      uint32_t ycbcr_count = 0;
      memset(ycbcr_table, 0, sizeof(ycbcr_table));

      if (ghcivk_cmd_alloc_upload(cmd, bytes, 64u, &cpu, &va) == VK_SUCCESS) {
         GhciSamplerDescriptor *tbl = cpu;
         memset(tbl, 0, bytes);
         for (uint32_t i = 0; i < b->pipeline->samp_count; i++) {
            const struct ghcivk_tex_slot_map *slot =
               &b->pipeline->samp_slots[i];
            struct ghcivk_descriptor_set *set =
               slot->set < GHCIVK_MAX_SETS ? b->sets[slot->set] : NULL;
            if (!set)
               continue;
            const struct ghcivk_descriptor_binding *db =
               ghcivk_descriptor_set_layout_find(set->layout, slot->binding);
            if (!db || slot->array_idx >= db->descriptor_count)
               continue;
            uint32_t entry_idx = db->offset_bytes + slot->array_idx;
            if (entry_idx >= set->image_entry_count)
               continue;
            const struct ghcivk_sampler *samp =
               set->image_entries[entry_idx].sampler;
            if (samp) {
               tbl[i] = samp->desc;
               if (samp->has_custom_border && custom_count < 16u) {
                  custom_borders[custom_count] = samp->border_color;
                  tbl[i].border_color_idx = (uint8_t)custom_count;
                  custom_count++;
               }
               if (is_v11 && (cap2 & GHCI_CAP2_SAMPLER_YCBCR) &&
                   samp->ycbcr && ycbcr_count < 16u) {
                  const struct vk_ycbcr_conversion_state *ys =
                     &samp->ycbcr->state;
                  GhciYcbcrConversionDesc *yd = &ycbcr_table[ycbcr_count];
                  yd->ycbcr_model = (uint8_t)ys->ycbcr_model;
                  yd->ycbcr_range = (uint8_t)ys->ycbcr_range;
                  yd->x_chroma_offset = (uint8_t)ys->chroma_offsets[0];
                  yd->y_chroma_offset = (uint8_t)ys->chroma_offsets[1];
                  yd->chroma_filter =
                     (ys->chroma_filter == VK_FILTER_LINEAR) ? 1u : 0u;
                  yd->force_explicit_reconstruction =
                     ys->chroma_reconstruction ? 1u : 0u;
                  const struct ghcivk_image_view *yview =
                     set->image_entries[entry_idx].view;
                  if (yview && yview->image) {
                     const struct ghcivk_image *yimg = yview->image;
                     yd->plane1_offset_bytes = yimg->plane_offsets[1];
                     yd->plane2_offset_bytes = yimg->plane_offsets[2];
                     yd->chroma_row_pitch_bytes = yimg->plane_pitches[1];
                  }
                  uint32_t comp = 0;
                  for (uint32_t c = 0; c < 4u; c++) {
                     uint32_t sw;
                     switch (ys->mapping[c]) {
                     case VK_COMPONENT_SWIZZLE_ZERO: sw = 0u; break;
                     case VK_COMPONENT_SWIZZLE_ONE:  sw = 1u; break;
                     case VK_COMPONENT_SWIZZLE_R:    sw = 2u; break;
                     case VK_COMPONENT_SWIZZLE_G:    sw = 3u; break;
                     case VK_COMPONENT_SWIZZLE_B:    sw = 4u; break;
                     case VK_COMPONENT_SWIZZLE_A:    sw = 5u; break;
                     case VK_COMPONENT_SWIZZLE_IDENTITY:
                     default:                        sw = 2u + c; break;
                     }
                     comp |= (sw & 0x7u) << (c * 3u);
                  }
                  yd->components = comp;
                  tbl[i].unnormalized_coords =
                     (uint8_t)((tbl[i].unnormalized_coords & 0x0Fu) |
                               GHCI_SAMP_FLAG_YCBCR_ENABLE |
                               ((ycbcr_count & 0xFu) << GHCI_SAMP_YCBCR_IDX_SHIFT));
                  ycbcr_count++;
               }
            } else {
               tbl[i].max_anisotropy = 1;
               tbl[i].max_lod_fx4 = 0xFFu;
            }
         }

         if (ycbcr_count > 0) {
            void *ycpu = NULL;
            uint64_t yva = 0;
            if (ghcivk_cmd_alloc_upload(cmd, sizeof(ycbcr_table), 64u,
                                        &ycpu, &yva) == VK_SUCCESS) {
               memcpy(ycpu, ycbcr_table, sizeof(ycbcr_table));
               GhciCmdSetDynamicState ypkt = {
                  .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
                  .state_id = GHCI_DYNAMIC_STATE_YCBCR_TABLE,
               };
               ypkt.data.raw_payload[0] = (uint32_t)yva;
               ypkt.data.raw_payload[1] = (uint32_t)(yva >> 32);
               ghcivk_cmd_emit_pkt(cmd, &ypkt, 6u);
            }
         }

         if (custom_count > 0) {
            void *bcpu = NULL;
            uint64_t bva = 0;
            if (ghcivk_cmd_alloc_upload(cmd, 16u * sizeof(VkClearColorValue),
                                        64u, &bcpu, &bva) == VK_SUCCESS) {
               memset(bcpu, 0, 16u * sizeof(VkClearColorValue));
               memcpy(bcpu, custom_borders,
                      custom_count * sizeof(VkClearColorValue));
               GhciCmdSetDynamicState pkt = {
                  .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
                  .state_id = GHCI_DYNAMIC_STATE_BORDER_COLOR_TABLE,
                  .data.border_color_table = {
                     .table_va_lo = (uint32_t)bva,
                     .table_va_hi = (uint32_t)(bva >> 32),
                  },
               };
               ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
            }
         }

         bool is_compute = (b == &cmd->compute);
         uint8_t desc_flags = GHCI_BIND_DESC_FLAG_INVAL_CACHE |
                              GHCI_BIND_DESC_FLAG_TABLE_KIND |
                              (is_compute ? GHCI_BIND_DESC_FLAG_BIND_POINT : 0u);
         GhciCmdBindDescriptorTable pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_DESCRIPTOR_TABLE, 4u,
                                       desc_flags),
            .table_va_lo = (uint32_t)va,
            .table_va_hi = (uint32_t)(va >> 32),
            .set_index = 0,
            .table_size_16b = (uint16_t)b->pipeline->samp_count,
         };
         ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
      }
   }

   b->desc_dirty = false;
}

static uint32_t
ghcivk_dyn_hw_topology(VkPrimitiveTopology topo)
{
   /* M-05: dyn->ia.primitive_topology holds VkPrimitiveTopology, not mesa_prim. */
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
      return GHCI_TOPOLOGY_TRIANGLE_FAN;
   case VK_PRIMITIVE_TOPOLOGY_PATCH_LIST:
      return 7;
   default:
      return 3;
   }
}

static void
ghcivk_flush_dynamic_graphics(struct ghcivk_cmd_buffer *cmd)
{
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);
   struct vk_dynamic_graphics_state *dyn = &cmd->vk.dynamic_graphics_state;
   const struct ghcivk_pipeline *pl = cmd->gfx.pipeline;

   /* N-M1: Only emit a dynamic state if the bound graphics pipeline actually
    * declared it dynamic; static pipeline state comes from PSO / CmdBindPipeline
    * and MUST NEVER be overwritten with zero/default dyn values after a split. */
#define GHCIVK_IS_DYN(bit) (!pl || BITSET_TEST(pl->dynamic, (bit)))

   bool vp_dirty = BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_VP_VIEWPORTS) &&
                   GHCIVK_IS_DYN(MESA_VK_DYNAMIC_VP_VIEWPORTS);
   bool vp_cnt_dirty =
      BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_VP_VIEWPORT_COUNT) &&
      GHCIVK_IS_DYN(MESA_VK_DYNAMIC_VP_VIEWPORT_COUNT);
   uint32_t vp_count = dyn->vp.viewport_count;
   if (vp_count == 0 && pl &&
       !BITSET_TEST(pl->dynamic, MESA_VK_DYNAMIC_VP_VIEWPORT_COUNT))
      vp_count = pl->vp.viewport_count;
   if (vp_dirty && vp_count > 0) {
      ghcivk_emit_viewports(cmd, 0, vp_count, dyn->vp.viewports,
                            is_v11 && (vp_cnt_dirty || vp_count > 1));
      vp_cnt_dirty = false;
   }

   bool sc_dirty = BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_VP_SCISSORS) &&
                   GHCIVK_IS_DYN(MESA_VK_DYNAMIC_VP_SCISSORS);
   bool sc_cnt_dirty =
      BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_VP_SCISSOR_COUNT) &&
      GHCIVK_IS_DYN(MESA_VK_DYNAMIC_VP_SCISSOR_COUNT);
   uint32_t sc_count = dyn->vp.scissor_count;
   if (sc_count == 0 && pl &&
       !BITSET_TEST(pl->dynamic, MESA_VK_DYNAMIC_VP_SCISSOR_COUNT))
      sc_count = pl->vp.scissor_count;
   if (sc_dirty && sc_count > 0) {
      ghcivk_emit_scissors(cmd, 0, sc_count, dyn->vp.scissors,
                           is_v11 && (sc_cnt_dirty || sc_count > 1));
      sc_cnt_dirty = false;
   }

   if (is_v11 && (vp_cnt_dirty || sc_cnt_dirty)) {
      uint32_t mask = (vp_cnt_dirty ? (1u << 0) : 0u) |
                      (sc_cnt_dirty ? (1u << 1) : 0u);
      uint32_t vpc = MAX2(dyn->vp.viewport_count, 1u);
      uint32_t scc = MAX2(dyn->vp.scissor_count, 1u);
      GhciCmdSetDynamicState pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
         .state_id = GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT,
      };
      pkt.data.raw_payload[0] = mask;
      pkt.data.raw_payload[1] = (vpc & 0xFFu) | ((scc & 0xFFu) << 8);
      ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
   }
   if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_RS_DEPTH_BIAS_FACTORS) &&
       GHCIVK_IS_DYN(MESA_VK_DYNAMIC_RS_DEPTH_BIAS_FACTORS)) {
      GhciCmdSetDynamicState pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
         .state_id = GHCI_DYNAMIC_STATE_DEPTH_BIAS,
         .data.depth_bias = {
            .constant_factor = dyn->rs.depth_bias.constant_factor,
            .slope_factor = dyn->rs.depth_bias.slope_factor,
            .clamp = dyn->rs.depth_bias.clamp,
         },
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
   }
   if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_CB_BLEND_CONSTANTS) &&
       GHCIVK_IS_DYN(MESA_VK_DYNAMIC_CB_BLEND_CONSTANTS)) {
      GhciCmdSetDynamicState pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
         .state_id = GHCI_DYNAMIC_STATE_BLEND_CONSTANTS,
      };
      memcpy(pkt.data.blend_constants.rgba, dyn->cb.blend_constants,
             sizeof(pkt.data.blend_constants.rgba));
      ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
   }
   if ((BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_STENCIL_COMPARE_MASK) &&
        GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_STENCIL_COMPARE_MASK)) ||
       (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_STENCIL_WRITE_MASK) &&
        GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_STENCIL_WRITE_MASK)) ||
       (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_STENCIL_REFERENCE) &&
        GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_STENCIL_REFERENCE))) {
      GhciCmdSetDynamicState pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
         .state_id = GHCI_DYNAMIC_STATE_STENCIL_PARAMS,
         .data.stencil_params = {
            .front = (uint32_t)dyn->ds.stencil.front.compare_mask |
                     ((uint32_t)dyn->ds.stencil.front.write_mask << 8) |
                     ((uint32_t)dyn->ds.stencil.front.reference << 16),
            .back = (uint32_t)dyn->ds.stencil.back.compare_mask |
                    ((uint32_t)dyn->ds.stencil.back.write_mask << 8) |
                    ((uint32_t)dyn->ds.stencil.back.reference << 16),
         },
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
   }
   if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_RS_LINE_WIDTH) &&
       GHCIVK_IS_DYN(MESA_VK_DYNAMIC_RS_LINE_WIDTH)) {
      float lw = dyn->rs.line.width;
      if (!(lw >= 1.0f))
         lw = 1.0f;
      else if (lw > 15.9375f)
         lw = 15.9375f;
      GhciCmdSetDynamicState pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
         .state_id = GHCI_DYNAMIC_STATE_LINE_WIDTH,
         .data.line_width.line_width = lw,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
   }

   if (is_v11) {
      bool db_bounds =
         BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_BOUNDS) &&
         GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_BOUNDS);
      bool db_en =
         BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_ENABLE) &&
         GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_DEPTH_BOUNDS_TEST_ENABLE);
      if (db_bounds || db_en) {
         bool en = dyn->ds.depth.bounds_test.enable &&
                   ((cap2 & GHCI_CAP2_DEPTH_BOUNDS) != 0);
         GhciCmdSetDynamicState pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_DEPTH_BOUNDS,
         };
         memcpy(&pkt.data.raw_payload[0], &dyn->ds.depth.bounds_test.min,
                sizeof(float));
         memcpy(&pkt.data.raw_payload[1], &dyn->ds.depth.bounds_test.max,
                sizeof(float));
         pkt.data.raw_payload[2] =
            (db_bounds ? (1u << 0) : 0u) |
            (db_en ? (1u << 1) : 0u) |
            (en ? (1u << 8) : 0u);
         ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
      }

      uint32_t rmask = 0;
      uint32_t rvals = 0;
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_RS_CULL_MODE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_RS_CULL_MODE)) {
         rmask |= (1u << 0);
         rvals |= ((uint32_t)dyn->rs.cull_mode & 0x3u);
      }
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_RS_FRONT_FACE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_RS_FRONT_FACE)) {
         rmask |= (1u << 1);
         if (dyn->rs.front_face == VK_FRONT_FACE_CLOCKWISE)
            rvals |= (1u << 2);
      }
      if (BITSET_TEST(dyn->dirty,
                      MESA_VK_DYNAMIC_RS_RASTERIZER_DISCARD_ENABLE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_RS_RASTERIZER_DISCARD_ENABLE)) {
         rmask |= (1u << 2);
         if (dyn->rs.rasterizer_discard_enable)
            rvals |= (1u << 14);
      }
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_RS_DEPTH_BIAS_ENABLE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_RS_DEPTH_BIAS_ENABLE)) {
         rmask |= (1u << 3);
         if (dyn->rs.depth_bias.enable)
            rvals |= (1u << 5);
      }
      if (rmask) {
         GhciCmdSetDynamicState pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_RASTER_EXT,
         };
         pkt.data.raw_payload[0] = rmask;
         pkt.data.raw_payload[1] = rvals;
         ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
      }

      uint32_t pmask = 0;
      uint32_t pvals = 0;
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_IA_PRIMITIVE_TOPOLOGY) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_IA_PRIMITIVE_TOPOLOGY)) {
         pmask |= (1u << 0);
         pvals |= ghcivk_dyn_hw_topology(dyn->ia.primitive_topology) & 0x7u;
      }
      if (BITSET_TEST(dyn->dirty,
                      MESA_VK_DYNAMIC_IA_PRIMITIVE_RESTART_ENABLE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_IA_PRIMITIVE_RESTART_ENABLE)) {
         pmask |= (1u << 1);
         if (dyn->ia.primitive_restart_enable)
            pvals |= (1u << 3);
      }
      if (pmask) {
         GhciCmdSetDynamicState pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_PRIMITIVE_EXT,
         };
         pkt.data.raw_payload[0] = pmask;
         pkt.data.raw_payload[1] = pvals;
         ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
      }

      uint32_t dmask = 0;
      uint32_t dvals = 0;
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_DEPTH_TEST_ENABLE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_DEPTH_TEST_ENABLE)) {
         dmask |= (1u << 0);
         if (dyn->ds.depth.test_enable)
            dvals |= (1u << 0);
      }
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_DEPTH_WRITE_ENABLE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_DEPTH_WRITE_ENABLE)) {
         dmask |= (1u << 1);
         if (dyn->ds.depth.write_enable)
            dvals |= (1u << 1);
      }
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_DEPTH_COMPARE_OP) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_DEPTH_COMPARE_OP)) {
         dmask |= (1u << 2);
         dvals |= ((uint32_t)dyn->ds.depth.compare_op & 0x7u) << 2;
      }
      if (dmask) {
         GhciCmdSetDynamicState pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_DEPTH_EXT,
         };
         pkt.data.raw_payload[0] = dmask;
         pkt.data.raw_payload[1] = dvals;
         ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
      }

      uint32_t smask = 0;
      uint32_t svals = 0;
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_STENCIL_TEST_ENABLE) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_STENCIL_TEST_ENABLE)) {
         smask |= (1u << 0);
         if (dyn->ds.stencil.test_enable)
            svals |= (1u << 5);
      }
      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_DS_STENCIL_OP) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_DS_STENCIL_OP)) {
         smask |= (1u << 1) | (1u << 2);
         svals |= ((uint32_t)dyn->ds.stencil.front.op.fail & 0x7u) << 6;
         svals |= ((uint32_t)dyn->ds.stencil.front.op.pass & 0x7u) << 9;
         svals |= ((uint32_t)dyn->ds.stencil.front.op.depth_fail & 0x7u) << 12;
         svals |= ((uint32_t)dyn->ds.stencil.front.op.compare & 0x7u) << 15;
         svals |= ((uint32_t)dyn->ds.stencil.back.op.fail & 0x7u) << 18;
         svals |= ((uint32_t)dyn->ds.stencil.back.op.pass & 0x7u) << 21;
         svals |= ((uint32_t)dyn->ds.stencil.back.op.depth_fail & 0x7u) << 24;
         svals |= ((uint32_t)dyn->ds.stencil.back.op.compare & 0x7u) << 27;
      }
      if (smask) {
         GhciCmdSetDynamicState pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
            .state_id = GHCI_DYNAMIC_STATE_STENCIL_EXT,
         };
         pkt.data.raw_payload[0] = smask;
         pkt.data.raw_payload[1] = svals;
         ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
      }

      if (BITSET_TEST(dyn->dirty, MESA_VK_DYNAMIC_VI_BINDING_STRIDES) &&
          GHCIVK_IS_DYN(MESA_VK_DYNAMIC_VI_BINDING_STRIDES)) {
         for (uint32_t vb = 0; vb < 16u; vb++) {
            if (!(dyn->vi_binding_strides[vb] <= 4095u))
               continue;
            if (!cmd->vb_state[vb].va && !dyn->vi_binding_strides[vb])
               continue;
            GhciCmdSetDynamicState pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0),
               .state_id = GHCI_DYNAMIC_STATE_VERTEX_STRIDE,
            };
            pkt.data.raw_payload[0] = vb;
            pkt.data.raw_payload[1] = dyn->vi_binding_strides[vb];
            ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
         }
      }
   }

#undef GHCIVK_IS_DYN
   BITSET_ZERO(dyn->dirty);
}

/*
 * Removes the resolves of a render pass descriptor (a pass that is closed early
 * leaves them to the last one). A descriptor without a resolve must have every
 * field of it zero, not only the address: the firmware refuses it otherwise.
 */
static void
ghcivk_rp_desc_drop_resolves(GhciRenderPassDesc *rp, GhciRenderPassDescExt *ext)
{
   memset(&rp->resolve, 0, sizeof(rp->resolve));
   if (ext) {
      memset(&ext->depth_stencil_resolve, 0, sizeof(ext->depth_stencil_resolve));
      ext->resolve_layer_stride_bytes = 0;
      ext->ds_resolve_layer_stride_bytes = 0;
   }
}

/*
 * N-M3: When a single long render pass approaches the inline chunk capacity,
 * cleanly close it (patching store ops + deferring resolves), open a new chunk
 * outside the RP (triggering state re-emit), and reopen with LOAD_OP_LOAD.
 */
static void
ghcivk_maybe_split_render_pass(struct ghcivk_cmd_buffer *cmd,
                               uint32_t draw_dwords)
{
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);

   if (cmd->vk.record_result != VK_SUCCESS || !cmd->in_render_pass ||
       cmd->rp_skipped || cmd->has_active_query ||
       cmd->vk.level != VK_COMMAND_BUFFER_LEVEL_PRIMARY ||
       device->use_secondary_ring)
      return;
   if (util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) == 0)
      return;

   struct ghcivk_cmd_chunk *cur =
      util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
   /* Keep >= 1 dword for CMD_END_RENDER_PASS and room for next draw+flush. */
   uint32_t margin = 128u + draw_dwords;
   if (cur->cap_dwords <= margin + 128u || cur->dwords + margin <= cur->cap_dwords)
      return;

   if (cmd->rp.current_rp_cpu) {
      GhciRenderPassDesc *cur_rp = cmd->rp.current_rp_cpu;
      for (uint32_t i = 0; i < cmd->rp.color_count; i++) {
         if (cmd->rp.color_va[i])
            cur_rp->colors[i].ops = (cur_rp->colors[i].ops & 0x3u) | (0u << 2);
      }
      if (cmd->rp.ds_va) {
         uint8_t dload = cur_rp->depth_stencil.ops & 0x3u;
         uint8_t sload = (cur_rp->depth_stencil.ops >> 4) & 0x3u;
         cur_rp->depth_stencil.ops = dload | (0u << 2) | (sload << 4) | (0u << 6);
      }
      ghcivk_rp_desc_drop_resolves(
         cur_rp, (cur_rp->reserved0 & GHCI_RP_FLAG_HAS_EXT)
                    ? cmd->rp.current_rp_cpu : NULL);
   }

   GhciCmdEndRenderPass end_pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0),
   };
   ghcivk_cmd_emit_pkt(cmd, &end_pkt, 1u);
   /* Mark cur chunk closed outside RP before opening the next chunk. */
   cmd->in_render_pass = false;
   cur = util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
   cur->ends_in_render_pass = false;

   if (!ghcivk_cmd_new_chunk(cmd, 0u)) {
      cmd->in_render_pass = true;
      return;
   }
   ghcivk_emit_preamble_inval(cmd, true, true);

   bool orig_ext = (cmd->rp.saved_desc.reserved0 & GHCI_RP_FLAG_HAS_EXT) != 0;
   size_t reopen_sz = orig_ext ? sizeof(GhciRenderPassDescExt)
                               : sizeof(GhciRenderPassDesc);
   void *reopen_cpu = NULL;
   uint64_t reopen_va = 0;
   if (ghcivk_cmd_alloc_upload(cmd, reopen_sz, 64u, &reopen_cpu, &reopen_va) !=
       VK_SUCCESS) {
      cmd->in_render_pass = true;
      return;
   }

   if (orig_ext)
      memcpy(reopen_cpu, &cmd->rp.saved_ext, sizeof(GhciRenderPassDescExt));
   else
      memcpy(reopen_cpu, &cmd->rp.saved_desc, sizeof(GhciRenderPassDesc));

   GhciRenderPassDesc *rrp = reopen_cpu;
   rrp->clear_color_table_va = 0;
   for (uint32_t i = 0; i < cmd->rp.color_count; i++) {
      if (cmd->rp.color_va[i])
         rrp->colors[i].ops = 0u | (rrp->colors[i].ops & 0xCu);
   }
   if (cmd->rp.ds_va) {
      uint8_t dstore = (rrp->depth_stencil.ops >> 2) & 0x3u;
      uint8_t sstore = (rrp->depth_stencil.ops >> 6) & 0x3u;
      rrp->depth_stencil.ops = 0u | (dstore << 2) | (0u << 4) | (sstore << 6);
   }
   cmd->rp.current_rp_cpu = reopen_cpu;
   cmd->in_render_pass = true;

   GhciCmdBeginRenderPass rpkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
      .render_pass_desc_va_lo = (uint32_t)reopen_va,
      .render_pass_desc_va_hi = (uint32_t)(reopen_va >> 32),
      .render_area_offset =
         ((uint32_t)cmd->rp.off_x) | (((uint32_t)cmd->rp.off_y) << 16),
      .render_area_extent =
         ((uint32_t)cmd->rp.ext_w) | (((uint32_t)cmd->rp.ext_h) << 16),
      .flags = 0,
   };
   ghcivk_cmd_emit_pkt(cmd, &rpkt, 10u);
}

static uint32_t
ghcivk_pack_clear_rgba8(const VkClearColorValue *cv, VkFormat fmt)
{
   if (fmt == VK_FORMAT_R32_SFLOAT || fmt == VK_FORMAT_R32_UINT ||
       fmt == VK_FORMAT_R32_SINT)
      return cv->uint32[0];

   /* ghci.md: color_clear_rgba is linear RGBA8 ([7:0]=R .. [31:24]=A)
    * regardless of BGRA/sRGB target format. */
   uint8_t r = (uint8_t)CLAMP((int)roundf(cv->float32[0] * 255.0f), 0, 255);
   uint8_t g = (uint8_t)CLAMP((int)roundf(cv->float32[1] * 255.0f), 0, 255);
   uint8_t b = (uint8_t)CLAMP((int)roundf(cv->float32[2] * 255.0f), 0, 255);
   uint8_t a = (uint8_t)CLAMP((int)roundf(cv->float32[3] * 255.0f), 0, 255);
   return (uint32_t)r | ((uint32_t)g << 8) | ((uint32_t)b << 16) |
          ((uint32_t)a << 24);
}

static uint8_t
ghcivk_map_load_op(VkAttachmentLoadOp op)
{
   switch (op) {
   case VK_ATTACHMENT_LOAD_OP_LOAD:
   case VK_ATTACHMENT_LOAD_OP_NONE: /* M-23: preserve existing contents (never DONT_CARE) */
      return 0;
   case VK_ATTACHMENT_LOAD_OP_CLEAR:
      return 1;
   default:
      return 2;
   }
}

static uint8_t
ghcivk_map_store_op(VkAttachmentStoreOp op, bool is_v11)
{
   switch (op) {
   case VK_ATTACHMENT_STORE_OP_STORE:
      return 0u;
   case VK_ATTACHMENT_STORE_OP_NONE:
      return is_v11 ? (uint8_t)GHCI_STORE_OP_NONE : 0u;
   default:
      return 1u;
   }
}

static uint8_t
ghcivk_map_ds_resolve_mode(VkResolveModeFlagBits mode)
{
   switch (mode) {
   case VK_RESOLVE_MODE_SAMPLE_ZERO_BIT:
      return GHCI_DS_RESOLVE_SAMPLE_ZERO;
   case VK_RESOLVE_MODE_MIN_BIT:
      return GHCI_DS_RESOLVE_MIN;
   case VK_RESOLVE_MODE_MAX_BIT:
      return GHCI_DS_RESOLVE_MAX;
   default:
      return GHCI_DS_RESOLVE_NONE;
   }
}

static uint8_t
ghcivk_map_resolve_mode(VkResolveModeFlagBits mode)
{
   switch (mode) {
   case VK_RESOLVE_MODE_MIN_BIT:
      return 1;
   case VK_RESOLVE_MODE_MAX_BIT:
      return 2;
   case VK_RESOLVE_MODE_SAMPLE_ZERO_BIT:
      return 3;
   default:
      return 0;
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBeginRendering(VkCommandBuffer commandBuffer,
                         const VkRenderingInfo *pRenderingInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);

   const VkRenderingAttachmentInfo *datt = pRenderingInfo->pDepthAttachment;
   const VkRenderingAttachmentInfo *satt = pRenderingInfo->pStencilAttachment;

   /* M-22: Spec forbids zero-extent CMD_BEGIN_RENDER_PASS; skip cleanly. */
   if (pRenderingInfo->renderArea.extent.width == 0 ||
       pRenderingInfo->renderArea.extent.height == 0) {
      memset(&cmd->rp, 0, sizeof(cmd->rp));
      cmd->in_render_pass = true;
      cmd->rp_skipped = true;
      return;
   }
   cmd->rp_skipped = false;

   /* M-35 / N-M2: On inline-submit devices, seal a half-full chunk (or one
    * lacking room for RP begin + initial state flush) BEFORE entering RP. */
   if (!device->use_secondary_ring && !cmd->has_active_query &&
       util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) > 0) {
      struct ghcivk_cmd_chunk *cur =
         util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
      if (cur->dwords >= cur->cap_dwords / 2u ||
          cur->dwords + 256u > cur->cap_dwords)
         cmd->seal_chunk = true;
   }
   ghcivk_cmd_reserve_space(cmd, 256u);

   /* M-09: Flush I$ / L1D / T$ / Descriptor (+L2 on UMA) before entering RP. */
   ghcivk_emit_preamble_inval(cmd, true, true);

   bool has_ds_resolve =
      is_v11 &&
      ((datt && datt->resolveMode != VK_RESOLVE_MODE_NONE &&
        datt->resolveImageView != VK_NULL_HANDLE) ||
       (satt && satt->resolveMode != VK_RESOLVE_MODE_NONE &&
        satt->resolveImageView != VK_NULL_HANDLE));
   /* M-08: When multiview is active, layers MUST exceed the highest set view bit. */
   uint32_t view_mask =
      (is_v11 && (cap2 & GHCI_CAP2_MULTIVIEW)) ? pRenderingInfo->viewMask : 0u;
   uint16_t rp_layers = is_v11
      ? (view_mask ? (uint16_t)util_last_bit(view_mask)
                   : (uint16_t)MAX2(pRenderingInfo->layerCount, 1u))
      : 1u;
   bool use_ext = is_v11 && (rp_layers > 1u || view_mask != 0u || has_ds_resolve);

   void *rp_cpu = NULL;
   uint64_t rp_va = 0;
   size_t rp_sz = use_ext ? sizeof(GhciRenderPassDescExt)
                          : sizeof(GhciRenderPassDesc);
   if (ghcivk_cmd_alloc_upload(cmd, rp_sz, 64u, &rp_cpu, &rp_va) != VK_SUCCESS)
      return;

   memset(rp_cpu, 0, rp_sz);
   GhciRenderPassDesc *rp = rp_cpu;
   GhciRenderPassDescExt *rp_ext = use_ext ? rp_cpu : NULL;

   uint8_t rp_flags = 0;
   if (use_ext)
      rp_flags |= GHCI_RP_FLAG_HAS_EXT;
   if (is_v11 && (cap2 & GHCI_CAP2_DYNAMIC_RENDERING))
      rp_flags |= GHCI_RP_FLAG_DYNAMIC_RENDERING;
   /* byte 0xA7: reserved0 in GHCI 1.0 header, rp_flags in GHCI 1.1 (§8.4). */
   rp->reserved0 = rp_flags;

   bool zero_area = false;
   rp->width = (uint16_t)MAX2(pRenderingInfo->renderArea.offset.x +
                               pRenderingInfo->renderArea.extent.width, 1u);
   rp->height = (uint16_t)MAX2(pRenderingInfo->renderArea.offset.y +
                                pRenderingInfo->renderArea.extent.height, 1u);
   rp->layers = rp_layers;
   rp->samples = 1;
   if (rp_ext)
      rp_ext->view_mask = view_mask;

   memset(&cmd->rp, 0, sizeof(cmd->rp));
   cmd->rp.width = rp->width;
   cmd->rp.height = rp->height;
   cmd->rp.off_x = (uint16_t)pRenderingInfo->renderArea.offset.x;
   cmd->rp.off_y = (uint16_t)pRenderingInfo->renderArea.offset.y;
   cmd->rp.ext_w = (uint16_t)pRenderingInfo->renderArea.extent.width;
   cmd->rp.ext_h = (uint16_t)pRenderingInfo->renderArea.extent.height;
   cmd->rp.layers = rp_layers;
   cmd->rp.view_mask = view_mask;
   cmd->rp.color_count = MIN2(pRenderingInfo->colorAttachmentCount, 8u);
   cmd->rp.resolve_count = 0;

   uint32_t clear_flags = 0;
   uint32_t color_clear0 = 0;
   VkClearColorValue clear_table[8];
   memset(clear_table, 0, sizeof(clear_table));
   bool need_clear_table = false;

   for (uint32_t i = 0; i < cmd->rp.color_count; i++) {
      const VkRenderingAttachmentInfo *att =
         &pRenderingInfo->pColorAttachments[i];
      if (att->imageView == VK_NULL_HANDLE) {
         rp->colors[i].ops = 2u | (1u << 2);
         cmd->rp.color_va[i] = 0;
         continue;
      }

      VK_FROM_HANDLE(ghcivk_image_view, view, att->imageView);
      const struct ghcivk_image *img = view->image;
      uint64_t va = view->att_va;
      if (!va && img->gpu_va)
         va = img->gpu_va + img->layer_stride * view->vk.base_array_layer +
              img->levels[view->vk.base_mip_level].offset +
              ((img->vk.image_type == VK_IMAGE_TYPE_3D)
                  ? img->levels[view->vk.base_mip_level].slice_size *
                       view->vk.storage.z_slice_offset
                  : 0ull);

      if (img->mem)
         ghcivk_cmd_buffer_add_bo(
            cmd, img->mem->bo.handle,
            DRM_GHCI_SUBMIT_BO_READ | DRM_GHCI_SUBMIT_BO_WRITE);

      VkAttachmentLoadOp load_op =
         zero_area && att->loadOp == VK_ATTACHMENT_LOAD_OP_CLEAR
            ? VK_ATTACHMENT_LOAD_OP_LOAD
            : att->loadOp;
      rp->samples = MAX2(rp->samples, (uint8_t)img->vk.samples);
      rp->colors[i] = (GhciColorAttachmentDesc) {
         .image_va = va,
         .row_pitch_bytes = view->att_row_pitch,
         .format = (uint8_t)ghcivk_vk_to_ghci_format(view->vk.view_format),
         .ops = ghcivk_map_load_op(load_op) |
                (ghcivk_map_store_op(att->storeOp, is_v11) << 2),
      };

      cmd->rp.color_va[i] = va;
      cmd->rp.color_layer_stride[i] =
         (img->vk.image_type == VK_IMAGE_TYPE_3D)
            ? img->levels[view->vk.base_mip_level].slice_size
            : img->layer_stride;
      if (rp_ext)
         rp_ext->color_layer_stride_bytes[i] =
            (uint32_t)cmd->rp.color_layer_stride[i];
      cmd->rp.color_pitch[i] = view->att_row_pitch;
      cmd->rp.color_fmt[i] = view->vk.view_format;
      cmd->rp.color_tiled[i] = img->tiled;
      cmd->rp.color_samples[i] = (uint8_t)img->vk.samples;

      if (!zero_area && att->loadOp == VK_ATTACHMENT_LOAD_OP_CLEAR) {
         clear_flags |= 1u << i;
         clear_table[i] = att->clearValue.color;
         if (!zero_area && i == 0) {
            color_clear0 =
               ghcivk_pack_clear_rgba8(&att->clearValue.color,
                                       view->vk.view_format);
            if (view->vk.view_format != VK_FORMAT_R8G8B8A8_UNORM &&
                view->vk.view_format != VK_FORMAT_R8G8B8A8_SRGB &&
                view->vk.view_format != VK_FORMAT_B8G8R8A8_UNORM &&
                view->vk.view_format != VK_FORMAT_B8G8R8A8_SRGB &&
                view->vk.view_format != VK_FORMAT_R32_SFLOAT &&
                view->vk.view_format != VK_FORMAT_R32_UINT &&
                view->vk.view_format != VK_FORMAT_R32_SINT)
               need_clear_table = true;
         } else {
            need_clear_table = true;
         }
      }

      if (att->resolveMode != VK_RESOLVE_MODE_NONE &&
          att->resolveImageView != VK_NULL_HANDLE) {
         VK_FROM_HANDLE(ghcivk_image_view, rview, att->resolveImageView);
         uint64_t rva = rview->att_va;
         if (!rva && rview->image->gpu_va)
            rva = rview->image->gpu_va +
                  rview->image->layer_stride * rview->vk.base_array_layer +
                  rview->image->levels[rview->vk.base_mip_level].offset +
                  ((rview->image->vk.image_type == VK_IMAGE_TYPE_3D)
                      ? rview->image->levels[rview->vk.base_mip_level].slice_size *
                           rview->vk.storage.z_slice_offset
                      : 0ull);
         if (rview->image->mem)
            ghcivk_cmd_buffer_add_bo(cmd, rview->image->mem->bo.handle,
                                     DRM_GHCI_SUBMIT_BO_WRITE);
         if (!zero_area && i == 0) {
            rp->resolve = (GhciResolveAttachmentDesc) {
               .resolve_va = rva,
               .row_pitch_bytes = rview->att_row_pitch,
               .format = (uint8_t)ghcivk_vk_to_ghci_format(rview->vk.view_format),
               .mode = ghcivk_map_resolve_mode(att->resolveMode),
            };
            if (rp_ext) {
               rp_ext->resolve_layer_stride_bytes =
                  (uint32_t)((rview->image->vk.image_type == VK_IMAGE_TYPE_3D)
                                ? rview->image->levels[rview->vk.base_mip_level].slice_size
                                : rview->image->layer_stride);
            }
         } else if (cmd->rp.resolve_count < 8u && img->vk.samples > 1) {
            uint32_t idx = cmd->rp.resolve_count++;
            uint8_t rmode = ghcivk_map_resolve_mode(att->resolveMode);
            if (rmode == 0u &&
                util_format_is_pure_integer(
                   vk_format_to_pipe_format(rview->vk.view_format)))
               rmode = 3u;
            cmd->rp.resolves[idx].src_va = va;
            cmd->rp.resolves[idx].dst_va = rva;
            cmd->rp.resolves[idx].src_layer_stride = cmd->rp.color_layer_stride[i];
            cmd->rp.resolves[idx].dst_layer_stride =
               (rview->image->vk.image_type == VK_IMAGE_TYPE_3D)
                  ? rview->image->levels[rview->vk.base_mip_level].slice_size
                  : rview->image->layer_stride;
            cmd->rp.resolves[idx].src_pitch = view->att_row_pitch;
            cmd->rp.resolves[idx].dst_pitch = rview->att_row_pitch;
            cmd->rp.resolves[idx].fmt =
               (uint8_t)ghcivk_vk_to_ghci_format(rview->vk.view_format);
            cmd->rp.resolves[idx].samples = (uint8_t)img->vk.samples;
            cmd->rp.resolves[idx].mode = rmode;
         }
      }
   }

   for (uint32_t i = cmd->rp.color_count; i < 8u; i++)
      rp->colors[i].ops = 2u | (1u << 2);

   uint32_t depth_clear = 0;
   uint32_t stencil_clear = 0;
   const VkRenderingAttachmentInfo *ds_src =
      (datt && datt->imageView != VK_NULL_HANDLE) ? datt : satt;

   if (ds_src && ds_src->imageView != VK_NULL_HANDLE) {
      VK_FROM_HANDLE(ghcivk_image_view, dsview, ds_src->imageView);
      const struct ghcivk_image *dimg = dsview->image;
      uint64_t dva = dsview->att_va;
      if (!dva && dimg->gpu_va)
         dva = dimg->gpu_va +
               dimg->layer_stride * dsview->vk.base_array_layer +
               dimg->levels[dsview->vk.base_mip_level].offset +
               ((dimg->vk.image_type == VK_IMAGE_TYPE_3D)
                   ? dimg->levels[dsview->vk.base_mip_level].slice_size *
                        dsview->vk.storage.z_slice_offset
                   : 0ull);

      if (dimg->mem)
         ghcivk_cmd_buffer_add_bo(
            cmd, dimg->mem->bo.handle,
            DRM_GHCI_SUBMIT_BO_READ | DRM_GHCI_SUBMIT_BO_WRITE);

      rp->samples = MAX2(rp->samples, (uint8_t)dimg->vk.samples);
      bool has_datt = (datt && datt->imageView != VK_NULL_HANDLE);
      bool has_satt = (satt && satt->imageView != VK_NULL_HANDLE);
      /* M-23: Preserve the unused aspect of a combined depth/stencil attachment. */
      uint8_t preserve_store = is_v11 ? (uint8_t)GHCI_STORE_OP_NONE : 0u;
      uint8_t dload = has_datt ? ghcivk_map_load_op(datt->loadOp) : 0u;
      uint8_t dstore = has_datt ? ghcivk_map_store_op(datt->storeOp, is_v11)
                                : preserve_store;
      uint8_t sload = has_satt ? ghcivk_map_load_op(satt->loadOp) : 0u;
      uint8_t sstore = has_satt ? ghcivk_map_store_op(satt->storeOp, is_v11)
                                : preserve_store;

      /* M-04: Always pass the image's combined format, never aspect-reduced view_format. */
      rp->depth_stencil = (GhciDepthStencilAttachmentDesc) {
         .depth_stencil_va = dva,
         .row_pitch_bytes = dsview->att_row_pitch,
         .format = (uint8_t)ghcivk_vk_to_ghci_format(dimg->vk.format),
         .ops = dload | (dstore << 2) | (sload << 4) | (sstore << 6),
      };
      cmd->rp.ds_va = dva;
      cmd->rp.ds_layer_stride =
         (dimg->vk.image_type == VK_IMAGE_TYPE_3D)
            ? dimg->levels[dsview->vk.base_mip_level].slice_size
            : dimg->layer_stride;
      if (rp_ext)
         rp_ext->ds_layer_stride_bytes = (uint32_t)cmd->rp.ds_layer_stride;
      cmd->rp.ds_pitch = dsview->att_row_pitch;
      cmd->rp.ds_fmt = dimg->vk.format;
      cmd->rp.ds_tiled = dimg->tiled;
      cmd->rp.ds_samples = (uint8_t)dimg->vk.samples;

      if (rp_ext && has_ds_resolve) {
         const VkRenderingAttachmentInfo *dsr_src =
            (datt && datt->resolveImageView != VK_NULL_HANDLE) ? datt : satt;
         VK_FROM_HANDLE(ghcivk_image_view, dsr_view, dsr_src->resolveImageView);
         uint64_t rva = dsr_view->att_va;
         if (!rva && dsr_view->image->gpu_va)
            rva = dsr_view->image->gpu_va +
                  dsr_view->image->layer_stride * dsr_view->vk.base_array_layer +
                  dsr_view->image->levels[dsr_view->vk.base_mip_level].offset;
         if (dsr_view->image->mem)
            ghcivk_cmd_buffer_add_bo(cmd, dsr_view->image->mem->bo.handle,
                                     DRM_GHCI_SUBMIT_BO_WRITE);
         uint8_t dm = datt ? ghcivk_map_ds_resolve_mode(datt->resolveMode)
                           : GHCI_DS_RESOLVE_NONE;
         uint8_t sm = satt ? ghcivk_map_ds_resolve_mode(satt->resolveMode)
                           : GHCI_DS_RESOLVE_NONE;
         /* M-04 & M-12: Use combined image format and zero reserved mip_level / base_array_layer. */
         rp_ext->depth_stencil_resolve = (GhciDepthStencilResolveDesc) {
            .resolve_va = rva,
            .row_pitch_bytes = dsr_view->att_row_pitch,
            .format =
               (uint8_t)ghcivk_vk_to_ghci_format(dsr_view->image->vk.format),
            .resolve_modes = (dm & 0x7u) | ((sm & 0x7u) << 4),
            .mip_level = 0u,
            .base_array_layer = 0u,
         };
         rp_ext->ds_resolve_layer_stride_bytes =
            (uint32_t)dsr_view->image->layer_stride;
      }

      if (!zero_area && datt && datt->loadOp == VK_ATTACHMENT_LOAD_OP_CLEAR) {
         clear_flags |= 1u << 8;
         memcpy(&depth_clear, &datt->clearValue.depthStencil.depth,
                sizeof(depth_clear));
      }
      if (!zero_area && satt && satt->loadOp == VK_ATTACHMENT_LOAD_OP_CLEAR) {
         clear_flags |= 1u << 9;
         stencil_clear = satt->clearValue.depthStencil.stencil & 0xFFu;
      }
   } else {
      rp->depth_stencil.ops = 2u | (1u << 2) | (2u << 4) | (1u << 6);
      cmd->rp.ds_va = 0;
   }

   if (need_clear_table) {
      void *ct_cpu = NULL;
      uint64_t ct_va = 0;
      if (ghcivk_cmd_alloc_upload(cmd, sizeof(clear_table), 64u, &ct_cpu,
                                  &ct_va) == VK_SUCCESS) {
         memcpy(ct_cpu, clear_table, sizeof(clear_table));
         rp->clear_color_table_va = ct_va;
      }
   }

   /* M-02: Snapshot descriptor & live upload pointer so CmdClearAttachments can
    * safely close, run scissored clear passes, and reopen the render pass. */
   cmd->rp.saved_desc = *rp;
   if (rp_ext)
      cmd->rp.saved_ext = *rp_ext;
   else
      cmd->rp.saved_ext.base = *rp;
   cmd->rp.has_ds_resolve = has_ds_resolve;
   cmd->rp.current_rp_cpu = rp_cpu;

   GhciCmdBeginRenderPass pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
      .render_pass_desc_va_lo = (uint32_t)rp_va,
      .render_pass_desc_va_hi = (uint32_t)(rp_va >> 32),
      .render_area_offset =
         ((uint32_t)(uint16_t)pRenderingInfo->renderArea.offset.x) |
         (((uint32_t)(uint16_t)pRenderingInfo->renderArea.offset.y) << 16),
      .render_area_extent =
         ((uint32_t)(uint16_t)pRenderingInfo->renderArea.extent.width) |
         (((uint32_t)(uint16_t)pRenderingInfo->renderArea.extent.height) << 16),
      .color_clear_rgba = color_clear0,
      .depth_clear_value = depth_clear,
      .stencil_clear_value = stencil_clear,
      .flags = clear_flags,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 10u);
   cmd->in_render_pass = true;
   if (util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) > 0) {
      struct ghcivk_cmd_chunk *cur =
         util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
      cur->ends_in_render_pass = true;
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdEndRendering(VkCommandBuffer commandBuffer)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   if (!cmd->in_render_pass)
      return;
   if (cmd->rp_skipped) {
      cmd->rp_skipped = false;
      cmd->in_render_pass = false;
      return;
   }

   cmd->in_render_pass = false;
   GhciCmdEndRenderPass pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0),
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 1u);

   for (uint32_t i = 0; i < cmd->rp.resolve_count; i++) {
      if (cmd->rp.ext_w == 0 || cmd->rp.ext_h == 0)
         continue;
      /* M-08: Resolve every active view/layer for attachments 1..7. */
      uint32_t layer_cnt = MAX2((uint32_t)cmd->rp.layers, 1u);
      for (uint32_t l = 0; l < layer_cnt; l++) {
         if (cmd->rp.view_mask != 0 && !(cmd->rp.view_mask & (1u << l)))
            continue;
         uint64_t sva = cmd->rp.resolves[i].src_va +
                        cmd->rp.resolves[i].src_layer_stride * (uint64_t)l;
         uint64_t dva = cmd->rp.resolves[i].dst_va +
                        cmd->rp.resolves[i].dst_layer_stride * (uint64_t)l;
         GhciCmdResolveImage rpkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_RESOLVE_IMAGE, 11u, 0),
            .src_va_lo = (uint32_t)sva,
            .src_va_hi = (uint32_t)(sva >> 32),
            .dst_va_lo = (uint32_t)dva,
            .dst_va_hi = (uint32_t)(dva >> 32),
            .src_pitch = cmd->rp.resolves[i].src_pitch,
            .dst_pitch = cmd->rp.resolves[i].dst_pitch,
            .src_offset_xy = (uint32_t)cmd->rp.off_x | ((uint32_t)cmd->rp.off_y << 16),
            .dst_offset_xy = (uint32_t)cmd->rp.off_x | ((uint32_t)cmd->rp.off_y << 16),
            .extent_xy = (uint32_t)cmd->rp.ext_w | ((uint32_t)cmd->rp.ext_h << 16),
            .params = (uint32_t)cmd->rp.resolves[i].fmt |
                      ((uint32_t)(cmd->rp.resolves[i].mode & 3u) << 8) |
                      (((cmd->rp.resolves[i].samples == 2u) ? 1u : 2u) << 10),
         };
         ghcivk_cmd_emit_pkt(cmd, &rpkt, 11u);
      }
   }
   cmd->rp.resolve_count = 0;
   cmd->rp.current_rp_cpu = NULL;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDraw(VkCommandBuffer commandBuffer, uint32_t vertexCount,
               uint32_t instanceCount, uint32_t firstVertex,
               uint32_t firstInstance)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   if (cmd->rp_skipped)
      return;

   ghcivk_maybe_split_render_pass(cmd, 16u);
   ghcivk_flush_descriptors(cmd, &cmd->gfx);
   ghcivk_flush_dynamic_graphics(cmd);

   if (cmd->gfx.pipeline && cmd->gfx.pipeline->is_triangle_fan &&
       vertexCount >= 3u) {
      uint32_t tri_count = vertexCount - 2u;
      uint32_t idx_count = tri_count * 3u;
      void *cpu = NULL;
      uint64_t va = 0;
      if (ghcivk_cmd_alloc_upload(cmd, (uint64_t)idx_count * sizeof(uint32_t),
                                  64u, &cpu, &va) == VK_SUCCESS) {
         uint32_t *idx = cpu;
         /* M-24 / §8.2: Triangle fan i = (v[i+1], v[i+2], v[0]) so provoking
          * vertex is v[i+1] (matching Vulkan FIRST provoking vertex). */
         for (uint32_t t = 0; t < tri_count; t++) {
            idx[3u * t + 0] = firstVertex + t + 1u;
            idx[3u * t + 1] = firstVertex + t + 2u;
            idx[3u * t + 2] = firstVertex;
         }
         GhciCmdBindIndexBuffer bind_tmp = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0),
            .buffer_va_lo = (uint32_t)va,
            .buffer_va_hi = (uint32_t)(va >> 32),
            .index_type = 1u,
         };
         ghcivk_cmd_emit_pkt(cmd, &bind_tmp, 4u);

         GhciCmdDrawIndexed draw_pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDEXED, 6u, 0),
            .index_count = idx_count,
            .instance_count = instanceCount,
            .first_index = 0,
            .vertex_offset = 0,
            .first_instance = firstInstance,
         };
         ghcivk_cmd_emit_pkt(cmd, &draw_pkt, 6u);

         if (cmd->index_buf.va) {
            GhciCmdBindIndexBuffer restore = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0),
               .buffer_va_lo = (uint32_t)cmd->index_buf.va,
               .buffer_va_hi = (uint32_t)(cmd->index_buf.va >> 32),
               .index_type = cmd->index_buf.index_type,
            };
            ghcivk_cmd_emit_pkt(cmd, &restore, 4u);
         }
         return;
      }
   }

   GhciCmdDraw pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 5u, 0),
      .vertex_count = vertexCount,
      .instance_count = instanceCount,
      .first_vertex = firstVertex,
      .first_instance = firstInstance,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDrawIndexed(VkCommandBuffer commandBuffer, uint32_t indexCount,
                      uint32_t instanceCount, uint32_t firstIndex,
                      int32_t vertexOffset, uint32_t firstInstance)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   if (cmd->rp_skipped)
      return;

   ghcivk_maybe_split_render_pass(cmd, 16u);
   ghcivk_flush_descriptors(cmd, &cmd->gfx);
   ghcivk_flush_dynamic_graphics(cmd);

   if (cmd->gfx.pipeline && cmd->gfx.pipeline->is_triangle_fan &&
       indexCount >= 3u && cmd->index_buf.cpu_ptr) {
      uint32_t elem_sz = (cmd->index_buf.index_type == 0) ? 2u : 4u;
      uint32_t avail_elems = cmd->index_buf.size / elem_sz;
      if ((uint64_t)firstIndex + indexCount > avail_elems)
         return;
      uint32_t max_tris = indexCount - 2u;
      uint32_t max_idxs = max_tris * 3u;
      void *cpu = NULL;
      uint64_t va = 0;
      if (ghcivk_cmd_alloc_upload(cmd, (uint64_t)max_idxs * sizeof(uint32_t),
                                  64u, &cpu, &va) == VK_SUCCESS) {
         uint32_t *out = cpu;
         const uint8_t *src = cmd->index_buf.cpu_ptr;
         bool prim_restart = (cmd->gfx.pipeline->pso.flags & (1u << 3)) != 0u;
         uint32_t restart_val = (elem_sz == 2u) ? 0xFFFFu : 0xFFFFFFFFu;
         uint32_t idx_count = 0;
         bool have_v0 = false, have_v1 = false;
         uint32_t v0 = 0, v1 = 0;
         for (uint32_t k = 0; k < indexCount; k++) {
            uint32_t v = (elem_sz == 2u)
                            ? ((const uint16_t *)src)[firstIndex + k]
                            : ((const uint32_t *)src)[firstIndex + k];
            if (prim_restart && v == restart_val) {
               have_v0 = false;
               have_v1 = false;
               continue;
            }
            if (!have_v0) {
               v0 = v;
               have_v0 = true;
            } else if (!have_v1) {
               v1 = v;
               have_v1 = true;
            } else {
               /* M-24 / §8.2: (v[i+1], v[i+2], v[0]) preserves provoking vertex v1. */
               out[idx_count++] = v1;
               out[idx_count++] = v;
               out[idx_count++] = v0;
               v1 = v;
            }
         }
         if (idx_count == 0)
            return;
         GhciCmdBindIndexBuffer bind_tmp = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0),
            .buffer_va_lo = (uint32_t)va,
            .buffer_va_hi = (uint32_t)(va >> 32),
            .index_type = 1u,
         };
         ghcivk_cmd_emit_pkt(cmd, &bind_tmp, 4u);

         GhciCmdDrawIndexed draw_pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDEXED, 6u, 0),
            .index_count = idx_count,
            .instance_count = instanceCount,
            .first_index = 0,
            .vertex_offset = vertexOffset,
            .first_instance = firstInstance,
         };
         ghcivk_cmd_emit_pkt(cmd, &draw_pkt, 6u);

         GhciCmdBindIndexBuffer restore = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_BIND_INDEX_BUFFER, 4u, 0),
            .buffer_va_lo = (uint32_t)cmd->index_buf.va,
            .buffer_va_hi = (uint32_t)(cmd->index_buf.va >> 32),
            .index_type = cmd->index_buf.index_type,
         };
         ghcivk_cmd_emit_pkt(cmd, &restore, 4u);
         return;
      }
   }

   GhciCmdDrawIndexed pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDEXED, 6u, 0),
      .index_count = indexCount,
      .instance_count = instanceCount,
      .first_index = firstIndex,
      .vertex_offset = vertexOffset,
      .first_instance = firstInstance,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 6u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDrawIndirect(VkCommandBuffer commandBuffer, VkBuffer _buffer,
                       VkDeviceSize offset, uint32_t drawCount, uint32_t stride)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, buf, _buffer);

   if (cmd->rp_skipped)
      return;
   ghcivk_maybe_split_render_pass(cmd, 8u);
   ghcivk_flush_descriptors(cmd, &cmd->gfx);
   ghcivk_flush_dynamic_graphics(cmd);
   if (buf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);

   GhciCmdDrawIndirect pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDIRECT, 7u, 0),
      .buffer_va_lo = (uint32_t)buf->gpu_va,
      .buffer_va_hi = (uint32_t)(buf->gpu_va >> 32),
      .offset_bytes = (uint32_t)offset,
      .draw_count = drawCount,
      .stride_bytes = stride,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 7u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDrawIndexedIndirect(VkCommandBuffer commandBuffer, VkBuffer _buffer,
                              VkDeviceSize offset, uint32_t drawCount,
                              uint32_t stride)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, buf, _buffer);

   if (cmd->rp_skipped)
      return;
   ghcivk_maybe_split_render_pass(cmd, 8u);
   ghcivk_flush_descriptors(cmd, &cmd->gfx);
   ghcivk_flush_dynamic_graphics(cmd);
   if (buf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);

   GhciCmdDrawIndirect pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDIRECT, 7u,
                                 GHCI_DRAW_INDIRECT_HDR_FLAG_INDEXED),
      .buffer_va_lo = (uint32_t)buf->gpu_va,
      .buffer_va_hi = (uint32_t)(buf->gpu_va >> 32),
      .offset_bytes = (uint32_t)offset,
      .draw_count = drawCount,
      .stride_bytes = stride,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 7u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDrawIndirectCount(VkCommandBuffer commandBuffer, VkBuffer _buffer,
                            VkDeviceSize offset, VkBuffer _countBuffer,
                            VkDeviceSize countBufferOffset,
                            uint32_t maxDrawCount, uint32_t stride)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, buf, _buffer);
   VK_FROM_HANDLE(ghcivk_buffer, cbuf, _countBuffer);

   if (cmd->rp_skipped)
      return;
   ghcivk_maybe_split_render_pass(cmd, 8u);
   ghcivk_flush_descriptors(cmd, &cmd->gfx);
   ghcivk_flush_dynamic_graphics(cmd);
   if (buf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (cbuf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, cbuf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);

   uint64_t count_va = cbuf->gpu_va + countBufferOffset;
   GhciCmdDrawIndirectCount pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDIRECT, 8u,
                                 GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER),
      .buffer_va_lo = (uint32_t)buf->gpu_va,
      .buffer_va_hi = (uint32_t)(buf->gpu_va >> 32),
      .offset_bytes = (uint32_t)offset,
      .max_draw_count = maxDrawCount,
      .stride_bytes = stride,
      .count_buffer_va_lo = (uint32_t)count_va,
      .count_buffer_va_hi = (uint32_t)(count_va >> 32),
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 8u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDrawIndexedIndirectCount(VkCommandBuffer commandBuffer,
                                   VkBuffer _buffer, VkDeviceSize offset,
                                   VkBuffer _countBuffer,
                                   VkDeviceSize countBufferOffset,
                                   uint32_t maxDrawCount, uint32_t stride)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, buf, _buffer);
   VK_FROM_HANDLE(ghcivk_buffer, cbuf, _countBuffer);

   if (cmd->rp_skipped)
      return;
   ghcivk_maybe_split_render_pass(cmd, 8u);
   ghcivk_flush_descriptors(cmd, &cmd->gfx);
   ghcivk_flush_dynamic_graphics(cmd);
   if (buf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (cbuf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, cbuf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);

   uint64_t count_va = cbuf->gpu_va + countBufferOffset;
   GhciCmdDrawIndirectCount pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DRAW_INDIRECT, 8u,
                                 GHCI_DRAW_INDIRECT_HDR_FLAG_INDEXED |
                                    GHCI_DRAW_INDIRECT_HDR_FLAG_COUNT_BUFFER),
      .buffer_va_lo = (uint32_t)buf->gpu_va,
      .buffer_va_hi = (uint32_t)(buf->gpu_va >> 32),
      .offset_bytes = (uint32_t)offset,
      .max_draw_count = maxDrawCount,
      .stride_bytes = stride,
      .count_buffer_va_lo = (uint32_t)count_va,
      .count_buffer_va_hi = (uint32_t)(count_va >> 32),
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 8u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDispatch(VkCommandBuffer commandBuffer, uint32_t groupCountX,
                   uint32_t groupCountY, uint32_t groupCountZ)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);

   ghcivk_cmd_reserve_space(cmd, 128u);
   ghcivk_emit_preamble_inval(cmd, true, true);
   ghcivk_flush_descriptors(cmd, &cmd->compute);

   /* M-14: On GHCI 1.0, ensure the dispatch-base constant bank slot is zeroed. */
   if (!is_v11 && (!cmd->disp_base_loaded || cmd->disp_base_nonzero)) {
      const uint32_t zero3[3] = { 0u, 0u, 0u };
      ghcivk_emit_load_const(cmd, GHCIVK_DISPATCH_BASE_BYTES / 4u, 3u, zero3);
      cmd->disp_base_loaded = true;
      cmd->disp_base_nonzero = false;
   }

   GhciCmdDispatch pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH, 4u, 0),
      .group_count_x = groupCountX,
      .group_count_y = groupCountY,
      .group_count_z = groupCountZ,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDispatchBase(VkCommandBuffer commandBuffer,
                       uint32_t baseGroupX, uint32_t baseGroupY,
                       uint32_t baseGroupZ,
                       uint32_t groupCountX, uint32_t groupCountY,
                       uint32_t groupCountZ)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   ghcivk_cmd_reserve_space(cmd, 128u);
   ghcivk_emit_preamble_inval(cmd, true, true);
   ghcivk_flush_descriptors(cmd, &cmd->compute);

   /* M-14: Opcode 0x2F (CMD_DISPATCH_BASE) does not exist on GHCI 1.0; load
    * baseGroup{X,Y,Z} into c[56..58] (added to gl_WorkGroupID by compiler)
    * and emit CMD_DISPATCH instead. */
   if (!ghci_dev_is_v11(&pdev->dev)) {
      const uint32_t base_xyz[3] = { baseGroupX, baseGroupY, baseGroupZ };
      ghcivk_emit_load_const(cmd, GHCIVK_DISPATCH_BASE_BYTES / 4u, 3u, base_xyz);
      cmd->disp_base_loaded = true;
      cmd->disp_base_nonzero = (baseGroupX | baseGroupY | baseGroupZ) != 0u;
      GhciCmdDispatch pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH, 4u, 0),
         .group_count_x = groupCountX,
         .group_count_y = groupCountY,
         .group_count_z = groupCountZ,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
      return;
   }

   GhciCmdDispatchBase pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH_BASE, 7u, 0),
      .base_group_x = baseGroupX,
      .base_group_y = baseGroupY,
      .base_group_z = baseGroupZ,
      .group_count_x = groupCountX,
      .group_count_y = groupCountY,
      .group_count_z = groupCountZ,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 7u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdDispatchIndirect(VkCommandBuffer commandBuffer, VkBuffer _buffer,
                           VkDeviceSize offset)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, buf, _buffer);
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   ghcivk_cmd_reserve_space(cmd, 128u);
   ghcivk_emit_preamble_inval(cmd, true, true);
   ghcivk_flush_descriptors(cmd, &cmd->compute);
   if (!ghci_dev_is_v11(&pdev->dev) &&
       (!cmd->disp_base_loaded || cmd->disp_base_nonzero)) {
      const uint32_t zero3[3] = { 0u, 0u, 0u };
      ghcivk_emit_load_const(cmd, GHCIVK_DISPATCH_BASE_BYTES / 4u, 3u, zero3);
      cmd->disp_base_loaded = true;
      cmd->disp_base_nonzero = false;
   }
   if (buf->mem)
      ghcivk_cmd_buffer_add_bo(cmd, buf->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);

   uint32_t pkt[6] = {
      GHCI_MAKE_HEADER(GHCI_CMD_DISPATCH_INDIRECT, 6u, 0),
      (uint32_t)buf->gpu_va,
      (uint32_t)(buf->gpu_va >> 32),
      (uint32_t)offset,
      0,
      0,
   };
   ghcivk_cmd_emit_dwords(cmd, pkt, 6u);
}

static uint64_t
ghcivk_image_slice_va(const struct ghcivk_image *img, uint32_t mip,
                      uint32_t layer, uint32_t z)
{
   const struct ghcivk_image_level *lv = &img->levels[mip];
   return img->gpu_va + img->layer_stride * layer + lv->offset +
          lv->slice_size * z;
}

/* M-11: Resolve multi-planar Y'CbCr plane aspect to plane offset, row pitch,
 * and single-plane R8 / R8G8 format (§7.3 copy rules). */
static void
ghcivk_resolve_copy_plane(const struct ghcivk_image *img, uint32_t mip,
                          VkImageAspectFlags aspect,
                          uint64_t *plane_off, uint32_t *plane_pitch,
                          VkFormat *plane_vk_fmt)
{
   uint32_t gfmt = ghcivk_vk_to_ghci_format(img->vk.format);
   bool is_2plane = (gfmt == GHCI_FMT_G8_B8R8_2PLANE_420_UNORM ||
                     gfmt == GHCI_FMT_G8_B8R8_2PLANE_422_UNORM);
   bool is_3plane = (gfmt == GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM ||
                     gfmt == GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM);

   if (is_2plane || is_3plane) {
      if (aspect & VK_IMAGE_ASPECT_PLANE_1_BIT) {
         *plane_off = img->plane_offsets[1];
         *plane_pitch = img->plane_pitches[1];
         *plane_vk_fmt = is_2plane ? VK_FORMAT_R8G8_UNORM : VK_FORMAT_R8_UNORM;
         return;
      }
      if (is_3plane && (aspect & VK_IMAGE_ASPECT_PLANE_2_BIT)) {
         *plane_off = img->plane_offsets[2];
         *plane_pitch = img->plane_pitches[2];
         *plane_vk_fmt = VK_FORMAT_R8_UNORM;
         return;
      }
      *plane_off = img->plane_offsets[0];
      *plane_pitch = img->plane_pitches[0];
      *plane_vk_fmt = VK_FORMAT_R8_UNORM;
      return;
   }

   *plane_off = 0u;
   *plane_pitch = img->levels[mip].row_pitch;
   *plane_vk_fmt = img->vk.format;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdCopyBuffer2(VkCommandBuffer commandBuffer,
                      const VkCopyBufferInfo2 *pCopyBufferInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, src, pCopyBufferInfo->srcBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, dst, pCopyBufferInfo->dstBuffer);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (src->mem)
      ghcivk_cmd_buffer_add_bo(cmd, src->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   for (uint32_t i = 0; i < pCopyBufferInfo->regionCount; i++) {
      const VkBufferCopy2 *r = &pCopyBufferInfo->pRegions[i];
      uint64_t sva = src->gpu_va + r->srcOffset;
      uint64_t dva = dst->gpu_va + r->dstOffset;
      GhciCmdCopyBuffer pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8u, 0),
         .src_va_lo = (uint32_t)sva,
         .src_va_hi = (uint32_t)(sva >> 32),
         .dst_va_lo = (uint32_t)dva,
         .dst_va_hi = (uint32_t)(dva >> 32),
         .size_bytes = (uint32_t)r->size,
         .flags =
            GHCI_COPY_BUFFER_FLAG_FLUSH_SRC | GHCI_COPY_BUFFER_FLAG_FLUSH_DST,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 8u);
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdFillBuffer(VkCommandBuffer commandBuffer, VkBuffer _dstBuffer,
                     VkDeviceSize dstOffset, VkDeviceSize size, uint32_t data)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, dst, _dstBuffer);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   uint64_t range = vk_buffer_range(&dst->vk, dstOffset, size) & ~3ull;
   uint64_t dva = dst->gpu_va + dstOffset;
   if (!range)
      return;

   GhciCmdFillBuffer pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_FILL_BUFFER, 5u, 0),
      .dst_va_lo = (uint32_t)dva,
      .dst_va_hi = (uint32_t)(dva >> 32),
      .size_bytes = (uint32_t)MIN2(range, UINT32_MAX),
      .pattern_data = data,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdUpdateBuffer(VkCommandBuffer commandBuffer, VkBuffer _dstBuffer,
                       VkDeviceSize dstOffset, VkDeviceSize dataSize,
                       const void *pData)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, dst, _dstBuffer);

   if (!dataSize)
      return;

   ghcivk_emit_preamble_inval(cmd, false, true);

   void *cpu = NULL;
   uint64_t src_va = 0;
   if (ghcivk_cmd_alloc_upload(cmd, dataSize, 64u, &cpu, &src_va) !=
       VK_SUCCESS)
      return;

   memcpy(cpu, pData, dataSize);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   uint64_t dst_va = dst->gpu_va + dstOffset;
   GhciCmdCopyBuffer pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8u, 0),
      .src_va_lo = (uint32_t)src_va,
      .src_va_hi = (uint32_t)(src_va >> 32),
      .dst_va_lo = (uint32_t)dst_va,
      .dst_va_hi = (uint32_t)(dst_va >> 32),
      .size_bytes = (uint32_t)dataSize,
      .flags =
         GHCI_COPY_BUFFER_FLAG_FLUSH_SRC | GHCI_COPY_BUFFER_FLAG_FLUSH_DST,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 8u);
}

static bool
ghcivk_ds_copy_aspect(VkFormat fmt, VkImageAspectFlags aspect,
                      uint8_t *hdr_flags, uint32_t *buf_bpb);

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdCopyImage2(VkCommandBuffer commandBuffer,
                     const VkCopyImageInfo2 *pCopyImageInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_image, src, pCopyImageInfo->srcImage);
   VK_FROM_HANDLE(ghcivk_image, dst, pCopyImageInfo->dstImage);
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (src->mem)
      ghcivk_cmd_buffer_add_bo(cmd, src->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   for (uint32_t i = 0; i < pCopyImageInfo->regionCount; i++) {
      const VkImageCopy2 *r = &pCopyImageInfo->pRegions[i];
      if (r->extent.width == 0 || r->extent.height == 0 ||
          r->extent.depth == 0)
         continue;

      /* M-11: Resolve multi-planar source/destination planes to per-plane VA,
       * row pitch, and R8/R8G8 format. */
      uint64_t splane_off = 0, dplane_off = 0;
      uint32_t s_pitch_img = 0, d_pitch_img = 0;
      VkFormat s_vk_fmt = src->vk.format, d_vk_fmt = dst->vk.format;
      ghcivk_resolve_copy_plane(src, r->srcSubresource.mipLevel,
                                r->srcSubresource.aspectMask,
                                &splane_off, &s_pitch_img, &s_vk_fmt);
      ghcivk_resolve_copy_plane(dst, r->dstSubresource.mipLevel,
                                r->dstSubresource.aspectMask,
                                &dplane_off, &d_pitch_img, &d_vk_fmt);

      enum pipe_format spf = vk_format_to_pipe_format(s_vk_fmt);
      enum pipe_format dpf = vk_format_to_pipe_format(d_vk_fmt);
      uint32_t sbw = MAX2(util_format_get_blockwidth(spf), 1u);
      uint32_t sbh = MAX2(util_format_get_blockheight(spf), 1u);
      uint32_t sbpb = util_format_get_blocksize(spf);
      uint32_t dbw = MAX2(util_format_get_blockwidth(dpf), 1u);
      uint32_t dbh = MAX2(util_format_get_blockheight(dpf), 1u);
      uint32_t dbpb = util_format_get_blocksize(dpf);
      bool mixed_blk = ((sbw > 1u || sbh > 1u) != (dbw > 1u || dbh > 1u));

      bool src_is_3d = (src->vk.image_type == VK_IMAGE_TYPE_3D);
      bool dst_is_3d = (dst->vk.image_type == VK_IMAGE_TYPE_3D);
      uint32_t count = (src_is_3d || dst_is_3d)
                          ? MAX2(r->extent.depth, 1u)
                          : MAX2(r->srcSubresource.layerCount, 1u);

      for (uint32_t idx = 0; idx < count; idx++) {
         uint32_t sl = src_is_3d ? 0u : (r->srcSubresource.baseArrayLayer + idx);
         uint32_t sz = src_is_3d ? ((uint32_t)r->srcOffset.z + idx) : 0u;
         uint32_t dl = dst_is_3d ? 0u : (r->dstSubresource.baseArrayLayer + idx);
         uint32_t dz = dst_is_3d ? ((uint32_t)r->dstOffset.z + idx) : 0u;
         uint64_t sva = ghcivk_image_slice_va(
            src, r->srcSubresource.mipLevel, sl, sz) + splane_off;
         uint64_t dva = ghcivk_image_slice_va(
            dst, r->dstSubresource.mipLevel, dl, dz) + dplane_off;
         if (mixed_blk) {
            uint32_t s_pitch = DIV_ROUND_UP(r->extent.width, sbw) * sbpb;
            uint32_t s_rows = DIV_ROUND_UP(r->extent.height, sbh);
            uint32_t dst_w = (sbw > 1u)
               ? DIV_ROUND_UP(r->extent.width, sbw) : (r->extent.width * dbw);
            uint32_t dst_h = (sbh > 1u)
               ? DIV_ROUND_UP(r->extent.height, sbh) : (r->extent.height * dbh);
            /* M-26: Clamp converted extent to the destination mip level bounds. */
            VkExtent3D dext = vk_image_mip_level_extent(&dst->vk,
                                                        r->dstSubresource.mipLevel);
            uint32_t max_dw = dext.width > (uint32_t)r->dstOffset.x
                                 ? dext.width - (uint32_t)r->dstOffset.x : 0u;
            uint32_t max_dh = dext.height > (uint32_t)r->dstOffset.y
                                 ? dext.height - (uint32_t)r->dstOffset.y : 0u;
            dst_w = MIN2(dst_w, max_dw);
            dst_h = MIN2(dst_h, max_dh);
            if (!dst_w || !dst_h)
               continue;
            uint32_t d_pitch = DIV_ROUND_UP(dst_w, dbw) * dbpb;
            uint64_t tmp_bytes = (uint64_t)s_pitch * s_rows;
            void *tmp_cpu = NULL;
            uint64_t tmp_va = 0;

            if (ghcivk_cmd_alloc_upload(cmd, tmp_bytes, 64u, &tmp_cpu,
                                        &tmp_va) != VK_SUCCESS)
               continue;

            GhciCmdCopyImageToBuffer i2b = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_IMAGE_TO_BUFFER, 10u, 0),
               .src_image_va_lo = (uint32_t)sva,
               .src_image_va_hi = (uint32_t)(sva >> 32),
               .dst_buffer_va_lo = (uint32_t)tmp_va,
               .dst_buffer_va_hi = (uint32_t)(tmp_va >> 32),
               .image_row_pitch = s_pitch_img,
               .buffer_row_pitch = s_pitch,
               .image_offset_xy = ((uint32_t)(uint16_t)r->srcOffset.x) |
                                  (((uint32_t)(uint16_t)r->srcOffset.y) << 16),
               .image_extent_xy = ((uint32_t)(uint16_t)r->extent.width) |
                                  (((uint32_t)(uint16_t)r->extent.height) << 16),
               .format_and_flags = (ghcivk_vk_to_ghci_format(s_vk_fmt) & 0xFFu) |
                                   (src->tiled ? (1u << 8) : 0u),
            };
            ghcivk_cmd_emit_pkt(cmd, &i2b, 10u);

            GhciCmdCopyBufferToImage b2i = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0),
               .src_buffer_va_lo = (uint32_t)tmp_va,
               .src_buffer_va_hi = (uint32_t)(tmp_va >> 32),
               .dst_image_va_lo = (uint32_t)dva,
               .dst_image_va_hi = (uint32_t)(dva >> 32),
               .buffer_row_pitch = d_pitch,
               .image_row_pitch = d_pitch_img,
               .image_offset_xy = ((uint32_t)(uint16_t)r->dstOffset.x) |
                                  (((uint32_t)(uint16_t)r->dstOffset.y) << 16),
               .image_extent_xy = ((uint32_t)(uint16_t)dst_w) |
                                  (((uint32_t)(uint16_t)dst_h) << 16),
               .format_and_flags = (ghcivk_vk_to_ghci_format(d_vk_fmt) & 0xFFu) |
                                   (dst->tiled ? (1u << 8) : 0u),
            };
            ghcivk_cmd_emit_pkt(cmd, &b2i, 10u);
            continue;
         }

         if (is_v11) {
            uint32_t aspect_bits = 0u;
            if (s_vk_fmt == VK_FORMAT_D24_UNORM_S8_UINT ||
                s_vk_fmt == VK_FORMAT_D32_SFLOAT_S8_UINT) {
               VkImageAspectFlags ds_mask =
                  r->srcSubresource.aspectMask &
                  (VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT);
               if (ds_mask == VK_IMAGE_ASPECT_DEPTH_BIT)
                  aspect_bits = 1u;
               else if (ds_mask == VK_IMAGE_ASPECT_STENCIL_BIT)
                  aspect_bits = 2u;
            }
            uint32_t samples_log2 = 0u;
            if (src->vk.samples == VK_SAMPLE_COUNT_2_BIT)
               samples_log2 = 1u;
            else if (src->vk.samples == VK_SAMPLE_COUNT_4_BIT)
               samples_log2 = 2u;
            GhciCmdCopyImage pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_IMAGE, 11u, 0),
               .src_va_lo = (uint32_t)sva,
               .src_va_hi = (uint32_t)(sva >> 32),
               .dst_va_lo = (uint32_t)dva,
               .dst_va_hi = (uint32_t)(dva >> 32),
               .src_pitch = s_pitch_img,
               .dst_pitch = d_pitch_img,
               .src_xy = ((uint32_t)(uint16_t)r->srcOffset.x) |
                         (((uint32_t)(uint16_t)r->srcOffset.y) << 16),
               .dst_xy = ((uint32_t)(uint16_t)r->dstOffset.x) |
                         (((uint32_t)(uint16_t)r->dstOffset.y) << 16),
               .extent = ((uint32_t)(uint16_t)r->extent.width) |
                         (((uint32_t)(uint16_t)r->extent.height) << 16),
               .format_and_flags =
                  (ghcivk_vk_to_ghci_format(s_vk_fmt) & 0xFFu) |
                  (src->tiled ? (1u << 8) : 0u) |
                  (dst->tiled ? (1u << 9) : 0u) |
                  (aspect_bits << 10) |
                  (samples_log2 << 12),
            };
            ghcivk_cmd_emit_pkt(cmd, &pkt, 11u);
            continue;
         }

         /* M-25: On GHCI 1.0, route single-aspect D/S image copies through
          * staging I2B + B2I with aspect header flags so the untouched aspect
          * is preserved. */
         uint8_t ds_hdr_flags = 0u;
         uint32_t ds_bpb = sbpb;
         uint32_t sx_scale = MAX2((uint32_t)src->vk.samples, 1u);
         uint32_t dx_scale = MAX2((uint32_t)dst->vk.samples, 1u);
         uint32_t max_scale = MAX2(sx_scale, dx_scale);
         uint32_t max_strip_w = 65535u / max_scale;

         if (ghcivk_ds_copy_aspect(s_vk_fmt, r->srcSubresource.aspectMask,
                                   &ds_hdr_flags, &ds_bpb)) {
            for (uint32_t x_off = 0; x_off < r->extent.width;
                 x_off += max_strip_w) {
               uint32_t strip_w = MIN2(r->extent.width - x_off, max_strip_w);
               uint32_t sx = (uint32_t)(r->srcOffset.x + (int32_t)x_off) * sx_scale;
               uint32_t dx = (uint32_t)(r->dstOffset.x + (int32_t)x_off) * dx_scale;
               uint32_t sw = strip_w * sx_scale;
               uint32_t row_bytes = sw * ds_bpb;
               uint64_t tmp_bytes = (uint64_t)row_bytes * r->extent.height;
               void *tmp_cpu = NULL;
               uint64_t tmp_va = 0;
               if (ghcivk_cmd_alloc_upload(cmd, tmp_bytes, 64u, &tmp_cpu,
                                           &tmp_va) != VK_SUCCESS)
                  continue;
               GhciCmdCopyImageToBuffer i2b = {
                  .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_IMAGE_TO_BUFFER, 10u,
                                             ds_hdr_flags),
                  .src_image_va_lo = (uint32_t)sva,
                  .src_image_va_hi = (uint32_t)(sva >> 32),
                  .dst_buffer_va_lo = (uint32_t)tmp_va,
                  .dst_buffer_va_hi = (uint32_t)(tmp_va >> 32),
                  .image_row_pitch = s_pitch_img,
                  .buffer_row_pitch = row_bytes,
                  .image_offset_xy = ((uint32_t)(uint16_t)sx) |
                                     (((uint32_t)(uint16_t)r->srcOffset.y) << 16),
                  .image_extent_xy = ((uint32_t)(uint16_t)sw) |
                                     (((uint32_t)(uint16_t)r->extent.height) << 16),
                  .format_and_flags = (ghcivk_vk_to_ghci_format(s_vk_fmt) & 0xFFu) |
                                      (src->tiled ? (1u << 8) : 0u),
               };
               ghcivk_cmd_emit_pkt(cmd, &i2b, 10u);
               GhciCmdCopyBufferToImage b2i = {
                  .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u,
                                             ds_hdr_flags),
                  .src_buffer_va_lo = (uint32_t)tmp_va,
                  .src_buffer_va_hi = (uint32_t)(tmp_va >> 32),
                  .dst_image_va_lo = (uint32_t)dva,
                  .dst_image_va_hi = (uint32_t)(dva >> 32),
                  .buffer_row_pitch = row_bytes,
                  .image_row_pitch = d_pitch_img,
                  .image_offset_xy = ((uint32_t)(uint16_t)dx) |
                                     (((uint32_t)(uint16_t)r->dstOffset.y) << 16),
                  .image_extent_xy = ((uint32_t)(uint16_t)sw) |
                                     (((uint32_t)(uint16_t)r->extent.height) << 16),
                  .format_and_flags = (ghcivk_vk_to_ghci_format(d_vk_fmt) & 0xFFu) |
                                      (dst->tiled ? (1u << 8) : 0u),
               };
               ghcivk_cmd_emit_pkt(cmd, &b2i, 10u);
            }
            continue;
         }

         for (uint32_t x_off = 0; x_off < r->extent.width;
              x_off += max_strip_w) {
            uint32_t strip_w = MIN2(r->extent.width - x_off, max_strip_w);
            uint32_t sx = (uint32_t)(r->srcOffset.x + (int32_t)x_off) * sx_scale;
            uint32_t dx = (uint32_t)(r->dstOffset.x + (int32_t)x_off) * dx_scale;
            uint32_t sw = strip_w * sx_scale;
            GhciCmdCopyImage pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_IMAGE, 11u, 0),
               .src_va_lo = (uint32_t)sva,
               .src_va_hi = (uint32_t)(sva >> 32),
               .dst_va_lo = (uint32_t)dva,
               .dst_va_hi = (uint32_t)(dva >> 32),
               .src_pitch = s_pitch_img,
               .dst_pitch = d_pitch_img,
               .src_xy = ((uint32_t)(uint16_t)sx) |
                         (((uint32_t)(uint16_t)r->srcOffset.y) << 16),
               .dst_xy = ((uint32_t)(uint16_t)dx) |
                         (((uint32_t)(uint16_t)r->dstOffset.y) << 16),
               .extent = ((uint32_t)(uint16_t)sw) |
                         (((uint32_t)(uint16_t)r->extent.height) << 16),
               .format_and_flags =
                  (ghcivk_vk_to_ghci_format(s_vk_fmt) & 0xFFu) |
                  (src->tiled ? (1u << 8) : 0u) |
                  (dst->tiled ? (1u << 9) : 0u),
            };
            ghcivk_cmd_emit_pkt(cmd, &pkt, 11u);
         }
      }
   }
}

static bool
ghcivk_ds_copy_aspect(VkFormat fmt, VkImageAspectFlags aspect,
                      uint8_t *hdr_flags, uint32_t *buf_bpb)
{
   *hdr_flags = 0u;
   if (fmt == VK_FORMAT_D24_UNORM_S8_UINT ||
       fmt == VK_FORMAT_D32_SFLOAT_S8_UINT) {
      VkImageAspectFlags ds =
         aspect & (VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT);
      if (ds == VK_IMAGE_ASPECT_DEPTH_BIT) {
         *hdr_flags = 1u;
         *buf_bpb = 4u;
         return true;
      }
      if (ds == VK_IMAGE_ASPECT_STENCIL_BIT) {
         *hdr_flags = 2u;
         *buf_bpb = 1u;
         return true;
      }
   }
   return false;
}

static void
ghcivk_pack_ds_aspect_pixel(VkFormat fmt, uint8_t hdr_flags, float depth,
                            uint32_t stencil, uint8_t *pixel)
{
   if (hdr_flags == 1u) {
      if (fmt == VK_FORMAT_D32_SFLOAT_S8_UINT) {
         memcpy(pixel, &depth, 4u);
      } else {
         uint32_t z24 =
            (uint32_t)lroundf(CLAMP(depth, 0.0f, 1.0f) * 16777215.0f);
         memcpy(pixel, &z24, 4u);
      }
   } else {
      pixel[0] = (uint8_t)stencil;
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdCopyBufferToImage2(VkCommandBuffer commandBuffer,
                             const VkCopyBufferToImageInfo2 *pInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_buffer, src, pInfo->srcBuffer);
   VK_FROM_HANDLE(ghcivk_image, dst, pInfo->dstImage);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (src->mem)
      ghcivk_cmd_buffer_add_bo(cmd, src->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   for (uint32_t i = 0; i < pInfo->regionCount; i++) {
      const VkBufferImageCopy2 *r = &pInfo->pRegions[i];
      if (r->imageExtent.width == 0 || r->imageExtent.height == 0 ||
          r->imageExtent.depth == 0)
         continue;

      /* M-11: Resolve multi-planar destination plane to per-plane VA/pitch/fmt. */
      uint64_t plane_off = 0;
      uint32_t img_pitch = 0;
      VkFormat plane_vk_fmt = dst->vk.format;
      ghcivk_resolve_copy_plane(dst, r->imageSubresource.mipLevel,
                                r->imageSubresource.aspectMask,
                                &plane_off, &img_pitch, &plane_vk_fmt);
      enum pipe_format pf = vk_format_to_pipe_format(plane_vk_fmt);
      uint32_t bw = MAX2(util_format_get_blockwidth(pf), 1u);
      uint32_t bh = MAX2(util_format_get_blockheight(pf), 1u);
      uint32_t bpb = util_format_get_blocksize(pf);
      uint8_t hdr_flags = 0u;
      ghcivk_ds_copy_aspect(plane_vk_fmt, r->imageSubresource.aspectMask,
                            &hdr_flags, &bpb);
      uint32_t row_texels = r->bufferRowLength ? r->bufferRowLength
                                               : r->imageExtent.width;
      uint32_t col_texels = r->bufferImageHeight ? r->bufferImageHeight
                                                 : r->imageExtent.height;
      uint32_t buf_pitch = DIV_ROUND_UP(row_texels, bw) * bpb;
      uint64_t buf_slice = (uint64_t)buf_pitch * DIV_ROUND_UP(col_texels, bh);
      uint32_t slices = MAX2(r->imageExtent.depth, 1u);
      uint32_t layers = MAX2(r->imageSubresource.layerCount, 1u);

      for (uint32_t l = 0; l < layers; l++) {
         for (uint32_t z = 0; z < slices; z++) {
            uint64_t bva = src->gpu_va + r->bufferOffset +
                           buf_slice * (layers > 1 ? l : z);
            uint64_t iva = ghcivk_image_slice_va(
               dst, r->imageSubresource.mipLevel,
               r->imageSubresource.baseArrayLayer + l,
               (uint32_t)r->imageOffset.z + z) + plane_off;
            GhciCmdCopyBufferToImage pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u,
                                          hdr_flags),
               .src_buffer_va_lo = (uint32_t)bva,
               .src_buffer_va_hi = (uint32_t)(bva >> 32),
               .dst_image_va_lo = (uint32_t)iva,
               .dst_image_va_hi = (uint32_t)(iva >> 32),
               .buffer_row_pitch = buf_pitch,
               .image_row_pitch = img_pitch,
               .image_offset_xy =
                  ((uint32_t)(uint16_t)r->imageOffset.x) |
                  (((uint32_t)(uint16_t)r->imageOffset.y) << 16),
               .image_extent_xy =
                  ((uint32_t)(uint16_t)r->imageExtent.width) |
                  (((uint32_t)(uint16_t)r->imageExtent.height) << 16),
               .format_and_flags = (ghcivk_vk_to_ghci_format(plane_vk_fmt) & 0xFFu) |
                                   (dst->tiled ? (1u << 8) : 0u),
            };
            ghcivk_cmd_emit_pkt(cmd, &pkt, 10u);
         }
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdCopyImageToBuffer2(VkCommandBuffer commandBuffer,
                             const VkCopyImageToBufferInfo2 *pInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_image, src, pInfo->srcImage);
   VK_FROM_HANDLE(ghcivk_buffer, dst, pInfo->dstBuffer);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (src->mem)
      ghcivk_cmd_buffer_add_bo(cmd, src->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   for (uint32_t i = 0; i < pInfo->regionCount; i++) {
      const VkBufferImageCopy2 *r = &pInfo->pRegions[i];
      if (r->imageExtent.width == 0 || r->imageExtent.height == 0 ||
          r->imageExtent.depth == 0)
         continue;

      /* M-11: Resolve multi-planar source plane to per-plane VA/pitch/fmt. */
      uint64_t plane_off = 0;
      uint32_t img_pitch = 0;
      VkFormat plane_vk_fmt = src->vk.format;
      ghcivk_resolve_copy_plane(src, r->imageSubresource.mipLevel,
                                r->imageSubresource.aspectMask,
                                &plane_off, &img_pitch, &plane_vk_fmt);
      enum pipe_format pf = vk_format_to_pipe_format(plane_vk_fmt);
      uint32_t bw = MAX2(util_format_get_blockwidth(pf), 1u);
      uint32_t bh = MAX2(util_format_get_blockheight(pf), 1u);
      uint32_t bpb = util_format_get_blocksize(pf);
      uint8_t hdr_flags = 0u;
      ghcivk_ds_copy_aspect(plane_vk_fmt, r->imageSubresource.aspectMask,
                            &hdr_flags, &bpb);
      uint32_t row_texels = r->bufferRowLength ? r->bufferRowLength
                                               : r->imageExtent.width;
      uint32_t col_texels = r->bufferImageHeight ? r->bufferImageHeight
                                                 : r->imageExtent.height;
      uint32_t buf_pitch = DIV_ROUND_UP(row_texels, bw) * bpb;
      uint64_t buf_slice = (uint64_t)buf_pitch * DIV_ROUND_UP(col_texels, bh);
      uint32_t slices = MAX2(r->imageExtent.depth, 1u);
      uint32_t layers = MAX2(r->imageSubresource.layerCount, 1u);

      for (uint32_t l = 0; l < layers; l++) {
         for (uint32_t z = 0; z < slices; z++) {
            uint64_t iva = ghcivk_image_slice_va(
               src, r->imageSubresource.mipLevel,
               r->imageSubresource.baseArrayLayer + l,
               (uint32_t)r->imageOffset.z + z) + plane_off;
            uint64_t bva = dst->gpu_va + r->bufferOffset +
                           buf_slice * (layers > 1 ? l : z);
            GhciCmdCopyImageToBuffer pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_IMAGE_TO_BUFFER, 10u,
                                          hdr_flags),
               .src_image_va_lo = (uint32_t)iva,
               .src_image_va_hi = (uint32_t)(iva >> 32),
               .dst_buffer_va_lo = (uint32_t)bva,
               .dst_buffer_va_hi = (uint32_t)(bva >> 32),
               .image_row_pitch = img_pitch,
               .buffer_row_pitch = buf_pitch,
               .image_offset_xy =
                  ((uint32_t)(uint16_t)r->imageOffset.x) |
                  (((uint32_t)(uint16_t)r->imageOffset.y) << 16),
               .image_extent_xy =
                  ((uint32_t)(uint16_t)r->imageExtent.width) |
                  (((uint32_t)(uint16_t)r->imageExtent.height) << 16),
               .format_and_flags = (ghcivk_vk_to_ghci_format(plane_vk_fmt) & 0xFFu) |
                                   (src->tiled ? (1u << 8) : 0u),
            };
            ghcivk_cmd_emit_pkt(cmd, &pkt, 10u);
         }
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBlitImage2(VkCommandBuffer commandBuffer,
                     const VkBlitImageInfo2 *pBlitImageInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_image, src, pBlitImageInfo->srcImage);
   VK_FROM_HANDLE(ghcivk_image, dst, pBlitImageInfo->dstImage);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (src->mem)
      ghcivk_cmd_buffer_add_bo(cmd, src->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   /* M-13: Linear filter on integer formats raises INVALID_OP on HW; force NEAREST. */
   bool is_int = util_format_is_pure_integer(vk_format_to_pipe_format(src->vk.format)) ||
                 util_format_is_pure_integer(vk_format_to_pipe_format(dst->vk.format));
   uint32_t filter = (!is_int && pBlitImageInfo->filter == VK_FILTER_LINEAR) ? 1u : 0u;
   for (uint32_t i = 0; i < pBlitImageInfo->regionCount; i++) {
      const VkImageBlit2 *r = &pBlitImageInfo->pRegions[i];
      if (r->srcOffsets[0].x == r->srcOffsets[1].x ||
          r->srcOffsets[0].y == r->srcOffsets[1].y ||
          r->dstOffsets[0].x == r->dstOffsets[1].x ||
          r->dstOffsets[0].y == r->dstOffsets[1].y)
         continue;
      const struct ghcivk_image_level *slv =
         &src->levels[r->srcSubresource.mipLevel];
      const struct ghcivk_image_level *dlv =
         &dst->levels[r->dstSubresource.mipLevel];
      uint32_t layers = MAX2(r->srcSubresource.layerCount, 1u);
      uint32_t src_z0 = (uint32_t)MIN2(r->srcOffsets[0].z, r->srcOffsets[1].z);
      uint32_t src_z1 = (uint32_t)MAX2(r->srcOffsets[0].z, r->srcOffsets[1].z);
      uint32_t dst_z0 = (uint32_t)MIN2(r->dstOffsets[0].z, r->dstOffsets[1].z);
      uint32_t dst_z1 = (uint32_t)MAX2(r->dstOffsets[0].z, r->dstOffsets[1].z);
      uint32_t slices =
         (dst->vk.image_type == VK_IMAGE_TYPE_3D ||
          src->vk.image_type == VK_IMAGE_TYPE_3D)
            ? MAX2(dst_z1 - dst_z0, 1u)
            : 1u;

      for (uint32_t l = 0; l < layers; l++) {
         for (uint32_t z = 0; z < slices; z++) {
            uint32_t sz =
               (src->vk.image_type == VK_IMAGE_TYPE_3D)
                  ? (src_z0 +
                     (slices > 1u ? (z * MAX2(src_z1 - src_z0, 1u)) / slices
                                  : 0u))
                  : (uint32_t)r->srcOffsets[0].z;
            uint32_t dz = (dst->vk.image_type == VK_IMAGE_TYPE_3D)
                             ? (dst_z0 + z)
                             : (uint32_t)r->dstOffsets[0].z;
            uint64_t sva = ghcivk_image_slice_va(
               src, r->srcSubresource.mipLevel,
               r->srcSubresource.baseArrayLayer + l, sz);
            uint64_t dva = ghcivk_image_slice_va(
               dst, r->dstSubresource.mipLevel,
               r->dstSubresource.baseArrayLayer + l, dz);
            GhciCmdBlit pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_BLIT, 12u, 0),
               .src_va_lo = (uint32_t)sva,
               .src_va_hi = (uint32_t)(sva >> 32),
               .dst_va_lo = (uint32_t)dva,
               .dst_va_hi = (uint32_t)(dva >> 32),
               .src_pitch = slv->row_pitch,
               .dst_pitch = dlv->row_pitch,
               .src_min_xy = ((uint32_t)(uint16_t)r->srcOffsets[0].x) |
                             (((uint32_t)(uint16_t)r->srcOffsets[0].y) << 16),
               .src_max_xy = ((uint32_t)(uint16_t)r->srcOffsets[1].x) |
                             (((uint32_t)(uint16_t)r->srcOffsets[1].y) << 16),
               .dst_min_xy = ((uint32_t)(uint16_t)r->dstOffsets[0].x) |
                             (((uint32_t)(uint16_t)r->dstOffsets[0].y) << 16),
               .dst_max_xy = ((uint32_t)(uint16_t)r->dstOffsets[1].x) |
                             (((uint32_t)(uint16_t)r->dstOffsets[1].y) << 16),
               .formats_and_filter = (ghcivk_vk_to_ghci_format(src->vk.format) & 0xFFu) |
                                     ((ghcivk_vk_to_ghci_format(dst->vk.format) & 0xFFu) << 8) |
                                     (filter << 16) |
                                     (src->tiled ? (1u << 17) : 0u) |
                                     (dst->tiled ? (1u << 18) : 0u),
            };
            ghcivk_cmd_emit_pkt(cmd, &pkt, 12u);
         }
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdResolveImage2(VkCommandBuffer commandBuffer,
                        const VkResolveImageInfo2 *pResolveImageInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_image, src, pResolveImageInfo->srcImage);
   VK_FROM_HANDLE(ghcivk_image, dst, pResolveImageInfo->dstImage);

   ghcivk_emit_preamble_inval(cmd, false, true);

   if (src->mem)
      ghcivk_cmd_buffer_add_bo(cmd, src->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   uint32_t sample_code = (src->vk.samples == 4) ? 2u : 1u;
   /* M-15: Integer resolve MUST use mode 3 (Sample Zero); Average raises INVALID_OP. */
   uint32_t resolve_mode =
      util_format_is_pure_integer(vk_format_to_pipe_format(dst->vk.format))
         ? 3u
         : 0u;
   for (uint32_t i = 0; i < pResolveImageInfo->regionCount; i++) {
      const VkImageResolve2 *r = &pResolveImageInfo->pRegions[i];
      if (r->extent.width == 0 || r->extent.height == 0 ||
          r->extent.depth == 0)
         continue;
      const struct ghcivk_image_level *slv =
         &src->levels[r->srcSubresource.mipLevel];
      const struct ghcivk_image_level *dlv =
         &dst->levels[r->dstSubresource.mipLevel];
      uint32_t layers = MAX2(r->srcSubresource.layerCount, 1u);

      for (uint32_t l = 0; l < layers; l++) {
         uint64_t sva = ghcivk_image_slice_va(
            src, r->srcSubresource.mipLevel,
            r->srcSubresource.baseArrayLayer + l, (uint32_t)r->srcOffset.z);
         uint64_t dva = ghcivk_image_slice_va(
            dst, r->dstSubresource.mipLevel,
            r->dstSubresource.baseArrayLayer + l, (uint32_t)r->dstOffset.z);
         GhciCmdResolveImage pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_RESOLVE_IMAGE, 11u, 0),
            .src_va_lo = (uint32_t)sva,
            .src_va_hi = (uint32_t)(sva >> 32),
            .dst_va_lo = (uint32_t)dva,
            .dst_va_hi = (uint32_t)(dva >> 32),
            .src_pitch = slv->row_pitch,
            .dst_pitch = dlv->row_pitch,
            .src_offset_xy = ((uint32_t)(uint16_t)r->srcOffset.x) |
                             (((uint32_t)(uint16_t)r->srcOffset.y) << 16),
            .dst_offset_xy = ((uint32_t)(uint16_t)r->dstOffset.x) |
                             (((uint32_t)(uint16_t)r->dstOffset.y) << 16),
            .extent_xy = ((uint32_t)(uint16_t)r->extent.width) |
                         (((uint32_t)(uint16_t)r->extent.height) << 16),
            .params = (ghcivk_vk_to_ghci_format(dst->vk.format) & 0xFFu) |
                      ((resolve_mode & 3u) << 8) |
                      (sample_code << 10),
         };
         ghcivk_cmd_emit_pkt(cmd, &pkt, 11u);
      }
   }
}

static void
ghcivk_clear_image_rect(struct ghcivk_cmd_buffer *cmd,
                        const struct ghcivk_image *img, uint32_t mip,
                        uint32_t layer, uint32_t z, uint32_t x, uint32_t y,
                        uint32_t w, uint32_t h, const void *pixel,
                        uint32_t bpp, uint8_t copy_flags)
{
   const struct ghcivk_image_level *lv = &img->levels[mip];
   uint64_t iva = ghcivk_image_slice_va(img, mip, layer, z);
   /* M-25: Multisampled images lay out samples consecutively per row. */
   uint32_t samples = MAX2((uint32_t)img->vk.samples, 1u);
   uint32_t sx = x * samples;
   uint32_t sw = w * samples;

   if (copy_flags == 0u && !img->tiled &&
       (bpp == 4u || bpp == 1u || bpp == 2u) && sx == 0 &&
       y == 0 && (uint64_t)sw * bpp == lv->row_pitch && (lv->slice_size % 4u) == 0) {
      uint32_t pat = 0;
      if (bpp == 4u)
         memcpy(&pat, pixel, 4u);
      else if (bpp == 2u) {
         uint16_t v = *(const uint16_t *)pixel;
         pat = (uint32_t)v | ((uint32_t)v << 16);
      } else {
         uint8_t v = *(const uint8_t *)pixel;
         pat = (uint32_t)v * 0x01010101u;
      }
      GhciCmdFillBuffer pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_FILL_BUFFER, 5u, 0),
         .dst_va_lo = (uint32_t)iva,
         .dst_va_hi = (uint32_t)(iva >> 32),
         .size_bytes = (uint32_t)lv->slice_size,
         .pattern_data = pat,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
      return;
   }

   uint32_t max_strip_w = 65535u;
   for (uint32_t rx = 0; rx < sw; rx += max_strip_w) {
      uint32_t cur_w = MIN2(sw - rx, max_strip_w);
      uint32_t row_bytes = cur_w * bpp;
      uint32_t max_rows = MAX2(GHCIVK_UPLOAD_BO_SZ / MAX2(row_bytes, 1u), 1u);
      uint32_t strip_rows = MIN2(h, max_rows);
      void *cpu = NULL;
      uint64_t bva = 0;
      if (ghcivk_cmd_alloc_upload(cmd, (uint64_t)row_bytes * strip_rows, 64u,
                                  &cpu, &bva) != VK_SUCCESS)
         return;

      uint8_t *dst_p = cpu;
      for (uint32_t i = 0; i < cur_w * strip_rows; i++) {
         memcpy(dst_p, pixel, bpp);
         dst_p += bpp;
      }

      for (uint32_t ry = 0; ry < h; ry += strip_rows) {
         uint32_t cur_h = MIN2(strip_rows, h - ry);
         GhciCmdCopyBufferToImage pkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u,
                                       copy_flags),
            .src_buffer_va_lo = (uint32_t)bva,
            .src_buffer_va_hi = (uint32_t)(bva >> 32),
            .dst_image_va_lo = (uint32_t)iva,
            .dst_image_va_hi = (uint32_t)(iva >> 32),
            .buffer_row_pitch = row_bytes,
            .image_row_pitch = lv->row_pitch,
            .image_offset_xy = ((sx + rx) & 0xFFFFu) | (((y + ry) & 0xFFFFu) << 16),
            .image_extent_xy = (cur_w & 0xFFFFu) | ((cur_h & 0xFFFFu) << 16),
            .format_and_flags = (ghcivk_vk_to_ghci_format(img->vk.format) & 0xFFu) |
                                (img->tiled ? (1u << 8) : 0u),
         };
         ghcivk_cmd_emit_pkt(cmd, &pkt, 10u);
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdClearColorImage(VkCommandBuffer commandBuffer, VkImage _image,
                          VkImageLayout imageLayout,
                          const VkClearColorValue *pColor, uint32_t rangeCount,
                          const VkImageSubresourceRange *pRanges)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_image, img, _image);

   if (img->mem)
      ghcivk_cmd_buffer_add_bo(cmd, img->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   enum pipe_format pf = vk_format_to_pipe_format(img->vk.format);
   uint32_t bpp = util_format_get_blocksize(pf);
   uint8_t pixel[16] = {0};
   util_format_pack_rgba(pf, pixel, pColor->uint32, 1);

   for (uint32_t i = 0; i < rangeCount; i++) {
      const VkImageSubresourceRange *r = &pRanges[i];
      uint32_t levels = vk_image_subresource_level_count(&img->vk, r);
      uint32_t layers = vk_image_subresource_layer_count(&img->vk, r);
      for (uint32_t ml = 0; ml < levels; ml++) {
         uint32_t mip = r->baseMipLevel + ml;
         VkExtent3D e = vk_image_mip_level_extent(&img->vk, mip);
         for (uint32_t al = 0; al < layers; al++) {
            for (uint32_t z = 0; z < e.depth; z++) {
               ghcivk_clear_image_rect(cmd, img, mip, r->baseArrayLayer + al,
                                       z, 0, 0, e.width, e.height, pixel, bpp,
                                       0u);
            }
         }
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdClearDepthStencilImage(VkCommandBuffer commandBuffer, VkImage _image,
                                 VkImageLayout imageLayout,
                                 const VkClearDepthStencilValue *pDepthStencil,
                                 uint32_t rangeCount,
                                 const VkImageSubresourceRange *pRanges)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_image, img, _image);

   if (img->mem)
      ghcivk_cmd_buffer_add_bo(cmd, img->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   enum pipe_format pf = vk_format_to_pipe_format(img->vk.format);
   uint32_t fmt_bpp = util_format_get_blocksize(pf);

   for (uint32_t i = 0; i < rangeCount; i++) {
      const VkImageSubresourceRange *r = &pRanges[i];
      uint8_t hdr_flags = 0u;
      uint32_t bpp = fmt_bpp;
      uint8_t pixel[16] = {0};

      if (ghcivk_ds_copy_aspect(img->vk.format, r->aspectMask, &hdr_flags,
                                &bpp)) {
         ghcivk_pack_ds_aspect_pixel(img->vk.format, hdr_flags,
                                     pDepthStencil->depth,
                                     pDepthStencil->stencil, pixel);
      } else {
         if (util_format_has_depth(util_format_description(pf)))
            util_format_pack_z_float(pf, pixel, &pDepthStencil->depth, 1);
         if (util_format_has_stencil(util_format_description(pf))) {
            uint8_t s = (uint8_t)pDepthStencil->stencil;
            util_format_pack_s_8uint(pf, pixel, &s, 1);
         }
      }

      uint32_t levels = vk_image_subresource_level_count(&img->vk, r);
      uint32_t layers = vk_image_subresource_layer_count(&img->vk, r);
      for (uint32_t ml = 0; ml < levels; ml++) {
         uint32_t mip = r->baseMipLevel + ml;
         VkExtent3D e = vk_image_mip_level_extent(&img->vk, mip);
         for (uint32_t al = 0; al < layers; al++) {
            for (uint32_t z = 0; z < e.depth; z++) {
               ghcivk_clear_image_rect(cmd, img, mip, r->baseArrayLayer + al,
                                       z, 0, 0, e.width, e.height, pixel, bpp,
                                       hdr_flags);
            }
         }
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdClearAttachments(VkCommandBuffer commandBuffer,
                           uint32_t attachmentCount,
                           const VkClearAttachment *pAttachments,
                           uint32_t rectCount, const VkClearRect *pRects)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   if (!cmd->in_render_pass) {
      if (cmd->vk.level == VK_COMMAND_BUFFER_LEVEL_SECONDARY) {
         uint32_t chunk_idx =
            util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk);
         cmd->seal_chunk = true;
         for (uint32_t a = 0; a < attachmentCount; a++) {
            for (uint32_t r = 0; r < rectCount; r++) {
               struct ghcivk_sec_clear entry = {
                  .chunk_idx = chunk_idx,
                  .att = pAttachments[a],
                  .rect = pRects[r],
               };
               util_dynarray_append(&cmd->sec_clears, entry);
            }
         }
      }
      return;
   }

   if (cmd->rp_skipped || !attachmentCount || !rectCount)
      return;

   /* M-02 & M-08: Scoping matrix (§7.3) forbids 0x40..0x46 transfer packets
    * inside an open render pass. Instead, split the render pass:
    *   1. Patch the currently open RP descriptor so closing it stores all
    *      attachments and defers resolves to the real vkCmdEndRendering.
    *   2. Emit CMD_END_RENDER_PASS.
    *   3. For each clear rect, run a scissored clear render pass
    *      (CMD_BEGIN_RENDER_PASS + CMD_END_RENDER_PASS) covering all active
    *      multiview views or the requested layer range.
    *   4. Re-open the original render pass with LOAD_OP_LOAD and original
    *      store/resolve ops. */
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);

   uint32_t clear_flags = 0;
   uint32_t color_clear0 = 0;
   uint32_t depth_clear = 0;
   uint32_t stencil_clear = 0;
   VkClearColorValue clear_table[8];
   memset(clear_table, 0, sizeof(clear_table));
   bool need_clear_table = false;

   for (uint32_t a = 0; a < attachmentCount; a++) {
      const VkClearAttachment *att = &pAttachments[a];
      if (att->aspectMask & VK_IMAGE_ASPECT_COLOR_BIT) {
         uint32_t idx = att->colorAttachment;
         if (idx >= cmd->rp.color_count || !cmd->rp.color_va[idx])
            continue;
         clear_flags |= (1u << idx);
         clear_table[idx] = att->clearValue.color;
         if (idx == 0) {
            VkFormat cf = cmd->rp.color_fmt[0];
            color_clear0 = ghcivk_pack_clear_rgba8(&att->clearValue.color, cf);
            if (cf != VK_FORMAT_R8G8B8A8_UNORM &&
                cf != VK_FORMAT_R8G8B8A8_SRGB &&
                cf != VK_FORMAT_B8G8R8A8_UNORM &&
                cf != VK_FORMAT_B8G8R8A8_SRGB &&
                cf != VK_FORMAT_R32_SFLOAT &&
                cf != VK_FORMAT_R32_UINT &&
                cf != VK_FORMAT_R32_SINT)
               need_clear_table = true;
         } else {
            need_clear_table = true;
         }
      }
      if ((att->aspectMask & VK_IMAGE_ASPECT_DEPTH_BIT) && cmd->rp.ds_va) {
         clear_flags |= (1u << 8);
         memcpy(&depth_clear, &att->clearValue.depthStencil.depth,
                sizeof(depth_clear));
      }
      if ((att->aspectMask & VK_IMAGE_ASPECT_STENCIL_BIT) && cmd->rp.ds_va) {
         clear_flags |= (1u << 9);
         stencil_clear = att->clearValue.depthStencil.stencil & 0xFFu;
      }
   }

   if (!clear_flags)
      return;

   bool any_valid_rect = false;
   for (uint32_t r = 0; r < rectCount; r++) {
      if (pRects[r].rect.extent.width > 0 && pRects[r].rect.extent.height > 0) {
         any_valid_rect = true;
         break;
      }
   }
   if (!any_valid_rect)
      return;

   /* Step 1: Patch the open pass's uploaded descriptor to preserve drawn
    * pixels and defer resolves until the final CmdEndRendering. */
   if (cmd->rp.current_rp_cpu) {
      GhciRenderPassDesc *cur = cmd->rp.current_rp_cpu;
      for (uint32_t i = 0; i < cmd->rp.color_count; i++) {
         if (cmd->rp.color_va[i])
            cur->colors[i].ops = (cur->colors[i].ops & 0x3u) | (0u << 2);
      }
      if (cmd->rp.ds_va) {
         uint8_t dload = cur->depth_stencil.ops & 0x3u;
         uint8_t sload = (cur->depth_stencil.ops >> 4) & 0x3u;
         cur->depth_stencil.ops = dload | (0u << 2) | (sload << 4) | (0u << 6);
      }
      ghcivk_rp_desc_drop_resolves(
         cur, (cur->reserved0 & GHCI_RP_FLAG_HAS_EXT)
                 ? cmd->rp.current_rp_cpu : NULL);
   }

   /* Step 2: Close the active render pass cleanly. */
   GhciCmdEndRenderPass end_pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0),
   };
   ghcivk_cmd_emit_pkt(cmd, &end_pkt, 1u);

   uint64_t ct_va = 0;
   if (need_clear_table) {
      void *ct_cpu = NULL;
      if (ghcivk_cmd_alloc_upload(cmd, sizeof(clear_table), 64u, &ct_cpu,
                                  &ct_va) == VK_SUCCESS)
         memcpy(ct_cpu, clear_table, sizeof(clear_table));
   }

   /* Step 3: Emit scissored clear render pass(es) per rect. */
   for (uint32_t r = 0; r < rectCount; r++) {
      const VkClearRect *rect = &pRects[r];
      if (!rect->rect.extent.width || !rect->rect.extent.height)
         continue;

      uint32_t rx = (uint32_t)MAX2(rect->rect.offset.x, 0);
      uint32_t ry = (uint32_t)MAX2(rect->rect.offset.y, 0);
      uint32_t rw = rect->rect.extent.width;
      uint32_t rh = rect->rect.extent.height;
      if (rx >= cmd->rp.width || ry >= cmd->rp.height)
         continue;
      rw = MIN2(rw, cmd->rp.width - rx);
      rh = MIN2(rh, cmd->rp.height - ry);
      if (!rw || !rh)
         continue;

      bool use_mv = (cmd->rp.view_mask != 0);
      uint32_t base_layer = use_mv ? 0u : rect->baseArrayLayer;
      uint32_t layer_cnt = use_mv ? (uint32_t)cmd->rp.layers
                                  : MAX2(rect->layerCount, 1u);
      uint32_t passes = (!use_mv && !is_v11) ? layer_cnt : 1u;

      for (uint32_t p = 0; p < passes; p++) {
         uint32_t cur_base = base_layer + p;
         uint16_t cur_layers = (!use_mv && !is_v11) ? 1u : (uint16_t)layer_cnt;
         bool clr_ext = is_v11 && (cur_layers > 1u || use_mv);
         size_t clr_sz = clr_ext ? sizeof(GhciRenderPassDescExt)
                                 : sizeof(GhciRenderPassDesc);
         void *clr_cpu = NULL;
         uint64_t clr_va = 0;
         if (ghcivk_cmd_alloc_upload(cmd, clr_sz, 64u, &clr_cpu, &clr_va) !=
             VK_SUCCESS)
            continue;

         memset(clr_cpu, 0, clr_sz);
         GhciRenderPassDesc *crp = clr_cpu;
         *crp = cmd->rp.saved_desc;
         crp->reserved0 =
            (crp->reserved0 & ~GHCI_RP_FLAG_HAS_EXT) |
            (clr_ext ? GHCI_RP_FLAG_HAS_EXT : 0u);
         crp->layers = cur_layers;
         crp->clear_color_table_va = ct_va;
         ghcivk_rp_desc_drop_resolves(crp, NULL);

         for (uint32_t i = 0; i < cmd->rp.color_count; i++) {
            if (!cmd->rp.color_va[i])
               continue;
            crp->colors[i].image_va =
               cmd->rp.color_va[i] +
               cmd->rp.color_layer_stride[i] * (uint64_t)cur_base;
            uint8_t lop = (clear_flags & (1u << i)) ? 1u : 0u;
            crp->colors[i].ops = lop | (0u << 2);
         }
         if (cmd->rp.ds_va) {
            crp->depth_stencil.depth_stencil_va =
               cmd->rp.ds_va + cmd->rp.ds_layer_stride * (uint64_t)cur_base;
            uint8_t dlop = (clear_flags & (1u << 8)) ? 1u : 0u;
            uint8_t slop = (clear_flags & (1u << 9)) ? 1u : 0u;
            crp->depth_stencil.ops = dlop | (0u << 2) | (slop << 4) | (0u << 6);
         }
         if (clr_ext) {
            GhciRenderPassDescExt *ce = clr_cpu;
            *ce = cmd->rp.saved_ext;
            ce->base = *crp;
            ce->view_mask = use_mv ? cmd->rp.view_mask : 0u;
            ghcivk_rp_desc_drop_resolves(&ce->base, ce);
         }

         GhciCmdBeginRenderPass bpkt = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
            .render_pass_desc_va_lo = (uint32_t)clr_va,
            .render_pass_desc_va_hi = (uint32_t)(clr_va >> 32),
            .render_area_offset = (rx & 0xFFFFu) | ((ry & 0xFFFFu) << 16),
            .render_area_extent = (rw & 0xFFFFu) | ((rh & 0xFFFFu) << 16),
            .color_clear_rgba = color_clear0,
            .depth_clear_value = depth_clear,
            .stencil_clear_value = stencil_clear,
            .flags = clear_flags,
         };
         ghcivk_cmd_emit_pkt(cmd, &bpkt, 10u);
         ghcivk_cmd_emit_pkt(cmd, &end_pkt, 1u);
      }
   }

   /* Step 4: Reopen the original render pass with LOAD_OP_LOAD and original
    * store / resolve ops. */
   bool orig_ext = (cmd->rp.saved_desc.reserved0 & GHCI_RP_FLAG_HAS_EXT) != 0;
   size_t reopen_sz = orig_ext ? sizeof(GhciRenderPassDescExt)
                               : sizeof(GhciRenderPassDesc);
   void *reopen_cpu = NULL;
   uint64_t reopen_va = 0;
   if (ghcivk_cmd_alloc_upload(cmd, reopen_sz, 64u, &reopen_cpu, &reopen_va) !=
       VK_SUCCESS)
      return;

   if (orig_ext)
      memcpy(reopen_cpu, &cmd->rp.saved_ext, sizeof(GhciRenderPassDescExt));
   else
      memcpy(reopen_cpu, &cmd->rp.saved_desc, sizeof(GhciRenderPassDesc));

   GhciRenderPassDesc *rrp = reopen_cpu;
   rrp->clear_color_table_va = 0;
   for (uint32_t i = 0; i < cmd->rp.color_count; i++) {
      if (cmd->rp.color_va[i])
         rrp->colors[i].ops = 0u | (rrp->colors[i].ops & 0xCu);
   }
   if (cmd->rp.ds_va) {
      uint8_t dstore = (rrp->depth_stencil.ops >> 2) & 0x3u;
      uint8_t sstore = (rrp->depth_stencil.ops >> 6) & 0x3u;
      rrp->depth_stencil.ops = 0u | (dstore << 2) | (0u << 4) | (sstore << 6);
   }
   cmd->rp.current_rp_cpu = reopen_cpu;

   GhciCmdBeginRenderPass rpkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
      .render_pass_desc_va_lo = (uint32_t)reopen_va,
      .render_pass_desc_va_hi = (uint32_t)(reopen_va >> 32),
      .render_area_offset =
         ((uint32_t)cmd->rp.off_x) | (((uint32_t)cmd->rp.off_y) << 16),
      .render_area_extent =
         ((uint32_t)cmd->rp.ext_w) | (((uint32_t)cmd->rp.ext_h) << 16),
      .flags = 0,
   };
   ghcivk_cmd_emit_pkt(cmd, &rpkt, 10u);
}

static uint32_t
ghcivk_map_stage_mask(VkPipelineStageFlags2 stages)
{
   uint32_t m = 0;
   if (stages & (VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT |
                 VK_PIPELINE_STAGE_2_INDEX_INPUT_BIT |
                 VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT |
                 VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT))
      m |= GHCI_STAGE_VF;
   if (stages & VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT)
      m |= GHCI_STAGE_VS;
   if (stages & VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT)
      m |= GHCI_STAGE_FS;
   if (stages & VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT)
      m |= GHCI_STAGE_CS;
   if (stages & (VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT |
                 VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT |
                 VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT))
      m |= GHCI_STAGE_ROP;
   if (stages & (VK_PIPELINE_STAGE_2_TRANSFER_BIT |
                 VK_PIPELINE_STAGE_2_COPY_BIT |
                 VK_PIPELINE_STAGE_2_BLIT_BIT |
                 VK_PIPELINE_STAGE_2_RESOLVE_BIT |
                 VK_PIPELINE_STAGE_2_CLEAR_BIT))
      m |= GHCI_STAGE_BLT;
   if (stages & VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT)
      m |= GHCI_STAGE_VF | GHCI_STAGE_VS | GHCI_STAGE_FS | GHCI_STAGE_ROP;
   if (stages & (VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT |
                 VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT |
                 VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT))
      m |= GHCI_STAGE_VF | GHCI_STAGE_VS | GHCI_STAGE_FS | GHCI_STAGE_CS |
           GHCI_STAGE_ROP | GHCI_STAGE_BLT;
   return m ? m : (GHCI_STAGE_VS | GHCI_STAGE_FS | GHCI_STAGE_CS | GHCI_STAGE_ROP);
}

static uint64_t
ghcivk_map_stage2_mask(VkPipelineStageFlags2 stages)
{
   uint64_t m = 0;
   if (stages & VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT)
      m |= GHCI_STAGE2_DRAW_INDIRECT;
   if (stages & VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT)
      m |= GHCI_STAGE2_VF;
   if (stages & VK_PIPELINE_STAGE_2_INDEX_INPUT_BIT)
      m |= GHCI_STAGE2_INDEX_INPUT;
   if (stages & VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT)
      m |= GHCI_STAGE2_VERTEX_ATTR_INPUT;
   if (stages & VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT)
      m |= GHCI_STAGE2_VS;
   if (stages & VK_PIPELINE_STAGE_2_PRE_RASTERIZATION_SHADERS_BIT)
      m |= GHCI_STAGE2_PRE_RASTER_SHADERS;
   if (stages & VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT)
      m |= GHCI_STAGE2_EARLY_Z;
   if (stages & VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT)
      m |= GHCI_STAGE2_FS;
   if (stages & VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT)
      m |= GHCI_STAGE2_LATE_Z;
   if (stages & VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT)
      m |= GHCI_STAGE2_ROP;
   if (stages & VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT)
      m |= GHCI_STAGE2_CS;
   if (stages & VK_PIPELINE_STAGE_2_TRANSFER_BIT)
      m |= GHCI_STAGE2_BLT;
   if (stages & VK_PIPELINE_STAGE_2_COPY_BIT)
      m |= GHCI_STAGE2_COPY;
   if (stages & VK_PIPELINE_STAGE_2_RESOLVE_BIT)
      m |= GHCI_STAGE2_RESOLVE;
   if (stages & VK_PIPELINE_STAGE_2_BLIT_BIT)
      m |= GHCI_STAGE2_BLIT;
   if (stages & VK_PIPELINE_STAGE_2_CLEAR_BIT)
      m |= GHCI_STAGE2_CLEAR;
   if (stages & VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT)
      m |= GHCI_STAGE2_ALL_GRAPHICS;
   if (stages & (VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT |
                 VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT |
                 VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT))
      m |= GHCI_STAGE2_ALL_COMMANDS;
   if (stages & VK_PIPELINE_STAGE_2_HOST_BIT)
      m |= GHCI_STAGE2_HOST;
   return m;
}

static uint64_t
ghcivk_map_access2_mask(VkAccessFlags2 access)
{
   uint64_t m = 0;
   if (access & VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT)
      m |= GHCI_ACCESS2_INDIRECT_COMMAND_READ;
   if (access & VK_ACCESS_2_INDEX_READ_BIT)
      m |= GHCI_ACCESS2_INDEX_READ;
   if (access & VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT)
      m |= GHCI_ACCESS2_VERTEX_ATTRIBUTE_READ;
   if (access & VK_ACCESS_2_UNIFORM_READ_BIT)
      m |= GHCI_ACCESS2_UNIFORM_READ | GHCI_ACCESS2_DESCRIPTOR_READ;
   if (access & VK_ACCESS_2_INPUT_ATTACHMENT_READ_BIT)
      m |= GHCI_ACCESS2_INPUT_ATTACHMENT_READ;
   if (access & VK_ACCESS_2_SHADER_SAMPLED_READ_BIT)
      m |= GHCI_ACCESS2_SHADER_SAMPLED_READ | GHCI_ACCESS2_DESCRIPTOR_READ;
   if (access & (VK_ACCESS_2_SHADER_STORAGE_READ_BIT |
                 VK_ACCESS_2_SHADER_READ_BIT))
      m |= GHCI_ACCESS2_SHADER_STORAGE_READ |
           GHCI_ACCESS2_SHADER_SAMPLED_READ |
           GHCI_ACCESS2_DESCRIPTOR_READ;
   if (access & VK_ACCESS_2_DESCRIPTOR_BUFFER_READ_BIT_EXT)
      m |= GHCI_ACCESS2_DESCRIPTOR_READ;
   if (access & (VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
                 VK_ACCESS_2_SHADER_WRITE_BIT))
      m |= GHCI_ACCESS2_SHADER_STORAGE_WRITE;
   if (access & VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT)
      m |= GHCI_ACCESS2_COLOR_ATTACHMENT_READ;
   if (access & VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT)
      m |= GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE;
   if (access & VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT)
      m |= GHCI_ACCESS2_DEPTH_STENCIL_READ;
   if (access & VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT)
      m |= GHCI_ACCESS2_DEPTH_STENCIL_WRITE;
   if (access & VK_ACCESS_2_TRANSFER_READ_BIT)
      m |= GHCI_ACCESS2_TRANSFER_READ;
   if (access & VK_ACCESS_2_TRANSFER_WRITE_BIT)
      m |= GHCI_ACCESS2_TRANSFER_WRITE;
   if (access & VK_ACCESS_2_HOST_READ_BIT)
      m |= GHCI_ACCESS2_HOST_READ;
   if (access & VK_ACCESS_2_HOST_WRITE_BIT)
      m |= GHCI_ACCESS2_HOST_WRITE;
   if (access & VK_ACCESS_2_MEMORY_READ_BIT)
      m |= GHCI_ACCESS2_MEMORY_READ | GHCI_ACCESS2_DESCRIPTOR_READ;
   if (access & VK_ACCESS_2_MEMORY_WRITE_BIT)
      m |= GHCI_ACCESS2_MEMORY_WRITE;
   return m;
}

static uint64_t
ghcivk_layout_implied_access2(VkImageLayout layout)
{
   switch (layout) {
   case VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL:
   case VK_IMAGE_LAYOUT_READ_ONLY_OPTIMAL:
   case VK_IMAGE_LAYOUT_DEPTH_STENCIL_READ_ONLY_OPTIMAL:
      return GHCI_ACCESS2_SHADER_SAMPLED_READ;
   case VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL:
      return GHCI_ACCESS2_TRANSFER_READ;
   case VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL:
      return GHCI_ACCESS2_TRANSFER_WRITE;
   case VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL:
      return GHCI_ACCESS2_COLOR_ATTACHMENT_READ |
             GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE;
   case VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL:
   case VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL:
   case VK_IMAGE_LAYOUT_STENCIL_ATTACHMENT_OPTIMAL:
      return GHCI_ACCESS2_DEPTH_STENCIL_READ |
             GHCI_ACCESS2_DEPTH_STENCIL_WRITE;
   case VK_IMAGE_LAYOUT_GENERAL:
      return GHCI_ACCESS2_MEMORY_READ | GHCI_ACCESS2_MEMORY_WRITE;
   default:
      return 0;
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdPipelineBarrier2(VkCommandBuffer commandBuffer,
                           const VkDependencyInfo *pDependencyInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);

   uint64_t src_stage2 = 0, dst_stage2 = 0;
   uint64_t src_acc2 = 0, dst_acc2 = 0;
   uint32_t src_stages = 0, dst_stages = 0;

   for (uint32_t i = 0; i < pDependencyInfo->memoryBarrierCount; i++) {
      const VkMemoryBarrier2 *b = &pDependencyInfo->pMemoryBarriers[i];
      src_stage2 |= ghcivk_map_stage2_mask(b->srcStageMask);
      dst_stage2 |= ghcivk_map_stage2_mask(b->dstStageMask);
      src_acc2 |= ghcivk_map_access2_mask(b->srcAccessMask);
      dst_acc2 |= ghcivk_map_access2_mask(b->dstAccessMask);
      src_stages |= ghcivk_map_stage_mask(b->srcStageMask);
      dst_stages |= ghcivk_map_stage_mask(b->dstStageMask);
   }
   for (uint32_t i = 0; i < pDependencyInfo->bufferMemoryBarrierCount; i++) {
      const VkBufferMemoryBarrier2 *b =
         &pDependencyInfo->pBufferMemoryBarriers[i];
      src_stage2 |= ghcivk_map_stage2_mask(b->srcStageMask);
      dst_stage2 |= ghcivk_map_stage2_mask(b->dstStageMask);
      src_acc2 |= ghcivk_map_access2_mask(b->srcAccessMask);
      dst_acc2 |= ghcivk_map_access2_mask(b->dstAccessMask);
      src_stages |= ghcivk_map_stage_mask(b->srcStageMask);
      dst_stages |= ghcivk_map_stage_mask(b->dstStageMask);
   }
   for (uint32_t i = 0; i < pDependencyInfo->imageMemoryBarrierCount; i++) {
      const VkImageMemoryBarrier2 *b =
         &pDependencyInfo->pImageMemoryBarriers[i];
      src_stage2 |= ghcivk_map_stage2_mask(b->srcStageMask);
      dst_stage2 |= ghcivk_map_stage2_mask(b->dstStageMask);
      src_acc2 |= ghcivk_map_access2_mask(b->srcAccessMask);
      uint64_t da = ghcivk_map_access2_mask(b->dstAccessMask);
      if (!da)
         da = ghcivk_layout_implied_access2(b->newLayout);
      dst_acc2 |= da;
      src_stages |= ghcivk_map_stage_mask(b->srcStageMask);
      dst_stages |= ghcivk_map_stage_mask(b->dstStageMask);
   }

   if (is_v11 && (cap2 & GHCI_CAP2_SYNC2)) {
      /* M-29: Include explicit INVAL_DESCRIPTOR when descriptor/memory reads
       * follow writes so descriptors updated in place stay coherent. */
      uint32_t cflags = GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS;
      if (dst_acc2 & GHCI_ACCESS2_DESCRIPTOR_READ)
         cflags |= GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR;
      GhciCmdBarrier2 pkt = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER2, 10u, 0),
         .src_stage_lo = (uint32_t)src_stage2,
         .src_stage_hi = (uint32_t)(src_stage2 >> 32),
         .dst_stage_lo = (uint32_t)dst_stage2,
         .dst_stage_hi = (uint32_t)(dst_stage2 >> 32),
         .src_access_lo = (uint32_t)src_acc2,
         .src_access_hi = (uint32_t)(src_acc2 >> 32),
         .dst_access_lo = (uint32_t)dst_acc2,
         .dst_access_hi = (uint32_t)(dst_acc2 >> 32),
         .cache_flags = cflags,
      };
      ghcivk_cmd_emit_pkt(cmd, &pkt, 10u);
      return;
   }

   /* Lowering to CMD_BARRIER (0x31) per GHCI 1.1 §7.3 (and GHCI 1.0). */
   uint32_t flags = GHCI_BARRIER_FLAG_WAIT_IDLE |
                    GHCI_BARRIER_FLAG_INVAL_TEX |
                    GHCI_BARRIER_FLAG_FLUSH_L1_DATA |
                    GHCI_BARRIER_FLAG_INVAL_L1_DATA |
                    GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR |
                    GHCI_BARRIER_FLAG_FLUSH_L2;
   if (is_v11 && (src_acc2 & GHCI_ACCESS2_HOST_WRITE))
      flags |= GHCI_BARRIER_FLAG_INVAL_L2;

   GhciCmdBarrier pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0),
      .src_stage_mask = src_stages ? src_stages : GHCI_STAGE_ROP,
      .dst_stage_mask = dst_stages ? dst_stages : GHCI_STAGE_VF,
      .flags = flags,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
}

/* M-20: Core Vulkan VkEvent command buffer entry points (vk_common_Cmd*Event
 * forwards automatically to Cmd*Event2). */
VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdSetEvent2(VkCommandBuffer commandBuffer, VkEvent _event,
                    const VkDependencyInfo *pDependencyInfo)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_event, ev, _event);

   ghcivk_cmd_buffer_add_bo(cmd, ev->bo.bo.handle, DRM_GHCI_SUBMIT_BO_WRITE);

   GhciCmdWriteMem pkt = {
      .header = GHCI_MAKE_HEADER(
         GHCI_CMD_WRITE_MEM, 5u,
         GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64 |
         GHCI_WRITE_MEM_FLAG_FLUSH_CACHES),
      .dst_va_lo = (uint32_t)ev->bo.gpu_va,
      .dst_va_hi = (uint32_t)(ev->bo.gpu_va >> 32),
      .value_lo = 1u,
      .value_hi = 0u,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdResetEvent2(VkCommandBuffer commandBuffer, VkEvent _event,
                      VkPipelineStageFlags2 stageMask)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_event, ev, _event);

   ghcivk_cmd_buffer_add_bo(cmd, ev->bo.bo.handle, DRM_GHCI_SUBMIT_BO_WRITE);

   GhciCmdWriteMem pkt = {
      .header = GHCI_MAKE_HEADER(
         GHCI_CMD_WRITE_MEM, 5u,
         GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64),
      .dst_va_lo = (uint32_t)ev->bo.gpu_va,
      .dst_va_hi = (uint32_t)(ev->bo.gpu_va >> 32),
      .value_lo = 0u,
      .value_hi = 0u,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdWaitEvents2(VkCommandBuffer commandBuffer, uint32_t eventCount,
                      const VkEvent *pEvents,
                      const VkDependencyInfo *pDependencyInfos)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);

   for (uint32_t i = 0; i < eventCount; i++) {
      VK_FROM_HANDLE(ghcivk_event, ev, pEvents[i]);
      if (ev)
         ghcivk_cmd_buffer_add_bo(cmd, ev->bo.bo.handle,
                                  DRM_GHCI_SUBMIT_BO_READ);
      if (pDependencyInfos)
         ghcivk_CmdPipelineBarrier2(commandBuffer, &pDependencyInfos[i]);
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdBeginQuery(VkCommandBuffer commandBuffer, VkQueryPool _queryPool,
                     uint32_t query, VkQueryControlFlags flags)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _queryPool);

   ghcivk_cmd_buffer_add_bo(
      cmd, pool->bo.bo.handle,
      DRM_GHCI_SUBMIT_BO_READ | DRM_GHCI_SUBMIT_BO_WRITE);

   uint32_t qf = (query & 0xFFFFFFu) | (1u << 25);
   if (flags & VK_QUERY_CONTROL_PRECISE_BIT)
      qf |= 1u << 24;

   /* N-M2: Reserve room for BEGIN_QUERY before setting has_active_query so an
    * overflow at the boundary opens a clean new chunk with split_outside_rp=true. */
   ghcivk_cmd_reserve_space(cmd, 16u);

   GhciCmdQuery pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_QUERY, 4u, 0),
      .query_pool_va_lo = (uint32_t)pool->bo.gpu_va,
      .query_pool_va_hi = (uint32_t)(pool->bo.gpu_va >> 32),
      .query_index_and_flags = qf,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);

   /* M-06: Remember begin flags so CMD_END_QUERY matches them verbatim. */
   cmd->has_active_query = true;
   cmd->active_query_flags = qf;
   cmd->active_query_type = (uint32_t)pool->type;
   if (util_dynarray_num_elements(&cmd->chunks, struct ghcivk_cmd_chunk) > 0) {
      struct ghcivk_cmd_chunk *cur =
         util_dynarray_top_ptr(&cmd->chunks, struct ghcivk_cmd_chunk);
      cur->ends_in_query = true;
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdEndQuery(VkCommandBuffer commandBuffer, VkQueryPool _queryPool,
                   uint32_t query)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _queryPool);

   ghcivk_cmd_buffer_add_bo(
      cmd, pool->bo.bo.handle,
      DRM_GHCI_SUBMIT_BO_READ | DRM_GHCI_SUBMIT_BO_WRITE);

   /* M-06: Repeat the exact PRECISE flag from CMD_BEGIN_QUERY (§7.3 l.1497). */
   uint32_t qf = (query & 0xFFFFFFu) | (1u << 25);
   if (cmd->has_active_query)
      qf |= (cmd->active_query_flags & (1u << 24));
   cmd->has_active_query = false;

   GhciCmdQuery pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_END_QUERY, 4u, 0),
      .query_pool_va_lo = (uint32_t)pool->bo.gpu_va,
      .query_pool_va_hi = (uint32_t)(pool->bo.gpu_va >> 32),
      .query_index_and_flags = qf,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdResetQueryPool(VkCommandBuffer commandBuffer, VkQueryPool _queryPool,
                         uint32_t firstQuery, uint32_t queryCount)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _queryPool);

   if (!queryCount)
      return;

   ghcivk_cmd_buffer_add_bo(cmd, pool->bo.bo.handle, DRM_GHCI_SUBMIT_BO_WRITE);

   struct ghcivk_device *device =
      container_of(cmd->vk.base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   if (!(ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_DEVICE_CAPS) &
         GHCI_DEV_CAP_BLT)) {
      for (uint32_t i = 0; i < queryCount; i++) {
         uint64_t va =
            pool->bo.gpu_va + (uint64_t)(firstQuery + i) * pool->stride_bytes;
         GhciCmdWriteMem z0 = {
            .header = GHCI_MAKE_HEADER(
               GHCI_CMD_WRITE_MEM, 5u,
               GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64),
            .dst_va_lo = (uint32_t)va,
            .dst_va_hi = (uint32_t)(va >> 32),
            .value_lo = 0u,
            .value_hi = 0u,
         };
         ghcivk_cmd_emit_pkt(cmd, &z0, 5u);
         GhciCmdWriteMem z1 = {
            .header = GHCI_MAKE_HEADER(
               GHCI_CMD_WRITE_MEM, 5u,
               GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64),
            .dst_va_lo = (uint32_t)(va + 8u),
            .dst_va_hi = (uint32_t)((va + 8u) >> 32),
            .value_lo = 0u,
            .value_hi = 0u,
         };
         ghcivk_cmd_emit_pkt(cmd, &z1, 5u);
      }
      return;
   }

   uint64_t va = pool->bo.gpu_va + (uint64_t)firstQuery * pool->stride_bytes;
   GhciCmdFillBuffer pkt = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_FILL_BUFFER, 5u, 0),
      .dst_va_lo = (uint32_t)va,
      .dst_va_hi = (uint32_t)(va >> 32),
      .size_bytes = queryCount * pool->stride_bytes,
      .pattern_data = 0,
   };
   ghcivk_cmd_emit_pkt(cmd, &pkt, 5u);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdWriteTimestamp2(VkCommandBuffer commandBuffer,
                          VkPipelineStageFlags2 stage, VkQueryPool _queryPool,
                          uint32_t query)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _queryPool);

   ghcivk_cmd_buffer_add_bo(cmd, pool->bo.bo.handle, DRM_GHCI_SUBMIT_BO_WRITE);

   uint64_t va = pool->bo.gpu_va + (uint64_t)query * pool->stride_bytes;
   uint32_t hw_stage = 2u;
   if (stage & VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT)
      hw_stage = 0u;

   GhciCmdWriteTimestamp ts = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_WRITE_TIMESTAMP, 4u, 0),
      .dst_addr_lo = (uint32_t)va,
      .dst_addr_hi = (uint32_t)(va >> 32),
      .pipeline_stage = hw_stage,
   };
   ghcivk_cmd_emit_pkt(cmd, &ts, 4u);

   uint64_t avail_va = va + 8u;
   GhciCmdWriteMem avail = {
      .header = GHCI_MAKE_HEADER(
         GHCI_CMD_WRITE_MEM, 5u,
         GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64),
      .dst_va_lo = (uint32_t)avail_va,
      .dst_va_hi = (uint32_t)(avail_va >> 32),
      .value_lo = 1u,
      .value_hi = 0u,
   };
   ghcivk_cmd_emit_pkt(cmd, &avail, 5u);

   /* N-M7 (spec §7.3 l.1500): Under multiview, HW writes only slot 0; fill the
    * remaining popcount(view_mask) - 1 consecutive query slots with value=0 and
    * avail=1 via CMD_WRITE_MEM so vkGetQueryPoolResults(WAIT) never hangs. */
   if (cmd->in_render_pass && cmd->rp.view_mask != 0u) {
      uint32_t views = (uint32_t)util_bitcount(cmd->rp.view_mask);
      for (uint32_t v = 1u; v < views; v++) {
         uint64_t vva =
            pool->bo.gpu_va + (uint64_t)(query + v) * pool->stride_bytes;
         GhciCmdWriteMem zval = {
            .header = GHCI_MAKE_HEADER(
               GHCI_CMD_WRITE_MEM, 5u,
               GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64),
            .dst_va_lo = (uint32_t)vva,
            .dst_va_hi = (uint32_t)(vva >> 32),
            .value_lo = 0u,
            .value_hi = 0u,
         };
         GhciCmdWriteMem vav = {
            .header = GHCI_MAKE_HEADER(
               GHCI_CMD_WRITE_MEM, 5u,
               GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64),
            .dst_va_lo = (uint32_t)(vva + 8u),
            .dst_va_hi = (uint32_t)((vva + 8u) >> 32),
            .value_lo = 1u,
            .value_hi = 0u,
         };
         ghcivk_cmd_emit_pkt(cmd, &zval, 5u);
         ghcivk_cmd_emit_pkt(cmd, &vav, 5u);
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdCopyQueryPoolResults(VkCommandBuffer commandBuffer,
                               VkQueryPool _queryPool, uint32_t firstQuery,
                               uint32_t queryCount, VkBuffer _dstBuffer,
                               VkDeviceSize dstOffset, VkDeviceSize stride,
                               VkQueryResultFlags flags)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _queryPool);
   VK_FROM_HANDLE(ghcivk_buffer, dst, _dstBuffer);

   ghcivk_cmd_buffer_add_bo(cmd, pool->bo.bo.handle, DRM_GHCI_SUBMIT_BO_READ);
   if (dst->mem)
      ghcivk_cmd_buffer_add_bo(cmd, dst->mem->bo.handle,
                               DRM_GHCI_SUBMIT_BO_WRITE);

   GhciCmdBarrier bar = {
      .header = GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0),
      .src_stage_mask = GHCI_STAGE_ROP | GHCI_STAGE_CS,
      .dst_stage_mask = GHCI_STAGE_BLT,
      .flags = GHCI_BARRIER_FLAG_WAIT_IDLE | GHCI_BARRIER_FLAG_FLUSH_L2,
   };
   ghcivk_cmd_emit_pkt(cmd, &bar, 4u);

   uint32_t copy_bytes = (flags & VK_QUERY_RESULT_64_BIT) ? 8u : 4u;
   for (uint32_t i = 0; i < queryCount; i++) {
      uint64_t sva =
         pool->bo.gpu_va + (uint64_t)(firstQuery + i) * pool->stride_bytes;
      uint64_t dva = dst->gpu_va + dstOffset + (uint64_t)i * stride;
      GhciCmdCopyBuffer cp = {
         .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8u, 0),
         .src_va_lo = (uint32_t)sva,
         .src_va_hi = (uint32_t)(sva >> 32),
         .dst_va_lo = (uint32_t)dva,
         .dst_va_hi = (uint32_t)(dva >> 32),
         .size_bytes = copy_bytes,
         .flags =
            GHCI_COPY_BUFFER_FLAG_FLUSH_SRC | GHCI_COPY_BUFFER_FLAG_FLUSH_DST,
      };
      ghcivk_cmd_emit_pkt(cmd, &cp, 8u);

      if (flags & VK_QUERY_RESULT_WITH_AVAILABILITY_BIT) {
         GhciCmdCopyBuffer av = {
            .header = GHCI_MAKE_HEADER(GHCI_CMD_COPY_BUFFER, 8u, 0),
            .src_va_lo = (uint32_t)(sva + 8u),
            .src_va_hi = (uint32_t)((sva + 8u) >> 32),
            .dst_va_lo = (uint32_t)(dva + copy_bytes),
            .dst_va_hi = (uint32_t)((dva + copy_bytes) >> 32),
            .size_bytes = copy_bytes,
            .flags = GHCI_COPY_BUFFER_FLAG_FLUSH_SRC |
                     GHCI_COPY_BUFFER_FLAG_FLUSH_DST,
         };
         ghcivk_cmd_emit_pkt(cmd, &av, 8u);
      }
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_CmdExecuteCommands(VkCommandBuffer commandBuffer,
                          uint32_t commandBufferCount,
                          const VkCommandBuffer *pCommandBuffers)
{
   VK_FROM_HANDLE(ghcivk_cmd_buffer, cmd, commandBuffer);
   /* M-22: Skip secondary draws inside a zero-area skipped render pass. */
   if (cmd->in_render_pass && cmd->rp_skipped)
      return;
   /* N-M8: Flush primary preamble invalidation before executing secondary CBs. */
   ghcivk_emit_preamble_inval(cmd, true, true);
   /* Secondary CBs are flattened into the primary stream because hardware
    * prohibits nested CMD_EXECUTE_COMMANDS when primary CBs are themselves
    * submitted via CMD_EXECUTE_COMMANDS in MMU mode. */
   bool use_sec_ring = false;

   for (uint32_t i = 0; i < commandBufferCount; i++) {
      VK_FROM_HANDLE(ghcivk_cmd_buffer, sec, pCommandBuffers[i]);

      util_dynarray_foreach(&sec->bos, struct drm_ghci_submit_bo, bo)
         ghcivk_cmd_buffer_add_bo(cmd, bo->handle, bo->flags);

      uint32_t num_chunks =
         util_dynarray_num_elements(&sec->chunks, struct ghcivk_cmd_chunk);
      struct ghcivk_cmd_chunk *chunks =
         util_dynarray_begin(&sec->chunks);

      for (uint32_t ci = 0; ci <= num_chunks; ci++) {
         if (cmd->in_render_pass) {
            util_dynarray_foreach(&sec->sec_clears, struct ghcivk_sec_clear, c) {
               if (c->chunk_idx == ci)
                  ghcivk_CmdClearAttachments(commandBuffer, 1, &c->att, 1,
                                             &c->rect);
            }
         }
         if (ci == num_chunks)
            break;
         struct ghcivk_cmd_chunk *chunk = &chunks[ci];
         if (!chunk->dwords)
            continue;
         if (use_sec_ring) {
            GhciCmdExecuteCommands pkt = {
               .header = GHCI_MAKE_HEADER(GHCI_CMD_EXECUTE_COMMANDS, 4u, 0),
               .secondary_ring_va_lo = (uint32_t)chunk->gpu_va,
               .secondary_ring_va_hi = (uint32_t)(chunk->gpu_va >> 32),
               .command_dwords = chunk->dwords,
            };
            ghcivk_cmd_emit_pkt(cmd, &pkt, 4u);
         } else {
            ghcivk_cmd_emit_dwords(cmd, chunk->cpu, chunk->dwords);
         }
      }
   }

   /* N-M6: Secondary CBs may have changed HW dynamic/pipeline state; ensure
    * primary re-emits any dynamic state previously set if reused afterward. */
   if (commandBufferCount > 0) {
      cmd->has_prev_gfx_pipeline = false;
      BITSET_OR(cmd->vk.dynamic_graphics_state.dirty,
                cmd->vk.dynamic_graphics_state.dirty,
                cmd->vk.dynamic_graphics_state.set);
   }
}
