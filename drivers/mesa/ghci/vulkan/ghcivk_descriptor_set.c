/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <string.h>

#include "ghcivk_private.h"

#include "drm-uapi/ghci_drm.h"
#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"
#include "util/mesa-blake3.h"
#include "util/u_math.h"
#include "vk_descriptor_update_template.h"
#include "vk_descriptors.h"
#include "vk_util.h"

static bool
ghcivk_desc_is_buffer(VkDescriptorType type)
{
   switch (type) {
   case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER:
   case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:
   case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC:
   case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC:
   case VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK:
      return true;
   default:
      return false;
   }
}

static bool
ghcivk_desc_is_dynamic(VkDescriptorType type)
{
   return type == VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC ||
          type == VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC;
}

const struct ghcivk_descriptor_binding *
ghcivk_descriptor_set_layout_find(const struct ghcivk_descriptor_set_layout *l,
                                  uint32_t binding)
{
   if (!l)
      return NULL;
   for (uint32_t i = 0; i < l->binding_count; i++) {
      if (l->bindings[i].binding == binding)
         return &l->bindings[i];
   }
   return NULL;
}

static bool
ghcivk_desc_has_immutable_samplers(VkDescriptorType type)
{
   /* M-27: Vulkan says pImmutableSamplers is ignored (may be garbage) except
    * for SAMPLER and COMBINED_IMAGE_SAMPLER. */
   return type == VK_DESCRIPTOR_TYPE_SAMPLER ||
          type == VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
}

static uint32_t
ghcivk_layout_find_binding_idx(const struct ghcivk_descriptor_set_layout *l,
                               uint32_t binding)
{
   if (!l)
      return UINT32_MAX;
   for (uint32_t i = 0; i < l->binding_count; i++) {
      if (l->bindings[i].binding == binding)
         return i;
   }
   return UINT32_MAX;
}

static void
ghcivk_descriptor_set_layout_destroy(struct vk_device *_device,
                                     struct vk_descriptor_set_layout *_layout)
{
   struct ghcivk_device *device =
      container_of(_device, struct ghcivk_device, vk);
   struct ghcivk_descriptor_set_layout *layout =
      container_of(_layout, struct ghcivk_descriptor_set_layout, vk);

   vk_object_free(&device->vk, NULL, layout);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateDescriptorSetLayout(
   VkDevice _device, const VkDescriptorSetLayoutCreateInfo *pCreateInfo,
   const VkAllocationCallbacks *pAllocator, VkDescriptorSetLayout *pSetLayout)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   VkDescriptorSetLayoutBinding *sorted = NULL;
   VkResult res = vk_create_sorted_bindings(
      pCreateInfo->pBindings, pCreateInfo->bindingCount, &sorted, NULL, NULL);
   if (res != VK_SUCCESS)
      return vk_error(device, res);

   uint32_t max_binding = 0;
   uint32_t immutable_sampler_count = 0;
   for (uint32_t i = 0; i < pCreateInfo->bindingCount; i++) {
      max_binding = MAX2(max_binding, sorted[i].binding + 1);
      if (ghcivk_desc_has_immutable_samplers(sorted[i].descriptorType) &&
          sorted[i].pImmutableSamplers)
         immutable_sampler_count += sorted[i].descriptorCount;
   }

   VK_MULTIALLOC(ma);
   VK_MULTIALLOC_DECL(&ma, struct ghcivk_descriptor_set_layout, layout, 1);
   VK_MULTIALLOC_DECL(&ma, struct ghcivk_descriptor_binding, bindings,
                      pCreateInfo->bindingCount);
   VK_MULTIALLOC_DECL(&ma, struct ghcivk_sampler *, samplers,
                      immutable_sampler_count);

   if (!vk_descriptor_set_layout_multizalloc(&device->vk, &ma, pCreateInfo)) {
      free(sorted);
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);
   }

   layout->vk.destroy = ghcivk_descriptor_set_layout_destroy;
   layout->binding_count = pCreateInfo->bindingCount;
   layout->bindings = bindings;

   struct mesa_blake3 ctx;
   _mesa_blake3_init(&ctx);

   uint32_t buf_off = 0;
   uint32_t inline_off = 0;
   uint32_t img_idx = 0;
   uint32_t dyn_idx = 0;
   uint32_t slot_bo_idx = 0;
   struct ghcivk_sampler **samp_cursor = samplers;

   for (uint32_t i = 0; i < pCreateInfo->bindingCount; i++) {
      const VkDescriptorSetLayoutBinding *src = &sorted[i];
      struct ghcivk_descriptor_binding *dst = &bindings[i];

      dst->binding = src->binding;
      dst->type = src->descriptorType;
      dst->descriptor_count = src->descriptorCount;
      dst->stage_flags = src->stageFlags;

      if (src->descriptorType == VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK) {
         /* Inline uniform blocks occupy one GhciBufferDescriptor slot in the
          * buffer table plus inline_size bytes of embedded constant storage. */
         dst->offset_bytes = buf_off;
         buf_off += sizeof(GhciBufferDescriptor);
         dst->inline_offset_bytes = inline_off;
         inline_off += align(src->descriptorCount, 16u);
         dst->slot_bo_base = slot_bo_idx;
      } else if (ghcivk_desc_is_buffer(src->descriptorType)) {
         dst->offset_bytes = buf_off;
         buf_off += src->descriptorCount * sizeof(GhciBufferDescriptor);
         dst->slot_bo_base = slot_bo_idx;
         slot_bo_idx += src->descriptorCount;
      } else {
         dst->offset_bytes = img_idx;
         img_idx += src->descriptorCount;
         dst->slot_bo_base = slot_bo_idx;
         slot_bo_idx += src->descriptorCount;
      }

      if (ghcivk_desc_is_dynamic(src->descriptorType)) {
         dst->dynamic_offset_index = (int32_t)dyn_idx;
         dyn_idx += src->descriptorCount;
      } else {
         dst->dynamic_offset_index = -1;
      }

      if (ghcivk_desc_has_immutable_samplers(src->descriptorType) &&
          src->pImmutableSamplers && src->descriptorCount > 0) {
         dst->immutable_samplers = samp_cursor;
         for (uint32_t j = 0; j < src->descriptorCount; j++) {
            samp_cursor[j] =
               ghcivk_sampler_from_handle(src->pImmutableSamplers[j]);
         }
         samp_cursor += src->descriptorCount;
      }

      _mesa_blake3_update(&ctx, &dst->binding, sizeof(dst->binding));
      _mesa_blake3_update(&ctx, &dst->type, sizeof(dst->type));
      _mesa_blake3_update(&ctx, &dst->descriptor_count,
                          sizeof(dst->descriptor_count));
      _mesa_blake3_update(&ctx, &dst->offset_bytes, sizeof(dst->offset_bytes));
      _mesa_blake3_update(&ctx, &dst->inline_offset_bytes,
                          sizeof(dst->inline_offset_bytes));
      _mesa_blake3_update(&ctx, &dst->dynamic_offset_index,
                          sizeof(dst->dynamic_offset_index));
   }

   layout->buffer_table_size = buf_off;
   layout->inline_data_size = inline_off;
   layout->dynamic_offset_count = dyn_idx;
   layout->total_slot_bos = slot_bo_idx;
   layout->vk.dynamic_descriptor_count = dyn_idx;
   _mesa_blake3_final(&ctx, layout->vk.blake3);

   free(sorted);
   *pSetLayout = ghcivk_descriptor_set_layout_to_handle(layout);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDescriptorSetLayoutSupport(
   VkDevice _device, const VkDescriptorSetLayoutCreateInfo *pCreateInfo,
   VkDescriptorSetLayoutSupport *pSupport)
{
   /* M-20: Enforce hardware 16-texture / 16-sampler / 16-dynamic-offset limits. */
   uint32_t tex_count = 0;
   uint32_t samp_count = 0;
   uint32_t dyn_count = 0;
   bool supported = true;

   for (uint32_t i = 0; i < pCreateInfo->bindingCount; i++) {
      const VkDescriptorSetLayoutBinding *b = &pCreateInfo->pBindings[i];
      switch (b->descriptorType) {
      case VK_DESCRIPTOR_TYPE_SAMPLER:
         samp_count += b->descriptorCount;
         break;
      case VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER:
         tex_count += b->descriptorCount;
         samp_count += b->descriptorCount;
         break;
      case VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE:
      case VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER:
         tex_count += b->descriptorCount;
         break;
      case VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:
      case VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER:
      case VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT:
         if (b->descriptorCount > 0)
            supported = false;
         break;
      case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC:
      case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC:
         dyn_count += b->descriptorCount;
         break;
      default:
         break;
      }
   }

   if (tex_count > GHCIVK_MAX_HW_TEX ||
       samp_count > GHCIVK_MAX_HW_SAMP ||
       dyn_count > GHCIVK_MAX_DYN_OFFSETS)
      supported = false;

   pSupport->supported = supported ? VK_TRUE : VK_FALSE;
}

static uint32_t
ghcivk_layout_image_count(const struct ghcivk_descriptor_set_layout *layout)
{
   uint32_t count = 0;
   for (uint32_t i = 0; i < layout->binding_count; i++) {
      if (!ghcivk_desc_is_buffer(layout->bindings[i].type))
         count += layout->bindings[i].descriptor_count;
   }
   return count;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateDescriptorPool(VkDevice _device,
                            const VkDescriptorPoolCreateInfo *pCreateInfo,
                            const VkAllocationCallbacks *pAllocator,
                            VkDescriptorPool *pDescriptorPool)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   struct ghcivk_descriptor_pool *pool =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*pool),
                       VK_OBJECT_TYPE_DESCRIPTOR_POOL);
   if (!pool)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   uint64_t total_descriptors = 0;
   uint64_t inline_bytes = 0;
   for (uint32_t i = 0; i < pCreateInfo->poolSizeCount; i++) {
      if (pCreateInfo->pPoolSizes[i].type ==
          VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK) {
         inline_bytes += align64(pCreateInfo->pPoolSizes[i].descriptorCount, 64u);
         total_descriptors += 1;
      } else {
         total_descriptors += pCreateInfo->pPoolSizes[i].descriptorCount;
      }
   }

   const VkDescriptorPoolInlineUniformBlockCreateInfo *inline_ci =
      vk_find_struct_const(pCreateInfo->pNext,
                           DESCRIPTOR_POOL_INLINE_UNIFORM_BLOCK_CREATE_INFO);
   if (inline_ci)
      total_descriptors += inline_ci->maxInlineUniformBlockBindings;

   /* M-17: Account for per-set 64B rounding across maxSets and manage pool
    * space with util_vma_heap so FreeDescriptorSets reclaims slots cleanly. */
   uint64_t bo_size =
      align64(MAX2(total_descriptors * sizeof(GhciBufferDescriptor) +
                      (uint64_t)pCreateInfo->maxSets * 128u + inline_bytes,
                   4096u),
              4096u);
   bo_size = MAX2(bo_size, (uint64_t)pCreateInfo->maxSets * 256u + inline_bytes);
   bo_size = align64(bo_size, 4096u);

   VkResult res = ghcivk_priv_bo_create(
      device, bo_size, 0,
      DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_WRITE, true, &pool->bo);
   if (res != VK_SUCCESS) {
      vk_object_free(&device->vk, pAllocator, pool);
      return res;
   }

   pool->size = pool->bo.bo.size;
   /* Start VMA heap at 64 (non-zero so util_vma_heap_alloc never confuses
    * offset 0 with allocation failure); actual BO offset = vma_addr - 64. */
   util_vma_heap_init(&pool->heap, 64u, pool->size);
   list_inithead(&pool->sets);

   *pDescriptorPool = ghcivk_descriptor_pool_to_handle(pool);
   return VK_SUCCESS;
}

static void
ghcivk_descriptor_set_destroy(struct ghcivk_device *device,
                              struct ghcivk_descriptor_set *set)
{
   struct ghcivk_descriptor_pool *pool = set->pool;

   list_del(&set->pool_link);
   if (pool && set->table_size)
      util_vma_heap_free(&pool->heap, set->pool_offset + 64u, set->table_size);
   vk_descriptor_set_layout_unref(&device->vk, &set->layout->vk);
   vk_free(&device->vk.alloc, set->slot_bos);
   vk_free(&device->vk.alloc, set->bo_refs);
   vk_free(&device->vk.alloc, set->image_entries);
   vk_object_free(&device->vk, NULL, set);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyDescriptorPool(VkDevice _device, VkDescriptorPool _pool,
                             const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_descriptor_pool, pool, _pool);

   if (!pool)
      return;

   list_for_each_entry_safe(struct ghcivk_descriptor_set, set, &pool->sets,
                            pool_link) {
      ghcivk_descriptor_set_destroy(device, set);
   }

   util_vma_heap_finish(&pool->heap);
   ghcivk_priv_bo_destroy(device, &pool->bo);
   vk_object_free(&device->vk, pAllocator, pool);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_ResetDescriptorPool(VkDevice _device, VkDescriptorPool _pool,
                           VkDescriptorPoolResetFlags flags)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_descriptor_pool, pool, _pool);

   list_for_each_entry_safe(struct ghcivk_descriptor_set, set, &pool->sets,
                            pool_link) {
      ghcivk_descriptor_set_destroy(device, set);
   }

   util_vma_heap_finish(&pool->heap);
   util_vma_heap_init(&pool->heap, 64u, pool->size);
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_AllocateDescriptorSets(
   VkDevice _device, const VkDescriptorSetAllocateInfo *pAllocateInfo,
   VkDescriptorSet *pDescriptorSets)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_descriptor_pool, pool, pAllocateInfo->descriptorPool);

   uint32_t i;
   for (i = 0; i < pAllocateInfo->descriptorSetCount; i++) {
      VK_FROM_HANDLE(ghcivk_descriptor_set_layout, layout,
                     pAllocateInfo->pSetLayouts[i]);

      struct ghcivk_descriptor_set *set =
         vk_object_zalloc(&device->vk, NULL, sizeof(*set),
                          VK_OBJECT_TYPE_DESCRIPTOR_SET);
      if (!set)
         goto fail;

      set->pool = pool;
      set->layout = (struct ghcivk_descriptor_set_layout *)
         vk_descriptor_set_layout_ref(&layout->vk);

      uint32_t buf_table_aligned =
         align(MAX2(layout->buffer_table_size, 64u), 64u);
      uint32_t table_size =
         align(buf_table_aligned + layout->inline_data_size, 64u);
      uint64_t alloc_addr = util_vma_heap_alloc(&pool->heap, table_size, 64u);
      if (!alloc_addr) {
         vk_descriptor_set_layout_unref(&device->vk, &layout->vk);
         vk_object_free(&device->vk, NULL, set);
         goto fail;
      }

      set->pool_offset = alloc_addr - 64u;
      set->table_size = table_size;
      set->table_va = pool->bo.gpu_va + set->pool_offset;
      set->table_cpu = (uint8_t *)pool->bo.bo.map + set->pool_offset;
      memset(set->table_cpu, 0, table_size);

      /* M-16: Pre-allocate per-slot BO tracking + dedup bo_refs so
       * UpdateDescriptorSets never drops a reference on OOM. */
      set->slot_bo_count = layout->total_slot_bos;
      if (set->slot_bo_count > 0) {
         set->slot_bos = vk_zalloc(
            &device->vk.alloc,
            set->slot_bo_count * sizeof(*set->slot_bos), 8,
            VK_SYSTEM_ALLOCATION_SCOPE_OBJECT);
         set->bo_refs = vk_zalloc(
            &device->vk.alloc,
            set->slot_bo_count * sizeof(*set->bo_refs), 8,
            VK_SYSTEM_ALLOCATION_SCOPE_OBJECT);
         if (!set->slot_bos || !set->bo_refs) {
            util_vma_heap_free(&pool->heap, alloc_addr, table_size);
            vk_free(&device->vk.alloc, set->slot_bos);
            vk_free(&device->vk.alloc, set->bo_refs);
            vk_descriptor_set_layout_unref(&device->vk, &layout->vk);
            vk_object_free(&device->vk, NULL, set);
            goto fail;
         }
      }

      /* Pre-populate inline uniform block descriptors pointing into the
       * set's inline data area immediately after the buffer descriptor table. */
      struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
      uint32_t inline_flag = ghci_dev_is_v11(&pdev->dev)
                                ? GHCI_BUF_FLAG_INLINE_CONST
                                : 0u;
      for (uint32_t bi = 0; bi < layout->binding_count; bi++) {
         const struct ghcivk_descriptor_binding *b = &layout->bindings[bi];
         if (b->type != VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK)
            continue;
         uint32_t data_off = buf_table_aligned + b->inline_offset_bytes;
         uint64_t data_va = set->table_va + data_off;
         GhciBufferDescriptor *dst =
            (GhciBufferDescriptor *)((uint8_t *)set->table_cpu +
                                     b->offset_bytes);
         *dst = (GhciBufferDescriptor) {
            .base_address_lo = (uint32_t)data_va,
            .base_address_hi = (uint32_t)(data_va >> 32),
            .size_bytes = b->descriptor_count,
            .flags = inline_flag,
         };
      }

      set->image_entry_count = ghcivk_layout_image_count(layout);
      if (set->image_entry_count > 0) {
         set->image_entries = vk_zalloc(
            &device->vk.alloc,
            set->image_entry_count * sizeof(*set->image_entries), 8,
            VK_SYSTEM_ALLOCATION_SCOPE_OBJECT);
         if (!set->image_entries) {
            util_vma_heap_free(&pool->heap, alloc_addr, table_size);
            vk_free(&device->vk.alloc, set->slot_bos);
            vk_free(&device->vk.alloc, set->bo_refs);
            vk_descriptor_set_layout_unref(&device->vk, &layout->vk);
            vk_object_free(&device->vk, NULL, set);
            goto fail;
         }
         for (uint32_t bi = 0; bi < layout->binding_count; bi++) {
            const struct ghcivk_descriptor_binding *b = &layout->bindings[bi];
            if (!ghcivk_desc_is_buffer(b->type) && b->immutable_samplers) {
               for (uint32_t idx = 0; idx < b->descriptor_count; idx++) {
                  set->image_entries[b->offset_bytes + idx].sampler =
                     b->immutable_samplers[idx];
               }
            }
         }
      }

      list_addtail(&set->pool_link, &pool->sets);
      pDescriptorSets[i] = ghcivk_descriptor_set_to_handle(set);
   }

   return VK_SUCCESS;

fail:
   for (uint32_t j = 0; j < i; j++) {
      VK_FROM_HANDLE(ghcivk_descriptor_set, s, pDescriptorSets[j]);
      ghcivk_descriptor_set_destroy(device, s);
      pDescriptorSets[j] = VK_NULL_HANDLE;
   }
   return vk_error(device, VK_ERROR_OUT_OF_POOL_MEMORY);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_FreeDescriptorSets(VkDevice _device, VkDescriptorPool _pool,
                          uint32_t descriptorSetCount,
                          const VkDescriptorSet *pDescriptorSets)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   for (uint32_t i = 0; i < descriptorSetCount; i++) {
      VK_FROM_HANDLE(ghcivk_descriptor_set, set, pDescriptorSets[i]);
      if (set)
         ghcivk_descriptor_set_destroy(device, set);
   }
   return VK_SUCCESS;
}

/* M-16: Rebuild deduplicated bo_refs from current live slot_bos[] so
 * overwritten or cleared descriptors never retain stale GEM handles. */
static void
ghcivk_set_rebuild_bo_refs(struct ghcivk_descriptor_set *set)
{
   uint32_t count = 0;

   for (uint32_t i = 0; i < set->slot_bo_count; i++) {
      uint32_t h = set->slot_bos[i].handle;
      uint32_t f = set->slot_bos[i].flags;
      if (!h)
         continue;
      bool merged = false;
      for (uint32_t j = 0; j < count; j++) {
         if (set->bo_refs[j].handle == h) {
            set->bo_refs[j].flags |= f;
            merged = true;
            break;
         }
      }
      if (!merged) {
         set->bo_refs[count].handle = h;
         set->bo_refs[count].flags = f;
         count++;
      }
   }
   set->bo_ref_count = count;
}

static void
ghcivk_set_slot_bo(struct ghcivk_descriptor_set *set,
                   const struct ghcivk_descriptor_binding *b, uint32_t elem,
                   uint32_t handle, uint32_t flags)
{
   uint32_t sidx = b->slot_bo_base + elem;
   if (sidx < set->slot_bo_count) {
      set->slot_bos[sidx].handle = handle;
      set->slot_bos[sidx].flags = flags;
   }
}

static void
ghcivk_write_buffer_desc(struct ghcivk_device *device,
                         struct ghcivk_descriptor_set *set,
                         const struct ghcivk_descriptor_binding *b,
                         uint32_t elem, VkDescriptorType type,
                         const VkDescriptorBufferInfo *info)
{
   GhciBufferDescriptor *dst =
      (GhciBufferDescriptor *)((uint8_t *)set->table_cpu + b->offset_bytes +
                               elem * sizeof(GhciBufferDescriptor));

   if (!info || info->buffer == VK_NULL_HANDLE) {
      *dst = (GhciBufferDescriptor) {
         .base_address_lo = (uint32_t)device->null_bo.gpu_va,
         .base_address_hi = (uint32_t)(device->null_bo.gpu_va >> 32),
         .size_bytes = 0,
         .flags = 0,
      };
      ghcivk_set_slot_bo(set, b, elem, 0u, 0u);
      return;
   }

   VK_FROM_HANDLE(ghcivk_buffer, buf, info->buffer);
   uint64_t range = vk_buffer_range(&buf->vk, info->offset, info->range);
   uint64_t va = buf->gpu_va + info->offset;
   *dst = (GhciBufferDescriptor) {
      .base_address_lo = (uint32_t)va,
      .base_address_hi = (uint32_t)(va >> 32),
      .size_bytes = (uint32_t)MIN2(range, UINT32_MAX),
      .flags = 0,
   };

   if (buf->mem) {
      uint32_t bo_flags = DRM_GHCI_SUBMIT_BO_READ;
      if (type == VK_DESCRIPTOR_TYPE_STORAGE_BUFFER ||
          type == VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC)
         bo_flags |= DRM_GHCI_SUBMIT_BO_WRITE;
      ghcivk_set_slot_bo(set, b, elem, buf->mem->bo.handle, bo_flags);
   } else {
      ghcivk_set_slot_bo(set, b, elem, 0u, 0u);
   }
}

static void
ghcivk_write_image_desc(struct ghcivk_device *device,
                        struct ghcivk_descriptor_set *set,
                        const struct ghcivk_descriptor_binding *b,
                        uint32_t elem, VkDescriptorType type,
                        const VkDescriptorImageInfo *info)
{
   (void)device;
   uint32_t idx = b->offset_bytes + elem;
   if (idx >= set->image_entry_count)
      return;

   struct ghcivk_desc_image_entry *entry = &set->image_entries[idx];
   if (type == VK_DESCRIPTOR_TYPE_SAMPLER ||
       type == VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER) {
      if (b->immutable_samplers && elem < b->descriptor_count)
         entry->sampler = b->immutable_samplers[elem];
      else if (info && info->sampler != VK_NULL_HANDLE)
         entry->sampler = ghcivk_sampler_from_handle(info->sampler);
      else
         entry->sampler = NULL;
   }

   if (type != VK_DESCRIPTOR_TYPE_SAMPLER) {
      if (info && info->imageView != VK_NULL_HANDLE) {
         const struct ghcivk_image_view *view =
            ghcivk_image_view_from_handle(info->imageView);
         entry->view = view;
         if (view->image && view->image->mem) {
            uint32_t bo_flags = DRM_GHCI_SUBMIT_BO_READ;
            if (type == VK_DESCRIPTOR_TYPE_STORAGE_IMAGE)
               bo_flags |= DRM_GHCI_SUBMIT_BO_WRITE;
            ghcivk_set_slot_bo(set, b, elem, view->image->mem->bo.handle,
                               bo_flags);
         } else {
            ghcivk_set_slot_bo(set, b, elem, 0u, 0u);
         }
      } else {
         entry->view = NULL;
         ghcivk_set_slot_bo(set, b, elem, 0u, 0u);
      }
   }
}

static void
ghcivk_write_texel_buf_desc(struct ghcivk_device *device,
                            struct ghcivk_descriptor_set *set,
                            const struct ghcivk_descriptor_binding *b,
                            uint32_t elem, VkDescriptorType type,
                            VkBufferView _view)
{
   (void)device;
   uint32_t idx = b->offset_bytes + elem;
   if (idx >= set->image_entry_count)
      return;

   struct ghcivk_desc_image_entry *entry = &set->image_entries[idx];
   if (_view != VK_NULL_HANDLE) {
      VK_FROM_HANDLE(ghcivk_buffer_view, view, _view);
      entry->buf_view = view;
      if (view->buffer && view->buffer->mem) {
         uint32_t bo_flags = DRM_GHCI_SUBMIT_BO_READ;
         if (type == VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER)
            bo_flags |= DRM_GHCI_SUBMIT_BO_WRITE;
         ghcivk_set_slot_bo(set, b, elem, view->buffer->mem->bo.handle,
                            bo_flags);
      } else {
         ghcivk_set_slot_bo(set, b, elem, 0u, 0u);
      }
   } else {
      entry->buf_view = NULL;
      ghcivk_set_slot_bo(set, b, elem, 0u, 0u);
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_UpdateDescriptorSets(VkDevice _device, uint32_t descriptorWriteCount,
                            const VkWriteDescriptorSet *pDescriptorWrites,
                            uint32_t descriptorCopyCount,
                            const VkCopyDescriptorSet *pDescriptorCopies)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   for (uint32_t i = 0; i < descriptorWriteCount; i++) {
      const VkWriteDescriptorSet *w = &pDescriptorWrites[i];
      VK_FROM_HANDLE(ghcivk_descriptor_set, set, w->dstSet);
      uint32_t bi = ghcivk_layout_find_binding_idx(set->layout, w->dstBinding);
      if (bi == UINT32_MAX)
         continue;
      const struct ghcivk_descriptor_binding *b = &set->layout->bindings[bi];

      if (w->descriptorType == VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK) {
         const VkWriteDescriptorSetInlineUniformBlock *iub =
            vk_find_struct_const(w->pNext,
                                 WRITE_DESCRIPTOR_SET_INLINE_UNIFORM_BLOCK);
         if (iub && iub->pData && w->dstArrayElement < b->descriptor_count) {
            uint32_t buf_table_aligned =
               align(MAX2(set->layout->buffer_table_size, 64u), 64u);
            uint32_t copy = MIN2(iub->dataSize,
                                 b->descriptor_count - w->dstArrayElement);
            memcpy((uint8_t *)set->table_cpu + buf_table_aligned +
                      b->inline_offset_bytes + w->dstArrayElement,
                   iub->pData, copy);
         }
         continue;
      }

      /* M-27: Spill across consecutive bindings when descriptorCount exceeds binding. */
      uint32_t elem = w->dstArrayElement;
      for (uint32_t j = 0; j < w->descriptorCount; j++) {
         while (bi < set->layout->binding_count &&
                elem >= set->layout->bindings[bi].descriptor_count) {
            elem -= set->layout->bindings[bi].descriptor_count;
            bi++;
         }
         if (bi >= set->layout->binding_count)
            break;
         b = &set->layout->bindings[bi];

         switch (w->descriptorType) {
         case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER:
         case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:
         case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC:
         case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC:
            ghcivk_write_buffer_desc(device, set, b, elem, w->descriptorType,
                                     &w->pBufferInfo[j]);
            break;
         case VK_DESCRIPTOR_TYPE_SAMPLER:
         case VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER:
         case VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE:
         case VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:
         case VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT:
            ghcivk_write_image_desc(device, set, b, elem, w->descriptorType,
                                    &w->pImageInfo[j]);
            break;
         case VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER:
         case VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER:
            ghcivk_write_texel_buf_desc(device, set, b, elem, w->descriptorType,
                                        w->pTexelBufferView[j]);
            break;
         default:
            break;
         }
         elem++;
      }
      ghcivk_set_rebuild_bo_refs(set);
   }

   for (uint32_t i = 0; i < descriptorCopyCount; i++) {
      const VkCopyDescriptorSet *c = &pDescriptorCopies[i];
      VK_FROM_HANDLE(ghcivk_descriptor_set, src, c->srcSet);
      VK_FROM_HANDLE(ghcivk_descriptor_set, dst, c->dstSet);
      uint32_t sbi = ghcivk_layout_find_binding_idx(src->layout, c->srcBinding);
      uint32_t dbi = ghcivk_layout_find_binding_idx(dst->layout, c->dstBinding);
      if (sbi == UINT32_MAX || dbi == UINT32_MAX)
         continue;
      const struct ghcivk_descriptor_binding *sb = &src->layout->bindings[sbi];
      const struct ghcivk_descriptor_binding *db = &dst->layout->bindings[dbi];

      if (db->type == VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK &&
          sb->type == VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK) {
         uint32_t src_aligned =
            align(MAX2(src->layout->buffer_table_size, 64u), 64u);
         uint32_t dst_aligned =
            align(MAX2(dst->layout->buffer_table_size, 64u), 64u);
         if (c->srcArrayElement < sb->descriptor_count &&
             c->dstArrayElement < db->descriptor_count) {
            uint32_t max_src = sb->descriptor_count - c->srcArrayElement;
            uint32_t max_dst = db->descriptor_count - c->dstArrayElement;
            uint32_t copy = MIN2(c->descriptorCount, MIN2(max_src, max_dst));
            memcpy((uint8_t *)dst->table_cpu + dst_aligned +
                      db->inline_offset_bytes + c->dstArrayElement,
                   (const uint8_t *)src->table_cpu + src_aligned +
                      sb->inline_offset_bytes + c->srcArrayElement,
                   copy);
         }
         continue;
      }

      /* M-27 + M-16: Spill copies across consecutive bindings and copy per-slot BO ref. */
      uint32_t se = c->srcArrayElement;
      uint32_t de = c->dstArrayElement;
      for (uint32_t j = 0; j < c->descriptorCount; j++) {
         while (sbi < src->layout->binding_count &&
                se >= src->layout->bindings[sbi].descriptor_count) {
            se -= src->layout->bindings[sbi].descriptor_count;
            sbi++;
         }
         while (dbi < dst->layout->binding_count &&
                de >= dst->layout->bindings[dbi].descriptor_count) {
            de -= dst->layout->bindings[dbi].descriptor_count;
            dbi++;
         }
         if (sbi >= src->layout->binding_count ||
             dbi >= dst->layout->binding_count)
            break;
         sb = &src->layout->bindings[sbi];
         db = &dst->layout->bindings[dbi];

         if (ghcivk_desc_is_buffer(db->type) && ghcivk_desc_is_buffer(sb->type)) {
            memcpy((uint8_t *)dst->table_cpu + db->offset_bytes +
                      de * sizeof(GhciBufferDescriptor),
                   (const uint8_t *)src->table_cpu + sb->offset_bytes +
                      se * sizeof(GhciBufferDescriptor),
                   sizeof(GhciBufferDescriptor));
         } else if (!ghcivk_desc_is_buffer(db->type) &&
                    !ghcivk_desc_is_buffer(sb->type)) {
            dst->image_entries[db->offset_bytes + de] =
               src->image_entries[sb->offset_bytes + se];
         }
         uint32_t ss = sb->slot_bo_base + se;
         uint32_t ds = db->slot_bo_base + de;
         if (ss < src->slot_bo_count && ds < dst->slot_bo_count)
            dst->slot_bos[ds] = src->slot_bos[ss];
         se++;
         de++;
      }
      ghcivk_set_rebuild_bo_refs(dst);
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_UpdateDescriptorSetWithTemplate(
   VkDevice _device, VkDescriptorSet descriptorSet,
   VkDescriptorUpdateTemplate descriptorUpdateTemplate, const void *pData)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_descriptor_set, set, descriptorSet);
   VK_FROM_HANDLE(vk_descriptor_update_template, templ,
                  descriptorUpdateTemplate);

   for (uint32_t i = 0; i < templ->entry_count; i++) {
      const struct vk_descriptor_template_entry *e = &templ->entries[i];
      uint32_t bi = ghcivk_layout_find_binding_idx(set->layout, e->binding);
      if (bi == UINT32_MAX)
         continue;
      const struct ghcivk_descriptor_binding *b = &set->layout->bindings[bi];

      const uint8_t *ptr = (const uint8_t *)pData + e->offset;
      if (e->type == VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK) {
         if (e->array_element < b->descriptor_count) {
            uint32_t buf_table_aligned =
               align(MAX2(set->layout->buffer_table_size, 64u), 64u);
            uint32_t copy = MIN2(e->array_count,
                                 b->descriptor_count - e->array_element);
            memcpy((uint8_t *)set->table_cpu + buf_table_aligned +
                      b->inline_offset_bytes + e->array_element,
                   ptr, copy);
         }
         continue;
      }
      uint32_t elem = e->array_element;
      for (uint32_t j = 0; j < e->array_count; j++) {
         while (bi < set->layout->binding_count &&
                elem >= set->layout->bindings[bi].descriptor_count) {
            elem -= set->layout->bindings[bi].descriptor_count;
            bi++;
         }
         if (bi >= set->layout->binding_count)
            break;
         b = &set->layout->bindings[bi];

         switch (e->type) {
         case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER:
         case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER:
         case VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC:
         case VK_DESCRIPTOR_TYPE_STORAGE_BUFFER_DYNAMIC:
            ghcivk_write_buffer_desc(device, set, b, elem, e->type,
                                     (const VkDescriptorBufferInfo *)ptr);
            break;
         case VK_DESCRIPTOR_TYPE_SAMPLER:
         case VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER:
         case VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE:
         case VK_DESCRIPTOR_TYPE_STORAGE_IMAGE:
         case VK_DESCRIPTOR_TYPE_INPUT_ATTACHMENT:
            ghcivk_write_image_desc(device, set, b, elem, e->type,
                                    (const VkDescriptorImageInfo *)ptr);
            break;
         case VK_DESCRIPTOR_TYPE_UNIFORM_TEXEL_BUFFER:
         case VK_DESCRIPTOR_TYPE_STORAGE_TEXEL_BUFFER:
            ghcivk_write_texel_buf_desc(device, set, b, elem, e->type,
                                        *(const VkBufferView *)ptr);
            break;
         default:
            break;
         }
         ptr += e->stride;
         elem++;
      }
   }
   ghcivk_set_rebuild_bo_refs(set);
}
