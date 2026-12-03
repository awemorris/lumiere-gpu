/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_image.c: images, buffers, views and memory bindings.  The image
 * layout is the one of ghci.md 8.5.2:
 *
 *  - linear: rows aligned to 64 bytes (GHCI_LAYOUT_ALIGN);
 *  - optimal: 8x8-texel tiles (2x2 blocks of a compressed format), a row of
 *    tiles aligned to 256 bytes, each level at a 256-byte aligned offset;
 *  - a layer holds its levels one after another; the layer stride
 *    (slice_pitch_bytes) is the aligned size of one layer.
 */

#include "ghcivk_private.h"

#include "ghci/ghci_cmd.h"
#include "util/format/u_format.h"
#include "util/u_math.h"
#include "vk_buffer.h"
#include "vk_format.h"
#include "vk_image.h"
#include "vk_util.h"
#include "wsi_common.h"

#define GHCIVK_LINEAR_ALIGN   64u
#define GHCIVK_TILED_ALIGN    256u
#define GHCIVK_TILE_TEXELS    8u
/* The alignment of a whole resource: a page, so that a resource can be
 * scanned out or shared alone. */
#define GHCIVK_RESOURCE_ALIGN 4096u

static void
ghcivk_image_layout(struct ghcivk_image *image)
{
   enum pipe_format pf = vk_format_to_pipe_format(image->vk.format);
   const uint32_t bw = util_format_get_blockwidth(pf);
   const uint32_t bh = util_format_get_blockheight(pf);
   const uint32_t bpb = util_format_get_blocksize(pf);
   const uint32_t level_align = image->tiled ? GHCIVK_TILED_ALIGN
                                             : GHCIVK_LINEAR_ALIGN;
   uint64_t offset = 0;

   for (uint32_t l = 0; l < image->vk.mip_levels; l++) {
      const VkExtent3D e = vk_image_mip_level_extent(&image->vk, l);
      const uint32_t bx = DIV_ROUND_UP(e.width, bw);
      const uint32_t by = DIV_ROUND_UP(e.height, bh);
      struct ghcivk_image_level *lv = &image->levels[l];

      if (image->tiled) {
         /* An 8x8-texel tile is (8 / block width)^2 blocks. */
         const uint32_t tile_blocks_x = MAX2(GHCIVK_TILE_TEXELS / bw, 1u);
         const uint32_t tile_blocks_y = MAX2(GHCIVK_TILE_TEXELS / bh, 1u);
         const uint32_t tile_bytes = tile_blocks_x * tile_blocks_y * bpb;
         const uint32_t tiles_x = DIV_ROUND_UP(bx, tile_blocks_x);
         const uint32_t tiles_y = DIV_ROUND_UP(by, tile_blocks_y);

         lv->row_pitch = align(tiles_x * tile_bytes, GHCIVK_TILED_ALIGN);
         lv->slice_size = (uint64_t)lv->row_pitch * tiles_y;
      } else {
         lv->row_pitch = align(bx * bpb, GHCIVK_LINEAR_ALIGN);
         lv->slice_size = align64((uint64_t)lv->row_pitch * by,
                                  GHCIVK_LINEAR_ALIGN);
      }

      offset = align64(offset, level_align);
      lv->offset = offset;
      offset += lv->slice_size * e.depth * image->vk.samples;
   }

   image->layer_stride = align64(offset, level_align);
   image->size = image->layer_stride * image->vk.array_layers;
}

static void
ghcivk_image_init_common(struct ghcivk_image *image,
                         const VkImageCreateInfo *pCreateInfo)
{
   const struct wsi_image_create_info *wsi_info =
      vk_find_struct_const(pCreateInfo->pNext, WSI_IMAGE_CREATE_INFO_MESA);
   image->tiled = (pCreateInfo->tiling == VK_IMAGE_TILING_OPTIMAL) && !wsi_info;
   ghcivk_image_layout(image);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateImage(VkDevice _device, const VkImageCreateInfo *pCreateInfo,
                   const VkAllocationCallbacks *pAllocator, VkImage *pImage)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   /* Formats the hardware does not know, DRM modifiers and multi-planar
    * images come later. */
   if (pCreateInfo->tiling != VK_IMAGE_TILING_LINEAR &&
       pCreateInfo->tiling != VK_IMAGE_TILING_OPTIMAL)
      return vk_error(device, VK_ERROR_FEATURE_NOT_PRESENT);
   if (vk_format_get_plane_count(pCreateInfo->format) != 1 ||
       vk_format_to_pipe_format(pCreateInfo->format) == PIPE_FORMAT_NONE)
      return vk_error(device, VK_ERROR_FORMAT_NOT_SUPPORTED);
   if (pCreateInfo->mipLevels > 15)
      return vk_error(device, VK_ERROR_FEATURE_NOT_PRESENT);

   struct ghcivk_image *image =
      vk_image_create(&device->vk, pCreateInfo, pAllocator, sizeof(*image));
   if (!image)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   ghcivk_image_init_common(image, pCreateInfo);

   *pImage = ghcivk_image_to_handle(image);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyImage(VkDevice _device, VkImage _image,
                    const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_image, image, _image);

   if (image)
      vk_image_destroy(&device->vk, pAllocator, &image->vk);
}

static void
ghcivk_fill_requirements(VkMemoryRequirements2 *req, uint64_t size,
                         uint64_t alignment, bool prefers_dedicated)
{
   req->memoryRequirements = (VkMemoryRequirements) {
      .size = align64(size, alignment),
      .alignment = alignment,
      /* The one memory type (ghcivk_physical_device.c). */
      .memoryTypeBits = 1,
   };

   VkMemoryDedicatedRequirements *ded =
      vk_find_struct(req->pNext, MEMORY_DEDICATED_REQUIREMENTS);
   if (ded) {
      ded->prefersDedicatedAllocation = prefers_dedicated;
      ded->requiresDedicatedAllocation = false;
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetImageMemoryRequirements2(VkDevice _device,
                                   const VkImageMemoryRequirementsInfo2 *pInfo,
                                   VkMemoryRequirements2 *pMemoryRequirements)
{
   VK_FROM_HANDLE(ghcivk_image, image, pInfo->image);

   ghcivk_fill_requirements(pMemoryRequirements, image->size,
                            GHCIVK_RESOURCE_ALIGN,
                            image->vk.external_handle_types != 0);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDeviceImageMemoryRequirements(
   VkDevice _device, const VkDeviceImageMemoryRequirements *pInfo,
   VkMemoryRequirements2 *pMemoryRequirements)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   struct ghcivk_image tmp = {0};

   vk_image_init(&device->vk, &tmp.vk, pInfo->pCreateInfo);
   ghcivk_image_init_common(&tmp, pInfo->pCreateInfo);
   ghcivk_fill_requirements(pMemoryRequirements, tmp.size,
                            GHCIVK_RESOURCE_ALIGN,
                            tmp.vk.external_handle_types != 0);
   vk_image_finish(&tmp.vk);
}

static void
ghcivk_fill_subresource_layout(const struct ghcivk_image *image,
                               const VkImageSubresource *subres,
                               VkSubresourceLayout *layout)
{
   const struct ghcivk_image_level *lv = &image->levels[subres->mipLevel];
   const VkExtent3D e = vk_image_mip_level_extent(&image->vk, subres->mipLevel);

   *layout = (VkSubresourceLayout) {
      .offset = image->layer_stride * subres->arrayLayer + lv->offset,
      .size = lv->slice_size * e.depth,
      .rowPitch = lv->row_pitch,
      .arrayPitch = image->layer_stride,
      .depthPitch = lv->slice_size,
   };
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetImageSubresourceLayout(VkDevice _device, VkImage _image,
                                 const VkImageSubresource *pSubresource,
                                 VkSubresourceLayout *pLayout)
{
   VK_FROM_HANDLE(ghcivk_image, image, _image);
   ghcivk_fill_subresource_layout(image, pSubresource, pLayout);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetImageSubresourceLayout2(VkDevice _device, VkImage _image,
                                  const VkImageSubresource2 *pSubresource,
                                  VkSubresourceLayout2 *pLayout)
{
   VK_FROM_HANDLE(ghcivk_image, image, _image);
   ghcivk_fill_subresource_layout(image, &pSubresource->imageSubresource,
                                  &pLayout->subresourceLayout);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDeviceImageSubresourceLayout(
   VkDevice _device, const VkDeviceImageSubresourceInfo *pInfo,
   VkSubresourceLayout2 *pLayout)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   struct ghcivk_image tmp = {0};

   vk_image_init(&device->vk, &tmp.vk, pInfo->pCreateInfo);
   ghcivk_image_init_common(&tmp, pInfo->pCreateInfo);
   ghcivk_fill_subresource_layout(&tmp,
                                  &pInfo->pSubresource->imageSubresource,
                                  &pLayout->subresourceLayout);
   vk_image_finish(&tmp.vk);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_BindImageMemory2(VkDevice _device, uint32_t bindInfoCount,
                        const VkBindImageMemoryInfo *pBindInfos)
{
   for (uint32_t i = 0; i < bindInfoCount; i++) {
      const VkBindImageMemoryInfo *info = &pBindInfos[i];
      VK_FROM_HANDLE(ghcivk_image, image, info->image);
      VK_FROM_HANDLE(ghcivk_device_memory, mem, info->memory);

      image->mem = mem;
      image->offset = info->memoryOffset;
      image->gpu_va = mem->gpu_va + info->memoryOffset;
   }
   return VK_SUCCESS;
}

static uint8_t
ghcivk_tex_dimension(VkImageViewType view_type)
{
   switch (view_type) {
   case VK_IMAGE_VIEW_TYPE_1D:
   case VK_IMAGE_VIEW_TYPE_1D_ARRAY:
      return 0;
   case VK_IMAGE_VIEW_TYPE_2D:
   case VK_IMAGE_VIEW_TYPE_2D_ARRAY:
      return 1;
   case VK_IMAGE_VIEW_TYPE_3D:
      return 2;
   case VK_IMAGE_VIEW_TYPE_CUBE:
   case VK_IMAGE_VIEW_TYPE_CUBE_ARRAY:
      return 3;
   default:
      return 1;
   }
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateImageView(VkDevice _device,
                       const VkImageViewCreateInfo *pCreateInfo,
                       const VkAllocationCallbacks *pAllocator,
                       VkImageView *pView)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_image, image, pCreateInfo->image);

   struct ghcivk_image_view *view =
      vk_image_view_create(&device->vk, pCreateInfo, pAllocator, sizeof(*view));
   if (!view)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   view->image = image;

   const uint32_t base_mip = view->vk.base_mip_level;
   const uint32_t base_layer = view->vk.base_array_layer;
   const struct ghcivk_image_level *lv = &image->levels[base_mip];
   const VkExtent3D e = vk_image_mip_level_extent(&image->vk, base_mip);

   uint64_t base_va = image->gpu_va;
   if (base_va) {
      if (image->vk.image_type == VK_IMAGE_TYPE_3D)
         base_va += lv->offset +
                    lv->slice_size * view->vk.storage.z_slice_offset;
      else
         base_va += image->layer_stride * base_layer + lv->offset;
   }

   view->att_va = base_va;
   view->att_row_pitch = lv->row_pitch;

   uint16_t flags = 0;
   if (image->tiled)
      flags |= 1u << 0;
   if (vk_format_is_srgb(view->vk.view_format))
      flags |= 1u << 1;

   uint16_t depth_or_layers =
      (pCreateInfo->viewType == VK_IMAGE_VIEW_TYPE_3D)
         ? (uint16_t)e.depth
         : (uint16_t)view->vk.layer_count;

   uint32_t swizzle = ((uint32_t)(view->vk.swizzle.r & 7u) << 0) |
                      ((uint32_t)(view->vk.swizzle.g & 7u) << 3) |
                      ((uint32_t)(view->vk.swizzle.b & 7u) << 6) |
                      ((uint32_t)(view->vk.swizzle.a & 7u) << 9);

   view->tex_desc = (GhciTextureDescriptor) {
      .base_address = image->gpu_va ? image->gpu_va + image->layer_stride * base_layer + lv->offset : 0,
      .width = (uint16_t)e.width,
      .height = (uint16_t)e.height,
      .depth = depth_or_layers,
      .format = (uint8_t)ghcivk_vk_to_ghci_format(view->vk.view_format),
      .mip_levels = (uint8_t)view->vk.level_count,
      .row_pitch_bytes = lv->row_pitch,
      .slice_pitch_bytes = (uint32_t)image->layer_stride,
      .sample_count = (uint8_t)image->vk.samples,
      .dimension = ghcivk_tex_dimension(pCreateInfo->viewType),
      .flags = flags,
      .component_swizzle = swizzle,
   };

   *pView = ghcivk_image_view_to_handle(view);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyImageView(VkDevice _device, VkImageView _view,
                        const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_image_view, view, _view);

   if (view)
      vk_image_view_destroy(&device->vk, pAllocator, &view->vk);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateBuffer(VkDevice _device, const VkBufferCreateInfo *pCreateInfo,
                    const VkAllocationCallbacks *pAllocator, VkBuffer *pBuffer)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   struct ghcivk_buffer *buffer =
      vk_buffer_create(&device->vk, pCreateInfo, pAllocator, sizeof(*buffer));
   if (!buffer)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   *pBuffer = ghcivk_buffer_to_handle(buffer);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyBuffer(VkDevice _device, VkBuffer _buffer,
                     const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_buffer, buffer, _buffer);

   if (buffer)
      vk_buffer_destroy(&device->vk, pAllocator, &buffer->vk);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetBufferMemoryRequirements2(
   VkDevice _device, const VkBufferMemoryRequirementsInfo2 *pInfo,
   VkMemoryRequirements2 *pMemoryRequirements)
{
   VK_FROM_HANDLE(ghcivk_buffer, buffer, pInfo->buffer);

   /* 64 bytes: the uniform buffer offset alignment and the line size. */
   ghcivk_fill_requirements(pMemoryRequirements, MAX2(buffer->vk.size, 1), 64,
                            false);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDeviceBufferMemoryRequirements(
   VkDevice _device, const VkDeviceBufferMemoryRequirements *pInfo,
   VkMemoryRequirements2 *pMemoryRequirements)
{
   ghcivk_fill_requirements(pMemoryRequirements,
                            MAX2(pInfo->pCreateInfo->size, 1), 64, false);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_BindBufferMemory2(VkDevice _device, uint32_t bindInfoCount,
                         const VkBindBufferMemoryInfo *pBindInfos)
{
   for (uint32_t i = 0; i < bindInfoCount; i++) {
      const VkBindBufferMemoryInfo *info = &pBindInfos[i];
      VK_FROM_HANDLE(ghcivk_buffer, buffer, info->buffer);
      VK_FROM_HANDLE(ghcivk_device_memory, mem, info->memory);

      buffer->mem = mem;
      buffer->offset = info->memoryOffset;
      buffer->gpu_va = mem->gpu_va + info->memoryOffset;
   }
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateBufferView(VkDevice _device,
                        const VkBufferViewCreateInfo *pCreateInfo,
                        const VkAllocationCallbacks *pAllocator,
                        VkBufferView *pView)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_buffer, buffer, pCreateInfo->buffer);

   struct ghcivk_buffer_view *view =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*view),
                       VK_OBJECT_TYPE_BUFFER_VIEW);
   if (!view)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   view->buffer = buffer;
   view->format = pCreateInfo->format;
   view->offset = pCreateInfo->offset;
   view->range = vk_buffer_range(&buffer->vk, pCreateInfo->offset,
                                 pCreateInfo->range);

   *pView = ghcivk_buffer_view_to_handle(view);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyBufferView(VkDevice _device, VkBufferView _view,
                         const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_buffer_view, view, _view);

   if (view)
      vk_object_free(&device->vk, pAllocator, view);
}
