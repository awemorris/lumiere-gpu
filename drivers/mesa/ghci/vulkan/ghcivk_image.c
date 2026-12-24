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
#include "ghci/ghci_layout.h"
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

static bool
ghcivk_format_is_ycbcr(VkFormat format)
{
   uint32_t g = ghcivk_vk_to_ghci_format(format);
   return g >= GHCI_FMT_G8B8G8R8_422_UNORM &&
          g <= GHCI_FMT_G8_B8R8_2PLANE_422_UNORM;
}

static void
ghcivk_image_layout(struct ghcivk_image *image)
{
   uint32_t gfmt = ghcivk_vk_to_ghci_format(image->vk.format);

   /* GHCI 1.1 Y'CbCr packed & multi-planar layouts (§8.5.2). */
   if (gfmt >= GHCI_FMT_G8B8G8R8_422_UNORM &&
       gfmt <= GHCI_FMT_G8_B8R8_2PLANE_422_UNORM) {
      uint32_t w = MAX2(image->vk.extent.width, 2u);
      uint32_t h = MAX2(image->vk.extent.height, 2u);
      memset(image->plane_offsets, 0, sizeof(image->plane_offsets));
      memset(image->plane_pitches, 0, sizeof(image->plane_pitches));
      if (gfmt == GHCI_FMT_G8B8G8R8_422_UNORM ||
          gfmt == GHCI_FMT_B8G8R8G8_422_UNORM) {
         uint32_t row = align(((w + 1u) / 2u) * 4u, 4u);
         uint64_t plane = align64((uint64_t)row * h, GHCI_LAYOUT_ALIGN);
         image->plane_pitches[0] = row;
         image->levels[0] = (struct ghcivk_image_level) {
            .offset = 0, .row_pitch = row, .slice_size = plane,
         };
         image->layer_stride = plane;
         image->size = plane * image->vk.array_layers;
         return;
      }
      bool is_420 = (gfmt == GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM ||
                     gfmt == GHCI_FMT_G8_B8R8_2PLANE_420_UNORM);
      bool is_3plane = (gfmt == GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM ||
                        gfmt == GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM);
      uint32_t y_pitch = align(w, 2u);
      uint64_t y_bytes = align64((uint64_t)y_pitch * h, GHCI_LAYOUT_ALIGN);
      uint32_t ch_h = is_420 ? ((h + 1u) / 2u) : h;
      uint32_t c_pitch = is_3plane ? align((w + 1u) / 2u, 2u) : align(w, 2u);
      uint64_t c_bytes = align64((uint64_t)c_pitch * ch_h, GHCI_LAYOUT_ALIGN);

      image->plane_offsets[0] = 0;
      image->plane_pitches[0] = y_pitch;
      image->plane_offsets[1] = (uint32_t)y_bytes;
      image->plane_pitches[1] = c_pitch;
      uint64_t total = y_bytes + c_bytes;
      if (is_3plane) {
         image->plane_offsets[2] = (uint32_t)total;
         image->plane_pitches[2] = c_pitch;
         total += c_bytes;
      }
      image->levels[0] = (struct ghcivk_image_level) {
         .offset = 0, .row_pitch = y_pitch, .slice_size = total,
      };
      image->layer_stride = total;
      image->size = total * image->vk.array_layers;
      return;
   }

   enum pipe_format pf = vk_format_to_pipe_format(image->vk.format);
   const uint32_t bw = MAX2(util_format_get_blockwidth(pf), 1u);
   const uint32_t bh = MAX2(util_format_get_blockheight(pf), 1u);
   const uint32_t bpb = util_format_get_blocksize(pf);

   /* Arbitrary bw x bh compressed blocks (ASTC 4x4..12x12, §8.5.2). */
   if ((bw > 1u || bh > 1u) && (bw != 4u || bh != 4u)) {
      uint64_t offset = 0;
      for (uint32_t l = 0; l < image->vk.mip_levels; l++) {
         uint32_t wl = ghci_layout_extent(image->vk.extent.width, l);
         uint32_t hl = ghci_layout_extent(image->vk.extent.height, l);
         uint32_t dl = ghci_layout_extent(image->vk.extent.depth, l);
         uint32_t row_pitch = DIV_ROUND_UP(wl, bw) * bpb;
         uint32_t block_rows = DIV_ROUND_UP(hl, bh);
         uint64_t slice = align64((uint64_t)row_pitch * block_rows,
                                  GHCI_LAYOUT_ALIGN);
         image->levels[l] = (struct ghcivk_image_level) {
            .offset = offset,
            .row_pitch = row_pitch,
            .slice_size = slice,
         };
         offset += slice * dl;
      }
      image->layer_stride = offset;
      image->size = offset * image->vk.array_layers;
      return;
   }

   const struct ghci_layout_image layout = {
      .texel_bytes = bpb,
      .block = (bw > 1u || bh > 1u) ? 1u : 0u,
      .width = image->vk.extent.width,
      .height = image->vk.extent.height,
      .depth = image->vk.extent.depth,
      .levels = image->vk.mip_levels,
      .layers = image->vk.array_layers,
      .samples = image->vk.samples,
      .attachment = (image->vk.usage &
                     (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                      VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT))
                       ? 1u
                       : 0u,
   };

   for (uint32_t l = 0; l < image->vk.mip_levels; l++) {
      struct ghcivk_image_level *lv = &image->levels[l];
      lv->row_pitch = ghci_layout_row(&layout, l);
      lv->slice_size = ghci_layout_plane(&layout, l);
      lv->offset = ghci_layout_level_offset(&layout, l);
   }

   image->layer_stride = ghci_layout_layer_stride(&layout);
   image->size = ghci_layout_size(&layout);
}

static void
ghcivk_image_init_common(struct ghcivk_image *image,
                         const VkImageCreateInfo *pCreateInfo)
{
   /* GHCI Version 1 lays every image out in linear rows (ghci_layout.h). */
   (void)pCreateInfo;
   image->tiled = false;
   ghcivk_image_layout(image);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateImage(VkDevice _device, const VkImageCreateInfo *pCreateInfo,
                   const VkAllocationCallbacks *pAllocator, VkImage *pImage)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_ycbcr = ghcivk_format_is_ycbcr(pCreateInfo->format);

   if (pCreateInfo->tiling != VK_IMAGE_TILING_LINEAR &&
       pCreateInfo->tiling != VK_IMAGE_TILING_OPTIMAL)
      return vk_error(device, VK_ERROR_FEATURE_NOT_PRESENT);
   if (is_ycbcr) {
      if (!(ghci_dev_cap2(&pdev->dev) & GHCI_CAP2_SAMPLER_YCBCR))
         return vk_error(device, VK_ERROR_FORMAT_NOT_SUPPORTED);
   } else if (vk_format_get_plane_count(pCreateInfo->format) != 1 ||
              vk_format_to_pipe_format(pCreateInfo->format) == PIPE_FORMAT_NONE) {
      return vk_error(device, VK_ERROR_FORMAT_NOT_SUPPORTED);
   }
   uint32_t tex_limits =
      ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_TEX_LIMITS);
   uint32_t max_mips = (tex_limits & 0xFu) ? (tex_limits & 0xFu) : 15u;
   if (pCreateInfo->mipLevels > max_mips)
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
ghcivk_fill_requirements(struct ghcivk_device *device,
                         VkMemoryRequirements2 *req, uint64_t size,
                         uint64_t alignment, bool prefers_dedicated)
{
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   uint32_t type_bits = (1u << pdev->memory_type_count) - 1u;

   req->memoryRequirements = (VkMemoryRequirements) {
      .size = align64(size, alignment),
      .alignment = alignment,
      .memoryTypeBits = type_bits,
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
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_image, image, pInfo->image);

   ghcivk_fill_requirements(device, pMemoryRequirements, image->size,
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
   ghcivk_fill_requirements(device, pMemoryRequirements, tmp.size,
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

static uint32_t
ghcivk_map_swizzle(VkComponentSwizzle swz, uint32_t identity_ch)
{
   switch (swz) {
   case VK_COMPONENT_SWIZZLE_ZERO:
      return 0u;
   case VK_COMPONENT_SWIZZLE_ONE:
      return 1u;
   case VK_COMPONENT_SWIZZLE_R:
      return 2u;
   case VK_COMPONENT_SWIZZLE_G:
      return 3u;
   case VK_COMPONENT_SWIZZLE_B:
      return 4u;
   case VK_COMPONENT_SWIZZLE_A:
      return 5u;
   case VK_COMPONENT_SWIZZLE_IDENTITY:
   default:
      return 2u + identity_ch;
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
      flags |= GHCI_TEX_FLAG_TILED;
   if (view->vk.aspects == VK_IMAGE_ASPECT_STENCIL_BIT)
      flags |= GHCI_TEX_FLAG_STENCIL_ASPECT;
   if (image->vk.samples == 1 &&
       (image->vk.usage & (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                           VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)))
      flags |= GHCI_TEX_FLAG_ROW_ALIGN_LOG2(1);
   if (pCreateInfo->viewType == VK_IMAGE_VIEW_TYPE_1D_ARRAY ||
       pCreateInfo->viewType == VK_IMAGE_VIEW_TYPE_2D_ARRAY ||
       pCreateInfo->viewType == VK_IMAGE_VIEW_TYPE_CUBE_ARRAY)
      flags |= GHCI_TEX_FLAG_ARRAY;

   uint16_t depth_or_layers =
      (pCreateInfo->viewType == VK_IMAGE_VIEW_TYPE_3D)
         ? (uint16_t)e.depth
         : (uint16_t)view->vk.layer_count;

   uint32_t swizzle =
      (ghcivk_map_swizzle(view->vk.swizzle.r, 0u) << 0) |
      (ghcivk_map_swizzle(view->vk.swizzle.g, 1u) << 3) |
      (ghcivk_map_swizzle(view->vk.swizzle.b, 2u) << 6) |
      (ghcivk_map_swizzle(view->vk.swizzle.a, 3u) << 9);

   uint32_t slice_pitch = 0u;
   if (image->vk.image_type == VK_IMAGE_TYPE_3D)
      slice_pitch = (uint32_t)lv->slice_size;
   else if ((flags & GHCI_TEX_FLAG_ARRAY) ||
            pCreateInfo->viewType == VK_IMAGE_VIEW_TYPE_CUBE)
      slice_pitch = (uint32_t)image->layer_stride;

   view->tex_desc = (GhciTextureDescriptor) {
      .base_address = base_va,
      .width = (uint16_t)e.width,
      .height = (uint16_t)e.height,
      .depth = depth_or_layers,
      .format = (uint8_t)ghcivk_vk_to_ghci_format(view->vk.view_format),
      .mip_levels = (uint8_t)view->vk.level_count,
      .row_pitch_bytes = lv->row_pitch,
      .slice_pitch_bytes = slice_pitch,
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
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_buffer, buffer, pInfo->buffer);

   /* 64 bytes: the uniform buffer offset alignment and the line size. */
   ghcivk_fill_requirements(device, pMemoryRequirements,
                            MAX2(buffer->vk.size, 1), 64, false);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDeviceBufferMemoryRequirements(
   VkDevice _device, const VkDeviceBufferMemoryRequirements *pInfo,
   VkMemoryRequirements2 *pMemoryRequirements)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   ghcivk_fill_requirements(device, pMemoryRequirements,
                            MAX2(pInfo->pCreateInfo->size, 1), 64, false);
}

VKAPI_ATTR VkDeviceAddress VKAPI_CALL
ghcivk_GetBufferDeviceAddress(VkDevice _device,
                              const VkBufferDeviceAddressInfo *pInfo)
{
   VK_FROM_HANDLE(ghcivk_buffer, buffer, pInfo->buffer);
   return buffer->gpu_va;
}

VKAPI_ATTR uint64_t VKAPI_CALL
ghcivk_GetBufferOpaqueCaptureAddress(VkDevice _device,
                                     const VkBufferDeviceAddressInfo *pInfo)
{
   VK_FROM_HANDLE(ghcivk_buffer, buffer, pInfo->buffer);
   return buffer->gpu_va;
}

VKAPI_ATTR uint64_t VKAPI_CALL
ghcivk_GetDeviceMemoryOpaqueCaptureAddress(
   VkDevice _device, const VkDeviceMemoryOpaqueCaptureAddressInfo *pInfo)
{
   VK_FROM_HANDLE(ghcivk_device_memory, mem, pInfo->memory);
   return mem->gpu_va;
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

   {
      struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
      enum pipe_format pf = vk_format_to_pipe_format(pCreateInfo->format);
      uint32_t texel_bytes = util_format_get_blocksize(pf);
      uint64_t elements = texel_bytes ? (view->range / texel_bytes) : 0;

      if (ghci_dev_is_v11(&pdev->dev)) {
         /* GHCI 1.1 native 1D typed uniform texel buffer (§8.3). */
         uint32_t count = (uint32_t)MIN2(elements, UINT32_MAX);
         view->tex_desc = (GhciTextureDescriptor) {
            .base_address =
               (count > 0 && buffer->gpu_va) ? (buffer->gpu_va + view->offset)
                                             : 0ull,
            .width = (uint16_t)(count & 0xFFFFu),
            .height = (uint16_t)(count >> 16),
            .depth = 1u,
            .format = (uint8_t)ghcivk_vk_to_ghci_format(pCreateInfo->format),
            .mip_levels = 1u,
            .row_pitch_bytes = 0u,
            .slice_pitch_bytes = 0u,
            .sample_count = 1u,
            .dimension = GHCI_TEX_DIM_1D,
            .flags = GHCI_TEX_FLAG_TEXEL_BUFFER,
            .component_swizzle = 2u | (3u << 3) | (4u << 6) | (5u << 9),
         };
      } else {
         uint32_t width = (elements == 0) ? 1u :
            ((elements > 256u) ? 256u : (uint32_t)elements);
         uint32_t height = (elements == 0) ? 1u :
            MIN2((uint32_t)((elements + 255u) >> 8), 16384u);
         uint32_t row_pitch = width * texel_bytes;
         uint32_t slice_pitch =
            (row_pitch * height + GHCIVK_LINEAR_ALIGN - 1u) &
            ~(GHCIVK_LINEAR_ALIGN - 1u);

         view->tex_desc = (GhciTextureDescriptor) {
            .base_address =
               (elements > 0 && buffer->gpu_va) ? (buffer->gpu_va + view->offset)
                                                : 0ull,
            .width = (uint16_t)width,
            .height = (uint16_t)height,
            .depth = 1u,
            .format = (uint8_t)ghcivk_vk_to_ghci_format(pCreateInfo->format),
            .mip_levels = 1u,
            .row_pitch_bytes = row_pitch,
            .slice_pitch_bytes = slice_pitch,
            .sample_count = 1u,
            .dimension = GHCI_TEX_DIM_2D,
            .flags = 0u,
            .component_swizzle = 2u | (3u << 3) | (4u << 6) | (5u << 9),
         };
      }
   }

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
