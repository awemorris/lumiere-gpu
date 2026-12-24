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

/* Maximum single-image allocation supported by 32-bit descriptor/pitch/stride fields (M-03). */
#define GHCIVK_MAX_IMAGE_SIZE ((uint64_t)UINT32_MAX - (GHCIVK_RESOURCE_ALIGN - 1u))

static bool
ghcivk_checked_align64(uint64_t v, uint64_t a, uint64_t *out)
{
   if (v > UINT64_MAX - (a - 1u))
      return false;
   *out = (v + (a - 1u)) & ~(a - 1u);
   return true;
}

static bool
ghcivk_image_layout_ex(struct ghcivk_image *image, uint64_t *unclamped_size_out)
{
   uint32_t gfmt = ghcivk_vk_to_ghci_format(image->vk.format);
   bool fits_hw = true;

   if (unclamped_size_out)
      *unclamped_size_out = UINT64_MAX;

   /* GHCI 1.1 Y'CbCr packed & multi-planar layouts (§8.5.2), 64-bit checked (M-03/M-36). */
   if (gfmt >= GHCI_FMT_G8B8G8R8_422_UNORM &&
       gfmt <= GHCI_FMT_G8_B8R8_2PLANE_422_UNORM) {
      uint64_t w = MAX2((uint64_t)image->vk.extent.width, 2ull);
      uint64_t h = MAX2((uint64_t)image->vk.extent.height, 2ull);
      memset(image->plane_offsets, 0, sizeof(image->plane_offsets));
      memset(image->plane_pitches, 0, sizeof(image->plane_pitches));
      if (gfmt == GHCI_FMT_G8B8G8R8_422_UNORM ||
          gfmt == GHCI_FMT_B8G8R8G8_422_UNORM) {
         uint64_t row = ((w + 1ull) / 2ull) * 4ull;
         uint64_t raw_plane, plane, total_sz;
         if (__builtin_mul_overflow(row, h, &raw_plane) ||
             !ghcivk_checked_align64(raw_plane, GHCI_LAYOUT_ALIGN, &plane) ||
             __builtin_mul_overflow(plane, (uint64_t)image->vk.array_layers, &total_sz))
            return false;
         if (unclamped_size_out)
            *unclamped_size_out = total_sz;
         if (row > UINT32_MAX || plane > UINT32_MAX ||
             total_sz == 0 || total_sz > GHCIVK_MAX_IMAGE_SIZE)
            fits_hw = false;
         image->plane_pitches[0] = (uint32_t)MIN2(row, UINT32_MAX);
         image->levels[0] = (struct ghcivk_image_level) {
            .offset = 0, .row_pitch = (uint32_t)MIN2(row, UINT32_MAX),
            .slice_size = plane,
         };
         image->layer_stride = plane;
         image->size = fits_hw ? total_sz : 0ull;
         return fits_hw;
      }
      bool is_420 = (gfmt == GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM ||
                     gfmt == GHCI_FMT_G8_B8R8_2PLANE_420_UNORM);
      bool is_3plane = (gfmt == GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM ||
                        gfmt == GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM);
      uint64_t y_pitch = (w + 1ull) & ~1ull;
      uint64_t raw_y, y_bytes, raw_c, c_bytes, total, total_sz;
      uint64_t ch_h = is_420 ? ((h + 1ull) / 2ull) : h;
      uint64_t c_pitch = is_3plane ? (((w + 1ull) / 2ull + 1ull) & ~1ull)
                                   : ((w + 1ull) & ~1ull);
      if (__builtin_mul_overflow(y_pitch, h, &raw_y) ||
          !ghcivk_checked_align64(raw_y, GHCI_LAYOUT_ALIGN, &y_bytes) ||
          __builtin_mul_overflow(c_pitch, ch_h, &raw_c) ||
          !ghcivk_checked_align64(raw_c, GHCI_LAYOUT_ALIGN, &c_bytes) ||
          __builtin_add_overflow(y_bytes, c_bytes, &total))
         return false;

      if (y_pitch > UINT32_MAX || c_pitch > UINT32_MAX || y_bytes > UINT32_MAX)
         fits_hw = false;
      image->plane_offsets[0] = 0;
      image->plane_pitches[0] = (uint32_t)MIN2(y_pitch, UINT32_MAX);
      image->plane_offsets[1] = (uint32_t)MIN2(y_bytes, UINT32_MAX);
      image->plane_pitches[1] = (uint32_t)MIN2(c_pitch, UINT32_MAX);
      if (is_3plane) {
         if (total > UINT32_MAX)
            fits_hw = false;
         uint64_t p2_off = total;
         if (__builtin_add_overflow(total, c_bytes, &total))
            return false;
         image->plane_offsets[2] = (uint32_t)MIN2(p2_off, UINT32_MAX);
         image->plane_pitches[2] = (uint32_t)MIN2(c_pitch, UINT32_MAX);
      }
      if (__builtin_mul_overflow(total, (uint64_t)image->vk.array_layers, &total_sz))
         return false;
      if (unclamped_size_out)
         *unclamped_size_out = total_sz;
      if (total > UINT32_MAX || total_sz == 0 || total_sz > GHCIVK_MAX_IMAGE_SIZE)
         fits_hw = false;
      image->levels[0] = (struct ghcivk_image_level) {
         .offset = 0, .row_pitch = (uint32_t)MIN2(y_pitch, UINT32_MAX),
         .slice_size = total,
      };
      image->layer_stride = total;
      image->size = fits_hw ? total_sz : 0ull;
      return fits_hw;
   }

   enum pipe_format pf = vk_format_to_pipe_format(image->vk.format);
   const uint64_t bw = MAX2((uint64_t)util_format_get_blockwidth(pf), 1ull);
   const uint64_t bh = MAX2((uint64_t)util_format_get_blockheight(pf), 1ull);
   const uint64_t bpb = util_format_get_blocksize(pf);
   const bool is_block = (bw > 1ull || bh > 1ull);
   const bool is_attachment = (image->vk.usage &
                               (VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)) != 0;

   /* Unified 64-bit checked linear layout matching include/ghci_layout.h & §8.5.2 (M-03/M-36). */
   uint64_t offset = 0;
   for (uint32_t l = 0; l < image->vk.mip_levels; l++) {
      uint64_t wl = ghci_layout_extent(image->vk.extent.width, l);
      uint64_t hl = ghci_layout_extent(image->vk.extent.height, l);
      uint64_t dl = ghci_layout_extent(image->vk.extent.depth, l);
      uint64_t row_pitch = 0;
      uint64_t rows = 0;
      uint64_t raw_slice = 0;
      uint64_t slice = 0;
      uint64_t level_bytes = 0;

      if (is_block) {
         uint64_t bcols = (wl + bw - 1ull) / bw;
         rows = (hl + bh - 1ull) / bh;
         if (__builtin_mul_overflow(bcols, bpb, &row_pitch))
            return false;
      } else if (image->vk.samples > 1u) {
         uint64_t w_even = (wl + 1ull) & ~1ull;
         uint64_t samples_w;
         rows = hl;
         if (__builtin_mul_overflow(w_even, (uint64_t)image->vk.samples, &samples_w) ||
             __builtin_mul_overflow(samples_w, bpb, &row_pitch))
            return false;
      } else {
         uint64_t w_eff = is_attachment ? ((wl + 1ull) & ~1ull) : wl;
         rows = hl;
         if (__builtin_mul_overflow(w_eff, bpb, &row_pitch))
            return false;
      }

      if (__builtin_mul_overflow(row_pitch, rows, &raw_slice) ||
          !ghcivk_checked_align64(raw_slice, GHCI_LAYOUT_ALIGN, &slice) ||
          __builtin_mul_overflow(slice, dl, &level_bytes) ||
          __builtin_add_overflow(offset, level_bytes, &offset))
         return false;

      if (row_pitch > UINT32_MAX || slice > UINT32_MAX)
         fits_hw = false;

      image->levels[l] = (struct ghcivk_image_level) {
         .offset = offset - level_bytes,
         .row_pitch = (uint32_t)MIN2(row_pitch, UINT32_MAX),
         .slice_size = slice,
      };
   }

   uint64_t total_sz = 0;
   if (__builtin_mul_overflow(offset, (uint64_t)image->vk.array_layers, &total_sz))
      return false;
   if (unclamped_size_out)
      *unclamped_size_out = total_sz;
   if (offset > UINT32_MAX || total_sz == 0 || total_sz > GHCIVK_MAX_IMAGE_SIZE)
      fits_hw = false;

   image->layer_stride = offset;
   image->size = fits_hw ? total_sz : 0ull;
   return fits_hw;
}

static bool
ghcivk_image_init_common(struct ghcivk_image *image,
                         const VkImageCreateInfo *pCreateInfo)
{
   /* GHCI Version 1 lays every image out in linear rows (ghci_layout.h). */
   (void)pCreateInfo;
   image->tiled = false;
   return ghcivk_image_layout_ex(image, NULL);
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

   if (!ghcivk_image_init_common(image, pCreateInfo)) {
      vk_image_destroy(&device->vk, pAllocator, &image->vk);
      return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
   }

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

   uint64_t aligned_sz = (size > UINT64_MAX - (alignment - 1u))
                            ? UINT64_MAX
                            : align64(size, alignment);
   req->memoryRequirements = (VkMemoryRequirements) {
      .size = aligned_sz,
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
   uint64_t unclamped_sz = UINT64_MAX;

   vk_image_init(&device->vk, &tmp.vk, pInfo->pCreateInfo);
   tmp.tiled = false;
   /* M-36: Never report size == 0 when layout exceeds GHCIVK_MAX_IMAGE_SIZE;
    * report the true 64-bit size (or UINT64_MAX on 64-bit overflow). */
   bool ok = ghcivk_image_layout_ex(&tmp, &unclamped_sz);
   ghcivk_fill_requirements(device, pMemoryRequirements,
                            ok ? tmp.size : unclamped_sz,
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
   uint64_t unclamped_sz = UINT64_MAX;

   vk_image_init(&device->vk, &tmp.vk, pInfo->pCreateInfo);
   tmp.tiled = false;
   bool ok = ghcivk_image_layout_ex(&tmp, &unclamped_sz);
   /* M-36: If 64-bit layout succeeded (even if > 4 GiB HW limit), populate exact
    * 64-bit subresource layout; on 64-bit overflow zero cleanly. */
   if (ok || unclamped_sz != UINT64_MAX)
      ghcivk_fill_subresource_layout(&tmp,
                                     &pInfo->pSubresource->imageSubresource,
                                     &pLayout->subresourceLayout);
   else
      memset(&pLayout->subresourceLayout, 0, sizeof(pLayout->subresourceLayout));
   vk_image_finish(&tmp.vk);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetImageSparseMemoryRequirements2(
   VkDevice _device, const VkImageSparseMemoryRequirementsInfo2 *pInfo,
   uint32_t *pSparseMemoryRequirementCount,
   VkSparseImageMemoryRequirements2 *pSparseMemoryRequirements)
{
   /* M-20: Sparse resources are not supported. */
   *pSparseMemoryRequirementCount = 0;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDeviceImageSparseMemoryRequirements(
   VkDevice _device, const VkDeviceImageMemoryRequirements *pInfo,
   uint32_t *pSparseMemoryRequirementCount,
   VkSparseImageMemoryRequirements2 *pSparseMemoryRequirements)
{
   /* M-20: Sparse resources are not supported. */
   *pSparseMemoryRequirementCount = 0;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_BindImageMemory2(VkDevice _device, uint32_t bindInfoCount,
                        const VkBindImageMemoryInfo *pBindInfos)
{
   for (uint32_t i = 0; i < bindInfoCount; i++) {
      const VkBindImageMemoryInfo *info = &pBindInfos[i];
      VK_FROM_HANDLE(ghcivk_image, image, info->image);
      VK_FROM_HANDLE(ghcivk_device_memory, mem, info->memory);

      /* M-30: VkBindImageMemorySwapchainInfoKHR legitimately passes NULL memory. */
      if (!mem)
         continue;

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

   /* M-04: Always encode the image's combined format (never aspect-reduced
    * view_format); stencil aspect is selected by GHCI_TEX_FLAG_STENCIL_ASPECT. */
   view->tex_desc = (GhciTextureDescriptor) {
      .base_address = base_va,
      .width = (uint16_t)e.width,
      .height = (uint16_t)e.height,
      .depth = depth_or_layers,
      .format = (uint8_t)ghcivk_vk_to_ghci_format(image->vk.format),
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
