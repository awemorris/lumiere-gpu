/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_formats.c: format and image capabilities, read from the
 * per-format table of the capability block (ghci.md 3.2.5): one dword per
 * GhciFormat, with the optimal-tiling bits in [8:0], the
 * linear-tiling bits in [17:9] and the buffer bits in [21:18].
 */

#include "ghcivk_private.h"

#include "util/log.h"
#include "util/u_math.h"
#include "vk_enum_defines.h"
#include "vk_format.h"
#include "vk_util.h"

/* The image bits of a per-format entry (ghci.md 3.2.5). */
#define GHCI_FMT_SAMPLED        (1u << 0)
#define GHCI_FMT_FILTER_LINEAR  (1u << 1)
#define GHCI_FMT_COLOR          (1u << 2)
#define GHCI_FMT_COLOR_BLEND    (1u << 3)
#define GHCI_FMT_DEPTH_STENCIL  (1u << 4)
#define GHCI_FMT_VERTEX         (1u << 5)
#define GHCI_FMT_BLIT_SRC       (1u << 6)
#define GHCI_FMT_BLIT_DST       (1u << 7)
#define GHCI_FMT_STORAGE        (1u << 8)
#define GHCI_FMT_OPTIMAL(e)     ((e) & 0x1ffu)
#define GHCI_FMT_LINEAR(e)      (((e) >> 9) & 0x1ffu)
/* The buffer bits are VkFormatFeatureFlagBits[6:3] (ghci.md 3.2.5). */
#define GHCI_FMT_BUFFER(e)      ((((e) >> 18) & 0xfu) << 3)

uint32_t
ghcivk_vk_to_ghci_format(VkFormat format)
{
   switch (format) {
   case VK_FORMAT_B4G4R4A4_UNORM_PACK16: return GHCI_FMT_B4G4R4A4_UNORM_P16;
   case VK_FORMAT_R5G6B5_UNORM_PACK16: return GHCI_FMT_R5G6B5_UNORM_P16;
   case VK_FORMAT_A1R5G5B5_UNORM_PACK16: return GHCI_FMT_A1R5G5B5_UNORM_P16;
   case VK_FORMAT_A2B10G10R10_UNORM_PACK32: return GHCI_FMT_A2B10G10R10_UNORM_P32;
   case VK_FORMAT_A2B10G10R10_UINT_PACK32: return GHCI_FMT_A2B10G10R10_UINT_P32;
   case VK_FORMAT_B10G11R11_UFLOAT_PACK32: return GHCI_FMT_B10G11R11_UFLOAT_P32;
   case VK_FORMAT_E5B9G9R9_UFLOAT_PACK32: return GHCI_FMT_E5B9G9R9_UFLOAT_P32;
   case VK_FORMAT_R8_UNORM: return GHCI_FMT_R8_UNORM;
   case VK_FORMAT_R8_SNORM: return GHCI_FMT_R8_SNORM;
   case VK_FORMAT_R8_UINT: return GHCI_FMT_R8_UINT;
   case VK_FORMAT_R8_SINT: return GHCI_FMT_R8_SINT;
   case VK_FORMAT_R8G8_UNORM: return GHCI_FMT_R8G8_UNORM;
   case VK_FORMAT_R8G8_SNORM: return GHCI_FMT_R8G8_SNORM;
   case VK_FORMAT_R8G8_UINT: return GHCI_FMT_R8G8_UINT;
   case VK_FORMAT_R8G8_SINT: return GHCI_FMT_R8G8_SINT;
   case VK_FORMAT_R8G8B8A8_UNORM: return GHCI_FMT_R8G8B8A8_UNORM;
   case VK_FORMAT_R8G8B8A8_SNORM: return GHCI_FMT_R8G8B8A8_SNORM;
   case VK_FORMAT_R8G8B8A8_UINT: return GHCI_FMT_R8G8B8A8_UINT;
   case VK_FORMAT_R8G8B8A8_SINT: return GHCI_FMT_R8G8B8A8_SINT;
   case VK_FORMAT_R8G8B8A8_SRGB: return GHCI_FMT_R8G8B8A8_SRGB;
   case VK_FORMAT_B8G8R8A8_UNORM: return GHCI_FMT_B8G8R8A8_UNORM;
   case VK_FORMAT_B8G8R8A8_SRGB: return GHCI_FMT_B8G8R8A8_SRGB;
   case VK_FORMAT_R16_UNORM: return GHCI_FMT_R16_UNORM;
   case VK_FORMAT_R16_SNORM: return GHCI_FMT_R16_SNORM;
   case VK_FORMAT_R16_UINT: return GHCI_FMT_R16_UINT;
   case VK_FORMAT_R16_SINT: return GHCI_FMT_R16_SINT;
   case VK_FORMAT_R16_SFLOAT: return GHCI_FMT_R16_SFLOAT;
   case VK_FORMAT_R16G16_UNORM: return GHCI_FMT_R16G16_UNORM;
   case VK_FORMAT_R16G16_SNORM: return GHCI_FMT_R16G16_SNORM;
   case VK_FORMAT_R16G16_UINT: return GHCI_FMT_R16G16_UINT;
   case VK_FORMAT_R16G16_SINT: return GHCI_FMT_R16G16_SINT;
   case VK_FORMAT_R16G16_SFLOAT: return GHCI_FMT_R16G16_SFLOAT;
   case VK_FORMAT_R16G16B16A16_UNORM: return GHCI_FMT_R16G16B16A16_UNORM;
   case VK_FORMAT_R16G16B16A16_SNORM: return GHCI_FMT_R16G16B16A16_SNORM;
   case VK_FORMAT_R16G16B16A16_UINT: return GHCI_FMT_R16G16B16A16_UINT;
   case VK_FORMAT_R16G16B16A16_SINT: return GHCI_FMT_R16G16B16A16_SINT;
   case VK_FORMAT_R16G16B16A16_SFLOAT: return GHCI_FMT_R16G16B16A16_SFLOAT;
   case VK_FORMAT_R32_UINT: return GHCI_FMT_R32_UINT;
   case VK_FORMAT_R32_SINT: return GHCI_FMT_R32_SINT;
   case VK_FORMAT_R32_SFLOAT: return GHCI_FMT_R32_SFLOAT;
   case VK_FORMAT_R32G32_UINT: return GHCI_FMT_R32G32_UINT;
   case VK_FORMAT_R32G32_SINT: return GHCI_FMT_R32G32_SINT;
   case VK_FORMAT_R32G32_SFLOAT: return GHCI_FMT_R32G32_SFLOAT;
   case VK_FORMAT_R32G32B32_UINT: return GHCI_FMT_R32G32B32_UINT;
   case VK_FORMAT_R32G32B32_SINT: return GHCI_FMT_R32G32B32_SINT;
   case VK_FORMAT_R32G32B32_SFLOAT: return GHCI_FMT_R32G32B32_SFLOAT;
   case VK_FORMAT_R32G32B32A32_UINT: return GHCI_FMT_R32G32B32A32_UINT;
   case VK_FORMAT_R32G32B32A32_SINT: return GHCI_FMT_R32G32B32A32_SINT;
   case VK_FORMAT_R32G32B32A32_SFLOAT: return GHCI_FMT_R32G32B32A32_SFLOAT;
   case VK_FORMAT_D16_UNORM: return GHCI_FMT_D16_UNORM;
   case VK_FORMAT_X8_D24_UNORM_PACK32: return GHCI_FMT_X8D24_UNORM_P32;
   case VK_FORMAT_D32_SFLOAT: return GHCI_FMT_D32_SFLOAT;
   case VK_FORMAT_S8_UINT: return GHCI_FMT_S8_UINT;
   case VK_FORMAT_D24_UNORM_S8_UINT: return GHCI_FMT_D24_UNORM_S8_UINT;
   case VK_FORMAT_D32_SFLOAT_S8_UINT: return GHCI_FMT_D32_SFLOAT_S8_UINT;
   case VK_FORMAT_BC1_RGB_UNORM_BLOCK: return GHCI_FMT_BC1_RGB_UNORM_BLK;
   case VK_FORMAT_BC1_RGB_SRGB_BLOCK: return GHCI_FMT_BC1_RGB_SRGB_BLK;
   case VK_FORMAT_BC1_RGBA_UNORM_BLOCK: return GHCI_FMT_BC1_RGBA_UNORM_BLK;
   case VK_FORMAT_BC1_RGBA_SRGB_BLOCK: return GHCI_FMT_BC1_RGBA_SRGB_BLK;
   case VK_FORMAT_BC2_UNORM_BLOCK: return GHCI_FMT_BC2_UNORM_BLK;
   case VK_FORMAT_BC2_SRGB_BLOCK: return GHCI_FMT_BC2_SRGB_BLK;
   case VK_FORMAT_BC3_UNORM_BLOCK: return GHCI_FMT_BC3_UNORM_BLK;
   case VK_FORMAT_BC3_SRGB_BLOCK: return GHCI_FMT_BC3_SRGB_BLK;
   case VK_FORMAT_BC4_UNORM_BLOCK: return GHCI_FMT_BC4_UNORM_BLK;
   case VK_FORMAT_BC4_SNORM_BLOCK: return GHCI_FMT_BC4_SNORM_BLK;
   case VK_FORMAT_BC5_UNORM_BLOCK: return GHCI_FMT_BC5_UNORM_BLK;
   case VK_FORMAT_BC5_SNORM_BLOCK: return GHCI_FMT_BC5_SNORM_BLK;
   case VK_FORMAT_BC6H_UFLOAT_BLOCK: return GHCI_FMT_BC6H_UFLOAT_BLK;
   case VK_FORMAT_BC6H_SFLOAT_BLOCK: return GHCI_FMT_BC6H_SFLOAT_BLK;
   case VK_FORMAT_BC7_UNORM_BLOCK: return GHCI_FMT_BC7_UNORM_BLK;
   case VK_FORMAT_BC7_SRGB_BLOCK: return GHCI_FMT_BC7_SRGB_BLK;
   case VK_FORMAT_ETC2_R8G8B8_UNORM_BLOCK: return GHCI_FMT_ETC2_R8G8B8_UNORM_BLK;
   case VK_FORMAT_ETC2_R8G8B8_SRGB_BLOCK: return GHCI_FMT_ETC2_R8G8B8_SRGB_BLK;
   case VK_FORMAT_ETC2_R8G8B8A1_UNORM_BLOCK: return GHCI_FMT_ETC2_R8G8B8A1_UNORM_BLK;
   case VK_FORMAT_ETC2_R8G8B8A1_SRGB_BLOCK: return GHCI_FMT_ETC2_R8G8B8A1_SRGB_BLK;
   case VK_FORMAT_ETC2_R8G8B8A8_UNORM_BLOCK: return GHCI_FMT_ETC2_R8G8B8A8_UNORM_BLK;
   case VK_FORMAT_ETC2_R8G8B8A8_SRGB_BLOCK: return GHCI_FMT_ETC2_R8G8B8A8_SRGB_BLK;
   case VK_FORMAT_EAC_R11_UNORM_BLOCK: return GHCI_FMT_EAC_R11_UNORM_BLK;
   case VK_FORMAT_EAC_R11_SNORM_BLOCK: return GHCI_FMT_EAC_R11_SNORM_BLK;
   case VK_FORMAT_EAC_R11G11_UNORM_BLOCK: return GHCI_FMT_EAC_R11G11_UNORM_BLK;
   case VK_FORMAT_EAC_R11G11_SNORM_BLOCK: return GHCI_FMT_EAC_R11G11_SNORM_BLK;
   default: return GHCI_FMT_INVALID;
   }
}

static uint32_t
ghcivk_format_entry(const struct ghcivk_physical_device *pdev, VkFormat format)
{
   uint32_t ghci_fmt = ghcivk_vk_to_ghci_format(format);
   if (ghci_fmt >= GHCI_CAPS_MAX_FMT_COUNT)
      return 0;
   return ghci_dev_format_caps(&pdev->dev, ghci_fmt);
}

VkFormatFeatureFlags2
ghcivk_format_features(const struct ghcivk_physical_device *pdev,
                       VkFormat format, VkImageTiling tiling)
{
   uint32_t entry = ghcivk_format_entry(pdev, format);
   uint32_t bits = tiling == VK_IMAGE_TILING_LINEAR ? GHCI_FMT_LINEAR(entry)
                                                    : GHCI_FMT_OPTIMAL(entry);
   VkFormatFeatureFlags2 f = 0;

   if (bits & GHCI_FMT_SAMPLED)
      f |= VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT;
   if (bits & GHCI_FMT_FILTER_LINEAR)
      f |= VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
   if (bits & GHCI_FMT_COLOR)
      f |= VK_FORMAT_FEATURE_2_COLOR_ATTACHMENT_BIT;
   if (bits & GHCI_FMT_COLOR_BLEND)
      f |= VK_FORMAT_FEATURE_2_COLOR_ATTACHMENT_BLEND_BIT;
   if (bits & GHCI_FMT_DEPTH_STENCIL)
      f |= VK_FORMAT_FEATURE_2_DEPTH_STENCIL_ATTACHMENT_BIT;
   if (bits & GHCI_FMT_BLIT_SRC)
      f |= VK_FORMAT_FEATURE_2_BLIT_SRC_BIT;
   if (bits & GHCI_FMT_BLIT_DST)
      f |= VK_FORMAT_FEATURE_2_BLIT_DST_BIT;
   /* Storage images are not yet lowered in the GSI-1 shader compiler. */
   (void)GHCI_FMT_STORAGE;

   /* Copies are commands of the CP or shaders (ghci.md 7.3): an image the
    * GPU can read or write can be copied. */
   if (f)
      f |= VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT |
           VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT;

   return f;
}

VkFormatFeatureFlags2
ghcivk_buffer_format_features(const struct ghcivk_physical_device *pdev,
                              VkFormat format)
{
   /* Texel buffers are not yet lowered/bound; only advertise vertex buffers. */
   return GHCI_FMT_BUFFER(ghcivk_format_entry(pdev, format)) &
          VK_FORMAT_FEATURE_2_VERTEX_BUFFER_BIT;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetPhysicalDeviceFormatProperties2(
   VkPhysicalDevice physicalDevice, VkFormat format,
   VkFormatProperties2 *pFormatProperties)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);

   VkFormatFeatureFlags2 linear =
      ghcivk_format_features(pdev, format, VK_IMAGE_TILING_LINEAR);
   VkFormatFeatureFlags2 optimal =
      ghcivk_format_features(pdev, format, VK_IMAGE_TILING_OPTIMAL);
   VkFormatFeatureFlags2 buffer = ghcivk_buffer_format_features(pdev, format);

   pFormatProperties->formatProperties = (VkFormatProperties) {
      .linearTilingFeatures = vk_format_features2_to_features(linear),
      .optimalTilingFeatures = vk_format_features2_to_features(optimal),
      .bufferFeatures = vk_format_features2_to_features(buffer),
   };

   vk_foreach_struct(stype, ext, pFormatProperties->pNext) {
      switch (stype) {
      case VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_3: {
         VkFormatProperties3 *p3 = (void *)ext;
         p3->linearTilingFeatures = linear;
         p3->optimalTilingFeatures = optimal;
         p3->bufferFeatures = buffer;
         break;
      }
      default:
         vk_debug_ignored_stype(stype);
         break;
      }
   }
}

static VkFormatFeatureFlags2
ghcivk_usage_features(VkImageUsageFlags usage)
{
   VkFormatFeatureFlags2 need = 0;

   if (usage & VK_IMAGE_USAGE_TRANSFER_SRC_BIT)
      need |= VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT;
   if (usage & VK_IMAGE_USAGE_TRANSFER_DST_BIT)
      need |= VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT;
   if (usage & VK_IMAGE_USAGE_SAMPLED_BIT)
      need |= VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT;
   if (usage & VK_IMAGE_USAGE_STORAGE_BIT)
      need |= VK_FORMAT_FEATURE_2_STORAGE_IMAGE_BIT;
   if (usage & VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT)
      need |= VK_FORMAT_FEATURE_2_COLOR_ATTACHMENT_BIT;
   if (usage & VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT)
      need |= VK_FORMAT_FEATURE_2_DEPTH_STENCIL_ATTACHMENT_BIT;

   return need;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_GetPhysicalDeviceImageFormatProperties2(
   VkPhysicalDevice physicalDevice,
   const VkPhysicalDeviceImageFormatInfo2 *pImageFormatInfo,
   VkImageFormatProperties2 *pImageFormatProperties)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);
   const VkPhysicalDeviceImageFormatInfo2 *info = pImageFormatInfo;

   pImageFormatProperties->imageFormatProperties =
      (VkImageFormatProperties) { 0 };

   /* Only linear and optimal tiling, no DRM modifiers or external memory
    * yet. */
   if (info->tiling != VK_IMAGE_TILING_LINEAR &&
       info->tiling != VK_IMAGE_TILING_OPTIMAL)
      return VK_ERROR_FORMAT_NOT_SUPPORTED;

   VkExternalMemoryHandleTypeFlags ext_handle_type = 0;
   vk_foreach_struct_const(stype, ext, info->pNext) {
      if (stype ==
          VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_IMAGE_FORMAT_INFO) {
         const VkPhysicalDeviceExternalImageFormatInfo *e = (const void *)ext;
         ext_handle_type = e->handleType;
         if (ext_handle_type &&
             ext_handle_type != VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT &&
             ext_handle_type != VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT)
            return VK_ERROR_FORMAT_NOT_SUPPORTED;
      }
   }

   VkExternalImageFormatProperties *ext_props =
      vk_find_struct(pImageFormatProperties->pNext,
                     EXTERNAL_IMAGE_FORMAT_PROPERTIES);
   if (ext_props) {
      if (ext_handle_type) {
         ext_props->externalMemoryProperties = (VkExternalMemoryProperties) {
            .externalMemoryFeatures =
               VK_EXTERNAL_MEMORY_FEATURE_EXPORTABLE_BIT |
               VK_EXTERNAL_MEMORY_FEATURE_IMPORTABLE_BIT,
            .exportFromImportedHandleTypes =
               VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT |
               VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
            .compatibleHandleTypes =
               VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT |
               VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
         };
      } else {
         ext_props->externalMemoryProperties =
            (VkExternalMemoryProperties) { 0 };
      }
   }

   VkFormatFeatureFlags2 have =
      ghcivk_format_features(pdev, info->format, info->tiling);
   VkFormatFeatureFlags2 need = ghcivk_usage_features(info->usage);
   if (!have || (have & need) != need)
      return VK_ERROR_FORMAT_NOT_SUPPORTED;

   uint32_t device_caps = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t ext_fmt = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_EXT_CAP_FMT0);
   uint32_t tex_limits = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_TEX_LIMITS);
   uint32_t tex_limits_3d =
      ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_TEX_LIMITS_3D);
   uint32_t max_tex = (tex_limits >> 16) ? (tex_limits >> 16) : 16384u;
   uint32_t max_layers =
      tex_limits ? (((tex_limits >> 4) & 0xFFFu) + 1u) : 2048u;
   uint32_t max_mips = (tex_limits & 0xFu) ? (tex_limits & 0xFu) : 15u;
   uint32_t max_3d = (tex_limits_3d & 0xFFFFu)
                        ? (tex_limits_3d & 0xFFFFu)
                        : 2048u;
   VkExtent3D extent;
   uint32_t layers;

   switch (info->type) {
   case VK_IMAGE_TYPE_1D:
      extent = (VkExtent3D) { max_tex, 1, 1 };
      layers = (ext_fmt & GHCI_EXT_FMT_TEX_ARRAY) ? max_layers : 1;
      break;
   case VK_IMAGE_TYPE_2D:
      extent = (VkExtent3D) { max_tex, max_tex, 1 };
      layers = (ext_fmt & GHCI_EXT_FMT_TEX_ARRAY) ? max_layers : 1;
      if ((info->flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) &&
          !(ext_fmt & GHCI_EXT_FMT_TEX_CUBE))
         return VK_ERROR_FORMAT_NOT_SUPPORTED;
      break;
   case VK_IMAGE_TYPE_3D:
      if (!(ext_fmt & GHCI_EXT_FMT_TEX_3D))
         return VK_ERROR_FORMAT_NOT_SUPPORTED;
      extent = (VkExtent3D) { max_3d, max_3d, max_3d };
      layers = 1;
      break;
   default:
      return VK_ERROR_FORMAT_NOT_SUPPORTED;
   }

   if (info->tiling == VK_IMAGE_TILING_LINEAR) {
      /* Linear images are for copies and scan-out: one level, one layer,
       * 2D. */
      if (info->type != VK_IMAGE_TYPE_2D)
         return VK_ERROR_FORMAT_NOT_SUPPORTED;
      layers = 1;
   }

   uint32_t levels = info->tiling == VK_IMAGE_TILING_LINEAR
                        ? 1
                        : MIN2(max_mips,
                               util_logbase2(MAX3(extent.width, extent.height,
                                                  extent.depth)) +
                                  1);

   VkSampleCountFlags samples = VK_SAMPLE_COUNT_1_BIT;
   if (info->tiling == VK_IMAGE_TILING_OPTIMAL &&
       info->type == VK_IMAGE_TYPE_2D &&
       !(info->flags & VK_IMAGE_CREATE_CUBE_COMPATIBLE_BIT) &&
       !(info->usage & VK_IMAGE_USAGE_STORAGE_BIT) &&
       (device_caps & GHCI_DEV_CAP_MSAA) &&
       (have & (VK_FORMAT_FEATURE_2_COLOR_ATTACHMENT_BIT |
                VK_FORMAT_FEATURE_2_DEPTH_STENCIL_ATTACHMENT_BIT))) {
      samples |= VK_SAMPLE_COUNT_2_BIT | VK_SAMPLE_COUNT_4_BIT;
   }

   pImageFormatProperties->imageFormatProperties = (VkImageFormatProperties) {
      .maxExtent = extent,
      .maxMipLevels = levels,
      .maxArrayLayers = layers,
      .sampleCounts = samples,
      .maxResourceSize = UINT32_MAX,
   };

   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetPhysicalDeviceSparseImageFormatProperties2(
   VkPhysicalDevice physicalDevice,
   const VkPhysicalDeviceSparseImageFormatInfo2 *pFormatInfo,
   uint32_t *pPropertyCount, VkSparseImageFormatProperties2 *pProperties)
{
   /* No sparse resources. */
   *pPropertyCount = 0;
}
