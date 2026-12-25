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

/* The image bits of a per-format entry (ghci-v003.md §3.2.5). */
#define GHCI_FMT_SAMPLED        (1u << 0)
#define GHCI_FMT_FILTER_LINEAR  (1u << 1)
#define GHCI_FMT_COLOR          (1u << 2)
#define GHCI_FMT_COLOR_BLEND    (1u << 3)
#define GHCI_FMT_DEPTH_STENCIL  (1u << 4)
#define GHCI_FMT_STORAGE_ATOMIC (1u << 5)
#define GHCI_FMT_BLIT_SRC       (1u << 6)
#define GHCI_FMT_BLIT_DST       (1u << 7)
#define GHCI_FMT_STORAGE        (1u << 8)
#define GHCI_FMT_OPTIMAL(e)     ((e) & 0x1ffu)
#define GHCI_FMT_LINEAR(e)      (((e) >> 9) & 0x1ffu)
#define GHCI_FMT_BUF_UNIFORM_TEXEL (1u << 18)
#define GHCI_FMT_BUF_STORAGE_TEXEL (1u << 19)
#define GHCI_FMT_BUF_STORAGE_ATOMIC (1u << 20)
#define GHCI_FMT_BUF_VERTEX     (1u << 21)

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
   case VK_FORMAT_R8G8B8A8_UNORM:
   case VK_FORMAT_A8B8G8R8_UNORM_PACK32:
      return GHCI_FMT_R8G8B8A8_UNORM;
   case VK_FORMAT_R8G8B8A8_SNORM:
   case VK_FORMAT_A8B8G8R8_SNORM_PACK32:
      return GHCI_FMT_R8G8B8A8_SNORM;
   case VK_FORMAT_R8G8B8A8_UINT:
   case VK_FORMAT_A8B8G8R8_UINT_PACK32:
      return GHCI_FMT_R8G8B8A8_UINT;
   case VK_FORMAT_R8G8B8A8_SINT:
   case VK_FORMAT_A8B8G8R8_SINT_PACK32:
      return GHCI_FMT_R8G8B8A8_SINT;
   case VK_FORMAT_R8G8B8A8_SRGB:
   case VK_FORMAT_A8B8G8R8_SRGB_PACK32:
      return GHCI_FMT_R8G8B8A8_SRGB;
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
   /* GHCI 1.1 ASTC LDR (0xA0..0xBB) */
   case VK_FORMAT_ASTC_4x4_UNORM_BLOCK: return GHCI_FMT_ASTC_4x4_UNORM_BLK;
   case VK_FORMAT_ASTC_4x4_SRGB_BLOCK: return GHCI_FMT_ASTC_4x4_SRGB_BLK;
   case VK_FORMAT_ASTC_5x4_UNORM_BLOCK: return GHCI_FMT_ASTC_5x4_UNORM_BLK;
   case VK_FORMAT_ASTC_5x4_SRGB_BLOCK: return GHCI_FMT_ASTC_5x4_SRGB_BLK;
   case VK_FORMAT_ASTC_5x5_UNORM_BLOCK: return GHCI_FMT_ASTC_5x5_UNORM_BLK;
   case VK_FORMAT_ASTC_5x5_SRGB_BLOCK: return GHCI_FMT_ASTC_5x5_SRGB_BLK;
   case VK_FORMAT_ASTC_6x5_UNORM_BLOCK: return GHCI_FMT_ASTC_6x5_UNORM_BLK;
   case VK_FORMAT_ASTC_6x5_SRGB_BLOCK: return GHCI_FMT_ASTC_6x5_SRGB_BLK;
   case VK_FORMAT_ASTC_6x6_UNORM_BLOCK: return GHCI_FMT_ASTC_6x6_UNORM_BLK;
   case VK_FORMAT_ASTC_6x6_SRGB_BLOCK: return GHCI_FMT_ASTC_6x6_SRGB_BLK;
   case VK_FORMAT_ASTC_8x5_UNORM_BLOCK: return GHCI_FMT_ASTC_8x5_UNORM_BLK;
   case VK_FORMAT_ASTC_8x5_SRGB_BLOCK: return GHCI_FMT_ASTC_8x5_SRGB_BLK;
   case VK_FORMAT_ASTC_8x6_UNORM_BLOCK: return GHCI_FMT_ASTC_8x6_UNORM_BLK;
   case VK_FORMAT_ASTC_8x6_SRGB_BLOCK: return GHCI_FMT_ASTC_8x6_SRGB_BLK;
   case VK_FORMAT_ASTC_8x8_UNORM_BLOCK: return GHCI_FMT_ASTC_8x8_UNORM_BLK;
   case VK_FORMAT_ASTC_8x8_SRGB_BLOCK: return GHCI_FMT_ASTC_8x8_SRGB_BLK;
   case VK_FORMAT_ASTC_10x5_UNORM_BLOCK: return GHCI_FMT_ASTC_10x5_UNORM_BLK;
   case VK_FORMAT_ASTC_10x5_SRGB_BLOCK: return GHCI_FMT_ASTC_10x5_SRGB_BLK;
   case VK_FORMAT_ASTC_10x6_UNORM_BLOCK: return GHCI_FMT_ASTC_10x6_UNORM_BLK;
   case VK_FORMAT_ASTC_10x6_SRGB_BLOCK: return GHCI_FMT_ASTC_10x6_SRGB_BLK;
   case VK_FORMAT_ASTC_10x8_UNORM_BLOCK: return GHCI_FMT_ASTC_10x8_UNORM_BLK;
   case VK_FORMAT_ASTC_10x8_SRGB_BLOCK: return GHCI_FMT_ASTC_10x8_SRGB_BLK;
   case VK_FORMAT_ASTC_10x10_UNORM_BLOCK: return GHCI_FMT_ASTC_10x10_UNORM_BLK;
   case VK_FORMAT_ASTC_10x10_SRGB_BLOCK: return GHCI_FMT_ASTC_10x10_SRGB_BLK;
   case VK_FORMAT_ASTC_12x10_UNORM_BLOCK: return GHCI_FMT_ASTC_12x10_UNORM_BLK;
   case VK_FORMAT_ASTC_12x10_SRGB_BLOCK: return GHCI_FMT_ASTC_12x10_SRGB_BLK;
   case VK_FORMAT_ASTC_12x12_UNORM_BLOCK: return GHCI_FMT_ASTC_12x12_UNORM_BLK;
   case VK_FORMAT_ASTC_12x12_SRGB_BLOCK: return GHCI_FMT_ASTC_12x12_SRGB_BLK;
   /* GHCI 1.1 ASTC HDR (0xC0..0xCD) */
   case VK_FORMAT_ASTC_4x4_SFLOAT_BLOCK: return GHCI_FMT_ASTC_4x4_SFLOAT_BLK;
   case VK_FORMAT_ASTC_5x4_SFLOAT_BLOCK: return GHCI_FMT_ASTC_5x4_SFLOAT_BLK;
   case VK_FORMAT_ASTC_5x5_SFLOAT_BLOCK: return GHCI_FMT_ASTC_5x5_SFLOAT_BLK;
   case VK_FORMAT_ASTC_6x5_SFLOAT_BLOCK: return GHCI_FMT_ASTC_6x5_SFLOAT_BLK;
   case VK_FORMAT_ASTC_6x6_SFLOAT_BLOCK: return GHCI_FMT_ASTC_6x6_SFLOAT_BLK;
   case VK_FORMAT_ASTC_8x5_SFLOAT_BLOCK: return GHCI_FMT_ASTC_8x5_SFLOAT_BLK;
   case VK_FORMAT_ASTC_8x6_SFLOAT_BLOCK: return GHCI_FMT_ASTC_8x6_SFLOAT_BLK;
   case VK_FORMAT_ASTC_8x8_SFLOAT_BLOCK: return GHCI_FMT_ASTC_8x8_SFLOAT_BLK;
   case VK_FORMAT_ASTC_10x5_SFLOAT_BLOCK: return GHCI_FMT_ASTC_10x5_SFLOAT_BLK;
   case VK_FORMAT_ASTC_10x6_SFLOAT_BLOCK: return GHCI_FMT_ASTC_10x6_SFLOAT_BLK;
   case VK_FORMAT_ASTC_10x8_SFLOAT_BLOCK: return GHCI_FMT_ASTC_10x8_SFLOAT_BLK;
   case VK_FORMAT_ASTC_10x10_SFLOAT_BLOCK: return GHCI_FMT_ASTC_10x10_SFLOAT_BLK;
   case VK_FORMAT_ASTC_12x10_SFLOAT_BLOCK: return GHCI_FMT_ASTC_12x10_SFLOAT_BLK;
   case VK_FORMAT_ASTC_12x12_SFLOAT_BLOCK: return GHCI_FMT_ASTC_12x12_SFLOAT_BLK;
   /* GHCI 1.1 Y'CbCr (0xD0..0xD5) */
   case VK_FORMAT_G8B8G8R8_422_UNORM: return GHCI_FMT_G8B8G8R8_422_UNORM;
   case VK_FORMAT_B8G8R8G8_422_UNORM: return GHCI_FMT_B8G8R8G8_422_UNORM;
   case VK_FORMAT_G8_B8_R8_3PLANE_420_UNORM:
      return GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM;
   case VK_FORMAT_G8_B8R8_2PLANE_420_UNORM:
      return GHCI_FMT_G8_B8R8_2PLANE_420_UNORM;
   case VK_FORMAT_G8_B8_R8_3PLANE_422_UNORM:
      return GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM;
   case VK_FORMAT_G8_B8R8_2PLANE_422_UNORM:
      return GHCI_FMT_G8_B8R8_2PLANE_422_UNORM;
   default: return GHCI_FMT_INVALID;
   }
}

static uint64_t
ghcivk_format_entry2(const struct ghcivk_physical_device *pdev, VkFormat format)
{
   uint32_t ghci_fmt = ghcivk_vk_to_ghci_format(format);
   if (ghci_fmt >= 255u)
      return 0;
   return ghci_dev_format_caps2(&pdev->dev, ghci_fmt);
}

VkFormatFeatureFlags2
ghcivk_format_features(const struct ghcivk_physical_device *pdev,
                       VkFormat format, VkImageTiling tiling)
{
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);
   uint64_t entry2 = ghcivk_format_entry2(pdev, format);
   uint32_t entry = (uint32_t)entry2;
   uint32_t bits = tiling == VK_IMAGE_TILING_LINEAR ? GHCI_FMT_LINEAR(entry)
                                                    : GHCI_FMT_OPTIMAL(entry);
   uint64_t ext = tiling == VK_IMAGE_TILING_LINEAR
                     ? ((entry2 >> GHCI_FMT2_LIN_SHIFT) &
                        0x00000FFF00000000ULL)
                     : (entry2 & 0x00000FFF00000000ULL);
   VkFormatFeatureFlags2 f = 0;

   uint32_t ghci_fmt = ghcivk_vk_to_ghci_format(format);
   uint32_t dev_caps = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t ext_feat = ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
   bool has_blt = (dev_caps & GHCI_DEV_CAP_BLT) != 0;
   bool has_blt_scale = (ext_feat & GHCI_EXT_FEAT_BLT_SCALE) != 0;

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
   /* M-13: Gate BLIT_SRC/DST strictly on HW FMT.BLIT_* + CAP_BLT + CAP_BLT_SCALE
    * (FW faults scaled CMD_BLIT when CAP_BLT==1 && CAP_BLT_SCALE==0). */
   if (has_blt && has_blt_scale && (bits & GHCI_FMT_BLIT_SRC))
      f |= VK_FORMAT_FEATURE_2_BLIT_SRC_BIT;
   if (has_blt && has_blt_scale && (bits & GHCI_FMT_BLIT_DST))
      f |= VK_FORMAT_FEATURE_2_BLIT_DST_BIT;

   if (is_v11) {
      if (ext & GHCI_FMT2_OPT_TRANSFER_SRC)
         f |= VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT;
      if (ext & GHCI_FMT2_OPT_TRANSFER_DST)
         f |= VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT;
      if ((cap2 & GHCI_CAP2_SAMPLER_MINMAX) &&
          (ext & GHCI_FMT2_OPT_SAMPLED_FILTER_MINMAX))
         f |= VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_FILTER_MINMAX_BIT;
      if (ext & GHCI_FMT2_OPT_SAMPLED_DEPTH_COMPARE)
         f |= VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_DEPTH_COMPARISON_BIT;
      if (cap2 & GHCI_CAP2_SAMPLER_YCBCR) {
         if (ext & GHCI_FMT2_OPT_MIDPOINT_CHROMA)
            f |= VK_FORMAT_FEATURE_2_MIDPOINT_CHROMA_SAMPLES_BIT;
         if (ext & GHCI_FMT2_OPT_COSITED_CHROMA)
            f |= VK_FORMAT_FEATURE_2_COSITED_CHROMA_SAMPLES_BIT;
         if (ext & GHCI_FMT2_OPT_SAMPLED_YCBCR_LINEAR)
            f |= VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_YCBCR_CONVERSION_LINEAR_FILTER_BIT;
         /* M-11: Do NOT advertise DISJOINT_BIT until per-plane bind is implemented. */
      }
   }

   /* M-32: Only advertise TRANSFER_* for formats with a valid GHCI format code
    * and at least one supported GPU feature (and CAP_BLT). */
   if (f && has_blt && ghci_fmt != 0u)
      f |= VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT |
           VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT;

   return f;
}

VkFormatFeatureFlags2
ghcivk_buffer_format_features(const struct ghcivk_physical_device *pdev,
                              VkFormat format)
{
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint64_t entry2 = ghcivk_format_entry2(pdev, format);
   uint32_t entry = (uint32_t)entry2;
   VkFormatFeatureFlags2 f = 0;

   if (entry & GHCI_FMT_BUF_VERTEX)
      f |= VK_FORMAT_FEATURE_2_VERTEX_BUFFER_BIT;
   if (is_v11) {
      if (entry & GHCI_FMT_BUF_UNIFORM_TEXEL)
         f |= VK_FORMAT_FEATURE_2_UNIFORM_TEXEL_BUFFER_BIT;
      if (entry & GHCI_FMT_BUF_STORAGE_TEXEL)
         f |= VK_FORMAT_FEATURE_2_STORAGE_TEXEL_BUFFER_BIT;
      if (entry & GHCI_FMT_BUF_STORAGE_ATOMIC)
         f |= VK_FORMAT_FEATURE_2_STORAGE_TEXEL_BUFFER_ATOMIC_BIT;
      if (entry2 & GHCI_FMT2_BUF_STORAGE_READ_NO_FMT)
         f |= VK_FORMAT_FEATURE_2_STORAGE_READ_WITHOUT_FORMAT_BIT;
      if (entry2 & GHCI_FMT2_BUF_STORAGE_WRITE_NO_FMT)
         f |= VK_FORMAT_FEATURE_2_STORAGE_WRITE_WITHOUT_FORMAT_BIT;
   }
   return f;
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
   /* §3.2.5 / §16.1 (V22-1): on GHCI 1.0 limit image dimensions to
    * 2^(MAX_MIP_LEVELS - 1) ONLY when MAX_MIP_LEVELS > 1; MAX_MIP_LEVELS == 1
    * indicates non-mipmapped hardware where MAX_TEX_EXTENT applies directly. */
   if (!ghci_dev_is_v11(&pdev->dev) && max_mips > 1u && max_mips < 16u) {
      uint32_t mip_cap = 1u << (max_mips - 1u);
      max_tex = MIN2(max_tex, mip_cap);
      max_3d = MIN2(max_3d, mip_cap);
   }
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
      .maxResourceSize = (uint64_t)UINT32_MAX - 4095u,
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
