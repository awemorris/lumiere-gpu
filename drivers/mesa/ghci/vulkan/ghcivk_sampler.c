/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <math.h>

#include "ghcivk_private.h"
#include "util/u_math.h"

static uint8_t
ghcivk_map_address_mode(VkSamplerAddressMode mode)
{
   switch (mode) {
   case VK_SAMPLER_ADDRESS_MODE_REPEAT:
      return 0;
   case VK_SAMPLER_ADDRESS_MODE_MIRRORED_REPEAT:
      return 1;
   case VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE:
      return 2;
   case VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER:
      return 3;
   case VK_SAMPLER_ADDRESS_MODE_MIRROR_CLAMP_TO_EDGE:
      return 4;
   default:
      return 2;
   }
}

static uint8_t
ghcivk_map_border_type(VkBorderColor color, bool *is_custom)
{
   *is_custom = false;
   switch (color) {
   case VK_BORDER_COLOR_FLOAT_TRANSPARENT_BLACK:
   case VK_BORDER_COLOR_INT_TRANSPARENT_BLACK:
      return 0;
   case VK_BORDER_COLOR_FLOAT_OPAQUE_BLACK:
   case VK_BORDER_COLOR_INT_OPAQUE_BLACK:
      return 1;
   case VK_BORDER_COLOR_FLOAT_OPAQUE_WHITE:
   case VK_BORDER_COLOR_INT_OPAQUE_WHITE:
      return 2;
   case VK_BORDER_COLOR_FLOAT_CUSTOM_EXT:
   case VK_BORDER_COLOR_INT_CUSTOM_EXT:
      *is_custom = true;
      return 3;
   default:
      return 0;
   }
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateSampler(VkDevice _device, const VkSamplerCreateInfo *pCreateInfo,
                     const VkAllocationCallbacks *pAllocator,
                     VkSampler *pSampler)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   struct ghcivk_sampler *sampler =
      vk_sampler_create(&device->vk, pCreateInfo, pAllocator, sizeof(*sampler));
   if (!sampler)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   bool is_v11 = ghci_dev_is_v11(&pdev->dev);
   uint32_t cap2 = ghci_dev_cap2(&pdev->dev);

   bool is_custom = false;
   uint8_t border_type =
      ghcivk_map_border_type(sampler->vk.border_color, &is_custom);

   /* GHCI 1.1 (§8.3): max_anisotropy is ignored; driver writes 1. */
   uint8_t max_aniso = 1;
   if (!is_v11 && pCreateInfo->anisotropyEnable) {
      int a = (int)roundf(pCreateInfo->maxAnisotropy);
      max_aniso = (uint8_t)CLAMP(a, 1, 16);
   }

   int lod_bias = (int)roundf(pCreateInfo->mipLodBias * 256.0f);
   int min_lod = (int)roundf(pCreateInfo->minLod * 16.0f);
   int max_lod = (int)roundf(pCreateInfo->maxLod * 16.0f);

   uint8_t flags = pCreateInfo->unnormalizedCoordinates ? GHCI_SAMP_FLAG_UNNORM : 0u;
   if (is_v11 && (cap2 & GHCI_CAP2_SAMPLER_MINMAX)) {
      if (sampler->vk.reduction_mode == VK_SAMPLER_REDUCTION_MODE_MIN)
         flags |= GHCI_SAMP_REDUCTION_MIN << GHCI_SAMP_REDUCTION_SHIFT;
      else if (sampler->vk.reduction_mode == VK_SAMPLER_REDUCTION_MODE_MAX)
         flags |= GHCI_SAMP_REDUCTION_MAX << GHCI_SAMP_REDUCTION_SHIFT;
   }
   if (is_v11 && (cap2 & GHCI_CAP2_SAMPLER_YCBCR) &&
       sampler->vk.ycbcr_conversion) {
      sampler->ycbcr = sampler->vk.ycbcr_conversion;
      flags |= GHCI_SAMP_FLAG_YCBCR_ENABLE;
   }

   sampler->has_custom_border = is_custom;
   sampler->border_color = sampler->vk.border_color_value;

   sampler->desc = (GhciSamplerDescriptor) {
      .min_filter = (uint8_t)(pCreateInfo->minFilter == VK_FILTER_LINEAR),
      .mag_filter = (uint8_t)(pCreateInfo->magFilter == VK_FILTER_LINEAR),
      .mipmap_mode =
         (uint8_t)(pCreateInfo->mipmapMode == VK_SAMPLER_MIPMAP_MODE_LINEAR),
      .address_mode_u = ghcivk_map_address_mode(pCreateInfo->addressModeU),
      .address_mode_v = ghcivk_map_address_mode(pCreateInfo->addressModeV),
      .address_mode_w = ghcivk_map_address_mode(pCreateInfo->addressModeW),
      .compare_enable = (uint8_t)pCreateInfo->compareEnable,
      .compare_op = (uint8_t)pCreateInfo->compareOp,
      .lod_bias_fx8 = (int16_t)CLAMP(lod_bias, -4096, 4095),
      .min_lod_fx4 = (uint8_t)CLAMP(min_lod, 0, 255),
      .max_lod_fx4 = (uint8_t)CLAMP(max_lod, 0, 255),
      .max_anisotropy = max_aniso,
      .border_color_type = border_type,
      .border_color_idx = 0,
      .unnormalized_coords = flags,
   };

   *pSampler = ghcivk_sampler_to_handle(sampler);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroySampler(VkDevice _device, VkSampler _sampler,
                      const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_sampler, sampler, _sampler);

   if (sampler)
      vk_sampler_destroy(&device->vk, pAllocator, &sampler->vk);
}
