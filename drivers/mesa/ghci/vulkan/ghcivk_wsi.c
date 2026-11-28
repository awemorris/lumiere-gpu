/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_wsi.c: WSI integration using Mesa's common wsi_common layer.
 */

#include <sys/stat.h>

#include "ghcivk_private.h"

static VKAPI_PTR PFN_vkVoidFunction
ghcivk_wsi_proc_addr(VkPhysicalDevice physicalDevice, const char *pName)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);
   struct ghcivk_instance *instance =
      container_of(pdev->vk.instance, struct ghcivk_instance, vk);

   return vk_instance_get_proc_addr_unchecked(&instance->vk, pName);
}

static bool
ghcivk_can_present_on_device(VkPhysicalDevice physicalDevice, int fd)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);
   struct stat st;

   if (fstat(fd, &st) != 0)
      return false;

   if (st.st_rdev == pdev->render_dev)
      return true;
   if (pdev->has_primary && st.st_rdev == pdev->primary_dev)
      return true;

   return false;
}

VkResult
ghcivk_wsi_init(struct ghcivk_physical_device *pdev)
{
   struct ghcivk_instance *instance =
      container_of(pdev->vk.instance, struct ghcivk_instance, vk);

   VkResult result = wsi_device_init(
      &pdev->wsi_device, ghcivk_physical_device_to_handle(pdev),
      ghcivk_wsi_proc_addr, &instance->vk.alloc, -1, NULL,
      &(struct wsi_device_options){ .sw_device = false });
   if (result != VK_SUCCESS)
      return result;

   /* GHCI render pass attachments are strictly linear, so prefer linear WSI
    * images for zero-copy swapchain rendering/blitting. */
   pdev->wsi_device.wants_linear = true;
   pdev->wsi_device.supports_modifiers = false;
   pdev->wsi_device.supports_scanout = false;
   pdev->wsi_device.can_present_on_device = ghcivk_can_present_on_device;
   wsi_device_setup_syncobj_fd(&pdev->wsi_device, pdev->dev.fd);

   pdev->vk.wsi_device = &pdev->wsi_device;
   return VK_SUCCESS;
}

void
ghcivk_wsi_finish(struct ghcivk_physical_device *pdev)
{
   struct ghcivk_instance *instance =
      container_of(pdev->vk.instance, struct ghcivk_instance, vk);

   pdev->vk.wsi_device = NULL;
   wsi_device_finish(&pdev->wsi_device, &instance->vk.alloc);
}
