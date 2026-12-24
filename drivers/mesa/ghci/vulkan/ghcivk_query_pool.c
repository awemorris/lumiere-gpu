/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <limits.h>
#include <string.h>

#include "ghcivk_private.h"

#include "drm-uapi/ghci_drm.h"
#include "util/u_math.h"

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateQueryPool(VkDevice _device,
                       const VkQueryPoolCreateInfo *pCreateInfo,
                       const VkAllocationCallbacks *pAllocator,
                       VkQueryPool *pQueryPool)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   struct ghcivk_query_pool *pool =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*pool),
                       VK_OBJECT_TYPE_QUERY_POOL);
   if (!pool)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   pool->type = pCreateInfo->queryType;
   pool->query_count = pCreateInfo->queryCount;
   pool->stride_bytes = 16u; /* 8-byte value + 8-byte availability */

   uint64_t size =
      MAX2((uint64_t)pool->query_count * pool->stride_bytes, 4096u);
   VkResult res = ghcivk_priv_bo_create(
      device, size, 0,
      DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_WRITE, true, &pool->bo);
   if (res != VK_SUCCESS) {
      vk_object_free(&device->vk, pAllocator, pool);
      return res;
   }

   memset(pool->bo.bo.map, 0, pool->bo.bo.size);

   *pQueryPool = ghcivk_query_pool_to_handle(pool);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyQueryPool(VkDevice _device, VkQueryPool _pool,
                        const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _pool);

   if (!pool)
      return;

   ghcivk_priv_bo_destroy(device, &pool->bo);
   vk_object_free(&device->vk, pAllocator, pool);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_ResetQueryPool(VkDevice _device, VkQueryPool _pool, uint32_t firstQuery,
                      uint32_t queryCount)
{
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _pool);

   if (!pool || !pool->bo.bo.map || firstQuery >= pool->query_count)
      return;

   uint32_t count = MIN2(queryCount, pool->query_count - firstQuery);
   memset((uint8_t *)pool->bo.bo.map + (size_t)firstQuery * pool->stride_bytes,
          0, (size_t)count * pool->stride_bytes);
}

static void
ghcivk_write_query_val(uint8_t *dst, VkQueryResultFlags flags, uint64_t val)
{
   if (flags & VK_QUERY_RESULT_64_BIT)
      *(uint64_t *)dst = val;
   else
      *(uint32_t *)dst = (uint32_t)val;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_GetQueryPoolResults(VkDevice _device, VkQueryPool _pool,
                           uint32_t firstQuery, uint32_t queryCount,
                           size_t dataSize, void *pData, VkDeviceSize stride,
                           VkQueryResultFlags flags)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_query_pool, pool, _pool);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   /* M-28: Propagate wait errors (e.g., lost device / interrupted wait). */
   if (flags & VK_QUERY_RESULT_WAIT_BIT) {
      int ret = ghci_bo_wait(&pdev->dev, pool->bo.bo.handle, 0, INT64_MAX);
      if (ret < 0)
         return vk_device_set_lost(&device->vk, "ghci_bo_wait failed: %s",
                                   strerror(-ret));
   }

   const size_t elem_size = (flags & VK_QUERY_RESULT_64_BIT) ? 8 : 4;
   VkResult res = VK_SUCCESS;
   uint8_t *out = pData;

   for (uint32_t i = 0; i < queryCount; i++) {
      const volatile uint64_t *slot = (const volatile uint64_t *)
         ((const uint8_t *)pool->bo.bo.map +
          (size_t)(firstQuery + i) * pool->stride_bytes);
      uint64_t val = slot[0];
      uint64_t avail = slot[1];

      if (!avail)
         res = VK_NOT_READY;

      if (avail || (flags & VK_QUERY_RESULT_PARTIAL_BIT))
         ghcivk_write_query_val(out, flags, val);

      if (flags & VK_QUERY_RESULT_WITH_AVAILABILITY_BIT)
         ghcivk_write_query_val(out + elem_size, flags, avail ? 1 : 0);

      out += stride;
   }

   return res;
}
