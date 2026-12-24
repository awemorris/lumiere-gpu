/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_device.c: the logical device and its one queue.  Each device has
 * its own VM (a GHCI session where the GPU has an MMU), or shares the
 * flat bus address space.  Submissions build GHCI command chunks and
 * pass them with BO and syncobj lists to DRM_IOCTL_GHCI_SUBMIT.
 */

#include "ghcivk_private.h"

#include <stdlib.h>
#include <string.h>

#include "drm-uapi/ghci_drm.h"
#include "util/u_math.h"
#include "vk_alloc.h"
#include "vk_drm_syncobj.h"
#include "vk_queue.h"
#include "vk_sync.h"
#include "wsi_common.h"

static VkResult
ghcivk_device_check_status(struct vk_device *vk_dev)
{
   struct ghcivk_device *device =
      container_of(vk_dev, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   uint32_t state = DRM_GHCI_VM_USABLE;

   int ret = ghci_vm_get_state(&pdev->dev, device->vm_id, &state);
   if (ret < 0)
      return vk_device_set_lost(&device->vk, "ghci_vm_get_state failed: %s",
                                strerror(-ret));
   if (state != DRM_GHCI_VM_USABLE)
      return vk_device_set_lost(&device->vk, "GHCI VM entered fault state %u",
                                state);
   return VK_SUCCESS;
}

static void
ghcivk_submit_add_bo(struct util_dynarray *bos, uint32_t handle, uint32_t flags)
{
   if (!handle)
      return;

   util_dynarray_foreach(bos, struct drm_ghci_submit_bo, bo) {
      if (bo->handle == handle) {
         bo->flags |= flags;
         return;
      }
   }

   struct drm_ghci_submit_bo entry = {
      .handle = handle,
      .flags = flags,
   };
   util_dynarray_append(bos, entry);
}

static VkResult
ghcivk_queue_submit(struct vk_queue *queue, struct vk_queue_submit *submit)
{
   struct ghcivk_device *device =
      container_of(queue->base.device, struct ghcivk_device, vk);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   if (vk_queue_is_lost(queue))
      return VK_ERROR_DEVICE_LOST;

   struct util_dynarray chunks = UTIL_DYNARRAY_INIT;
   struct util_dynarray bos = UTIL_DYNARRAY_INIT;
   struct util_dynarray in_syncs = UTIL_DYNARRAY_INIT;
   struct util_dynarray out_syncs = UTIL_DYNARRAY_INIT;

   for (uint32_t i = 0; i < submit->command_buffer_count; i++) {
      struct ghcivk_cmd_buffer *cmd = container_of(
         submit->command_buffers[i], struct ghcivk_cmd_buffer, vk);

      if (cmd->vk.record_result != VK_SUCCESS) {
         util_dynarray_fini(&chunks);
         util_dynarray_fini(&bos);
         util_dynarray_fini(&in_syncs);
         util_dynarray_fini(&out_syncs);
         return vk_error(queue, cmd->vk.record_result);
      }

      util_dynarray_foreach(&cmd->chunks, struct ghcivk_cmd_chunk, c) {
         if (!c->dwords)
            continue;
         struct drm_ghci_submit_chunk sc = {
            .addr = device->use_secondary_ring ?
                    c->gpu_va : (uint64_t)(uintptr_t)c->cpu,
            .dwords = c->dwords,
            .flags = 0,
         };
         util_dynarray_append(&chunks, sc);
      }

      util_dynarray_foreach(&cmd->bos, struct drm_ghci_submit_bo, b)
         ghcivk_submit_add_bo(&bos, b->handle, b->flags);
   }

   if (device->null_bo.bo.handle &&
       util_dynarray_num_elements(&chunks, struct drm_ghci_submit_chunk) > 0) {
      ghcivk_submit_add_bo(&bos, device->null_bo.bo.handle,
                           DRM_GHCI_SUBMIT_BO_READ);
   }

   for (uint32_t i = 0; i < submit->wait_count; i++) {
      const struct vk_sync_wait *w = &submit->waits[i];
      struct vk_drm_syncobj *sobj = vk_sync_as_drm_syncobj(w->sync);
      if (!sobj)
         continue;
      struct drm_ghci_sync gs = {
         .handle = sobj->syncobj,
         .flags = 0,
         .point = w->wait_value,
      };
      util_dynarray_append(&in_syncs, gs);
   }

   for (uint32_t i = 0; i < submit->signal_count; i++) {
      const struct vk_sync_signal *s = &submit->signals[i];
      struct vk_drm_syncobj *sobj = vk_sync_as_drm_syncobj(s->sync);
      if (!sobj)
         continue;
      struct drm_ghci_sync gs = {
         .handle = sobj->syncobj,
         .flags = 0,
         .point = s->signal_value,
      };
      util_dynarray_append(&out_syncs, gs);
   }

   uint32_t chunk_count =
      util_dynarray_num_elements(&chunks, struct drm_ghci_submit_chunk);
   uint32_t bo_count =
      util_dynarray_num_elements(&bos, struct drm_ghci_submit_bo);
   uint32_t in_count =
      util_dynarray_num_elements(&in_syncs, struct drm_ghci_sync);
   uint32_t out_count =
      util_dynarray_num_elements(&out_syncs, struct drm_ghci_sync);

   int ret = ghci_submit(&pdev->dev, device->vm_id, 0,
                         util_dynarray_begin(&chunks), chunk_count,
                         util_dynarray_begin(&bos), bo_count,
                         util_dynarray_begin(&in_syncs), in_count,
                         util_dynarray_begin(&out_syncs), out_count);

   util_dynarray_fini(&chunks);
   util_dynarray_fini(&bos);
   util_dynarray_fini(&in_syncs);
   util_dynarray_fini(&out_syncs);

   if (ret < 0)
      return vk_queue_set_lost(queue, "ghci_submit failed: %s", strerror(-ret));

   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateDevice(VkPhysicalDevice physicalDevice,
                    const VkDeviceCreateInfo *pCreateInfo,
                    const VkAllocationCallbacks *pAllocator,
                    VkDevice *pDevice)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);
   VkResult result;

   struct ghcivk_device *device =
      vk_zalloc2(&pdev->vk.instance->alloc, pAllocator, sizeof(*device), 8,
                 VK_SYSTEM_ALLOCATION_SCOPE_DEVICE);
   if (!device)
      return vk_error(pdev, VK_ERROR_OUT_OF_HOST_MEMORY);

   struct vk_device_dispatch_table dispatch;
   vk_device_dispatch_table_from_entrypoints(
      &dispatch, &ghcivk_device_entrypoints, true);
   vk_device_dispatch_table_from_entrypoints(
      &dispatch, &wsi_device_entrypoints, false);

   result = vk_device_init(&device->vk, &pdev->vk, &dispatch, pCreateInfo,
                           pAllocator);
   if (result != VK_SUCCESS)
      goto fail_alloc;

   vk_device_set_drm_fd(&device->vk, pdev->dev.fd);
   vk_device_enable_threaded_submit(&device->vk);
   device->vk.command_buffer_ops = &ghcivk_cmd_buffer_ops;
   device->vk.copy_sync_payloads = vk_drm_syncobj_copy_payloads;
   device->vk.check_status = ghcivk_device_check_status;

   device->is_mmu = (pdev->dev.info.address_mode == DRM_GHCI_ADDRESS_MMU);
   device->use_secondary_ring =
      device->is_mmu &&
      ((pdev->dev.info.flags & DRM_GHCI_DEV_INFO_INLINE_SUBMIT) == 0) &&
      ((ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_DEVICE_CAPS) &
        GHCI_DEV_CAP_SECONDARY_RING) != 0);
   simple_mtx_init(&device->va_lock, mtx_plain);
   if (device->is_mmu) {
      uint64_t va_start = pdev->dev.info.va_start;
      /* GSI1 currently emits 32-bit global buffer addresses (lw/sw); clamp
       * the MMU VMA heap to the 32-bit addressable range so VAs never truncate. */
      uint64_t va_end = MIN2(pdev->dev.info.va_end, 1ULL << 32);
      uint64_t va_size = va_end > va_start ? va_end - va_start : 0;
      util_vma_heap_init(&device->va_heap, va_start, va_size);
   }

   uint32_t vm_flags = 0;
   for (uint32_t i = 0; i < pCreateInfo->queueCreateInfoCount; i++) {
      if (pCreateInfo->pQueueCreateInfos[i].flags &
          VK_DEVICE_QUEUE_CREATE_PROTECTED_BIT)
         vm_flags |= DRM_GHCI_VM_CREATE_PROTECTED;
   }

   int ret = ghci_vm_create_ex(&pdev->dev, vm_flags, &device->vm_id);
   if (ret) {
      result = vk_errorf(device, VK_ERROR_INITIALIZATION_FAILED,
                         "VM creation failed: %s", strerror(-ret));
      goto fail_va;
   }

   result = ghcivk_priv_bo_create(device, 4096u, 0,
                                  DRM_GHCI_VM_BIND_READ, true, &device->null_bo);
   if (result != VK_SUCCESS)
      goto fail_vm;
   memset(device->null_bo.bo.map, 0, 4096u);

   /* One queue family with one queue
    * (ghcivk_GetPhysicalDeviceQueueFamilyProperties2). */
   for (uint32_t i = 0; i < pCreateInfo->queueCreateInfoCount; i++) {
      const VkDeviceQueueCreateInfo *qinfo =
         &pCreateInfo->pQueueCreateInfos[i];
      result = vk_queue_init(&device->queue.vk, &device->vk, qinfo, 0);
      if (result != VK_SUCCESS)
         goto fail_null_bo;
      device->queue.vk.driver_submit = ghcivk_queue_submit;
   }

   *pDevice = ghcivk_device_to_handle(device);
   return VK_SUCCESS;

fail_null_bo:
   ghcivk_priv_bo_destroy(device, &device->null_bo);
fail_vm:
   ghci_vm_destroy(&pdev->dev, device->vm_id);
fail_va:
   if (device->is_mmu)
      util_vma_heap_finish(&device->va_heap);
   simple_mtx_destroy(&device->va_lock);
   vk_device_finish(&device->vk);
fail_alloc:
   vk_free2(&pdev->vk.instance->alloc, pAllocator, device);
   return result;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyDevice(VkDevice _device, const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);

   if (!device)
      return;

   if (device->queue.vk.base.device)
      vk_queue_finish(&device->queue.vk);
   ghcivk_priv_bo_destroy(device, &device->null_bo);
   ghci_vm_destroy(&ghcivk_device_physical(device)->dev, device->vm_id);
   if (device->is_mmu)
      util_vma_heap_finish(&device->va_heap);
   simple_mtx_destroy(&device->va_lock);
   vk_device_finish(&device->vk);
   vk_free(&device->vk.alloc, device);
}
