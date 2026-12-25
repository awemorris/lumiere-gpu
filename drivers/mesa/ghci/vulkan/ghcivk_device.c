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

#include <errno.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <xf86drm.h>

#include "drm-uapi/ghci_drm.h"
#include "util/os_time.h"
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

/* Progress-aware -EAGAIN backpressure helper (N-M4 / V18): re-arms the 10 s
 * stall deadline whenever earlier submitted batches retire on progress_syncobj
 * and aborts immediately if the VM enters a faulted/reset state. */
static int
ghcivk_submit_with_backpressure(struct ghcivk_device *device,
                                struct ghcivk_physical_device *pdev,
                                const struct drm_ghci_submit_chunk *chunks,
                                uint32_t chunk_count,
                                const struct drm_ghci_submit_bo *bos,
                                uint32_t bo_count,
                                const struct drm_ghci_sync *in_syncs,
                                uint32_t in_count,
                                const struct drm_ghci_sync *out_syncs,
                                uint32_t out_count)
{
   const uint64_t stall_limit_ns = 10ULL * 1000000000ULL;
   struct util_dynarray batch_out = UTIL_DYNARRAY_INIT;
   const struct drm_ghci_sync *use_out = out_syncs;
   uint32_t use_out_count = out_count;

   if (device->progress_syncobj) {
      for (uint32_t i = 0; i < out_count; i++)
         util_dynarray_append(&batch_out, out_syncs[i]);
      struct drm_ghci_sync ps = {
         .handle = device->progress_syncobj,
         .flags = 0,
         .point = ++device->progress_seq,
      };
      util_dynarray_append(&batch_out, ps);
      use_out = util_dynarray_begin(&batch_out);
      use_out_count =
         util_dynarray_num_elements(&batch_out, struct drm_ghci_sync);
   }

   uint64_t last_done = 0;
   if (device->progress_syncobj)
      drmSyncobjQuery(pdev->dev.fd, &device->progress_syncobj, &last_done, 1);
   int64_t stall_start = os_time_get_nano();
   int ret = 0;

   for (;;) {
      ret = ghci_submit(&pdev->dev, device->vm_id, 0,
                        chunks, chunk_count,
                        bos, bo_count,
                        in_syncs, in_count,
                        use_out, use_out_count);
      if (ret != -EAGAIN)
         break;

      uint32_t vm_state = DRM_GHCI_VM_USABLE;
      int st_ret = ghci_vm_get_state(&pdev->dev, device->vm_id, &vm_state);
      if (st_ret < 0 || vm_state != DRM_GHCI_VM_USABLE) {
         ret = st_ret < 0 ? st_ret : -EIO;
         break;
      }

      int64_t now = os_time_get_nano();
      if (device->progress_syncobj) {
         uint64_t done = 0;
         if (drmSyncobjQuery(pdev->dev.fd, &device->progress_syncobj,
                             &done, 1) == 0 && done > last_done) {
            last_done = done;
            stall_start = now;
         }
      }
      if ((uint64_t)(now - stall_start) >= stall_limit_ns)
         break;
      usleep(1000u);
   }

   util_dynarray_fini(&batch_out);
   return ret;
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
   struct util_dynarray chunk_no_split = UTIL_DYNARRAY_INIT;
   struct util_dynarray bos = UTIL_DYNARRAY_INIT;
   struct util_dynarray in_syncs = UTIL_DYNARRAY_INIT;
   struct util_dynarray out_syncs = UTIL_DYNARRAY_INIT;

   for (uint32_t i = 0; i < submit->command_buffer_count; i++) {
      struct ghcivk_cmd_buffer *cmd = container_of(
         submit->command_buffers[i], struct ghcivk_cmd_buffer, vk);

      if (cmd->vk.record_result != VK_SUCCESS) {
         util_dynarray_fini(&chunks);
         util_dynarray_fini(&chunk_no_split);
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
         uint8_t ns = (c->ends_in_render_pass || c->ends_in_query) ? 1u : 0u;
         util_dynarray_append(&chunk_no_split, ns);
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

   /* M-19 / M-35: Split submissions cleanly across dev_info.max_chunks (default 64)
    * and max_chunk_dwords on inline-submit paths, avoiding mid-render-pass or
    * mid-query cuts (spec §7.3 CMD_BIND_SESSION), passing wait syncs on the
    * first batch and signal syncs on the last batch, and retrying -EAGAIN when
    * the kernel's per-VM inline backlog temporarily saturates (L-44). */
   uint32_t max_chunks = pdev->dev.info.max_chunks
                            ? pdev->dev.info.max_chunks
                            : 64u;
   uint32_t max_inline_dw = (!device->use_secondary_ring &&
                             pdev->dev.info.max_chunk_dwords)
                               ? pdev->dev.info.max_chunk_dwords
                               : UINT32_MAX;
   const struct drm_ghci_submit_chunk *all_chunks = util_dynarray_begin(&chunks);
   const uint8_t *no_split = util_dynarray_begin(&chunk_no_split);
   int ret = 0;

   if (chunk_count == 0) {
      ret = ghcivk_submit_with_backpressure(
         device, pdev, NULL, 0,
         util_dynarray_begin(&bos), bo_count,
         util_dynarray_begin(&in_syncs), in_count,
         util_dynarray_begin(&out_syncs), out_count);
   } else {
      uint32_t pos = 0;
      while (pos < chunk_count && ret == 0) {
         uint32_t batch = 0;
         uint64_t batch_dw = 0;
         while (pos + batch < chunk_count && batch < max_chunks) {
            uint32_t dw = all_chunks[pos + batch].dwords;
            if (batch > 0 && batch_dw + dw > max_inline_dw)
               break;
            batch_dw += dw;
            batch++;
         }
         /* Backtrack out of an open render pass / query if possible so
          * CMD_BIND_SESSION at the start of the next batch never faults. */
         if (pos + batch < chunk_count && no_split[pos + batch - 1]) {
            for (uint32_t k = batch - 1u; k > 0u; k--) {
               if (!no_split[pos + k - 1u]) {
                  batch = k;
                  break;
               }
            }
         }
         bool is_first = (pos == 0);
         bool is_last = (pos + batch >= chunk_count);
         ret = ghcivk_submit_with_backpressure(
            device, pdev, &all_chunks[pos], batch,
            util_dynarray_begin(&bos), bo_count,
            is_first ? util_dynarray_begin(&in_syncs) : NULL,
            is_first ? in_count : 0,
            is_last ? util_dynarray_begin(&out_syncs) : NULL,
            is_last ? out_count : 0);
         pos += batch;
      }
   }

   util_dynarray_fini(&chunks);
   util_dynarray_fini(&chunk_no_split);
   util_dynarray_fini(&bos);
   util_dynarray_fini(&in_syncs);
   util_dynarray_fini(&out_syncs);

   if (ret < 0)
      return vk_queue_set_lost(queue, "ghci_submit failed: %s", strerror(-ret));

   return VK_SUCCESS;
}

/* M-20: Core Vulkan VkEvent implementation (host/GPU-visible 8-byte word). */
VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_CreateEvent(VkDevice _device, const VkEventCreateInfo *pCreateInfo,
                   const VkAllocationCallbacks *pAllocator, VkEvent *pEvent)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   struct ghcivk_event *ev =
      vk_object_zalloc(&device->vk, pAllocator, sizeof(*ev),
                       VK_OBJECT_TYPE_EVENT);
   if (!ev)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   VkResult res = ghcivk_priv_bo_create(
      device, 4096u, 0,
      DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_WRITE, true, &ev->bo);
   if (res != VK_SUCCESS) {
      vk_object_free(&device->vk, pAllocator, ev);
      return res;
   }
   *(volatile uint64_t *)ev->bo.bo.map = 0ull;
   *pEvent = ghcivk_event_to_handle(ev);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_DestroyEvent(VkDevice _device, VkEvent _event,
                    const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_event, ev, _event);
   if (!ev)
      return;
   ghcivk_priv_bo_destroy(device, &ev->bo);
   vk_object_free(&device->vk, pAllocator, ev);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_GetEventStatus(VkDevice _device, VkEvent _event)
{
   VK_FROM_HANDLE(ghcivk_event, ev, _event);
   uint64_t v = *(const volatile uint64_t *)ev->bo.bo.map;
   return v ? VK_EVENT_SET : VK_EVENT_RESET;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_SetEvent(VkDevice _device, VkEvent _event)
{
   VK_FROM_HANDLE(ghcivk_event, ev, _event);
   *(volatile uint64_t *)ev->bo.bo.map = 1ull;
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_ResetEvent(VkDevice _device, VkEvent _event)
{
   VK_FROM_HANDLE(ghcivk_event, ev, _event);
   *(volatile uint64_t *)ev->bo.bo.map = 0ull;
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
   simple_mtx_init(&device->bo_handle_lock, mtx_plain);
   util_dynarray_init(&device->bo_handles, NULL);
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

   if (drmSyncobjCreate(pdev->dev.fd, 0, &device->progress_syncobj) != 0)
      device->progress_syncobj = 0;
   device->progress_seq = 0;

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
   if (device->progress_syncobj) {
      drmSyncobjDestroy(pdev->dev.fd, device->progress_syncobj);
      device->progress_syncobj = 0;
   }
   ghcivk_priv_bo_destroy(device, &device->null_bo);
fail_vm:
   ghci_vm_destroy(&pdev->dev, device->vm_id);
fail_va:
   if (device->is_mmu)
      util_vma_heap_finish(&device->va_heap);
   util_dynarray_fini(&device->bo_handles);
   simple_mtx_destroy(&device->bo_handle_lock);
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
   if (device->progress_syncobj) {
      drmSyncobjDestroy(ghcivk_device_physical(device)->dev.fd,
                        device->progress_syncobj);
      device->progress_syncobj = 0;
   }
   ghcivk_priv_bo_destroy(device, &device->null_bo);
   ghci_vm_destroy(&ghcivk_device_physical(device)->dev, device->vm_id);
   if (device->is_mmu)
      util_vma_heap_finish(&device->va_heap);
   util_dynarray_fini(&device->bo_handles);
   simple_mtx_destroy(&device->bo_handle_lock);
   simple_mtx_destroy(&device->va_lock);
   vk_device_finish(&device->vk);
   vk_free(&device->vk.alloc, device);
}
