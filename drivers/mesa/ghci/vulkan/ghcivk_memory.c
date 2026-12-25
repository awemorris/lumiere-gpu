/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <errno.h>
#include <fcntl.h>
#include <unistd.h>

#include "ghcivk_private.h"
#include "drm-uapi/ghci_drm.h"
#include "util/u_math.h"
#include "vk_util.h"
#include "wsi_common.h"

static uint64_t
ghcivk_va_alloc(struct ghcivk_device *device, uint64_t size, uint64_t align)
{
   if (!device->is_mmu)
      return 0;

   uint64_t aligned_size = align64(MAX2(size, 4096u), 4096u);
   uint64_t aligned_align = MAX2(align, 4096u);
   simple_mtx_lock(&device->va_lock);
   uint64_t va = util_vma_heap_alloc(&device->va_heap, aligned_size,
                                     aligned_align);
   simple_mtx_unlock(&device->va_lock);
   return va;
}

static void
ghcivk_va_free(struct ghcivk_device *device, uint64_t va, uint64_t size)
{
   if (!device->is_mmu || !va)
      return;

   uint64_t aligned_size = align64(MAX2(size, 4096u), 4096u);
   simple_mtx_lock(&device->va_lock);
   util_vma_heap_free(&device->va_heap, va, aligned_size);
   simple_mtx_unlock(&device->va_lock);
}

static int
ghcivk_bind_bo_va(struct ghcivk_device *device, uint32_t handle, uint64_t va,
                  uint64_t size, uint32_t vm_flags)
{
   if (!device->is_mmu)
      return 0;

   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   struct drm_ghci_vm_bind_op op = {
      .op = DRM_GHCI_VM_BIND_OP_MAP,
      .flags = vm_flags,
      .handle = handle,
      .bo_offset = 0,
      .va = va,
      .size = align64(MAX2(size, 4096u), 4096u),
   };
   return ghci_vm_bind(&pdev->dev, device->vm_id, 0, &op, 1, NULL, 0, NULL, 0);
}

static void
ghcivk_unbind_bo_va(struct ghcivk_device *device, uint64_t va, uint64_t size)
{
   if (!device->is_mmu || !va)
      return;

   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   struct drm_ghci_vm_bind_op op = {
      .op = DRM_GHCI_VM_BIND_OP_UNMAP,
      .flags = 0,
      .handle = 0,
      .bo_offset = 0,
      .va = va,
      .size = align64(MAX2(size, 4096u), 4096u),
   };
   ghci_vm_bind(&pdev->dev, device->vm_id, 0, &op, 1, NULL, 0, NULL, 0);
   ghcivk_va_free(device, va, size);
}

static void
ghcivk_bo_handle_ref_locked(struct ghcivk_device *device, uint32_t handle)
{
   if (!handle)
      return;

   util_dynarray_foreach(&device->bo_handles, struct ghcivk_bo_handle_ref, e) {
      if (e->handle == handle) {
         e->refcount++;
         return;
      }
   }
   struct ghcivk_bo_handle_ref entry = { .handle = handle, .refcount = 1u };
   util_dynarray_append(&device->bo_handles, entry);
}

void
ghcivk_bo_handle_ref(struct ghcivk_device *device, uint32_t handle)
{
   if (!handle)
      return;

   simple_mtx_lock(&device->bo_handle_lock);
   ghcivk_bo_handle_ref_locked(device, handle);
   simple_mtx_unlock(&device->bo_handle_lock);
}

static bool
ghcivk_bo_handle_unref_locked(struct ghcivk_device *device, uint32_t handle)
{
   if (!handle)
      return false;

   unsigned n = util_dynarray_num_elements(&device->bo_handles,
                                           struct ghcivk_bo_handle_ref);
   struct ghcivk_bo_handle_ref *arr = util_dynarray_begin(&device->bo_handles);
   for (unsigned i = 0; i < n; i++) {
      if (arr[i].handle == handle) {
         if (arr[i].refcount > 1u) {
            arr[i].refcount--;
            return false;
         }
         arr[i] = arr[n - 1u];
         (void)util_dynarray_pop(&device->bo_handles,
                                 struct ghcivk_bo_handle_ref);
         return true;
      }
   }
   return true;
}

/* Returns true when refcount reached 0 and caller MUST close the GEM handle (M-18). */
bool
ghcivk_bo_handle_unref(struct ghcivk_device *device, uint32_t handle)
{
   bool close_now;
   if (!handle)
      return false;
   simple_mtx_lock(&device->bo_handle_lock);
   close_now = ghcivk_bo_handle_unref_locked(device, handle);
   simple_mtx_unlock(&device->bo_handle_lock);
   return close_now;
}

/* N-M10: Hold bo_handle_lock across table removal AND DRM_IOCTL_GEM_CLOSE so a
 * concurrent dma-buf import cannot obtain the handle right before GEM_CLOSE. */
static void
ghcivk_bo_handle_unref_and_close(struct ghcivk_device *device,
                                 struct ghci_bo *bo)
{
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   if (!bo->handle)
      return;
   ghci_bo_unmap(bo);
   simple_mtx_lock(&device->bo_handle_lock);
   if (ghcivk_bo_handle_unref_locked(device, bo->handle))
      ghci_bo_close(&pdev->dev, bo);
   simple_mtx_unlock(&device->bo_handle_lock);
}

VkResult
ghcivk_priv_bo_create(struct ghcivk_device *device, uint64_t size,
                      uint32_t bo_flags, uint32_t vm_flags, bool map,
                      struct ghcivk_priv_bo *out)
{
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   uint64_t alloc_size = align64(MAX2(size, 4096u), 4096u);

   memset(out, 0, sizeof(*out));
   if (ghci_bo_create(&pdev->dev, alloc_size, bo_flags, &out->bo) < 0)
      return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);

   if (map && ghci_bo_map(&pdev->dev, &out->bo) < 0) {
      ghci_bo_close(&pdev->dev, &out->bo);
      return vk_error(device, VK_ERROR_MEMORY_MAP_FAILED);
   }

   if (device->is_mmu) {
      out->gpu_va = ghcivk_va_alloc(device, alloc_size, 4096u);
      if (!out->gpu_va ||
          ghcivk_bind_bo_va(device, out->bo.handle, out->gpu_va, alloc_size,
                            vm_flags) < 0) {
         ghcivk_va_free(device, out->gpu_va, alloc_size);
         ghci_bo_unmap(&out->bo);
         ghci_bo_close(&pdev->dev, &out->bo);
         memset(out, 0, sizeof(*out));
         return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
      }
   } else {
      /* GSI1 short-form lw/sw address [0, 4 GiB) only (spec §12.7 l.3006, C-05).
       * Never allow a flat-mode BO to silently truncate modulo 4 GiB. */
      if (out->bo.gpu_addr > (1ULL << 32) ||
          alloc_size > (1ULL << 32) - out->bo.gpu_addr) {
         ghci_bo_unmap(&out->bo);
         ghci_bo_close(&pdev->dev, &out->bo);
         memset(out, 0, sizeof(*out));
         return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
      }
      out->gpu_va = out->bo.gpu_addr;
   }

   return VK_SUCCESS;
}

void
ghcivk_priv_bo_destroy(struct ghcivk_device *device,
                       struct ghcivk_priv_bo *bo)
{
   if (!bo || !bo->bo.handle)
      return;

   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);
   if (device->is_mmu)
      ghcivk_unbind_bo_va(device, bo->gpu_va, bo->bo.size);
   ghci_bo_unmap(&bo->bo);
   ghci_bo_close(&pdev->dev, &bo->bo);
   memset(bo, 0, sizeof(*bo));
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_AllocateMemory(VkDevice _device,
                      const VkMemoryAllocateInfo *pAllocateInfo,
                      const VkAllocationCallbacks *pAllocator,
                      VkDeviceMemory *pMemory)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   struct ghcivk_device_memory *mem =
      vk_device_memory_create(&device->vk, pAllocateInfo, pAllocator,
                              sizeof(*mem));
   if (!mem)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   uint64_t alloc_size = align64(MAX2(mem->vk.size, 4096u), 4096u);
   uint32_t bo_flags = 0;

   /* Discrete local VRAM heap (type index 1, both MMU and flat+VRAM). */
   if (pAllocateInfo->memoryTypeIndex < pdev->memory_type_count &&
       pdev->types[pAllocateInfo->memoryTypeIndex].heapIndex == 1u) {
      bo_flags |= DRM_GHCI_BO_LOCAL | DRM_GHCI_BO_NO_MMAP;
   }

   const struct wsi_memory_allocate_info *wsi_info =
      vk_find_struct_const(pAllocateInfo->pNext, WSI_MEMORY_ALLOCATE_INFO_MESA);
   if (wsi_info && wsi_info->implicit_sync)
      bo_flags |= DRM_GHCI_BO_SCANOUT;

   const VkImportMemoryFdInfoKHR *fd_info =
      vk_find_struct_const(pAllocateInfo->pNext, IMPORT_MEMORY_FD_INFO_KHR);
   int imported_fd = -1;
   if (fd_info && fd_info->handleType) {
      if (fd_info->handleType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT &&
          fd_info->handleType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT) {
         vk_device_memory_destroy(&device->vk, pAllocator, &mem->vk);
         return vk_error(device, VK_ERROR_INVALID_EXTERNAL_HANDLE);
      }

      /* N-M10: Hold bo_handle_lock across import + table insert so a concurrent
       * FreeMemory cannot GEM_CLOSE the same handle between import and ref++. */
      simple_mtx_lock(&device->bo_handle_lock);
      if (ghci_bo_import_fd(&pdev->dev, fd_info->fd, &mem->bo) < 0) {
         simple_mtx_unlock(&device->bo_handle_lock);
         vk_device_memory_destroy(&device->vk, pAllocator, &mem->vk);
         return vk_error(device, VK_ERROR_INVALID_EXTERNAL_HANDLE);
      }
      ghcivk_bo_handle_ref_locked(device, mem->bo.handle);
      simple_mtx_unlock(&device->bo_handle_lock);
      /* M-37: Defer close(fd) until allocation succeeds (Vulkan spec). */
      imported_fd = fd_info->fd;
      alloc_size = align64(MAX2(mem->bo.size, alloc_size), 4096u);
   } else {
      simple_mtx_lock(&device->bo_handle_lock);
      if (ghci_bo_create(&pdev->dev, alloc_size, bo_flags, &mem->bo) < 0) {
         simple_mtx_unlock(&device->bo_handle_lock);
         vk_device_memory_destroy(&device->vk, pAllocator, &mem->vk);
         return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
      }
      ghcivk_bo_handle_ref_locked(device, mem->bo.handle);
      simple_mtx_unlock(&device->bo_handle_lock);
   }

   if (device->is_mmu) {
      mem->gpu_va = ghcivk_va_alloc(device, alloc_size, 4096u);
      uint32_t vm_flags =
         DRM_GHCI_VM_BIND_READ | DRM_GHCI_VM_BIND_WRITE | DRM_GHCI_VM_BIND_EXEC;
      if (!mem->gpu_va ||
          ghcivk_bind_bo_va(device, mem->bo.handle, mem->gpu_va, alloc_size,
                            vm_flags) < 0) {
         ghcivk_va_free(device, mem->gpu_va, alloc_size);
         ghcivk_bo_handle_unref_and_close(device, &mem->bo);
         vk_device_memory_destroy(&device->vk, pAllocator, &mem->vk);
         return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
      }
   } else {
      /* Enforce < 4 GiB for shader-reachable flat allocations (C-05). */
      if (mem->bo.gpu_addr > (1ULL << 32) ||
          alloc_size > (1ULL << 32) - mem->bo.gpu_addr) {
         ghcivk_bo_handle_unref_and_close(device, &mem->bo);
         vk_device_memory_destroy(&device->vk, pAllocator, &mem->vk);
         return vk_error(device, VK_ERROR_OUT_OF_DEVICE_MEMORY);
      }
      mem->gpu_va = mem->bo.gpu_addr;
   }

   if (imported_fd >= 0)
      close(imported_fd);

   *pMemory = ghcivk_device_memory_to_handle(mem);
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_FreeMemory(VkDevice _device, VkDeviceMemory _mem,
                  const VkAllocationCallbacks *pAllocator)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_device_memory, mem, _mem);

   if (!mem)
      return;

   if (device->is_mmu)
      ghcivk_unbind_bo_va(device, mem->gpu_va, mem->bo.size);
   /* M-18 / N-M10: Atomic refcount decrement + GEM_CLOSE under bo_handle_lock. */
   ghcivk_bo_handle_unref_and_close(device, &mem->bo);
   vk_device_memory_destroy(&device->vk, pAllocator, &mem->vk);
}

static VkResult
ghcivk_map_memory_common(struct ghcivk_device *device,
                         struct ghcivk_device_memory *mem, uint64_t offset,
                         void **ppData)
{
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   if (!mem->bo.map && ghci_bo_map(&pdev->dev, &mem->bo) < 0)
      return vk_error(device, VK_ERROR_MEMORY_MAP_FAILED);

   *ppData = (uint8_t *)mem->bo.map + offset;
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_MapMemory2(VkDevice _device, const VkMemoryMapInfo *pMemoryMapInfo,
                  void **ppData)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_device_memory, mem, pMemoryMapInfo->memory);
   return ghcivk_map_memory_common(device, mem, pMemoryMapInfo->offset, ppData);
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_UnmapMemory2(VkDevice _device, const VkMemoryUnmapInfo *pMemoryUnmapInfo)
{
   /* Host mappings remain cached on the BO until ghcivk_FreeMemory(). */
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_FlushMappedMemoryRanges(VkDevice _device, uint32_t memoryRangeCount,
                               const VkMappedMemoryRange *pMemoryRanges)
{
   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_InvalidateMappedMemoryRanges(VkDevice _device, uint32_t memoryRangeCount,
                                    const VkMappedMemoryRange *pMemoryRanges)
{
   return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetDeviceMemoryCommitment(VkDevice _device, VkDeviceMemory _mem,
                                 VkDeviceSize *pCommittedMemoryInBytes)
{
   VK_FROM_HANDLE(ghcivk_device_memory, mem, _mem);
   *pCommittedMemoryInBytes = mem->vk.size;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_GetMemoryFdKHR(VkDevice _device, const VkMemoryGetFdInfoKHR *pGetFdInfo,
                      int *pFd)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   VK_FROM_HANDLE(ghcivk_device_memory, mem, pGetFdInfo->memory);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   if (pGetFdInfo->handleType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT &&
       pGetFdInfo->handleType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT)
      return vk_error(device, VK_ERROR_INVALID_EXTERNAL_HANDLE);

   if (ghci_bo_export_fd(&pdev->dev, &mem->bo, DRM_CLOEXEC | DRM_RDWR, pFd) < 0)
      return vk_error(device, VK_ERROR_OUT_OF_HOST_MEMORY);

   return VK_SUCCESS;
}

VKAPI_ATTR VkResult VKAPI_CALL
ghcivk_GetMemoryFdPropertiesKHR(
   VkDevice _device, VkExternalMemoryHandleTypeFlagBits handleType, int fd,
   VkMemoryFdPropertiesKHR *pMemoryFdProperties)
{
   VK_FROM_HANDLE(ghcivk_device, device, _device);
   struct ghcivk_physical_device *pdev = ghcivk_device_physical(device);

   /* M-33 (VUID-vkGetMemoryFdPropertiesKHR-handleType-00674): OPAQUE_FD is
    * disallowed here; only DMA_BUF is valid. Probe BO_INFO under bo_handle_lock
    * so local-VRAM dma-bufs report device-local memory type 1 instead of 0. */
   if (handleType != VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT)
      return vk_error(device, VK_ERROR_INVALID_EXTERNAL_HANDLE);

   struct ghci_bo probe = {0};
   simple_mtx_lock(&device->bo_handle_lock);
   if (ghci_bo_import_fd(&pdev->dev, fd, &probe) < 0) {
      simple_mtx_unlock(&device->bo_handle_lock);
      return vk_error(device, VK_ERROR_INVALID_EXTERNAL_HANDLE);
   }
   ghcivk_bo_handle_ref_locked(device, probe.handle);
   uint32_t bo_flags = probe.flags;
   if (ghcivk_bo_handle_unref_locked(device, probe.handle))
      ghci_bo_close(&pdev->dev, &probe);
   simple_mtx_unlock(&device->bo_handle_lock);

   if ((bo_flags & DRM_GHCI_BO_LOCAL) && pdev->memory_type_count > 1u)
      pMemoryFdProperties->memoryTypeBits = (1u << 1);
   else
      pMemoryFdProperties->memoryTypeBits = 1u;
   return VK_SUCCESS;
}
