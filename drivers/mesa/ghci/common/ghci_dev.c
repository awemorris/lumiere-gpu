/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include "ghci_dev.h"

#include <errno.h>
#include <string.h>
#include <sys/mman.h>

#include <xf86drm.h>

static int
ghci_ioctl(int fd, unsigned long request, void *arg)
{
   return drmIoctl(fd, request, arg) ? -errno : 0;
}

static int
ghci_dev_query(struct ghci_dev *dev, uint32_t type, void *buf, uint32_t size)
{
   struct drm_ghci_dev_query q = {
      .type = type,
      .size = size,
      .pointer = (uint64_t)(uintptr_t)buf,
   };

   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_DEV_QUERY, &q);
   if (ret)
      return ret;

   /* An older kernel may answer with less; the rest stays zero. */
   return 0;
}

int
ghci_dev_init(struct ghci_dev *dev, int fd)
{
   memset(dev, 0, sizeof(*dev));
   dev->fd = fd;

   drmVersionPtr version = drmGetVersion(fd);
   if (!version)
      return -ENODEV;

   bool ours = strcmp(version->name, DRM_GHCI_DRIVER_NAME) == 0;
   drmFreeVersion(version);
   if (!ours)
      return -ENODEV;

   int ret = ghci_dev_query(dev, DRM_GHCI_DEV_QUERY_INFO, &dev->info,
                            sizeof(dev->info));
   if (ret)
      return ret;
   if ((dev->info.ghci_version >> 16) != GHCI_VERSION_MAJOR)
      return -ENODEV;

   ret = ghci_dev_query(dev, DRM_GHCI_DEV_QUERY_CAPS, dev->caps,
                        sizeof(dev->caps));
   if (ret)
      return ret;
   if (dev->caps[GHCI_CAPS_WORD_BLOCK_ID] != GHCI_CAPS_BLOCK_MAGIC)
      return -EINVAL;

   return 0;
}

uint32_t
ghci_dev_format_caps(const struct ghci_dev *dev, unsigned ghci_format)
{
   uint32_t first = ghci_dev_caps(dev, GHCI_CAPS_WORD_FMT_FIRST_REG);
   uint32_t count = ghci_dev_caps(dev, GHCI_CAPS_WORD_FMT_COUNT_REG);

   if (ghci_format >= count || first + ghci_format >= GHCI_CAPS_MAX_DWORDS)
      return 0;

   return dev->caps[first + ghci_format];
}

int
ghci_bo_create(struct ghci_dev *dev, uint64_t size, uint32_t flags,
               struct ghci_bo *bo)
{
   struct drm_ghci_bo_create req = {
      .size = size,
      .flags = flags,
   };

   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_BO_CREATE, &req);
   if (ret)
      return ret;

   *bo = (struct ghci_bo) {
      .handle = req.handle,
      .flags = flags,
      .size = size,
      .gpu_addr = req.gpu_addr,
   };

   return 0;
}

int
ghci_bo_info(struct ghci_dev *dev, uint32_t handle,
             struct drm_ghci_bo_info *info)
{
   struct drm_ghci_bo_info req = { .handle = handle };
   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_BO_INFO, &req);
   if (ret)
      return ret;

   *info = req;
   return 0;
}

int
ghci_bo_wait(struct ghci_dev *dev, uint32_t handle, uint32_t flags,
             int64_t timeout_ns)
{
   struct drm_ghci_bo_wait req = {
      .handle = handle,
      .flags = flags,
      .timeout_ns = timeout_ns,
   };
   return ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_BO_WAIT, &req);
}

int
ghci_bo_import_fd(struct ghci_dev *dev, int prime_fd, struct ghci_bo *bo)
{
   uint32_t handle = 0;
   if (drmPrimeFDToHandle(dev->fd, prime_fd, &handle))
      return -errno;

   struct drm_ghci_bo_info info;
   int ret = ghci_bo_info(dev, handle, &info);
   if (ret) {
      struct drm_gem_close close_req = { .handle = handle };
      ghci_ioctl(dev->fd, DRM_IOCTL_GEM_CLOSE, &close_req);
      return ret;
   }

   *bo = (struct ghci_bo) {
      .handle = handle,
      .flags = info.flags,
      .size = info.size,
      .gpu_addr = info.gpu_addr,
   };
   return 0;
}

int
ghci_bo_export_fd(struct ghci_dev *dev, const struct ghci_bo *bo,
                  uint32_t flags, int *prime_fd)
{
   if (drmPrimeHandleToFD(dev->fd, bo->handle, flags, prime_fd))
      return -errno;
   return 0;
}

int
ghci_bo_map(struct ghci_dev *dev, struct ghci_bo *bo)
{
   if (bo->map)
      return 0;

   struct drm_ghci_bo_mmap_offset req = { .handle = bo->handle };
   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_BO_MMAP_OFFSET, &req);
   if (ret)
      return ret;

   void *map = mmap(NULL, bo->size, PROT_READ | PROT_WRITE, MAP_SHARED,
                    dev->fd, req.offset);
   if (map == MAP_FAILED)
      return -errno;

   bo->map = map;

   return 0;
}

void
ghci_bo_unmap(struct ghci_bo *bo)
{
   if (bo->map) {
      munmap(bo->map, bo->size);
      bo->map = NULL;
   }
}

int
ghci_bo_close(struct ghci_dev *dev, struct ghci_bo *bo)
{
   ghci_bo_unmap(bo);

   struct drm_gem_close req = { .handle = bo->handle };
   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GEM_CLOSE, &req);
   bo->handle = 0;

   return ret;
}

int
ghci_vm_create(struct ghci_dev *dev, uint32_t *vm_id)
{
   struct drm_ghci_vm_create req = { 0 };
   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_VM_CREATE, &req);
   if (ret)
      return ret;

   *vm_id = req.vm_id;

   return 0;
}

int
ghci_vm_destroy(struct ghci_dev *dev, uint32_t vm_id)
{
   struct drm_ghci_vm_destroy req = { .vm_id = vm_id };
   return ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_VM_DESTROY, &req);
}

int
ghci_vm_get_state(struct ghci_dev *dev, uint32_t vm_id, uint32_t *state)
{
   struct drm_ghci_vm_get_state req = { .vm_id = vm_id };
   int ret = ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_VM_GET_STATE, &req);
   if (ret)
      return ret;

   *state = req.state;
   return 0;
}

int
ghci_vm_bind(struct ghci_dev *dev, uint32_t vm_id, uint32_t flags,
             const struct drm_ghci_vm_bind_op *ops, uint32_t op_count,
             const struct drm_ghci_sync *in_syncs, uint32_t in_sync_count,
             const struct drm_ghci_sync *out_syncs, uint32_t out_sync_count)
{
   struct drm_ghci_vm_bind req = {
      .vm_id = vm_id,
      .flags = flags,
      .ops = {
         .stride = sizeof(*ops),
         .count = op_count,
         .array = (uint64_t)(uintptr_t)ops,
      },
      .in_syncs = {
         .stride = sizeof(*in_syncs),
         .count = in_sync_count,
         .array = (uint64_t)(uintptr_t)in_syncs,
      },
      .out_syncs = {
         .stride = sizeof(*out_syncs),
         .count = out_sync_count,
         .array = (uint64_t)(uintptr_t)out_syncs,
      },
   };
   return ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_VM_BIND, &req);
}

int
ghci_submit(struct ghci_dev *dev, uint32_t vm_id, uint32_t flags,
            const struct drm_ghci_submit_chunk *chunks, uint32_t chunk_count,
            const struct drm_ghci_submit_bo *bos, uint32_t bo_count,
            const struct drm_ghci_sync *in_syncs, uint32_t in_sync_count,
            const struct drm_ghci_sync *out_syncs, uint32_t out_sync_count)
{
   struct drm_ghci_submit req = {
      .vm_id = vm_id,
      .flags = flags,
      .chunks = {
         .stride = sizeof(*chunks),
         .count = chunk_count,
         .array = (uint64_t)(uintptr_t)chunks,
      },
      .bos = {
         .stride = sizeof(*bos),
         .count = bo_count,
         .array = (uint64_t)(uintptr_t)bos,
      },
      .in_syncs = {
         .stride = sizeof(*in_syncs),
         .count = in_sync_count,
         .array = (uint64_t)(uintptr_t)in_syncs,
      },
      .out_syncs = {
         .stride = sizeof(*out_syncs),
         .count = out_sync_count,
         .array = (uint64_t)(uintptr_t)out_syncs,
      },
   };
   return ghci_ioctl(dev->fd, DRM_IOCTL_GHCI_SUBMIT, &req);
}
