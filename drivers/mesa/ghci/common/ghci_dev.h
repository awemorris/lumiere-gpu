/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_dev.h: the user-space side of the ghci kernel interface
 * (drm-uapi/ghci_drm.h).  The Vulkan driver, the tools and the tests share
 * it.  Every function returns 0 or a negative errno.
 */

#ifndef GHCI_DEV_H
#define GHCI_DEV_H

#include <stdbool.h>
#include <stdint.h>

#include "drm-uapi/ghci_drm.h"
#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"
#include "ghci_v11.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Word 0 of the capability block: "GCAP" (ghci.md 3.2.5). */
#define GHCI_CAPS_BLOCK_MAGIC 0x50414347u
/* Word 6 when the GPU runs GSI1 (ghci.md 3.2.5). */
#define GHCI_CAPS_ISA_GSI1 0x47534931u

struct ghci_dev {
   int fd;
   struct drm_ghci_dev_info info;
   uint32_t caps[GHCI_CAPS_V11_MAX_DWORDS];
   uint32_t caps_dwords;
   uint32_t ext_cap_feature2;
   bool is_v11;
};

/*
 * Checks that fd is a ghci DRM device and reads its description and its
 * capability block.  Returns -ENODEV for a DRM device of another driver.
 * The fd stays the caller's.
 */
int ghci_dev_init(struct ghci_dev *dev, int fd);

static inline bool
ghci_dev_is_v11(const struct ghci_dev *dev)
{
   return dev->is_v11;
}

static inline uint32_t
ghci_dev_cap2(const struct ghci_dev *dev)
{
   return dev->ext_cap_feature2;
}

static inline uint32_t
ghci_dev_caps(const struct ghci_dev *dev, unsigned word)
{
   uint32_t limit = dev->caps_dwords ? dev->caps_dwords : GHCI_CAPS_V11_MAX_DWORDS;
   return word < limit ? dev->caps[word] : 0;
}

/* A field of a capability word: bits hi..lo. */
static inline uint32_t
ghci_bits(uint32_t word, unsigned hi, unsigned lo)
{
   return (word >> lo) & ((hi - lo == 31) ? ~0u : ((1u << (hi - lo + 1)) - 1));
}

/*
 * The per-format entry of the capability block (ghci-v003.md §3.2.5) for a
 * GhciFormat value below count, or 0.
 */
uint32_t ghci_dev_format_caps(const struct ghci_dev *dev, unsigned ghci_format);

/*
 * The 64-bit extended per-format entry (FMT2[id], GHCI 1.1 §3.2.5) or
 * synthesized GHCI 1.0 fallback when BLOCK_INFO[15:0] < 2.
 */
uint64_t ghci_dev_format_caps2(const struct ghci_dev *dev,
                               unsigned ghci_format);

struct ghci_bo {
   uint32_t handle;
   uint32_t flags;
   uint64_t size;
   uint64_t gpu_addr;
   void *map;
};

int ghci_bo_create(struct ghci_dev *dev, uint64_t size, uint32_t flags,
                   struct ghci_bo *bo);
int ghci_bo_info(struct ghci_dev *dev, uint32_t handle,
                 struct drm_ghci_bo_info *info);
int ghci_bo_wait(struct ghci_dev *dev, uint32_t handle, uint32_t flags,
                 int64_t timeout_ns);
int ghci_bo_import_fd(struct ghci_dev *dev, int prime_fd, struct ghci_bo *bo);
int ghci_bo_export_fd(struct ghci_dev *dev, const struct ghci_bo *bo,
                      uint32_t flags, int *prime_fd);
int ghci_bo_map(struct ghci_dev *dev, struct ghci_bo *bo);
void ghci_bo_unmap(struct ghci_bo *bo);
int ghci_bo_close(struct ghci_dev *dev, struct ghci_bo *bo);

int ghci_vm_create(struct ghci_dev *dev, uint32_t *vm_id);
int ghci_vm_create_ex(struct ghci_dev *dev, uint32_t flags, uint32_t *vm_id);
int ghci_vm_destroy(struct ghci_dev *dev, uint32_t vm_id);
int ghci_vm_get_state(struct ghci_dev *dev, uint32_t vm_id, uint32_t *state);
int ghci_vm_bind(struct ghci_dev *dev, uint32_t vm_id, uint32_t flags,
                 const struct drm_ghci_vm_bind_op *ops, uint32_t op_count,
                 const struct drm_ghci_sync *in_syncs, uint32_t in_sync_count,
                 const struct drm_ghci_sync *out_syncs,
                 uint32_t out_sync_count);
int ghci_submit(struct ghci_dev *dev, uint32_t vm_id, uint32_t flags,
                const struct drm_ghci_submit_chunk *chunks,
                uint32_t chunk_count, const struct drm_ghci_submit_bo *bos,
                uint32_t bo_count, const struct drm_ghci_sync *in_syncs,
                uint32_t in_sync_count, const struct drm_ghci_sync *out_syncs,
                uint32_t out_sync_count);

#ifdef __cplusplus
}
#endif

#endif /* GHCI_DEV_H */
