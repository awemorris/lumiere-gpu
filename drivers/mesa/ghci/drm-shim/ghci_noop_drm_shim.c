/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghci_noop_drm_shim.c: a ghci DRM device without a GPU, for running the
 * Vulkan driver and the compiler on a machine that has none (Mesa's
 * drm-shim, src/drm-shim/README.md):
 *
 *   LD_PRELOAD=.../libghci_noop_drm_shim.so vulkaninfo
 *
 * Buffer objects are host memory with a made-up flat GPU address (or
 * MMU mode when GHCI_SHIM_MMU=1); job submissions validate packets/BOs
 * and signal out_syncs.  The capability block is an example of a small
 * GHCI configuration (one shader unit, one colour attachment), or the 768
 * bytes of the file named by GHCI_SHIM_CAPS, for example one written by
 * the kernel driver's debugfs.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <c11/threads.h>
#include <vulkan/vulkan_core.h>

#include "drm-shim/drm_shim.h"
#include "drm-uapi/ghci_drm.h"
#include "ghci/ghci_cmd.h"
#include "ghci/ghci_regs.h"
#include "util/anon_file.h"
#include "util/log.h"
#include "util/u_math.h"

extern ioctl_fn_t core_ioctls[];

struct ghci_shim_bo {
   struct shim_bo base;
   uint64_t gpu_addr;
   uint32_t flags;
};

struct ghci_shim_syncobj {
   bool used;
   bool signaled;
   uint64_t point;
};

#define GHCI_SHIM_MAX_VMS      256u
#define GHCI_SHIM_MAX_SYNCOBJS 1024u

static uint32_t ghci_shim_caps[GHCI_CAPS_V11_MAX_DWORDS];
static uint32_t ghci_shim_caps_dwords = GHCI_CAPS_MAX_DWORDS;
static uint64_t ghci_shim_next_addr = 0x100000;
static uint64_t ghci_shim_next_vram_addr = 0x81000000ull;
static bool ghci_shim_mmu = false;
static bool ghci_shim_v11 = false;
static bool ghci_shim_vram = false;
static bool ghci_shim_secondary_ring = true;

static mtx_t ghci_shim_state_lock;
static bool ghci_shim_vms[GHCI_SHIM_MAX_VMS];
static struct ghci_shim_syncobj ghci_shim_syncobjs[GHCI_SHIM_MAX_SYNCOBJS];

/* The per-format bits (ghci.md 3.2.5). */
#define FMT_OPT(b)  ((uint32_t)(b))
#define FMT_LIN(b)  ((uint32_t)(b) << 9)
#define FMT_BUF(b)  ((uint32_t)(b) << 18)
#define F_SAMPLED   (1u << 0)
#define F_LINEAR    (1u << 1)
#define F_COLOR     (1u << 2)
#define F_BLEND     (1u << 3)
#define F_DS        (1u << 4)
#define F_VERTEX    (1u << 5)
#define F_BLIT_SRC  (1u << 6)
#define F_BLIT_DST  (1u << 7)
#define F_STORAGE   (1u << 8)
#define B_STORAGE   (1u << 1)
#define B_VERTEX    (1u << 3)

static void
ghci_shim_example_caps(uint32_t *c)
{
   const uint32_t rt = F_SAMPLED | F_LINEAR | F_COLOR | F_BLEND |
                       F_BLIT_SRC | F_BLIT_DST;

   memset(c, 0, sizeof(ghci_shim_caps));
   c[GHCI_CAPS_WORD_BLOCK_ID] = 0x50414347u; /* "GCAP" */
   if (ghci_shim_v11) {
      ghci_shim_caps_dwords = 798u;
      c[GHCI_CAPS_WORD_BLOCK_INFO] = (ghci_shim_caps_dwords << 16) | 2u;
   } else {
      ghci_shim_caps_dwords = GHCI_CAPS_MAX_DWORDS;
      c[GHCI_CAPS_WORD_BLOCK_INFO] = (GHCI_CAPS_MAX_DWORDS << 16) | 1u;
   }
   c[GHCI_CAPS_WORD_DEVICE_CAPS] = GHCI_DEV_CAP_GSI1 |
                                   (ghci_shim_secondary_ring ? GHCI_DEV_CAP_SECONDARY_RING : 0u) |
                                   GHCI_DEV_CAP_INDIRECT_DRAW |
                                   GHCI_DEV_CAP_BLT |
                                   GHCI_DEV_CAP_DISP |
                                   (ghci_shim_v11 ? (GHCI_DEV_CAP_FP16 |
                                                     GHCI_DEV_CAP_MSAA) : 0u) |
                                   (ghci_shim_mmu ? GHCI_DEV_CAP_MMU : 0) |
                                   (8u << 8) | (1u << 16);
   c[GHCI_CAPS_WORD_EXT_CAP_FEATURE] = ((ghci_shim_v11 ? 8u : 1u) << 16) |
                                       (16u << 20) |
                                       GHCI_EXT_FEAT_LOGIC_OP |
                                       GHCI_EXT_FEAT_FAST_CLEAR |
                                       (ghci_shim_v11 ? (GHCI_EXT_FEAT_MRT_BLEND |
                                                         GHCI_EXT_FEAT_SUBGROUP) : 0u);
   c[GHCI_CAP_WORD_DISP_PCLK_INFO] = (1u << 18); /* HAS_CURSOR */
   c[GHCI_CAPS_WORD_EXT_CAP_FMT0] = GHCI_EXT_FMT_TU_BILINEAR | (1u << 9) |
                                    (1u << 12) |
                                    (ghci_shim_v11 ? GHCI_EXT_FMT_ASTC : 0u);
   c[GHCI_CAPS_WORD_RESIDENT_WARPS] = (32u << 16) | 16u;
   c[GHCI_CAPS_WORD_NATIVE_ISA_ID] = 0x47534931u; /* "GSI1" */
   c[GHCI_CAPS_WORD_GCLK_HZ] = 100000000u;
   c[GHCI_CAPS_WORD_VENDOR_ID] = 0x10ee;
   c[GHCI_CAPS_WORD_DEVICE_ID] = 0x7024;
   c[GHCI_CAPS_WORD_FMT_LIMITS] =
      ghci_shim_v11 ? (8u | (15u << 4) | (288u << 16)) : 1u;
   c[GHCI_CAPS_WORD_FMT_FIRST_REG] = GHCI_CAPS_WORD_FMT_BASE;
   c[GHCI_CAPS_WORD_FMT_COUNT_REG] = GHCI_CAPS_MAX_FMT_COUNT;

   if (ghci_shim_v11) {
      c[GHCI_CAPS_WORD_EXT_CAP_FEATURE2] =
         GHCI_CAP2_VK13_PROFILE |
         GHCI_CAP2_SYNC2 |
         GHCI_CAP2_DEPTH_BOUNDS |
         GHCI_CAP2_DYNAMIC_RENDERING |
         GHCI_CAP2_BUFFER_DEVICE_ADDRESS |
         GHCI_CAP2_DRAW_INDIRECT_COUNT |
         GHCI_CAP2_MIRROR_CLAMP_TO_EDGE |
         GHCI_CAP2_SEPARATE_DS_LAYOUTS |
         GHCI_CAP2_SHADER_TERMINATE_INVOCATION |
         GHCI_CAP2_SHADER_DEMOTE_HELPER |
         GHCI_CAP2_STORAGE_16BIT |
         GHCI_CAP2_STORAGE_8BIT |
         GHCI_CAP2_SHADER_INT8 |
         GHCI_CAP2_SHADER_INT64_ATOMIC |
         GHCI_CAP2_SHADER_INT_DOT_PRODUCT |
         GHCI_CAP2_ASTC_HDR |
         GHCI_CAP2_SAMPLER_MINMAX |
         GHCI_CAP2_SAMPLER_YCBCR |
         GHCI_CAP2_INLINE_UNIFORM_BLOCK |
         GHCI_CAP2_ZERO_INIT_WORKGROUP_MEM |
         GHCI_CAP2_MULTIVIEW |
         GHCI_CAP2_VULKAN_MEMORY_MODEL |
         GHCI_CAP2_SUBGROUP_SIZE_CONTROL;
      c[GHCI_CAPS_WORD_TIMESTAMP_HZ] = 100000000u;
      c[GHCI_CAPS_WORD_TEX_LIMITS_3D] = 2048u | (255u << 16);
   }

   uint32_t *f = &c[GHCI_CAPS_WORD_FMT_BASE];
   f[GHCI_FMT_R8G8B8A8_UNORM] = FMT_OPT(rt) | FMT_LIN(rt) |
                                FMT_BUF(B_VERTEX);
   f[GHCI_FMT_B8G8R8A8_UNORM] = FMT_OPT(rt) | FMT_LIN(rt);
   f[GHCI_FMT_R8G8B8A8_SRGB] = FMT_OPT(rt) | FMT_LIN(rt);
   f[GHCI_FMT_B8G8R8A8_SRGB] = FMT_OPT(rt) | FMT_LIN(rt);
   f[GHCI_FMT_R5G6B5_UNORM_P16] = FMT_OPT(rt) | FMT_LIN(rt);
   f[GHCI_FMT_D24_UNORM_S8_UINT] = FMT_OPT(F_DS | F_SAMPLED) |
                                   FMT_LIN(F_DS | F_SAMPLED);
   f[GHCI_FMT_D32_SFLOAT] = FMT_OPT(F_DS | F_SAMPLED) |
                            FMT_LIN(F_DS | F_SAMPLED);
   f[GHCI_FMT_R32_SFLOAT] = FMT_OPT(F_SAMPLED | F_STORAGE) |
                            FMT_BUF(B_VERTEX | B_STORAGE);
   f[GHCI_FMT_R32G32_SFLOAT] = FMT_BUF(B_VERTEX | B_STORAGE);
   f[GHCI_FMT_R32G32B32_SFLOAT] = FMT_BUF(B_VERTEX);
   f[GHCI_FMT_R32G32B32A32_SFLOAT] = FMT_OPT(F_SAMPLED | F_STORAGE) |
                                      FMT_BUF(B_VERTEX | B_STORAGE);
   f[GHCI_FMT_R32_UINT] = FMT_OPT(F_STORAGE) |
                          FMT_BUF(B_VERTEX | B_STORAGE);

   if (ghci_shim_v11) {
      /* Populate ASTC LDR/HDR and Y'CbCr formats in FMT2 table at word 288. */
      uint32_t *fmt2 = &c[288];
      for (uint32_t id = 0; id < GHCI_CAPS_MAX_FMT_COUNT; id++) {
         uint64_t v = f[id];
         if (v & (F_SAMPLED | F_COLOR | F_DS))
            v |= GHCI_FMT2_OPT_TRANSFER_SRC | GHCI_FMT2_OPT_TRANSFER_DST |
                 GHCI_FMT2_OPT_SAMPLED_FILTER_MINMAX;
         if (v & (FMT_LIN(F_SAMPLED | F_COLOR | F_DS)))
            v |= (GHCI_FMT2_OPT_TRANSFER_SRC | GHCI_FMT2_OPT_TRANSFER_DST)
                 << GHCI_FMT2_LIN_SHIFT;
         fmt2[2u * id + 0] = (uint32_t)v;
         fmt2[2u * id + 1] = (uint32_t)(v >> 32);
      }
      uint64_t astc_bits = FMT_OPT(F_SAMPLED | F_LINEAR) |
                           FMT_LIN(F_SAMPLED | F_LINEAR) |
                           GHCI_FMT2_OPT_TRANSFER_SRC |
                           GHCI_FMT2_OPT_TRANSFER_DST |
                           ((GHCI_FMT2_OPT_TRANSFER_SRC |
                             GHCI_FMT2_OPT_TRANSFER_DST) << GHCI_FMT2_LIN_SHIFT);
      for (uint32_t id = GHCI_FMT_ASTC_4x4_UNORM_BLK;
           id <= GHCI_FMT_ASTC_12x12_SRGB_BLK; id++) {
         fmt2[2u * id + 0] = (uint32_t)astc_bits;
         fmt2[2u * id + 1] = (uint32_t)(astc_bits >> 32);
      }
      for (uint32_t id = GHCI_FMT_ASTC_4x4_SFLOAT_BLK;
           id <= GHCI_FMT_ASTC_12x12_SFLOAT_BLK; id++) {
         fmt2[2u * id + 0] = (uint32_t)astc_bits;
         fmt2[2u * id + 1] = (uint32_t)(astc_bits >> 32);
      }
      uint64_t yuv_bits = FMT_OPT(F_SAMPLED | F_LINEAR) |
                          FMT_LIN(F_SAMPLED | F_LINEAR) |
                          GHCI_FMT2_OPT_TRANSFER_SRC |
                          GHCI_FMT2_OPT_TRANSFER_DST |
                          GHCI_FMT2_OPT_MIDPOINT_CHROMA |
                          GHCI_FMT2_OPT_COSITED_CHROMA |
                          GHCI_FMT2_OPT_SAMPLED_YCBCR_LINEAR |
                          ((GHCI_FMT2_OPT_TRANSFER_SRC |
                            GHCI_FMT2_OPT_TRANSFER_DST |
                            GHCI_FMT2_OPT_MIDPOINT_CHROMA |
                            GHCI_FMT2_OPT_COSITED_CHROMA |
                            GHCI_FMT2_OPT_SAMPLED_YCBCR_LINEAR)
                           << GHCI_FMT2_LIN_SHIFT);
      for (uint32_t id = GHCI_FMT_G8B8G8R8_422_UNORM;
           id <= GHCI_FMT_G8_B8R8_2PLANE_422_UNORM; id++) {
         fmt2[2u * id + 0] = (uint32_t)yuv_bits;
         fmt2[2u * id + 1] = (uint32_t)(yuv_bits >> 32);
      }
   }
}

static void
ghci_shim_load_caps(void)
{
   const char *mmu_env = getenv("GHCI_SHIM_MMU");
   ghci_shim_mmu = mmu_env && atoi(mmu_env) != 0;
   const char *v11_env = getenv("GHCI_SHIM_V11");
   ghci_shim_v11 = v11_env && atoi(v11_env) != 0;
   const char *vram_env = getenv("GHCI_SHIM_VRAM");
   ghci_shim_vram = vram_env && atoi(vram_env) != 0;
   const char *nosec_env = getenv("GHCI_SHIM_NO_SECONDARY_RING");
   ghci_shim_secondary_ring = !(nosec_env && atoi(nosec_env) != 0);

   const char *path = getenv("GHCI_SHIM_CAPS");

   ghci_shim_example_caps(ghci_shim_caps);
   if (!path)
      return;

   FILE *f = fopen(path, "rb");
   if (!f) {
      mesa_loge("ghci drm-shim: can not open %s", path);
      abort();
   }
   size_t got = fread(ghci_shim_caps, 1, sizeof(ghci_shim_caps), f);
   fclose(f);
   if (got < GHCI_CAPS_STD_BYTES) {
      mesa_loge("ghci drm-shim: can not read at least %u bytes from %s",
                GHCI_CAPS_STD_BYTES, path);
      abort();
   }
   ghci_shim_caps_dwords = (uint32_t)(got / 4u);
}

static int
ghci_shim_fail(int error)
{
   errno = error;
   return -1;
}

/* Syncobj tracking ------------------------------------------------------ */

static void
ghci_shim_signal_syncs(const struct drm_ghci_sync *syncs, uint32_t count)
{
   if (!syncs || !count)
      return;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < count; i++) {
      uint32_t h = syncs[i].handle;
      if (h > 0 && h < GHCI_SHIM_MAX_SYNCOBJS && ghci_shim_syncobjs[h].used) {
         ghci_shim_syncobjs[h].signaled = true;
         if (syncs[i].point > ghci_shim_syncobjs[h].point)
            ghci_shim_syncobjs[h].point = syncs[i].point;
         else if (syncs[i].point == 0 && ghci_shim_syncobjs[h].point == 0)
            ghci_shim_syncobjs[h].point = 1;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);
}

static int
ghci_shim_syncobj_create(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_create *req = arg;

   mtx_lock(&ghci_shim_state_lock);
   uint32_t handle = 0;
   for (uint32_t i = 1; i < GHCI_SHIM_MAX_SYNCOBJS; i++) {
      if (!ghci_shim_syncobjs[i].used) {
         handle = i;
         ghci_shim_syncobjs[i].used = true;
         ghci_shim_syncobjs[i].signaled =
            !!(req->flags & DRM_SYNCOBJ_CREATE_SIGNALED);
         ghci_shim_syncobjs[i].point = ghci_shim_syncobjs[i].signaled ? 1 : 0;
         break;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);

   if (!handle)
      return ghci_shim_fail(ENOSPC);

   req->handle = handle;
   return 0;
}

static int
ghci_shim_syncobj_destroy(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_destroy *req = arg;

   mtx_lock(&ghci_shim_state_lock);
   if (req->handle > 0 && req->handle < GHCI_SHIM_MAX_SYNCOBJS &&
       ghci_shim_syncobjs[req->handle].used) {
      memset(&ghci_shim_syncobjs[req->handle], 0,
             sizeof(ghci_shim_syncobjs[req->handle]));
      mtx_unlock(&ghci_shim_state_lock);
      return 0;
   }
   mtx_unlock(&ghci_shim_state_lock);
   return ghci_shim_fail(ENOENT);
}

static int
ghci_shim_syncobj_wait(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_wait *req = arg;
   const uint32_t *handles = (const uint32_t *)(uintptr_t)req->handles;

   if (!req->count_handles)
      return 0;

   bool wait_all = !!(req->flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL);
   bool ready = wait_all;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < req->count_handles; i++) {
      uint32_t h = handles[i];
      if (h == 0 || h >= GHCI_SHIM_MAX_SYNCOBJS ||
          !ghci_shim_syncobjs[h].used) {
         mtx_unlock(&ghci_shim_state_lock);
         return ghci_shim_fail(ENOENT);
      }
      bool sig = ghci_shim_syncobjs[h].signaled;
      if (wait_all) {
         ready &= sig;
      } else if (sig) {
         ready = true;
         req->first_signaled = i;
         break;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);

   if (!ready)
      return ghci_shim_fail(ETIME);
   return 0;
}

static int
ghci_shim_syncobj_reset(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_array *req = arg;
   const uint32_t *handles = (const uint32_t *)(uintptr_t)req->handles;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < req->count_handles; i++) {
      uint32_t h = handles[i];
      if (h > 0 && h < GHCI_SHIM_MAX_SYNCOBJS && ghci_shim_syncobjs[h].used) {
         ghci_shim_syncobjs[h].signaled = false;
         ghci_shim_syncobjs[h].point = 0;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);
   return 0;
}

static int
ghci_shim_syncobj_signal(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_array *req = arg;
   const uint32_t *handles = (const uint32_t *)(uintptr_t)req->handles;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < req->count_handles; i++) {
      uint32_t h = handles[i];
      if (h > 0 && h < GHCI_SHIM_MAX_SYNCOBJS && ghci_shim_syncobjs[h].used) {
         ghci_shim_syncobjs[h].signaled = true;
         if (ghci_shim_syncobjs[h].point == 0)
            ghci_shim_syncobjs[h].point = 1;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);
   return 0;
}

static int
ghci_shim_syncobj_timeline_signal(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_timeline_array *req = arg;
   const uint32_t *handles = (const uint32_t *)(uintptr_t)req->handles;
   const uint64_t *points = (const uint64_t *)(uintptr_t)req->points;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < req->count_handles; i++) {
      uint32_t h = handles[i];
      if (h > 0 && h < GHCI_SHIM_MAX_SYNCOBJS && ghci_shim_syncobjs[h].used) {
         ghci_shim_syncobjs[h].signaled = true;
         if (points[i] > ghci_shim_syncobjs[h].point)
            ghci_shim_syncobjs[h].point = points[i];
      }
   }
   mtx_unlock(&ghci_shim_state_lock);
   return 0;
}

static int
ghci_shim_syncobj_timeline_wait(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_timeline_wait *req = arg;
   const uint32_t *handles = (const uint32_t *)(uintptr_t)req->handles;
   const uint64_t *points = (const uint64_t *)(uintptr_t)req->points;

   if (!req->count_handles)
      return 0;

   bool wait_all = !!(req->flags & DRM_SYNCOBJ_WAIT_FLAGS_WAIT_ALL);
   bool ready = wait_all;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < req->count_handles; i++) {
      uint32_t h = handles[i];
      if (h == 0 || h >= GHCI_SHIM_MAX_SYNCOBJS ||
          !ghci_shim_syncobjs[h].used) {
         mtx_unlock(&ghci_shim_state_lock);
         return ghci_shim_fail(ENOENT);
      }
      bool sig = ghci_shim_syncobjs[h].point >= points[i] &&
                 (points[i] > 0 || ghci_shim_syncobjs[h].signaled);
      if (wait_all) {
         ready &= sig;
      } else if (sig) {
         ready = true;
         req->first_signaled = i;
         break;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);

   if (!ready)
      return ghci_shim_fail(ETIME);
   return 0;
}

static int
ghci_shim_syncobj_query(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_timeline_array *req = arg;
   const uint32_t *handles = (const uint32_t *)(uintptr_t)req->handles;
   uint64_t *points = (uint64_t *)(uintptr_t)req->points;

   mtx_lock(&ghci_shim_state_lock);
   for (uint32_t i = 0; i < req->count_handles; i++) {
      uint32_t h = handles[i];
      if (h == 0 || h >= GHCI_SHIM_MAX_SYNCOBJS ||
          !ghci_shim_syncobjs[h].used) {
         mtx_unlock(&ghci_shim_state_lock);
         return ghci_shim_fail(ENOENT);
      }
      points[i] = ghci_shim_syncobjs[h].point;
   }
   mtx_unlock(&ghci_shim_state_lock);
   return 0;
}

static int
ghci_shim_syncobj_transfer(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_transfer *req = arg;

   mtx_lock(&ghci_shim_state_lock);
   if (req->src_handle == 0 || req->src_handle >= GHCI_SHIM_MAX_SYNCOBJS ||
       !ghci_shim_syncobjs[req->src_handle].used ||
       req->dst_handle == 0 || req->dst_handle >= GHCI_SHIM_MAX_SYNCOBJS ||
       !ghci_shim_syncobjs[req->dst_handle].used) {
      mtx_unlock(&ghci_shim_state_lock);
      return ghci_shim_fail(ENOENT);
   }
   if (ghci_shim_syncobjs[req->src_handle].signaled) {
      ghci_shim_syncobjs[req->dst_handle].signaled = true;
      uint64_t pt = req->dst_point ? req->dst_point
                                   : ghci_shim_syncobjs[req->src_handle].point;
      if (pt > ghci_shim_syncobjs[req->dst_handle].point)
         ghci_shim_syncobjs[req->dst_handle].point = pt;
   }
   mtx_unlock(&ghci_shim_state_lock);
   return 0;
}

static int
ghci_shim_syncobj_handle_to_fd(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_handle *req = arg;
   int sync_fd = os_create_anonymous_file(0, "ghci-shim-sync");
   if (sync_fd < 0)
      return ghci_shim_fail(ENOMEM);
   req->fd = sync_fd;
   return 0;
}

static int
ghci_shim_syncobj_fd_to_handle(int fd, unsigned long request, void *arg)
{
   struct drm_syncobj_handle *req = arg;
   struct drm_syncobj_create c = {
      .flags = DRM_SYNCOBJ_CREATE_SIGNALED,
   };
   int ret = ghci_shim_syncobj_create(fd, DRM_IOCTL_SYNCOBJ_CREATE, &c);
   if (ret)
      return ret;
   req->handle = c.handle;
   return 0;
}

static int
ghci_shim_prime_handle_to_fd(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_prime_handle *req = arg;
   struct shim_bo *bo = drm_shim_bo_lookup(shim_fd, req->handle);
   if (!bo)
      return ghci_shim_fail(ENOENT);
   int dmabuf_fd = os_create_anonymous_file(bo->size, "ghci-shim-prime");
   drm_shim_bo_put(bo);
   if (dmabuf_fd < 0)
      return ghci_shim_fail(ENOMEM);
   req->fd = dmabuf_fd;
   return 0;
}

static int
ghci_shim_prime_fd_to_handle(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_prime_handle *req = arg;
   struct stat st;
   uint64_t size = 4096;
   if (fstat(req->fd, &st) == 0 && st.st_size > 0)
      size = align64((uint64_t)st.st_size, 4096);

   struct ghci_shim_bo *ghci_bo = calloc(1, sizeof(*ghci_bo));
   if (!ghci_bo)
      return ghci_shim_fail(ENOMEM);

   int ret = drm_shim_bo_init(&ghci_bo->base, size);
   if (ret) {
      free(ghci_bo);
      return ret;
   }
   mtx_lock(&ghci_shim_state_lock);
   ghci_bo->gpu_addr = ghci_shim_mmu ? 0 : ghci_shim_next_addr;
   if (!ghci_shim_mmu)
      ghci_shim_next_addr += align64(size, 4096);
   mtx_unlock(&ghci_shim_state_lock);

   req->handle = drm_shim_bo_get_handle(shim_fd, &ghci_bo->base);
   drm_shim_bo_put(&ghci_bo->base);
   return 0;
}

/* GHCI driver ioctls ---------------------------------------------------- */

static int
ghci_shim_answer(struct drm_ghci_dev_query *q, const void *data, uint32_t size)
{
   if (q->size)
      memcpy((void *)(uintptr_t)q->pointer, data, MIN2(q->size, size));
   q->size = size;
   return 0;
}

static int
ghci_shim_dev_query(int fd, unsigned long request, void *arg)
{
   struct drm_ghci_dev_query *q = arg;

   switch (q->type) {
   case DRM_GHCI_DEV_QUERY_INFO: {
      const struct drm_ghci_dev_info info = {
         .ghci_version = ghci_shim_v11
                            ? ((GHCI_VERSION_MAJOR << 16) | GHCI_VERSION_MINOR_1_1)
                            : ((GHCI_VERSION_MAJOR << 16) | GHCI_VERSION_MINOR_1_0),
         .boot_caps = GHCI_BOOT_CAP_CP |
                      (ghci_shim_mmu ? GHCI_BOOT_CAP_MMU : 0) |
                      (ghci_shim_vram ? (1u << 3) : 0),
         .device_caps = ghci_shim_caps[GHCI_CAPS_WORD_DEVICE_CAPS],
         .ext_cap_feature = ghci_shim_caps[GHCI_CAPS_WORD_EXT_CAP_FEATURE],
         .address_mode = ghci_shim_mmu ? DRM_GHCI_ADDRESS_MMU
                                       : DRM_GHCI_ADDRESS_FLAT,
         .protection = ghci_shim_mmu ? DRM_GHCI_PROTECTION_MMU
                                     : DRM_GHCI_PROTECTION_IOMMU,
         .pci_vendor = 0x10ee,
         .pci_device = 0x7024,
         .flags = (!ghci_shim_mmu || !ghci_shim_secondary_ring)
                     ? DRM_GHCI_DEV_INFO_INLINE_SUBMIT
                     : 0u,
         .caps_bytes = ghci_shim_caps_dwords * 4u,
         .gclk_hz = ghci_shim_caps[GHCI_CAPS_WORD_GCLK_HZ],
         .max_chunks = 64,
         .max_chunk_dwords = 1u << 20,
         .va_start = ghci_shim_mmu ? 0x100000ull : 0,
         .va_end = ghci_shim_mmu ? 0x80000000ull : 0,
         .local_base = ghci_shim_vram ? 0x80000000ull : 0,
         .local_size = ghci_shim_vram ? 0x10000000ull : 0,
         .host_limit = 0x80000000ull,
         .ext_cap_feature2 = ghci_shim_caps[GHCI_CAPS_WORD_EXT_CAP_FEATURE2],
         .caps_dwords = ghci_shim_caps_dwords,
         .fw_local_base = ghci_shim_vram ? 0x80000000ull : 0,
         .fw_local_size = ghci_shim_vram ? 0x01000000ull : 0,
         .timestamp_hz = ghci_shim_caps[GHCI_CAPS_WORD_TIMESTAMP_HZ],
      };
      return ghci_shim_answer(q, &info, sizeof(info));
   }
   case DRM_GHCI_DEV_QUERY_CAPS:
      return ghci_shim_answer(q, ghci_shim_caps, ghci_shim_caps_dwords * 4u);
   default:
      return ghci_shim_fail(EINVAL);
   }
}

static int
ghci_shim_bo_create(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_ghci_bo_create *create = arg;

   if (!create->size || (create->flags & ~DRM_GHCI_BO_FLAGS))
      return ghci_shim_fail(EINVAL);
   if ((create->flags & DRM_GHCI_BO_LOCAL) && !ghci_shim_vram)
      return ghci_shim_fail(ENODEV);

   struct ghci_shim_bo *bo = calloc(1, sizeof(*bo));
   if (!bo)
      return ghci_shim_fail(ENOMEM);
   uint64_t size = ALIGN_POT(create->size, 4096);
   drm_shim_bo_init(&bo->base, size);
   if (!ghci_shim_mmu) {
      mtx_lock(&ghci_shim_state_lock);
      if (create->flags & DRM_GHCI_BO_LOCAL) {
         if (ghci_shim_next_vram_addr + size > 0x90000000ull) {
            mtx_unlock(&ghci_shim_state_lock);
            drm_shim_bo_put(&bo->base);
            return ghci_shim_fail(ENOMEM);
         }
         bo->gpu_addr = ghci_shim_next_vram_addr;
         ghci_shim_next_vram_addr += size;
      } else {
         bo->gpu_addr = ghci_shim_next_addr;
         ghci_shim_next_addr += size;
      }
      mtx_unlock(&ghci_shim_state_lock);
   }
   bo->flags = create->flags;

   create->handle = drm_shim_bo_get_handle(shim_fd, &bo->base);
   create->gpu_addr = bo->gpu_addr;
   drm_shim_bo_put(&bo->base);
   return 0;
}

static int
ghci_shim_bo_mmap_offset(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_ghci_bo_mmap_offset *req = arg;
   struct shim_bo *bo = drm_shim_bo_lookup(shim_fd, req->handle);

   if (!bo)
      return ghci_shim_fail(ENOENT);
   struct ghci_shim_bo *gbo = (struct ghci_shim_bo *)bo;
   if (gbo->flags & (DRM_GHCI_BO_LOCAL | DRM_GHCI_BO_NO_MMAP)) {
      drm_shim_bo_put(bo);
      return ghci_shim_fail(EACCES);
   }
   req->offset = drm_shim_bo_get_mmap_offset(shim_fd, bo);
   drm_shim_bo_put(bo);
   return 0;
}

static int
ghci_shim_bo_info(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_ghci_bo_info *req = arg;
   struct shim_bo *bo = drm_shim_bo_lookup(shim_fd, req->handle);

   if (!bo)
      return ghci_shim_fail(ENOENT);
   req->size = bo->size;
   req->gpu_addr = ((struct ghci_shim_bo *)bo)->gpu_addr;
   req->flags = ((struct ghci_shim_bo *)bo)->flags;
   drm_shim_bo_put(bo);
   return 0;
}

static int
ghci_shim_bo_wait(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_ghci_bo_wait *req = arg;

   if (req->flags & ~DRM_GHCI_BO_WAIT_WRITE)
      return ghci_shim_fail(EINVAL);

   struct shim_bo *bo = drm_shim_bo_lookup(shim_fd, req->handle);
   if (!bo)
      return ghci_shim_fail(ENOENT);
   drm_shim_bo_put(bo);
   return 0;
}

static int
ghci_shim_vm_create(int fd, unsigned long request, void *arg)
{
   struct drm_ghci_vm_create *req = arg;

   uint32_t allowed = ghci_shim_v11 ? DRM_GHCI_VM_CREATE_PROTECTED : 0u;
   if (req->flags & ~allowed)
      return ghci_shim_fail(EINVAL);

   mtx_lock(&ghci_shim_state_lock);
   uint32_t vm_id = 0;
   for (uint32_t i = 1; i < GHCI_SHIM_MAX_VMS; i++) {
      if (!ghci_shim_vms[i]) {
         ghci_shim_vms[i] = true;
         vm_id = i;
         break;
      }
   }
   mtx_unlock(&ghci_shim_state_lock);

   if (!vm_id)
      return ghci_shim_fail(ENOSPC);

   req->vm_id = vm_id;
   return 0;
}

static int
ghci_shim_vm_destroy(int fd, unsigned long request, void *arg)
{
   struct drm_ghci_vm_destroy *req = arg;

   if (req->pad)
      return ghci_shim_fail(EINVAL);

   mtx_lock(&ghci_shim_state_lock);
   if (req->vm_id == 0 || req->vm_id >= GHCI_SHIM_MAX_VMS ||
       !ghci_shim_vms[req->vm_id]) {
      mtx_unlock(&ghci_shim_state_lock);
      return ghci_shim_fail(ENOENT);
   }
   ghci_shim_vms[req->vm_id] = false;
   mtx_unlock(&ghci_shim_state_lock);
   return 0;
}

static int
ghci_shim_vm_get_state(int fd, unsigned long request, void *arg)
{
   struct drm_ghci_vm_get_state *req = arg;

   mtx_lock(&ghci_shim_state_lock);
   bool valid = req->vm_id > 0 && req->vm_id < GHCI_SHIM_MAX_VMS &&
                ghci_shim_vms[req->vm_id];
   mtx_unlock(&ghci_shim_state_lock);

   if (!valid)
      return ghci_shim_fail(ENOENT);

   req->state = DRM_GHCI_VM_USABLE;
   return 0;
}

static int
ghci_shim_vm_bind(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_ghci_vm_bind *req = arg;

   if (!ghci_shim_mmu)
      return ghci_shim_fail(EOPNOTSUPP);
   if (req->flags & ~DRM_GHCI_VM_BIND_ASYNC)
      return ghci_shim_fail(EINVAL);

   mtx_lock(&ghci_shim_state_lock);
   bool valid = req->vm_id > 0 && req->vm_id < GHCI_SHIM_MAX_VMS &&
                ghci_shim_vms[req->vm_id];
   mtx_unlock(&ghci_shim_state_lock);
   if (!valid)
      return ghci_shim_fail(ENOENT);

   if (req->ops.count && req->ops.stride < sizeof(struct drm_ghci_vm_bind_op))
      return ghci_shim_fail(EINVAL);

   for (uint32_t i = 0; i < req->ops.count; i++) {
      const struct drm_ghci_vm_bind_op *op =
         (const struct drm_ghci_vm_bind_op *)((const uint8_t *)(uintptr_t)req->ops.array +
                                               i * req->ops.stride);
      if ((op->va & 4095) || (op->size & 4095) || !op->size)
         return ghci_shim_fail(EINVAL);
      if (op->op == DRM_GHCI_VM_BIND_OP_MAP) {
         if (op->bo_offset & 4095)
            return ghci_shim_fail(EINVAL);
         struct shim_bo *bo = drm_shim_bo_lookup(shim_fd, op->handle);
         if (!bo)
            return ghci_shim_fail(ENOENT);
         bool oob = op->bo_offset + op->size > bo->size;
         drm_shim_bo_put(bo);
         if (oob)
            return ghci_shim_fail(EINVAL);
      } else if (op->op != DRM_GHCI_VM_BIND_OP_UNMAP) {
         return ghci_shim_fail(EINVAL);
      }
   }

   if (req->out_syncs.count) {
      const struct drm_ghci_sync *out =
         (const struct drm_ghci_sync *)(uintptr_t)req->out_syncs.array;
      ghci_shim_signal_syncs(out, req->out_syncs.count);
   }

   return 0;
}

static bool
ghci_shim_flat_opcode_allowed(uint32_t hdr)
{
   uint32_t op = GHCI_HEADER_OPCODE(hdr);
   uint32_t dev_caps = ghci_shim_caps[GHCI_CAPS_WORD_DEVICE_CAPS];

   switch (op) {
   case 0x00u: /* CMD_NOP */
   case GHCI_CMD_BIND_PIPELINE:
   case GHCI_CMD_BIND_VERTEX_BUFFERS:
   case GHCI_CMD_BIND_INDEX_BUFFER:
   case GHCI_CMD_BIND_DESCRIPTOR_TABLE:
   case GHCI_CMD_SET_VIEWPORT:
   case GHCI_CMD_SET_SCISSOR:
   case GHCI_CMD_SET_DYNAMIC_STATE:
   case GHCI_CMD_DRAW:
   case GHCI_CMD_DRAW_INDEXED:
   case GHCI_CMD_BEGIN_RENDER_PASS:
   case GHCI_CMD_END_RENDER_PASS:
   case GHCI_CMD_LOAD_CONST:
   case GHCI_CMD_DISPATCH:
   case GHCI_CMD_BARRIER:
   case GHCI_CMD_BEGIN_QUERY:
   case GHCI_CMD_END_QUERY:
   case GHCI_CMD_WRITE_MEM:
      return true;
   case GHCI_CMD_DISPATCH_BASE:
      return ghci_shim_v11;
   case GHCI_CMD_BARRIER2:
      return ghci_shim_v11 &&
             !!(ghci_shim_caps[GHCI_CAPS_WORD_EXT_CAP_FEATURE2] &
                GHCI_CAP2_SYNC2);
   case GHCI_CMD_DRAW_INDIRECT:
   case GHCI_CMD_DISPATCH_INDIRECT:
      return !!(dev_caps & GHCI_DEV_CAP_INDIRECT_DRAW);
   case GHCI_CMD_DRAW_MESH_TASKS:
      return !!(dev_caps & GHCI_DEV_CAP_MESH_SHADER);
   case GHCI_CMD_COPY_BUFFER:
   case GHCI_CMD_COPY_IMAGE:
   case GHCI_CMD_BLIT:
   case GHCI_CMD_FILL_BUFFER:
   case GHCI_CMD_RESOLVE_IMAGE:
   case GHCI_CMD_COPY_BUFFER_TO_IMAGE:
   case GHCI_CMD_COPY_IMAGE_TO_BUFFER:
      /* CP firmware emulates these in SW when GHCI_DEV_CAP_BLT == 0. */
      return true;
   case GHCI_CMD_WRITE_TIMESTAMP:
      return !(GHCI_HEADER_FLAGS(hdr) & 1u);
   default:
      return false;
   }
}

static int
ghci_shim_submit(int fd, unsigned long request, void *arg)
{
   struct shim_fd *shim_fd = drm_shim_fd_lookup(fd);
   struct drm_ghci_submit *req = arg;

   if (req->flags)
      return ghci_shim_fail(EINVAL);

   mtx_lock(&ghci_shim_state_lock);
   bool valid = req->vm_id > 0 && req->vm_id < GHCI_SHIM_MAX_VMS &&
                ghci_shim_vms[req->vm_id];
   mtx_unlock(&ghci_shim_state_lock);
   if (!valid)
      return ghci_shim_fail(ENOENT);

   if (req->chunks.count &&
       req->chunks.stride < sizeof(struct drm_ghci_submit_chunk))
      return ghci_shim_fail(EINVAL);
   if (req->bos.count && req->bos.stride < sizeof(struct drm_ghci_submit_bo))
      return ghci_shim_fail(EINVAL);

   for (uint32_t i = 0; i < req->chunks.count; i++) {
      const struct drm_ghci_submit_chunk *ch =
         (const struct drm_ghci_submit_chunk *)((const uint8_t *)(uintptr_t)req->chunks.array +
                                                i * req->chunks.stride);
      if (ch->flags || !ch->dwords)
         return ghci_shim_fail(EINVAL);

      if (ghci_shim_mmu && ghci_shim_secondary_ring) {
         if ((ch->addr & 63) || ch->addr < 0x100000ull ||
             ch->addr + (uint64_t)ch->dwords * 4 > 0x80000000ull)
            return ghci_shim_fail(EINVAL);
      } else {
         const uint32_t *pkts = (const uint32_t *)(uintptr_t)ch->addr;
         if (!pkts)
            return ghci_shim_fail(EFAULT);
         uint32_t pos = 0;
         while (pos < ch->dwords) {
            uint32_t hdr = pkts[pos];
            uint32_t len = GHCI_HEADER_DWORDS(hdr);
            if (!len || len > ch->dwords - pos)
               return ghci_shim_fail(EINVAL);
            if (!ghci_shim_flat_opcode_allowed(hdr))
               return ghci_shim_fail(EPERM);
            pos += len;
         }
      }
   }

   for (uint32_t i = 0; i < req->bos.count; i++) {
      const struct drm_ghci_submit_bo *bo_ref =
         (const struct drm_ghci_submit_bo *)((const uint8_t *)(uintptr_t)req->bos.array +
                                             i * req->bos.stride);
      if (bo_ref->flags & ~(DRM_GHCI_SUBMIT_BO_READ | DRM_GHCI_SUBMIT_BO_WRITE))
         return ghci_shim_fail(EINVAL);
      struct shim_bo *bo = drm_shim_bo_lookup(shim_fd, bo_ref->handle);
      if (!bo)
         return ghci_shim_fail(ENOENT);
      drm_shim_bo_put(bo);
   }

   if (req->out_syncs.count) {
      const struct drm_ghci_sync *out =
         (const struct drm_ghci_sync *)(uintptr_t)req->out_syncs.array;
      ghci_shim_signal_syncs(out, req->out_syncs.count);
   }

   return 0;
}

static ioctl_fn_t ghci_shim_ioctls[] = {
   [DRM_GHCI_DEV_QUERY] = ghci_shim_dev_query,
   [DRM_GHCI_BO_CREATE] = ghci_shim_bo_create,
   [DRM_GHCI_BO_MMAP_OFFSET] = ghci_shim_bo_mmap_offset,
   [DRM_GHCI_BO_INFO] = ghci_shim_bo_info,
   [DRM_GHCI_VM_CREATE] = ghci_shim_vm_create,
   [DRM_GHCI_VM_DESTROY] = ghci_shim_vm_destroy,
   [DRM_GHCI_VM_BIND] = ghci_shim_vm_bind,
   [DRM_GHCI_SUBMIT] = ghci_shim_submit,
   [DRM_GHCI_VM_GET_STATE] = ghci_shim_vm_get_state,
   [DRM_GHCI_BO_WAIT] = ghci_shim_bo_wait,
};

void
drm_shim_driver_init(void)
{
   mtx_init(&ghci_shim_state_lock, mtx_plain);
   ghci_shim_load_caps();

   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_CREATE)] = ghci_shim_syncobj_create;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_DESTROY)] = ghci_shim_syncobj_destroy;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_HANDLE_TO_FD)] =
      ghci_shim_syncobj_handle_to_fd;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_FD_TO_HANDLE)] =
      ghci_shim_syncobj_fd_to_handle;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_WAIT)] = ghci_shim_syncobj_wait;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_TRANSFER)] = ghci_shim_syncobj_transfer;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_RESET)] = ghci_shim_syncobj_reset;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_SIGNAL)] = ghci_shim_syncobj_signal;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_TIMELINE_SIGNAL)] =
      ghci_shim_syncobj_timeline_signal;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_TIMELINE_WAIT)] =
      ghci_shim_syncobj_timeline_wait;
   core_ioctls[_IOC_NR(DRM_IOCTL_SYNCOBJ_QUERY)] = ghci_shim_syncobj_query;
   core_ioctls[_IOC_NR(DRM_IOCTL_PRIME_HANDLE_TO_FD)] =
      ghci_shim_prime_handle_to_fd;
   core_ioctls[_IOC_NR(DRM_IOCTL_PRIME_FD_TO_HANDLE)] =
      ghci_shim_prime_fd_to_handle;

   shim_device.driver_name = DRM_GHCI_DRIVER_NAME;
   shim_device.driver_ioctls = ghci_shim_ioctls;
   shim_device.driver_ioctl_count = ARRAY_SIZE(ghci_shim_ioctls);
   shim_device.version_major = 1;
   shim_device.version_minor = 0;

   /* The KC705 board's PCIe IDs (boards/kc705). */
   drm_shim_pci_device_setup(0x10ee, 0x7024, "0000:01:00.0",
                             DRM_GHCI_DRIVER_NAME);
}
