/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_private.h: the objects of the GHCI Vulkan driver.  The driver
 * sits on Mesa's common Vulkan runtime (src/vulkan/runtime); the GHCI part
 * is the device description from the kernel (common/ghci_dev.h), the
 * memory, the command recording into GHCI packets and the GSI1 compiler.
 */

#ifndef GHCIVK_PRIVATE_H
#define GHCIVK_PRIVATE_H

#include <sys/types.h>

#include "c11/threads.h"
#include "util/list.h"
#include "util/simple_mtx.h"
#include "util/u_dynarray.h"
#include "util/vma.h"

#include "ghci_dev.h"
#include "ghcivk_entrypoints.h"
#include "gsi1.h"

#include "vk_alloc.h"
#include "vk_buffer.h"
#include "vk_command_buffer.h"
#include "vk_command_pool.h"
#include "vk_descriptor_set_layout.h"
#include "vk_device.h"
#include "vk_device_memory.h"
#include "vk_graphics_state.h"
#include "vk_image.h"
#include "vk_instance.h"
#include "vk_log.h"
#include "vk_physical_device.h"
#include "vk_pipeline_layout.h"
#include "vk_queue.h"
#include "vk_sampler.h"
#include "vk_sync.h"
#include "wsi_common.h"

#define GHCIVK_DRIVER_NAME "ghci"
#define GHCIVK_MAX_SETS    4u
#define GHCIVK_MAX_HW_TEX  16u
#define GHCIVK_MAX_HW_SAMP 16u
#define GHCIVK_MAX_PUSH_BYTES 128u
#define GHCIVK_MAX_DYN_OFFSETS 16u
/* Constant bank offset for GHCI 1.0 vkCmdDispatchBase {bx,by,bz} (c[56..58], M-14). */
#define GHCIVK_DISPATCH_BASE_BYTES \
   (GHCIVK_MAX_PUSH_BYTES + GHCIVK_MAX_SETS * 8u + GHCIVK_MAX_DYN_OFFSETS * 4u)

struct ghcivk_instance {
   struct vk_instance vk;
};

VK_DEFINE_HANDLE_CASTS(ghcivk_instance, vk.base, VkInstance,
                       VK_OBJECT_TYPE_INSTANCE)

struct ghcivk_physical_device {
   struct vk_physical_device vk;

   /* The render node, open for the life of the physical device. */
   struct ghci_dev dev;
   dev_t render_dev;
   bool has_primary;
   dev_t primary_dev;

   VkMemoryHeap heaps[2];
   VkMemoryType types[2];
   uint32_t memory_heap_count;
   uint32_t memory_type_count;

   struct vk_sync_type syncobj_type;
   const struct vk_sync_type *sync_types[2];

   struct wsi_device wsi_device;
};

VK_DEFINE_HANDLE_CASTS(ghcivk_physical_device, vk.base, VkPhysicalDevice,
                       VK_OBJECT_TYPE_PHYSICAL_DEVICE)

VkResult ghcivk_physical_device_try_create(struct vk_instance *vk_instance,
                                           struct _drmDevice *drm_device,
                                           struct vk_physical_device **out);
void ghcivk_physical_device_destroy(struct vk_physical_device *vk_pdev);

/* ghcivk_wsi.c */
VkResult ghcivk_wsi_init(struct ghcivk_physical_device *pdev);
void ghcivk_wsi_finish(struct ghcivk_physical_device *pdev);

/* ghcivk_formats.c */
uint32_t
ghcivk_vk_to_ghci_format(VkFormat format);
VkFormatFeatureFlags2
ghcivk_format_features(const struct ghcivk_physical_device *pdev,
                       VkFormat format, VkImageTiling tiling);
VkFormatFeatureFlags2
ghcivk_buffer_format_features(const struct ghcivk_physical_device *pdev,
                              VkFormat format);

struct ghcivk_priv_bo {
   struct ghci_bo bo;
   uint64_t gpu_va;
};

struct ghcivk_queue {
   struct vk_queue vk;
};

struct ghcivk_bo_handle_ref {
   uint32_t handle;
   uint32_t refcount;
};

struct ghcivk_device {
   struct vk_device vk;
   struct ghcivk_queue queue;
   uint32_t vm_id;

   bool is_mmu;
   bool use_secondary_ring;
   simple_mtx_t va_lock;
   struct util_vma_heap va_heap;

   /* Per-device GEM handle refcount table for dma-buf / PRIME imports (M-18). */
   simple_mtx_t bo_handle_lock;
   struct util_dynarray bo_handles; /* struct ghcivk_bo_handle_ref */

   /* Monotonic generation incremented when pipeline code BOs are created (M-09). */
   uint64_t pipeline_gen;

   /* Zeroed 4 KiB buffer used for null descriptors (VK_EXT_robustness2). */
   struct ghcivk_priv_bo null_bo;

   /* Progress timeline syncobj for backpressure-aware -EAGAIN submit waits. */
   uint32_t progress_syncobj;
   uint64_t progress_seq;
};

struct ghcivk_event {
   struct vk_object_base base;
   struct ghcivk_priv_bo bo;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_event, base, VkEvent,
                               VK_OBJECT_TYPE_EVENT)

VK_DEFINE_HANDLE_CASTS(ghcivk_device, vk.base, VkDevice, VK_OBJECT_TYPE_DEVICE)

static inline struct ghcivk_physical_device *
ghcivk_device_physical(struct ghcivk_device *device)
{
   return container_of(device->vk.physical, struct ghcivk_physical_device, vk);
}

/* ghcivk_memory.c */
VkResult ghcivk_priv_bo_create(struct ghcivk_device *device, uint64_t size,
                               uint32_t bo_flags, uint32_t vm_flags,
                               bool map, struct ghcivk_priv_bo *out);
void ghcivk_priv_bo_destroy(struct ghcivk_device *device,
                            struct ghcivk_priv_bo *bo);
void ghcivk_bo_handle_ref(struct ghcivk_device *device, uint32_t handle);
bool ghcivk_bo_handle_unref(struct ghcivk_device *device, uint32_t handle);

struct ghcivk_device_memory {
   struct vk_device_memory vk;
   struct ghci_bo bo;
   uint64_t gpu_va;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_device_memory, vk.base, VkDeviceMemory,
                               VK_OBJECT_TYPE_DEVICE_MEMORY)

/* ghcivk_image.c */
struct ghcivk_image_level {
   uint64_t offset;      /* from the start of the layer */
   uint32_t row_pitch;   /* bytes; for tiled images, of one row of tiles */
   uint64_t slice_size;  /* bytes of one depth slice of the level */
};

struct ghcivk_image {
   struct vk_image vk;
   bool tiled;
   uint64_t layer_stride;
   uint64_t size;
   uint32_t plane_offsets[3];
   uint32_t plane_pitches[3];
   struct ghcivk_image_level levels[15];

   struct ghcivk_device_memory *mem;
   uint64_t offset;
   uint64_t gpu_va;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_image, vk.base, VkImage,
                               VK_OBJECT_TYPE_IMAGE)

struct ghcivk_image_view {
   struct vk_image_view vk;
   struct ghcivk_image *image;
   GhciTextureDescriptor tex_desc;
   uint64_t att_va;
   uint32_t att_row_pitch;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_image_view, vk.base, VkImageView,
                               VK_OBJECT_TYPE_IMAGE_VIEW)

struct ghcivk_buffer {
   struct vk_buffer vk;
   struct ghcivk_device_memory *mem;
   uint64_t offset;
   uint64_t gpu_va;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_buffer, vk.base, VkBuffer,
                               VK_OBJECT_TYPE_BUFFER)

struct ghcivk_buffer_view {
   struct vk_object_base base;
   struct ghcivk_buffer *buffer;
   VkFormat format;
   uint64_t offset;
   uint64_t range;
   GhciTextureDescriptor tex_desc;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_buffer_view, base, VkBufferView,
                               VK_OBJECT_TYPE_BUFFER_VIEW)

/* ghcivk_sampler.c */
struct ghcivk_sampler {
   struct vk_sampler vk;
   GhciSamplerDescriptor desc;
   bool has_custom_border;
   VkClearColorValue border_color;
   struct vk_ycbcr_conversion *ycbcr;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_sampler, vk.base, VkSampler,
                               VK_OBJECT_TYPE_SAMPLER)

/* ghcivk_descriptor_set.c */
struct ghcivk_descriptor_binding {
   uint32_t binding;
   VkDescriptorType type;
   uint32_t descriptor_count;
   VkShaderStageFlags stage_flags;
   uint32_t offset_bytes;
   uint32_t inline_offset_bytes;
   uint32_t slot_bo_base;        /* Index into set->slot_bos[] (M-16) */
   int32_t dynamic_offset_index;
   struct ghcivk_sampler **immutable_samplers;
};

struct ghcivk_descriptor_set_layout {
   struct vk_descriptor_set_layout vk;
   uint32_t binding_count;
   uint32_t buffer_table_size;
   uint32_t inline_data_size;
   uint32_t dynamic_offset_count;
   uint32_t total_slot_bos;      /* Total descriptor slots across bindings (M-16) */
   struct ghcivk_descriptor_binding *bindings;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_descriptor_set_layout, vk.base,
                               VkDescriptorSetLayout,
                               VK_OBJECT_TYPE_DESCRIPTOR_SET_LAYOUT)

struct ghcivk_desc_image_entry {
   const struct ghcivk_image_view *view;
   const struct ghcivk_sampler *sampler;
   const struct ghcivk_buffer_view *buf_view;
};

struct ghcivk_bo_ref_slot {
   uint32_t handle;
   uint32_t flags;
};

struct ghcivk_descriptor_set {
   struct vk_object_base base;
   struct ghcivk_descriptor_pool *pool;
   struct list_head pool_link;
   struct ghcivk_descriptor_set_layout *layout;

   uint64_t pool_offset;         /* Offset in pool->bo for VMA free (M-17) */
   uint64_t table_va;
   void *table_cpu;
   uint32_t table_size;

   uint32_t slot_bo_count;
   struct ghcivk_bo_ref_slot *slot_bos;

   uint32_t bo_ref_count;
   struct ghcivk_bo_ref_slot *bo_refs;

   uint32_t image_entry_count;
   struct ghcivk_desc_image_entry *image_entries;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_descriptor_set, base, VkDescriptorSet,
                               VK_OBJECT_TYPE_DESCRIPTOR_SET)

struct ghcivk_descriptor_pool {
   struct vk_object_base base;
   struct ghcivk_priv_bo bo;
   struct util_vma_heap heap;    /* Reclaims freed descriptor sets (M-17) */
   uint64_t size;
   struct list_head sets;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_descriptor_pool, base, VkDescriptorPool,
                               VK_OBJECT_TYPE_DESCRIPTOR_POOL)

const struct ghcivk_descriptor_binding *
ghcivk_descriptor_set_layout_find(const struct ghcivk_descriptor_set_layout *l,
                                  uint32_t binding);

/* ghcivk_pipeline.c */
struct ghcivk_tex_slot_map {
   uint8_t set;
   uint32_t binding;
   uint32_t array_idx;
};

struct ghcivk_pipeline {
   struct vk_object_base base;
   VkPipelineBindPoint bind_point;

   struct ghcivk_priv_bo bo;
   uint64_t pso_va;
   GhciPipelineState pso;

   /* Graphics pipeline state for dynamic/command emission */
   BITSET_DECLARE(dynamic, MESA_VK_DYNAMIC_GRAPHICS_STATE_ENUM_MAX);
   VkPrimitiveTopology topology;
   bool is_triangle_fan;
   struct vk_viewport_state vp;
   struct vk_rasterization_state rs;
   struct vk_depth_stencil_state ds;
   struct vk_color_blend_state cb;
   uint16_t vi_strides[16];

   /* Texture & sampler slot mappings (HW Set 0 & Set 1) */
   uint32_t tex_count;
   struct ghcivk_tex_slot_map tex_slots[GHCIVK_MAX_HW_TEX];
   uint32_t samp_count;
   struct ghcivk_tex_slot_map samp_slots[GHCIVK_MAX_HW_SAMP];

   /* Dynamic offset base per descriptor set from pipeline layout */
   uint32_t dynamic_offset_base[GHCIVK_MAX_SETS];
};

uint32_t
ghcivk_encode_blend_attachment(const struct vk_color_blend_attachment_state *a);

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_pipeline, base, VkPipeline,
                               VK_OBJECT_TYPE_PIPELINE)

/* ghcivk_query_pool.c */
struct ghcivk_query_pool {
   struct vk_object_base base;
   VkQueryType type;
   uint32_t query_count;
   uint32_t stride_bytes;
   struct ghcivk_priv_bo bo;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_query_pool, base, VkQueryPool,
                               VK_OBJECT_TYPE_QUERY_POOL)

/* ghcivk_cmd_buffer.c */
struct ghcivk_cmd_chunk {
   uint32_t *cpu;
   uint64_t gpu_va;
   uint32_t dwords;
   uint32_t cap_dwords;
   bool ends_in_render_pass;
   bool ends_in_query;
};

struct ghcivk_cmd_upload_bo {
   struct list_head link;
   struct ghcivk_priv_bo bo;
   uint64_t used;
};

struct ghcivk_cmd_pool {
   struct vk_command_pool vk;
};

VK_DEFINE_NONDISP_HANDLE_CASTS(ghcivk_cmd_pool, vk.base, VkCommandPool,
                               VK_OBJECT_TYPE_COMMAND_POOL)

struct ghcivk_cmd_bind_state {
   struct ghcivk_pipeline *pipeline;
   struct ghcivk_descriptor_set *sets[GHCIVK_MAX_SETS];
   uint32_t dynamic_offsets[GHCIVK_MAX_SETS][GHCIVK_MAX_DYN_OFFSETS];
   uint32_t dynamic_offset_count[GHCIVK_MAX_SETS];
   bool desc_dirty;
};

struct ghcivk_sec_clear {
   uint32_t chunk_idx;
   VkClearAttachment att;
   VkClearRect rect;
};

struct ghcivk_cmd_buffer {
   struct vk_command_buffer vk;

   struct util_dynarray chunks; /* struct ghcivk_cmd_chunk */
   struct util_dynarray bos;    /* struct drm_ghci_submit_bo */
   struct util_dynarray sec_clears; /* struct ghcivk_sec_clear */
   struct list_head upload_bos; /* struct ghcivk_cmd_upload_bo */
   uint8_t last_bind_point; /* 0 = none, 1 = gfx, 2 = compute */
   bool seal_chunk;
   bool needs_icache_inval; /* M-09: emit INVAL_ICACHE before first draw/dispatch */
   bool needs_l1d_inval;    /* M-09: emit INVAL_L1_DATA (+L2 on UMA) before work */
   bool has_active_query;   /* M-06: preserve begin flags for CMD_END_QUERY */
   uint32_t active_query_flags;
   uint32_t active_query_type;
   bool disp_base_loaded;   /* M-14: GHCI 1.0 dispatch base constant bank initialized */
   bool disp_base_nonzero;  /* M-14: GHCI 1.0 dispatch base constant bank state */
   bool rp_skipped;         /* M-22: zero render area skipped cleanly */
   bool reemit_gfx_pso;     /* M-35: re-bind graphics PSO after chunk split */
   bool reemit_cs_pso;      /* M-35: re-bind compute PSO after chunk split */
   bool reemit_vb_ib;       /* M-35: re-bind VB/IB after chunk split */
   bool has_prev_gfx_pipeline;
   BITSET_DECLARE(prev_gfx_dynamic, MESA_VK_DYNAMIC_GRAPHICS_STATE_ENUM_MAX);

   struct ghcivk_cmd_bind_state gfx;
   struct ghcivk_cmd_bind_state compute;

   uint8_t push_constants[GHCIVK_MAX_PUSH_BYTES];
   bool push_dirty;

   struct vk_vertex_input_state vi_state;

   bool in_render_pass;
   struct {
      uint32_t width;
      uint32_t height;
      uint16_t off_x;
      uint16_t off_y;
      uint16_t ext_w;
      uint16_t ext_h;
      uint16_t layers;
      uint32_t view_mask;
      uint32_t color_count;
      uint64_t color_va[8];
      uint64_t color_layer_stride[8];
      uint32_t color_pitch[8];
      VkFormat color_fmt[8];
      bool color_tiled[8];
      uint8_t color_samples[8];
      uint64_t ds_va;
      uint64_t ds_layer_stride;
      uint32_t ds_pitch;
      VkFormat ds_fmt;
      bool ds_tiled;
      uint8_t ds_samples;
      uint32_t color_flags[8];
      uint32_t ds_flags;
      bool has_ds_resolve;
      void *current_rp_cpu;
      GhciRenderPassDesc saved_desc;
      GhciRenderPassDescExt saved_ext;
      struct {
         uint64_t src_va;
         uint64_t dst_va;
         uint64_t src_layer_stride;
         uint64_t dst_layer_stride;
         uint32_t src_pitch;
         uint32_t dst_pitch;
         uint8_t fmt;
         uint8_t samples;
         uint8_t mode;
      } resolves[8];
      uint32_t resolve_count;
   } rp;
   struct {
      uint64_t va;
      uint32_t size;
      uint32_t stride;         /* N-M5: explicit stride from vkCmdBindVertexBuffers2 */
      bool needs_pso_stride;
      bool concrete_stride;
   } vb_state[16];
   struct {
      uint64_t va;
      uint32_t size;
      uint8_t index_type;
      struct ghcivk_device_memory *mem;
      uint64_t mem_offset;
      const uint8_t *cpu_ptr;
   } index_buf;
};

VK_DEFINE_HANDLE_CASTS(ghcivk_cmd_buffer, vk.base, VkCommandBuffer,
                       VK_OBJECT_TYPE_COMMAND_BUFFER)

extern const struct vk_command_buffer_ops ghcivk_cmd_buffer_ops;

void ghcivk_cmd_buffer_add_bo(struct ghcivk_cmd_buffer *cmd, uint32_t handle,
                              uint32_t flags);

#endif /* GHCIVK_PRIVATE_H */
