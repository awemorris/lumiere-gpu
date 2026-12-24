/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_physical_device.c: a GHCI GPU found through its DRM render node.
 * The features, limits and memory come from the capability block that the
 * kernel read with CMD_QUERY_CAPS (ghci.md 3.2) and from the limits table
 * of ghci.md 8.6.
 */

#include "ghcivk_private.h"

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>
#include <xf86drm.h>

#include "git_sha1.h"
#include "util/mesa-blake3.h"
#include "util/os_misc.h"
#include "vk_drm_syncobj.h"
#include "vk_util.h"

static bool
ghcivk_has_gfx(const struct ghci_dev *dev)
{
   /* M-31: Read authoritative lowest-word unit counts (NUM_SU & MAX_MRT,
    * spec §3.2.5) instead of mirrored FMT_LIMITS[3:0]. */
   uint32_t dev_caps = ghci_dev_caps(dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t ext_feat = ghci_dev_caps(dev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
   return GHCI_DEV_CAP_NUM_SU(dev_caps) > 0u &&
          GHCI_EXT_FEAT_MAX_MRT(ext_feat) > 0u;
}

static bool
ghcivk_has_bda(const struct ghci_dev *dev)
{
   /* GSI1 currently emits 32-bit global addresses (C-05):
    * - In MMU mode, device->va_heap is clamped to [va_start, min(va_end, 4 GiB)),
    *   so every GPU VA fits in 32 bits.
    * - In flat mode, BDA is safe only when all flat-reachable memory fits < 4 GiB. */
   if (dev->info.address_mode == DRM_GHCI_ADDRESS_MMU)
      return true;
   if (dev->info.local_size != 0) {
      if (dev->info.local_base > (1ULL << 32) ||
          dev->info.local_size > (1ULL << 32) - dev->info.local_base)
         return false;
   }
   return dev->info.va_end <= (1ULL << 32);
}

static void
ghcivk_get_extensions(const struct ghcivk_physical_device *pdev,
                      struct vk_device_extension_table *ext)
{
   const struct ghci_dev *dev = &pdev->dev;
   uint32_t device_caps = ghci_dev_caps(dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t cap2 = ghci_dev_cap2(dev);
   bool has_gfx = ghcivk_has_gfx(dev);
   bool is_v11 = ghci_dev_is_v11(dev);
   bool has_bda = ghcivk_has_bda(dev);

   *ext = (struct vk_device_extension_table) {
      .KHR_16bit_storage = (cap2 & GHCI_CAP2_STORAGE_16BIT) != 0,
      .KHR_8bit_storage = (cap2 & GHCI_CAP2_STORAGE_8BIT) != 0,
      .KHR_bind_memory2 = true,
      .KHR_buffer_device_address = has_bda,
      .KHR_copy_commands2 = true,
      .KHR_create_renderpass2 = has_gfx,
      .KHR_dedicated_allocation = true,
      /* M-12: Depth/stencil resolve requires GHCI 1.1 hardware resolve desc. */
      .KHR_depth_stencil_resolve = has_gfx && is_v11,
      .KHR_descriptor_update_template = true,
      .KHR_device_group = true,
      .KHR_draw_indirect_count =
         has_gfx && ((cap2 & GHCI_CAP2_DRAW_INDIRECT_COUNT) != 0),
      .KHR_dynamic_rendering = has_gfx,
      .KHR_external_fence = true,
      .KHR_external_fence_fd = true,
      .KHR_external_memory = true,
      .KHR_external_memory_fd = true,
      .KHR_external_semaphore = true,
      .KHR_external_semaphore_fd = true,
      .KHR_format_feature_flags2 = true,
      .KHR_get_memory_requirements2 = true,
      .KHR_image_format_list = true,
      .KHR_imageless_framebuffer = has_gfx,
      .KHR_maintenance1 = true,
      .KHR_maintenance2 = true,
      .KHR_maintenance3 = true,
      .KHR_maintenance4 = true,
      .KHR_maintenance5 = true,
      .KHR_multiview = has_gfx && ((cap2 & GHCI_CAP2_MULTIVIEW) != 0),
      .KHR_sampler_mirror_clamp_to_edge =
         (cap2 & GHCI_CAP2_MIRROR_CLAMP_TO_EDGE) != 0,
      .KHR_sampler_ycbcr_conversion = (cap2 & GHCI_CAP2_SAMPLER_YCBCR) != 0,
      .KHR_separate_depth_stencil_layouts =
         has_gfx && ((cap2 & GHCI_CAP2_SEPARATE_DS_LAYOUTS) != 0),
      /* C-17: Do not advertise int64 atomics until compiler implements them (U-06). */
      .KHR_shader_atomic_int64 = false,
      .KHR_shader_float16_int8 =
         ((device_caps & GHCI_DEV_CAP_FP16) != 0) ||
         ((cap2 & GHCI_CAP2_SHADER_INT8) != 0),
      .KHR_shader_integer_dot_product = true,
      .KHR_shader_subgroup_extended_types = true,
      .KHR_shader_terminate_invocation =
         (cap2 & GHCI_CAP2_SHADER_TERMINATE_INVOCATION) != 0,
      .KHR_spirv_1_4 = true,
      .KHR_swapchain = true,
      .KHR_swapchain_mutable_format = true,
      .KHR_synchronization2 = true,
      .KHR_timeline_semaphore = true,
      .KHR_uniform_buffer_standard_layout = true,
      .KHR_vulkan_memory_model = true,
      .KHR_zero_initialize_workgroup_memory = true,
      .EXT_custom_border_color = true,
      .EXT_extended_dynamic_state = has_gfx && is_v11,
      .EXT_extended_dynamic_state2 = has_gfx && is_v11,
      .EXT_external_memory_dma_buf = true,
      .EXT_host_query_reset = true,
      .EXT_inline_uniform_block = true,
      .EXT_physical_device_drm = true,
      .EXT_pipeline_creation_cache_control = true,
      .EXT_private_data = true,
      .EXT_robustness2 = true,
      .EXT_sampler_filter_minmax = (cap2 & GHCI_CAP2_SAMPLER_MINMAX) != 0,
      .EXT_scalar_block_layout = true,
      .EXT_shader_demote_to_helper_invocation =
         (cap2 & GHCI_CAP2_SHADER_DEMOTE_HELPER) != 0,
      .EXT_subgroup_size_control =
         (cap2 & GHCI_CAP2_SUBGROUP_SIZE_CONTROL) != 0,
      .EXT_texel_buffer_alignment = is_v11,
      .EXT_texture_compression_astc_hdr = (cap2 & GHCI_CAP2_ASTC_HDR) != 0,
   };
}

static void
ghcivk_get_features(const struct ghcivk_physical_device *pdev,
                    struct vk_features *features)
{
   const struct ghci_dev *dev = &pdev->dev;
   uint32_t device_caps = ghci_dev_caps(dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t ext_feat = ghci_dev_caps(dev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
   uint32_t ext_fmt = ghci_dev_caps(dev, GHCI_CAPS_WORD_EXT_CAP_FMT0);
   uint32_t fmt_limits = ghci_dev_caps(dev, GHCI_CAPS_WORD_FMT_LIMITS);
   uint32_t cap2 = ghci_dev_cap2(dev);
   bool has_gfx = ghcivk_has_gfx(dev);
   bool is_v11 = ghci_dev_is_v11(dev);
   uint32_t max_viewports =
      is_v11 ? GHCI_FMT_LIMITS_MAX_VIEWPORTS(fmt_limits) : 1u;

   *features = (struct vk_features) {
      /* Required by Vulkan 1.0; the compiler bounds every buffer access by
       * its descriptor's size. */
      .robustBufferAccess = true,
      .fullDrawIndexUint32 = has_gfx,
      .independentBlend = has_gfx && ((ext_feat & GHCI_EXT_FEAT_MRT_BLEND) != 0),
      /* C-17: Disable sampleRateShading until SampleID/SamplePosition are lowered (U-06). */
      .sampleRateShading = false,
      .dualSrcBlend = has_gfx && ((device_caps & GHCI_DEV_CAP_DUAL_SOURCE) != 0),
      .logicOp = has_gfx && ((ext_feat & GHCI_EXT_FEAT_LOGIC_OP) != 0),
      .multiDrawIndirect = has_gfx && ((device_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0),
      .drawIndirectFirstInstance =
         has_gfx && ((device_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0),
      .depthClamp = has_gfx,
      .depthBiasClamp = has_gfx,
      .fillModeNonSolid = has_gfx,
      .depthBounds = has_gfx && is_v11 && ((cap2 & GHCI_CAP2_DEPTH_BOUNDS) != 0),
      .wideLines = has_gfx,
      .multiViewport = has_gfx && is_v11 && max_viewports > 1u,
      .occlusionQueryPrecise = has_gfx,
      .vertexPipelineStoresAndAtomics = has_gfx,
      .fragmentStoresAndAtomics = has_gfx,
      .shaderUniformBufferArrayDynamicIndexing = true,
      .shaderStorageBufferArrayDynamicIndexing = true,
      .textureCompressionBC = (ext_fmt & 0x7fu) == 0x7fu,
      .textureCompressionETC2 = (ext_fmt & (1u << 7)) != 0,
      .textureCompressionASTC_LDR = (ext_fmt & GHCI_EXT_FMT_ASTC) != 0,

      /* Vulkan 1.1 */
      .storageBuffer16BitAccess = (cap2 & GHCI_CAP2_STORAGE_16BIT) != 0,
      .uniformAndStorageBuffer16BitAccess =
         (cap2 & GHCI_CAP2_STORAGE_16BIT) != 0,
      .multiview = has_gfx && ((cap2 & GHCI_CAP2_MULTIVIEW) != 0),
      /* M-20: Do not advertise protectedMemory until protected queues & memory type exist (U-06). */
      .protectedMemory = false,
      .samplerYcbcrConversion = (cap2 & GHCI_CAP2_SAMPLER_YCBCR) != 0,

      /* Vulkan 1.2 */
      .samplerMirrorClampToEdge = (cap2 & GHCI_CAP2_MIRROR_CLAMP_TO_EDGE) != 0,
      .drawIndirectCount =
         has_gfx && ((cap2 & GHCI_CAP2_DRAW_INDIRECT_COUNT) != 0),
      .storageBuffer8BitAccess = (cap2 & GHCI_CAP2_STORAGE_8BIT) != 0,
      .uniformAndStorageBuffer8BitAccess = (cap2 & GHCI_CAP2_STORAGE_8BIT) != 0,
      .shaderBufferInt64Atomics = false,
      .shaderSharedInt64Atomics = false,
      .shaderFloat16 = (device_caps & GHCI_DEV_CAP_FP16) != 0,
      .shaderInt8 = (cap2 & GHCI_CAP2_SHADER_INT8) != 0,
      .samplerFilterMinmax = (cap2 & GHCI_CAP2_SAMPLER_MINMAX) != 0,
      .scalarBlockLayout = true,
      .imagelessFramebuffer = has_gfx,
      .uniformBufferStandardLayout = true,
      .shaderSubgroupExtendedTypes = true,
      .separateDepthStencilLayouts =
         has_gfx && ((cap2 & GHCI_CAP2_SEPARATE_DS_LAYOUTS) != 0),
      .hostQueryReset = true,
      .timelineSemaphore = true,
      .bufferDeviceAddress = ghcivk_has_bda(dev),
      .vulkanMemoryModel = true,
      .vulkanMemoryModelDeviceScope = true,

      /* Vulkan 1.3 */
      .robustImageAccess = is_v11,
      .inlineUniformBlock = true,
      .pipelineCreationCacheControl = true,
      .privateData = true,
      .shaderDemoteToHelperInvocation =
         (cap2 & GHCI_CAP2_SHADER_DEMOTE_HELPER) != 0,
      .shaderTerminateInvocation =
         (cap2 & GHCI_CAP2_SHADER_TERMINATE_INVOCATION) != 0,
      .subgroupSizeControl = (cap2 & GHCI_CAP2_SUBGROUP_SIZE_CONTROL) != 0,
      .computeFullSubgroups = (cap2 & GHCI_CAP2_SUBGROUP_SIZE_CONTROL) != 0,
      .synchronization2 = true,
      .textureCompressionASTC_HDR = (cap2 & GHCI_CAP2_ASTC_HDR) != 0,
      .shaderZeroInitializeWorkgroupMemory = true,
      .dynamicRendering = has_gfx,
      .shaderIntegerDotProduct = true,
      .maintenance4 = true,
      .maintenance5 = true,

      /* Extended Dynamic State 1 & 2 (GHCI 1.1) */
      .extendedDynamicState = has_gfx && is_v11,
      .extendedDynamicState2 = has_gfx && is_v11,

      /* Other Extensions */
      .nullDescriptor = true,
      .customBorderColors = true,
      .customBorderColorWithoutFormat = true,
   };
}

static void
ghcivk_hash_uuid(uint8_t uuid[VK_UUID_SIZE], const char *text)
{
   blake3_hash hash;

   _mesa_blake3_compute(text, strlen(text), hash);
   memcpy(uuid, hash, VK_UUID_SIZE);
}

static void
ghcivk_get_properties(const struct ghcivk_physical_device *pdev,
                      struct vk_properties *p)
{
   const struct ghci_dev *dev = &pdev->dev;
   uint32_t device_caps = ghci_dev_caps(dev, GHCI_CAPS_WORD_DEVICE_CAPS);
   uint32_t feature = ghci_dev_caps(dev, GHCI_CAPS_WORD_EXT_CAP_FEATURE);
   uint32_t cap2 = ghci_dev_cap2(dev);
   uint32_t vendor = ghci_dev_caps(dev, GHCI_CAPS_WORD_VENDOR_ID) & 0xffff;
   uint32_t device = ghci_dev_caps(dev, GHCI_CAPS_WORD_DEVICE_ID) & 0xffff;
   uint32_t gclk_hz = ghci_dev_caps(dev, GHCI_CAPS_WORD_GCLK_HZ);
   uint32_t ts_hz = ghci_dev_caps(dev, GHCI_CAPS_WORD_TIMESTAMP_HZ);
   uint32_t fmt_limits = ghci_dev_caps(dev, GHCI_CAPS_WORD_FMT_LIMITS);
   uint32_t desc_limits = ghci_dev_caps(dev, GHCI_CAPS_WORD_DESC_LIMITS);
   uint32_t tex_limits = ghci_dev_caps(dev, GHCI_CAPS_WORD_TEX_LIMITS);
   uint32_t tex_limits_3d = ghci_dev_caps(dev, GHCI_CAPS_WORD_TEX_LIMITS_3D);
   uint32_t resident_warps = ghci_dev_caps(dev, GHCI_CAPS_WORD_RESIDENT_WARPS) & 0xFFFFu;
   uint32_t num_su = GHCI_DEV_CAP_NUM_SU(device_caps);
   uint32_t max_mrt = GHCI_EXT_FEAT_MAX_MRT(feature);
   uint32_t lds_kb = GHCI_EXT_FEAT_LDS_KB(feature);
   bool is_v11 = ghci_dev_is_v11(dev);
   uint32_t max_tex_extent = (tex_limits >> 16) ? (tex_limits >> 16) : 16384u;
   uint32_t max_array_layers =
      tex_limits ? (((tex_limits >> 4) & 0xFFFu) + 1u) : 2048u;
   uint32_t max_tex_3d = (tex_limits_3d & 0xFFFFu)
                            ? (tex_limits_3d & 0xFFFFu)
                            : 2048u;
   uint32_t max_viewports =
      is_v11 ? GHCI_FMT_LIMITS_MAX_VIEWPORTS(fmt_limits) : 1u;
   uint32_t max_fb_layers =
      is_v11 ? GHCI_TEX_LIMITS_3D_MAX_FB_LAYERS(tex_limits_3d) : 1u;
   uint32_t max_sets = (desc_limits & 0xFFu)
                          ? MIN2(desc_limits & 0xFFu, GHCIVK_MAX_SETS)
                          : GHCIVK_MAX_SETS;
   uint32_t max_wg_inv = 256u;
   if (resident_warps && num_su)
      max_wg_inv = MIN2(256u, 32u * (resident_warps / num_su));
   if (max_wg_inv < 32u)
      max_wg_inv = 32u;
   if (!ts_hz)
      ts_hz = gclk_hz;
   VkSampleCountFlags samples = VK_SAMPLE_COUNT_1_BIT;

   bool has_gfx = ghcivk_has_gfx(dev);
   if (has_gfx && max_mrt == 0)
      max_mrt = 1;
   if (!has_gfx)
      max_mrt = 0;
   if (device_caps & GHCI_DEV_CAP_MSAA)
      samples |= VK_SAMPLE_COUNT_2_BIT | VK_SAMPLE_COUNT_4_BIT;

   bool has_dot_hw = (cap2 & GHCI_CAP2_SHADER_INT_DOT_PRODUCT) != 0;
   VkShaderStageFlags all_stages =
      has_gfx ? (VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT |
                 VK_SHADER_STAGE_COMPUTE_BIT)
              : VK_SHADER_STAGE_COMPUTE_BIT;
   VkSubgroupFeatureFlags sg_ops = 0;
   if (is_v11)
      sg_ops |= VK_SUBGROUP_FEATURE_BASIC_BIT | VK_SUBGROUP_FEATURE_QUAD_BIT;
   if (feature & GHCI_EXT_FEAT_SUBGROUP) {
      sg_ops |= VK_SUBGROUP_FEATURE_BASIC_BIT |
                VK_SUBGROUP_FEATURE_VOTE_BIT |
                VK_SUBGROUP_FEATURE_BALLOT_BIT |
                VK_SUBGROUP_FEATURE_SHUFFLE_BIT |
                VK_SUBGROUP_FEATURE_SHUFFLE_RELATIVE_BIT |
                VK_SUBGROUP_FEATURE_QUAD_BIT;
   }

   /* M-20 (§16.2): Report Vulkan 1.3 ONLY when CAP2_VK13_PROFILE is set and
    * device meets Vulkan 1.3 minimums; report 1.2 on 1.1 without profile or
    * full-featured 1.0, and 1.0 on constrained partial devices. */
   uint32_t api_version;
   if (is_v11 && (cap2 & GHCI_CAP2_VK13_PROFILE) &&
       has_gfx && max_mrt >= 4u && max_fb_layers >= 256u) {
      api_version = VK_MAKE_API_VERSION(0, 1, 3, VK_HEADER_VERSION);
   } else if (has_gfx && max_mrt >= 4u && sg_ops != 0) {
      api_version = VK_MAKE_API_VERSION(0, 1, 2, VK_HEADER_VERSION);
   } else {
      api_version = VK_MAKE_API_VERSION(0, 1, 0, VK_HEADER_VERSION);
   }

   *p = (struct vk_properties) {
      .apiVersion = api_version,
      .driverVersion = vk_get_driver_version(),
      .vendorID = vendor,
      .deviceID = device,
      .deviceType = (dev->info.local_size == 0 &&
                     (device_caps & GHCI_DEV_CAP_UMA))
                       ? VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU
                       : VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU,

      /* ghci-v003.md §8.6 */
      .maxImageDimension1D = max_tex_extent,
      .maxImageDimension2D = max_tex_extent,
      .maxImageDimension3D = max_tex_3d,
      .maxImageDimensionCube = max_tex_extent,
      .maxImageArrayLayers = max_array_layers,
      .maxTexelBufferElements = is_v11 ? 65536u : 0u,
      .maxUniformBufferRange = 65536,
      .maxStorageBufferRange = UINT32_MAX,
      .maxPushConstantsSize = 128,
      .maxMemoryAllocationCount = 4096,
      .maxSamplerAllocationCount = 4000,
      .bufferImageGranularity = 64,
      .sparseAddressSpaceSize = 0,
      .maxBoundDescriptorSets = max_sets,
      /* M-20 / C-10: Align advertised sampler/sampled-image/storage-image limits
       * with the 16-slot hardware table (until 6-bit slots / storage images in U-06). */
      .maxPerStageDescriptorSamplers = GHCIVK_MAX_HW_SAMP,
      .maxPerStageDescriptorUniformBuffers = 16,
      .maxPerStageDescriptorStorageBuffers = 16,
      .maxPerStageDescriptorSampledImages = GHCIVK_MAX_HW_TEX,
      .maxPerStageDescriptorStorageImages = 0,
      .maxPerStageDescriptorInputAttachments = 0,
      .maxPerStageResources = 64,
      .maxDescriptorSetSamplers = GHCIVK_MAX_HW_SAMP,
      .maxDescriptorSetUniformBuffers = 72,
      .maxDescriptorSetUniformBuffersDynamic = 8,
      .maxDescriptorSetStorageBuffers = 24,
      .maxDescriptorSetStorageBuffersDynamic = 4,
      .maxDescriptorSetSampledImages = GHCIVK_MAX_HW_TEX,
      .maxDescriptorSetStorageImages = 0,
      .maxDescriptorSetInputAttachments = 0,
      .maxVertexInputAttributes = has_gfx ? 16 : 0,
      .maxVertexInputBindings = has_gfx ? 16 : 0,
      .maxVertexInputAttributeOffset = 524287,
      .maxVertexInputBindingStride = 4095,
      .maxVertexOutputComponents = 64,
      .maxFragmentInputComponents = 64,
      .maxFragmentOutputAttachments = max_mrt,
      .maxFragmentDualSrcAttachments =
         (has_gfx && (device_caps & GHCI_DEV_CAP_DUAL_SOURCE)) ? 1 : 0,
      .maxFragmentCombinedOutputResources = max_mrt + 16,
      .maxComputeSharedMemorySize = MIN2(32768u, lds_kb * 1024u),
      .maxComputeWorkGroupCount = { 65535, 65535, 65535 },
      .maxComputeWorkGroupInvocations = max_wg_inv,
      .maxComputeWorkGroupSize = { max_wg_inv, max_wg_inv, MIN2(64u, max_wg_inv) },
      .subPixelPrecisionBits = 4,
      .subTexelPrecisionBits = 4,
      .mipmapPrecisionBits = 4,
      .maxDrawIndexedIndexValue = UINT32_MAX,
      .maxDrawIndirectCount =
         has_gfx ? ((device_caps & GHCI_DEV_CAP_INDIRECT_DRAW) ? UINT32_MAX : 1) : 0,
      .maxSamplerLodBias = 4095.0f / 256.0f,
      .maxSamplerAnisotropy = 1.0f,
      .maxViewports = max_viewports,
      .maxViewportDimensions = { max_tex_extent, max_tex_extent },
      .viewportBoundsRange = { -32768.0f, 32767.0f },
      .viewportSubPixelBits = 0,
      .minMemoryMapAlignment = 64,
      .minTexelBufferOffsetAlignment = 16,
      .minUniformBufferOffsetAlignment = 64,
      .minStorageBufferOffsetAlignment = 16,
      .minTexelOffset = -8,
      .maxTexelOffset = 7,
      .maxFramebufferWidth = max_tex_extent,
      .maxFramebufferHeight = max_tex_extent,
      .maxFramebufferLayers = has_gfx ? max_fb_layers : 1u,
      .framebufferColorSampleCounts = has_gfx ? samples : VK_SAMPLE_COUNT_1_BIT,
      .framebufferDepthSampleCounts = has_gfx ? samples : VK_SAMPLE_COUNT_1_BIT,
      .framebufferStencilSampleCounts = has_gfx ? samples : VK_SAMPLE_COUNT_1_BIT,
      .framebufferNoAttachmentsSampleCounts = has_gfx ? samples : VK_SAMPLE_COUNT_1_BIT,
      .maxColorAttachments = max_mrt,
      .sampledImageColorSampleCounts = samples,
      .sampledImageIntegerSampleCounts = samples,
      .sampledImageDepthSampleCounts = samples,
      .sampledImageStencilSampleCounts = samples,
      .storageImageSampleCounts = 0,
      .maxSampleMaskWords = 1,
      .timestampComputeAndGraphics = true,
      .timestampPeriod = ts_hz ? 1e9f / (float)ts_hz : 1.0f,
      .maxClipDistances = 0,
      .maxCullDistances = 0,
      .maxCombinedClipAndCullDistances = 0,
      .discreteQueuePriorities = 2,
      .pointSizeRange = { 1.0f, 1.0f },
      .lineWidthRange = { 1.0f, 15.9375f },
      .pointSizeGranularity = 0.0f,
      .lineWidthGranularity = 0.0625f,
      .strictLines = false,
      .standardSampleLocations = true,
      .optimalBufferCopyOffsetAlignment = 64,
      .optimalBufferCopyRowPitchAlignment = 64,
      .nonCoherentAtomSize = 64,

      /* Vulkan 1.1 / 1.2 / 1.3 Properties */
      .subgroupSize = 32,
      .subgroupSupportedStages = sg_ops ? all_stages : 0,
      .subgroupSupportedOperations = sg_ops,
      .subgroupQuadOperationsInAllStages = is_v11,
      .minSubgroupSize = 32,
      .maxSubgroupSize = 32,
      .maxComputeWorkgroupSubgroups = max_wg_inv / 32u,
      .requiredSubgroupSizeStages = VK_SHADER_STAGE_COMPUTE_BIT,
      /* M-31: Clamp maxMultiviewViewCount to max_fb_layers. */
      .maxMultiviewViewCount =
         (cap2 & GHCI_CAP2_MULTIVIEW) ? MIN2(32u, max_fb_layers) : 0u,
      .maxMultiviewInstanceIndex = UINT32_MAX,
      /* M-12: Depth/stencil resolve modes exist only on GHCI 1.1. */
      .supportedDepthResolveModes =
         is_v11 ? (VK_RESOLVE_MODE_SAMPLE_ZERO_BIT | VK_RESOLVE_MODE_MIN_BIT |
                   VK_RESOLVE_MODE_MAX_BIT)
                : 0u,
      .supportedStencilResolveModes =
         is_v11 ? (VK_RESOLVE_MODE_SAMPLE_ZERO_BIT | VK_RESOLVE_MODE_MIN_BIT |
                   VK_RESOLVE_MODE_MAX_BIT)
                : 0u,
      .independentResolve = is_v11,
      .independentResolveNone = is_v11,
      .maxTimelineSemaphoreValueDifference = INT64_MAX,
      .filterMinmaxSingleComponentFormats =
         (cap2 & GHCI_CAP2_SAMPLER_MINMAX) != 0,
      .filterMinmaxImageComponentMapping =
         (cap2 & GHCI_CAP2_SAMPLER_MINMAX) != 0,
      .maxInlineUniformBlockSize = 256,
      .maxPerStageDescriptorInlineUniformBlocks = 4,
      .maxPerStageDescriptorUpdateAfterBindInlineUniformBlocks = 4,
      .maxDescriptorSetInlineUniformBlocks = 4,
      .maxDescriptorSetUpdateAfterBindInlineUniformBlocks = 4,
      .maxInlineUniformTotalSize = 256,
      .integerDotProduct8BitUnsignedAccelerated = has_dot_hw,
      .integerDotProduct8BitSignedAccelerated = has_dot_hw,
      .integerDotProduct8BitMixedSignednessAccelerated = has_dot_hw,
      .integerDotProduct4x8BitPackedUnsignedAccelerated = has_dot_hw,
      .integerDotProduct4x8BitPackedSignedAccelerated = has_dot_hw,
      .integerDotProduct4x8BitPackedMixedSignednessAccelerated = has_dot_hw,
      .integerDotProduct16BitUnsignedAccelerated = has_dot_hw,
      .integerDotProduct16BitSignedAccelerated = has_dot_hw,
      .integerDotProduct16BitMixedSignednessAccelerated = has_dot_hw,
      .storageTexelBufferOffsetAlignmentBytes = 16,
      .storageTexelBufferOffsetSingleTexelAlignment = true,
      .uniformTexelBufferOffsetAlignmentBytes = 16,
      .uniformTexelBufferOffsetSingleTexelAlignment = true,
      .maxPerSetDescriptors = 8192,
      .maxMemoryAllocationSize = 1ull << 30,
      .maxBufferSize = 1ull << 30,
      .maxCustomBorderColorSamplers = 16,
      .lineSubPixelPrecisionBits = 4,

      /* VK_EXT_physical_device_drm */
      .drmHasPrimary = pdev->has_primary,
      .drmPrimaryMajor = pdev->has_primary ? major(pdev->primary_dev) : 0,
      .drmPrimaryMinor = pdev->has_primary ? minor(pdev->primary_dev) : 0,
      .drmHasRender = true,
      .drmRenderMajor = major(pdev->render_dev),
      .drmRenderMinor = minor(pdev->render_dev),
   };

   snprintf(p->deviceName, sizeof(p->deviceName), "GHCI GPU %04x:%04x",
            vendor, device);
   snprintf(p->driverName, sizeof(p->driverName), "ghci");
   snprintf(p->driverInfo, sizeof(p->driverInfo), "Mesa %s", PACKAGE_VERSION);
   p->conformanceVersion = (VkConformanceVersion) { 0, 0, 0, 0 };

   char text[128];
   snprintf(text, sizeof(text), "ghci-pipeline-cache %s", MESA_GIT_SHA1);
   ghcivk_hash_uuid(p->pipelineCacheUUID, text);
   snprintf(text, sizeof(text), "ghci-driver %s", MESA_GIT_SHA1);
   ghcivk_hash_uuid(p->driverUUID, text);
   snprintf(text, sizeof(text), "ghci-device %04x:%04x %u:%u", vendor, device,
            major(pdev->render_dev), minor(pdev->render_dev));
   ghcivk_hash_uuid(p->deviceUUID, text);
}

VkResult
ghcivk_physical_device_try_create(struct vk_instance *vk_instance,
                                  struct _drmDevice *drm_device,
                                  struct vk_physical_device **out)
{
   struct ghcivk_instance *instance =
      container_of(vk_instance, struct ghcivk_instance, vk);
   VkResult result;

   if (!(drm_device->available_nodes & (1 << DRM_NODE_RENDER)))
      return VK_ERROR_INCOMPATIBLE_DRIVER;

   const char *path = drm_device->nodes[DRM_NODE_RENDER];
   int fd = open(path, O_RDWR | O_CLOEXEC);
   if (fd < 0)
      return VK_ERROR_INCOMPATIBLE_DRIVER;

   struct ghcivk_physical_device *pdev =
      vk_zalloc(&instance->vk.alloc, sizeof(*pdev), 8,
                VK_SYSTEM_ALLOCATION_SCOPE_INSTANCE);
   if (!pdev) {
      close(fd);
      return vk_error(instance, VK_ERROR_OUT_OF_HOST_MEMORY);
   }

   int ret = ghci_dev_init(&pdev->dev, fd);
   if (ret == -ENODEV) {
      /* Another driver's device: not an error. */
      result = VK_ERROR_INCOMPATIBLE_DRIVER;
      goto fail_alloc;
   }
   if (ret) {
      result = vk_errorf(instance, VK_ERROR_INITIALIZATION_FAILED,
                         "%s: the ghci device query failed: %s", path,
                         strerror(-ret));
      goto fail_alloc;
   }
   if (ghci_dev_caps(&pdev->dev, GHCI_CAPS_WORD_NATIVE_ISA_ID) !=
       GHCI_CAPS_ISA_GSI1) {
      /* A display or blit-only GHCI device has no shader units. */
      result = VK_ERROR_INCOMPATIBLE_DRIVER;
      goto fail_alloc;
   }

   struct stat st;
   if (fstat(fd, &st)) {
      result = vk_errorf(instance, VK_ERROR_INITIALIZATION_FAILED,
                         "fstat %s: %m", path);
      goto fail_alloc;
   }
   pdev->render_dev = st.st_rdev;

   if (drm_device->available_nodes & (1 << DRM_NODE_PRIMARY)) {
      struct stat pst;
      if (stat(drm_device->nodes[DRM_NODE_PRIMARY], &pst) == 0) {
         pdev->has_primary = true;
         pdev->primary_dev = pst.st_rdev;
      }
   }

   struct vk_physical_device_dispatch_table dispatch;
   vk_physical_device_dispatch_table_from_entrypoints(
      &dispatch, &ghcivk_physical_device_entrypoints, true);
   vk_physical_device_dispatch_table_from_entrypoints(
      &dispatch, &wsi_physical_device_entrypoints, false);

   struct vk_device_extension_table extensions;
   struct vk_features features;
   struct vk_properties properties;
   ghcivk_get_extensions(pdev, &extensions);
   ghcivk_get_features(pdev, &features);
   ghcivk_get_properties(pdev, &properties);

   result = vk_physical_device_init(&pdev->vk, &instance->vk, &extensions,
                                    &features, &properties, &dispatch);
   if (result != VK_SUCCESS)
      goto fail_alloc;

   /* Memory heaps:
    * - UMA (local_size == 0): one unified host-visible device-local heap.
    * - Discrete VRAM (including flat-physical + local-VRAM): host-visible
    *   heap 0 + device-local VRAM heap 1 (excluding MEM_FW_VRAM).
    * - M-37 (C-05): On flat devices without MMU, addresses >= 4 GiB cannot be
    *   addressed by 32-bit GSI1 lw/sw, so clamp usable VRAM to < 4 GiB and
    *   omit the VRAM heap if nothing below 4 GiB is available. */
   uint64_t total = 0;
   if (!os_get_total_physical_memory(&total))
      total = 1ull << 30;
   uint64_t usable_vram = 0ull;
   if (pdev->dev.info.local_size > 0) {
      uint64_t lbase = pdev->dev.info.local_base;
      uint64_t lsize = pdev->dev.info.local_size;
      uint64_t lend = (lbase <= UINT64_MAX - lsize) ? (lbase + lsize) : UINT64_MAX;
      if (pdev->dev.info.address_mode == DRM_GHCI_ADDRESS_FLAT) {
         uint64_t limit = 1ULL << 32;
         if (lbase >= limit) {
            lsize = 0;
            lend = lbase;
         } else if (lend > limit) {
            lend = limit;
            lsize = lend - lbase;
         }
      }
      uint64_t fw_overlap = 0;
      if (lsize > 0 && pdev->dev.info.fw_local_size > 0) {
         uint64_t fbase = pdev->dev.info.fw_local_base;
         uint64_t fsize = pdev->dev.info.fw_local_size;
         uint64_t fend = (fbase <= UINT64_MAX - fsize) ? (fbase + fsize) : UINT64_MAX;
         uint64_t os = MAX2(lbase, fbase);
         uint64_t oe = MIN2(lend, fend);
         if (oe > os)
            fw_overlap = oe - os;
      }
      usable_vram = (lsize > fw_overlap) ? (lsize - fw_overlap) : 0ull;
   }

   if (usable_vram > 0) {
      pdev->memory_heap_count = 2;
      pdev->memory_type_count = 2;
      pdev->heaps[0] = (VkMemoryHeap) {
         .size = total * 3 / 4,
         .flags = 0,
      };
      pdev->heaps[1] = (VkMemoryHeap) {
         .size = usable_vram,
         .flags = VK_MEMORY_HEAP_DEVICE_LOCAL_BIT,
      };
      pdev->types[0] = (VkMemoryType) {
         .propertyFlags = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                          VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                          VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
         .heapIndex = 0,
      };
      pdev->types[1] = (VkMemoryType) {
         .propertyFlags = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
         .heapIndex = 1,
      };
   } else {
      pdev->memory_heap_count = 1;
      pdev->memory_type_count = 1;
      pdev->heaps[0] = (VkMemoryHeap) {
         .size = total * 3 / 4,
         .flags = VK_MEMORY_HEAP_DEVICE_LOCAL_BIT,
      };
      pdev->types[0] = (VkMemoryType) {
         .propertyFlags = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT |
                          VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                          VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                          VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
         .heapIndex = 0,
      };
   }

   pdev->syncobj_type = vk_drm_syncobj_get_type(fd);
   pdev->sync_types[0] = &pdev->syncobj_type;
   pdev->sync_types[1] = NULL;
   pdev->vk.supported_sync_types = pdev->sync_types;

   result = ghcivk_wsi_init(pdev);
   if (result != VK_SUCCESS) {
      vk_physical_device_finish(&pdev->vk);
      goto fail_alloc;
   }

   vk_warn_non_conformant_implementation(GHCIVK_DRIVER_NAME);

   *out = &pdev->vk;
   return VK_SUCCESS;

fail_alloc:
   vk_free(&instance->vk.alloc, pdev);
   close(fd);
   return result;
}

void
ghcivk_physical_device_destroy(struct vk_physical_device *vk_pdev)
{
   struct ghcivk_physical_device *pdev =
      container_of(vk_pdev, struct ghcivk_physical_device, vk);

   ghcivk_wsi_finish(pdev);
   close(pdev->dev.fd);
   vk_physical_device_finish(&pdev->vk);
   vk_free(&pdev->vk.instance->alloc, pdev);
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetPhysicalDeviceQueueFamilyProperties2(
   VkPhysicalDevice physicalDevice, uint32_t *pQueueFamilyPropertyCount,
   VkQueueFamilyProperties2 *pQueueFamilyProperties)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);
   bool has_gfx = ghcivk_has_gfx(&pdev->dev);
   VK_OUTARRAY_MAKE_TYPED(VkQueueFamilyProperties2, out,
                          pQueueFamilyProperties, pQueueFamilyPropertyCount);

   /* GHCI has one ring (ghci.md 6), so one queue of one family. */
   vk_outarray_append_typed(VkQueueFamilyProperties2, &out, p) {
      p->queueFamilyProperties = (VkQueueFamilyProperties) {
         .queueFlags = (has_gfx ? VK_QUEUE_GRAPHICS_BIT : 0u) |
                       VK_QUEUE_COMPUTE_BIT | VK_QUEUE_TRANSFER_BIT,
         .queueCount = 1,
         .timestampValidBits = 64,
         .minImageTransferGranularity = { 1, 1, 1 },
      };
   }
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetPhysicalDeviceMemoryProperties2(
   VkPhysicalDevice physicalDevice,
   VkPhysicalDeviceMemoryProperties2 *pMemoryProperties)
{
   VK_FROM_HANDLE(ghcivk_physical_device, pdev, physicalDevice);

   pMemoryProperties->memoryProperties = (VkPhysicalDeviceMemoryProperties) {
      .memoryTypeCount = pdev->memory_type_count,
      .memoryTypes = { pdev->types[0], pdev->types[1] },
      .memoryHeapCount = pdev->memory_heap_count,
      .memoryHeaps = { pdev->heaps[0], pdev->heaps[1] },
   };
}

VKAPI_ATTR void VKAPI_CALL
ghcivk_GetPhysicalDeviceExternalBufferProperties(
   VkPhysicalDevice physicalDevice,
   const VkPhysicalDeviceExternalBufferInfo *pExternalBufferInfo,
   VkExternalBufferProperties *pExternalBufferProperties)
{
   VkExternalMemoryFeatureFlags features = 0;
   VkExternalMemoryHandleTypeFlags compat = 0;

   if (pExternalBufferInfo->handleType ==
          VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT ||
       pExternalBufferInfo->handleType ==
          VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT) {
      features = VK_EXTERNAL_MEMORY_FEATURE_EXPORTABLE_BIT |
                 VK_EXTERNAL_MEMORY_FEATURE_IMPORTABLE_BIT;
      compat = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT |
               VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
   }

   pExternalBufferProperties->externalMemoryProperties =
      (VkExternalMemoryProperties) {
         .externalMemoryFeatures = features,
         .exportFromImportedHandleTypes = compat,
         .compatibleHandleTypes = compat,
      };
}
