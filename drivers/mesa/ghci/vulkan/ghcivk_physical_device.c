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
   return (ghci_dev_caps(dev, GHCI_CAPS_WORD_FMT_LIMITS) & 0xFu) != 0u;
}

static void
ghcivk_get_extensions(const struct ghcivk_physical_device *pdev,
                      struct vk_device_extension_table *ext)
{
   bool has_gfx = ghcivk_has_gfx(&pdev->dev);
   *ext = (struct vk_device_extension_table) {
      .KHR_bind_memory2 = true,
      .KHR_copy_commands2 = true,
      .KHR_create_renderpass2 = has_gfx,
      .KHR_dedicated_allocation = true,
      .KHR_descriptor_update_template = true,
      .KHR_dynamic_rendering = has_gfx,
      .KHR_external_fence = true,
      .KHR_external_fence_fd = true,
      .KHR_external_memory = true,
      .KHR_external_memory_fd = true,
      .KHR_external_semaphore = true,
      .KHR_external_semaphore_fd = true,
      .KHR_get_memory_requirements2 = true,
      .KHR_image_format_list = true,
      .KHR_maintenance1 = true,
      .KHR_maintenance2 = true,
      .KHR_maintenance3 = true,
      .KHR_maintenance4 = true,
      .KHR_maintenance5 = true,
      .KHR_spirv_1_4 = true,
      .KHR_swapchain = true,
      .KHR_swapchain_mutable_format = true,
      .KHR_synchronization2 = true,
      .KHR_timeline_semaphore = true,
      .KHR_uniform_buffer_standard_layout = true,
      .EXT_custom_border_color = true,
      .EXT_external_memory_dma_buf = true,
      .EXT_host_query_reset = true,
      .EXT_physical_device_drm = true,
      .EXT_robustness2 = true,
      .EXT_scalar_block_layout = true,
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
   bool has_gfx = ghcivk_has_gfx(dev);

   *features = (struct vk_features) {
      /* Required by Vulkan 1.0; the compiler bounds every buffer access by
       * its descriptor's size. */
      .robustBufferAccess = true,
      .fullDrawIndexUint32 = has_gfx,
      .independentBlend = has_gfx && ((ext_feat & GHCI_EXT_FEAT_MRT_BLEND) != 0),
      .sampleRateShading = false,
      .dualSrcBlend = has_gfx && ((device_caps & GHCI_DEV_CAP_DUAL_SOURCE) != 0),
      .logicOp = has_gfx && ((ext_feat & GHCI_EXT_FEAT_LOGIC_OP) != 0),
      .multiDrawIndirect = has_gfx && ((device_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0),
      .drawIndirectFirstInstance =
         has_gfx && ((device_caps & GHCI_DEV_CAP_INDIRECT_DRAW) != 0),
      .depthClamp = has_gfx,
      .depthBiasClamp = has_gfx,
      .fillModeNonSolid = false,
      .occlusionQueryPrecise = has_gfx,
      .vertexPipelineStoresAndAtomics = has_gfx,
      .fragmentStoresAndAtomics = has_gfx,
      .shaderUniformBufferArrayDynamicIndexing = true,
      .shaderStorageBufferArrayDynamicIndexing = true,
      .textureCompressionBC = (ext_fmt & 0x7fu) == 0x7fu,
      .textureCompressionETC2 = (ext_fmt & (1u << 7)) != 0,

      /* Vulkan 1.2 / Extensions */
      .uniformBufferStandardLayout = true,
      .scalarBlockLayout = true,
      .timelineSemaphore = true,
      .hostQueryReset = true,
      .dynamicRendering = has_gfx,
      .maintenance4 = true,
      .maintenance5 = true,
      .synchronization2 = true,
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
   uint32_t vendor = ghci_dev_caps(dev, GHCI_CAPS_WORD_VENDOR_ID) & 0xffff;
   uint32_t device = ghci_dev_caps(dev, GHCI_CAPS_WORD_DEVICE_ID) & 0xffff;
   uint32_t gclk_hz = ghci_dev_caps(dev, GHCI_CAPS_WORD_GCLK_HZ);
   uint32_t ts_hz = ghci_dev_caps(dev, GHCI_CAPS_WORD_TIMESTAMP_HZ);
   uint32_t desc_limits = ghci_dev_caps(dev, GHCI_CAPS_WORD_DESC_LIMITS);
   uint32_t tex_limits = ghci_dev_caps(dev, GHCI_CAPS_WORD_TEX_LIMITS);
   uint32_t tex_limits_3d = ghci_dev_caps(dev, GHCI_CAPS_WORD_TEX_LIMITS_3D);
   uint32_t max_mrt = GHCI_EXT_FEAT_MAX_MRT(feature);
   uint32_t lds_kb = GHCI_EXT_FEAT_LDS_KB(feature);
   uint32_t max_tex_extent = (tex_limits >> 16) ? (tex_limits >> 16) : 16384u;
   uint32_t max_array_layers =
      tex_limits ? (((tex_limits >> 4) & 0xFFFu) + 1u) : 2048u;
   uint32_t max_tex_3d = (tex_limits_3d & 0xFFFFu)
                            ? (tex_limits_3d & 0xFFFFu)
                            : 2048u;
   uint32_t max_sets = (desc_limits & 0xFFu)
                          ? MIN2(desc_limits & 0xFFu, GHCIVK_MAX_SETS)
                          : GHCIVK_MAX_SETS;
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

   *p = (struct vk_properties) {
      .apiVersion = VK_MAKE_API_VERSION(0, 1, 2, VK_HEADER_VERSION),
      .driverVersion = vk_get_driver_version(),
      .vendorID = vendor,
      .deviceID = device,
      .deviceType = (device_caps & GHCI_DEV_CAP_UMA)
                       ? VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU
                       : VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU,

      /* ghci.md 8.6 */
      .maxImageDimension1D = max_tex_extent,
      .maxImageDimension2D = max_tex_extent,
      .maxImageDimension3D = max_tex_3d,
      .maxImageDimensionCube = max_tex_extent,
      .maxImageArrayLayers = max_array_layers,
      .maxTexelBufferElements = 0,
      .maxUniformBufferRange = 65536,
      .maxStorageBufferRange = UINT32_MAX,
      .maxPushConstantsSize = 128,
      .maxMemoryAllocationCount = 4096,
      .maxSamplerAllocationCount = 4000,
      .bufferImageGranularity = 64,
      .sparseAddressSpaceSize = 0,
      .maxBoundDescriptorSets = max_sets,
      .maxPerStageDescriptorSamplers = 16,
      .maxPerStageDescriptorUniformBuffers = 16,
      .maxPerStageDescriptorStorageBuffers = 16,
      .maxPerStageDescriptorSampledImages = 16,
      .maxPerStageDescriptorStorageImages = 0,
      .maxPerStageDescriptorInputAttachments = 0,
      .maxPerStageResources = 128,
      .maxDescriptorSetSamplers = 96,
      .maxDescriptorSetUniformBuffers = 72,
      .maxDescriptorSetUniformBuffersDynamic = 8,
      .maxDescriptorSetStorageBuffers = 24,
      .maxDescriptorSetStorageBuffersDynamic = 4,
      .maxDescriptorSetSampledImages = 96,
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
      .maxComputeSharedMemorySize = lds_kb * 1024,
      .maxComputeWorkGroupCount = { 65535, 65535, 65535 },
      .maxComputeWorkGroupInvocations = 256,
      .maxComputeWorkGroupSize = { 256, 256, 64 },
      .subPixelPrecisionBits = 4,
      .subTexelPrecisionBits = 4,
      .mipmapPrecisionBits = 4,
      .maxDrawIndexedIndexValue = UINT32_MAX,
      .maxDrawIndirectCount =
         has_gfx ? ((device_caps & GHCI_DEV_CAP_INDIRECT_DRAW) ? UINT32_MAX : 1) : 0,
      .maxSamplerLodBias = 4095.0f / 256.0f,
      .maxSamplerAnisotropy = 1.0f,
      .maxViewports = 1,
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
      .maxFramebufferLayers = 1,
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
      .lineWidthRange = { 1.0f, 1.0f },
      .pointSizeGranularity = 0.0f,
      .lineWidthGranularity = 0.0f,
      .strictLines = false,
      .standardSampleLocations = true,
      .optimalBufferCopyOffsetAlignment = 64,
      .optimalBufferCopyRowPitchAlignment = 64,
      .nonCoherentAtomSize = 64,

      /* Vulkan 1.1 / 1.2 / Extensions */
      .subgroupSize = 32,
      .subgroupSupportedStages = (feature & GHCI_EXT_FEAT_SUBGROUP)
                                    ? (has_gfx ? (VK_SHADER_STAGE_VERTEX_BIT |
                                                  VK_SHADER_STAGE_FRAGMENT_BIT |
                                                  VK_SHADER_STAGE_COMPUTE_BIT)
                                               : VK_SHADER_STAGE_COMPUTE_BIT)
                                    : 0,
      .subgroupSupportedOperations = (feature & GHCI_EXT_FEAT_SUBGROUP)
                                        ? (VK_SUBGROUP_FEATURE_BASIC_BIT |
                                           VK_SUBGROUP_FEATURE_VOTE_BIT |
                                           VK_SUBGROUP_FEATURE_BALLOT_BIT |
                                           VK_SUBGROUP_FEATURE_SHUFFLE_BIT |
                                           VK_SUBGROUP_FEATURE_SHUFFLE_RELATIVE_BIT)
                                        : 0,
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

   /* One heap of host memory that the GPU reaches by DMA (ghci.md 11.1).
    * x86 PCIe snoops the CPU caches, so the CPU maps it cached. */
   uint64_t total = 0;
   if (!os_get_total_physical_memory(&total))
      total = 1ull << 30;
   pdev->heap = (VkMemoryHeap) {
      .size = total * 3 / 4,
      .flags = VK_MEMORY_HEAP_DEVICE_LOCAL_BIT,
   };
   pdev->type = (VkMemoryType) {
      .propertyFlags = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT |
                       VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                       VK_MEMORY_PROPERTY_HOST_COHERENT_BIT |
                       VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
      .heapIndex = 0,
   };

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
      .memoryTypeCount = 1,
      .memoryTypes = { pdev->type },
      .memoryHeapCount = 1,
      .memoryHeaps = { pdev->heap },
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
