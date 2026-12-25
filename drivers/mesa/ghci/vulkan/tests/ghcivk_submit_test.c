/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_submit_test.c: exercises the full GHCI Vulkan 1.2 ICD against
 * libghci_noop_drm_shim.so (both Flat and GHCI_SHIM_MMU=1 modes):
 * memory allocation/map/bind/fd-export, descriptors, SPIR-V -> GSI1
 * graphics & compute pipelines, dynamic rendering, transfers, barriers,
 * queries, command buffer submission, fences, and timeline semaphores.
 */

#include <dlfcn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <vulkan/vulkan_core.h>

static int failures;

#define CHECK(cond)                                                          \
   do {                                                                      \
      if (!(cond)) {                                                         \
         fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__,   \
                 #cond);                                                     \
         failures++;                                                         \
      }                                                                      \
   } while (0)

static const uint32_t vs_spv[] = {
   0x07230203u, 0x00010000u, 0x0008000bu, 0x0000001cu, 0x00000000u, 0x00020011u,
   0x00000001u, 0x0006000bu, 0x00000001u, 0x4c534c47u, 0x6474732eu, 0x3035342eu,
   0x00000000u, 0x0003000eu, 0x00000000u, 0x00000001u, 0x0008000fu, 0x00000000u,
   0x00000004u, 0x6e69616du, 0x00000000u, 0x0000000du, 0x00000011u, 0x00000015u,
   0x00030003u, 0x00000002u, 0x000001c2u, 0x00040005u, 0x00000004u, 0x6e69616du,
   0x00000000u, 0x00060005u, 0x0000000bu, 0x505f6c67u, 0x65567265u, 0x78657472u,
   0x00000000u, 0x00060006u, 0x0000000bu, 0x00000000u, 0x505f6c67u, 0x7469736fu,
   0x006e6f69u, 0x00070006u, 0x0000000bu, 0x00000001u, 0x505f6c67u, 0x746e696fu,
   0x657a6953u, 0x00000000u, 0x00070006u, 0x0000000bu, 0x00000002u, 0x435f6c67u,
   0x4470696cu, 0x61747369u, 0x0065636eu, 0x00070006u, 0x0000000bu, 0x00000003u,
   0x435f6c67u, 0x446c6c75u, 0x61747369u, 0x0065636eu, 0x00030005u, 0x0000000du,
   0x00000000u, 0x00040005u, 0x00000011u, 0x705f6e69u, 0x0000736fu, 0x00040005u,
   0x00000015u, 0x6f635f76u, 0x0000006cu, 0x00030005u, 0x00000016u, 0x00004350u,
   0x00050006u, 0x00000016u, 0x00000000u, 0x746e6974u, 0x00000000u, 0x00030005u,
   0x00000018u, 0x00006370u, 0x00030047u, 0x0000000bu, 0x00000002u, 0x00050048u,
   0x0000000bu, 0x00000000u, 0x0000000bu, 0x00000000u, 0x00050048u, 0x0000000bu,
   0x00000001u, 0x0000000bu, 0x00000001u, 0x00050048u, 0x0000000bu, 0x00000002u,
   0x0000000bu, 0x00000003u, 0x00050048u, 0x0000000bu, 0x00000003u, 0x0000000bu,
   0x00000004u, 0x00040047u, 0x00000011u, 0x0000001eu, 0x00000000u, 0x00040047u,
   0x00000015u, 0x0000001eu, 0x00000000u, 0x00030047u, 0x00000016u, 0x00000002u,
   0x00050048u, 0x00000016u, 0x00000000u, 0x00000023u, 0x00000000u, 0x00020013u,
   0x00000002u, 0x00030021u, 0x00000003u, 0x00000002u, 0x00030016u, 0x00000006u,
   0x00000020u, 0x00040017u, 0x00000007u, 0x00000006u, 0x00000004u, 0x00040015u,
   0x00000008u, 0x00000020u, 0x00000000u, 0x0004002bu, 0x00000008u, 0x00000009u,
   0x00000001u, 0x0004001cu, 0x0000000au, 0x00000006u, 0x00000009u, 0x0006001eu,
   0x0000000bu, 0x00000007u, 0x00000006u, 0x0000000au, 0x0000000au, 0x00040020u,
   0x0000000cu, 0x00000003u, 0x0000000bu, 0x0004003bu, 0x0000000cu, 0x0000000du,
   0x00000003u, 0x00040015u, 0x0000000eu, 0x00000020u, 0x00000001u, 0x0004002bu,
   0x0000000eu, 0x0000000fu, 0x00000000u, 0x00040020u, 0x00000010u, 0x00000001u,
   0x00000007u, 0x0004003bu, 0x00000010u, 0x00000011u, 0x00000001u, 0x00040020u,
   0x00000013u, 0x00000003u, 0x00000007u, 0x0004003bu, 0x00000013u, 0x00000015u,
   0x00000003u, 0x0003001eu, 0x00000016u, 0x00000007u, 0x00040020u, 0x00000017u,
   0x00000009u, 0x00000016u, 0x0004003bu, 0x00000017u, 0x00000018u, 0x00000009u,
   0x00040020u, 0x00000019u, 0x00000009u, 0x00000007u, 0x00050036u, 0x00000002u,
   0x00000004u, 0x00000000u, 0x00000003u, 0x000200f8u, 0x00000005u, 0x0004003du,
   0x00000007u, 0x00000012u, 0x00000011u, 0x00050041u, 0x00000013u, 0x00000014u,
   0x0000000du, 0x0000000fu, 0x0003003eu, 0x00000014u, 0x00000012u, 0x00050041u,
   0x00000019u, 0x0000001au, 0x00000018u, 0x0000000fu, 0x0004003du, 0x00000007u,
   0x0000001bu, 0x0000001au, 0x0003003eu, 0x00000015u, 0x0000001bu, 0x000100fdu,
   0x00010038u,
};

static const uint32_t fs_spv[] = {
   0x07230203u, 0x00010000u, 0x0008000bu, 0x00000017u, 0x00000000u, 0x00020011u,
   0x00000001u, 0x0006000bu, 0x00000001u, 0x4c534c47u, 0x6474732eu, 0x3035342eu,
   0x00000000u, 0x0003000eu, 0x00000000u, 0x00000001u, 0x0007000fu, 0x00000004u,
   0x00000004u, 0x6e69616du, 0x00000000u, 0x00000009u, 0x0000000bu, 0x00030010u,
   0x00000004u, 0x00000007u, 0x00030003u, 0x00000002u, 0x000001c2u, 0x00040005u,
   0x00000004u, 0x6e69616du, 0x00000000u, 0x00040005u, 0x00000009u, 0x5f74756fu,
   0x006c6f63u, 0x00040005u, 0x0000000bu, 0x6f635f76u, 0x0000006cu, 0x00040005u,
   0x00000010u, 0x30786574u, 0x00000000u, 0x00040047u, 0x00000009u, 0x0000001eu,
   0x00000000u, 0x00040047u, 0x0000000bu, 0x0000001eu, 0x00000000u, 0x00040047u,
   0x00000010u, 0x00000021u, 0x00000000u, 0x00040047u, 0x00000010u, 0x00000022u,
   0x00000000u, 0x00020013u, 0x00000002u, 0x00030021u, 0x00000003u, 0x00000002u,
   0x00030016u, 0x00000006u, 0x00000020u, 0x00040017u, 0x00000007u, 0x00000006u,
   0x00000004u, 0x00040020u, 0x00000008u, 0x00000003u, 0x00000007u, 0x0004003bu,
   0x00000008u, 0x00000009u, 0x00000003u, 0x00040020u, 0x0000000au, 0x00000001u,
   0x00000007u, 0x0004003bu, 0x0000000au, 0x0000000bu, 0x00000001u, 0x00090019u,
   0x0000000du, 0x00000006u, 0x00000001u, 0x00000000u, 0x00000000u, 0x00000000u,
   0x00000001u, 0x00000000u, 0x0003001bu, 0x0000000eu, 0x0000000du, 0x00040020u,
   0x0000000fu, 0x00000000u, 0x0000000eu, 0x0004003bu, 0x0000000fu, 0x00000010u,
   0x00000000u, 0x00040017u, 0x00000012u, 0x00000006u, 0x00000002u, 0x0004002bu,
   0x00000006u, 0x00000013u, 0x3f000000u, 0x0005002cu, 0x00000012u, 0x00000014u,
   0x00000013u, 0x00000013u, 0x00050036u, 0x00000002u, 0x00000004u, 0x00000000u,
   0x00000003u, 0x000200f8u, 0x00000005u, 0x0004003du, 0x00000007u, 0x0000000cu,
   0x0000000bu, 0x0004003du, 0x0000000eu, 0x00000011u, 0x00000010u, 0x00050057u,
   0x00000007u, 0x00000015u, 0x00000011u, 0x00000014u, 0x00050081u, 0x00000007u,
   0x00000016u, 0x0000000cu, 0x00000015u, 0x0003003eu, 0x00000009u, 0x00000016u,
   0x000100fdu, 0x00010038u,
};

static const uint32_t cs_spv[] = {
   0x07230203u, 0x00010000u, 0x0008000bu, 0x00000026u, 0x00000000u, 0x00020011u,
   0x00000001u, 0x0006000bu, 0x00000001u, 0x4c534c47u, 0x6474732eu, 0x3035342eu,
   0x00000000u, 0x0003000eu, 0x00000000u, 0x00000001u, 0x0006000fu, 0x00000005u,
   0x00000004u, 0x6e69616du, 0x00000000u, 0x0000000bu, 0x00060010u, 0x00000004u,
   0x00000011u, 0x00000004u, 0x00000001u, 0x00000001u, 0x00030003u, 0x00000002u,
   0x000001c2u, 0x00040005u, 0x00000004u, 0x6e69616du, 0x00000000u, 0x00030005u,
   0x00000008u, 0x00000069u, 0x00080005u, 0x0000000bu, 0x475f6c67u, 0x61626f6cu,
   0x766e496cu, 0x7461636fu, 0x496e6f69u, 0x00000044u, 0x00040005u, 0x00000011u,
   0x4f425353u, 0x00000000u, 0x00050006u, 0x00000011u, 0x00000000u, 0x61746164u,
   0x00000000u, 0x00030005u, 0x00000013u, 0x00667562u, 0x00030005u, 0x0000001bu,
   0x00004350u, 0x00050006u, 0x0000001bu, 0x00000000u, 0x65646461u, 0x0000646eu,
   0x00030005u, 0x0000001du, 0x00006370u, 0x00040047u, 0x0000000bu, 0x0000000bu,
   0x0000001cu, 0x00040047u, 0x00000010u, 0x00000006u, 0x00000004u, 0x00030047u,
   0x00000011u, 0x00000003u, 0x00050048u, 0x00000011u, 0x00000000u, 0x00000023u,
   0x00000000u, 0x00040047u, 0x00000013u, 0x00000021u, 0x00000000u, 0x00040047u,
   0x00000013u, 0x00000022u, 0x00000000u, 0x00030047u, 0x0000001bu, 0x00000002u,
   0x00050048u, 0x0000001bu, 0x00000000u, 0x00000023u, 0x00000000u, 0x00040047u,
   0x00000025u, 0x0000000bu, 0x00000019u, 0x00020013u, 0x00000002u, 0x00030021u,
   0x00000003u, 0x00000002u, 0x00040015u, 0x00000006u, 0x00000020u, 0x00000000u,
   0x00040020u, 0x00000007u, 0x00000007u, 0x00000006u, 0x00040017u, 0x00000009u,
   0x00000006u, 0x00000003u, 0x00040020u, 0x0000000au, 0x00000001u, 0x00000009u,
   0x0004003bu, 0x0000000au, 0x0000000bu, 0x00000001u, 0x0004002bu, 0x00000006u,
   0x0000000cu, 0x00000000u, 0x00040020u, 0x0000000du, 0x00000001u, 0x00000006u,
   0x0003001du, 0x00000010u, 0x00000006u, 0x0003001eu, 0x00000011u, 0x00000010u,
   0x00040020u, 0x00000012u, 0x00000002u, 0x00000011u, 0x0004003bu, 0x00000012u,
   0x00000013u, 0x00000002u, 0x00040015u, 0x00000014u, 0x00000020u, 0x00000001u,
   0x0004002bu, 0x00000014u, 0x00000015u, 0x00000000u, 0x00040020u, 0x00000018u,
   0x00000002u, 0x00000006u, 0x0003001eu, 0x0000001bu, 0x00000006u, 0x00040020u,
   0x0000001cu, 0x00000009u, 0x0000001bu, 0x0004003bu, 0x0000001cu, 0x0000001du,
   0x00000009u, 0x00040020u, 0x0000001eu, 0x00000009u, 0x00000006u, 0x0004002bu,
   0x00000006u, 0x00000023u, 0x00000004u, 0x0004002bu, 0x00000006u, 0x00000024u,
   0x00000001u, 0x0006002cu, 0x00000009u, 0x00000025u, 0x00000023u, 0x00000024u,
   0x00000024u, 0x00050036u, 0x00000002u, 0x00000004u, 0x00000000u, 0x00000003u,
   0x000200f8u, 0x00000005u, 0x0004003bu, 0x00000007u, 0x00000008u, 0x00000007u,
   0x00050041u, 0x0000000du, 0x0000000eu, 0x0000000bu, 0x0000000cu, 0x0004003du,
   0x00000006u, 0x0000000fu, 0x0000000eu, 0x0003003eu, 0x00000008u, 0x0000000fu,
   0x0004003du, 0x00000006u, 0x00000016u, 0x00000008u, 0x0004003du, 0x00000006u,
   0x00000017u, 0x00000008u, 0x00060041u, 0x00000018u, 0x00000019u, 0x00000013u,
   0x00000015u, 0x00000017u, 0x0004003du, 0x00000006u, 0x0000001au, 0x00000019u,
   0x00050041u, 0x0000001eu, 0x0000001fu, 0x0000001du, 0x00000015u, 0x0004003du,
   0x00000006u, 0x00000020u, 0x0000001fu, 0x00050080u, 0x00000006u, 0x00000021u,
   0x0000001au, 0x00000020u, 0x00060041u, 0x00000018u, 0x00000022u, 0x00000013u,
   0x00000015u, 0x00000016u, 0x0003003eu, 0x00000022u, 0x00000021u, 0x000100fdu,
   0x00010038u,
};

static bool
has_ext(const VkExtensionProperties *exts, uint32_t count, const char *name)
{
   for (uint32_t i = 0; i < count; i++) {
      if (strcmp(exts[i].extensionName, name) == 0)
         return true;
   }
   return false;
}

int
main(int argc, char **argv)
{
   if (argc != 2) {
      fprintf(stderr, "usage: %s libvulkan_ghci.so\n", argv[0]);
      return 2;
   }

   void *lib = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
   if (!lib) {
      fprintf(stderr, "dlopen failed: %s\n", dlerror());
      return 1;
   }

   PFN_vkGetInstanceProcAddr gipa =
      (PFN_vkGetInstanceProcAddr)dlsym(lib, "vk_icdGetInstanceProcAddr");
   CHECK(gipa != NULL);
   if (!gipa)
      return 1;

#define IGET(inst, name) \
   PFN_vk##name name = (PFN_vk##name)gipa(inst, "vk" #name)

   IGET(NULL, EnumerateInstanceVersion);
   uint32_t inst_ver = 0;
   CHECK(EnumerateInstanceVersion(&inst_ver) == VK_SUCCESS);
   CHECK(VK_VERSION_MAJOR(inst_ver) == 1 && VK_VERSION_MINOR(inst_ver) >= 2);

   IGET(NULL, EnumerateInstanceExtensionProperties);
   uint32_t icount = 0;
   CHECK(EnumerateInstanceExtensionProperties(NULL, &icount, NULL) == VK_SUCCESS);
   VkExtensionProperties *iexts = calloc(icount, sizeof(*iexts));
   CHECK(EnumerateInstanceExtensionProperties(NULL, &icount, iexts) == VK_SUCCESS);
   CHECK(has_ext(iexts, icount, VK_KHR_SURFACE_EXTENSION_NAME));
   CHECK(has_ext(iexts, icount, VK_KHR_GET_SURFACE_CAPABILITIES_2_EXTENSION_NAME));
   free(iexts);

   IGET(NULL, CreateInstance);
   const VkApplicationInfo app = {
      .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
      .pApplicationName = "ghcivk_submit_test",
      .apiVersion = VK_API_VERSION_1_2,
   };
   const VkInstanceCreateInfo ici = {
      .sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
      .pApplicationInfo = &app,
   };
   VkInstance instance = VK_NULL_HANDLE;
   CHECK(CreateInstance(&ici, NULL, &instance) == VK_SUCCESS);
   if (!instance)
      return 1;

   IGET(instance, DestroyInstance);
   IGET(instance, EnumeratePhysicalDevices);
   IGET(instance, GetPhysicalDeviceProperties);
   IGET(instance, GetPhysicalDeviceFeatures2);
   IGET(instance, EnumerateDeviceExtensionProperties);
   IGET(instance, GetPhysicalDeviceImageFormatProperties2);
   IGET(instance, CreateDevice);
   IGET(instance, GetDeviceProcAddr);

   uint32_t pdev_count = 1;
   VkPhysicalDevice pdev = VK_NULL_HANDLE;
   CHECK(EnumeratePhysicalDevices(instance, &pdev_count, &pdev) == VK_SUCCESS);
   CHECK(pdev != VK_NULL_HANDLE);

   VkPhysicalDeviceProperties props;
   GetPhysicalDeviceProperties(pdev, &props);
   /* M-20: Default 1.0 shim has max_mrt==1 and no subgroups, so Vulkan 1.0 is
    * honestly advertised while 1.1/1.2/1.3 features remain available via KHR/EXT. */
   CHECK(VK_VERSION_MAJOR(props.apiVersion) == 1);

   VkPhysicalDeviceRobustness2FeaturesEXT rob2 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ROBUSTNESS_2_FEATURES_EXT,
   };
   VkPhysicalDeviceVulkan12Features vk12 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES,
      .pNext = &rob2,
   };
   VkPhysicalDeviceDynamicRenderingFeatures dyn_ren = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DYNAMIC_RENDERING_FEATURES,
      .pNext = &vk12,
   };
   VkPhysicalDeviceFeatures2 f2 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2,
      .pNext = &dyn_ren,
   };
   GetPhysicalDeviceFeatures2(pdev, &f2);
   CHECK(f2.features.logicOp == VK_TRUE);
   CHECK(vk12.timelineSemaphore == VK_TRUE);
   CHECK(vk12.scalarBlockLayout == VK_TRUE);
   CHECK(dyn_ren.dynamicRendering == VK_TRUE);
   CHECK(rob2.nullDescriptor == VK_TRUE);

   uint32_t dext_count = 0;
   EnumerateDeviceExtensionProperties(pdev, NULL, &dext_count, NULL);
   VkExtensionProperties *dexts = calloc(dext_count, sizeof(*dexts));
   EnumerateDeviceExtensionProperties(pdev, NULL, &dext_count, dexts);
   CHECK(has_ext(dexts, dext_count, VK_KHR_SWAPCHAIN_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_KHR_TIMELINE_SEMAPHORE_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_EXT_ROBUSTNESS_2_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_EXT_CUSTOM_BORDER_COLOR_EXTENSION_NAME));
   CHECK(!has_ext(dexts, dext_count, VK_EXT_LINE_RASTERIZATION_EXTENSION_NAME));
   CHECK(!has_ext(dexts, dext_count, VK_EXT_EXTENDED_DYNAMIC_STATE_EXTENSION_NAME));
   free(dexts);

   const VkPhysicalDeviceExternalImageFormatInfo ext_img_fmt = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTERNAL_IMAGE_FORMAT_INFO,
      .handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
   };
   const VkPhysicalDeviceImageFormatInfo2 img_fmt_info = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_IMAGE_FORMAT_INFO_2,
      .pNext = &ext_img_fmt,
      .format = VK_FORMAT_B8G8R8A8_UNORM,
      .type = VK_IMAGE_TYPE_2D,
      .tiling = VK_IMAGE_TILING_LINEAR,
      .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
   };
   VkExternalImageFormatProperties ext_img_props = {
      .sType = VK_STRUCTURE_TYPE_EXTERNAL_IMAGE_FORMAT_PROPERTIES,
   };
   VkImageFormatProperties2 img_fmt_props = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_FORMAT_PROPERTIES_2,
      .pNext = &ext_img_props,
   };
   CHECK(GetPhysicalDeviceImageFormatProperties2(pdev, &img_fmt_info,
                                                 &img_fmt_props) == VK_SUCCESS);
   CHECK(ext_img_props.externalMemoryProperties.externalMemoryFeatures &
         VK_EXTERNAL_MEMORY_FEATURE_EXPORTABLE_BIT);

   const char *dev_exts[] = {
      VK_KHR_BIND_MEMORY_2_EXTENSION_NAME,
      VK_KHR_DEVICE_GROUP_EXTENSION_NAME,
      VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME,
      VK_KHR_TIMELINE_SEMAPHORE_EXTENSION_NAME,
      VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
      VK_KHR_SYNCHRONIZATION_2_EXTENSION_NAME,
      VK_KHR_COPY_COMMANDS_2_EXTENSION_NAME,
      VK_KHR_MAINTENANCE_4_EXTENSION_NAME,
      VK_KHR_MAINTENANCE_5_EXTENSION_NAME,
      VK_EXT_HOST_QUERY_RESET_EXTENSION_NAME,
      VK_EXT_ROBUSTNESS_2_EXTENSION_NAME,
      VK_EXT_CUSTOM_BORDER_COLOR_EXTENSION_NAME,
   };
   const float qprio = 1.0f;
   const VkDeviceQueueCreateInfo qci = {
      .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
      .queueCount = 1,
      .pQueuePriorities = &qprio,
   };
   const VkDeviceCreateInfo dci = {
      .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
      .pNext = &dyn_ren,
      .queueCreateInfoCount = 1,
      .pQueueCreateInfos = &qci,
      .enabledExtensionCount = sizeof(dev_exts) / sizeof(dev_exts[0]),
      .ppEnabledExtensionNames = dev_exts,
   };
   VkDevice dev = VK_NULL_HANDLE;
   CHECK(CreateDevice(pdev, &dci, NULL, &dev) == VK_SUCCESS);
   if (!dev)
      return 1;

#define DGET(name) \
   PFN_vk##name name = (PFN_vk##name)GetDeviceProcAddr(dev, "vk" #name); \
   CHECK(name != NULL)
#define DGET_KHR(name, kname) \
   PFN_vk##name name = (PFN_vk##name)GetDeviceProcAddr(dev, "vk" #kname); \
   CHECK(name != NULL)
   DGET(DestroyDevice);
   DGET(GetDeviceQueue);
   DGET(DeviceWaitIdle);
   DGET(QueueWaitIdle);
   DGET(QueueSubmit);
   DGET(AllocateMemory);
   DGET(FreeMemory);
   DGET(MapMemory);
   DGET(UnmapMemory);
   DGET(FlushMappedMemoryRanges);
   DGET(InvalidateMappedMemoryRanges);
   DGET(GetMemoryFdKHR);
   DGET(GetMemoryFdPropertiesKHR);
   DGET(CreateBuffer);
   DGET(DestroyBuffer);
   DGET_KHR(BindBufferMemory2, BindBufferMemory2KHR);
   DGET_KHR(GetDeviceBufferMemoryRequirements, GetDeviceBufferMemoryRequirementsKHR);
   DGET(CreateBufferView);
   DGET(DestroyBufferView);
   DGET(CreateImage);
   DGET(DestroyImage);
   DGET_KHR(BindImageMemory2, BindImageMemory2KHR);
   DGET_KHR(GetDeviceImageMemoryRequirements, GetDeviceImageMemoryRequirementsKHR);
   DGET_KHR(GetDeviceImageSubresourceLayout, GetDeviceImageSubresourceLayoutKHR);
   DGET_KHR(GetImageSubresourceLayout2, GetImageSubresourceLayout2KHR);
   DGET(CreateImageView);
   DGET(DestroyImageView);
   DGET(CreateSampler);
   DGET(DestroySampler);
   DGET(CreateDescriptorSetLayout);
   DGET(DestroyDescriptorSetLayout);
   DGET(CreatePipelineLayout);
   DGET(DestroyPipelineLayout);
   DGET(CreateDescriptorPool);
   DGET(DestroyDescriptorPool);
   DGET(AllocateDescriptorSets);
   DGET(FreeDescriptorSets);
   DGET(UpdateDescriptorSets);
   DGET(CreateShaderModule);
   DGET(DestroyShaderModule);
   DGET(CreateGraphicsPipelines);
   DGET(CreateComputePipelines);
   DGET(DestroyPipeline);
   DGET(CreateQueryPool);
   DGET(DestroyQueryPool);
   DGET_KHR(ResetQueryPool, ResetQueryPoolEXT);
   DGET(CreateEvent);
   DGET(DestroyEvent);
   DGET(GetEventStatus);
   DGET(SetEvent);
   DGET(ResetEvent);
   DGET(CreateCommandPool);
   DGET(DestroyCommandPool);
   DGET(AllocateCommandBuffers);
   DGET(FreeCommandBuffers);
   DGET(BeginCommandBuffer);
   DGET(EndCommandBuffer);
   DGET_KHR(CmdBeginRendering, CmdBeginRenderingKHR);
   DGET_KHR(CmdEndRendering, CmdEndRenderingKHR);
   DGET(CmdBindPipeline);
   DGET(CmdBindDescriptorSets);
   DGET(CmdPushConstants);
   DGET(CmdBindVertexBuffers);
   DGET(CmdBindIndexBuffer);
   DGET(CmdSetViewport);
   DGET(CmdSetScissor);
   DGET(CmdDraw);
   DGET(CmdDrawIndexed);
   DGET(CmdDispatch);
   DGET_KHR(CmdDispatchBase, CmdDispatchBaseKHR);
   DGET(CmdCopyBuffer);
   DGET(CmdFillBuffer);
   DGET(CmdUpdateBuffer);
   DGET(CmdCopyBufferToImage);
   DGET(CmdCopyImage);
   DGET(CmdCopyImageToBuffer);
   DGET(CmdBlitImage);
   DGET(CmdClearColorImage);
   DGET(CmdClearAttachments);
   DGET_KHR(CmdPipelineBarrier2, CmdPipelineBarrier2KHR);
   DGET(CmdSetEvent);
   DGET(CmdResetEvent);
   DGET(CmdWaitEvents);
   DGET(CmdBeginQuery);
   DGET(CmdEndQuery);
   DGET_KHR(CmdWriteTimestamp2, CmdWriteTimestamp2KHR);
   DGET(CmdExecuteCommands);
   DGET(CreateFence);
   DGET(DestroyFence);
   DGET(WaitForFences);
   DGET(CreateSemaphore);
   DGET(DestroySemaphore);
   DGET_KHR(GetSemaphoreCounterValue, GetSemaphoreCounterValueKHR);
   DGET_KHR(WaitSemaphores, WaitSemaphoresKHR);

   VkQueue queue = VK_NULL_HANDLE;
   GetDeviceQueue(dev, 0, 0, &queue);
   CHECK(queue != VK_NULL_HANDLE);

   /* 1. Buffers, device memory, map/unmap, bind, PRIME fd export/import props */
   const VkBufferCreateInfo bci = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
      .size = 4096,
      .usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT |
               VK_BUFFER_USAGE_INDEX_BUFFER_BIT |
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
               VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
               VK_BUFFER_USAGE_TRANSFER_DST_BIT |
               VK_BUFFER_USAGE_UNIFORM_TEXEL_BUFFER_BIT,
   };
   VkDeviceBufferMemoryRequirements dbreq = {
      .sType = VK_STRUCTURE_TYPE_DEVICE_BUFFER_MEMORY_REQUIREMENTS,
      .pCreateInfo = &bci,
   };
   VkMemoryRequirements2 mreq2 = { .sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2 };
   GetDeviceBufferMemoryRequirements(dev, &dbreq, &mreq2);
   CHECK(mreq2.memoryRequirements.size >= 4096);

   VkBuffer buf_a = VK_NULL_HANDLE, buf_b = VK_NULL_HANDLE;
   CHECK(CreateBuffer(dev, &bci, NULL, &buf_a) == VK_SUCCESS);
   CHECK(CreateBuffer(dev, &bci, NULL, &buf_b) == VK_SUCCESS);

   const VkExportMemoryAllocateInfo export_info = {
      .sType = VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO,
      .handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT,
   };
   const VkMemoryAllocateInfo mai = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
      .pNext = &export_info,
      .allocationSize = 16384,
      .memoryTypeIndex = 0,
   };
   VkDeviceMemory buf_mem = VK_NULL_HANDLE;
   CHECK(AllocateMemory(dev, &mai, NULL, &buf_mem) == VK_SUCCESS);

   void *mapped = NULL;
   CHECK(MapMemory(dev, buf_mem, 0, VK_WHOLE_SIZE, 0, &mapped) == VK_SUCCESS);
   CHECK(mapped != NULL);
   float *verts = mapped;
   verts[0] = 0.0f; verts[1] = -0.5f; verts[2] = 0.0f; verts[3] = 1.0f;
   verts[4] = 0.5f; verts[5] = 0.5f;  verts[6] = 0.0f; verts[7] = 1.0f;
   verts[8] = -0.5f; verts[9] = 0.5f; verts[10] = 0.0f; verts[11] = 1.0f;
   uint32_t *indices = (uint32_t *)((uint8_t *)mapped + 256);
   indices[0] = 0; indices[1] = 1; indices[2] = 2;

   const VkMappedMemoryRange mrange = {
      .sType = VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE,
      .memory = buf_mem,
      .offset = 0,
      .size = 4096,
   };
   CHECK(FlushMappedMemoryRanges(dev, 1, &mrange) == VK_SUCCESS);
   CHECK(InvalidateMappedMemoryRanges(dev, 1, &mrange) == VK_SUCCESS);
   UnmapMemory(dev, buf_mem);

   int export_fd = -1;
   const VkMemoryGetFdInfoKHR gfi = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR,
      .memory = buf_mem,
      .handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT,
   };
   CHECK(GetMemoryFdKHR(dev, &gfi, &export_fd) == VK_SUCCESS);
   CHECK(export_fd >= 0);
   VkMemoryFdPropertiesKHR fd_props = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR,
   };
   CHECK(GetMemoryFdPropertiesKHR(dev, VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
                                  export_fd, &fd_props) == VK_SUCCESS);
   CHECK(fd_props.memoryTypeBits == 1);
   /* M-18: Re-importing the same dma-buf fd twice must refcount the shared
    * GEM handle so freeing the first VkDeviceMemory keeps the second valid. */
   if (export_fd >= 0) {
      int dup_fd1 = dup(export_fd);
      int dup_fd2 = dup(export_fd);
      const VkImportMemoryFdInfoKHR imp1 = {
         .sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR,
         .handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT,
         .fd = dup_fd1,
      };
      const VkImportMemoryFdInfoKHR imp2 = {
         .sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR,
         .handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT,
         .fd = dup_fd2,
      };
      const VkMemoryAllocateInfo imp_mai1 = {
         .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
         .pNext = &imp1,
         .allocationSize = 16384,
         .memoryTypeIndex = 0,
      };
      const VkMemoryAllocateInfo imp_mai2 = {
         .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
         .pNext = &imp2,
         .allocationSize = 16384,
         .memoryTypeIndex = 0,
      };
      VkDeviceMemory imp_mem1 = VK_NULL_HANDLE, imp_mem2 = VK_NULL_HANDLE;
      CHECK(AllocateMemory(dev, &imp_mai1, NULL, &imp_mem1) == VK_SUCCESS);
      CHECK(AllocateMemory(dev, &imp_mai2, NULL, &imp_mem2) == VK_SUCCESS);
      FreeMemory(dev, imp_mem1, NULL);
      void *imp_map = NULL;
      CHECK(MapMemory(dev, imp_mem2, 0, 4096, 0, &imp_map) == VK_SUCCESS);
      UnmapMemory(dev, imp_mem2);
      FreeMemory(dev, imp_mem2, NULL);
      close(export_fd);
   }

   const VkBindBufferMemoryInfo bbmis[2] = {
      {
         .sType = VK_STRUCTURE_TYPE_BIND_BUFFER_MEMORY_INFO,
         .buffer = buf_a,
         .memory = buf_mem,
         .memoryOffset = 0,
      },
      {
         .sType = VK_STRUCTURE_TYPE_BIND_BUFFER_MEMORY_INFO,
         .buffer = buf_b,
         .memory = buf_mem,
         .memoryOffset = 4096,
      },
   };
   CHECK(BindBufferMemory2(dev, 2, bbmis) == VK_SUCCESS);

   VkBufferView buf_view = VK_NULL_HANDLE;
   const VkBufferViewCreateInfo bvci = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_VIEW_CREATE_INFO,
      .buffer = buf_a,
      .format = VK_FORMAT_R32G32B32A32_SFLOAT,
      .offset = 0,
      .range = VK_WHOLE_SIZE,
   };
   CHECK(CreateBufferView(dev, &bvci, NULL, &buf_view) == VK_SUCCESS);

   /* 2. Images (color RT + sampled texture), views, custom-border sampler */
   const VkImageCreateInfo rti = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
      .imageType = VK_IMAGE_TYPE_2D,
      .format = VK_FORMAT_R8G8B8A8_UNORM,
      .extent = { 64, 64, 1 },
      .mipLevels = 1,
      .arrayLayers = 1,
      .samples = VK_SAMPLE_COUNT_1_BIT,
      .tiling = VK_IMAGE_TILING_LINEAR,
      .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
               VK_IMAGE_USAGE_SAMPLED_BIT |
               VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
               VK_IMAGE_USAGE_TRANSFER_DST_BIT,
   };
   VkDeviceImageMemoryRequirements direq = {
      .sType = VK_STRUCTURE_TYPE_DEVICE_IMAGE_MEMORY_REQUIREMENTS,
      .pCreateInfo = &rti,
   };
   GetDeviceImageMemoryRequirements(dev, &direq, &mreq2);
   CHECK(mreq2.memoryRequirements.size >= 64 * 64 * 4);

   VkImage rt_img = VK_NULL_HANDLE, tex_img = VK_NULL_HANDLE;
   CHECK(CreateImage(dev, &rti, NULL, &rt_img) == VK_SUCCESS);
   CHECK(CreateImage(dev, &rti, NULL, &tex_img) == VK_SUCCESS);

   VkImageSubresource2 subres2 = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_SUBRESOURCE_2,
      .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0 },
   };
   VkSubresourceLayout2 layout2 = { .sType = VK_STRUCTURE_TYPE_SUBRESOURCE_LAYOUT_2 };
   GetImageSubresourceLayout2(dev, rt_img, &subres2, &layout2);
   CHECK(layout2.subresourceLayout.rowPitch >= 256);

   const VkMemoryAllocateInfo imai = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
      .allocationSize = mreq2.memoryRequirements.size * 2,
      .memoryTypeIndex = 0,
   };
   VkDeviceMemory img_mem = VK_NULL_HANDLE;
   CHECK(AllocateMemory(dev, &imai, NULL, &img_mem) == VK_SUCCESS);

   const VkBindImageMemoryInfo bimis[2] = {
      {
         .sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO,
         .image = rt_img,
         .memory = img_mem,
         .memoryOffset = 0,
      },
      {
         .sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO,
         .image = tex_img,
         .memory = img_mem,
         .memoryOffset = mreq2.memoryRequirements.size,
      },
   };
   CHECK(BindImageMemory2(dev, 2, bimis) == VK_SUCCESS);

   const VkImageViewCreateInfo ivci_rt = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
      .image = rt_img,
      .viewType = VK_IMAGE_VIEW_TYPE_2D,
      .format = VK_FORMAT_R8G8B8A8_UNORM,
      .subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 },
   };
   VkImageViewCreateInfo ivci_tex = ivci_rt;
   ivci_tex.image = tex_img;
   VkImageView rt_view = VK_NULL_HANDLE, tex_view = VK_NULL_HANDLE;
   CHECK(CreateImageView(dev, &ivci_rt, NULL, &rt_view) == VK_SUCCESS);
   CHECK(CreateImageView(dev, &ivci_tex, NULL, &tex_view) == VK_SUCCESS);

   const VkSamplerCustomBorderColorCreateInfoEXT cbci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_CUSTOM_BORDER_COLOR_CREATE_INFO_EXT,
      .customBorderColor.float32 = { 0.25f, 0.5f, 0.75f, 1.0f },
      .format = VK_FORMAT_R8G8B8A8_UNORM,
   };
   const VkSamplerCreateInfo sci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
      .pNext = &cbci,
      .magFilter = VK_FILTER_LINEAR,
      .minFilter = VK_FILTER_LINEAR,
      .mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR,
      .addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER,
      .addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_BORDER,
      .addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE,
      .borderColor = VK_BORDER_COLOR_FLOAT_CUSTOM_EXT,
   };
   VkSampler sampler = VK_NULL_HANDLE;
   CHECK(CreateSampler(dev, &sci, NULL, &sampler) == VK_SUCCESS);

   /* 3. Descriptor sets, shaders, graphics & compute pipelines */
   const VkDescriptorSetLayoutBinding gfx_bindings[2] = {
      {
         .binding = 0,
         .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
         .descriptorCount = 1,
         .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT,
      },
      {
         .binding = 1,
         .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC,
         .descriptorCount = 1,
         .stageFlags = VK_SHADER_STAGE_ALL,
      },
   };
   const VkDescriptorSetLayoutCreateInfo gfx_dslci = {
      .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
      .bindingCount = 2,
      .pBindings = gfx_bindings,
   };
   VkDescriptorSetLayout gfx_dsl = VK_NULL_HANDLE;
   CHECK(CreateDescriptorSetLayout(dev, &gfx_dslci, NULL, &gfx_dsl) == VK_SUCCESS);

   const VkDescriptorSetLayoutBinding cs_binding = {
      .binding = 0,
      .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
      .descriptorCount = 1,
      .stageFlags = VK_SHADER_STAGE_COMPUTE_BIT,
   };
   const VkDescriptorSetLayoutCreateInfo cs_dslci = {
      .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
      .bindingCount = 1,
      .pBindings = &cs_binding,
   };
   VkDescriptorSetLayout cs_dsl = VK_NULL_HANDLE;
   CHECK(CreateDescriptorSetLayout(dev, &cs_dslci, NULL, &cs_dsl) == VK_SUCCESS);

   const VkPushConstantRange pcr = {
      .stageFlags = VK_SHADER_STAGE_ALL,
      .offset = 0,
      .size = 16,
   };
   const VkPipelineLayoutCreateInfo gfx_plci = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
      .setLayoutCount = 1,
      .pSetLayouts = &gfx_dsl,
      .pushConstantRangeCount = 1,
      .pPushConstantRanges = &pcr,
   };
   const VkPipelineLayoutCreateInfo cs_plci = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
      .setLayoutCount = 1,
      .pSetLayouts = &cs_dsl,
      .pushConstantRangeCount = 1,
      .pPushConstantRanges = &pcr,
   };
   VkPipelineLayout gfx_pl = VK_NULL_HANDLE, cs_pl = VK_NULL_HANDLE;
   CHECK(CreatePipelineLayout(dev, &gfx_plci, NULL, &gfx_pl) == VK_SUCCESS);
   CHECK(CreatePipelineLayout(dev, &cs_plci, NULL, &cs_pl) == VK_SUCCESS);

   const VkDescriptorPoolSize pool_sizes[3] = {
      { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 },
      { VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC, 2 },
      { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 },
   };
   const VkDescriptorPoolCreateInfo dpci = {
      .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
      .maxSets = 4,
      .poolSizeCount = 3,
      .pPoolSizes = pool_sizes,
   };
   VkDescriptorPool dpool = VK_NULL_HANDLE;
   CHECK(CreateDescriptorPool(dev, &dpci, NULL, &dpool) == VK_SUCCESS);

   VkDescriptorSetLayout dsls[2] = { gfx_dsl, cs_dsl };
   VkDescriptorSet dsets[2] = { VK_NULL_HANDLE, VK_NULL_HANDLE };
   const VkDescriptorSetAllocateInfo dsai = {
      .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
      .descriptorPool = dpool,
      .descriptorSetCount = 2,
      .pSetLayouts = dsls,
   };
   CHECK(AllocateDescriptorSets(dev, &dsai, dsets) == VK_SUCCESS);

   const VkDescriptorImageInfo dii = {
      .sampler = sampler,
      .imageView = tex_view,
      .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
   };
   const VkDescriptorBufferInfo null_dbi = {
      .buffer = VK_NULL_HANDLE,
      .offset = 0,
      .range = VK_WHOLE_SIZE,
   };
   const VkDescriptorBufferInfo ssbo_dbi = {
      .buffer = buf_b,
      .offset = 0,
      .range = 4096,
   };
   const VkWriteDescriptorSet writes[3] = {
      {
         .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
         .dstSet = dsets[0],
         .dstBinding = 0,
         .descriptorCount = 1,
         .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
         .pImageInfo = &dii,
      },
      {
         .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
         .dstSet = dsets[0],
         .dstBinding = 1,
         .descriptorCount = 1,
         .descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER_DYNAMIC,
         .pBufferInfo = &null_dbi,
      },
      {
         .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
         .dstSet = dsets[1],
         .dstBinding = 0,
         .descriptorCount = 1,
         .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
         .pBufferInfo = &ssbo_dbi,
      },
   };
   UpdateDescriptorSets(dev, 3, writes, 0, NULL);

   VkShaderModule vs_mod = VK_NULL_HANDLE, fs_mod = VK_NULL_HANDLE,
                  cs_mod = VK_NULL_HANDLE;
   const VkShaderModuleCreateInfo vsm = {
      .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
      .codeSize = sizeof(vs_spv),
      .pCode = vs_spv,
   };
   const VkShaderModuleCreateInfo fsm = {
      .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
      .codeSize = sizeof(fs_spv),
      .pCode = fs_spv,
   };
   const VkShaderModuleCreateInfo csm = {
      .sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
      .codeSize = sizeof(cs_spv),
      .pCode = cs_spv,
   };
   CHECK(CreateShaderModule(dev, &vsm, NULL, &vs_mod) == VK_SUCCESS);
   CHECK(CreateShaderModule(dev, &fsm, NULL, &fs_mod) == VK_SUCCESS);
   CHECK(CreateShaderModule(dev, &csm, NULL, &cs_mod) == VK_SUCCESS);

   const VkPipelineShaderStageCreateInfo gfx_stages[2] = {
      {
         .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage = VK_SHADER_STAGE_VERTEX_BIT,
         .module = vs_mod,
         .pName = "main",
      },
      {
         .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage = VK_SHADER_STAGE_FRAGMENT_BIT,
         .module = fs_mod,
         .pName = "main",
      },
   };
   const VkVertexInputBindingDescription vbd = {
      .binding = 0,
      .stride = 16,
      .inputRate = VK_VERTEX_INPUT_RATE_VERTEX,
   };
   const VkVertexInputAttributeDescription vad = {
      .location = 0,
      .binding = 0,
      .format = VK_FORMAT_R32G32B32A32_SFLOAT,
      .offset = 0,
   };
   const VkPipelineVertexInputStateCreateInfo vis = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO,
      .vertexBindingDescriptionCount = 1,
      .pVertexBindingDescriptions = &vbd,
      .vertexAttributeDescriptionCount = 1,
      .pVertexAttributeDescriptions = &vad,
   };
   const VkPipelineInputAssemblyStateCreateInfo ias = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO,
      .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN,
   };
   const VkPipelineViewportStateCreateInfo vps = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
      .viewportCount = 1,
      .scissorCount = 1,
   };
   const VkPipelineRasterizationStateCreateInfo rs = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
      .polygonMode = VK_POLYGON_MODE_FILL,
      .cullMode = VK_CULL_MODE_NONE,
      .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
      .lineWidth = 1.0f,
   };
   const VkPipelineMultisampleStateCreateInfo ms = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
      .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT,
   };
   const VkPipelineColorBlendAttachmentState cba = {
      .colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
                        VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT,
   };
   const VkPipelineColorBlendStateCreateInfo cbs = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
      .attachmentCount = 1,
      .pAttachments = &cba,
   };
   const VkDynamicState dyn_states[2] = {
      VK_DYNAMIC_STATE_VIEWPORT,
      VK_DYNAMIC_STATE_SCISSOR,
   };
   const VkPipelineDynamicStateCreateInfo dyn_info = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
      .dynamicStateCount = 2,
      .pDynamicStates = dyn_states,
   };
   const VkFormat rt_fmt = VK_FORMAT_R8G8B8A8_UNORM;
   const VkPipelineRenderingCreateInfo rend_info = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO,
      .colorAttachmentCount = 1,
      .pColorAttachmentFormats = &rt_fmt,
   };
   const VkGraphicsPipelineCreateInfo gpci = {
      .sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO,
      .pNext = &rend_info,
      .stageCount = 2,
      .pStages = gfx_stages,
      .pVertexInputState = &vis,
      .pInputAssemblyState = &ias,
      .pViewportState = &vps,
      .pRasterizationState = &rs,
      .pMultisampleState = &ms,
      .pColorBlendState = &cbs,
      .pDynamicState = &dyn_info,
      .layout = gfx_pl,
   };
   VkPipeline gfx_pipe = VK_NULL_HANDLE;
   CHECK(CreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &gpci, NULL, &gfx_pipe) ==
         VK_SUCCESS);

   const VkComputePipelineCreateInfo cpci = {
      .sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
      .stage = {
         .sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
         .stage = VK_SHADER_STAGE_COMPUTE_BIT,
         .module = cs_mod,
         .pName = "main",
      },
      .layout = cs_pl,
   };
   VkPipeline cs_pipe = VK_NULL_HANDLE;
   CHECK(CreateComputePipelines(dev, VK_NULL_HANDLE, 1, &cpci, NULL, &cs_pipe) ==
         VK_SUCCESS);

   /* 4. Queries, Command Pool, Primary + Secondary Command Buffers */
   const VkQueryPoolCreateInfo qpci = {
      .sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO,
      .queryType = VK_QUERY_TYPE_OCCLUSION,
      .queryCount = 4,
   };
   VkQueryPool qpool = VK_NULL_HANDLE;
   CHECK(CreateQueryPool(dev, &qpci, NULL, &qpool) == VK_SUCCESS);
   ResetQueryPool(dev, qpool, 0, 4);

   const VkCommandPoolCreateInfo cmdpci = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
      .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT,
      .queueFamilyIndex = 0,
   };
   VkCommandPool cpool = VK_NULL_HANDLE;
   CHECK(CreateCommandPool(dev, &cmdpci, NULL, &cpool) == VK_SUCCESS);

   VkCommandBuffer primary = VK_NULL_HANDLE, secondary = VK_NULL_HANDLE;
   const VkCommandBufferAllocateInfo cbai_p = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
      .commandPool = cpool,
      .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
      .commandBufferCount = 1,
   };
   const VkCommandBufferAllocateInfo cbai_s = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
      .commandPool = cpool,
      .level = VK_COMMAND_BUFFER_LEVEL_SECONDARY,
      .commandBufferCount = 1,
   };
   CHECK(AllocateCommandBuffers(dev, &cbai_p, &primary) == VK_SUCCESS);
   CHECK(AllocateCommandBuffers(dev, &cbai_s, &secondary) == VK_SUCCESS);

   const VkCommandBufferInheritanceInfo inh = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_INHERITANCE_INFO,
   };
   const VkCommandBufferBeginInfo s_cbbi = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
      .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
      .pInheritanceInfo = &inh,
   };
   CHECK(BeginCommandBuffer(secondary, &s_cbbi) == VK_SUCCESS);
   CmdFillBuffer(secondary, buf_b, 0, 256, 0x12345678u);
   CHECK(EndCommandBuffer(secondary) == VK_SUCCESS);

   const VkCommandBufferBeginInfo p_cbbi = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
      .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
   };
   CHECK(BeginCommandBuffer(primary, &p_cbbi) == VK_SUCCESS);

   /* Transfer & Clear ops */
   uint32_t upd[4] = { 1, 2, 3, 4 };
   CmdUpdateBuffer(primary, buf_a, 512, sizeof(upd), upd);
   const VkBufferCopy cp_reg = { .srcOffset = 512, .dstOffset = 512, .size = 16 };
   CmdCopyBuffer(primary, buf_a, buf_b, 1, &cp_reg);
   const VkClearColorValue clear_col = { .float32 = { 0.1f, 0.2f, 0.3f, 1.0f } };
   const VkImageSubresourceRange full_range = {
      VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1
   };
   CmdClearColorImage(primary, tex_img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                      &clear_col, 1, &full_range);
   const VkBufferImageCopy bic = {
      .bufferOffset = 1024,
      .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .imageExtent = { 8, 8, 1 },
   };
   CmdCopyBufferToImage(primary, buf_a, tex_img,
                        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &bic);
   const VkImageCopy ic = {
      .srcSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .dstSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .extent = { 8, 8, 1 },
   };
   CmdCopyImage(primary, tex_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                rt_img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &ic);
   const VkImageBlit blit = {
      .srcSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .srcOffsets = { { 0, 0, 0 }, { 8, 8, 1 } },
      .dstSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .dstOffsets = { { 0, 0, 0 }, { 16, 16, 1 } },
   };
   CmdBlitImage(primary, tex_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                rt_img, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &blit,
                VK_FILTER_LINEAR);
   CmdCopyImageToBuffer(primary, rt_img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                        buf_b, 1, &bic);

   const VkMemoryBarrier2 mbar = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2,
      .srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT,
      .srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT,
      .dstStageMask = VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT |
                      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      .dstAccessMask = VK_ACCESS_2_SHADER_READ_BIT,
   };
   const VkDependencyInfo dep = {
      .sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO,
      .memoryBarrierCount = 1,
      .pMemoryBarriers = &mbar,
   };
   CmdPipelineBarrier2(primary, &dep);

   /* Graphics pass */
   const VkRenderingAttachmentInfo color_att = {
      .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
      .imageView = rt_view,
      .imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
      .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
      .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
      .clearValue.color.float32 = { 0.0f, 0.0f, 0.0f, 1.0f },
   };
   const VkRenderingInfo rend = {
      .sType = VK_STRUCTURE_TYPE_RENDERING_INFO,
      .renderArea = { { 0, 0 }, { 64, 64 } },
      .layerCount = 1,
      .colorAttachmentCount = 1,
      .pColorAttachments = &color_att,
   };
   CmdBeginRendering(primary, &rend);
   CmdBindPipeline(primary, VK_PIPELINE_BIND_POINT_GRAPHICS, gfx_pipe);
   const uint32_t dyn_off = 0;
   CmdBindDescriptorSets(primary, VK_PIPELINE_BIND_POINT_GRAPHICS, gfx_pl, 0,
                         1, &dsets[0], 1, &dyn_off);
   const float tint[4] = { 1.0f, 0.5f, 0.25f, 1.0f };
   CmdPushConstants(primary, gfx_pl, VK_SHADER_STAGE_ALL, 0, sizeof(tint), tint);
   const VkDeviceSize voff = 0;
   CmdBindVertexBuffers(primary, 0, 1, &buf_a, &voff);
   CmdBindIndexBuffer(primary, buf_a, 256, VK_INDEX_TYPE_UINT32);
   const VkViewport vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
   const VkRect2D sc = { { 0, 0 }, { 64, 64 } };
   CmdSetViewport(primary, 0, 1, &vp);
   CmdSetScissor(primary, 0, 1, &sc);
   /* M-02: vkCmdClearAttachments inside an open render pass (must NOT emit 0x45). */
   const VkClearAttachment clr_att = {
      .aspectMask = VK_IMAGE_ASPECT_COLOR_BIT,
      .colorAttachment = 0,
      .clearValue.color.float32 = { 0.2f, 0.4f, 0.6f, 1.0f },
   };
   const VkClearRect clr_rect = {
      .rect = { { 4, 4 }, { 16, 16 } },
      .baseArrayLayer = 0,
      .layerCount = 1,
   };
   CmdClearAttachments(primary, 1, &clr_att, 1, &clr_rect);

   /* M-06: Non-precise occlusion query (flags == 0) must end with matching flags. */
   CmdBeginQuery(primary, qpool, 0, 0);
   CmdDraw(primary, 3, 1, 0, 0);
   CmdDrawIndexed(primary, 3, 1, 0, 0, 0);
   CmdEndQuery(primary, qpool, 0);
   CmdEndRendering(primary);

   /* M-22: Zero-extent render area must be skipped cleanly without HW fault. */
   VkRenderingInfo zero_rend = rend;
   zero_rend.renderArea.extent.width = 0;
   CmdBeginRendering(primary, &zero_rend);
   CmdDraw(primary, 3, 1, 0, 0);
   CmdEndRendering(primary);

   /* M-20: Core VkEvent GPU set/wait/reset */
   const VkEventCreateInfo evci = { .sType = VK_STRUCTURE_TYPE_EVENT_CREATE_INFO };
   VkEvent ev = VK_NULL_HANDLE;
   CHECK(CreateEvent(dev, &evci, NULL, &ev) == VK_SUCCESS);
   CHECK(GetEventStatus(dev, ev) == VK_EVENT_RESET);
   CmdSetEvent(primary, ev, VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT);
   CmdWaitEvents(primary, 1, &ev, VK_PIPELINE_STAGE_ALL_GRAPHICS_BIT,
                 VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, NULL, 0, NULL, 0, NULL);

   /* Compute pass + secondary + M-14 GHCI 1.0 DispatchBase + timestamp */
   CmdPipelineBarrier2(primary, &dep);
   CmdExecuteCommands(primary, 1, &secondary);
   CmdBindPipeline(primary, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pipe);
   CmdBindDescriptorSets(primary, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pl, 0,
                         1, &dsets[1], 0, NULL);
   const uint32_t addend = 7;
   CmdPushConstants(primary, cs_pl, VK_SHADER_STAGE_ALL, 0, sizeof(addend),
                    &addend);
   CmdDispatchBase(primary, 3, 2, 1, 2, 1, 1);
   CmdDispatch(primary, 2, 1, 1);
   CmdWriteTimestamp2(primary, VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT, qpool, 1);

   CHECK(EndCommandBuffer(primary) == VK_SUCCESS);

   /* 5. Timeline Semaphore + Fence submission */
   const VkSemaphoreTypeCreateInfo tsci = {
      .sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO,
      .semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE,
      .initialValue = 0,
   };
   const VkSemaphoreCreateInfo semci = {
      .sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO,
      .pNext = &tsci,
   };
   VkSemaphore tl_sem = VK_NULL_HANDLE;
   CHECK(CreateSemaphore(dev, &semci, NULL, &tl_sem) == VK_SUCCESS);

   const VkFenceCreateInfo fci = { .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
   VkFence fence = VK_NULL_HANDLE;
   CHECK(CreateFence(dev, &fci, NULL, &fence) == VK_SUCCESS);

   const uint64_t sig1 = 1;
   const VkTimelineSemaphoreSubmitInfo tssi1 = {
      .sType = VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO,
      .signalSemaphoreValueCount = 1,
      .pSignalSemaphoreValues = &sig1,
   };
   const VkSubmitInfo si1 = {
      .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
      .pNext = &tssi1,
      .commandBufferCount = 1,
      .pCommandBuffers = &primary,
      .signalSemaphoreCount = 1,
      .pSignalSemaphores = &tl_sem,
   };
   CHECK(QueueSubmit(queue, 1, &si1, fence) == VK_SUCCESS);
   CHECK(WaitForFences(dev, 1, &fence, VK_TRUE, UINT64_MAX) == VK_SUCCESS);
   CHECK(GetEventStatus(dev, ev) == VK_EVENT_SET);
   CHECK(ResetEvent(dev, ev) == VK_SUCCESS);
   CHECK(GetEventStatus(dev, ev) == VK_EVENT_RESET);
   DestroyEvent(dev, ev, NULL);

   /* M-16: Overwrite descriptor referencing a temporary BO, free the temp BO,
    * then bind & submit the descriptor set (must not submit stale GEM handle). */
   {
      VkBuffer tmp_buf = VK_NULL_HANDLE;
      VkDeviceMemory tmp_mem = VK_NULL_HANDLE;
      CHECK(CreateBuffer(dev, &bci, NULL, &tmp_buf) == VK_SUCCESS);
      const VkMemoryAllocateInfo tmai = {
         .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
         .allocationSize = 4096,
         .memoryTypeIndex = 0,
      };
      CHECK(AllocateMemory(dev, &tmai, NULL, &tmp_mem) == VK_SUCCESS);
      const VkBindBufferMemoryInfo tbmi = {
         .sType = VK_STRUCTURE_TYPE_BIND_BUFFER_MEMORY_INFO,
         .buffer = tmp_buf,
         .memory = tmp_mem,
         .memoryOffset = 0,
      };
      CHECK(BindBufferMemory2(dev, 1, &tbmi) == VK_SUCCESS);
      const VkDescriptorBufferInfo dbi_tmp = { tmp_buf, 0, 4096 };
      const VkDescriptorBufferInfo dbi_live = { buf_b, 0, 4096 };
      VkWriteDescriptorSet w = {
         .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
         .dstSet = dsets[1],
         .dstBinding = 0,
         .descriptorCount = 1,
         .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
         .pBufferInfo = &dbi_tmp,
      };
      UpdateDescriptorSets(dev, 1, &w, 0, NULL);
      w.pBufferInfo = &dbi_live;
      UpdateDescriptorSets(dev, 1, &w, 0, NULL);
      DestroyBuffer(dev, tmp_buf, NULL);
      FreeMemory(dev, tmp_mem, NULL);
   }

   /* M-17: Descriptor pool with FREE_DESCRIPTOR_SET_BIT must reuse freed space. */
   {
      const VkDescriptorPoolCreateInfo fdpci = {
         .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
         .flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT,
         .maxSets = 4,
         .poolSizeCount = 1,
         .pPoolSizes = &pool_sizes[2],
      };
      VkDescriptorPool fpool = VK_NULL_HANDLE;
      CHECK(CreateDescriptorPool(dev, &fdpci, NULL, &fpool) == VK_SUCCESS);
      for (uint32_t iter = 0; iter < 80u; iter++) {
         VkDescriptorSet tmp_set = VK_NULL_HANDLE;
         const VkDescriptorSetAllocateInfo tai = {
            .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
            .descriptorPool = fpool,
            .descriptorSetCount = 1,
            .pSetLayouts = &cs_dsl,
         };
         CHECK(AllocateDescriptorSets(dev, &tai, &tmp_set) == VK_SUCCESS);
         CHECK(FreeDescriptorSets(dev, fpool, 1, &tmp_set) == VK_SUCCESS);
      }
      DestroyDescriptorPool(dev, fpool, NULL);
   }

   /* M-19: Submit 70 command buffers in one QueueSubmit (> max_chunks 64). */
   {
      VkCommandBuffer many_cbs[70];
      const VkCommandBufferAllocateInfo mai70 = {
         .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
         .commandPool = cpool,
         .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
         .commandBufferCount = 70,
      };
      CHECK(AllocateCommandBuffers(dev, &mai70, many_cbs) == VK_SUCCESS);
      for (uint32_t k = 0; k < 70u; k++) {
         CHECK(BeginCommandBuffer(many_cbs[k], &p_cbbi) == VK_SUCCESS);
         CmdFillBuffer(many_cbs[k], buf_b, 0, 16, k);
         CHECK(EndCommandBuffer(many_cbs[k]) == VK_SUCCESS);
      }
      const VkSubmitInfo si70 = {
         .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
         .commandBufferCount = 70,
         .pCommandBuffers = many_cbs,
      };
      CHECK(QueueSubmit(queue, 1, &si70, VK_NULL_HANDLE) == VK_SUCCESS);
      CHECK(QueueWaitIdle(queue) == VK_SUCCESS);
      FreeCommandBuffers(dev, cpool, 70, many_cbs);
   }

   /* M-35: Single command buffer exceeding 65,024 inline dwords (70,000+ dw)
    * with bound compute state carried across the split boundary must batch
    * cleanly without hitting -EINVAL / VK_ERROR_DEVICE_LOST. */
   {
      VkCommandBuffer big_cb = VK_NULL_HANDLE;
      const VkCommandBufferAllocateInfo bai = {
         .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
         .commandPool = cpool,
         .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
         .commandBufferCount = 1,
      };
      CHECK(AllocateCommandBuffers(dev, &bai, &big_cb) == VK_SUCCESS);
      CHECK(BeginCommandBuffer(big_cb, &p_cbbi) == VK_SUCCESS);
      CmdBindPipeline(big_cb, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pipe);
      CmdBindDescriptorSets(big_cb, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pl, 0,
                            1, &dsets[1], 0, NULL);
      for (uint32_t k = 0; k < 14000u; k++)
         CmdFillBuffer(big_cb, buf_b, 0, 16, k);
      CmdDispatch(big_cb, 1, 1, 1);
      CHECK(EndCommandBuffer(big_cb) == VK_SUCCESS);

      const VkSubmitInfo big_si = {
         .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
         .commandBufferCount = 1,
         .pCommandBuffers = &big_cb,
      };
      CHECK(QueueSubmit(queue, 1, &big_si, VK_NULL_HANDLE) == VK_SUCCESS);
      CHECK(QueueWaitIdle(queue) == VK_SUCCESS);
      FreeCommandBuffers(dev, cpool, 1, &big_cb);
   }

   /* M-38 / N-M1 / N-M2 / N-M3: Graphics pipeline with STATIC viewport/scissor
    * across multiple chunk boundaries (both across render passes and inside a
    * single long render pass), plus boundary compute dispatches. */
   {
      const VkViewport static_vp = { 0.0f, 0.0f, 64.0f, 64.0f, 0.0f, 1.0f };
      const VkRect2D static_sc = { { 0, 0 }, { 64, 64 } };
      const VkPipelineViewportStateCreateInfo static_vps = {
         .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
         .viewportCount = 1,
         .pViewports = &static_vp,
         .scissorCount = 1,
         .pScissors = &static_sc,
      };
      VkGraphicsPipelineCreateInfo static_gpci = gpci;
      static_gpci.pViewportState = &static_vps;
      static_gpci.pDynamicState = NULL;

      VkPipeline static_gfx_pipe = VK_NULL_HANDLE;
      CHECK(CreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &static_gpci, NULL,
                                    &static_gfx_pipe) == VK_SUCCESS);

      VkCommandBuffer gfx_split_cb = VK_NULL_HANDLE;
      const VkCommandBufferAllocateInfo gbai = {
         .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
         .commandPool = cpool,
         .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
         .commandBufferCount = 1,
      };
      CHECK(AllocateCommandBuffers(dev, &gbai, &gfx_split_cb) == VK_SUCCESS);
      CHECK(BeginCommandBuffer(gfx_split_cb, &p_cbbi) == VK_SUCCESS);

      /* N-M1: Bind static-viewport pipeline once, then cross chunk boundaries
       * via fills + multiple render passes. Zero-width dynamic viewport must
       * NOT overwrite the static PSO viewport on chunk reopen. */
      CmdBindPipeline(gfx_split_cb, VK_PIPELINE_BIND_POINT_GRAPHICS,
                      static_gfx_pipe);
      CmdBindDescriptorSets(gfx_split_cb, VK_PIPELINE_BIND_POINT_GRAPHICS,
                            gfx_pl, 0, 1, &dsets[0], 1, &dyn_off);
      CmdBindVertexBuffers(gfx_split_cb, 0, 1, &buf_a, &voff);
      for (uint32_t rp_i = 0; rp_i < 6u; rp_i++) {
         for (uint32_t f = 0; f < 30u; f++)
            CmdFillBuffer(gfx_split_cb, buf_b, 0, 16, rp_i * 30u + f);
         CmdBeginRendering(gfx_split_cb, &rend);
         CmdDraw(gfx_split_cb, 3, 1, 0, 0);
         CmdEndRendering(gfx_split_cb);
      }

      /* N-M3: Single render pass with 160 draws so GHCI_SHIM_MAX_INLINE_DW=512
       * must cleanly split and reopen the render pass across chunks. */
      CmdBeginRendering(gfx_split_cb, &rend);
      for (uint32_t d = 0; d < 160u; d++)
         CmdDraw(gfx_split_cb, 3, 1, 0, 0);
      CmdEndRendering(gfx_split_cb);

      /* N-M2: Sweeping fill counts before Dispatch to hit chunk-end edges
       * without splitting BIND_PIPELINE from DISPATCH. */
      CmdBindPipeline(gfx_split_cb, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pipe);
      CmdBindDescriptorSets(gfx_split_cb, VK_PIPELINE_BIND_POINT_COMPUTE,
                            cs_pl, 0, 1, &dsets[1], 0, NULL);
      for (uint32_t step = 0; step < 40u; step++) {
         for (uint32_t f = 0; f < 8u; f++)
            CmdFillBuffer(gfx_split_cb, buf_b, 0, 16, step * 8u + f);
         CmdDispatch(gfx_split_cb, 1, 1, 1);
      }

      CHECK(EndCommandBuffer(gfx_split_cb) == VK_SUCCESS);

      const VkSubmitInfo gfx_split_si = {
         .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
         .commandBufferCount = 1,
         .pCommandBuffers = &gfx_split_cb,
      };
      CHECK(QueueSubmit(queue, 1, &gfx_split_si, VK_NULL_HANDLE) == VK_SUCCESS);
      CHECK(QueueWaitIdle(queue) == VK_SUCCESS);
      FreeCommandBuffers(dev, cpool, 1, &gfx_split_cb);
      DestroyPipeline(dev, static_gfx_pipe, NULL);
   }

   /* M-33: GetMemoryFdPropertiesKHR must reject OPAQUE_FD (VUID-00674). */
   {
      VkMemoryFdPropertiesKHR bad_fd_props = {
         .sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR,
      };
      CHECK(GetMemoryFdPropertiesKHR(
               dev, VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT, 0,
               &bad_fd_props) == VK_ERROR_INVALID_EXTERNAL_HANDLE);
   }

   /* M-36: GetDeviceImageMemoryRequirements / SubresourceLayout on > 4 GiB
    * image must report true 64-bit size (4 GiB), never 0. */
   {
      const VkImageCreateInfo huge_ci = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_R32G32B32A32_SFLOAT,
         .extent = { 16384, 16384, 1 },
         .mipLevels = 1,
         .arrayLayers = 1,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
      };
      const VkDeviceImageMemoryRequirements hreq_in = {
         .sType = VK_STRUCTURE_TYPE_DEVICE_IMAGE_MEMORY_REQUIREMENTS,
         .pCreateInfo = &huge_ci,
      };
      VkMemoryRequirements2 hreq_out = {
         .sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2,
      };
      GetDeviceImageMemoryRequirements(dev, &hreq_in, &hreq_out);
      CHECK(hreq_out.memoryRequirements.size == (1ULL << 32));

      const VkImageSubresource2 hsub = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_SUBRESOURCE_2,
         .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0 },
      };
      const VkDeviceImageSubresourceInfo hsinfo = {
         .sType = VK_STRUCTURE_TYPE_DEVICE_IMAGE_SUBRESOURCE_INFO,
         .pCreateInfo = &huge_ci,
         .pSubresource = &hsub,
      };
      VkSubresourceLayout2 hlayout = {
         .sType = VK_STRUCTURE_TYPE_SUBRESOURCE_LAYOUT_2,
      };
      GetDeviceImageSubresourceLayout(dev, &hsinfo, &hlayout);
      CHECK(hlayout.subresourceLayout.rowPitch == 16384u * 16u);
      CHECK(hlayout.subresourceLayout.size == (1ULL << 32));
   }

   uint64_t val = 0;
   CHECK(GetSemaphoreCounterValue(dev, tl_sem, &val) == VK_SUCCESS);
   CHECK(val == 1);

   const VkSemaphoreWaitInfo swi = {
      .sType = VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO,
      .semaphoreCount = 1,
      .pSemaphores = &tl_sem,
      .pValues = &sig1,
   };
   CHECK(WaitSemaphores(dev, &swi, UINT64_MAX) == VK_SUCCESS);

   /* Empty sync-only chained submit waiting on 1 -> signaling 2 */
   const uint64_t wait1 = 1, sig2 = 2;
   const VkPipelineStageFlags wait_stage = VK_PIPELINE_STAGE_ALL_COMMANDS_BIT;
   const VkTimelineSemaphoreSubmitInfo tssi2 = {
      .sType = VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO,
      .waitSemaphoreValueCount = 1,
      .pWaitSemaphoreValues = &wait1,
      .signalSemaphoreValueCount = 1,
      .pSignalSemaphoreValues = &sig2,
   };
   const VkSubmitInfo si2 = {
      .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO,
      .pNext = &tssi2,
      .waitSemaphoreCount = 1,
      .pWaitSemaphores = &tl_sem,
      .pWaitDstStageMask = &wait_stage,
      .signalSemaphoreCount = 1,
      .pSignalSemaphores = &tl_sem,
   };
   CHECK(QueueSubmit(queue, 1, &si2, VK_NULL_HANDLE) == VK_SUCCESS);
   CHECK(QueueWaitIdle(queue) == VK_SUCCESS);
   CHECK(GetSemaphoreCounterValue(dev, tl_sem, &val) == VK_SUCCESS);
   CHECK(val == 2);
   CHECK(DeviceWaitIdle(dev) == VK_SUCCESS);

   /* Cleanup */
   DestroyFence(dev, fence, NULL);
   DestroySemaphore(dev, tl_sem, NULL);
   DestroyCommandPool(dev, cpool, NULL);
   DestroyQueryPool(dev, qpool, NULL);
   DestroyPipeline(dev, cs_pipe, NULL);
   DestroyPipeline(dev, gfx_pipe, NULL);
   DestroyShaderModule(dev, cs_mod, NULL);
   DestroyShaderModule(dev, fs_mod, NULL);
   DestroyShaderModule(dev, vs_mod, NULL);
   DestroyDescriptorPool(dev, dpool, NULL);
   DestroyPipelineLayout(dev, cs_pl, NULL);
   DestroyPipelineLayout(dev, gfx_pl, NULL);
   DestroyDescriptorSetLayout(dev, cs_dsl, NULL);
   DestroyDescriptorSetLayout(dev, gfx_dsl, NULL);
   DestroySampler(dev, sampler, NULL);
   DestroyImageView(dev, tex_view, NULL);
   DestroyImageView(dev, rt_view, NULL);
   DestroyImage(dev, tex_img, NULL);
   DestroyImage(dev, rt_img, NULL);
   FreeMemory(dev, img_mem, NULL);
   DestroyBufferView(dev, buf_view, NULL);
   DestroyBuffer(dev, buf_b, NULL);
   DestroyBuffer(dev, buf_a, NULL);
   FreeMemory(dev, buf_mem, NULL);
   DestroyDevice(dev, NULL);
   DestroyInstance(instance, NULL);

   if (failures)
      fprintf(stderr, "%d checks failed\n", failures);
   else
      printf("ok\n");
   return failures ? 1 : 0;
}
