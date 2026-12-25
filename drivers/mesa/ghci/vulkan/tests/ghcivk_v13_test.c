/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * ghcivk_v13_test.c: exercises GHCI 1.1 / Vulkan 1.3 features against
 * libghci_noop_drm_shim.so with GHCI_SHIM_V11=1 (in both Flat+VRAM and
 * MMU+VRAM modes): Vulkan 1.3 API version, multi-heap local VRAM with
 * MEM_FW_VRAM exclusion, ASTC LDR/HDR & Y'CbCr formats, sampler minmax &
 * Y'CbCr conversion, inline uniform blocks, Buffer Device Address,
 * Extended Dynamic State 1 & 2, layered/multiview dynamic rendering with
 * D/S resolve & StoreOp=NONE, native CMD_BARRIER2, and CMD_DISPATCH_BASE.
 */

#include <dlfcn.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
   CHECK(VK_VERSION_MAJOR(inst_ver) == 1 && VK_VERSION_MINOR(inst_ver) >= 3);

   IGET(NULL, CreateInstance);
   const VkApplicationInfo app = {
      .sType = VK_STRUCTURE_TYPE_APPLICATION_INFO,
      .pApplicationName = "ghcivk_v13_test",
      .apiVersion = VK_API_VERSION_1_3,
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
   IGET(instance, GetPhysicalDeviceMemoryProperties);
   IGET(instance, GetPhysicalDeviceFormatProperties2);
   IGET(instance, EnumerateDeviceExtensionProperties);
   IGET(instance, CreateDevice);
   IGET(instance, GetDeviceProcAddr);

   uint32_t pdev_count = 1;
   VkPhysicalDevice pdev = VK_NULL_HANDLE;
   CHECK(EnumeratePhysicalDevices(instance, &pdev_count, &pdev) == VK_SUCCESS);
   CHECK(pdev != VK_NULL_HANDLE);

   const char *uma_env = getenv("GHCI_SHIM_UMA");
   bool is_uma = uma_env && atoi(uma_env) != 0;
   const char *noprof_env = getenv("GHCI_SHIM_NO_PROFILE");
   bool no_profile = noprof_env && atoi(noprof_env) != 0;
   const char *hv_env = getenv("GHCI_SHIM_HIGH_FLAT_VRAM");
   bool is_high_flat_vram = hv_env && atoi(hv_env) != 0;

   VkPhysicalDeviceProperties props;
   GetPhysicalDeviceProperties(pdev, &props);
   CHECK(VK_VERSION_MAJOR(props.apiVersion) == 1);
   /* Q-33 / M-20: Advertised Vulkan apiVersion is temporarily capped at 1.0
    * on both GHCI 1.0 and GHCI 1.1 until U-06 completes all mandatory 1.2/1.3
    * profile limits (at which point CAP2_VK13_PROFILE will advertise 1.3). */
   (void)no_profile;
   CHECK(VK_VERSION_MINOR(props.apiVersion) == 0);
   CHECK(props.limits.maxViewports == 16);
   CHECK(props.limits.maxFramebufferLayers == 256);
   CHECK(props.limits.maxColorAttachments == 8);
   CHECK(props.limits.maxSamplerAnisotropy == 1.0f);

   /* Verify Vulkan 1.1 / 1.2 / 1.3 + EDS1/EDS2 features */
   VkPhysicalDeviceExtendedDynamicState2FeaturesEXT eds2 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTENDED_DYNAMIC_STATE_2_FEATURES_EXT,
   };
   VkPhysicalDeviceExtendedDynamicStateFeaturesEXT eds1 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_EXTENDED_DYNAMIC_STATE_FEATURES_EXT,
      .pNext = &eds2,
   };
   VkPhysicalDeviceVulkan13Features vk13 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES,
      .pNext = &eds1,
   };
   VkPhysicalDeviceVulkan12Features vk12 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES,
      .pNext = &vk13,
   };
   VkPhysicalDeviceVulkan11Features vk11 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_1_FEATURES,
      .pNext = &vk12,
   };
   VkPhysicalDeviceFeatures2 f2 = {
      .sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2,
      .pNext = &vk11,
   };
   GetPhysicalDeviceFeatures2(pdev, &f2);
   CHECK(f2.features.depthBounds == VK_TRUE);
   CHECK(f2.features.multiViewport == VK_TRUE);
   CHECK(f2.features.fillModeNonSolid == VK_TRUE);
   CHECK(f2.features.textureCompressionASTC_LDR == VK_TRUE);
   CHECK(vk11.multiview == VK_TRUE);
   CHECK(vk11.samplerYcbcrConversion == VK_TRUE);
   CHECK(vk11.storageBuffer16BitAccess == VK_TRUE);
   CHECK(vk12.bufferDeviceAddress == (is_high_flat_vram ? VK_FALSE : VK_TRUE));
   CHECK(vk12.timelineSemaphore == VK_TRUE);
   CHECK(vk12.samplerFilterMinmax == VK_TRUE);
   CHECK(vk12.storageBuffer8BitAccess == VK_TRUE);
   CHECK(vk12.shaderInt8 == VK_TRUE);
   CHECK(vk12.shaderFloat16 == VK_TRUE);
   CHECK(vk12.vulkanMemoryModel == VK_TRUE);
   CHECK(vk13.dynamicRendering == VK_TRUE);
   CHECK(vk13.synchronization2 == VK_TRUE);
   CHECK(vk13.inlineUniformBlock == VK_TRUE);
   CHECK(vk13.shaderIntegerDotProduct == VK_TRUE);
   CHECK(vk13.shaderZeroInitializeWorkgroupMemory == VK_TRUE);
   CHECK(vk13.textureCompressionASTC_HDR == VK_TRUE);
   CHECK(vk13.subgroupSizeControl == VK_TRUE);
   CHECK(eds1.extendedDynamicState == VK_TRUE);
   CHECK(eds2.extendedDynamicState2 == VK_TRUE);

   /* Verify device extensions include EDS1 & EDS2 on GHCI 1.1 */
   uint32_t dext_count = 0;
   EnumerateDeviceExtensionProperties(pdev, NULL, &dext_count, NULL);
   VkExtensionProperties *dexts = calloc(dext_count, sizeof(*dexts));
   EnumerateDeviceExtensionProperties(pdev, NULL, &dext_count, dexts);
   CHECK(has_ext(dexts, dext_count, VK_EXT_EXTENDED_DYNAMIC_STATE_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_EXT_EXTENDED_DYNAMIC_STATE_2_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME) ==
         !is_high_flat_vram);
   CHECK(has_ext(dexts, dext_count, VK_EXT_TEXTURE_COMPRESSION_ASTC_HDR_EXTENSION_NAME));
   CHECK(has_ext(dexts, dext_count, VK_KHR_SAMPLER_YCBCR_CONVERSION_EXTENSION_NAME));
   free(dexts);

   /* Verify local VRAM heap (240 MiB), UMA single heap, or flat >=4GiB omitted (M-37) */
   VkPhysicalDeviceMemoryProperties mem_props;
   GetPhysicalDeviceMemoryProperties(pdev, &mem_props);
   if (is_uma || is_high_flat_vram) {
      CHECK(mem_props.memoryHeapCount == 1);
      CHECK(mem_props.memoryTypeCount == 1);
   } else {
      CHECK(mem_props.memoryHeapCount == 2);
      CHECK(mem_props.memoryTypeCount == 2);
      CHECK((mem_props.memoryHeaps[1].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT) != 0);
      CHECK(mem_props.memoryHeaps[1].size == 0x0F000000ull);
      CHECK(mem_props.memoryTypes[1].heapIndex == 1);
      CHECK(mem_props.memoryTypes[1].propertyFlags == VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
   }
   uint32_t dev_mem_type = (is_uma || is_high_flat_vram) ? 0u : 1u;

   /* Verify ASTC LDR/HDR & Y'CbCr format properties via FMT2 */
   VkFormatProperties3 fp3 = { .sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_3 };
   VkFormatProperties2 fp2 = {
      .sType = VK_STRUCTURE_TYPE_FORMAT_PROPERTIES_2,
      .pNext = &fp3,
   };
   GetPhysicalDeviceFormatProperties2(pdev, VK_FORMAT_ASTC_4x4_UNORM_BLOCK, &fp2);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_FILTER_LINEAR_BIT);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT);

   GetPhysicalDeviceFormatProperties2(pdev, VK_FORMAT_ASTC_8x8_SFLOAT_BLOCK, &fp2);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT);

   GetPhysicalDeviceFormatProperties2(pdev, VK_FORMAT_G8_B8R8_2PLANE_420_UNORM, &fp2);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_BIT);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_MIDPOINT_CHROMA_SAMPLES_BIT);
   CHECK(fp3.optimalTilingFeatures & VK_FORMAT_FEATURE_2_COSITED_CHROMA_SAMPLES_BIT);
   CHECK(fp3.optimalTilingFeatures &
         VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_YCBCR_CONVERSION_LINEAR_FILTER_BIT);

   const float qprio = 1.0f;
   const VkDeviceQueueCreateInfo qci = {
      .sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
      .queueCount = 1,
      .pQueuePriorities = &qprio,
   };
   const char *v12_exts[] = {
      VK_KHR_DYNAMIC_RENDERING_EXTENSION_NAME,
      VK_KHR_SYNCHRONIZATION_2_EXTENSION_NAME,
      VK_KHR_COPY_COMMANDS_2_EXTENSION_NAME,
      VK_KHR_MAINTENANCE_4_EXTENSION_NAME,
      VK_EXT_EXTENDED_DYNAMIC_STATE_EXTENSION_NAME,
      VK_EXT_EXTENDED_DYNAMIC_STATE_2_EXTENSION_NAME,
      VK_EXT_INLINE_UNIFORM_BLOCK_EXTENSION_NAME,
      VK_EXT_TEXTURE_COMPRESSION_ASTC_HDR_EXTENSION_NAME,
   };
   const VkDeviceCreateInfo dci = {
      .sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,
      .pNext = &vk11,
      .queueCreateInfoCount = 1,
      .pQueueCreateInfos = &qci,
      .enabledExtensionCount = no_profile ? (uint32_t)(sizeof(v12_exts) / sizeof(v12_exts[0])) : 0u,
      .ppEnabledExtensionNames = no_profile ? v12_exts : NULL,
   };
   VkDevice dev = VK_NULL_HANDLE;
   CHECK(CreateDevice(pdev, &dci, NULL, &dev) == VK_SUCCESS);
   if (!dev)
      return 1;

#define DGET(name) \
   PFN_vk##name name = (PFN_vk##name)GetDeviceProcAddr(dev, "vk" #name); \
   CHECK(name != NULL)
#define DGET_V13(name, ext_name) \
   PFN_vk##name name = (PFN_vk##name)GetDeviceProcAddr(dev, no_profile ? ("vk" #ext_name) : ("vk" #name)); \
   CHECK(name != NULL)

   DGET(DestroyDevice);
   DGET(GetDeviceQueue);
   DGET_V13(QueueSubmit2, QueueSubmit2KHR);
   DGET(QueueWaitIdle);
   DGET(AllocateMemory);
   DGET(FreeMemory);
   DGET(MapMemory);
   DGET(CreateBuffer);
   DGET(DestroyBuffer);
   DGET(BindBufferMemory);
   DGET(GetBufferDeviceAddress);
   DGET(CreateBufferView);
   DGET(DestroyBufferView);
   DGET(CreateImage);
   DGET(DestroyImage);
   DGET(GetImageMemoryRequirements);
   DGET(BindImageMemory);
   DGET(CreateImageView);
   DGET(DestroyImageView);
   DGET(CreateSampler);
   DGET(DestroySampler);
   DGET(CreateSamplerYcbcrConversion);
   DGET(DestroySamplerYcbcrConversion);
   DGET(CreateDescriptorSetLayout);
   DGET(DestroyDescriptorSetLayout);
   DGET(CreatePipelineLayout);
   DGET(DestroyPipelineLayout);
   DGET(CreateDescriptorPool);
   DGET(DestroyDescriptorPool);
   DGET(AllocateDescriptorSets);
   DGET(UpdateDescriptorSets);
   DGET(CreateShaderModule);
   DGET(DestroyShaderModule);
   DGET(CreateGraphicsPipelines);
   DGET(CreateComputePipelines);
   DGET(DestroyPipeline);
   DGET(CreateCommandPool);
   DGET(DestroyCommandPool);
   DGET(AllocateCommandBuffers);
   DGET(BeginCommandBuffer);
   DGET(EndCommandBuffer);
   DGET_V13(CmdBeginRendering, CmdBeginRenderingKHR);
   DGET_V13(CmdEndRendering, CmdEndRenderingKHR);
   DGET(CmdBindPipeline);
   DGET(CmdBindDescriptorSets);
   DGET_V13(CmdBindVertexBuffers2, CmdBindVertexBuffers2EXT);
   DGET_V13(CmdSetViewportWithCount, CmdSetViewportWithCountEXT);
   DGET_V13(CmdSetScissorWithCount, CmdSetScissorWithCountEXT);
   DGET_V13(CmdSetCullMode, CmdSetCullModeEXT);
   DGET_V13(CmdSetFrontFace, CmdSetFrontFaceEXT);
   DGET_V13(CmdSetPrimitiveTopology, CmdSetPrimitiveTopologyEXT);
   DGET_V13(CmdSetDepthTestEnable, CmdSetDepthTestEnableEXT);
   DGET_V13(CmdSetDepthWriteEnable, CmdSetDepthWriteEnableEXT);
   DGET_V13(CmdSetDepthCompareOp, CmdSetDepthCompareOpEXT);
   DGET_V13(CmdSetDepthBoundsTestEnable, CmdSetDepthBoundsTestEnableEXT);
   DGET(CmdSetDepthBounds);
   DGET_V13(CmdSetStencilTestEnable, CmdSetStencilTestEnableEXT);
   DGET_V13(CmdSetStencilOp, CmdSetStencilOpEXT);
   DGET_V13(CmdSetRasterizerDiscardEnable, CmdSetRasterizerDiscardEnableEXT);
   DGET_V13(CmdSetDepthBiasEnable, CmdSetDepthBiasEnableEXT);
   DGET_V13(CmdSetPrimitiveRestartEnable, CmdSetPrimitiveRestartEnableEXT);
   DGET(CmdDraw);
   DGET(CmdDispatchBase);
   DGET(CmdCopyBuffer);
   DGET_V13(CmdCopyBufferToImage2, CmdCopyBufferToImage2KHR);
   DGET_V13(CmdBlitImage2, CmdBlitImage2KHR);
   DGET_V13(CmdResolveImage2, CmdResolveImage2KHR);
   DGET_V13(CmdPipelineBarrier2, CmdPipelineBarrier2KHR);
   DGET(CreateSemaphore);
   DGET(DestroySemaphore);
   DGET(GetSemaphoreCounterValue);
   DGET(CreateFence);
   DGET(DestroyFence);
   DGET(WaitForFences);

   VkQueue queue = VK_NULL_HANDLE;
   GetDeviceQueue(dev, 0, 0, &queue);
   CHECK(queue != VK_NULL_HANDLE);

   /* 1. Host + Local VRAM buffers & Buffer Device Address */
   const VkBufferCreateInfo bci = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,
      .size = 4096,
      .usage = VK_BUFFER_USAGE_VERTEX_BUFFER_BIT |
               VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
               VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
               VK_BUFFER_USAGE_TRANSFER_DST_BIT |
               VK_BUFFER_USAGE_UNIFORM_TEXEL_BUFFER_BIT |
               VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
   };
   VkBuffer host_buf = VK_NULL_HANDLE, vram_buf = VK_NULL_HANDLE;
   CHECK(CreateBuffer(dev, &bci, NULL, &host_buf) == VK_SUCCESS);
   CHECK(CreateBuffer(dev, &bci, NULL, &vram_buf) == VK_SUCCESS);

   const VkMemoryAllocateFlagsInfo mafi = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO,
      .flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT,
   };
   const VkMemoryAllocateInfo mai_host = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
      .pNext = &mafi,
      .allocationSize = 4096,
      .memoryTypeIndex = 0,
   };
   const VkMemoryAllocateInfo mai_vram = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
      .pNext = &mafi,
      .allocationSize = 4096,
      .memoryTypeIndex = dev_mem_type,
   };
   VkDeviceMemory host_mem = VK_NULL_HANDLE, vram_mem = VK_NULL_HANDLE;
   CHECK(AllocateMemory(dev, &mai_host, NULL, &host_mem) == VK_SUCCESS);
   CHECK(AllocateMemory(dev, &mai_vram, NULL, &vram_mem) == VK_SUCCESS);

   /* Local VRAM BO must reject host mmap when VRAM heap is present */
   if (!is_uma && !is_high_flat_vram) {
      void *bad_map = NULL;
      CHECK(MapMemory(dev, vram_mem, 0, 4096, 0, &bad_map) != VK_SUCCESS);
   }

   CHECK(BindBufferMemory(dev, host_buf, host_mem, 0) == VK_SUCCESS);
   CHECK(BindBufferMemory(dev, vram_buf, vram_mem, 0) == VK_SUCCESS);

   const VkBufferDeviceAddressInfo bdai_host = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO,
      .buffer = host_buf,
   };
   const VkBufferDeviceAddressInfo bdai_vram = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO,
      .buffer = vram_buf,
   };
   VkDeviceAddress host_bda = GetBufferDeviceAddress(dev, &bdai_host);
   VkDeviceAddress vram_bda = GetBufferDeviceAddress(dev, &bdai_vram);
   CHECK(host_bda != 0);
   CHECK(vram_bda != 0);
   CHECK(host_bda != vram_bda);

   /* Native GHCI 1.1 TEXEL_BUFFER view */
   const VkBufferViewCreateInfo bvci = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_VIEW_CREATE_INFO,
      .buffer = host_buf,
      .format = VK_FORMAT_R32G32B32A32_SFLOAT,
      .offset = 0,
      .range = VK_WHOLE_SIZE,
   };
   VkBufferView bview = VK_NULL_HANDLE;
   CHECK(CreateBufferView(dev, &bvci, NULL, &bview) == VK_SUCCESS);

   /* 2. ASTC + Y'CbCr images, MinMax + Y'CbCr samplers, Layered RT + MSAA D/S */
   const VkImageCreateInfo astc_ci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
      .imageType = VK_IMAGE_TYPE_2D,
      .format = VK_FORMAT_ASTC_4x4_UNORM_BLOCK,
      .extent = { 64, 64, 1 },
      .mipLevels = 1,
      .arrayLayers = 1,
      .samples = VK_SAMPLE_COUNT_1_BIT,
      .tiling = VK_IMAGE_TILING_OPTIMAL,
      .usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
   };
   VkImage astc_img = VK_NULL_HANDLE;
   CHECK(CreateImage(dev, &astc_ci, NULL, &astc_img) == VK_SUCCESS);
   VkMemoryRequirements astc_req;
   GetImageMemoryRequirements(dev, astc_img, &astc_req);
   CHECK(astc_req.size >= 4096);
   CHECK(astc_req.memoryTypeBits == ((is_uma || is_high_flat_vram) ? 1u : 3u));

   const VkImageCreateInfo yuv_ci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
      .imageType = VK_IMAGE_TYPE_2D,
      .format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM,
      .extent = { 64, 64, 1 },
      .mipLevels = 1,
      .arrayLayers = 1,
      .samples = VK_SAMPLE_COUNT_1_BIT,
      .tiling = VK_IMAGE_TILING_OPTIMAL,
      .usage = VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT,
   };
   VkImage yuv_img = VK_NULL_HANDLE;
   CHECK(CreateImage(dev, &yuv_ci, NULL, &yuv_img) == VK_SUCCESS);
   VkMemoryRequirements yuv_req;
   GetImageMemoryRequirements(dev, yuv_img, &yuv_req);
   CHECK(yuv_req.size >= 6144);

   /* M-10: Exercise non-identity Y'CbCr component swizzles (R->G, G->B, B->R, A->ONE). */
   const VkSamplerYcbcrConversionCreateInfo ycci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_CREATE_INFO,
      .format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM,
      .ycbcrModel = VK_SAMPLER_YCBCR_MODEL_CONVERSION_YCBCR_709,
      .ycbcrRange = VK_SAMPLER_YCBCR_RANGE_ITU_NARROW,
      .components = {
         .r = VK_COMPONENT_SWIZZLE_G,
         .g = VK_COMPONENT_SWIZZLE_B,
         .b = VK_COMPONENT_SWIZZLE_R,
         .a = VK_COMPONENT_SWIZZLE_ONE,
      },
      .xChromaOffset = VK_CHROMA_LOCATION_MIDPOINT,
      .yChromaOffset = VK_CHROMA_LOCATION_MIDPOINT,
      .chromaFilter = VK_FILTER_LINEAR,
   };
   VkSamplerYcbcrConversion yconv = VK_NULL_HANDLE;
   CHECK(CreateSamplerYcbcrConversion(dev, &ycci, NULL, &yconv) == VK_SUCCESS);

   const VkSamplerYcbcrConversionInfo yci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO,
      .conversion = yconv,
   };
   const VkSamplerCreateInfo ysci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
      .pNext = &yci,
      .magFilter = VK_FILTER_LINEAR,
      .minFilter = VK_FILTER_LINEAR,
   };
   VkSampler yuv_sampler = VK_NULL_HANDLE;
   CHECK(CreateSampler(dev, &ysci, NULL, &yuv_sampler) == VK_SUCCESS);

   const VkSamplerReductionModeCreateInfo rci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_REDUCTION_MODE_CREATE_INFO,
      .reductionMode = VK_SAMPLER_REDUCTION_MODE_MAX,
   };
   const VkSamplerCreateInfo mmsci = {
      .sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO,
      .pNext = &rci,
      .magFilter = VK_FILTER_LINEAR,
      .minFilter = VK_FILTER_LINEAR,
   };
   VkSampler minmax_sampler = VK_NULL_HANDLE;
   CHECK(CreateSampler(dev, &mmsci, NULL, &minmax_sampler) == VK_SUCCESS);

   /* Layered RT + MSAA D/S + D/S resolve target */
   const VkImageCreateInfo rt_ci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
      .imageType = VK_IMAGE_TYPE_2D,
      .format = VK_FORMAT_R8G8B8A8_UNORM,
      .extent = { 32, 32, 1 },
      .mipLevels = 1,
      .arrayLayers = 4,
      .samples = VK_SAMPLE_COUNT_1_BIT,
      .tiling = VK_IMAGE_TILING_LINEAR,
      .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT,
   };
   VkImage rt_img = VK_NULL_HANDLE;
   CHECK(CreateImage(dev, &rt_ci, NULL, &rt_img) == VK_SUCCESS);

   const VkImageCreateInfo ds_msaa_ci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
      .imageType = VK_IMAGE_TYPE_2D,
      .format = VK_FORMAT_D24_UNORM_S8_UINT,
      .extent = { 32, 32, 1 },
      .mipLevels = 1,
      .arrayLayers = 4,
      .samples = VK_SAMPLE_COUNT_4_BIT,
      .tiling = VK_IMAGE_TILING_LINEAR,
      .usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
   };
   VkImage ds_msaa_img = VK_NULL_HANDLE, ds_res_img = VK_NULL_HANDLE;
   CHECK(CreateImage(dev, &ds_msaa_ci, NULL, &ds_msaa_img) == VK_SUCCESS);
   VkImageCreateInfo ds_res_ci = ds_msaa_ci;
   ds_res_ci.samples = VK_SAMPLE_COUNT_1_BIT;
   CHECK(CreateImage(dev, &ds_res_ci, NULL, &ds_res_img) == VK_SUCCESS);

   VkMemoryRequirements rt_req, ds_req, dsr_req;
   GetImageMemoryRequirements(dev, rt_img, &rt_req);
   GetImageMemoryRequirements(dev, ds_msaa_img, &ds_req);
   GetImageMemoryRequirements(dev, ds_res_img, &dsr_req);
   VkDeviceSize off_yuv = (rt_req.size + 4095) & ~4095ull;
   VkDeviceSize off_ds = (off_yuv + yuv_req.size + 4095) & ~4095ull;
   VkDeviceSize off_dsr = (off_ds + ds_req.size + 4095) & ~4095ull;
   VkDeviceSize total_img_sz = off_dsr + dsr_req.size;
   const VkMemoryAllocateInfo img_mai = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
      .allocationSize = total_img_sz,
      .memoryTypeIndex = dev_mem_type,
   };
   VkDeviceMemory img_mem = VK_NULL_HANDLE;
   CHECK(AllocateMemory(dev, &img_mai, NULL, &img_mem) == VK_SUCCESS);
   CHECK(BindImageMemory(dev, rt_img, img_mem, 0) == VK_SUCCESS);
   CHECK(BindImageMemory(dev, yuv_img, img_mem, off_yuv) == VK_SUCCESS);
   CHECK(BindImageMemory(dev, ds_msaa_img, img_mem, off_ds) == VK_SUCCESS);
   CHECK(BindImageMemory(dev, ds_res_img, img_mem, off_dsr) == VK_SUCCESS);

   const VkImageViewCreateInfo rt_vci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
      .image = rt_img,
      .viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY,
      .format = VK_FORMAT_R8G8B8A8_UNORM,
      .subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 4 },
   };
   const VkImageViewCreateInfo yuv_vci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
      .pNext = &yci,
      .image = yuv_img,
      .viewType = VK_IMAGE_VIEW_TYPE_2D,
      .format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM,
      .subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 },
   };
   const VkImageViewCreateInfo ds_vci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO,
      .image = ds_msaa_img,
      .viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY,
      .format = VK_FORMAT_D24_UNORM_S8_UINT,
      .subresourceRange = {
         VK_IMAGE_ASPECT_DEPTH_BIT | VK_IMAGE_ASPECT_STENCIL_BIT, 0, 1, 0, 4
      },
   };
   /* M-12: Non-zero baseArrayLayer on D/S resolve view (HW reserved field must be 0). */
   VkImageViewCreateInfo dsr_vci = ds_vci;
   dsr_vci.image = ds_res_img;
   dsr_vci.subresourceRange.baseArrayLayer = 1;
   dsr_vci.subresourceRange.layerCount = 3;
   VkImageView rt_view = VK_NULL_HANDLE, yuv_view = VK_NULL_HANDLE,
               ds_view = VK_NULL_HANDLE, dsr_view = VK_NULL_HANDLE;
   CHECK(CreateImageView(dev, &rt_vci, NULL, &rt_view) == VK_SUCCESS);
   CHECK(CreateImageView(dev, &yuv_vci, NULL, &yuv_view) == VK_SUCCESS);
   CHECK(CreateImageView(dev, &ds_vci, NULL, &ds_view) == VK_SUCCESS);
   CHECK(CreateImageView(dev, &dsr_vci, NULL, &dsr_view) == VK_SUCCESS);

   /* 3. Inline Uniform Block + Y'CbCr combined image sampler descriptors */
   const VkDescriptorSetLayoutBinding gfx_bindings[2] = {
      {
         .binding = 0,
         .descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
         .descriptorCount = 1,
         .stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT,
         .pImmutableSamplers = &yuv_sampler,
      },
      {
         .binding = 1,
         .descriptorType = VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK,
         .descriptorCount = 64,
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

   const VkDescriptorPoolInlineUniformBlockCreateInfo iub_pool_ci = {
      .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_INLINE_UNIFORM_BLOCK_CREATE_INFO,
      .maxInlineUniformBlockBindings = 4,
   };
   const VkDescriptorPoolSize pool_sizes[3] = {
      { VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 },
      { VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK, 128 },
      { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 },
   };
   const VkDescriptorPoolCreateInfo dpci = {
      .sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
      .pNext = &iub_pool_ci,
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

   uint32_t inline_vals[16];
   for (uint32_t i = 0; i < 16; i++)
      inline_vals[i] = 0x100u + i;
   const VkWriteDescriptorSetInlineUniformBlock iub_write = {
      .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_INLINE_UNIFORM_BLOCK,
      .dataSize = sizeof(inline_vals),
      .pData = inline_vals,
   };
   const VkDescriptorImageInfo yuv_dii = {
      .imageView = yuv_view,
      .imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
   };
   const VkDescriptorBufferInfo ssbo_dbi = {
      .buffer = vram_buf,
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
         .pImageInfo = &yuv_dii,
      },
      {
         .sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,
         .pNext = &iub_write,
         .dstSet = dsets[0],
         .dstBinding = 1,
         .descriptorCount = sizeof(inline_vals),
         .descriptorType = VK_DESCRIPTOR_TYPE_INLINE_UNIFORM_BLOCK,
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

   /* 4. Graphics pipeline with EDS1/EDS2 + non-solid polygon mode, & compute */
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
      .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST,
   };
   const VkPipelineViewportStateCreateInfo vps = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO,
   };
   const VkPipelineRasterizationStateCreateInfo rs = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO,
      .polygonMode = VK_POLYGON_MODE_LINE,
      .cullMode = VK_CULL_MODE_NONE,
      .frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE,
      .lineWidth = 2.0f,
   };
   const VkPipelineMultisampleStateCreateInfo ms = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO,
      .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT,
   };
   const VkPipelineColorBlendAttachmentState cba = {
      .colorWriteMask = 0xFu,
   };
   const VkPipelineColorBlendStateCreateInfo cbs = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO,
      .attachmentCount = 1,
      .pAttachments = &cba,
   };
   const VkDynamicState dyn_states[] = {
      VK_DYNAMIC_STATE_VIEWPORT_WITH_COUNT,
      VK_DYNAMIC_STATE_SCISSOR_WITH_COUNT,
      VK_DYNAMIC_STATE_CULL_MODE,
      VK_DYNAMIC_STATE_FRONT_FACE,
      VK_DYNAMIC_STATE_PRIMITIVE_TOPOLOGY,
      VK_DYNAMIC_STATE_VERTEX_INPUT_BINDING_STRIDE,
      VK_DYNAMIC_STATE_DEPTH_TEST_ENABLE,
      VK_DYNAMIC_STATE_DEPTH_WRITE_ENABLE,
      VK_DYNAMIC_STATE_DEPTH_COMPARE_OP,
      VK_DYNAMIC_STATE_DEPTH_BOUNDS_TEST_ENABLE,
      VK_DYNAMIC_STATE_DEPTH_BOUNDS,
      VK_DYNAMIC_STATE_STENCIL_TEST_ENABLE,
      VK_DYNAMIC_STATE_STENCIL_OP,
      VK_DYNAMIC_STATE_RASTERIZER_DISCARD_ENABLE,
      VK_DYNAMIC_STATE_DEPTH_BIAS_ENABLE,
      VK_DYNAMIC_STATE_PRIMITIVE_RESTART_ENABLE,
   };
   const VkPipelineDynamicStateCreateInfo dyn_info = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO,
      .dynamicStateCount = sizeof(dyn_states) / sizeof(dyn_states[0]),
      .pDynamicStates = dyn_states,
   };
   const VkFormat rt_fmt = VK_FORMAT_R8G8B8A8_UNORM;
   const VkPipelineRenderingCreateInfo rend_info = {
      .sType = VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO,
      .viewMask = 0x3u,
      .colorAttachmentCount = 1,
      .pColorAttachmentFormats = &rt_fmt,
      .depthAttachmentFormat = VK_FORMAT_D24_UNORM_S8_UINT,
      .stencilAttachmentFormat = VK_FORMAT_D24_UNORM_S8_UINT,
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

   /* M-07: Depth-only graphics pipeline (VS only, NO FS, rasterizer discard OFF)
    * must attach the null fragment shader so fs_code_va != 0. */
   VkGraphicsPipelineCreateInfo depth_gpci = gpci;
   depth_gpci.stageCount = 1;
   VkPipeline depth_pipe = VK_NULL_HANDLE;
   CHECK(CreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &depth_gpci, NULL, &depth_pipe) ==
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

   /* 5. Record Vulkan 1.3 commands & submit via QueueSubmit2 + Timeline Semaphore */
   const VkCommandPoolCreateInfo cmdpci = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
      .queueFamilyIndex = 0,
   };
   VkCommandPool cpool = VK_NULL_HANDLE;
   CHECK(CreateCommandPool(dev, &cmdpci, NULL, &cpool) == VK_SUCCESS);

   VkCommandBuffer cmd = VK_NULL_HANDLE;
   const VkCommandBufferAllocateInfo cbai = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
      .commandPool = cpool,
      .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
      .commandBufferCount = 1,
   };
   CHECK(AllocateCommandBuffers(dev, &cbai, &cmd) == VK_SUCCESS);

   const VkCommandBufferBeginInfo cbbi = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
      .flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
   };
   CHECK(BeginCommandBuffer(cmd, &cbbi) == VK_SUCCESS);

   /* Host -> Local VRAM transfer (exercises flat+VRAM direct copy or MMU copy) */
   const VkBufferCopy cp_reg = { .srcOffset = 0, .dstOffset = 0, .size = 1024 };
   CmdCopyBuffer(cmd, host_buf, vram_buf, 1, &cp_reg);

   /* M-11: Multi-planar BufferToImage copy to chroma PLANE_1_BIT */
   const VkBufferImageCopy2 yuv_copy_reg = {
      .sType = VK_STRUCTURE_TYPE_BUFFER_IMAGE_COPY_2,
      .bufferOffset = 0,
      .imageSubresource = { VK_IMAGE_ASPECT_PLANE_1_BIT, 0, 0, 1 },
      .imageExtent = { 32, 32, 1 },
   };
   const VkCopyBufferToImageInfo2 yuv_b2i = {
      .sType = VK_STRUCTURE_TYPE_COPY_BUFFER_TO_IMAGE_INFO_2,
      .srcBuffer = host_buf,
      .dstImage = yuv_img,
      .dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
      .regionCount = 1,
      .pRegions = &yuv_copy_reg,
   };
   CmdCopyBufferToImage2(cmd, &yuv_b2i);

   /* M-15 & M-13: Integer MSAA resolve (Sample Zero) and integer blit (NEAREST) */
   const VkImageCreateInfo int_msaa_ci = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
      .imageType = VK_IMAGE_TYPE_2D,
      .format = VK_FORMAT_R8G8B8A8_UINT,
      .extent = { 16, 16, 1 },
      .mipLevels = 1,
      .arrayLayers = 1,
      .samples = VK_SAMPLE_COUNT_4_BIT,
      .tiling = VK_IMAGE_TILING_LINEAR,
      .usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
   };
   VkImageCreateInfo int_dst_ci = int_msaa_ci;
   int_dst_ci.samples = VK_SAMPLE_COUNT_1_BIT;
   int_dst_ci.usage = VK_IMAGE_USAGE_TRANSFER_SRC_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
   VkImage int_msaa = VK_NULL_HANDLE, int_dst = VK_NULL_HANDLE;
   CHECK(CreateImage(dev, &int_msaa_ci, NULL, &int_msaa) == VK_SUCCESS);
   CHECK(CreateImage(dev, &int_dst_ci, NULL, &int_dst) == VK_SUCCESS);
   VkMemoryRequirements im_req, id_req;
   GetImageMemoryRequirements(dev, int_msaa, &im_req);
   GetImageMemoryRequirements(dev, int_dst, &id_req);
   const VkMemoryAllocateInfo int_mai = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
      .allocationSize = ((im_req.size + 4095) & ~4095ull) + id_req.size,
      .memoryTypeIndex = dev_mem_type,
   };
   VkDeviceMemory int_mem = VK_NULL_HANDLE;
   CHECK(AllocateMemory(dev, &int_mai, NULL, &int_mem) == VK_SUCCESS);
   CHECK(BindImageMemory(dev, int_msaa, int_mem, 0) == VK_SUCCESS);
   CHECK(BindImageMemory(dev, int_dst, int_mem, (im_req.size + 4095) & ~4095ull) == VK_SUCCESS);

   const VkImageResolve2 int_res_reg = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_RESOLVE_2,
      .srcSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .dstSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .extent = { 16, 16, 1 },
   };
   const VkResolveImageInfo2 int_res_info = {
      .sType = VK_STRUCTURE_TYPE_RESOLVE_IMAGE_INFO_2,
      .srcImage = int_msaa,
      .srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
      .dstImage = int_dst,
      .dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
      .regionCount = 1,
      .pRegions = &int_res_reg,
   };
   CmdResolveImage2(cmd, &int_res_info);

   const VkImageBlit2 int_blit_reg = {
      .sType = VK_STRUCTURE_TYPE_IMAGE_BLIT_2,
      .srcSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .srcOffsets = { { 0, 0, 0 }, { 8, 8, 1 } },
      .dstSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 },
      .dstOffsets = { { 0, 0, 0 }, { 16, 16, 1 } },
   };
   const VkBlitImageInfo2 int_blit_info = {
      .sType = VK_STRUCTURE_TYPE_BLIT_IMAGE_INFO_2,
      .srcImage = int_dst,
      .srcImageLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
      .dstImage = int_dst,
      .dstImageLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
      .regionCount = 1,
      .pRegions = &int_blit_reg,
      .filter = VK_FILTER_LINEAR,
   };
   CmdBlitImage2(cmd, &int_blit_info);

   /* Native CMD_BARRIER2 (0x38) */
   const VkMemoryBarrier2 mbar2 = {
      .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2,
      .srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT,
      .srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT,
      .dstStageMask = VK_PIPELINE_STAGE_2_VERTEX_ATTRIBUTE_INPUT_BIT |
                      VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT,
      .dstAccessMask = VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT |
                       VK_ACCESS_2_SHADER_STORAGE_READ_BIT,
   };
   const VkDependencyInfo dep2 = {
      .sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO,
      .memoryBarrierCount = 1,
      .pMemoryBarriers = &mbar2,
   };
   CmdPipelineBarrier2(cmd, &dep2);

   /* Layered + Multiview Dynamic Rendering with D/S resolve & StoreOp=NONE */
   const VkRenderingAttachmentInfo color_att = {
      .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
      .imageView = rt_view,
      .imageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
      .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
      .storeOp = VK_ATTACHMENT_STORE_OP_NONE,
      .clearValue.color.float32 = { 0.0f, 0.25f, 0.5f, 1.0f },
   };
   const VkRenderingAttachmentInfo depth_att = {
      .sType = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
      .imageView = ds_view,
      .imageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
      .resolveMode = VK_RESOLVE_MODE_MIN_BIT,
      .resolveImageView = dsr_view,
      .resolveImageLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL,
      .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR,
      .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
      .clearValue.depthStencil = { 1.0f, 0 },
   };
   /* M-08: Multiview with layerCount=1 (Vulkan ignores layerCount when viewMask!=0)
    * and viewMask=0x5 (views 0 and 2 -> HW layers must be >= 3). */
   const VkRenderingInfo rinfo = {
      .sType = VK_STRUCTURE_TYPE_RENDERING_INFO,
      .renderArea = { { 0, 0 }, { 32, 32 } },
      .layerCount = 1,
      .viewMask = 0x5u,
      .colorAttachmentCount = 1,
      .pColorAttachments = &color_att,
      .pDepthAttachment = &depth_att,
      .pStencilAttachment = &depth_att,
   };
   CmdBeginRendering(cmd, &rinfo);
   CmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, gfx_pipe);
   CmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, gfx_pl, 0,
                         1, &dsets[0], 0, NULL);

   const VkViewport vps2[2] = {
      { 0.0f, 0.0f, 16.0f, 32.0f, 0.0f, 1.0f },
      { 16.0f, 0.0f, 16.0f, 32.0f, 0.0f, 1.0f },
   };
   const VkRect2D scs2[2] = {
      { { 0, 0 }, { 16, 32 } },
      { { 16, 0 }, { 16, 32 } },
   };
   CmdSetViewportWithCount(cmd, 2, vps2);
   CmdSetScissorWithCount(cmd, 2, scs2);
   CmdSetCullMode(cmd, VK_CULL_MODE_BACK_BIT);
   CmdSetFrontFace(cmd, VK_FRONT_FACE_CLOCKWISE);
   CmdSetPrimitiveTopology(cmd, VK_PRIMITIVE_TOPOLOGY_TRIANGLE_FAN);
   CmdSetDepthTestEnable(cmd, VK_TRUE);
   CmdSetDepthWriteEnable(cmd, VK_TRUE);
   CmdSetDepthCompareOp(cmd, VK_COMPARE_OP_LESS_OR_EQUAL);
   CmdSetDepthBoundsTestEnable(cmd, VK_TRUE);
   CmdSetDepthBounds(cmd, 0.1f, 0.9f);
   CmdSetStencilTestEnable(cmd, VK_TRUE);
   CmdSetStencilOp(cmd, VK_STENCIL_FACE_FRONT_AND_BACK,
                   VK_STENCIL_OP_KEEP, VK_STENCIL_OP_REPLACE,
                   VK_STENCIL_OP_KEEP, VK_COMPARE_OP_ALWAYS);
   CmdSetRasterizerDiscardEnable(cmd, VK_FALSE);
   CmdSetDepthBiasEnable(cmd, VK_FALSE);
   CmdSetPrimitiveRestartEnable(cmd, VK_FALSE);

   const VkDeviceSize voff = 0, vsize = 4096, vstride = 32;
   CmdBindVertexBuffers2(cmd, 0, 1, &vram_buf, &voff, &vsize, &vstride);
   CmdDraw(cmd, 4, 1, 0, 0);
   /* M-07: Bind and draw with depth-only pipeline (null FS) */
   CmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, depth_pipe);
   CmdSetRasterizerDiscardEnable(cmd, VK_FALSE);
   CmdDraw(cmd, 3, 1, 0, 0);
   CmdEndRendering(cmd);

   /* Native CMD_DISPATCH_BASE (0x2F) */
   CmdPipelineBarrier2(cmd, &dep2);
   CmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pipe);
   CmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_COMPUTE, cs_pl, 0,
                         1, &dsets[1], 0, NULL);
   CmdDispatchBase(cmd, 2, 1, 0, 4, 2, 1);

   CHECK(EndCommandBuffer(cmd) == VK_SUCCESS);

   /* Timeline semaphore + QueueSubmit2 */
   const VkSemaphoreTypeCreateInfo tsci = {
      .sType = VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO,
      .semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE,
      .initialValue = 10,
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

   const VkCommandBufferSubmitInfo cbsi = {
      .sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO,
      .commandBuffer = cmd,
   };
   const VkSemaphoreSubmitInfo ssi = {
      .sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO,
      .semaphore = tl_sem,
      .value = 11,
      .stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
   };
   const VkSubmitInfo2 si2 = {
      .sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2,
      .commandBufferInfoCount = 1,
      .pCommandBufferInfos = &cbsi,
      .signalSemaphoreInfoCount = 1,
      .pSignalSemaphoreInfos = &ssi,
   };
   CHECK(QueueSubmit2(queue, 1, &si2, fence) == VK_SUCCESS);
   CHECK(WaitForFences(dev, 1, &fence, VK_TRUE, UINT64_MAX) == VK_SUCCESS);
   CHECK(QueueWaitIdle(queue) == VK_SUCCESS);

   uint64_t val = 0;
   CHECK(GetSemaphoreCounterValue(dev, tl_sem, &val) == VK_SUCCESS);
   CHECK(val == 11);

   /* M-03 / M-38: 64-bit checked image layout boundary pairs:
    * just under GHCIVK_MAX_IMAGE_SIZE succeeds with exact size,
    * while >= 4 GiB across 2D, array, 3D, MSAA 4x, and Y'CbCr fails cleanly. */
   {
      VkImage test_img = VK_NULL_HANDLE;
      VkMemoryRequirements mr = {0};

      /* Positive 2D just under 4 GiB: 16384 x 16383 x 16 B = 4,294,705,152 B */
      const VkImageCreateInfo ok_2d = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_R32G32B32A32_SFLOAT,
         .extent = { 16384, 16383, 1 },
         .mipLevels = 1,
         .arrayLayers = 1,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &ok_2d, NULL, &test_img) == VK_SUCCESS);
      if (test_img) {
         GetImageMemoryRequirements(dev, test_img, &mr);
         CHECK(mr.size == 16384ull * 16383ull * 16ull);
         DestroyImage(dev, test_img, NULL);
         test_img = VK_NULL_HANDLE;
      }

      /* Negative 2D exact 4 GiB: 16384 x 16384 x 16 B */
      const VkImageCreateInfo huge_2d = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_R32G32B32A32_SFLOAT,
         .extent = { 16384, 16384, 1 },
         .mipLevels = 1,
         .arrayLayers = 1,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &huge_2d, NULL, &test_img) == VK_ERROR_OUT_OF_DEVICE_MEMORY);
      CHECK(test_img == VK_NULL_HANDLE);

      /* Positive array just under 4 GiB: 4096 x 4096 x 4 B x 63 layers */
      const VkImageCreateInfo ok_arr = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_R8G8B8A8_UNORM,
         .extent = { 4096, 4096, 1 },
         .mipLevels = 1,
         .arrayLayers = 63,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &ok_arr, NULL, &test_img) == VK_SUCCESS);
      if (test_img) {
         GetImageMemoryRequirements(dev, test_img, &mr);
         CHECK(mr.size == 4096ull * 4096ull * 4ull * 63ull);
         DestroyImage(dev, test_img, NULL);
         test_img = VK_NULL_HANDLE;
      }

      /* Negative array exact 4 GiB: 64 layers (and 256 layers) */
      const VkImageCreateInfo huge_arr = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_R8G8B8A8_UNORM,
         .extent = { 4096, 4096, 1 },
         .mipLevels = 1,
         .arrayLayers = 64,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &huge_arr, NULL, &test_img) == VK_ERROR_OUT_OF_DEVICE_MEMORY);
      CHECK(test_img == VK_NULL_HANDLE);

      /* Negative 3D overflow: 512 x 512 x 1024 x 16 B = 4 GiB */
      const VkImageCreateInfo huge_3d = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_3D,
         .format = VK_FORMAT_R32G32B32A32_SFLOAT,
         .extent = { 512, 512, 1024 },
         .mipLevels = 1,
         .arrayLayers = 1,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &huge_3d, NULL, &test_img) == VK_ERROR_OUT_OF_DEVICE_MEMORY);
      CHECK(test_img == VK_NULL_HANDLE);

      /* Negative MSAA 4x overflow: 8192 x 8192 x 4 samples x 16 B = 4 GiB */
      const VkImageCreateInfo huge_msaa = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_R32G32B32A32_SFLOAT,
         .extent = { 8192, 8192, 1 },
         .mipLevels = 1,
         .arrayLayers = 1,
         .samples = VK_SAMPLE_COUNT_4_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &huge_msaa, NULL, &test_img) == VK_ERROR_OUT_OF_DEVICE_MEMORY);
      CHECK(test_img == VK_NULL_HANDLE);

      /* Negative Y'CbCr overflow: 16384 x 16384 x 1.5 B x 12 layers > 4 GiB */
      const VkImageCreateInfo huge_ycbcr = {
         .sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO,
         .imageType = VK_IMAGE_TYPE_2D,
         .format = VK_FORMAT_G8_B8R8_2PLANE_420_UNORM,
         .extent = { 16384, 16384, 1 },
         .mipLevels = 1,
         .arrayLayers = 12,
         .samples = VK_SAMPLE_COUNT_1_BIT,
         .tiling = VK_IMAGE_TILING_OPTIMAL,
         .usage = VK_IMAGE_USAGE_SAMPLED_BIT,
         .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED,
      };
      CHECK(CreateImage(dev, &huge_ycbcr, NULL, &test_img) == VK_ERROR_OUT_OF_DEVICE_MEMORY);
      CHECK(test_img == VK_NULL_HANDLE);
   }

   /* Cleanup */
   DestroyFence(dev, fence, NULL);
   DestroySemaphore(dev, tl_sem, NULL);
   DestroyCommandPool(dev, cpool, NULL);
   DestroyImage(dev, int_dst, NULL);
   DestroyImage(dev, int_msaa, NULL);
   FreeMemory(dev, int_mem, NULL);
   DestroyPipeline(dev, depth_pipe, NULL);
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
   DestroyImageView(dev, dsr_view, NULL);
   DestroyImageView(dev, ds_view, NULL);
   DestroyImageView(dev, yuv_view, NULL);
   DestroyImageView(dev, rt_view, NULL);
   DestroySampler(dev, minmax_sampler, NULL);
   DestroySampler(dev, yuv_sampler, NULL);
   DestroySamplerYcbcrConversion(dev, yconv, NULL);
   DestroyImage(dev, ds_res_img, NULL);
   DestroyImage(dev, ds_msaa_img, NULL);
   DestroyImage(dev, rt_img, NULL);
   DestroyImage(dev, yuv_img, NULL);
   DestroyImage(dev, astc_img, NULL);
   FreeMemory(dev, img_mem, NULL);
   DestroyBufferView(dev, bview, NULL);
   DestroyBuffer(dev, vram_buf, NULL);
   DestroyBuffer(dev, host_buf, NULL);
   FreeMemory(dev, vram_mem, NULL);
   FreeMemory(dev, host_mem, NULL);
   DestroyDevice(dev, NULL);
   DestroyInstance(instance, NULL);

   if (failures)
      fprintf(stderr, "%d checks failed\n", failures);
   else
      printf("ok\n");
   return failures ? 1 : 0;
}
