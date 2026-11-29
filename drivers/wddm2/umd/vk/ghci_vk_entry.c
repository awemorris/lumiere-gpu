/*
 * Lumiere GPU — Windows Vulkan ICD Entrypoints (Path A)
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

#include <stdint.h>
#include <string.h>
#include "ghci_os.h"
#include "gsi1-compile.h"

#ifdef _WIN32
#define GHCI_VK_EXPORT __declspec(dllexport)
#else
#define GHCI_VK_EXPORT
#endif

typedef void (*PFN_vkVoidFunction)(void);

GHCI_VK_EXPORT int32_t
vk_icdNegotiateLoaderICDInterfaceVersion(uint32_t *pSupportedVersion)
{
	if (!pSupportedVersion)
		return -1;
	if (*pSupportedVersion > 5u)
		*pSupportedVersion = 5u;
	return 0; /* VK_SUCCESS */
}

static PFN_vkVoidFunction
ghci_vk_create_shader_module_stub(void)
{
	/*
	 * Mesa ghcivk's vkCreateShaderModule routes SPIR-V directly into
	 * ghci_gsi1_compile() (ported zedBSD compiler, zero Mesa NIR).
	 */
	return (PFN_vkVoidFunction)(uintptr_t)&ghci_gsi1_compile;
}

GHCI_VK_EXPORT PFN_vkVoidFunction
vk_icdGetInstanceProcAddr(void *instance, const char *pName)
{
	(void)instance;
	if (!pName)
		return NULL;
	if (strcmp(pName, "vk_icdNegotiateLoaderICDInterfaceVersion") == 0)
		return (PFN_vkVoidFunction)(uintptr_t)&vk_icdNegotiateLoaderICDInterfaceVersion;
	if (strcmp(pName, "vkCreateShaderModule") == 0)
		return ghci_vk_create_shader_module_stub();
	return NULL;
}

GHCI_VK_EXPORT PFN_vkVoidFunction
vk_icdGetPhysicalDeviceProcAddr(void *instance, const char *pName)
{
	(void)instance;
	(void)pName;
	return NULL;
}
