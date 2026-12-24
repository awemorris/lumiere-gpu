/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Windows Vulkan ICD entrypoints for Path A.
 */

#include <stdint.h>
#include <string.h>

#include "ghci_os.h"
#include "ghci_kmd_umd_iface.h"
#include "gsi1-compile.h"

#ifdef _WIN32
#define GHCI_VK_EXPORT			__declspec(dllexport)
#else
#define GHCI_VK_EXPORT
#endif

#define GHCI_VK_MAKE_API_VERSION(maj, min, patch) \
	((((uint32_t)(maj)) << 22) | (((uint32_t)(min)) << 12) | ((uint32_t)(patch)))

typedef void (*PFN_vkVoidFunction)(void);

static PFN_vkVoidFunction ghci_vk_create_shader_module_stub(void);
static int32_t ghci_vk_enumerate_instance_version(uint32_t *pApiVersion);

/*
 * Returns the Vulkan API version supported for the given adapter info:
 * Vulkan 1.3 on GHCI 1.1+, Vulkan 1.2 on GHCI 1.0.
 */
GHCI_VK_EXPORT uint32_t
ghci_vk_api_version_for_adapter(
	const GhciUmdAdapterInfo *info)
{
	if (info != NULL && info->has_v11 != 0)
		return GHCI_VK_MAKE_API_VERSION(1u, 3u, 0u);
	return GHCI_VK_MAKE_API_VERSION(1u, 2u, 0u);
}

/*
 * Negotiates the supported Vulkan loader ICD interface version.
 */
GHCI_VK_EXPORT int32_t
vk_icdNegotiateLoaderICDInterfaceVersion(
	uint32_t *pSupportedVersion)
{
	/* Rejects null version pointers from the Vulkan loader (VK_ERROR_INITIALIZATION_FAILED, W-34). */
	if (pSupportedVersion == NULL)
		return -3;

	/* Caps the negotiated interface version at ICD interface version 5. */
	if (*pSupportedVersion > 5u)
		*pSupportedVersion = 5u;

	/* Succeeded: returns VK_SUCCESS. */
	return 0;
}

/*
 * Resolves ICD instance-level entrypoints requested by the Vulkan loader.
 */
GHCI_VK_EXPORT PFN_vkVoidFunction
vk_icdGetInstanceProcAddr(
	void *instance,
	const char *pName)
{
	PFN_vkVoidFunction fn;

	(void)instance;

	/* Rejects null entrypoint names. */
	if (pName == NULL)
		return NULL;

	/* Returns the ICD version negotiation entrypoint when requested. */
	if (strcmp(pName, "vk_icdNegotiateLoaderICDInterfaceVersion") == 0)
		return (PFN_vkVoidFunction)(uintptr_t)&vk_icdNegotiateLoaderICDInterfaceVersion;

	/* Reports Vulkan 1.3 instance version for unified GHCI 1.0 / 1.1 ICD. */
	if (strcmp(pName, "vkEnumerateInstanceVersion") == 0)
		return (PFN_vkVoidFunction)(uintptr_t)&ghci_vk_enumerate_instance_version;

	/* Routes vkCreateShaderModule to the ported zedBSD SPIR-V compiler. */
	if (strcmp(pName, "vkCreateShaderModule") == 0) {
		fn = ghci_vk_create_shader_module_stub();
		return fn;
	}

	/* Entrypoint is not exported by this ICD stub. */
	return NULL;
}

/*
 * Resolves ICD physical-device entrypoints requested by the Vulkan loader.
 */
GHCI_VK_EXPORT PFN_vkVoidFunction
vk_icdGetPhysicalDeviceProcAddr(
	void *instance,
	const char *pName)
{
	(void)instance;
	(void)pName;

	/* No physical-device entrypoints are exported directly yet. */
	return NULL;
}

/* Reports Vulkan 1.3.0 instance version (physical device caps to 1.2 on GHCI 1.0). */
static int32_t
ghci_vk_enumerate_instance_version(
	uint32_t *pApiVersion)
{
	if (pApiVersion == NULL)
		return -1;
	*pApiVersion = GHCI_VK_MAKE_API_VERSION(1u, 3u, 0u);
	return 0;
}

/* Returns the shader-module compiler entrypoint for vkCreateShaderModule. */
static PFN_vkVoidFunction
ghci_vk_create_shader_module_stub(void)
{
	/*
	 * Mesa ghcivk's vkCreateShaderModule routes SPIR-V directly into
	 * ghci_gsi1_compile() (ported zedBSD compiler, zero Mesa NIR).
	 */
	return (PFN_vkVoidFunction)(uintptr_t)&ghci_gsi1_compile;
}
