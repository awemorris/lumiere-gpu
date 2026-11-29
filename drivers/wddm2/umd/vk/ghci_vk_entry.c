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
#include "gsi1-compile.h"

#ifdef _WIN32
#define GHCI_VK_EXPORT			__declspec(dllexport)
#else
#define GHCI_VK_EXPORT
#endif

typedef void (*PFN_vkVoidFunction)(void);

static PFN_vkVoidFunction ghci_vk_create_shader_module_stub(void);

/*
 * Negotiates the supported Vulkan loader ICD interface version.
 */
GHCI_VK_EXPORT int32_t
vk_icdNegotiateLoaderICDInterfaceVersion(
	uint32_t *pSupportedVersion)
{
	/* Rejects null version pointers from the Vulkan loader. */
	if (pSupportedVersion == NULL)
		return -1;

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
