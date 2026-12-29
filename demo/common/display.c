/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Selects a display, a mode, a plane and a surface format, and creates the
 * full-screen surface and swapchain.
 */

#include "display.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static VkResult display_properties(VkPhysicalDevice physical, VkDisplayPropertiesKHR **properties, uint32_t *count);
static VkResult display_modes(VkPhysicalDevice physical, VkDisplayKHR display, VkDisplayModePropertiesKHR **modes, uint32_t *count);
static VkResult display_surface(VkInstance instance, VkPhysicalDevice physical, const VkDisplayPropertiesKHR *properties, uint32_t width, uint32_t height, struct demo_display *display);
static VkResult display_mode(VkPhysicalDevice physical, const VkDisplayPropertiesKHR *properties, uint32_t width, uint32_t height, VkDisplayModeKHR *mode, VkExtent2D *extent);
static VkResult display_plane(VkPhysicalDevice physical, VkDisplayKHR display, VkDisplayModeKHR mode, VkExtent2D extent, uint32_t *plane, uint32_t *stack);
static int display_plane_fits(const VkDisplayPlaneCapabilitiesKHR *capabilities, VkExtent2D extent);
static VkResult display_format(VkPhysicalDevice physical, VkSurfaceKHR surface, int srgb, VkFormat *format);

/*
 * Opens a full-screen surface on the first display of the device that takes
 * one.
 *
 * A width and height of 0 ask for the display's own preferred mode.  On
 * failure nothing is left open.
 */
VkResult
demo_display_open(
	VkInstance instance,
	VkPhysicalDevice physical,
	uint32_t width,
	uint32_t height,
	struct demo_display *display)
{
	VkDisplayPropertiesKHR *properties;
	uint32_t count;
	uint32_t index;
	VkResult error;

	/* Starts with nothing owned. */
	memset(display, 0, sizeof(*display));

	/* Lists the displays the device can reach. */
	error = display_properties(physical, &properties, &count);
	if (error != VK_SUCCESS)
		return error;

	/* Takes the first display that accepts a surface of the wanted size. */
	error = VK_ERROR_INITIALIZATION_FAILED;
	for (index = 0U; index < count; index++) {
		error = display_surface(instance, physical, &properties[index], width, height, display);
		if (error == VK_SUCCESS)
			break;
	}

	/* The display handles belong to Vulkan; only the list is released. */
	free(properties);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the caller owns a surface on one display. */
	return VK_SUCCESS;
}

/*
 * Creates the swapchain of the opened surface.
 *
 * A nonzero srgb prefers an sRGB image format, so that shader output is
 * encoded on write; otherwise a UNORM format keeps the bytes as they are.
 * FIFO presentation, which every surface offers, paces the frames.
 */
VkResult
demo_display_create_swapchain(
	VkPhysicalDevice physical,
	VkDevice device,
	uint32_t family,
	struct demo_display *display,
	int srgb)
{
	VkSurfaceCapabilitiesKHR capabilities;
	VkSwapchainCreateInfoKHR create;
	VkCompositeAlphaFlagBitsKHR alpha;
	VkBool32 supported;
	uint32_t count;
	VkResult error;

	/* The queue that renders must also be able to present. */
	supported = VK_FALSE;
	error = vkGetPhysicalDeviceSurfaceSupportKHR(physical, family, display->surface, &supported);
	if (error != VK_SUCCESS)
		return error;
	if (supported == VK_FALSE)
		return VK_ERROR_INITIALIZATION_FAILED;

	/* Reads the limits the surface puts on the swapchain. */
	error = vkGetPhysicalDeviceSurfaceCapabilitiesKHR(physical, display->surface, &capabilities);
	if (error != VK_SUCCESS)
		return error;

	/* Picks the pixel format. */
	error = display_format(physical, display->surface, srgb, &display->format);
	if (error != VK_SUCCESS)
		return error;

	/* One image more than the minimum, within the maximum. */
	count = capabilities.minImageCount + 1U;
	if (capabilities.maxImageCount != 0U && count > capabilities.maxImageCount)
		count = capabilities.maxImageCount;

	/* Opaque composition when offered, else whatever the surface offers. */
	alpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
	if ((capabilities.supportedCompositeAlpha & alpha) == 0U)
		alpha = (VkCompositeAlphaFlagBitsKHR)(capabilities.supportedCompositeAlpha & (~capabilities.supportedCompositeAlpha + 1U));

	/* Describes the swapchain at the mode's own size. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR;
	create.surface = display->surface;
	create.minImageCount = count;
	create.imageFormat = display->format;
	create.imageColorSpace = VK_COLOR_SPACE_SRGB_NONLINEAR_KHR;
	create.imageExtent.width = display->width;
	create.imageExtent.height = display->height;
	create.imageArrayLayers = 1U;
	create.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
	create.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
	create.preTransform = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
	create.compositeAlpha = alpha;
	create.presentMode = VK_PRESENT_MODE_FIFO_KHR;
	create.clipped = VK_TRUE;
	error = vkCreateSwapchainKHR(device, &create, NULL, &display->swapchain);
	if (error != VK_SUCCESS)
		return error;

	/* Sizes the image list, which may exceed the requested count. */
	count = 0U;
	error = vkGetSwapchainImagesKHR(device, display->swapchain, &count, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* A swapchain without images cannot be drawn into. */
	if (count == 0U)
		return VK_ERROR_INITIALIZATION_FAILED;

	/* Holds the image handles, which belong to the swapchain. */
	display->images = calloc(count, sizeof(*display->images));
	if (display->images == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;

	/* Reads the image handles. */
	error = vkGetSwapchainImagesKHR(device, display->swapchain, &count, display->images);
	if (error != VK_SUCCESS)
		return error;
	display->image_count = count;

	/* Succeeded: the swapchain's images can be rendered to and presented. */
	return VK_SUCCESS;
}

/*
 * Destroys the swapchain and forgets its images.
 *
 * The device must be idle with respect to the images.
 */
void
demo_display_destroy_swapchain(
	VkDevice device,
	struct demo_display *display)
{
	/* The image handles die with the swapchain. */
	free(display->images);
	display->images = NULL;
	display->image_count = 0U;

	/* A swapchain that was never made needs no destruction. */
	if (display->swapchain != VK_NULL_HANDLE)
		vkDestroySwapchainKHR(device, display->swapchain, NULL);
	display->swapchain = VK_NULL_HANDLE;

	/* Succeeded: no swapchain remains. */
	return;
}

/*
 * Destroys the swapchain and the surface, giving the display back.
 */
void
demo_display_close(
	VkInstance instance,
	VkDevice device,
	struct demo_display *display)
{
	/* The swapchain belongs to the device, if one was made. */
	if (device != VK_NULL_HANDLE)
		demo_display_destroy_swapchain(device, display);

	/* The surface belongs to the instance. */
	if (display->surface != VK_NULL_HANDLE)
		vkDestroySurfaceKHR(instance, display->surface, NULL);
	display->surface = VK_NULL_HANDLE;

	/* Succeeded: the display is released. */
	return;
}

/*
 * Prints the displays of a physical device and their modes.
 */
VkResult
demo_display_list(
	VkPhysicalDevice physical)
{
	VkDisplayPropertiesKHR *properties;
	VkDisplayModePropertiesKHR *modes;
	uint32_t count;
	uint32_t mode_count;
	uint32_t index;
	uint32_t at;
	VkResult error;

	/* Lists the displays the device can reach. */
	error = display_properties(physical, &properties, &count);
	if (error != VK_SUCCESS)
		return error;

	/* A device without a display says so. */
	if (count == 0U)
		printf("  (no display)\n");

	/* Prints each display and its modes. */
	for (index = 0U; index < count; index++) {
		printf("  display %u: %s, %ux%u\n",
		       index,
		       properties[index].displayName != NULL ? properties[index].displayName : "(unnamed)",
		       properties[index].physicalResolution.width,
		       properties[index].physicalResolution.height);

		/* Reads the modes of this display. */
		error = display_modes(physical, properties[index].display, &modes, &mode_count);
		if (error != VK_SUCCESS) {
			free(properties);
			return error;
		}

		/* Prints each mode with its refresh rate in hertz. */
		for (at = 0U; at < mode_count; at++) {
			printf("    mode %ux%u @ %.2f Hz\n",
			       modes[at].parameters.visibleRegion.width,
			       modes[at].parameters.visibleRegion.height,
			       (double)modes[at].parameters.refreshRate / 1000.0);
		}
		free(modes);
	}

	/* The display handles belong to Vulkan; only the list is released. */
	free(properties);

	/* Succeeded: every display was printed. */
	return VK_SUCCESS;
}

/* Returns the device's display list, which the caller frees. */
static VkResult
display_properties(
	VkPhysicalDevice physical,
	VkDisplayPropertiesKHR **properties,
	uint32_t *count)
{
	VkResult error;

	/* Sizes the list. */
	*properties = NULL;
	*count = 0U;
	error = vkGetPhysicalDeviceDisplayPropertiesKHR(physical, count, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* An empty list still gets an allocation the caller can free. */
	*properties = calloc(*count + 1U, sizeof(**properties));
	if (*properties == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;

	/* Reads the list. */
	error = vkGetPhysicalDeviceDisplayPropertiesKHR(physical, count, *properties);
	if (error != VK_SUCCESS && error != VK_INCOMPLETE) {
		free(*properties);
		*properties = NULL;
		return error;
	}

	/* Succeeded: the list holds count displays. */
	return VK_SUCCESS;
}

/* Returns a display's mode list, which the caller frees. */
static VkResult
display_modes(
	VkPhysicalDevice physical,
	VkDisplayKHR display,
	VkDisplayModePropertiesKHR **modes,
	uint32_t *count)
{
	VkResult error;

	/* Sizes the list. */
	*modes = NULL;
	*count = 0U;
	error = vkGetDisplayModePropertiesKHR(physical, display, count, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* An empty list still gets an allocation the caller can free. */
	*modes = calloc(*count + 1U, sizeof(**modes));
	if (*modes == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;

	/* Reads the list. */
	error = vkGetDisplayModePropertiesKHR(physical, display, count, *modes);
	if (error != VK_SUCCESS && error != VK_INCOMPLETE) {
		free(*modes);
		*modes = NULL;
		return error;
	}

	/* Succeeded: the list holds count modes. */
	return VK_SUCCESS;
}

/* Makes the full-screen surface of one display at the wanted size. */
static VkResult
display_surface(
	VkInstance instance,
	VkPhysicalDevice physical,
	const VkDisplayPropertiesKHR *properties,
	uint32_t width,
	uint32_t height,
	struct demo_display *display)
{
	VkDisplaySurfaceCreateInfoKHR create;
	VkDisplayModeKHR mode;
	VkExtent2D extent;
	uint32_t plane;
	uint32_t stack;
	VkResult error;

	/* The image is drawn unrotated. */
	if ((properties->supportedTransforms & VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR) == 0U)
		return VK_ERROR_INITIALIZATION_FAILED;

	/* Picks the mode. */
	error = display_mode(physical, properties, width, height, &mode, &extent);
	if (error != VK_SUCCESS)
		return error;

	/* Picks a plane that shows the whole mode on this display. */
	error = display_plane(physical, properties->display, mode, extent, &plane, &stack);
	if (error != VK_SUCCESS)
		return error;

	/* Describes an opaque surface covering the mode one to one. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_DISPLAY_SURFACE_CREATE_INFO_KHR;
	create.displayMode = mode;
	create.planeIndex = plane;
	create.planeStackIndex = stack;
	create.transform = VK_SURFACE_TRANSFORM_IDENTITY_BIT_KHR;
	create.globalAlpha = 1.0f;
	create.alphaMode = VK_DISPLAY_PLANE_ALPHA_OPAQUE_BIT_KHR;
	create.imageExtent = extent;
	error = vkCreateDisplayPlaneSurfaceKHR(instance, &create, NULL, &display->surface);
	if (error != VK_SUCCESS)
		return error;

	/* Publishes what was chosen. */
	display->display = properties->display;
	display->width = extent.width;
	display->height = extent.height;

	/* Succeeded: the surface is owned by the caller. */
	return VK_SUCCESS;
}

/*
 * Chooses a mode of the display: of the wanted size, or, for a size of 0, the
 * first of the display's physical size, else the display's first mode.
 */
static VkResult
display_mode(
	VkPhysicalDevice physical,
	const VkDisplayPropertiesKHR *properties,
	uint32_t width,
	uint32_t height,
	VkDisplayModeKHR *mode,
	VkExtent2D *extent)
{
	VkDisplayModePropertiesKHR *modes;
	uint32_t count;
	uint32_t index;
	uint32_t wanted_width;
	uint32_t wanted_height;
	VkResult error;

	/* Reads the modes of the display. */
	error = display_modes(physical, properties->display, &modes, &count);
	if (error != VK_SUCCESS)
		return error;

	/* Without a size the display's physical resolution is preferred. */
	wanted_width = width;
	wanted_height = height;
	if (width == 0U || height == 0U) {
		wanted_width = properties->physicalResolution.width;
		wanted_height = properties->physicalResolution.height;
	}

	/* Finds the first mode of the wanted size. */
	for (index = 0U; index < count; index++) {
		if (modes[index].parameters.visibleRegion.width != wanted_width)
			continue;
		if (modes[index].parameters.visibleRegion.height != wanted_height)
			continue;
		break;
	}

	/* A display with no mode of its physical size takes its first mode. */
	if (index == count && (width == 0U || height == 0U))
		index = 0U;

	/* No mode fits. */
	if (index >= count) {
		free(modes);
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	/* Publishes the mode and its size. */
	*mode = modes[index].displayMode;
	*extent = modes[index].parameters.visibleRegion;
	free(modes);

	/* Succeeded: the mode is chosen. */
	return VK_SUCCESS;
}

/* Finds a plane that can show the whole mode on the display, opaque and unscaled. */
static VkResult
display_plane(
	VkPhysicalDevice physical,
	VkDisplayKHR display,
	VkDisplayModeKHR mode,
	VkExtent2D extent,
	uint32_t *plane,
	uint32_t *stack)
{
	VkDisplayPlanePropertiesKHR *planes;
	VkDisplayPlaneCapabilitiesKHR capabilities;
	VkDisplayKHR *supported;
	uint32_t plane_count;
	uint32_t display_count;
	uint32_t index;
	uint32_t at;
	int matches;
	int fits;
	VkResult error;

	/* Lists the planes; a plane is identified by its index in this list. */
	plane_count = 0U;
	error = vkGetPhysicalDeviceDisplayPlanePropertiesKHR(physical, &plane_count, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Without a plane nothing can be shown. */
	if (plane_count == 0U)
		return VK_ERROR_INITIALIZATION_FAILED;

	/* Holds the plane descriptions. */
	planes = calloc(plane_count, sizeof(*planes));
	if (planes == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;

	/* Reads the plane descriptions. */
	error = vkGetPhysicalDeviceDisplayPlanePropertiesKHR(physical, &plane_count, planes);
	if (error != VK_SUCCESS && error != VK_INCOMPLETE) {
		free(planes);
		return error;
	}

	/* Tries each plane until one fits. */
	for (index = 0U; index < plane_count; index++) {
		/* A plane lists the displays it can drive. */
		display_count = 0U;
		error = vkGetDisplayPlaneSupportedDisplaysKHR(physical, index, &display_count, NULL);
		if (error != VK_SUCCESS || display_count == 0U)
			continue;

		/* Holds this plane's display list. */
		supported = calloc(display_count, sizeof(*supported));
		if (supported == NULL) {
			free(planes);
			return VK_ERROR_OUT_OF_HOST_MEMORY;
		}

		/* Looks for this display in the list. */
		error = vkGetDisplayPlaneSupportedDisplaysKHR(physical, index, &display_count, supported);
		matches = 0;
		for (at = 0U; error == VK_SUCCESS && at < display_count; at++) {
			if (supported[at] == display)
				matches = 1;
		}
		free(supported);
		if (matches == 0)
			continue;

		/* The plane's limits depend on the mode. */
		error = vkGetDisplayPlaneCapabilitiesKHR(physical, mode, index, &capabilities);
		if (error != VK_SUCCESS)
			continue;

		/* The whole mode must fit, opaque. */
		fits = display_plane_fits(&capabilities, extent);
		if (fits == 0)
			continue;

		/* This plane is the one. */
		*plane = index;
		*stack = planes[index].currentStackIndex;
		free(planes);

		/* Succeeded: the plane and its stack position are chosen. */
		return VK_SUCCESS;
	}

	/* No plane fits. */
	free(planes);
	return VK_ERROR_INITIALIZATION_FAILED;
}

/* Reports nonzero when a plane can show an opaque, unscaled image of the extent at the origin. */
static int
display_plane_fits(
	const VkDisplayPlaneCapabilitiesKHR *capabilities,
	VkExtent2D extent)
{
	/* The scene needs no blending with what is below. */
	if ((capabilities->supportedAlpha & VK_DISPLAY_PLANE_ALPHA_OPAQUE_BIT_KHR) == 0U)
		return 0;

	/* The source must start at the origin and have the mode's size. */
	if (capabilities->minSrcPosition.x > 0 || capabilities->minSrcPosition.y > 0)
		return 0;
	if (extent.width < capabilities->minSrcExtent.width || extent.width > capabilities->maxSrcExtent.width)
		return 0;
	if (extent.height < capabilities->minSrcExtent.height || extent.height > capabilities->maxSrcExtent.height)
		return 0;

	/* The destination likewise. */
	if (capabilities->minDstPosition.x > 0 || capabilities->minDstPosition.y > 0)
		return 0;
	if (extent.width < capabilities->minDstExtent.width || extent.width > capabilities->maxDstExtent.width)
		return 0;
	if (extent.height < capabilities->minDstExtent.height || extent.height > capabilities->maxDstExtent.height)
		return 0;

	/* The plane can show the whole mode. */
	return 1;
}

/* Chooses an 8-bit RGBA or BGRA format in the standard sRGB color space. */
static VkResult
display_format(
	VkPhysicalDevice physical,
	VkSurfaceKHR surface,
	int srgb,
	VkFormat *format)
{
	VkSurfaceFormatKHR *formats;
	VkFormat unorm;
	VkFormat encoded;
	uint32_t count;
	uint32_t index;
	VkResult error;

	/* Sizes the surface's format list. */
	count = 0U;
	error = vkGetPhysicalDeviceSurfaceFormatsKHR(physical, surface, &count, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* A surface without a format cannot be drawn to. */
	if (count == 0U)
		return VK_ERROR_FORMAT_NOT_SUPPORTED;

	/* Holds the format list. */
	formats = calloc(count, sizeof(*formats));
	if (formats == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;

	/* Reads the format list. */
	error = vkGetPhysicalDeviceSurfaceFormatsKHR(physical, surface, &count, formats);
	if (error != VK_SUCCESS && error != VK_INCOMPLETE) {
		free(formats);
		return error;
	}

	/* Remembers the first UNORM and the first sRGB format offered. */
	unorm = VK_FORMAT_UNDEFINED;
	encoded = VK_FORMAT_UNDEFINED;
	for (index = 0U; index < count; index++) {
		if (formats[index].colorSpace != VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)
			continue;

		/* A surface that leaves the choice to the application lists UNDEFINED. */
		if (formats[index].format == VK_FORMAT_UNDEFINED) {
			unorm = VK_FORMAT_B8G8R8A8_UNORM;
			encoded = VK_FORMAT_B8G8R8A8_SRGB;
			break;
		}

		/* Keeps the first of each encoding. */
		if (unorm == VK_FORMAT_UNDEFINED &&
		    (formats[index].format == VK_FORMAT_B8G8R8A8_UNORM ||
		     formats[index].format == VK_FORMAT_R8G8B8A8_UNORM))
			unorm = formats[index].format;
		if (encoded == VK_FORMAT_UNDEFINED &&
		    (formats[index].format == VK_FORMAT_B8G8R8A8_SRGB ||
		     formats[index].format == VK_FORMAT_R8G8B8A8_SRGB))
			encoded = formats[index].format;
	}
	free(formats);

	/* The wanted encoding, falling back to the other. */
	*format = unorm;
	if (srgb != 0 && encoded != VK_FORMAT_UNDEFINED)
		*format = encoded;
	if (*format == VK_FORMAT_UNDEFINED)
		return VK_ERROR_FORMAT_NOT_SUPPORTED;

	/* Succeeded: the format is chosen. */
	return VK_SUCCESS;
}
