/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Selects a display of a physical device through VK_KHR_display, makes a
 * surface on one of its planes and a swapchain on that surface.  Only
 * standard Vulkan 1.0 calls and the VK_KHR_display, VK_KHR_surface and
 * VK_KHR_swapchain extensions are used.
 */

#ifndef DEMO_DISPLAY_H
#define DEMO_DISPLAY_H

#include <vulkan/vulkan.h>

#include <stdint.h>

/*
 * One full-screen presentation on one display.
 *
 * The surface lives from demo_display_open to demo_display_close; the
 * swapchain and its images live from demo_display_create_swapchain to
 * demo_display_destroy_swapchain and may be replaced in between.
 */
struct demo_display {
	VkDisplayKHR display;
	VkSurfaceKHR surface;
	VkSwapchainKHR swapchain;
	VkImage *images;
	uint32_t image_count;
	VkFormat format;

	/* The size of the chosen mode, which is also the swapchain's extent. */
	uint32_t width;
	uint32_t height;
};

VkResult demo_display_open(VkInstance instance, VkPhysicalDevice physical, uint32_t width, uint32_t height, struct demo_display *display);
VkResult demo_display_create_swapchain(VkPhysicalDevice physical, VkDevice device, uint32_t family, struct demo_display *display, int srgb);
void demo_display_destroy_swapchain(VkDevice device, struct demo_display *display);
void demo_display_close(VkInstance instance, VkDevice device, struct demo_display *display);
VkResult demo_display_list(VkPhysicalDevice physical);

#endif
