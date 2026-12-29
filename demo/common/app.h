/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * What the demos share: the command line, the Vulkan instance and device, the
 * render target (a swapchain on a display, or an image for offscreen runs),
 * the frame loop, and a few helpers for buffers, images and shaders.  Each
 * demo supplies a function that records its draws inside the render pass.
 */

#ifndef DEMO_APP_H
#define DEMO_APP_H

#include "display.h"

#include <stddef.h>
#include <stdio.h>

/* The longest any GPU wait may take before the frame counts as failed. */
#define DEMO_GPU_TIMEOUT	60000000000ULL

/* The settings of one run, read from the command line. */
struct demo_options {
	/* Frames to draw before ending; 0 runs until a signal. */
	uint32_t frames;

	/* The size asked for by --size, both 0 when not given. */
	uint32_t width;
	uint32_t height;

	/* The physical device asked for by --gpu, used when gpu_set is nonzero. */
	uint32_t gpu;
	int gpu_set;

	int offscreen;

	/* The PPM file of the last offscreen frame, NULL for none. */
	const char *save;

	/* The fixed time of every frame in seconds, used when time_set is nonzero. */
	double time;
	int time_set;

	int list;
	int help;

	/* The model directory and clip name of demos that take them. */
	const char *model;
	const char *clip;
};

/* One image the frames are drawn into, with what it needs to be presented. */
struct demo_target {
	VkImageView view;
	VkFramebuffer framebuffer;

	/* Signaled when drawing into the image has finished; presentation waits for it. */
	VkSemaphore rendered;
};

/*
 * One running demo: every Vulkan object the demos share.
 *
 * demo_app_open fills it and demo_app_close releases it, also after a partial
 * open.  operation names the step in progress, for the error message.
 */
struct demo_app {
	const char *name;
	const struct demo_options *options;
	VkInstance instance;
	VkPhysicalDevice physical;
	VkPhysicalDeviceMemoryProperties memory;
	VkPhysicalDeviceProperties properties;
	VkDevice device;
	VkQueue queue;
	uint32_t family;

	/* The display presentation; unused offscreen. */
	struct demo_display display;

	VkFormat color_format;
	VkFormat depth_format;
	VkExtent2D extent;
	VkRenderPass pass;

	/* The one depth image, shared by every target since one frame is in flight. */
	VkImage depth;
	VkDeviceMemory depth_memory;
	VkImageView depth_view;

	/* The image drawn into when there is no display. */
	VkImage offscreen;
	VkDeviceMemory offscreen_memory;

	struct demo_target *targets;
	uint32_t target_count;

	VkCommandPool pool;
	VkCommandBuffer command;
	VkFence fence;
	VkSemaphore acquired;

	/* The background color, as the bytes it should have on screen (0 to 1). */
	float clear[3];

	const char *operation;
};

/* Records a demo's draws; the render pass is begun and the viewport and scissor cover the target. */
typedef void (*demo_record_fn)(void *context, VkCommandBuffer command, double seconds);

int demo_options_parse(int argc, char **argv, int model_options, struct demo_options *options);
void demo_usage(FILE *file, const char *name, int model_options);
int demo_list(const char *name);
VkResult demo_app_open(struct demo_app *app, const char *name, const struct demo_options *options, int srgb, const float clear[3]);
VkResult demo_app_run(struct demo_app *app, demo_record_fn record, void *context);
void demo_app_close(struct demo_app *app);
void demo_app_report(const struct demo_app *app, VkResult error);
const char *demo_result_name(VkResult error);

VkResult demo_memory_allocate(struct demo_app *app, const VkMemoryRequirements *requirements, VkMemoryPropertyFlags flags, VkDeviceMemory *memory);
VkResult demo_buffer_create(struct demo_app *app, VkDeviceSize size, VkBufferUsageFlags usage, const void *data, VkBuffer *buffer, VkDeviceMemory *memory);
VkResult demo_image_create(struct demo_app *app, VkFormat format, uint32_t width, uint32_t height, uint32_t layers, uint32_t levels, VkImageUsageFlags usage, VkImage *image, VkDeviceMemory *memory);
VkResult demo_shader_module(struct demo_app *app, const uint32_t *words, size_t size, VkShaderModule *module);
VkResult demo_commands_begin(struct demo_app *app);
VkResult demo_commands_run(struct demo_app *app);

#endif
