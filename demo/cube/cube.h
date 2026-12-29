/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The rotating textured cube: its Vulkan objects and its draw.
 */

#ifndef CUBE_H
#define CUBE_H

#include "../common/app.h"

/* The cube's GPU objects, created on an open app and destroyed before it closes. */
struct cube {
	struct demo_app *app;
	VkBuffer vertices;
	VkDeviceMemory vertex_memory;
	VkBuffer indices;
	VkDeviceMemory index_memory;
	VkImage texture;
	VkDeviceMemory texture_memory;
	VkImageView texture_view;
	VkSampler sampler;
	VkDescriptorSetLayout set_layout;
	VkDescriptorPool pool;
	VkDescriptorSet set;
	VkPipelineLayout layout;
	VkPipeline pipeline;
};

VkResult cube_create(struct cube *cube, struct demo_app *app);
void cube_record(void *context, VkCommandBuffer command, double seconds);
void cube_destroy(struct cube *cube);

#endif
