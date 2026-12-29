/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The model demo's camera and renderer.
 */

#ifndef AURORA_H
#define AURORA_H

#include "../common/app.h"
#include "model.h"
#include "rig.h"

/* A camera in front of the model's centre, far enough to see all of it. */
struct aurora_camera {
	float center[3];
	float radius;
	float distance;
};

/* One texture's GPU image and the descriptor set that binds it. */
struct aurora_surface {
	VkImage image;
	VkDeviceMemory memory;
	VkImageView view;
	VkDescriptorSet set;
};

/* Pipelines are indexed by alpha mode times two plus cull mode. */
#define AURORA_PIPELINE_COUNT	6U

/*
 * The model's GPU objects, created on an open app and destroyed before it
 * closes.  bones points at the mapped bone matrices of set 1, which the
 * caller writes before each draw.
 */
struct aurora_renderer {
	struct demo_app *app;
	const struct aurora_model *model;

	VkBuffer vertices;
	VkDeviceMemory vertex_memory;
	VkBuffer skin;
	VkDeviceMemory skin_memory;
	VkBuffer indices;
	VkDeviceMemory index_memory;

	VkBuffer bone_buffer;
	VkDeviceMemory bone_memory;
	struct aurora_bone_matrix *bones;

	/* One per model texture, plus a white one for materials without a texture. */
	struct aurora_surface *surfaces;
	uint32_t surface_count;
	VkFormat texture_format;

	VkSampler sampler;
	VkDescriptorSetLayout texture_layout;
	VkDescriptorSetLayout bone_layout;
	VkDescriptorPool pool;
	VkDescriptorSet bone_set;
	VkPipelineLayout layout;
	VkPipeline pipelines[AURORA_PIPELINE_COUNT];
};

void aurora_camera_fit(struct aurora_camera *camera, const float minimum[3], const float maximum[3], float aspect);
void aurora_camera_clip(const struct aurora_camera *camera, float yaw, float aspect, float clip[16]);

VkResult aurora_renderer_create(struct aurora_renderer *renderer, struct demo_app *app, const struct aurora_model *model, const struct aurora_rig *rig);
void aurora_renderer_draw(struct aurora_renderer *renderer, VkCommandBuffer command, const float clip[16]);
void aurora_renderer_destroy(struct aurora_renderer *renderer);

#endif
