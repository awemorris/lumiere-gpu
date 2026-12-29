/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The model's buffers, textures, descriptor sets, pipelines and draws.
 *
 * The geometry and the skin weights are copied once into device-local
 * memory.  Each texture gets a mip chain filtered on the CPU, in linear light
 * when the texture is sRGB.  Set 0 holds one texture, set 1 the bone matrices
 * the vertex shader skins with.  A material picks one of six pipelines by its
 * alpha mode (opaque, cut-out, blended) and face culling.
 */

#include "aurora.h"
#include "shaders/shaders.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* The bytes of the vertex records of the model and of the skin weights. */
#define RENDERER_VERTEX_STRIDE	32U
#define RENDERER_SKIN_STRIDE	32U

/* The bytes of the bone matrices in the uniform buffer. */
#define RENDERER_BONE_BYTES	((VkDeviceSize)AURORA_RIG_BONE_MAX * sizeof(struct aurora_bone_matrix))

/* The push constants of one draw. */
struct renderer_push {
	float clip[16];
	float color[4];
	float alpha_cutoff;
};

static VkResult renderer_geometry(struct aurora_renderer *renderer, const struct aurora_rig *rig);
static VkResult renderer_upload_buffer(struct aurora_renderer *renderer, const void *data, VkDeviceSize size, VkBufferUsageFlags usage, VkBuffer *buffer, VkDeviceMemory *memory);
static VkResult renderer_textures(struct aurora_renderer *renderer);
static VkResult renderer_texture(struct aurora_renderer *renderer, struct aurora_surface *surface, const uint8_t *pixels, uint32_t width, uint32_t height);
static VkResult renderer_copy_levels(struct aurora_renderer *renderer, VkBuffer staging, VkImage image, uint32_t width, uint32_t height, uint32_t levels);
static uint8_t *renderer_mip_chain(const uint8_t *pixels, uint32_t width, uint32_t height, uint32_t levels, int srgb, size_t *bytes);
static void renderer_downsample(const uint8_t *source, uint32_t width, uint32_t height, int srgb, uint8_t *destination);
static float renderer_decode(uint8_t byte, int srgb);
static uint8_t renderer_encode(float value, int srgb);
static VkResult renderer_descriptors(struct aurora_renderer *renderer);
static VkResult renderer_sampler(struct aurora_renderer *renderer);
static VkResult renderer_set_layouts(struct aurora_renderer *renderer);
static VkResult renderer_pipelines(struct aurora_renderer *renderer);
static VkResult renderer_pipeline(struct aurora_renderer *renderer, VkShaderModule vertex, VkShaderModule fragment, uint32_t alpha, uint32_t cull, VkPipeline *pipeline);

/*
 * Creates the model's GPU objects.  A model without a rig gets every vertex
 * bound to one identity bone.
 */
VkResult
aurora_renderer_create(
	struct aurora_renderer *renderer,
	struct demo_app *app,
	const struct aurora_model *model,
	const struct aurora_rig *rig)
{
	void *mapping;
	VkResult error;

	/* Every object hangs off the app's device. */
	renderer->app = app;
	renderer->model = model;

	/* The vertices, indices and skin weights. */
	error = renderer_geometry(renderer, rig);
	if (error != VK_SUCCESS)
		return error;

	/* The bone matrices stay mapped; they start as identities. */
	error = demo_buffer_create(app, RENDERER_BONE_BYTES, VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT, NULL, &renderer->bone_buffer, &renderer->bone_memory);
	if (error != VK_SUCCESS)
		return error;
	app->operation = "map the bone matrices";
	error = vkMapMemory(app->device, renderer->bone_memory, 0U, RENDERER_BONE_BYTES, 0U, &mapping);
	if (error != VK_SUCCESS)
		return error;
	renderer->bones = mapping;
	aurora_rig_identity(renderer->bones, AURORA_RIG_BONE_MAX);

	/* The textures, then the sets that name them and the bones. */
	error = renderer_textures(renderer);
	if (error != VK_SUCCESS)
		return error;
	error = renderer_descriptors(renderer);
	if (error != VK_SUCCESS)
		return error;

	/* The six material pipelines. */
	error = renderer_pipelines(renderer);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the model can be drawn. */
	return VK_SUCCESS;
}

/*
 * Records the draws of every material group, in the model's order: opaque,
 * cut-out, then blended.
 */
void
aurora_renderer_draw(
	struct aurora_renderer *renderer,
	VkCommandBuffer command,
	const float clip[16])
{
	const struct aurora_model *model;
	const struct aurora_material *material;
	const struct aurora_group *group;
	struct renderer_push push;
	VkBuffer buffers[2];
	VkDeviceSize offsets[2];
	VkPipeline bound;
	uint32_t pipeline;
	uint32_t surface;
	uint32_t index;

	/* The geometry and the bones serve every group. */
	model = renderer->model;
	buffers[0] = renderer->vertices;
	buffers[1] = renderer->skin;
	offsets[0] = 0U;
	offsets[1] = 0U;
	vkCmdBindVertexBuffers(command, 0U, 2U, buffers, offsets);
	vkCmdBindIndexBuffer(command, renderer->indices, 0U, VK_INDEX_TYPE_UINT32);
	vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_GRAPHICS, renderer->layout, 1U, 1U, &renderer->bone_set, 0U, NULL);

	/* Each group with its material's pipeline, texture and color. */
	memcpy(push.clip, clip, sizeof(push.clip));
	bound = VK_NULL_HANDLE;
	for (index = 0U; index < model->group_count; index++) {
		group = &model->groups[index];
		material = &model->materials[group->material];

		/* Consecutive groups of one kind keep the bound pipeline. */
		pipeline = (uint32_t)material->alpha * 2U + (uint32_t)material->cull;
		if (renderer->pipelines[pipeline] != bound) {
			bound = renderer->pipelines[pipeline];
			vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, bound);
		}

		/* A material without a texture samples the white one after the model's. */
		surface = model->texture_count;
		if (material->texture >= 0)
			surface = (uint32_t)material->texture;
		vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_GRAPHICS, renderer->layout, 0U, 1U, &renderer->surfaces[surface].set, 0U, NULL);

		/* The transform, the material's color and cut-off. */
		memcpy(push.color, material->color, sizeof(push.color));
		push.alpha_cutoff = material->alpha_cutoff;
		vkCmdPushConstants(command, renderer->layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0U, (uint32_t)sizeof(push), &push);
		vkCmdDrawIndexed(command, group->count, 1U, group->first, 0, 0U);
	}

	/* Succeeded: the model is recorded. */
	return;
}

/*
 * Destroys the model's GPU objects; harmless on a partly created renderer.
 */
void
aurora_renderer_destroy(
	struct aurora_renderer *renderer)
{
	struct aurora_surface *surface;
	VkDevice device;
	uint32_t index;

	/* Nothing was made without a device. */
	if (renderer->app == NULL || renderer->app->device == VK_NULL_HANDLE)
		return;
	device = renderer->app->device;
	vkDeviceWaitIdle(device);

	/* The pipelines and what describes their inputs. */
	for (index = 0U; index < AURORA_PIPELINE_COUNT; index++) {
		if (renderer->pipelines[index] != VK_NULL_HANDLE)
			vkDestroyPipeline(device, renderer->pipelines[index], NULL);
	}
	if (renderer->layout != VK_NULL_HANDLE)
		vkDestroyPipelineLayout(device, renderer->layout, NULL);
	if (renderer->pool != VK_NULL_HANDLE)
		vkDestroyDescriptorPool(device, renderer->pool, NULL);
	if (renderer->bone_layout != VK_NULL_HANDLE)
		vkDestroyDescriptorSetLayout(device, renderer->bone_layout, NULL);
	if (renderer->texture_layout != VK_NULL_HANDLE)
		vkDestroyDescriptorSetLayout(device, renderer->texture_layout, NULL);
	if (renderer->sampler != VK_NULL_HANDLE)
		vkDestroySampler(device, renderer->sampler, NULL);

	/* The textures. */
	for (index = 0U; index < renderer->surface_count; index++) {
		surface = &renderer->surfaces[index];
		if (surface->view != VK_NULL_HANDLE)
			vkDestroyImageView(device, surface->view, NULL);
		if (surface->image != VK_NULL_HANDLE)
			vkDestroyImage(device, surface->image, NULL);
		if (surface->memory != VK_NULL_HANDLE)
			vkFreeMemory(device, surface->memory, NULL);
	}
	free(renderer->surfaces);

	/* The buffers; freeing the bone memory also unmaps it. */
	if (renderer->bone_buffer != VK_NULL_HANDLE)
		vkDestroyBuffer(device, renderer->bone_buffer, NULL);
	if (renderer->bone_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, renderer->bone_memory, NULL);
	if (renderer->indices != VK_NULL_HANDLE)
		vkDestroyBuffer(device, renderer->indices, NULL);
	if (renderer->index_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, renderer->index_memory, NULL);
	if (renderer->skin != VK_NULL_HANDLE)
		vkDestroyBuffer(device, renderer->skin, NULL);
	if (renderer->skin_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, renderer->skin_memory, NULL);
	if (renderer->vertices != VK_NULL_HANDLE)
		vkDestroyBuffer(device, renderer->vertices, NULL);
	if (renderer->vertex_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, renderer->vertex_memory, NULL);
	memset(renderer, 0, sizeof(*renderer));

	/* Succeeded: the model is gone from the GPU. */
	return;
}

/* Uploads the vertices, the skin weights and the indices. */
static VkResult
renderer_geometry(
	struct aurora_renderer *renderer,
	const struct aurora_rig *rig)
{
	const struct aurora_model *model;
	struct aurora_skin_vertex *still;
	const void *skin;
	uint32_t index;
	VkResult error;

	/* The 32-byte vertex records as the model holds them. */
	model = renderer->model;
	error = renderer_upload_buffer(renderer, model->vertices, (VkDeviceSize)model->vertex_count * RENDERER_VERTEX_STRIDE,
				       VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, &renderer->vertices, &renderer->vertex_memory);
	if (error != VK_SUCCESS)
		return error;

	/* Without a rig every vertex follows bone zero alone. */
	still = NULL;
	if (rig != NULL) {
		skin = rig->vertices;
	} else {
		still = calloc(model->vertex_count, sizeof(*still));
		renderer->app->operation = "allocate the skin weights";
		if (still == NULL)
			return VK_ERROR_OUT_OF_HOST_MEMORY;
		for (index = 0U; index < model->vertex_count; index++)
			still[index].weights[0] = 1.0f;
		skin = still;
	}

	/* The bone numbers and weights, one record per vertex. */
	error = renderer_upload_buffer(renderer, skin, (VkDeviceSize)model->vertex_count * RENDERER_SKIN_STRIDE,
				       VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, &renderer->skin, &renderer->skin_memory);
	free(still);
	if (error != VK_SUCCESS)
		return error;

	/* The index list, already sorted into the draw groups. */
	error = renderer_upload_buffer(renderer, model->indices, (VkDeviceSize)model->triangle_count * 3U * sizeof(uint32_t),
				       VK_BUFFER_USAGE_INDEX_BUFFER_BIT, &renderer->indices, &renderer->index_memory);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the geometry is on the device. */
	return VK_SUCCESS;
}

/* Creates a device-local buffer and fills it through a staging buffer. */
static VkResult
renderer_upload_buffer(
	struct aurora_renderer *renderer,
	const void *data,
	VkDeviceSize size,
	VkBufferUsageFlags usage,
	VkBuffer *buffer,
	VkDeviceMemory *memory)
{
	struct demo_app *app;
	VkBuffer staging;
	VkDeviceMemory staging_memory;
	VkBufferCreateInfo create;
	VkMemoryRequirements requirements;
	VkBufferCopy copy;
	VkBufferMemoryBarrier barrier;
	VkResult error;

	/* The host-visible copy the GPU reads from. */
	app = renderer->app;
	staging = VK_NULL_HANDLE;
	staging_memory = VK_NULL_HANDLE;
	error = demo_buffer_create(app, size, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, data, &staging, &staging_memory);
	if (error != VK_SUCCESS)
		goto out;

	/* The destination in device memory. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	create.size = size;
	create.usage = usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT;
	create.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	app->operation = "create a buffer";
	error = vkCreateBuffer(app->device, &create, NULL, buffer);
	if (error != VK_SUCCESS)
		goto out;
	vkGetBufferMemoryRequirements(app->device, *buffer, &requirements);
	error = demo_memory_allocate(app, &requirements, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, memory);
	if (error != VK_SUCCESS)
		goto out;
	app->operation = "bind buffer memory";
	error = vkBindBufferMemory(app->device, *buffer, *memory, 0U);
	if (error != VK_SUCCESS)
		goto out;

	/* Copies, then makes the bytes visible to the vertex input. */
	error = demo_commands_begin(app);
	if (error != VK_SUCCESS)
		goto out;
	memset(&copy, 0, sizeof(copy));
	copy.size = size;
	vkCmdCopyBuffer(app->command, staging, *buffer, 1U, &copy);
	memset(&barrier, 0, sizeof(barrier));
	barrier.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
	barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT | VK_ACCESS_INDEX_READ_BIT;
	barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.buffer = *buffer;
	barrier.size = size;
	vkCmdPipelineBarrier(app->command, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_VERTEX_INPUT_BIT, 0U, 0U, NULL, 1U, &barrier, 0U, NULL);
	error = demo_commands_run(app);

out:
	/* The staging buffer has served. */
	if (staging != VK_NULL_HANDLE)
		vkDestroyBuffer(app->device, staging, NULL);
	if (staging_memory != VK_NULL_HANDLE)
		vkFreeMemory(app->device, staging_memory, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the buffer holds the data. */
	return VK_SUCCESS;
}

/* Creates the model's textures and the white one after them. */
static VkResult
renderer_textures(
	struct aurora_renderer *renderer)
{
	static const uint8_t white[4] = { 255U, 255U, 255U, 255U };
	const struct aurora_model *model;
	const struct aurora_texture *texture;
	struct demo_app *app;
	VkFormatProperties properties;
	uint32_t index;
	VkResult error;

	/* An sRGB target samples sRGB textures, so filtering is in linear light. */
	app = renderer->app;
	model = renderer->model;
	renderer->texture_format = VK_FORMAT_R8G8B8A8_UNORM;
	if (app->color_format == VK_FORMAT_R8G8B8A8_SRGB || app->color_format == VK_FORMAT_B8G8R8A8_SRGB)
		renderer->texture_format = VK_FORMAT_R8G8B8A8_SRGB;
	vkGetPhysicalDeviceFormatProperties(app->physical, renderer->texture_format, &properties);
	app->operation = "use the texture format";
	if ((properties.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT) == 0U)
		return VK_ERROR_FORMAT_NOT_SUPPORTED;

	/* One surface per texture and the white one. */
	renderer->surfaces = calloc((size_t)model->texture_count + 1U, sizeof(*renderer->surfaces));
	app->operation = "allocate the textures";
	if (renderer->surfaces == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	renderer->surface_count = model->texture_count + 1U;

	/* The model's textures. */
	for (index = 0U; index < model->texture_count; index++) {
		texture = &model->textures[index];
		app->operation = "load a texture larger than the device allows";
		if (texture->width > app->properties.limits.maxImageDimension2D ||
		    texture->height > app->properties.limits.maxImageDimension2D)
			return VK_ERROR_FORMAT_NOT_SUPPORTED;
		error = renderer_texture(renderer, &renderer->surfaces[index], texture->pixels, texture->width, texture->height);
		if (error != VK_SUCCESS)
			return error;
	}

	/* The white texel. */
	error = renderer_texture(renderer, &renderer->surfaces[model->texture_count], white, 1U, 1U);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: every material has something to sample. */
	return VK_SUCCESS;
}

/* Creates one mipmapped texture image, its view and its contents. */
static VkResult
renderer_texture(
	struct aurora_renderer *renderer,
	struct aurora_surface *surface,
	const uint8_t *pixels,
	uint32_t width,
	uint32_t height)
{
	struct demo_app *app;
	VkImageViewCreateInfo view;
	VkBuffer staging;
	VkDeviceMemory staging_memory;
	uint8_t *chain;
	size_t bytes;
	uint32_t levels;
	uint32_t side;
	int srgb;
	VkResult error;

	/* The full chain down to one texel. */
	app = renderer->app;
	levels = 1U;
	side = width > height ? width : height;
	while (side > 1U) {
		side /= 2U;
		levels++;
	}

	/* The levels are filtered on the CPU. */
	srgb = renderer->texture_format == VK_FORMAT_R8G8B8A8_SRGB;
	chain = renderer_mip_chain(pixels, width, height, levels, srgb, &bytes);
	app->operation = "allocate a texture";
	if (chain == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;

	/* The staging copy of the whole chain. */
	staging = VK_NULL_HANDLE;
	staging_memory = VK_NULL_HANDLE;
	error = demo_buffer_create(app, bytes, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, chain, &staging, &staging_memory);
	free(chain);
	if (error != VK_SUCCESS)
		goto out;

	/* The image, filled level by level. */
	error = demo_image_create(app, renderer->texture_format, width, height, 1U, levels,
				  VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, &surface->image, &surface->memory);
	if (error != VK_SUCCESS)
		goto out;
	error = renderer_copy_levels(renderer, staging, surface->image, width, height, levels);
	if (error != VK_SUCCESS)
		goto out;

	/* A view of every level. */
	memset(&view, 0, sizeof(view));
	view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
	view.image = surface->image;
	view.viewType = VK_IMAGE_VIEW_TYPE_2D;
	view.format = renderer->texture_format;
	view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	view.subresourceRange.levelCount = levels;
	view.subresourceRange.layerCount = 1U;
	app->operation = "create a texture view";
	error = vkCreateImageView(app->device, &view, NULL, &surface->view);

out:
	/* The staging buffer has served. */
	if (staging != VK_NULL_HANDLE)
		vkDestroyBuffer(app->device, staging, NULL);
	if (staging_memory != VK_NULL_HANDLE)
		vkFreeMemory(app->device, staging_memory, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the texture can be sampled. */
	return VK_SUCCESS;
}

/* Copies each staged level into the image and leaves it ready for sampling. */
static VkResult
renderer_copy_levels(
	struct aurora_renderer *renderer,
	VkBuffer staging,
	VkImage image,
	uint32_t width,
	uint32_t height,
	uint32_t levels)
{
	struct demo_app *app;
	VkImageMemoryBarrier barrier;
	VkBufferImageCopy copy;
	VkDeviceSize offset;
	uint32_t level;
	VkResult error;

	/* Every level becomes a transfer destination. */
	app = renderer->app;
	error = demo_commands_begin(app);
	if (error != VK_SUCCESS)
		return error;
	memset(&barrier, 0, sizeof(barrier));
	barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.image = image;
	barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	barrier.subresourceRange.levelCount = levels;
	barrier.subresourceRange.layerCount = 1U;
	vkCmdPipelineBarrier(app->command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0U, 0U, NULL, 0U, NULL, 1U, &barrier);

	/* The levels lie one after another in the staging buffer. */
	offset = 0U;
	for (level = 0U; level < levels; level++) {
		memset(&copy, 0, sizeof(copy));
		copy.bufferOffset = offset;
		copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
		copy.imageSubresource.mipLevel = level;
		copy.imageSubresource.layerCount = 1U;
		copy.imageExtent.width = width;
		copy.imageExtent.height = height;
		copy.imageExtent.depth = 1U;
		vkCmdCopyBufferToImage(app->command, staging, image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1U, &copy);
		offset += (VkDeviceSize)width * height * 4U;
		if (width > 1U)
			width /= 2U;
		if (height > 1U)
			height /= 2U;
	}

	/* The fragment shader reads it from now on. */
	barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
	barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	vkCmdPipelineBarrier(app->command, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0U, 0U, NULL, 0U, NULL, 1U, &barrier);
	error = demo_commands_run(app);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: every level is in place. */
	return VK_SUCCESS;
}

/* Builds every mip level of an RGBA8 image one after another; the caller frees it. */
static uint8_t *
renderer_mip_chain(
	const uint8_t *pixels,
	uint32_t width,
	uint32_t height,
	uint32_t levels,
	int srgb,
	size_t *bytes)
{
	uint8_t *chain;
	uint8_t *level;
	uint32_t level_width;
	uint32_t level_height;
	uint32_t index;
	size_t total;

	/* The size of all levels together. */
	total = 0U;
	level_width = width;
	level_height = height;
	for (index = 0U; index < levels; index++) {
		total += (size_t)level_width * level_height * 4U;
		if (level_width > 1U)
			level_width /= 2U;
		if (level_height > 1U)
			level_height /= 2U;
	}
	chain = malloc(total);
	if (chain == NULL)
		return NULL;

	/* Each level is the filtered half of the one above. */
	memcpy(chain, pixels, (size_t)width * height * 4U);
	level = chain;
	level_width = width;
	level_height = height;
	for (index = 1U; index < levels; index++) {
		renderer_downsample(level, level_width, level_height, srgb, level + (size_t)level_width * level_height * 4U);
		level += (size_t)level_width * level_height * 4U;
		if (level_width > 1U)
			level_width /= 2U;
		if (level_height > 1U)
			level_height /= 2U;
	}
	*bytes = total;

	/* Succeeded: the whole chain. */
	return chain;
}

/* Averages each 2 by 2 block of a level into the next; an odd edge repeats its last texel. */
static void
renderer_downsample(
	const uint8_t *source,
	uint32_t width,
	uint32_t height,
	int srgb,
	uint8_t *destination)
{
	uint32_t next_width;
	uint32_t next_height;
	uint32_t x;
	uint32_t y;
	uint32_t x0;
	uint32_t x1;
	uint32_t y0;
	uint32_t y1;
	uint32_t channel;
	int color;
	float sum;

	/* The next level halves each side, never below one texel. */
	next_width = width > 1U ? width / 2U : 1U;
	next_height = height > 1U ? height / 2U : 1U;

	/* Color channels of sRGB are averaged in linear light; alpha is linear. */
	for (y = 0U; y < next_height; y++) {
		y0 = y * 2U;
		y1 = y0 + 1U < height ? y0 + 1U : height - 1U;
		for (x = 0U; x < next_width; x++) {
			x0 = x * 2U;
			x1 = x0 + 1U < width ? x0 + 1U : width - 1U;
			for (channel = 0U; channel < 4U; channel++) {
				color = srgb != 0 && channel < 3U;
				sum = renderer_decode(source[((size_t)y0 * width + x0) * 4U + channel], color);
				sum += renderer_decode(source[((size_t)y0 * width + x1) * 4U + channel], color);
				sum += renderer_decode(source[((size_t)y1 * width + x0) * 4U + channel], color);
				sum += renderer_decode(source[((size_t)y1 * width + x1) * 4U + channel], color);
				destination[((size_t)y * next_width + x) * 4U + channel] = renderer_encode(sum * 0.25f, color);
			}
		}
	}

	/* Succeeded: the smaller level is written. */
	return;
}

/* A byte as a value from 0 to 1, through the sRGB curve when asked. */
static float
renderer_decode(
	uint8_t byte,
	int srgb)
{
	float value;

	/* The linear scale, then the IEC 61966-2-1 inverse transfer. */
	value = (float)byte / 255.0f;
	if (srgb == 0)
		return value;
	if (value <= 0.04045f)
		return value / 12.92f;

	/* The curved part. */
	return powf((value + 0.055f) / 1.055f, 2.4f);
}

/* A value from 0 to 1 as a rounded byte, through the sRGB curve when asked. */
static uint8_t
renderer_encode(
	float value,
	int srgb)
{
	float encoded;

	/* The IEC 61966-2-1 transfer. */
	encoded = value;
	if (srgb != 0 && value <= 0.0031308f)
		encoded = value * 12.92f;
	if (srgb != 0 && value > 0.0031308f)
		encoded = 1.055f * powf(value, 1.0f / 2.4f) - 0.055f;
	if (encoded < 0.0f)
		encoded = 0.0f;
	if (encoded > 1.0f)
		encoded = 1.0f;

	/* Rounded to the nearest byte. */
	return (uint8_t)(encoded * 255.0f + 0.5f);
}

/* Creates the sampler, the set layouts and the descriptor sets of the textures and the bones. */
static VkResult
renderer_descriptors(
	struct aurora_renderer *renderer)
{
	struct demo_app *app;
	VkDescriptorPoolSize sizes[2];
	VkDescriptorPoolCreateInfo pool;
	VkDescriptorSetAllocateInfo allocate;
	VkDescriptorImageInfo image;
	VkDescriptorBufferInfo bones;
	VkWriteDescriptorSet write;
	uint32_t index;
	VkResult error;

	/* How textures are sampled and what the two sets hold. */
	app = renderer->app;
	error = renderer_sampler(renderer);
	if (error != VK_SUCCESS)
		return error;
	error = renderer_set_layouts(renderer);
	if (error != VK_SUCCESS)
		return error;

	/* A pool for one set per texture and one for the bones. */
	memset(sizes, 0, sizeof(sizes));
	sizes[0].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	sizes[0].descriptorCount = renderer->surface_count;
	sizes[1].type = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
	sizes[1].descriptorCount = 1U;
	memset(&pool, 0, sizeof(pool));
	pool.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	pool.maxSets = renderer->surface_count + 1U;
	pool.poolSizeCount = 2U;
	pool.pPoolSizes = sizes;
	app->operation = "create the descriptor pool";
	error = vkCreateDescriptorPool(app->device, &pool, NULL, &renderer->pool);
	if (error != VK_SUCCESS)
		return error;

	/* Each texture's set. */
	memset(&allocate, 0, sizeof(allocate));
	allocate.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	allocate.descriptorPool = renderer->pool;
	allocate.descriptorSetCount = 1U;
	app->operation = "allocate a descriptor set";
	for (index = 0U; index < renderer->surface_count; index++) {
		allocate.pSetLayouts = &renderer->texture_layout;
		error = vkAllocateDescriptorSets(app->device, &allocate, &renderer->surfaces[index].set);
		if (error != VK_SUCCESS)
			return error;
		memset(&image, 0, sizeof(image));
		image.sampler = renderer->sampler;
		image.imageView = renderer->surfaces[index].view;
		image.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
		memset(&write, 0, sizeof(write));
		write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
		write.dstSet = renderer->surfaces[index].set;
		write.descriptorCount = 1U;
		write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
		write.pImageInfo = &image;
		vkUpdateDescriptorSets(app->device, 1U, &write, 0U, NULL);
	}

	/* The bones' set. */
	allocate.pSetLayouts = &renderer->bone_layout;
	error = vkAllocateDescriptorSets(app->device, &allocate, &renderer->bone_set);
	if (error != VK_SUCCESS)
		return error;
	memset(&bones, 0, sizeof(bones));
	bones.buffer = renderer->bone_buffer;
	bones.range = RENDERER_BONE_BYTES;
	memset(&write, 0, sizeof(write));
	write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
	write.dstSet = renderer->bone_set;
	write.descriptorCount = 1U;
	write.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
	write.pBufferInfo = &bones;
	vkUpdateDescriptorSets(app->device, 1U, &write, 0U, NULL);

	/* Succeeded: every set is written. */
	return VK_SUCCESS;
}

/* Creates a repeating trilinear sampler, nearest where the format has no linear filter. */
static VkResult
renderer_sampler(
	struct aurora_renderer *renderer)
{
	struct demo_app *app;
	VkSamplerCreateInfo sampler;
	VkFormatProperties properties;
	VkResult error;

	/* The model's texture coordinates may wrap. */
	app = renderer->app;
	vkGetPhysicalDeviceFormatProperties(app->physical, renderer->texture_format, &properties);
	memset(&sampler, 0, sizeof(sampler));
	sampler.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
	sampler.magFilter = VK_FILTER_NEAREST;
	sampler.minFilter = VK_FILTER_NEAREST;
	sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
	if ((properties.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0U) {
		sampler.magFilter = VK_FILTER_LINEAR;
		sampler.minFilter = VK_FILTER_LINEAR;
		sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
	}
	sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_REPEAT;
	sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_REPEAT;
	sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
	sampler.maxAnisotropy = 1.0f;
	sampler.maxLod = 16.0f;
	app->operation = "create the sampler";
	error = vkCreateSampler(app->device, &sampler, NULL, &renderer->sampler);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the textures can be sampled. */
	return VK_SUCCESS;
}

/* Creates the set layouts and the pipeline layout. */
static VkResult
renderer_set_layouts(
	struct aurora_renderer *renderer)
{
	struct demo_app *app;
	VkDescriptorSetLayoutBinding binding;
	VkDescriptorSetLayoutCreateInfo set;
	VkDescriptorSetLayout layouts[2];
	VkPushConstantRange range;
	VkPipelineLayoutCreateInfo layout;
	VkResult error;

	/* Set 0: the texture, for the fragment shader. */
	app = renderer->app;
	memset(&binding, 0, sizeof(binding));
	binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	binding.descriptorCount = 1U;
	binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
	memset(&set, 0, sizeof(set));
	set.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	set.bindingCount = 1U;
	set.pBindings = &binding;
	app->operation = "create the descriptor set layout";
	error = vkCreateDescriptorSetLayout(app->device, &set, NULL, &renderer->texture_layout);
	if (error != VK_SUCCESS)
		return error;

	/* Set 1: the bone matrices, for the vertex shader. */
	binding.descriptorType = VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER;
	binding.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
	error = vkCreateDescriptorSetLayout(app->device, &set, NULL, &renderer->bone_layout);
	if (error != VK_SUCCESS)
		return error;

	/* The push constants are seen by both stages. */
	layouts[0] = renderer->texture_layout;
	layouts[1] = renderer->bone_layout;
	memset(&range, 0, sizeof(range));
	range.stageFlags = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
	range.size = (uint32_t)sizeof(struct renderer_push);
	memset(&layout, 0, sizeof(layout));
	layout.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	layout.setLayoutCount = 2U;
	layout.pSetLayouts = layouts;
	layout.pushConstantRangeCount = 1U;
	layout.pPushConstantRanges = &range;
	app->operation = "create the pipeline layout";
	error = vkCreatePipelineLayout(app->device, &layout, NULL, &renderer->layout);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the pipelines and sets have their layouts. */
	return VK_SUCCESS;
}

/* Creates the six pipelines from the three shader modules. */
static VkResult
renderer_pipelines(
	struct aurora_renderer *renderer)
{
	struct demo_app *app;
	VkShaderModule vertex;
	VkShaderModule fragment;
	VkShaderModule cutout;
	VkShaderModule chosen;
	uint32_t alpha;
	uint32_t cull;
	VkResult error;

	/* The modules live only until the pipelines exist. */
	app = renderer->app;
	vertex = VK_NULL_HANDLE;
	fragment = VK_NULL_HANDLE;
	cutout = VK_NULL_HANDLE;
	error = demo_shader_module(app, aurora_vert_spv, sizeof(aurora_vert_spv), &vertex);
	if (error != VK_SUCCESS)
		goto out;
	error = demo_shader_module(app, aurora_frag_spv, sizeof(aurora_frag_spv), &fragment);
	if (error != VK_SUCCESS)
		goto out;
	error = demo_shader_module(app, aurora_cutout_spv, sizeof(aurora_cutout_spv), &cutout);
	if (error != VK_SUCCESS)
		goto out;

	/* One per alpha mode and cull mode; cut-out materials discard fragments. */
	for (alpha = AURORA_ALPHA_OPAQUE; alpha <= AURORA_ALPHA_BLEND; alpha++) {
		chosen = fragment;
		if (alpha == AURORA_ALPHA_CUTOUT)
			chosen = cutout;
		for (cull = AURORA_CULL_BACK; cull <= AURORA_CULL_NONE; cull++) {
			error = renderer_pipeline(renderer, vertex, chosen, alpha, cull, &renderer->pipelines[alpha * 2U + cull]);
			if (error != VK_SUCCESS)
				goto out;
		}
	}

out:
	/* The modules are not needed once the pipelines are made. */
	if (vertex != VK_NULL_HANDLE)
		vkDestroyShaderModule(app->device, vertex, NULL);
	if (fragment != VK_NULL_HANDLE)
		vkDestroyShaderModule(app->device, fragment, NULL);
	if (cutout != VK_NULL_HANDLE)
		vkDestroyShaderModule(app->device, cutout, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: every material can be drawn. */
	return VK_SUCCESS;
}

/*
 * Creates one material pipeline.  Blended materials test depth without
 * writing it and mix by straight alpha.  Front faces are counter-clockwise on
 * screen, as in the model.
 */
static VkResult
renderer_pipeline(
	struct aurora_renderer *renderer,
	VkShaderModule vertex,
	VkShaderModule fragment,
	uint32_t alpha,
	uint32_t cull,
	VkPipeline *pipeline)
{
	static const VkDynamicState dynamic_states[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
	struct demo_app *app;
	VkPipelineShaderStageCreateInfo stages[2];
	VkVertexInputBindingDescription bindings[2];
	VkVertexInputAttributeDescription attributes[4];
	VkPipelineVertexInputStateCreateInfo input;
	VkPipelineInputAssemblyStateCreateInfo assembly;
	VkPipelineViewportStateCreateInfo viewport;
	VkPipelineRasterizationStateCreateInfo rasterizer;
	VkPipelineMultisampleStateCreateInfo multisample;
	VkPipelineDepthStencilStateCreateInfo depth;
	VkPipelineColorBlendAttachmentState blend_attachment;
	VkPipelineColorBlendStateCreateInfo blend;
	VkPipelineDynamicStateCreateInfo dynamic;
	VkGraphicsPipelineCreateInfo create;
	VkResult error;

	/* The two stages. */
	app = renderer->app;
	memset(stages, 0, sizeof(stages));
	stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
	stages[0].module = vertex;
	stages[0].pName = "main";
	stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
	stages[1].module = fragment;
	stages[1].pName = "main";

	/* The model's records, and the bone numbers and weights beside them. */
	memset(bindings, 0, sizeof(bindings));
	bindings[0].binding = 0U;
	bindings[0].stride = RENDERER_VERTEX_STRIDE;
	bindings[0].inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
	bindings[1].binding = 1U;
	bindings[1].stride = RENDERER_SKIN_STRIDE;
	bindings[1].inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
	memset(attributes, 0, sizeof(attributes));
	attributes[0].location = 0U;
	attributes[0].binding = 0U;
	attributes[0].format = VK_FORMAT_R32G32B32_SFLOAT;
	attributes[0].offset = (uint32_t)offsetof(struct aurora_vertex, position);
	attributes[1].location = 1U;
	attributes[1].binding = 0U;
	attributes[1].format = VK_FORMAT_R32G32_SFLOAT;
	attributes[1].offset = (uint32_t)offsetof(struct aurora_vertex, uv);
	attributes[2].location = 2U;
	attributes[2].binding = 1U;
	attributes[2].format = VK_FORMAT_R32G32B32A32_SFLOAT;
	attributes[2].offset = (uint32_t)offsetof(struct aurora_skin_vertex, joints);
	attributes[3].location = 3U;
	attributes[3].binding = 1U;
	attributes[3].format = VK_FORMAT_R32G32B32A32_SFLOAT;
	attributes[3].offset = (uint32_t)offsetof(struct aurora_skin_vertex, weights);
	memset(&input, 0, sizeof(input));
	input.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
	input.vertexBindingDescriptionCount = 2U;
	input.pVertexBindingDescriptions = bindings;
	input.vertexAttributeDescriptionCount = 4U;
	input.pVertexAttributeDescriptions = attributes;

	/* Triangle lists, one viewport and scissor set per frame. */
	memset(&assembly, 0, sizeof(assembly));
	assembly.sType = VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO;
	assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
	memset(&viewport, 0, sizeof(viewport));
	viewport.sType = VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO;
	viewport.viewportCount = 1U;
	viewport.scissorCount = 1U;
	memset(&dynamic, 0, sizeof(dynamic));
	dynamic.sType = VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO;
	dynamic.dynamicStateCount = 2U;
	dynamic.pDynamicStates = dynamic_states;

	/* Back faces are culled unless the material is two-sided. */
	memset(&rasterizer, 0, sizeof(rasterizer));
	rasterizer.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
	rasterizer.polygonMode = VK_POLYGON_MODE_FILL;
	rasterizer.cullMode = VK_CULL_MODE_BACK_BIT;
	if (cull == AURORA_CULL_NONE)
		rasterizer.cullMode = VK_CULL_MODE_NONE;
	rasterizer.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
	rasterizer.lineWidth = 1.0f;
	memset(&multisample, 0, sizeof(multisample));
	multisample.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
	multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

	/* Nearer fragments win; blended surfaces do not hide what is behind them. */
	memset(&depth, 0, sizeof(depth));
	depth.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
	depth.depthTestEnable = VK_TRUE;
	depth.depthWriteEnable = VK_TRUE;
	if (alpha == AURORA_ALPHA_BLEND)
		depth.depthWriteEnable = VK_FALSE;
	depth.depthCompareOp = VK_COMPARE_OP_LESS_OR_EQUAL;

	/* Opaque color replaces the target; blended color mixes by its alpha. */
	memset(&blend_attachment, 0, sizeof(blend_attachment));
	blend_attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
	if (alpha == AURORA_ALPHA_BLEND) {
		blend_attachment.blendEnable = VK_TRUE;
		blend_attachment.srcColorBlendFactor = VK_BLEND_FACTOR_SRC_ALPHA;
		blend_attachment.dstColorBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
		blend_attachment.srcAlphaBlendFactor = VK_BLEND_FACTOR_ONE;
		blend_attachment.dstAlphaBlendFactor = VK_BLEND_FACTOR_ONE_MINUS_SRC_ALPHA;
	}
	memset(&blend, 0, sizeof(blend));
	blend.sType = VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO;
	blend.attachmentCount = 1U;
	blend.pAttachments = &blend_attachment;

	/* The pipeline. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO;
	create.stageCount = 2U;
	create.pStages = stages;
	create.pVertexInputState = &input;
	create.pInputAssemblyState = &assembly;
	create.pViewportState = &viewport;
	create.pRasterizationState = &rasterizer;
	create.pMultisampleState = &multisample;
	create.pDepthStencilState = &depth;
	create.pColorBlendState = &blend;
	create.pDynamicState = &dynamic;
	create.layout = renderer->layout;
	create.renderPass = app->pass;
	app->operation = "create a pipeline";
	error = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1U, &create, NULL, pipeline);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the caller owns the pipeline. */
	return VK_SUCCESS;
}
