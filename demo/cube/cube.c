/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The cube's geometry, textures, pipeline and draw.
 *
 * Each face has its own four vertices, so it keeps its own texture
 * coordinates and its layer in the six-layer texture array.  The cube turns
 * about the x and y axes by the time, is seen by a camera 4.5 units away with
 * a 45 degree vertical field of view, and is lit by one directional light.
 */

#include "cube.h"
#include "texture.h"
#include "shaders/shaders.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Half the cube's side. */
#define CUBE_HALF		0.9f

/* The camera distance, clip planes and focal length (cot of 22.5 degrees). */
#define CUBE_DISTANCE		4.5f
#define CUBE_NEAR		1.0f
#define CUBE_FAR		10.0f
#define CUBE_FOCAL		2.41421356f

/* The starting angles and the turning speed, in radians and radians per second. */
#define CUBE_START_X		0.45
#define CUBE_START_Y		(-0.62)
#define CUBE_SPEED_X		(0.017 * 60.0)
#define CUBE_SPEED_Y		(0.025 * 60.0)

/* The number of vertices and indices: four and six per face. */
#define CUBE_VERTICES		24U
#define CUBE_INDICES		36U

/* One vertex as the vertex shader reads it. */
struct cube_vertex {
	float position[3];
	float normal[3];
	float uv[2];
	float face;
};

/* The push constants of the draw. */
struct cube_push {
	float transform[16];
	float light[4];
};

/* The corners of each face, counter-clockwise seen from outside, starting at the bottom left. */
static const float face_corners[CUBE_TEXTURE_FACES][4][3] = {
	{ { -1, -1,  1 }, {  1, -1,  1 }, {  1,  1,  1 }, { -1,  1,  1 } },
	{ {  1, -1, -1 }, { -1, -1, -1 }, { -1,  1, -1 }, {  1,  1, -1 } },
	{ {  1, -1,  1 }, {  1, -1, -1 }, {  1,  1, -1 }, {  1,  1,  1 } },
	{ { -1, -1, -1 }, { -1, -1,  1 }, { -1,  1,  1 }, { -1,  1, -1 } },
	{ { -1,  1,  1 }, {  1,  1,  1 }, {  1,  1, -1 }, { -1,  1, -1 } },
	{ { -1, -1, -1 }, {  1, -1, -1 }, {  1, -1,  1 }, { -1, -1,  1 } }
};

/* The outward normal of each face: faces 1 to 6 are +z, -z, +x, -x, +y, -y. */
static const float face_normals[CUBE_TEXTURE_FACES][3] = {
	{  0,  0,  1 },
	{  0,  0, -1 },
	{  1,  0,  0 },
	{ -1,  0,  0 },
	{  0,  1,  0 },
	{  0, -1,  0 }
};

/* The texture coordinates of the four corners: (0, 0) is the top left. */
static const float corner_uv[4][2] = {
	{ 0, 1 }, { 1, 1 }, { 1, 0 }, { 0, 0 }
};

static VkResult cube_geometry(struct cube *cube);
static VkResult cube_textures(struct cube *cube);
static VkResult cube_descriptors(struct cube *cube);
static VkResult cube_pipeline(struct cube *cube);
static void cube_transform(double seconds, float aspect, struct cube_push *push);

/*
 * Creates the cube's buffers, textures, descriptor set and pipeline.
 */
VkResult
cube_create(
	struct cube *cube,
	struct demo_app *app)
{
	VkResult error;

	/* Every object hangs off the app's device. */
	cube->app = app;

	/* The vertices and indices. */
	error = cube_geometry(cube);
	if (error != VK_SUCCESS)
		return error;

	/* The six face textures and the sampler. */
	error = cube_textures(cube);
	if (error != VK_SUCCESS)
		return error;

	/* The one descriptor set. */
	error = cube_descriptors(cube);
	if (error != VK_SUCCESS)
		return error;

	/* The pipeline. */
	error = cube_pipeline(cube);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the cube can be drawn. */
	return VK_SUCCESS;
}

/*
 * Records one draw of the cube at the given time.
 */
void
cube_record(
	void *context,
	VkCommandBuffer command,
	double seconds)
{
	struct cube *cube;
	struct cube_push push;
	VkDeviceSize offset;
	float aspect;

	/* The transform of this frame. */
	cube = context;
	aspect = (float)cube->app->extent.width / (float)cube->app->extent.height;
	cube_transform(seconds, aspect, &push);

	/* One indexed draw of the twelve triangles. */
	offset = 0U;
	vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, cube->pipeline);
	vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_GRAPHICS, cube->layout, 0U, 1U, &cube->set, 0U, NULL);
	vkCmdBindVertexBuffers(command, 0U, 1U, &cube->vertices, &offset);
	vkCmdBindIndexBuffer(command, cube->indices, 0U, VK_INDEX_TYPE_UINT16);
	vkCmdPushConstants(command, cube->layout, VK_SHADER_STAGE_VERTEX_BIT, 0U, (uint32_t)sizeof(push), &push);
	vkCmdDrawIndexed(command, CUBE_INDICES, 1U, 0U, 0, 0U);

	/* Succeeded: the cube is recorded. */
	return;
}

/*
 * Destroys the cube's objects; harmless on a partly created cube.
 */
void
cube_destroy(
	struct cube *cube)
{
	VkDevice device;

	/* Nothing was made without a device. */
	if (cube->app == NULL || cube->app->device == VK_NULL_HANDLE)
		return;
	device = cube->app->device;
	vkDeviceWaitIdle(device);

	/* Each object, users before what they use. */
	if (cube->pipeline != VK_NULL_HANDLE)
		vkDestroyPipeline(device, cube->pipeline, NULL);
	if (cube->layout != VK_NULL_HANDLE)
		vkDestroyPipelineLayout(device, cube->layout, NULL);
	if (cube->pool != VK_NULL_HANDLE)
		vkDestroyDescriptorPool(device, cube->pool, NULL);
	if (cube->set_layout != VK_NULL_HANDLE)
		vkDestroyDescriptorSetLayout(device, cube->set_layout, NULL);
	if (cube->sampler != VK_NULL_HANDLE)
		vkDestroySampler(device, cube->sampler, NULL);
	if (cube->texture_view != VK_NULL_HANDLE)
		vkDestroyImageView(device, cube->texture_view, NULL);
	if (cube->texture != VK_NULL_HANDLE)
		vkDestroyImage(device, cube->texture, NULL);
	if (cube->texture_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, cube->texture_memory, NULL);
	if (cube->indices != VK_NULL_HANDLE)
		vkDestroyBuffer(device, cube->indices, NULL);
	if (cube->index_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, cube->index_memory, NULL);
	if (cube->vertices != VK_NULL_HANDLE)
		vkDestroyBuffer(device, cube->vertices, NULL);
	if (cube->vertex_memory != VK_NULL_HANDLE)
		vkFreeMemory(device, cube->vertex_memory, NULL);
	memset(cube, 0, sizeof(*cube));

	/* Succeeded: the cube is gone. */
	return;
}

/* Builds the 24 vertices and 36 indices. */
static VkResult
cube_geometry(
	struct cube *cube)
{
	static const uint16_t quad[6] = { 0U, 1U, 2U, 0U, 2U, 3U };
	struct cube_vertex vertices[CUBE_VERTICES];
	struct cube_vertex *vertex;
	uint16_t indices[CUBE_INDICES];
	uint32_t face;
	uint32_t corner;
	uint32_t axis;
	VkResult error;

	/* Four corners per face, two triangles over them. */
	for (face = 0U; face < CUBE_TEXTURE_FACES; face++) {
		for (corner = 0U; corner < 4U; corner++) {
			vertex = &vertices[face * 4U + corner];
			for (axis = 0U; axis < 3U; axis++) {
				vertex->position[axis] = face_corners[face][corner][axis] * CUBE_HALF;
				vertex->normal[axis] = face_normals[face][axis];
			}
			vertex->uv[0] = corner_uv[corner][0];
			vertex->uv[1] = corner_uv[corner][1];
			vertex->face = (float)face;
		}
		for (corner = 0U; corner < 6U; corner++)
			indices[face * 6U + corner] = (uint16_t)(face * 4U + quad[corner]);
	}

	/* Both buffers are small and stay in host-visible memory. */
	error = demo_buffer_create(cube->app, sizeof(vertices), VK_BUFFER_USAGE_VERTEX_BUFFER_BIT, vertices, &cube->vertices, &cube->vertex_memory);
	if (error != VK_SUCCESS)
		return error;
	error = demo_buffer_create(cube->app, sizeof(indices), VK_BUFFER_USAGE_INDEX_BUFFER_BIT, indices, &cube->indices, &cube->index_memory);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the geometry is in place. */
	return VK_SUCCESS;
}

/* Generates the faces, uploads them through a staging buffer into a six-layer array, and makes the sampler. */
static VkResult
cube_textures(
	struct cube *cube)
{
	struct demo_app *app;
	uint8_t *pixels;
	VkBuffer staging;
	VkDeviceMemory staging_memory;
	VkImageMemoryBarrier barrier;
	VkBufferImageCopy copies[CUBE_TEXTURE_FACES];
	VkImageViewCreateInfo view;
	VkSamplerCreateInfo sampler;
	VkFormatProperties properties;
	uint32_t face;
	VkResult error;

	/* Draws the six faces one after another. */
	app = cube->app;
	staging = VK_NULL_HANDLE;
	staging_memory = VK_NULL_HANDLE;
	pixels = malloc((size_t)CUBE_TEXTURE_BYTES * CUBE_TEXTURE_FACES);
	app->operation = "allocate the textures";
	if (pixels == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	for (face = 0U; face < CUBE_TEXTURE_FACES; face++)
		cube_texture_fill(pixels + (size_t)CUBE_TEXTURE_BYTES * face, face);

	/* The staging copy the GPU reads from. */
	error = demo_buffer_create(app, (VkDeviceSize)CUBE_TEXTURE_BYTES * CUBE_TEXTURE_FACES, VK_BUFFER_USAGE_TRANSFER_SRC_BIT, pixels, &staging, &staging_memory);
	free(pixels);
	if (error != VK_SUCCESS)
		goto out;

	/* The texture array, one layer per face. */
	error = demo_image_create(app, VK_FORMAT_R8G8B8A8_UNORM, CUBE_TEXTURE_SIDE, CUBE_TEXTURE_SIDE, CUBE_TEXTURE_FACES, 1U,
				  VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_SAMPLED_BIT, &cube->texture, &cube->texture_memory);
	if (error != VK_SUCCESS)
		goto out;

	/* Records the upload: to a transfer destination, copy, to shader reading. */
	error = demo_commands_begin(app);
	if (error != VK_SUCCESS)
		goto out;
	memset(&barrier, 0, sizeof(barrier));
	barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
	barrier.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	barrier.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
	barrier.image = cube->texture;
	barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	barrier.subresourceRange.levelCount = 1U;
	barrier.subresourceRange.layerCount = CUBE_TEXTURE_FACES;
	vkCmdPipelineBarrier(app->command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT, 0U, 0U, NULL, 0U, NULL, 1U, &barrier);
	memset(copies, 0, sizeof(copies));
	for (face = 0U; face < CUBE_TEXTURE_FACES; face++) {
		copies[face].bufferOffset = (VkDeviceSize)CUBE_TEXTURE_BYTES * face;
		copies[face].imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
		copies[face].imageSubresource.baseArrayLayer = face;
		copies[face].imageSubresource.layerCount = 1U;
		copies[face].imageExtent.width = CUBE_TEXTURE_SIDE;
		copies[face].imageExtent.height = CUBE_TEXTURE_SIDE;
		copies[face].imageExtent.depth = 1U;
	}
	vkCmdCopyBufferToImage(app->command, staging, cube->texture, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, CUBE_TEXTURE_FACES, copies);
	barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
	barrier.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
	barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	vkCmdPipelineBarrier(app->command, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT, 0U, 0U, NULL, 0U, NULL, 1U, &barrier);
	error = demo_commands_run(app);
	if (error != VK_SUCCESS)
		goto out;

	/* A view of all six layers. */
	memset(&view, 0, sizeof(view));
	view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
	view.image = cube->texture;
	view.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
	view.format = VK_FORMAT_R8G8B8A8_UNORM;
	view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	view.subresourceRange.levelCount = 1U;
	view.subresourceRange.layerCount = CUBE_TEXTURE_FACES;
	app->operation = "create the texture view";
	error = vkCreateImageView(app->device, &view, NULL, &cube->texture_view);
	if (error != VK_SUCCESS)
		goto out;

	/* Linear sampling where the format allows it, clamped at the edges. */
	vkGetPhysicalDeviceFormatProperties(app->physical, VK_FORMAT_R8G8B8A8_UNORM, &properties);
	memset(&sampler, 0, sizeof(sampler));
	sampler.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
	sampler.magFilter = VK_FILTER_NEAREST;
	sampler.minFilter = VK_FILTER_NEAREST;
	if ((properties.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT) != 0U) {
		sampler.magFilter = VK_FILTER_LINEAR;
		sampler.minFilter = VK_FILTER_LINEAR;
	}
	sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
	sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
	sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
	sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
	app->operation = "create the sampler";
	error = vkCreateSampler(app->device, &sampler, NULL, &cube->sampler);

out:
	/* The staging buffer has served. */
	if (staging != VK_NULL_HANDLE)
		vkDestroyBuffer(app->device, staging, NULL);
	if (staging_memory != VK_NULL_HANDLE)
		vkFreeMemory(app->device, staging_memory, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the textures can be sampled. */
	return VK_SUCCESS;
}

/* Makes the descriptor set that names the texture array and its sampler. */
static VkResult
cube_descriptors(
	struct cube *cube)
{
	struct demo_app *app;
	VkDescriptorSetLayoutBinding binding;
	VkDescriptorSetLayoutCreateInfo layout;
	VkDescriptorPoolSize size;
	VkDescriptorPoolCreateInfo pool;
	VkDescriptorSetAllocateInfo allocate;
	VkDescriptorImageInfo image;
	VkWriteDescriptorSet write;
	VkResult error;

	/* One combined image sampler for the fragment shader. */
	app = cube->app;
	memset(&binding, 0, sizeof(binding));
	binding.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	binding.descriptorCount = 1U;
	binding.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
	memset(&layout, 0, sizeof(layout));
	layout.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
	layout.bindingCount = 1U;
	layout.pBindings = &binding;
	app->operation = "create the descriptor set layout";
	error = vkCreateDescriptorSetLayout(app->device, &layout, NULL, &cube->set_layout);
	if (error != VK_SUCCESS)
		return error;

	/* A pool for the one set. */
	memset(&size, 0, sizeof(size));
	size.type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	size.descriptorCount = 1U;
	memset(&pool, 0, sizeof(pool));
	pool.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
	pool.maxSets = 1U;
	pool.poolSizeCount = 1U;
	pool.pPoolSizes = &size;
	app->operation = "create the descriptor pool";
	error = vkCreateDescriptorPool(app->device, &pool, NULL, &cube->pool);
	if (error != VK_SUCCESS)
		return error;

	/* The set. */
	memset(&allocate, 0, sizeof(allocate));
	allocate.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
	allocate.descriptorPool = cube->pool;
	allocate.descriptorSetCount = 1U;
	allocate.pSetLayouts = &cube->set_layout;
	app->operation = "allocate the descriptor set";
	error = vkAllocateDescriptorSets(app->device, &allocate, &cube->set);
	if (error != VK_SUCCESS)
		return error;

	/* Points the set at the texture. */
	memset(&image, 0, sizeof(image));
	image.sampler = cube->sampler;
	image.imageView = cube->texture_view;
	image.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
	memset(&write, 0, sizeof(write));
	write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
	write.dstSet = cube->set;
	write.descriptorCount = 1U;
	write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
	write.pImageInfo = &image;
	vkUpdateDescriptorSets(app->device, 1U, &write, 0U, NULL);

	/* Succeeded: the texture is bound by the set. */
	return VK_SUCCESS;
}

/* Builds the pipeline: depth tested, back faces culled, viewport and scissor dynamic. */
static VkResult
cube_pipeline(
	struct cube *cube)
{
	static const VkDynamicState dynamic_states[2] = { VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR };
	struct demo_app *app;
	VkShaderModule vertex;
	VkShaderModule fragment;
	VkPushConstantRange range;
	VkPipelineLayoutCreateInfo layout;
	VkPipelineShaderStageCreateInfo stages[2];
	VkVertexInputBindingDescription binding;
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

	/* The push constants go to the vertex shader only. */
	app = cube->app;
	memset(&range, 0, sizeof(range));
	range.stageFlags = VK_SHADER_STAGE_VERTEX_BIT;
	range.size = (uint32_t)sizeof(struct cube_push);
	memset(&layout, 0, sizeof(layout));
	layout.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
	layout.setLayoutCount = 1U;
	layout.pSetLayouts = &cube->set_layout;
	layout.pushConstantRangeCount = 1U;
	layout.pPushConstantRanges = &range;
	app->operation = "create the pipeline layout";
	error = vkCreatePipelineLayout(app->device, &layout, NULL, &cube->layout);
	if (error != VK_SUCCESS)
		return error;

	/* The two shader modules, needed only until the pipeline exists. */
	vertex = VK_NULL_HANDLE;
	fragment = VK_NULL_HANDLE;
	error = demo_shader_module(app, cube_vert_spv, sizeof(cube_vert_spv), &vertex);
	if (error != VK_SUCCESS)
		goto out;
	error = demo_shader_module(app, cube_frag_spv, sizeof(cube_frag_spv), &fragment);
	if (error != VK_SUCCESS)
		goto out;
	memset(stages, 0, sizeof(stages));
	stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
	stages[0].module = vertex;
	stages[0].pName = "main";
	stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
	stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
	stages[1].module = fragment;
	stages[1].pName = "main";

	/* Position, normal, texture coordinate and face number from one buffer. */
	memset(&binding, 0, sizeof(binding));
	binding.stride = (uint32_t)sizeof(struct cube_vertex);
	binding.inputRate = VK_VERTEX_INPUT_RATE_VERTEX;
	memset(attributes, 0, sizeof(attributes));
	attributes[0].location = 0U;
	attributes[0].format = VK_FORMAT_R32G32B32_SFLOAT;
	attributes[0].offset = (uint32_t)offsetof(struct cube_vertex, position);
	attributes[1].location = 1U;
	attributes[1].format = VK_FORMAT_R32G32B32_SFLOAT;
	attributes[1].offset = (uint32_t)offsetof(struct cube_vertex, normal);
	attributes[2].location = 2U;
	attributes[2].format = VK_FORMAT_R32G32_SFLOAT;
	attributes[2].offset = (uint32_t)offsetof(struct cube_vertex, uv);
	attributes[3].location = 3U;
	attributes[3].format = VK_FORMAT_R32_SFLOAT;
	attributes[3].offset = (uint32_t)offsetof(struct cube_vertex, face);
	memset(&input, 0, sizeof(input));
	input.sType = VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO;
	input.vertexBindingDescriptionCount = 1U;
	input.pVertexBindingDescriptions = &binding;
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

	/* Faces are counter-clockwise seen from outside; the back ones are culled. */
	memset(&rasterizer, 0, sizeof(rasterizer));
	rasterizer.sType = VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO;
	rasterizer.polygonMode = VK_POLYGON_MODE_FILL;
	rasterizer.cullMode = VK_CULL_MODE_BACK_BIT;
	rasterizer.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
	rasterizer.lineWidth = 1.0f;
	memset(&multisample, 0, sizeof(multisample));
	multisample.sType = VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO;
	multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;

	/* Depth tested; color written unblended. */
	memset(&depth, 0, sizeof(depth));
	depth.sType = VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO;
	depth.depthTestEnable = VK_TRUE;
	depth.depthWriteEnable = VK_TRUE;
	depth.depthCompareOp = VK_COMPARE_OP_LESS;
	memset(&blend_attachment, 0, sizeof(blend_attachment));
	blend_attachment.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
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
	create.layout = cube->layout;
	create.renderPass = app->pass;
	app->operation = "create the pipeline";
	error = vkCreateGraphicsPipelines(app->device, VK_NULL_HANDLE, 1U, &create, NULL, &cube->pipeline);

out:
	/* The modules are not needed once the pipeline is made. */
	if (vertex != VK_NULL_HANDLE)
		vkDestroyShaderModule(app->device, vertex, NULL);
	if (fragment != VK_NULL_HANDLE)
		vkDestroyShaderModule(app->device, fragment, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the cube can be drawn. */
	return VK_SUCCESS;
}

/*
 * The transform and the object-space light of one frame.
 *
 * The rotation is about x after y.  The projection puts x right, y down and
 * depth in [0, w], with the camera on the +z axis looking back at the origin.
 */
static void
cube_transform(
	double seconds,
	float aspect,
	struct cube_push *push)
{
	float rotation[3][3];
	float rows[4][4];
	float light[3];
	float length;
	float angle_x;
	float angle_y;
	float sine_x;
	float cosine_x;
	float sine_y;
	float cosine_y;
	float depth_scale;
	float depth_offset;
	uint32_t row;
	uint32_t column;

	/* The angles the time gives. */
	angle_x = (float)fmod(CUBE_START_X + seconds * CUBE_SPEED_X, 6.283185307179586);
	angle_y = (float)fmod(CUBE_START_Y + seconds * CUBE_SPEED_Y, 6.283185307179586);
	sine_x = sinf(angle_x);
	cosine_x = cosf(angle_x);
	sine_y = sinf(angle_y);
	cosine_y = cosf(angle_y);

	/* The rotation Rx(angle_x) * Ry(angle_y). */
	rotation[0][0] = cosine_y;
	rotation[0][1] = 0.0f;
	rotation[0][2] = sine_y;
	rotation[1][0] = sine_x * sine_y;
	rotation[1][1] = cosine_x;
	rotation[1][2] = -sine_x * cosine_y;
	rotation[2][0] = -cosine_x * sine_y;
	rotation[2][1] = sine_x;
	rotation[2][2] = cosine_x * cosine_y;

	/* The rows of projection * view * rotation. */
	depth_scale = CUBE_FAR / (CUBE_FAR - CUBE_NEAR);
	depth_offset = -(CUBE_FAR * CUBE_NEAR) / (CUBE_FAR - CUBE_NEAR);
	for (column = 0U; column < 3U; column++) {
		rows[0][column] = CUBE_FOCAL / aspect * rotation[0][column];
		rows[1][column] = -CUBE_FOCAL * rotation[1][column];
		rows[2][column] = -depth_scale * rotation[2][column];
		rows[3][column] = -rotation[2][column];
	}
	rows[0][3] = 0.0f;
	rows[1][3] = 0.0f;
	rows[2][3] = depth_scale * CUBE_DISTANCE + depth_offset;
	rows[3][3] = CUBE_DISTANCE;

	/* The shader's matrix is stored column by column. */
	for (column = 0U; column < 4U; column++) {
		for (row = 0U; row < 4U; row++)
			push->transform[column * 4U + row] = rows[row][column];
	}

	/* The world light, taken into the cube's space by the transposed rotation. */
	light[0] = 0.15f;
	light[1] = 0.45f;
	light[2] = 0.88f;
	length = sqrtf(light[0] * light[0] + light[1] * light[1] + light[2] * light[2]);
	for (column = 0U; column < 3U; column++) {
		push->light[column] = (rotation[0][column] * light[0] + rotation[1][column] * light[1] + rotation[2][column] * light[2]) / length;
	}
	push->light[3] = 0.0f;

	/* Succeeded: the frame's constants are ready. */
	return;
}
