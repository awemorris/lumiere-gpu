/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The model format "mview 1": text vertices, triangles and materials with
 * PAM textures, read into arrays ready for the GPU.
 */

#ifndef AURORA_MODEL_H
#define AURORA_MODEL_H

#include <stddef.h>
#include <stdint.h>

/* Bounds that keep a malformed or hostile model file from exhausting memory. */
#define AURORA_LINE_MAX		1024U
#define AURORA_NAME_MAX		128U
#define AURORA_PATH_MAX		512U
#define AURORA_TEXTURE_MAX	256U
#define AURORA_MATERIAL_MAX	256U
#define AURORA_MESH_MAX		256U
#define AURORA_VERTEX_MAX	4000000U
#define AURORA_TRIANGLE_MAX	4000000U
#define AURORA_TEXTURE_SIDE_MAX	4096U
#define AURORA_ERROR_MAX		256U

/* How a material's texel alpha is interpreted by the draw that uses it. */
enum aurora_alpha {
	AURORA_ALPHA_OPAQUE = 0,
	AURORA_ALPHA_CUTOUT = 1,
	AURORA_ALPHA_BLEND = 2
};

/* Whether a material's back faces are discarded by the rasterizer. */
enum aurora_cull {
	AURORA_CULL_BACK = 0,
	AURORA_CULL_NONE = 1
};

/*
 * One decoded texture image.
 *
 * The pixels are tightly packed 8-bit RGBA rows, top row first, exactly as
 * they are uploaded to the GPU.  The model owns the storage until it is freed.
 */
struct aurora_texture {
	char file[AURORA_PATH_MAX];
	uint32_t width;
	uint32_t height;
	uint8_t *pixels;
};

/* One material: its texture, how alpha is used, face culling, shading and a base colour. */
struct aurora_material {
	char name[AURORA_NAME_MAX];
	int32_t texture;
	enum aurora_alpha alpha;
	enum aurora_cull cull;
	float color[4];
	int unlit;
	float alpha_cutoff;
	uint32_t triangles;
};

/*
 * One vertex as the vertex shader receives it.
 *
 * The layout is the 32-byte binding stride of the pipeline: position, normal,
 * then texture coordinate, all 32-bit floats.
 */
struct aurora_vertex {
	float position[3];
	float normal[3];
	float uv[2];
};

/*
 * One contiguous run of the sorted index buffer drawn with one material.
 *
 * Groups are ordered opaque, cutout, then blend, so a frame draws them in
 * array order.
 */
struct aurora_group {
	uint32_t material;
	uint32_t first;
	uint32_t count;
};

/*
 * A complete model, as read from model.txt and its textures.
 *
 * Vertices of every mesh share one array; triangle indices are already
 * rebased onto it.  The index array is sorted into draw groups when the text
 * has been read, so the renderer uploads it unchanged.
 */
struct aurora_model {
	struct aurora_texture *textures;
	uint32_t texture_count;
	struct aurora_material *materials;
	uint32_t material_count;
	struct aurora_vertex *vertices;
	uint32_t vertex_count;
	uint32_t vertex_capacity;
	uint32_t *triangles;
	uint32_t triangle_count;
	uint32_t triangle_capacity;
	uint32_t *indices;
	struct aurora_group *groups;
	uint32_t group_count;
	uint32_t mesh_count;
	float minimum[3];
	float maximum[3];
	char error[AURORA_ERROR_MAX];
};

/* The model owns every array it reads; free releases them after any failure. */
int aurora_model_load(struct aurora_model *model, const char *directory);
void aurora_model_free(struct aurora_model *model);

#endif
