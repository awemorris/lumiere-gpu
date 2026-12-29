/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The camera and the clip transform of the model turning about its vertical
 * axis.
 */

#include "aurora.h"

#include <math.h>
#include <string.h>

/* The vertical field of view in degrees, and the margin around the model. */
#define CAMERA_FOV_DEGREES	45.0f
#define CAMERA_MARGIN		1.05f

static float camera_radians(float degrees);

/*
 * Places the camera in front of the model so its bounding sphere is visible.
 */
void
aurora_camera_fit(
	struct aurora_camera *camera,
	const float minimum[3],
	const float maximum[3],
	float aspect)
{
	float extent[3];
	float half_angle;
	float horizontal;
	float vertical_distance;
	float horizontal_distance;
	uint32_t axis;

	/* The model turns about the centre of its bounds. */
	memset(camera, 0, sizeof(*camera));
	for (axis = 0U; axis < 3U; axis++) {
		camera->center[axis] = 0.5f * (minimum[axis] + maximum[axis]);
		extent[axis] = maximum[axis] - minimum[axis];
	}

	/* The sphere around the box; an empty box still gets a usable size. */
	camera->radius = 0.5f * sqrtf(extent[0] * extent[0] + extent[1] * extent[1] + extent[2] * extent[2]);
	if (!(camera->radius > 1.0e-6f))
		camera->radius = 1.0f;

	/* The sphere must fit both fields of view; the narrower decides. */
	half_angle = camera_radians(0.5f * CAMERA_FOV_DEGREES);
	horizontal = atanf(tanf(half_angle) * aspect);
	vertical_distance = camera->radius / sinf(half_angle);
	horizontal_distance = camera->radius / sinf(horizontal);
	camera->distance = vertical_distance;
	if (horizontal_distance > camera->distance)
		camera->distance = horizontal_distance;
	camera->distance *= CAMERA_MARGIN;

	/* Succeeded: the camera frames the model. */
	return;
}

/*
 * Computes the clip transform of the model turned by yaw degrees, as the
 * columns of a 4 by 4 matrix.  Clip y points down and depth is in [0, w].
 */
void
aurora_camera_clip(
	const struct aurora_camera *camera,
	float yaw,
	float aspect,
	float clip[16])
{
	float rotation[9];
	float translation[3];
	float cosine;
	float sine;
	float focal;
	float near_plane;
	float far_plane;
	float depth_scale;
	float depth_offset;
	uint32_t column;
	uint32_t row;

	/* The rotation about the vertical axis, stored column by column. */
	cosine = cosf(camera_radians(yaw));
	sine = sinf(camera_radians(yaw));
	memset(rotation, 0, sizeof(rotation));
	rotation[0] = cosine;
	rotation[2] = -sine;
	rotation[4] = 1.0f;
	rotation[6] = sine;
	rotation[8] = cosine;

	/* The translation moves the turned centre onto the view axis, in front. */
	for (row = 0U; row < 3U; row++) {
		translation[row] = 0.0f;
		for (column = 0U; column < 3U; column++)
			translation[row] -= rotation[column * 3U + row] * camera->center[column];
	}
	translation[2] -= camera->distance;

	/* The depth range brackets the sphere. */
	far_plane = camera->distance + 2.0f * camera->radius;
	near_plane = camera->distance - 2.0f * camera->radius;
	if (near_plane < camera->distance * 0.01f)
		near_plane = camera->distance * 0.01f;
	focal = 1.0f / tanf(camera_radians(0.5f * CAMERA_FOV_DEGREES));
	depth_scale = far_plane / (near_plane - far_plane);
	depth_offset = near_plane * far_plane / (near_plane - far_plane);

	/* Projection times view: each column projects one view matrix column. */
	for (column = 0U; column < 3U; column++) {
		clip[column * 4U + 0U] = focal / aspect * rotation[column * 3U + 0U];
		clip[column * 4U + 1U] = -focal * rotation[column * 3U + 1U];
		clip[column * 4U + 2U] = depth_scale * rotation[column * 3U + 2U];
		clip[column * 4U + 3U] = -rotation[column * 3U + 2U];
	}
	clip[12] = focal / aspect * translation[0];
	clip[13] = -focal * translation[1];
	clip[14] = depth_scale * translation[2] + depth_offset;
	clip[15] = -translation[2];

	/* Succeeded: the transform is ready. */
	return;
}

/* Converts degrees to radians. */
static float
camera_radians(
	float degrees)
{
	/* The angle in radians. */
	return degrees * 3.14159265358979f / 180.0f;
}
