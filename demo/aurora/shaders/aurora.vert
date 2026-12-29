/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Skins one model vertex with up to four bone matrices and transforms it to
 * clip space.  The model is unlit, so the normal is not read.
 *
 * Each bone in set 1 is a std140 mat3x4 whose three columns hold the three
 * rows of a row-major 3x4 affine bind-to-posed transform.
 */
#version 450

layout(location = 0) in vec3 position;
layout(location = 1) in vec2 texture_position;
layout(location = 2) in vec4 joints;
layout(location = 3) in vec4 weights;

layout(location = 0) out vec2 texture_coordinate;

layout(std140, set = 1, binding = 0) uniform Bones {
    mat3x4 bone[256];
} rig;

layout(push_constant) uniform View {
    mat4 clip;
    vec4 color;
    float alpha_cutoff;
} view;

void main()
{
    mat3x4 m = rig.bone[uint(joints.x)] * weights.x +
               rig.bone[uint(joints.y)] * weights.y +
               rig.bone[uint(joints.z)] * weights.z +
               rig.bone[uint(joints.w)] * weights.w;

    vec4 bind = vec4(position, 1.0);
    vec3 posed = vec3(dot(m[0], bind), dot(m[1], bind), dot(m[2], bind));

    texture_coordinate = texture_position;
    gl_Position = view.clip * vec4(posed, 1.0);
}
