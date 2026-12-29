/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Transforms a cube vertex and lights its face with one directional light.
 */
#version 450

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec2 uv;
layout(location = 3) in float face;

layout(location = 0) out vec3 texture_position;
layout(location = 1) out float brightness;

/* The light direction is given in the cube's own space. */
layout(push_constant) uniform View {
    mat4 transform;
    vec4 light;
} view;

const float ambient = 0.60;
const float diffuse = 0.40;

void main()
{
    gl_Position = view.transform * vec4(position, 1.0);
    texture_position = vec3(uv, face);
    brightness = clamp(ambient + diffuse * max(dot(normal, view.light.xyz), 0.0), 0.0, 1.0);
}
