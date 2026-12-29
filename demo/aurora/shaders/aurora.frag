/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Colors an unlit opaque or blended fragment: texel times material color.
 */
#version 450

layout(set = 0, binding = 0) uniform sampler2D surface_texture;

layout(location = 0) in vec2 texture_coordinate;

layout(location = 0) out vec4 fragment_color;

layout(push_constant) uniform View {
    mat4 clip;
    vec4 color;
    float alpha_cutoff;
} view;

void main()
{
    fragment_color = texture(surface_texture, texture_coordinate) * view.color;
}
