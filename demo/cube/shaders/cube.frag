/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Samples the face's layer of the texture array and applies the brightness.
 */
#version 450

layout(set = 0, binding = 0) uniform sampler2DArray faces;

layout(location = 0) in vec3 texture_position;
layout(location = 1) in float brightness;

layout(location = 0) out vec4 color;

void main()
{
    vec4 texel = texture(faces, texture_position);

    color = vec4(texel.rgb * brightness, 1.0);
}
