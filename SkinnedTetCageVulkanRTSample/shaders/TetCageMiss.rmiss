// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#version 460
#extension GL_EXT_ray_tracing : require

layout(location = 0) rayPayloadInEXT vec3 payload;

void main()
{
    const float horizon = 0.5 + 0.5 * gl_WorldRayDirectionEXT.y;
    payload = mix(
        vec3(0.012, 0.022, 0.045),
        vec3(0.060, 0.105, 0.170),
        clamp(horizon, 0.0, 1.0));
}
