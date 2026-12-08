// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#version 460
#extension GL_EXT_ray_tracing : require
#extension GL_GOOGLE_include_directive : require
#include "TetCageShadow.glsl"

layout(location = 1) rayPayloadInEXT ShadowRayPayload shadowPayload;

void main()
{
    // Accepted blockers leave visible at zero; a miss restores direct light.
    shadowPayload.visible = 1u;
}
