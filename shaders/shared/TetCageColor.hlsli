// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Linear-to-sRGB conversion shared by full mesh, tet raster and shadow composite.

#ifndef TET_CAGE_SHARED_TETCAGECOLOR_HLSLI
#define TET_CAGE_SHARED_TETCAGECOLOR_HLSLI

float3 linearToSrgb(float3 linearColor)
{
    linearColor = max(linearColor, 0.0);
    const float3 low = linearColor * 12.92;
    const float3 high = 1.055 * pow(linearColor, 1.0 / 2.4) - 0.055;
    return lerp(high, low, 1.0 - step(0.0031308.xxx, linearColor));
}

#endif // TET_CAGE_SHARED_TETCAGECOLOR_HLSLI
