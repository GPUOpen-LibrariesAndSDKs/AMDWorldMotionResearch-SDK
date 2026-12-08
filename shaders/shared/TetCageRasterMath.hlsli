// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Raster normal normalization and perpendicular direction.
// Preserve the existing raster signature and 1.0e-20 normalization threshold.

#ifndef TET_CAGE_SHARED_TETCAGERASTERMATH_HLSLI
#define TET_CAGE_SHARED_TETCAGERASTERMATH_HLSLI

float3 normalizeSafe(float3 value, float3 fallback)
{
    const float lengthSquared = dot(value, value);
    return lengthSquared > 1.0e-20 ? value * rsqrt(lengthSquared) : fallback;
}

float3 perpendicular(float3 normal)
{
    const float3 helper = abs(normal.y) < 0.9
        ? float3(0.0, 1.0, 0.0)
        : float3(1.0, 0.0, 0.0);
    return normalizeSafe(cross(helper, normal), float3(1.0, 0.0, 0.0));
}

#endif // TET_CAGE_SHARED_TETCAGERASTERMATH_HLSLI
