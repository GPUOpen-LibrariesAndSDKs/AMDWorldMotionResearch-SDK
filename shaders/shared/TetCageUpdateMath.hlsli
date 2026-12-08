// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Cage-update normalization, determinant, instance packing and tet shape.
// Shape uses minimum altitude divided by maximum edge, preserving guard thresholds.

#ifndef TET_CAGE_SHARED_TETCAGEUPDATEMATH_HLSLI
#define TET_CAGE_SHARED_TETCAGEUPDATEMATH_HLSLI

float3 normalizeSafe(float3 v, float3 fallback)
{
    const float l2 = dot(v, v);
    return (l2 > 1.0e-20) ? (v * rsqrt(l2)) : fallback;
}

float determinantFromColumns(float3 c0, float3 c1, float3 c2)
{
    return dot(c0, cross(c1, c2));
}

uint packInstanceIDAndMask(uint instanceID, uint mask)
{
    return (instanceID & 0x00ffffffu) | ((mask & 0xffu) << 24);
}

uint packHitGroupAndFlags(uint hitGroupIndex, uint flags)
{
    return (hitGroupIndex & 0x00ffffffu) | ((flags & 0xffu) << 24);
}

bool finiteFloat3(float3 value)
{
    return all(isfinite(value));
}

float minimumTetAltitudeOverMaximumEdge(
    float3 v0,
    float3 v1,
    float3 v2,
    float3 v3)
{
    const float volume6 = abs(determinantFromColumns(v1 - v0, v2 - v0, v3 - v0));
    if (!isfinite(volume6) || volume6 <= 1.0e-30)
        return 0.0;

    const float maximumEdge = max(
        max(max(length(v1 - v0), length(v2 - v0)), max(length(v3 - v0), length(v2 - v1))),
        max(length(v3 - v1), length(v3 - v2)));
    if (!isfinite(maximumEdge) || maximumEdge <= 1.0e-30)
        return 0.0;

    const float area0 = length(cross(v2 - v1, v3 - v1));
    const float area1 = length(cross(v3 - v0, v2 - v0));
    const float area2 = length(cross(v1 - v0, v3 - v0));
    const float area3 = length(cross(v2 - v0, v1 - v0));
    const float minimumArea = min(min(area0, area1), min(area2, area3));
    if (!isfinite(minimumArea) || minimumArea <= 1.0e-30)
        return 0.0;

    const float altitude0 = volume6 / area0;
    const float altitude1 = volume6 / area1;
    const float altitude2 = volume6 / area2;
    const float altitude3 = volume6 / area3;
    return min(min(altitude0, altitude1), min(altitude2, altitude3)) / maximumEdge;
}

#endif // TET_CAGE_SHARED_TETCAGEUPDATEMATH_HLSLI
