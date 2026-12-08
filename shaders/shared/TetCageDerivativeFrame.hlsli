// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Pixel derivative tangent frame; include after raster normalization helpers.
// UV singularities and handedness retain the existing normal-map fallback policy.

#ifndef TET_CAGE_SHARED_TETCAGEDERIVATIVEFRAME_HLSLI
#define TET_CAGE_SHARED_TETCAGEDERIVATIVEFRAME_HLSLI

bool tryBuildDerivativeFrame(
    float3 worldPosition,
    float2 uv,
    float3 normal,
    out float3 tangent,
    out float3 bitangent)
{
    const float3 dpdx = ddx(worldPosition);
    const float3 dpdy = ddy(worldPosition);
    const float2 duvdx = ddx(uv);
    const float2 duvdy = ddy(uv);
    const float determinantUv = duvdx.x * duvdy.y - duvdx.y * duvdy.x;
    tangent = perpendicular(normal);
    bitangent = cross(normal, tangent);
    if (abs(determinantUv) <= 1.0e-10)
        return false;

    const float inverseDeterminantUv = rcp(determinantUv);
    float3 tangentCandidate =
        (dpdx * duvdy.y - dpdy * duvdx.y) * inverseDeterminantUv;
    float3 bitangentCandidate =
        (dpdy * duvdx.x - dpdx * duvdy.x) * inverseDeterminantUv;
    tangentCandidate -= normal * dot(normal, tangentCandidate);
    bitangentCandidate -= normal * dot(normal, bitangentCandidate);
    if (dot(tangentCandidate, tangentCandidate) <= 1.0e-20 ||
        dot(bitangentCandidate, bitangentCandidate) <= 1.0e-20)
    {
        return false;
    }
    tangent = normalize(tangentCandidate);
    const float orientation = dot(cross(normal, tangent), bitangentCandidate);
    if (abs(orientation) <= 1.0e-20)
        return false;
    bitangent = cross(normal, tangent) * (orientation < 0.0 ? -1.0 : 1.0);
    return true;
}

#endif // TET_CAGE_SHARED_TETCAGEDERIVATIVEFRAME_HLSLI
