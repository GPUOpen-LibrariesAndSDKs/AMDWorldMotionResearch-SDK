// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// World-space tet hit reconstruction and recombination for motion vectors.
// Coordinates remain unclamped; degenerate tets retain the original v0 fallback.

#ifndef TET_CAGE_SHARED_TETCAGEBARYCENTRIC_HLSLI
#define TET_CAGE_SHARED_TETCAGEBARYCENTRIC_HLSLI

float4 barycentricInTet(float3 p, float3 v0, float3 v1, float3 v2, float3 v3)
{
    // Solve the current world-space hit against the current world-space cage
    // tet. Values are intentionally not clamped because augmented clipping can
    // place fragments just outside the exact tet while preserving the affine
    // continuation used by the instance transform.
    const float3 e0 = v1 - v0;
    const float3 e1 = v2 - v0;
    const float3 e2 = v3 - v0;
    const float3 r = p - v0;

    const float denom = dot(e0, cross(e1, e2));
    if (abs(denom) < 1.0e-20f)
    {
        return float4(1.0f, 0.0f, 0.0f, 0.0f);
    }

    const float invDenom = rcp(denom);
    const float b1 = dot(r, cross(e1, e2)) * invDenom;
    const float b2 = dot(e0, cross(r, e2)) * invDenom;
    const float b3 = dot(e0, cross(e1, r)) * invDenom;
    const float b0 = 1.0f - b1 - b2 - b3;
    return float4(b0, b1, b2, b3);
}

float3 recombineTet(float4 b, float3 v0, float3 v1, float3 v2, float3 v3)
{
    return b.x * v0 + b.y * v1 + b.z * v2 + b.w * v3;
}

#endif // TET_CAGE_SHARED_TETCAGEBARYCENTRIC_HLSLI
