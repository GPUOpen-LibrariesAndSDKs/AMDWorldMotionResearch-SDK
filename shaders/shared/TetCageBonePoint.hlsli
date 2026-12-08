// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Column-major bone point transform. Include after BoneMatrix is defined.
#ifndef TET_CAGE_SHARED_BONE_POINT_HLSLI
#define TET_CAGE_SHARED_BONE_POINT_HLSLI

float3 transformPoint(BoneMatrix m, float3 p)
{
    return float3(
        m.c0.x * p.x + m.c1.x * p.y + m.c2.x * p.z + m.c3.x,
        m.c0.y * p.x + m.c1.y * p.y + m.c2.y * p.z + m.c3.y,
        m.c0.z * p.x + m.c1.z * p.y + m.c2.z * p.z + m.c3.z);
}

#endif // TET_CAGE_SHARED_BONE_POINT_HLSLI
