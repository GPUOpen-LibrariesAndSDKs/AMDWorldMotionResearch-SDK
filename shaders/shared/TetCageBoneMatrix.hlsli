// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Column-major BoneMatrix upper-3x3 direction transport.
// Include after the consumer defines BoneMatrix; no resource declarations.

#ifndef TET_CAGE_SHARED_TETCAGEBONEMATRIX_HLSLI
#define TET_CAGE_SHARED_TETCAGEBONEMATRIX_HLSLI



float3 transformNormalUpper3x3(BoneMatrix m, float3 n)
{
    return float3(
        m.c0.x * n.x + m.c1.x * n.y + m.c2.x * n.z,
        m.c0.y * n.x + m.c1.y * n.y + m.c2.y * n.z,
        m.c0.z * n.x + m.c1.z * n.y + m.c2.z * n.z);
}

#endif // TET_CAGE_SHARED_TETCAGEBONEMATRIX_HLSLI
