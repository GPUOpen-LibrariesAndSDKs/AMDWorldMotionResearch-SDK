// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SHADER GUIDE
// Compute shader stages used before each TLAS build. BuildAnimatedCageCS writes
// the current tweened world-space cage vertices into a UAV. BuildInstanceDescsCS
// consumes those vertices plus the rest-tet inverse bases and writes hardware
// D3D12_RAYTRACING_INSTANCE_DESC records to a UAV used directly by the TLAS build.
// -----------------------------------------------------------------------------
// BuildInstanceDescs.hlsl
//
// GPU animation support for the DXR sample.
//
// The shader library contains two compute entry points. BuildAnimatedCageCS
// first writes the continuously tweened world-space tet-cage vertices into a
// double-buffered UAV. BuildInstanceDescsCS then reads the current tweened cage
// and constructs D3D12_RAYTRACING_INSTANCE_DESC records for the TLAS build.
// Splitting these into two dispatches avoids relying on impossible global
// synchronization within a single compute dispatch.

struct BuildConstants
{
    uint instanceCount;
    uint vertexCount;
    float alpha;
    uint pad0;
};

struct RestTransform
{
    float3 restV0;
    uint valid;
    float4 invRow0;
    float4 invRow1;
    float4 invRow2;
};

struct InstanceInfo
{
    uint tetIndex;
    uint accelerationStructureLo;
    uint accelerationStructureHi;
    uint instanceId;
};

// This HLSL struct is deliberately 64 bytes, matching the public D3D12
// D3D12_RAYTRACING_INSTANCE_DESC memory layout:
//   float Transform[3][4]
//   UINT InstanceID:24 | UINT InstanceMask:8
//   UINT InstanceContributionToHitGroupIndex:24 | UINT Flags:8
//   D3D12_GPU_VIRTUAL_ADDRESS AccelerationStructure
struct DxrInstanceDesc
{
    float4 transform0;
    float4 transform1;
    float4 transform2;
    uint instanceIdAndMask;
    uint hitGroupAndFlags;
    uint accelerationStructureLo;
    uint accelerationStructureHi;
};

ConstantBuffer<BuildConstants> gBuild : register(b0);
StructuredBuffer<float3> gFrame0Vertices : register(t0);
StructuredBuffer<float3> gFrame1Vertices : register(t1);
StructuredBuffer<uint4> gTetIndices : register(t2);
StructuredBuffer<RestTransform> gRestTransforms : register(t3);
StructuredBuffer<InstanceInfo> gInstanceInfo : register(t4);
StructuredBuffer<float3> gCurrentAnimatedCageVertices : register(t5);
RWStructuredBuffer<DxrInstanceDesc> gInstanceDescs : register(u0);
RWStructuredBuffer<float3> gAnimatedCageVertices : register(u1);

struct TransformRows
{
    float3 row0;
    float3 row1;
    float3 row2;
};

TransformRows multiplyAnimatedBasisByRestInverse(float3 a0, float3 a1, float3 a2, float3 a3, RestTransform rest)
{
    const float3 e0 = a1 - a0;
    const float3 e1 = a2 - a0;
    const float3 e2 = a3 - a0;

    // A is the animated basis with columns e0/e1/e2. The inverse rest basis is
    // stored as rows. Build rows of A * inverse(M_rest) explicitly to avoid any
    // row-major/column-major ambiguity between C++ and HLSL matrix conventions.
    TransformRows outRows;
    outRows.row0 = float3(
        e0.x * rest.invRow0.x + e1.x * rest.invRow1.x + e2.x * rest.invRow2.x,
        e0.x * rest.invRow0.y + e1.x * rest.invRow1.y + e2.x * rest.invRow2.y,
        e0.x * rest.invRow0.z + e1.x * rest.invRow1.z + e2.x * rest.invRow2.z);
    outRows.row1 = float3(
        e0.y * rest.invRow0.x + e1.y * rest.invRow1.x + e2.y * rest.invRow2.x,
        e0.y * rest.invRow0.y + e1.y * rest.invRow1.y + e2.y * rest.invRow2.y,
        e0.y * rest.invRow0.z + e1.y * rest.invRow1.z + e2.y * rest.invRow2.z);
    outRows.row2 = float3(
        e0.z * rest.invRow0.x + e1.z * rest.invRow1.x + e2.z * rest.invRow2.x,
        e0.z * rest.invRow0.y + e1.z * rest.invRow1.y + e2.z * rest.invRow2.y,
        e0.z * rest.invRow0.z + e1.z * rest.invRow1.z + e2.z * rest.invRow2.z);
    return outRows;
}

[numthreads(64, 1, 1)]
void BuildAnimatedCageCS(uint3 dispatchThreadId : SV_DispatchThreadID)
{
    const uint vertexIndex = dispatchThreadId.x;
    if (vertexIndex >= gBuild.vertexCount)
    {
        return;
    }

    const float a = saturate(gBuild.alpha);
    gAnimatedCageVertices[vertexIndex] = lerp(gFrame0Vertices[vertexIndex], gFrame1Vertices[vertexIndex], a);
}

[numthreads(64, 1, 1)]
void BuildInstanceDescsCS(uint3 dispatchThreadId : SV_DispatchThreadID)
{
    const uint instanceIndex = dispatchThreadId.x;
    if (instanceIndex >= gBuild.instanceCount)
    {
        return;
    }

    const InstanceInfo info = gInstanceInfo[instanceIndex];
    const uint4 tet = gTetIndices[info.tetIndex];
    const RestTransform rest = gRestTransforms[info.tetIndex];

    DxrInstanceDesc outDesc;

    if (rest.valid == 0)
    {
        // Degenerate rest tetrahedra cannot produce a reliable basis inverse.
        // Keep the BLAS in rest space, matching the CPU reference fallback.
        outDesc.transform0 = float4(1.0, 0.0, 0.0, rest.restV0.x);
        outDesc.transform1 = float4(0.0, 1.0, 0.0, rest.restV0.y);
        outDesc.transform2 = float4(0.0, 0.0, 1.0, rest.restV0.z);
    }
    else
    {
        const float3 p0 = gCurrentAnimatedCageVertices[tet.x];
        const float3 p1 = gCurrentAnimatedCageVertices[tet.y];
        const float3 p2 = gCurrentAnimatedCageVertices[tet.z];
        const float3 p3 = gCurrentAnimatedCageVertices[tet.w];

        const TransformRows m = multiplyAnimatedBasisByRestInverse(p0, p1, p2, p3, rest);
        outDesc.transform0 = float4(m.row0.x, m.row0.y, m.row0.z, p0.x);
        outDesc.transform1 = float4(m.row1.x, m.row1.y, m.row1.z, p0.y);
        outDesc.transform2 = float4(m.row2.x, m.row2.y, m.row2.z, p0.z);
    }

    const uint instanceMask = 0xFFu;
    // Builder/source glTF triangles retain counter-clockwise object-space front
    // winding. Keep culling disabled so mixed sidedness can be decided in
    // AnyHit, and declare that winding once at the instance. DXR facing is based
    // on BLAS object space, so animated/mirrored instance parity must not toggle
    // FRONT_COUNTERCLOCKWISE.
    const uint instanceFlags = 0x1u | 0x2u; // TRIANGLE_CULL_DISABLE | TRIANGLE_FRONT_COUNTERCLOCKWISE.
    outDesc.instanceIdAndMask = (instanceMask << 24) | (info.instanceId & 0x00FFFFFFu);
    outDesc.hitGroupAndFlags = (instanceFlags << 24); // hit-group contribution is zero.
    outDesc.accelerationStructureLo = info.accelerationStructureLo;
    outDesc.accelerationStructureHi = info.accelerationStructureHi;

    gInstanceDescs[instanceIndex] = outDesc;
}
