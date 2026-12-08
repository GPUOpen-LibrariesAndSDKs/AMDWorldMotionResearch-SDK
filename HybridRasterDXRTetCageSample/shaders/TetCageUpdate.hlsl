// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// TetCageUpdate.hlsl
//
// GPU-side copy-major animation update for the raster/DXR comparison sample.
// The CPU samples current/previous glTF bone matrices for each logical copy.
// Cage vertices are skinned and non-empty tets produce affine TLAS descriptors.
// This host uses rest-space LBS. The loader rejects DQS and quality reason
// tables requiring direct fragments. Descriptor classification retains its
// shared constant/instance layout; this host disables direct/quality fallback
// and supplies static BLAS addresses for both address slots.

struct Constants
{
    uint vertexCount;             // Per copy.
    uint tetCount;                // Per copy, including empty tets.
    uint compactInstanceCount;    // Per copy, non-empty mini-mesh BLASes.
    uint boneCount;               // Per copy.

    uint microVertexCount;        // Per copy.
    uint copyCount;
    uint totalCageVertexCount;
    uint totalInstanceCount;

    uint totalMicroVertexCount;
    uint dynamicFallbackEnabled;
    uint tetQualityFallbackEnabled;
    uint pad0;

    float reconstructionErrorThreshold; // Model-space te threshold.
    float minimumTetVolumeRatio;
    float minimumTetShapeRatio;
    float pad1;
};

struct InfluenceRange { uint offset; uint count; };
struct InfluenceItem { uint boneID; float weight; uint pad0; uint pad1; };
struct BoneMatrix { float4 c0; float4 c1; float4 c2; float4 c3; };

struct TetData
{
    uint4 vertexIndex;
    float4 invRestRow0; // xyz row 0 of inverse rest basis, w = signed det(restBasis)
    float4 invRestRow1;
    float4 invRestRow2;
};

struct InstanceInfo
{
    uint tetIndex;
    uint blasAddressLow;
    uint blasAddressHigh;
    uint dynamicBlasAddressLow;
    uint dynamicBlasAddressHigh;
    uint pad0;
    uint pad1;
    uint pad2;
};

struct TlasInstanceDesc
{
    float4 row0;
    float4 row1;
    float4 row2;
    uint instanceIDAndMask;
    uint hitGroupIndexAndFlags;
    uint blasAddressLow;
    uint blasAddressHigh;
};

// One inverse-transpose linear transform per copy/compact-tet descriptor.
// float4 columns keep the StructuredBuffer stride explicit and alignment-safe;
// the w components are reserved.
struct InverseTranspose3x3
{
    float4 column0;
    float4 column1;
    float4 column2;
};

ConstantBuffer<Constants> gConstants : register(b0);
StructuredBuffer<float3> gRestVertices : register(t0);
StructuredBuffer<InfluenceRange> gInfluenceRanges : register(t1);
StructuredBuffer<InfluenceItem> gInfluences : register(t2);
StructuredBuffer<BoneMatrix> gBoneMatrices : register(t3);
StructuredBuffer<TetData> gTets : register(t4);
StructuredBuffer<InstanceInfo> gInstanceInfos : register(t5);
StructuredBuffer<BoneMatrix> gPrevBoneMatrices : register(t6);
// Per-tet direct reconstruction error from builder `te` records. The current
// builder defines this as the maximum per-frame area-weighted RMS distance.
StructuredBuffer<float> gTetReconstructionErrors : register(t13);
// Conservative CPU quality candidates. The shader repeats the exact quality
// test and can only select quality fallback when this candidate bit is nonzero.
StructuredBuffer<uint> gCpuTetQualityCandidates : register(t14);

RWStructuredBuffer<float3> gSkinnedVertices : register(u0);
RWStructuredBuffer<TlasInstanceDesc> gInstanceDescs : register(u1);
RWStructuredBuffer<float3> gPrevSkinnedVertices : register(u2);
RWStructuredBuffer<InverseTranspose3x3> gInverseTransposeMatrices : register(u3);
RWStructuredBuffer<uint> gTetRenderModes : register(u7); // 0 = affine tet instance, 1 = dynamically skinned mini-mesh

#include "../../shaders/shared/TetCageBonePoint.hlsli"

#include "../../shaders/shared/TetCageUpdateMath.hlsli"

float3 skinPointCurrent(float3 rest, InfluenceRange range, uint boneBase)
{
    float3 skinned = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        skinned += transformPoint(gBoneMatrices[boneBase + inf.boneID], rest) * inf.weight;
        usedWeight += inf.weight;
    }
    return (usedWeight > 1.0e-20)
        ? (skinned / usedWeight)
        : transformPoint(gBoneMatrices[boneBase], rest);
}

float3 skinPointPrevious(float3 rest, InfluenceRange range, uint boneBase)
{
    float3 skinned = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        skinned += transformPoint(gPrevBoneMatrices[boneBase + inf.boneID], rest) * inf.weight;
        usedWeight += inf.weight;
    }
    return (usedWeight > 1.0e-20)
        ? (skinned / usedWeight)
        : transformPoint(gPrevBoneMatrices[boneBase], rest);
}

static const uint PackedTetIndexMask = 0x0fffffffu;

bool poseRequiresTetQualityFallback(
    TetData tet,
    float3 v0,
    float3 v1,
    float3 v2,
    float3 v3)
{
    if (!finiteFloat3(v0) || !finiteFloat3(v1) ||
        !finiteFloat3(v2) || !finiteFloat3(v3))
    {
        return true;
    }

    const float restDeterminant = tet.invRestRow0.w;
    if (!isfinite(restDeterminant) || abs(restDeterminant) <= 1.0e-30)
        return true;

    const float animatedDeterminant = determinantFromColumns(v1 - v0, v2 - v0, v3 - v0);
    if (!isfinite(animatedDeterminant) ||
        animatedDeterminant * restDeterminant <= 0.0)
    {
        return true;
    }

    const float volumeRatio = abs(animatedDeterminant) / abs(restDeterminant);
    if (!isfinite(volumeRatio) ||
        volumeRatio <= gConstants.minimumTetVolumeRatio)
    {
        return true;
    }

    const float shapeRatio = minimumTetAltitudeOverMaximumEdge(v0, v1, v2, v3);
    return !isfinite(shapeRatio) ||
        shapeRatio <= gConstants.minimumTetShapeRatio;
}

bool qualityFallbackForTet(uint copyIndex, uint tetIndex, TetData tet)
{
    const uint tetStateIndex = copyIndex * gConstants.tetCount + tetIndex;
    if (gConstants.tetQualityFallbackEnabled == 0u ||
        gCpuTetQualityCandidates[tetStateIndex] == 0u)
    {
        return false;
    }

    const uint cageBase = copyIndex * gConstants.vertexCount;
    const float3 c0 = gSkinnedVertices[cageBase + tet.vertexIndex.x];
    const float3 c1 = gSkinnedVertices[cageBase + tet.vertexIndex.y];
    const float3 c2 = gSkinnedVertices[cageBase + tet.vertexIndex.z];
    const float3 c3 = gSkinnedVertices[cageBase + tet.vertexIndex.w];
    const float3 p0 = gPrevSkinnedVertices[cageBase + tet.vertexIndex.x];
    const float3 p1 = gPrevSkinnedVertices[cageBase + tet.vertexIndex.y];
    const float3 p2 = gPrevSkinnedVertices[cageBase + tet.vertexIndex.z];
    const float3 p3 = gPrevSkinnedVertices[cageBase + tet.vertexIndex.w];

    return poseRequiresTetQualityFallback(tet, c0, c1, c2, c3) ||
        poseRequiresTetQualityFallback(tet, p0, p1, p2, p3);
}

bool classifyDynamicMiniMesh(uint copyIndex, uint tetIndex, TetData tet)
{
    if (gConstants.dynamicFallbackEnabled == 0u)
        return false;

    const bool errorFallback =
        gTetReconstructionErrors[tetIndex] > gConstants.reconstructionErrorThreshold;
    return errorFallback || qualityFallbackForTet(copyIndex, tetIndex, tet);
}

[numthreads(128, 1, 1)]
void SkinCageCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    const uint globalVertexID = dispatchThreadID.x;
    if (globalVertexID >= gConstants.totalCageVertexCount) return;

    const uint copyIndex = globalVertexID / gConstants.vertexCount;
    const uint vertexID = globalVertexID - copyIndex * gConstants.vertexCount;
    const uint boneBase = copyIndex * gConstants.boneCount;
    const float3 rest = gRestVertices[vertexID];
    const InfluenceRange range = gInfluenceRanges[vertexID];
    gSkinnedVertices[globalVertexID] = skinPointCurrent(rest, range, boneBase);
    gPrevSkinnedVertices[globalVertexID] = skinPointPrevious(rest, range, boneBase);
}

InverseTranspose3x3 identityInverseTranspose3x3()
{
    InverseTranspose3x3 result;
    result.column0 = float4(1.0, 0.0, 0.0, 0.0);
    result.column1 = float4(0.0, 1.0, 0.0, 0.0);
    result.column2 = float4(0.0, 0.0, 1.0, 0.0);
    return result;
}

InverseTranspose3x3 buildInverseTranspose3x3(
    TlasInstanceDesc instanceDesc,
    bool usable)
{
    if (!usable)
        return identityInverseTranspose3x3();

    const float3 linearColumn0 = float3(
        instanceDesc.row0.x,
        instanceDesc.row1.x,
        instanceDesc.row2.x);
    const float3 linearColumn1 = float3(
        instanceDesc.row0.y,
        instanceDesc.row1.y,
        instanceDesc.row2.y);
    const float3 linearColumn2 = float3(
        instanceDesc.row0.z,
        instanceDesc.row1.z,
        instanceDesc.row2.z);

    const float3 cofactorColumn0 = cross(linearColumn1, linearColumn2);
    const float3 cofactorColumn1 = cross(linearColumn2, linearColumn0);
    const float3 cofactorColumn2 = cross(linearColumn0, linearColumn1);
    const float determinant = dot(linearColumn0, cofactorColumn0);
    if (!isfinite(determinant) || abs(determinant) <= 1.0e-30)
        return identityInverseTranspose3x3();

    const float inverseDeterminant = rcp(determinant);
    const float3 inverseTransposeColumn0 = cofactorColumn0 * inverseDeterminant;
    const float3 inverseTransposeColumn1 = cofactorColumn1 * inverseDeterminant;
    const float3 inverseTransposeColumn2 = cofactorColumn2 * inverseDeterminant;
    if (!finiteFloat3(inverseTransposeColumn0) ||
        !finiteFloat3(inverseTransposeColumn1) ||
        !finiteFloat3(inverseTransposeColumn2))
    {
        return identityInverseTranspose3x3();
    }

    InverseTranspose3x3 result;
    result.column0 = float4(inverseTransposeColumn0, 0.0);
    result.column1 = float4(inverseTransposeColumn1, 0.0);
    result.column2 = float4(inverseTransposeColumn2, 0.0);
    return result;
}

[numthreads(128, 1, 1)]
void BuildInstanceDescsCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    const uint descriptorIndex = dispatchThreadID.x;
    if (descriptorIndex >= gConstants.totalInstanceCount) return;

    const uint copyIndex = descriptorIndex / gConstants.compactInstanceCount;
    const uint compactInstanceIndex =
        descriptorIndex - copyIndex * gConstants.compactInstanceCount;
    const InstanceInfo info = gInstanceInfos[compactInstanceIndex];
    const TetData tet = gTets[info.tetIndex];
    const uint tetStateIndex = copyIndex * gConstants.tetCount + info.tetIndex;
    const uint cageBase = copyIndex * gConstants.vertexCount;

    const bool dynamicMesh = classifyDynamicMiniMesh(copyIndex, info.tetIndex, tet);
    gTetRenderModes[tetStateIndex] = dynamicMesh ? 1u : 0u;

    TlasInstanceDesc desc;

    if (dynamicMesh)
    {
        // The current comparison configuration disables dynamic fallback before
        // dispatch. Keep this complete descriptor branch aligned with the shared
        // affine/direct shader layout used by the skinned viewer.
        desc.row0 = float4(1.0, 0.0, 0.0, 0.0);
        desc.row1 = float4(0.0, 1.0, 0.0, 0.0);
        desc.row2 = float4(0.0, 0.0, 1.0, 0.0);
        desc.instanceIDAndMask = packInstanceIDAndMask(descriptorIndex, 0xffu);
        desc.hitGroupIndexAndFlags = packHitGroupAndFlags(0u, 0u);
        desc.blasAddressLow = info.dynamicBlasAddressLow;
        desc.blasAddressHigh = info.dynamicBlasAddressHigh;
        gInverseTransposeMatrices[descriptorIndex] = identityInverseTranspose3x3();
        gInstanceDescs[descriptorIndex] = desc;
        return;
    }

    const float3 a0 = gSkinnedVertices[cageBase + tet.vertexIndex.x];
    const float3 a1 = gSkinnedVertices[cageBase + tet.vertexIndex.y];
    const float3 a2 = gSkinnedVertices[cageBase + tet.vertexIndex.z];
    const float3 a3 = gSkinnedVertices[cageBase + tet.vertexIndex.w];

    const float3 c0 = a1 - a0;
    const float3 c1 = a2 - a0;
    const float3 c2 = a3 - a0;
    const float detA = determinantFromColumns(c0, c1, c2);
    const float restDetAbs = max(abs(tet.invRestRow0.w), 1.0e-30);
    const bool usable = abs(detA) > restDetAbs * 1.0e-10;

    const float3 invCol0 = float3(tet.invRestRow0.x, tet.invRestRow1.x, tet.invRestRow2.x);
    const float3 invCol1 = float3(tet.invRestRow0.y, tet.invRestRow1.y, tet.invRestRow2.y);
    const float3 invCol2 = float3(tet.invRestRow0.z, tet.invRestRow1.z, tet.invRestRow2.z);
    const float3 row0 = float3(c0.x, c1.x, c2.x);
    const float3 row1 = float3(c0.y, c1.y, c2.y);
    const float3 row2 = float3(c0.z, c1.z, c2.z);

    desc.row0 = float4(dot(row0, invCol0), dot(row0, invCol1), dot(row0, invCol2), a0.x);
    desc.row1 = float4(dot(row1, invCol0), dot(row1, invCol1), dot(row1, invCol2), a0.y);
    desc.row2 = float4(dot(row2, invCol0), dot(row2, invCol1), dot(row2, invCol2), a0.z);
    desc.instanceIDAndMask = packInstanceIDAndMask(descriptorIndex, usable ? 0xffu : 0x00u);
    desc.hitGroupIndexAndFlags = packHitGroupAndFlags(0u, 0u);
    desc.blasAddressLow = info.blasAddressLow;
    desc.blasAddressHigh = info.blasAddressHigh;
    gInverseTransposeMatrices[descriptorIndex] =
        buildInverseTranspose3x3(desc, usable);
    gInstanceDescs[descriptorIndex] = desc;
}
