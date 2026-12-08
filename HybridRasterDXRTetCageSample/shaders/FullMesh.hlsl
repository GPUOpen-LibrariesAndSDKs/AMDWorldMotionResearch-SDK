// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Full source-mesh comparison path. Positions, normals, and tangent.xyz
// are skinned into one copy-major pose; tangent.w remains per-triangle metadata.

struct InfluenceRange { uint offset; uint count; };
struct InfluenceItem { uint boneID; float weight; uint pad0; uint pad1; };
struct BoneMatrix { float4 c0; float4 c1; float4 c2; float4 c3; };

cbuffer FullMeshSkinConstants : register(b0)
{
    uint4 gFullMeshSkinLayout;
}

StructuredBuffer<float3> gFullRestPositions : register(t0);
StructuredBuffer<float3> gFullRestNormals : register(t1);
StructuredBuffer<float3> gFullRestTangents : register(t2);
StructuredBuffer<InfluenceRange> gFullInfluenceRanges : register(t3);
StructuredBuffer<InfluenceItem> gFullInfluences : register(t4);
StructuredBuffer<BoneMatrix> gFullBoneMatrices : register(t5);
RWStructuredBuffer<float3> gFullSkinnedPositions : register(u0);
RWStructuredBuffer<float3> gFullSkinnedNormals : register(u1);
RWStructuredBuffer<float3> gFullSkinnedTangents : register(u2);

#include "../../shaders/shared/TetCageBonePoint.hlsli"
#include "../../shaders/shared/TetCageBoneMatrix.hlsli"

#include "../../shaders/shared/TetCageRasterMath.hlsli"


void skinSourceVertex(uint3 dispatchThreadID, bool skinPositions)
{
    const uint vertexCount = gFullMeshSkinLayout.x;
    const uint copyCount = gFullMeshSkinLayout.y;
    const uint boneCount = gFullMeshSkinLayout.z;
    const uint vertexIndex = dispatchThreadID.x;
    const uint copyIndex = dispatchThreadID.y;
    if (vertexIndex >= vertexCount || copyIndex >= copyCount ||
        vertexCount == 0u || copyCount == 0u || boneCount == 0u)
    {
        return;
    }

    const uint globalVertex = copyIndex * vertexCount + vertexIndex;
    float3 restPosition = 0.0;
    if (skinPositions) restPosition = gFullRestPositions[vertexIndex];
    const float3 restNormal = gFullRestNormals[vertexIndex];
    const InfluenceRange range = gFullInfluenceRanges[vertexIndex];
    const bool skinTangent = (range.count & 0x80000000u) != 0u;
    const uint influenceCount = range.count & 0x7fffffffu;
    float3 restTangent = 0.0;
    [branch] if (skinTangent) restTangent = gFullRestTangents[vertexIndex];
    const uint boneBase = copyIndex * boneCount;

    float3 skinnedPosition = 0.0;
    float3 skinnedNormal = 0.0;
    float3 skinnedTangent = 0.0;
    float usedWeight = 0.0;
    for (uint influenceIndex = 0u; influenceIndex < influenceCount; ++influenceIndex)
    {
        const InfluenceItem influence =
            gFullInfluences[range.offset + influenceIndex];
        if (influence.weight <= 0.0 || influence.boneID >= boneCount)
            continue;
        const BoneMatrix bone = gFullBoneMatrices[boneBase + influence.boneID];
        if (skinPositions) skinnedPosition += transformPoint(bone, restPosition) * influence.weight;
        skinnedNormal += transformNormalUpper3x3(bone, restNormal) * influence.weight;
        [branch] if (skinTangent) skinnedTangent += transformNormalUpper3x3(bone, restTangent) * influence.weight;
        usedWeight += influence.weight;
    }

    if (usedWeight > 1.0e-20)
    {
        skinnedPosition /= usedWeight;
        skinnedNormal /= usedWeight;
        skinnedTangent /= usedWeight;
    }
    else
    {
        const BoneMatrix fallbackBone = gFullBoneMatrices[boneBase];
        if (skinPositions) skinnedPosition = transformPoint(fallbackBone, restPosition);
        skinnedNormal = transformNormalUpper3x3(fallbackBone, restNormal);
        [branch] if (skinTangent) skinnedTangent = transformNormalUpper3x3(fallbackBone, restTangent);
    }

    skinnedNormal = normalizeSafe(skinnedNormal, float3(0.0, 1.0, 0.0));
    [branch] if (skinTangent)
    {
        skinnedTangent -= skinnedNormal * dot(skinnedNormal, skinnedTangent);
        skinnedTangent = normalizeSafe(skinnedTangent, perpendicular(skinnedNormal));
    }
    if (skinPositions) gFullSkinnedPositions[globalVertex] = skinnedPosition;
    gFullSkinnedNormals[globalVertex] = skinnedNormal;
    [branch] if (skinTangent) gFullSkinnedTangents[globalVertex] = skinnedTangent;
}

[numthreads(128, 1, 1)]
void FullMeshSkinCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    skinSourceVertex(dispatchThreadID, true);
}

// Normal-only preparation for tet positions + interpolated source shading.
[numthreads(128, 1, 1)]
void FullMeshNormalsCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    skinSourceVertex(dispatchThreadID, false);
}

struct RasterConstants
{
    float4x4 viewProjection;
    float4 directionToLightAndAmbient;
    float4 baseColorAndExposure;
    float4 shadowParameters;
    uint4 instanceLayout;
};

cbuffer CameraAndLight : register(b0)
{
    RasterConstants gRasterConstants;
}

struct NormalTriangle
{
    uint textureDescriptorIndex;
    float normalScale;
    float tangentHandedness;
    uint flags;
};

StructuredBuffer<float3> gRasterSkinnedPositions : register(t0);
StructuredBuffer<float3> gRasterSkinnedNormals : register(t1);
StructuredBuffer<float3> gRasterSkinnedTangents : register(t2);
StructuredBuffer<NormalTriangle> gNormalTriangles : register(t3);
Texture2D<float4> gNormalTextures[64] : register(t0, space1);
SamplerState gNormalSampler : register(s0, space1);

struct FullVSInput
{
    float4 baseColor : COLOR0;
    float2 texcoord : TEXCOORD0;
    uint skinTangent : TEXCOORD1;
};

struct FullVSOutput
{
    float4 position : SV_Position;
    float3 worldPosition : TEXCOORD0;
    float3 worldNormal : TEXCOORD1;
    float3 worldTangent : TEXCOORD2;
    float2 texcoord : TEXCOORD3;
    float4 baseColor : COLOR0;
    nointerpolation uint enabled : TEXCOORD4;
};

struct RasterOutputs
{
    float4 color : SV_Target0;
    float4 receiverPositionAndDiffuse : SV_Target1;
};

#include "../../shaders/shared/TetCageColor.hlsli"


float directionalDiffuse(float3 normal)
{
    return saturate(dot(
        normal,
        normalize(gRasterConstants.directionToLightAndAmbient.xyz)));
}

float directionalLightingFromDiffuse(float diffuse)
{
    const float ambient = saturate(gRasterConstants.directionToLightAndAmbient.w);
    return ambient + (1.0 - ambient) * diffuse;
}

#include "../../shaders/shared/TetCageDerivativeFrame.hlsli"


float3 evaluateNormalMap(
    FullVSOutput input,
    NormalTriangle material,
    float3 normal)
{
    if ((material.flags & 1u) == 0u)
        return normal;

    float3 tangent;
    float3 bitangent;
    if (material.tangentHandedness == 0.0)
    {
        if (!tryBuildDerivativeFrame(
                input.worldPosition,
                input.texcoord,
                normal,
                tangent,
                bitangent))
        {
            return normal;
        }
    }
    else
    {
        tangent = input.worldTangent - normal * dot(normal, input.worldTangent);
        tangent = normalizeSafe(tangent, perpendicular(normal));
        bitangent = cross(normal, tangent) * material.tangentHandedness;
    }

    float3 tangentNormal =
        gNormalTextures[NonUniformResourceIndex(material.textureDescriptorIndex)]
            .Sample(gNormalSampler, input.texcoord).xyz * 2.0 - 1.0;
    tangentNormal.xy *= material.normalScale;
    tangentNormal = normalizeSafe(tangentNormal, float3(0.0, 0.0, 1.0));
    return normalizeSafe(
        tangent * tangentNormal.x +
        bitangent * tangentNormal.y +
        normal * tangentNormal.z,
        normal);
}

FullVSOutput FullMeshVS(
    FullVSInput input,
    uint vertexIndex : SV_VertexID,
    uint copyIndex : SV_InstanceID)
{
    FullVSOutput output;
    output.baseColor = input.baseColor;
    output.texcoord = input.texcoord;
    output.enabled = 0u;
    output.worldPosition = 0.0;
    output.worldNormal = float3(0.0, 1.0, 0.0);
    output.worldTangent = float3(1.0, 0.0, 0.0);
    output.position = float4(2.0, 2.0, 2.0, 1.0);

    const uint vertexCount = gRasterConstants.instanceLayout.x;
    const uint copyCount = gRasterConstants.instanceLayout.y;
    if (vertexIndex >= vertexCount || copyIndex >= copyCount)
        return output;

    const uint globalVertex = copyIndex * vertexCount + vertexIndex;
    output.worldPosition = gRasterSkinnedPositions[globalVertex];
    output.worldNormal = normalizeSafe(
        gRasterSkinnedNormals[globalVertex],
        float3(0.0, 1.0, 0.0));
    [branch] if (input.skinTangent != 0u) output.worldTangent = gRasterSkinnedTangents[globalVertex];
    output.position = mul(
        float4(output.worldPosition, 1.0),
        gRasterConstants.viewProjection);
    output.enabled = 1u;
    return output;
}

RasterOutputs FullMeshPS(
    FullVSOutput input,
    bool frontFace : SV_IsFrontFace,
    uint primitiveIndex : SV_PrimitiveID)
{
    if (input.enabled == 0u)
        discard;

    const NormalTriangle material = gNormalTriangles[primitiveIndex];
    const bool doubleSided = (material.flags & 2u) != 0u;
    if (!frontFace && !doubleSided)
        discard;

    float3 normal = normalizeSafe(input.worldNormal, float3(0.0, 1.0, 0.0));
    normal = evaluateNormalMap(input, material, normal);
    if (!frontFace && doubleSided)
        normal = -normal;

    const float diffuse = directionalDiffuse(normal);
    const float exposure = max(gRasterConstants.baseColorAndExposure.a, 0.0);
    const float3 litLinear = input.baseColor.rgb *
        directionalLightingFromDiffuse(diffuse) * exposure;

    RasterOutputs output;
    output.color = float4(linearToSrgb(litLinear), 1.0);
    output.receiverPositionAndDiffuse = float4(
        input.worldPosition,
        1.0 + diffuse);
    return output;
}
