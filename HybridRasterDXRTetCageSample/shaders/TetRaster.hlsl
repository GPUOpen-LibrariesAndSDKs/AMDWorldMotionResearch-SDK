// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// M2.6 raster shaders. Normal maps affect primary raster shading only; the
// immutable clipped geometry and the hard-shadow BLAS silhouettes are unchanged.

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
    RasterConstants gConstants;
}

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

struct InverseTranspose3x3
{
    float4 column0;
    float4 column1;
    float4 column2;
};

struct NormalTriangle
{
    uint textureDescriptorIndex;
    float normalScale;
    float tangentHandedness; // +1/-1 conforming, 0 = geometric UV fallback.
    uint flags;              // bit 0 normal map, bit 1 double-sided.
};

StructuredBuffer<TlasInstanceDesc> gTetInstanceDescs : register(t0);
StructuredBuffer<InverseTranspose3x3> gInverseTransposeMatrices : register(t1);
StructuredBuffer<NormalTriangle> gNormalTriangles : register(t2);
#if defined(TET_SKINNED_NORMALS)
struct TetSourceNormalBinding { uint3 sourceVertices; float3 barycentric; uint skinTangent; };
StructuredBuffer<TetSourceNormalBinding> gSourceNormalBindings : register(t3);
StructuredBuffer<float3> gSourceSkinnedNormals : register(t4);
StructuredBuffer<float3> gSourceSkinnedTangents : register(t5);
#endif
Texture2D<float4> gNormalTextures[64] : register(t0, space1);
SamplerState gNormalSampler : register(s0, space1);

struct VSInput
{
    float3 restLocalPosition : POSITION;
    float3 restNormal : NORMAL;
    float3 restTangent : TANGENT;
    float2 texcoord : TEXCOORD0;
    float4 baseColor : COLOR0;
    uint instanceIndex : INSTANCEINDEX;
};

struct VSOutput
{
    float4 position : SV_Position;
    float3 worldPosition : TEXCOORD0;
    float3 worldNormal : TEXCOORD1;
    float3 worldTangent : TEXCOORD2;
    float2 texcoord : TEXCOORD3;
    float4 baseColor : COLOR0;
    nointerpolation float affineParity : TEXCOORD4;
    nointerpolation uint enabled : TEXCOORD5;
};

struct RasterOutputs
{
    float4 color : SV_Target0;
    float4 receiverPositionAndDiffuse : SV_Target1;
};

#include "../../shaders/shared/TetCageRasterMath.hlsli"


float3 transformPoint(TlasInstanceDesc instanceDesc, float3 p)
{
    return float3(
        dot(instanceDesc.row0.xyz, p) + instanceDesc.row0.w,
        dot(instanceDesc.row1.xyz, p) + instanceDesc.row1.w,
        dot(instanceDesc.row2.xyz, p) + instanceDesc.row2.w);
}

float3 transformVector(TlasInstanceDesc instanceDesc, float3 value)
{
    return float3(
        dot(instanceDesc.row0.xyz, value),
        dot(instanceDesc.row1.xyz, value),
        dot(instanceDesc.row2.xyz, value));
}

float transformParity(TlasInstanceDesc instanceDesc)
{
    const float determinant = dot(
        instanceDesc.row0.xyz,
        cross(instanceDesc.row1.xyz, instanceDesc.row2.xyz));
    return determinant < 0.0 ? -1.0 : 1.0;
}

float3 transformNormalInverseTranspose(
    InverseTranspose3x3 inverseTranspose,
    float3 normal)
{
    return normalizeSafe(
        inverseTranspose.column0.xyz * normal.x +
        inverseTranspose.column1.xyz * normal.y +
        inverseTranspose.column2.xyz * normal.z,
        float3(0.0, 1.0, 0.0));
}

#include "../../shaders/shared/TetCageColor.hlsli"


float directionalDiffuse(float3 normal)
{
    return saturate(dot(
        normal,
        normalize(gConstants.directionToLightAndAmbient.xyz)));
}

float directionalLightingFromDiffuse(float diffuse)
{
    const float ambient = saturate(gConstants.directionToLightAndAmbient.w);
    return ambient + (1.0 - ambient) * diffuse;
}

#include "../../shaders/shared/TetCageDerivativeFrame.hlsli"


float3 evaluateNormalMap(
    VSOutput input,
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
        const float handedness =
            material.tangentHandedness * input.affineParity;
        bitangent = cross(normal, tangent) * handedness;
    }

    // Linear UNORM SRVs; Sample uses raster derivatives for trilinear mips.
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

VSOutput TetRasterVS(VSInput input, uint copyIndex : SV_InstanceID
#if defined(TET_SKINNED_NORMALS)
    , uint vertexIndex : SV_VertexID
#endif
)
{
    VSOutput output;
    output.enabled = 0u;
    output.baseColor = input.baseColor;
    output.texcoord = input.texcoord;
    output.affineParity = 1.0;
    output.worldTangent = float3(1.0, 0.0, 0.0);

    if (copyIndex >= gConstants.instanceLayout.y ||
        input.instanceIndex >= gConstants.instanceLayout.x)
    {
        output.position = float4(2.0, 2.0, 2.0, 1.0);
        output.worldPosition = 0.0;
        output.worldNormal = float3(0.0, 1.0, 0.0);
        return output;
    }

    const uint descriptorIndex =
        copyIndex * gConstants.instanceLayout.x + input.instanceIndex;
    const TlasInstanceDesc instanceDesc = gTetInstanceDescs[descriptorIndex];
    const uint instanceMask = (instanceDesc.instanceIDAndMask >> 24u) & 0xffu;
    output.enabled = instanceMask != 0u ? 1u : 0u;
    if (output.enabled == 0u)
    {
        output.position = float4(2.0, 2.0, 2.0, 1.0);
        output.worldPosition = 0.0;
        output.worldNormal = float3(0.0, 1.0, 0.0);
        return output;
    }

    const InverseTranspose3x3 inverseTranspose =
        gInverseTransposeMatrices[descriptorIndex];
    output.worldPosition = transformPoint(instanceDesc, input.restLocalPosition);
#if defined(TET_SKINNED_NORMALS)
    const TetSourceNormalBinding binding = gSourceNormalBindings[vertexIndex];
    const uint3 source = binding.sourceVertices + copyIndex * gConstants.instanceLayout.z;
    // Preserve the full-mesh interpolation field. Normalizing at newly clipped
    // vertices would change it; pixel shading normalizes/rebuilds the frame.
    output.worldNormal = gSourceSkinnedNormals[source.x] * binding.barycentric.x
        + gSourceSkinnedNormals[source.y] * binding.barycentric.y
        + gSourceSkinnedNormals[source.z] * binding.barycentric.z;
    [branch] if (binding.skinTangent != 0u)
        output.worldTangent = gSourceSkinnedTangents[source.x] * binding.barycentric.x
            + gSourceSkinnedTangents[source.y] * binding.barycentric.y
            + gSourceSkinnedTangents[source.z] * binding.barycentric.z;
    output.affineParity = 1.0; // Same authored tangent convention as FullMeshVS.
#else
    output.worldNormal = transformNormalInverseTranspose(
        inverseTranspose,
        input.restNormal);
    output.worldTangent = transformVector(instanceDesc, input.restTangent);
    output.affineParity = transformParity(instanceDesc);
#endif
    output.position = mul(
        float4(output.worldPosition, 1.0),
        gConstants.viewProjection);
    return output;
}

RasterOutputs TetRasterPS(
    VSOutput input,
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
    const float exposure = max(gConstants.baseColorAndExposure.a, 0.0);
    const float3 litLinear = input.baseColor.rgb *
        directionalLightingFromDiffuse(diffuse) * exposure;

    RasterOutputs output;
    output.color = float4(linearToSrgb(litLinear), 1.0);
    output.receiverPositionAndDiffuse = float4(
        input.worldPosition,
        1.0 + diffuse);
    return output;
}

VSOutput GroundVS(VSInput input)
{
    VSOutput output;
    output.worldPosition = input.restLocalPosition;
    output.worldNormal = float3(0.0, 1.0, 0.0);
    output.worldTangent = float3(1.0, 0.0, 0.0);
    output.texcoord = 0.0;
    output.baseColor = input.baseColor;
    output.affineParity = 1.0;
    output.enabled = 1u;
    output.position = mul(
        float4(output.worldPosition, 1.0),
        gConstants.viewProjection);
    return output;
}

RasterOutputs GroundPS(VSOutput input)
{
    const float exposure = max(gConstants.baseColorAndExposure.a, 0.0);
    const float diffuse = directionalDiffuse(float3(0.0, 1.0, 0.0));
    const float3 litLinear = input.baseColor.rgb *
        directionalLightingFromDiffuse(diffuse) * exposure;

    RasterOutputs output;
    output.color = float4(linearToSrgb(litLinear), 1.0);
    output.receiverPositionAndDiffuse = float4(
        input.worldPosition,
        1.0 + diffuse);
    return output;
}
