// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// DXR 1.0 shader library for the skinned tet-cage sample.
//
// Each TLAS instance represents one clipped tet mini-mesh. Low-error tets use
// a static reference-local BLAS with an affine tet instance transform. High-error
// tets use a directly skinned world-space dynamic BLAS. The motion UAV stores
// normalized texture-coordinate displacement as previousUv - currentUv, so a
// temporal pass samples history at currentUv + motion. For affine hits, the
// current DXR world-space hit is solved against the current skinned cage tet;
// that same 4D coordinate is then evaluated in both cage poses.

RaytracingAccelerationStructure Scene : register(t0);
RWTexture2D<float4> Output : register(u0);
RWTexture2D<float2> MotionVectors : register(u1);

cbuffer CameraCB : register(b0)
{
    // U and V are normalized camera axes scaled by tanHalfFovX/Y. This is the
    // same representation used by RayGen and by the inverse world-to-UV map.
    float4 gCameraPosition;
    float4 gCameraU;
    float4 gCameraV;
    float4 gCameraW;

    float4 gPreviousCameraPosition;
    float4 gPreviousCameraU;
    float4 gPreviousCameraV;
    float4 gPreviousCameraW;

    uint4  gImageSizeAndFrame; // x/y: image size, z: frame index, w: bone count
    // x: 0 = lit materials, 1 = hybrid tet colors.
    // y: static geometry uses an animation-pose affine reference. Its source
    // normal/tangent attributes remain bind-authored for the direct LBS path,
    // so the static path derives a geometric frame from reference positions.
    uint4  gVisualizationAndFlags;
};

struct MeshRange
{
    uint vertexOffset;
    uint triangleOffset;
    uint vertexCount;
    uint triangleCount;
};

struct InfluenceRange
{
    uint offset;
    uint count;
};

struct InfluenceItem
{
    uint boneID;
    float weight;
    uint pad0;
    uint pad1;
};

struct BoneMatrix
{
    float4 c0;
    float4 c1;
    float4 c2;
    float4 c3;
};

struct TetData
{
    uint4 vertexIndex;
    // The inverse-reference rows keep this structure byte-identical to compute
    // shader buffer. Closest-hit motion uses only vertexIndex. Compute still
    // needs the remaining fields for affine instance construction and seams.
    float4 invReferenceRow0;
    float4 invReferenceRow1;
    float4 invReferenceRow2;
};

struct MaterialData
{
    float4 baseColorFactor;
    float4 specularColorAndFactor;
    float4 pbrAndFlags;
    float4 alphaMetadata;
    float4 normalTextureData;
};

StructuredBuffer<MeshRange> gMeshRanges : register(t1);
StructuredBuffer<uint4> gMicroTriangles : register(t2);
StructuredBuffer<float3> gMicroNormals : register(t3);
StructuredBuffer<InfluenceRange> gMicroInfluenceRanges : register(t4);
StructuredBuffer<InfluenceItem> gMicroInfluences : register(t5);
StructuredBuffer<BoneMatrix> gBoneMatrices : register(t6);
StructuredBuffer<uint> gTetRenderModes : register(t8);
StructuredBuffer<float3> gSkinnedMicroNormals : register(t9);
StructuredBuffer<float3> gPrevSkinnedMicroVertices : register(t10);
StructuredBuffer<TetData> gTets : register(t11);
StructuredBuffer<float3> gCurrentCageVertices : register(t12);
StructuredBuffer<float3> gPreviousCageVertices : register(t13);
StructuredBuffer<float3> gMicroColors : register(t14);
StructuredBuffer<MaterialData> gMaterials : register(t15);
StructuredBuffer<float2> gMicroTexcoords : register(t16);
StructuredBuffer<float4> gMicroTangents : register(t17);
StructuredBuffer<float3> gMicroReferenceLocalVertices : register(t18);
StructuredBuffer<float3> gSkinnedMicroVertices : register(t19);
StructuredBuffer<float4> gSkinnedMicroTangents : register(t20);

Texture2D<float4> gNormalTextures[] : register(t0, space2);
SamplerState gNormalRepeatSampler : register(s0, space2);

struct Payload
{
    float3 color;
    uint motionValid;
    float2 motion;
    uint2 pad0;
};

float3 hashColor(uint x)
{
    // Deterministic debug color per tetrahedron instance.
    float3 p = float3((x * 37u) & 255u, (x * 67u + 31u) & 255u, (x * 97u + 17u) & 255u) / 255.0f;
    return 0.25f + 0.75f * p;
}

static const float Pi = 3.14159265358979323846f;

float max3(float3 value)
{
    return max(value.x, max(value.y, value.z));
}

float3 normalizeSafe(float3 value, float3 fallback)
{
    const float lengthSquared = dot(value, value);
    return lengthSquared > 1.0e-20f
        ? value * rsqrt(lengthSquared)
        : fallback;
}

float3 perpendicular(float3 normal)
{
    const float3 helper = abs(normal.y) < 0.9f
        ? float3(0.0f, 1.0f, 0.0f)
        : float3(1.0f, 0.0f, 0.0f);
    return normalizeSafe(cross(helper, normal), float3(1.0f, 0.0f, 0.0f));
}

float3 objectPointToWorld(float3 value)
{
    return mul(float4(value, 1.0f), ObjectToWorld4x3());
}

float3 objectVectorToWorld(float3 value)
{
    return mul(float4(value, 0.0f), ObjectToWorld4x3());
}

float3 objectNormalToWorld(float3 value)
{
    return normalizeSafe(
        mul(value, (float3x3)WorldToObject3x4()),
        float3(0.0f, 1.0f, 0.0f));
}

bool tryBuildTriangleTangentFrame(
    float3 p0,
    float3 p1,
    float3 p2,
    float2 uv0,
    float2 uv1,
    float2 uv2,
    float3 normal,
    out float3 tangent,
    out float tangentSign)
{
    const float3 e1 = p1 - p0;
    const float3 e2 = p2 - p0;
    const float2 duv1 = uv1 - uv0;
    const float2 duv2 = uv2 - uv0;
    const float determinantUv = duv1.x * duv2.y - duv1.y * duv2.x;
    tangent = float3(1.0f, 0.0f, 0.0f);
    tangentSign = 1.0f;
    if (abs(determinantUv) <= 1.0e-10f) return false;

    const float inverseDeterminantUv = rcp(determinantUv);
    float3 tangentCandidate =
        (e1 * duv2.y - e2 * duv1.y) * inverseDeterminantUv;
    const float3 bitangentCandidate =
        (e2 * duv1.x - e1 * duv2.x) * inverseDeterminantUv;
    normal = normalizeSafe(normal, float3(0.0f, 1.0f, 0.0f));
    tangentCandidate -= normal * dot(normal, tangentCandidate);
    const float tangentLengthSquared = dot(tangentCandidate, tangentCandidate);
    if (tangentLengthSquared <= 1.0e-20f) return false;

    tangent = tangentCandidate * rsqrt(tangentLengthSquared);
    const float orientation = dot(cross(normal, tangent), bitangentCandidate);
    if (abs(orientation) <= 1.0e-20f) return false;
    tangentSign = orientation < 0.0f ? -1.0f : 1.0f;
    return true;
}

float estimateNormalTextureMip(
    float3 p0,
    float3 p1,
    float3 p2,
    float2 uv0,
    float2 uv1,
    float2 uv2,
    float maximumTextureDimension,
    float mipCount)
{
    const float3 edges[3] = { p1 - p0, p2 - p0, p2 - p1 };
    const float2 uvEdges[3] = { uv1 - uv0, uv2 - uv0, uv2 - uv1 };
    float maximumUvPerWorld = 0.0f;
    [unroll]
    for (uint edge = 0u; edge < 3u; ++edge)
    {
        const float worldLength = length(edges[edge]);
        if (worldLength > 1.0e-10f)
            maximumUvPerWorld = max(
                maximumUvPerWorld,
                length(uvEdges[edge]) / worldLength);
    }

    // A primary-ray cone approximation: at this hit distance, one pixel spans
    // roughly two camera-plane half extents divided by the image dimensions.
    // It deliberately selects nonzero mips at distance instead of pinning ray
    // shaders to mip 0, while remaining independent of screen derivatives.
    const float pixelWorldSize = 2.0f * RayTCurrent() * max(
        length(gCameraU.xyz) / max(float(gImageSizeAndFrame.x), 1.0f),
        length(gCameraV.xyz) / max(float(gImageSizeAndFrame.y), 1.0f));
    const float footprintInTexels = max(
        pixelWorldSize * maximumUvPerWorld * maximumTextureDimension,
        1.0f);
    return clamp(log2(footprintInTexels), 0.0f, max(mipCount - 1.0f, 0.0f));
}

float3 decodeGltfNormal(
    uint textureIndex,
    float2 uv,
    float normalScale,
    float mip)
{
    const float3 encoded =
        gNormalTextures[NonUniformResourceIndex(textureIndex)]
            .SampleLevel(gNormalRepeatSampler, uv, mip).xyz;
    float3 normalTs = encoded * 2.0f - 1.0f;
    normalTs.xy *= normalScale;
    return normalizeSafe(normalTs, float3(0.0f, 0.0f, 1.0f));
}

float ggxDistribution(float nDotH, float alpha)
{
    const float a2 = alpha * alpha;
    const float f = nDotH * nDotH * (a2 - 1.0f) + 1.0f;
    return a2 / max(Pi * f * f, 1.0e-7f);
}

float smithGgxCorrelatedVisibility(float nDotV, float nDotL, float alpha)
{
    const float a2 = alpha * alpha;
    const float ggxV = nDotL * sqrt(max(nDotV * nDotV * (1.0f - a2) + a2, 0.0f));
    const float ggxL = nDotV * sqrt(max(nDotL * nDotL * (1.0f - a2) + a2, 0.0f));
    return 0.5f / max(ggxV + ggxL, 1.0e-7f);
}

float3 schlickFresnel(float3 f0, float3 f90, float vDotH)
{
    const float x = 1.0f - saturate(vDotH);
    const float x2 = x * x;
    const float x5 = x2 * x2 * x;
    return f0 + (f90 - f0) * x5;
}

float3 evaluateMaterialBrdf(
    MaterialData material,
    float3 baseColor,
    float3 normal,
    float3 viewDirection,
    float3 lightDirection)
{
    const float nDotV = max(saturate(dot(normal, viewDirection)), 1.0e-4f);
    const float nDotL = saturate(dot(normal, lightDirection));
    if (nDotL <= 0.0f) return float3(0.0f, 0.0f, 0.0f);

    const float3 halfVector = normalize(viewDirection + lightDirection);
    const float nDotH = saturate(dot(normal, halfVector));
    const float vDotH = saturate(dot(viewDirection, halfVector));

    const float metallic = saturate(material.pbrAndFlags.x);
    const float perceptualRoughness = max(saturate(material.pbrAndFlags.y), 0.045f);
    const float alpha = perceptualRoughness * perceptualRoughness;
    const float specularFactor = saturate(material.specularColorAndFactor.w);
    const float3 specularColorFactor = max(material.specularColorAndFactor.xyz, 0.0f);
    const float ior = material.pbrAndFlags.z;
    const float iorDenominator = ior + 1.0f;
    const float iorRatio = abs(iorDenominator) > 1.0e-6f
        ? (ior - 1.0f) / iorDenominator
        : 1.0f;
    const float iorF0 = iorRatio * iorRatio;

    const float3 dielectricF0 =
        min(iorF0 * specularColorFactor, 1.0f) * specularFactor;
    const float3 dielectricF90 = float3(
        specularFactor, specularFactor, specularFactor);
    const float3 f0 = lerp(dielectricF0, baseColor, metallic);
    const float3 f90 = lerp(dielectricF90, float3(1.0f, 1.0f, 1.0f), metallic);
    const float3 diffuseColor =
        baseColor * (1.0f - metallic) * (1.0f - max3(dielectricF0));

    const float distribution = ggxDistribution(nDotH, alpha);
    const float visibility = smithGgxCorrelatedVisibility(nDotV, nDotL, alpha);
    const float3 fresnel = schlickFresnel(f0, f90, vDotH);
    const float3 diffuse = diffuseColor / Pi;
    const float3 specular = distribution * visibility * fresnel;
    return (diffuse + specular) * nDotL;
}

#include "../../shaders/shared/TetCageBoneMatrix.hlsli"


float3 skinMiniMeshNormal(uint globalVertexIndex, float3 restNormal)
{
    const InfluenceRange range = gMicroInfluenceRanges[globalVertexIndex];
    const uint boneCount = max(gImageSizeAndFrame.w, 1u);

    float3 n = float3(0.0f, 0.0f, 0.0f);
    float usedWeight = 0.0f;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gMicroInfluences[range.offset + i];
        if (inf.weight <= 0.0f || inf.boneID >= boneCount)
            continue;
        n += transformNormalUpper3x3(gBoneMatrices[inf.boneID], restNormal) * inf.weight;
        usedWeight += inf.weight;
    }

    n = (usedWeight > 1.0e-20f) ? (n / usedWeight) : restNormal;
    const float len2 = dot(n, n);
    return (len2 > 1.0e-20f) ? (n * rsqrt(len2)) : float3(0.0f, 1.0f, 0.0f);
}

float3 skinMiniMeshDirection(uint globalVertexIndex, float3 restDirection)
{
    const InfluenceRange range = gMicroInfluenceRanges[globalVertexIndex];
    const uint boneCount = max(gImageSizeAndFrame.w, 1u);
    float3 direction = float3(0.0f, 0.0f, 0.0f);
    float usedWeight = 0.0f;
    for (uint i = 0u; i < range.count; ++i)
    {
        const InfluenceItem inf = gMicroInfluences[range.offset + i];
        if (inf.weight <= 0.0f || inf.boneID >= boneCount) continue;
        direction += transformNormalUpper3x3(
            gBoneMatrices[inf.boneID], restDirection) * inf.weight;
        usedWeight += inf.weight;
    }
    direction = usedWeight > 1.0e-20f
        ? direction / usedWeight
        : restDirection;
    return normalizeSafe(direction, float3(1.0f, 0.0f, 0.0f));
}

float3 transformAffineTetNormal(uint tetID, float3 restNormal)
{
    const TetData tet = gTets[tetID];
    const float3 c0 = gCurrentCageVertices[tet.vertexIndex.x];
    const float3 animatedEdge0 = gCurrentCageVertices[tet.vertexIndex.y] - c0;
    const float3 animatedEdge1 = gCurrentCageVertices[tet.vertexIndex.z] - c0;
    const float3 animatedEdge2 = gCurrentCageVertices[tet.vertexIndex.w] - c0;

    // L = animatedBasis * inverse(referenceBasis). The inverse-reference matrix is
    // stored by rows, so assemble L's three columns explicitly.
    const float3 column0 =
        animatedEdge0 * tet.invReferenceRow0.x +
        animatedEdge1 * tet.invReferenceRow1.x +
        animatedEdge2 * tet.invReferenceRow2.x;
    const float3 column1 =
        animatedEdge0 * tet.invReferenceRow0.y +
        animatedEdge1 * tet.invReferenceRow1.y +
        animatedEdge2 * tet.invReferenceRow2.y;
    const float3 column2 =
        animatedEdge0 * tet.invReferenceRow0.z +
        animatedEdge1 * tet.invReferenceRow1.z +
        animatedEdge2 * tet.invReferenceRow2.z;

    const float determinant = dot(column0, cross(column1, column2));
    if (abs(determinant) <= 1.0e-20f)
        return normalize(restNormal);

    float3 transformed =
        cross(column1, column2) * restNormal.x +
        cross(column2, column0) * restNormal.y +
        cross(column0, column1) * restNormal.z;
    // The cofactor expression above equals det(L) * inverse-transpose(L).
    // Restore the inverse-transpose orientation for an inverted affine map.
    if (determinant < 0.0f) transformed = -transformed;
    const float len2 = dot(transformed, transformed);
    return len2 > 1.0e-20f
        ? transformed * rsqrt(len2)
        : normalize(restNormal);
}

#include "../../shaders/shared/TetCageBarycentric.hlsli"


bool projectWorldToUv(
    float3 worldPosition,
    float4 cameraPosition,
    float4 cameraU,
    float4 cameraV,
    float4 cameraW,
    out float2 uv)
{
    const float tanHalfFovX = length(cameraU.xyz);
    const float tanHalfFovY = length(cameraV.xyz);
    const float3 relative = worldPosition - cameraPosition.xyz;
    const float viewZ = dot(relative, cameraW.xyz);
    if (viewZ <= 1.0e-6f || tanHalfFovX <= 1.0e-6f || tanHalfFovY <= 1.0e-6f)
    {
        uv = float2(0.0f, 0.0f);
        return false;
    }

    const float3 right = cameraU.xyz / tanHalfFovX;
    const float3 up = cameraV.xyz / tanHalfFovY;
    const float2 ndc = float2(
        dot(relative, right) / (viewZ * tanHalfFovX),
        dot(relative, up) / (viewZ * tanHalfFovY));

    // Match RayGen's UV-to-NDC convention. Do not clamp off-screen positions;
    // the temporal consumer can reject history samples outside [0,1].
    uv = float2(0.5f * ndc.x + 0.5f, 0.5f - 0.5f * ndc.y);
    return isfinite(uv.x) && isfinite(uv.y);
}

bool computeTaaMotion(float3 currentWorld, float3 previousWorld, out float2 motion)
{
    float2 currentUv;
    float2 previousUv;
    const bool currentValid = projectWorldToUv(
        currentWorld,
        gCameraPosition,
        gCameraU,
        gCameraV,
        gCameraW,
        currentUv);
    const bool previousValid = projectWorldToUv(
        previousWorld,
        gPreviousCameraPosition,
        gPreviousCameraU,
        gPreviousCameraV,
        gPreviousCameraW,
        previousUv);

    // TAA convention: currentUv + motion = previousUv.
    motion = previousUv - currentUv;
    return currentValid && previousValid;
}

[shader("raygeneration")]
void RayGen()
{
    const uint2 pix = DispatchRaysIndex().xy;
    const uint2 dim = DispatchRaysDimensions().xy;
    const float2 uv = (float2(pix) + 0.5f) / float2(dim);
    const float2 ndc = float2(uv.x * 2.0f - 1.0f, 1.0f - uv.y * 2.0f);

    RayDesc ray;
    ray.Origin = gCameraPosition.xyz;
    ray.Direction = normalize(gCameraW.xyz + ndc.x * gCameraU.xyz + ndc.y * gCameraV.xyz);
    ray.TMin = 0.001f;
    ray.TMax = 100000.0f;

    Payload payload;
    payload.color = float3(0.0f, 0.0f, 0.0f);
    payload.motionValid = 0u;
    payload.motion = float2(0.0f, 0.0f);
    payload.pad0 = uint2(0u, 0u);

    TraceRay(Scene, RAY_FLAG_NONE, 0xFF, 0, 1, 0, ray, payload);

    Output[pix] = float4(sqrt(saturate(payload.color)), 1.0f);
    MotionVectors[pix] = payload.motionValid ? payload.motion : float2(0.0f, 0.0f);
}

[shader("miss")]
void Miss(inout Payload payload)
{
    const float sky = 0.5f + 0.5f * WorldRayDirection().y;
    payload.color = lerp(float3(0.04f, 0.05f, 0.07f), float3(0.25f, 0.36f, 0.55f), sky);
    payload.motionValid = 0u;
    payload.motion = float2(0.0f, 0.0f);
}

[shader("miss")]
void ShadowMiss(inout Payload payload)
{
    // Reuse the common 32-byte payload ABI because this hit group also serves
    // primary rays. motionValid is the shadow visibility bit on this ray type.
    payload.motionValid = 1u;
}

static const uint MaterialIndexMask = 0x3fffffffu;
static const uint NegativeTangentSignBit = 0x40000000u;
static const uint GeometricTangentFallbackBit = 0x80000000u;

[shader("anyhit")]
void MaterialAnyHit(
    inout Payload payload,
    BuiltInTriangleIntersectionAttributes attr)
{
    if (HitKind() != HIT_KIND_TRIANGLE_BACK_FACE) return;
    const MeshRange range = gMeshRanges[InstanceID()];
    const uint4 triData =
        gMicroTriangles[range.triangleOffset + PrimitiveIndex()];
    const MaterialData material =
        gMaterials[triData.w & MaterialIndexMask];
    if (material.pbrAndFlags.w < 0.5f)
        IgnoreHit();
}

[shader("closesthit")]
void ClosestHit(inout Payload payload, BuiltInTriangleIntersectionAttributes attr)
{
    const uint tetID = InstanceID();
    const MeshRange range = gMeshRanges[tetID];
    const uint4 tri = gMicroTriangles[range.triangleOffset + PrimitiveIndex()];

    const uint gv0 = range.vertexOffset + tri.x;
    const uint gv1 = range.vertexOffset + tri.y;
    const uint gv2 = range.vertexOffset + tri.z;

    // This mode is written by the same error/quality classifier that selects
    // the BLAS in the TLAS instance descriptor, keeping geometry, shading, and
    // motion paths synchronized. The UI slider itself still controls only te.
    const bool dynamicMesh = (gTetRenderModes[tetID] != 0u);
    const bool tetColorMode = (gVisualizationAndFlags.x != 0u);
    const float3 n0 = dynamicMesh ? gSkinnedMicroNormals[gv0] : gMicroNormals[gv0];
    const float3 n1 = dynamicMesh ? gSkinnedMicroNormals[gv1] : gMicroNormals[gv1];
    const float3 n2 = dynamicMesh ? gSkinnedMicroNormals[gv2] : gMicroNormals[gv2];
    const MaterialData material = gMaterials[tri.w & MaterialIndexMask];

    const float3 triangleBary = float3(
        1.0f - attr.barycentrics.x - attr.barycentrics.y,
        attr.barycentrics.x,
        attr.barycentrics.y);

    const float3 cp0 = dynamicMesh
        ? gSkinnedMicroVertices[gv0]
        : objectPointToWorld(gMicroReferenceLocalVertices[gv0]);
    const float3 cp1 = dynamicMesh
        ? gSkinnedMicroVertices[gv1]
        : objectPointToWorld(gMicroReferenceLocalVertices[gv1]);
    const float3 cp2 = dynamicMesh
        ? gSkinnedMicroVertices[gv2]
        : objectPointToWorld(gMicroReferenceLocalVertices[gv2]);

    const float3 dxrCurrentWorldHit = WorldRayOrigin() + WorldRayDirection() * RayTCurrent();
    float3 currentWorld = dxrCurrentWorldHit;
    float3 previousWorld;

    if (dynamicMesh)
    {
        // Properly skinned mini-meshes are not affine inside the owning tet.
        // Keep the DXR current hit and recover the corresponding previous point
        // from the same triangle and triangle barycentrics.
        const float3 pv0 = gPrevSkinnedMicroVertices[gv0];
        const float3 pv1 = gPrevSkinnedMicroVertices[gv1];
        const float3 pv2 = gPrevSkinnedMicroVertices[gv2];
        previousWorld = pv0 * triangleBary.x + pv1 * triangleBary.y + pv2 * triangleBary.z;
    }
    else
    {
        // Affine tet deformation has a stable 4D material coordinate. Match the
        // keyframe DXR sample: express the DXR hit in current world space, solve
        // it against the current skinned world-space cage tet, and evaluate the
        // same coordinate in both current and previous skinned cage poses.
        const TetData tet = gTets[tetID];
        const float3 c0 = gCurrentCageVertices[tet.vertexIndex.x];
        const float3 c1 = gCurrentCageVertices[tet.vertexIndex.y];
        const float3 c2 = gCurrentCageVertices[tet.vertexIndex.z];
        const float3 c3 = gCurrentCageVertices[tet.vertexIndex.w];
        const float3 p0 = gPreviousCageVertices[tet.vertexIndex.x];
        const float3 p1 = gPreviousCageVertices[tet.vertexIndex.y];
        const float3 p2 = gPreviousCageVertices[tet.vertexIndex.z];
        const float3 p3 = gPreviousCageVertices[tet.vertexIndex.w];
        const float4 currentBarys = barycentricInTet(dxrCurrentWorldHit, c0, c1, c2, c3);
        currentWorld = recombineTet(currentBarys, c0, c1, c2, c3);
        previousWorld = recombineTet(currentBarys, p0, p1, p2, p3);
    }

    payload.motionValid = computeTaaMotion(currentWorld, previousWorld, payload.motion) ? 1u : 0u;

    float3 normal;
    normal = normalizeSafe(
        n0 * triangleBary.x + n1 * triangleBary.y + n2 * triangleBary.z,
        float3(0.0f, 1.0f, 0.0f));
    if (!dynamicMesh) normal = objectNormalToWorld(normal);

    const float2 uv0 = gMicroTexcoords[gv0];
    const float2 uv1 = gMicroTexcoords[gv1];
    const float2 uv2 = gMicroTexcoords[gv2];
    const float2 uv =
        uv0 * triangleBary.x + uv1 * triangleBary.y + uv2 * triangleBary.z;
    bool geometricTangentFallback =
        (tri.w & GeometricTangentFallbackBit) != 0u;
    if (dynamicMesh)
    {
        // Current tangent.w is a snapped-to-affine flag, never handedness.
        // A border triangle can contain both ordinary direct corners and
        // corners overwritten with their tet-animated positions. Reconstruct
        // one frame from the final current-pose triangle and UVs if any corner
        // was snapped. This avoids interpolating incompatible LBS/DQS and
        // affine frames, including under a negative affine determinant.
        geometricTangentFallback = geometricTangentFallback ||
            gSkinnedMicroTangents[gv0].w >= 0.5f ||
            gSkinnedMicroTangents[gv1].w >= 0.5f ||
            gSkinnedMicroTangents[gv2].w >= 0.5f;
    }
    bool tangentFrameValid = true;
    float tangentSign =
        (tri.w & NegativeTangentSignBit) != 0u ? -1.0f : 1.0f;
    float3 tangent;

    if (geometricTangentFallback)
    {
        tangentFrameValid = tryBuildTriangleTangentFrame(
            cp0, cp1, cp2, uv0, uv1, uv2, normal,
            tangent, tangentSign);
    }
    else
    {
        const float3 rt0 = gMicroTangents[gv0].xyz;
        const float3 rt1 = gMicroTangents[gv1].xyz;
        const float3 rt2 = gMicroTangents[gv2].xyz;
        if (dynamicMesh)
        {
            tangent =
                gSkinnedMicroTangents[gv0].xyz * triangleBary.x +
                gSkinnedMicroTangents[gv1].xyz * triangleBary.y +
                gSkinnedMicroTangents[gv2].xyz * triangleBary.z;
        }
        else
        {
            tangent = objectVectorToWorld(
                rt0 * triangleBary.x +
                rt1 * triangleBary.y +
                rt2 * triangleBary.z);
            const float instanceParity =
                determinant((float3x3)ObjectToWorld3x4()) < 0.0f
                    ? -1.0f
                    : 1.0f;
            tangentSign *= instanceParity;
        }
        tangent -= normal * dot(normal, tangent);
        tangent = normalizeSafe(tangent, perpendicular(normal));
    }

    if (!tetColorMode &&
        material.normalTextureData.x >= 0.0f && tangentFrameValid)
    {
        const float mip = estimateNormalTextureMip(
            cp0, cp1, cp2,
            uv0, uv1, uv2,
            material.normalTextureData.z,
            material.normalTextureData.w);
        const float3 normalTs = decodeGltfNormal(
            (uint)(material.normalTextureData.x + 0.5f),
            uv,
            material.normalTextureData.y,
            mip);
        const float3 bitangent = cross(normal, tangent) * tangentSign;
        normal = normalizeSafe(
            tangent * normalTs.x +
            bitangent * normalTs.y +
            normal * normalTs.z,
            normal);
    }

    // MaterialAnyHit already rejected single-sided back faces. glTF's
    // double-sided rule reverses the complete perturbed normal, not one TBN
    // axis, on an accepted back-face hit.
    if (material.pbrAndFlags.w >= 0.5f &&
        HitKind() == HIT_KIND_TRIANGLE_BACK_FACE)
    {
        normal = -normal;
    }

    float3 geometricNormal = normalizeSafe(
        cross(cp1 - cp0, cp2 - cp0), normal);
    if (dot(geometricNormal, -WorldRayDirection()) < 0.0f)
        geometricNormal = -geometricNormal;
    // Keep the final shading normal in the face-oriented geometric hemisphere,
    // including under negative-determinant TLAS transforms where an
    // inverse-transpose shading normal alone does not encode surface parity.
    if (dot(normal, geometricNormal) <= 1.0e-5f)
        normal = geometricNormal;

    const float3 vertexColor = saturate(
        gMicroColors[gv0] * triangleBary.x +
        gMicroColors[gv1] * triangleBary.y +
        gMicroColors[gv2] * triangleBary.z);
    // The clipped path remains opaque. baseColorFactor.a, alphaMode, and
    // alphaCutoff are metadata and do not control traversal or final alpha.
    // Tet-color mode deliberately reads the final render-mode buffer used by
    // TLAS construction. Pure red therefore identifies a directly skinned,
    // updateable mini-BLAS that was selected by the actual GPU classifier;
    // every affine static-BLAS instance receives a stable per-tet color.
    const float3 materialBase = saturate(
        material.baseColorFactor.rgb * vertexColor);
    const float3 tetDiagnosticBase = dynamicMesh
        ? float3(1.0f, 0.0f, 0.0f)
        : hashColor(tetID);
    const float3 base = tetColorMode ? tetDiagnosticBase : materialBase;
    const float3 viewDirection = normalize(-WorldRayDirection());
    const float3 lightDirection = normalize(float3(-0.35f, 0.80f, -0.45f));
    float sunVisibility = 0.0f;
    if (dot(normal, lightDirection) > 0.0f)
    {
        const float positionScale = max(
            1.0f,
            max(abs(currentWorld.x), max(abs(currentWorld.y), abs(currentWorld.z))));
        const float3 shadowOffsetNormal =
            dot(geometricNormal, lightDirection) >= 0.0f
                ? geometricNormal
                : -geometricNormal;
        RayDesc shadowRay;
        // Visibility remains tied to the unperturbed geometric surface; normal
        // mapping must not move ray origins or change the shadow silhouette.
        shadowRay.Origin = currentWorld +
            shadowOffsetNormal * (1.0e-4f * positionScale);
        shadowRay.Direction = lightDirection;
        shadowRay.TMin = 0.0f;
        shadowRay.TMax = 100000.0f;

        Payload shadowPayload;
        shadowPayload.color = float3(0.0f, 0.0f, 0.0f);
        shadowPayload.motionValid = 0u;
        shadowPayload.motion = float2(0.0f, 0.0f);
        shadowPayload.pad0 = uint2(0u, 0u);
        TraceRay(
            Scene,
            RAY_FLAG_ACCEPT_FIRST_HIT_AND_END_SEARCH |
                RAY_FLAG_SKIP_CLOSEST_HIT_SHADER,
            0xff,
            0,
            0,
            1,
            shadowRay,
            shadowPayload);
        sunVisibility = shadowPayload.motionValid != 0u ? 1.0f : 0.0f;
    }
    const float fog = saturate(1.0f - RayTCurrent() * 0.05f);
    float3 ambientFloor;
    float3 directionalSun;
    if (tetColorMode)
    {
        // Retain simple shape and hard-shadow cues without allowing GLB
        // metallic/roughness or normal textures to obscure the mode colors.
        const float diffuse = saturate(dot(normal, lightDirection));
        ambientFloor = base * 0.18f;
        directionalSun = base * (1.65f * diffuse * sunVisibility);
    }
    else
    {
        const float3 directBrdf = evaluateMaterialBrdf(
            material, base, normal, viewDirection, lightDirection);
        ambientFloor = base * 0.12f;
        directionalSun = directBrdf * (2.5f * sunVisibility);
    }

    payload.color = (ambientFloor + directionalSun) * (0.35f + 0.65f * fog);
}
