// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SHADER GUIDE
// DXR 1.0 ray-generation, miss, and closest-hit shaders. The closest-hit path
// performs directional diffuse lighting from the current deformed shading
// frame, including optional glTF tangent-space normal maps, and writes TAA-style
// normalized-UV motion. Mixed TANGENT.w signs use a current-triangle fallback;
// no sign is ever interpolated or voted. The hit is expressed in current-tet
// barycentrics, recombined in both cage poses, and projected through the current
// and previous cameras.
// -----------------------------------------------------------------------------
// DXR 1.0 shader library for TetCageDxrSample.
//
// The renderer traces a TLAS with one instance per tetrahedron mini-mesh BLAS.
// A compute pass builds the current TLAS instance descriptors and also keeps a
// double-buffered pair of tweened world-space tet-cage vertex buffers. The
// closest-hit shader uses those buffers to compute per-pixel normalized-UV
// motion vectors from tetrahedral barycentric coordinates.

struct CameraConstants
{
    float3 eye;
    float  pad0;
    float3 right;
    float  pad1;
    float3 up;
    float  pad2;
    float3 forward;
    float  pad3;
    float  tanHalfFovY;
    float  aspect;
    uint   frameIndex;
    uint   instanceCount;

    float3 previousEye;
    float  previousTanHalfFovY;
    float3 previousRight;
    float  previousAspect;
    float3 previousUp;
    float  pad4;
    float3 previousForward;
    float  pad5;
};

struct RayPayload
{
    float4 color;
};

struct ShadingMeshInfo
{
    uint firstIndex;
    uint tetIndex;
    uint firstTriangle;
    uint pad1;
};

struct TriangleShading
{
    uint materialIndex;
    uint tangentMode; // 0 disabled, 1 exported, 2 current-triangle fallback
    uint pad0;
    uint pad1;
};

struct GpuMaterial
{
    float4 baseColorFactor;
    uint normalTextureIndex;
    float normalScale;
    uint flags; // bit 0 = doubleSided
    uint normalMipCount;
    float normalWidth;
    float normalHeight;
    float pad0;
    float pad1;
};

StructuredBuffer<float4> gTetColors : register(t0);
RaytracingAccelerationStructure gScene : register(t1);
StructuredBuffer<ShadingMeshInfo> gMeshInfo : register(t2);
StructuredBuffer<uint> gShadingIndices : register(t3);
StructuredBuffer<float4> gNormals : register(t4);
StructuredBuffer<uint4> gTetIndices : register(t5);
StructuredBuffer<float3> gCurrentCageVertices : register(t6);
StructuredBuffer<float3> gPreviousCageVertices : register(t7);
StructuredBuffer<float4> gShadingPositions : register(t8);
StructuredBuffer<float4> gTangents : register(t9);
StructuredBuffer<float2> gTexcoords : register(t10);
StructuredBuffer<float4> gVertexColors : register(t11);
StructuredBuffer<TriangleShading> gTriangleShading : register(t12);
StructuredBuffer<GpuMaterial> gMaterials : register(t13);
Texture2D<float4> gNormalTextures[64] : register(t0, space1);
SamplerState gNormalRepeatSampler : register(s0, space1);
RWTexture2D<float4> gOutput : register(u0);
RWTexture2D<float2> gMotionVectors : register(u1);
ConstantBuffer<CameraConstants> gCamera : register(b0);

[shader("raygeneration")]
void RayGen()
{
    uint2 pixel = DispatchRaysIndex().xy;
    uint2 dim = DispatchRaysDimensions().xy;

    float2 uv = (float2(pixel) + 0.5f) / float2(dim);
    float2 ndc = float2(uv.x * 2.0f - 1.0f, 1.0f - uv.y * 2.0f);

    float3 dir = normalize(
        gCamera.forward +
        ndc.x * gCamera.aspect * gCamera.tanHalfFovY * gCamera.right +
        ndc.y * gCamera.tanHalfFovY * gCamera.up);

    RayDesc ray;
    ray.Origin = gCamera.eye;
    ray.Direction = dir;
    ray.TMin = 0.001f;
    ray.TMax = 1.0e38f;

    RayPayload payload;
    payload.color = float4(0.02f, 0.025f, 0.035f, 1.0f);
    TraceRay(gScene, RAY_FLAG_NONE, 0xFF, 0, 1, 0, ray, payload);
    gOutput[pixel] = payload.color;
}

[shader("miss")]
void Miss(inout RayPayload payload)
{
    float t = saturate(0.5f + 0.5f * WorldRayDirection().y);
    payload.color = lerp(float4(0.04f, 0.05f, 0.065f, 1.0f), float4(0.15f, 0.19f, 0.24f, 1.0f), t);
    gMotionVectors[DispatchRaysIndex().xy] = float2(0.0f, 0.0f);
}

float3 safeNormalize(float3 value, float3 fallback)
{
    const float lengthSquared = dot(value, value);
    return lengthSquared > 1.0e-20f ? value * rsqrt(lengthSquared) : fallback;
}

float3 perpendicular(float3 normal)
{
    const float3 helper = abs(normal.y) < 0.9f
        ? float3(0.0f, 1.0f, 0.0f)
        : float3(1.0f, 0.0f, 0.0f);
    return safeNormalize(cross(helper, normal), float3(1.0f, 0.0f, 0.0f));
}

float3 transformObjectPointToWorld(float3 objectPosition)
{
    const float3x4 m = ObjectToWorld3x4();
    const float4 p = float4(objectPosition, 1.0f);
    return float3(dot(m[0], p), dot(m[1], p), dot(m[2], p));
}

float3 transformObjectVectorToWorld(float3 objectVector)
{
    const float3x4 m = ObjectToWorld3x4();
    const float4 v = float4(objectVector, 0.0f);
    return float3(dot(m[0], v), dot(m[1], v), dot(m[2], v));
}

float objectToWorldParity()
{
    const float3x4 m = ObjectToWorld3x4();
    const float determinant =
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) -
        m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
        m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    return determinant < 0.0f ? -1.0f : 1.0f;
}

float3 transformNormalByInverseTranspose(float3 objectNormal)
{
    // DXR exposes the current instance transform through ObjectToWorld3x4().
    // Positions use the 3x3 linear part directly. Normals must instead be
    // transformed by inverse-transpose(linear) so non-uniform tet deformation
    // does not bend the lighting normal incorrectly.
    const float3x4 objectToWorld = ObjectToWorld3x4();
    const float a00 = objectToWorld[0][0];
    const float a01 = objectToWorld[0][1];
    const float a02 = objectToWorld[0][2];
    const float a10 = objectToWorld[1][0];
    const float a11 = objectToWorld[1][1];
    const float a12 = objectToWorld[1][2];
    const float a20 = objectToWorld[2][0];
    const float a21 = objectToWorld[2][1];
    const float a22 = objectToWorld[2][2];

    const float det =
        a00 * (a11 * a22 - a12 * a21) -
        a01 * (a10 * a22 - a12 * a20) +
        a02 * (a10 * a21 - a11 * a20);

    if (abs(det) < 1.0e-20f)
    {
        return safeNormalize(objectNormal, float3(0.0f, 1.0f, 0.0f));
    }

    const float invDet = rcp(det);

    // Row-major inverse of the 3x3 linear transform.
    const float inv00 =  (a11 * a22 - a12 * a21) * invDet;
    const float inv01 = -(a01 * a22 - a02 * a21) * invDet;
    const float inv02 =  (a01 * a12 - a02 * a11) * invDet;
    const float inv10 = -(a10 * a22 - a12 * a20) * invDet;
    const float inv11 =  (a00 * a22 - a02 * a20) * invDet;
    const float inv12 = -(a00 * a12 - a02 * a10) * invDet;
    const float inv20 =  (a10 * a21 - a11 * a20) * invDet;
    const float inv21 = -(a00 * a21 - a01 * a20) * invDet;
    const float inv22 =  (a00 * a11 - a01 * a10) * invDet;

    // inverse-transpose(A) * n. Written explicitly to avoid row/column-major
    // ambiguity in a shader that also mirrors D3D12's 3x4 instance-desc layout.
    return safeNormalize(float3(
        inv00 * objectNormal.x + inv10 * objectNormal.y + inv20 * objectNormal.z,
        inv01 * objectNormal.x + inv11 * objectNormal.y + inv21 * objectNormal.z,
        inv02 * objectNormal.x + inv12 * objectNormal.y + inv22 * objectNormal.z),
        float3(0.0f, 1.0f, 0.0f));
}

uint3 triangleVertexIndices(uint instanceId, uint primitiveIndex)
{
    const uint first = gMeshInfo[instanceId].firstIndex + primitiveIndex * 3u;
    return uint3(
        gShadingIndices[first + 0u],
        gShadingIndices[first + 1u],
        gShadingIndices[first + 2u]);
}

float3 triangleBarycentrics(float2 hitBarycentrics)
{
    return float3(
        1.0f - hitBarycentrics.x - hitBarycentrics.y,
        hitBarycentrics.x,
        hitBarycentrics.y);
}

bool tryBuildCurrentTriangleTangentFrame(
    float3 p0W,
    float3 p1W,
    float3 p2W,
    float2 uv0,
    float2 uv1,
    float2 uv2,
    float3 normalW,
    out float3 tangentW,
    out float tangentSign)
{
    const float3 edge1 = p1W - p0W;
    const float3 edge2 = p2W - p0W;
    const float2 deltaUv1 = uv1 - uv0;
    const float2 deltaUv2 = uv2 - uv0;
    const float determinantUv = deltaUv1.x * deltaUv2.y - deltaUv1.y * deltaUv2.x;
    tangentW = perpendicular(normalW);
    tangentSign = 1.0f;
    if (abs(determinantUv) <= 1.0e-10f) return false;

    const float inverseDeterminantUv = rcp(determinantUv);
    float3 tangentCandidate =
        (edge1 * deltaUv2.y - edge2 * deltaUv1.y) * inverseDeterminantUv;
    const float3 bitangentCandidate =
        (edge2 * deltaUv1.x - edge1 * deltaUv2.x) * inverseDeterminantUv;
    tangentCandidate -= normalW * dot(normalW, tangentCandidate);
    if (dot(tangentCandidate, tangentCandidate) <= 1.0e-20f) return false;
    tangentW = safeNormalize(tangentCandidate, tangentW);
    const float orientation = dot(cross(normalW, tangentW), bitangentCandidate);
    if (abs(orientation) <= 1.0e-20f) return false;
    tangentSign = orientation < 0.0f ? -1.0f : 1.0f;
    return true;
}

float explicitNormalMip(
    float3 p0W,
    float3 p1W,
    float3 p2W,
    float2 uv0,
    float2 uv1,
    float2 uv2,
    GpuMaterial material)
{
    const float3 edge1 = p1W - p0W;
    const float3 edge2 = p2W - p0W;
    const float2 deltaUv1 = uv1 - uv0;
    const float2 deltaUv2 = uv2 - uv0;
    const float worldArea2 = length(cross(edge1, edge2));
    const float uvArea2 = abs(deltaUv1.x * deltaUv2.y - deltaUv1.y * deltaUv2.x);
    const float texelsPerWorld = sqrt(max(
        uvArea2 * material.normalWidth * material.normalHeight /
            max(worldArea2, 1.0e-20f),
        0.0f));
    const float worldFootprint =
        2.0f * max(RayTCurrent(), 0.0f) * gCamera.tanHalfFovY /
        max((float)DispatchRaysDimensions().y, 1.0f);
    const float footprintTexels = max(worldFootprint * texelsPerWorld, 1.0f);
    return clamp(log2(footprintTexels), 0.0f, max((float)material.normalMipCount - 1.0f, 0.0f));
}

#include "../../shaders/shared/TetCageBarycentric.hlsli"


bool projectWorldToUv(
    float3 worldPosition,
    float3 eyePosition,
    float3 cameraRight,
    float3 cameraUp,
    float3 cameraForward,
    float tanHalfFovY,
    float aspect,
    out float2 uv)
{
    const float3 relative = worldPosition - eyePosition;
    const float viewZ = dot(relative, cameraForward);
    if (viewZ <= 1.0e-6f || tanHalfFovY <= 0.0f || aspect <= 0.0f)
    {
        uv = float2(0.0f, 0.0f);
        return false;
    }

    const float2 ndc = float2(
        dot(relative, cameraRight) / (viewZ * aspect * tanHalfFovY),
        dot(relative, cameraUp) / (viewZ * tanHalfFovY));

    // Match RayGen's UV-to-NDC mapping: x grows right, texture-space y grows down.
    uv = float2(0.5f * ndc.x + 0.5f, 0.5f - 0.5f * ndc.y);
    return isfinite(uv.x) && isfinite(uv.y);
}

void writeTaaMotionVector(uint instanceId)
{
    const uint tetIndex = gMeshInfo[instanceId].tetIndex;
    const uint4 tet = gTetIndices[tetIndex];

    const float3 c0 = gCurrentCageVertices[tet.x];
    const float3 c1 = gCurrentCageVertices[tet.y];
    const float3 c2 = gCurrentCageVertices[tet.z];
    const float3 c3 = gCurrentCageVertices[tet.w];

    const float3 p0 = gPreviousCageVertices[tet.x];
    const float3 p1 = gPreviousCageVertices[tet.y];
    const float3 p2 = gPreviousCageVertices[tet.z];
    const float3 p3 = gPreviousCageVertices[tet.w];

    // Use the DXR hit only to identify one material coordinate in the current
    // tet. Recombine that same coordinate in both cage poses so current and
    // previous world positions use identical tet arithmetic.
    const float3 dxrWorldHit = WorldRayOrigin() + RayTCurrent() * WorldRayDirection();
    const float4 currentBarys = barycentricInTet(dxrWorldHit, c0, c1, c2, c3);
    const float3 currentWorld = recombineTet(currentBarys, c0, c1, c2, c3);
    const float3 previousWorld = recombineTet(currentBarys, p0, p1, p2, p3);

    float2 currentUv;
    float2 previousUv;
    const bool currentValid = projectWorldToUv(
        currentWorld,
        gCamera.eye,
        gCamera.right,
        gCamera.up,
        gCamera.forward,
        gCamera.tanHalfFovY,
        gCamera.aspect,
        currentUv);
    const bool previousValid = projectWorldToUv(
        previousWorld,
        gCamera.previousEye,
        gCamera.previousRight,
        gCamera.previousUp,
        gCamera.previousForward,
        gCamera.previousTanHalfFovY,
        gCamera.previousAspect,
        previousUv);

    // TAA convention: currentUv + motion = previousUv.
    const float2 motion = previousUv - currentUv;
    gMotionVectors[DispatchRaysIndex().xy] =
        (currentValid && previousValid) ? motion : float2(0.0f, 0.0f);
}

[shader("anyhit")]
void AnyHit(inout RayPayload payload, BuiltInTriangleIntersectionAttributes attribs)
{
    const uint id = InstanceID();
    const TriangleShading triShading =
        gTriangleShading[gMeshInfo[id].firstTriangle + PrimitiveIndex()];
    if (triShading.materialIndex != 0xffffffffu)
    {
        const GpuMaterial material = gMaterials[triShading.materialIndex];
        const bool doubleSided = (material.flags & 1u) != 0u;
        if (!doubleSided && HitKind() == HIT_KIND_TRIANGLE_BACK_FACE)
            IgnoreHit();
    }
}

[shader("closesthit")]
void ClosestHit(inout RayPayload payload, BuiltInTriangleIntersectionAttributes attribs)
{
    const uint id = InstanceID();
    const uint primitive = PrimitiveIndex();
    const uint3 indices = triangleVertexIndices(id, primitive);
    const float3 barycentrics = triangleBarycentrics(attribs.barycentrics);
    const TriangleShading triShading =
        gTriangleShading[gMeshInfo[id].firstTriangle + primitive];
    const bool hasMaterial = triShading.materialIndex != 0xffffffffu;

    const float3 p0O = gShadingPositions[indices.x].xyz;
    const float3 p1O = gShadingPositions[indices.y].xyz;
    const float3 p2O = gShadingPositions[indices.z].xyz;
    const float3 p0W = transformObjectPointToWorld(p0O);
    const float3 p1W = transformObjectPointToWorld(p1O);
    const float3 p2W = transformObjectPointToWorld(p2O);
    const float2 uv0 = gTexcoords[indices.x];
    const float2 uv1 = gTexcoords[indices.y];
    const float2 uv2 = gTexcoords[indices.z];
    const float2 uv = uv0 * barycentrics.x +
                      uv1 * barycentrics.y +
                      uv2 * barycentrics.z;

    const float3 objectNormal = safeNormalize(
        gNormals[indices.x].xyz * barycentrics.x +
        gNormals[indices.y].xyz * barycentrics.y +
        gNormals[indices.z].xyz * barycentrics.z,
        float3(0.0f, 1.0f, 0.0f));
    float3 worldNormal = transformNormalByInverseTranspose(objectNormal);

    float3 baseRgb = gTetColors[id].rgb;
    bool doubleSided = true; // The no-GLB path is two-sided.
    GpuMaterial material = gMaterials[0];
    if (hasMaterial)
    {
        material = gMaterials[triShading.materialIndex];
        const float4 vertexColor =
            gVertexColors[indices.x] * barycentrics.x +
            gVertexColors[indices.y] * barycentrics.y +
            gVertexColors[indices.z] * barycentrics.z;
        baseRgb = material.baseColorFactor.rgb * vertexColor.rgb;
        doubleSided = (material.flags & 1u) != 0u;
    }

    const bool hasNormalMap =
        hasMaterial && material.normalTextureIndex != 0xffffffffu &&
        material.normalMipCount > 0u && triShading.tangentMode != 0u;
    if (hasNormalMap)
    {
        const float sign0 = gTangents[indices.x].w < 0.0f ? -1.0f : 1.0f;
        const float sign1 = gTangents[indices.y].w < 0.0f ? -1.0f : 1.0f;
        const float sign2 = gTangents[indices.z].w < 0.0f ? -1.0f : 1.0f;
        const bool retainedSignsAgree = sign0 == sign1 && sign0 == sign2;
        const bool reconstruct =
            triShading.tangentMode == 2u || !retainedSignsAgree;

        float3 tangentW = perpendicular(worldNormal);
        float tangentSign = 1.0f;
        bool frameValid = true;
        if (reconstruct)
        {
            // Geometric-frame path for mixed-sign source tangents. Build a
            // single frame from the current deformed triangle and current UVs.
            frameValid = tryBuildCurrentTriangleTangentFrame(
                p0W, p1W, p2W, uv0, uv1, uv2,
                worldNormal, tangentW, tangentSign);
        }
        else
        {
            float3 tangentObject =
                gTangents[indices.x].xyz * barycentrics.x +
                gTangents[indices.y].xyz * barycentrics.y +
                gTangents[indices.z].xyz * barycentrics.z;
            tangentObject -= objectNormal * dot(objectNormal, tangentObject);
            tangentObject = safeNormalize(tangentObject, perpendicular(objectNormal));
            tangentW = transformObjectVectorToWorld(tangentObject);
            tangentW -= worldNormal * dot(worldNormal, tangentW);
            tangentW = safeNormalize(tangentW, perpendicular(worldNormal));
            tangentSign = sign0 * objectToWorldParity();
        }

        if (frameValid)
        {
            const float3 bitangentW = cross(worldNormal, tangentW) * tangentSign;
            const float mip = explicitNormalMip(
                p0W, p1W, p2W, uv0, uv1, uv2, material);
            const float3 encoded =
                gNormalTextures[NonUniformResourceIndex(material.normalTextureIndex)]
                    .SampleLevel(gNormalRepeatSampler, uv, mip).xyz;
            float3 normalTs = encoded * 2.0f - 1.0f;
            normalTs.xy *= material.normalScale;
            normalTs = safeNormalize(normalTs, float3(0.0f, 0.0f, 1.0f));
            worldNormal = safeNormalize(
                tangentW * normalTs.x +
                bitangentW * normalTs.y +
                worldNormal * normalTs.z,
                worldNormal);
        }
        // Degenerate fallback UV frame: deliberately retain the unperturbed
        // current-pose normal and skip the sample for this triangle.
    }

    const bool backFace = HitKind() == HIT_KIND_TRIANGLE_BACK_FACE;
    if (hasMaterial)
    {
        // AnyHit already rejects back faces for single-sided materials. glTF
        // double-sided lighting reverses the complete final perturbed normal.
        if (doubleSided && backFace) worldNormal = -worldNormal;
    }
    else if (dot(worldNormal, WorldRayDirection()) > 0.0f)
    {
        // Preserve the original no-GLB fallback behavior.
        worldNormal = -worldNormal;
    }

    float3 geometricNormal = transformNormalByInverseTranspose(safeNormalize(
        cross(p1O - p0O, p2O - p0O), objectNormal));
    if (hasMaterial && doubleSided && backFace)
        geometricNormal = -geometricNormal;
    else if (!hasMaterial && dot(geometricNormal, WorldRayDirection()) > 0.0f)
        geometricNormal = -geometricNormal;
    if (dot(worldNormal, geometricNormal) <= 0.0f)
        worldNormal = geometricNormal;

    const float3 lightDirection = normalize(float3(-0.35f, 0.85f, -0.40f));
    const float ambient = 0.16f;
    const float diffuse = saturate(dot(worldNormal, lightDirection));
    const float lighting = ambient + (1.0f - ambient) * diffuse;

    writeTaaMotionVector(id);
    payload.color = float4(baseRgb * lighting, 1.0f);
}
