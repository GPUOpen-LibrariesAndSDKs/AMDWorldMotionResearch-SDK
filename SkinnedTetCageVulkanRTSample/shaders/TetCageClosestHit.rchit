// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#version 460
#extension GL_EXT_ray_tracing : require
#extension GL_EXT_nonuniform_qualifier : require
#extension GL_GOOGLE_include_directive : require
#include "TetCageShadow.glsl"

layout(set = 0, binding = 0) uniform accelerationStructureEXT sceneTlas;
layout(location = 1) rayPayloadEXT ShadowRayPayload shadowPayload;

layout(location = 0) rayPayloadInEXT vec3 payload;
hitAttributeEXT vec2 triangleBarycentrics;

struct FragmentShadingVertex
{
    vec4 referenceNormal;
    vec4 baseColor;
    vec4 texcoord;
    vec4 referenceTangent;
};

struct FragmentMaterial
{
    vec4 baseColorFactor;
    vec4 emissiveAndMetallic;
    vec4 surface;
    uvec4 textureSlots;
    vec4 normalParameters;
};

layout(push_constant) uniform Camera
{
    vec4 origin;
    vec4 forward;
    vec4 horizontal;
    vec4 vertical;
    vec4 shadowParameters; // enabled, scene bias, reserved, reserved
} camera;

layout(set = 0, binding = 2, std430) readonly buffer FragmentPositions
{
    vec4 values[];
} fragmentPositions;

layout(set = 0, binding = 3, std430) readonly buffer FragmentIndices
{
    uint values[];
} fragmentIndices;

// x/y are first vertex/count; z/w are first index/count. The owning tet is
// gl_InstanceCustomIndexEXT, so empty tets need no separate BLAS/SBT record.
layout(set = 0, binding = 4, std430) readonly buffer FragmentRanges
{
    uvec4 values[];
} fragmentRanges;

layout(set = 0, binding = 5, std430) readonly buffer FragmentShadingAttributes
{
    FragmentShadingVertex values[];
} fragmentShading;

layout(set = 0, binding = 6, std430) readonly buffer FragmentTriangleMaterials
{
    uvec2 values[]; // material index, signed per-triangle tangent qualification
} fragmentTriangleMaterials;

layout(set = 0, binding = 7, std430) readonly buffer FragmentMaterials
{
    FragmentMaterial values[];
} fragmentMaterials;

// One bounded table: slot x is sRGB color; slot y is linear normal data.
layout(set = 0, binding = 8) uniform sampler2D baseColorTextures[64];

bool finiteVector(vec3 value)
{
    return !any(isnan(value)) && !any(isinf(value));
}

bool finiteScalar(float value)
{
    return !isnan(value) && !isinf(value);
}

vec3 primaryDirection(vec2 pixel)
{
    const vec2 dimensions = max(vec2(gl_LaunchSizeEXT.xy), vec2(1.0));
    const vec2 uv = pixel / dimensions;
    const vec2 ndc = vec2(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0);
    return normalize(
        camera.forward.xyz +
        ndc.x * camera.horizontal.xyz +
        ndc.y * camera.vertical.xyz);
}

float baseColorLod(uint textureSlot, uvec3 indices)
{
    // Explicit ray tracing has no implicit texture derivatives. Estimate the
    // primary-ray cone from neighboring launch directions, then convert its
    // world-space hit footprint to texels using the triangle's largest valid
    // UV/world edge ratio. Any-hit and closest-hit intentionally share this
    // exact calculation so MASK and color sample the same mip.
    const vec2 pixel = vec2(gl_LaunchIDEXT.xy) + vec2(0.5);
    const vec3 centerDirection = primaryDirection(pixel);
    const float coneSpread = max(
        length(primaryDirection(pixel + vec2(1.0, 0.0)) - centerDirection),
        length(primaryDirection(pixel + vec2(0.0, 1.0)) - centerDirection));

    const vec3 p0 = vec3(gl_ObjectToWorldEXT *
        vec4(fragmentPositions.values[indices.x].xyz, 1.0));
    const vec3 p1 = vec3(gl_ObjectToWorldEXT *
        vec4(fragmentPositions.values[indices.y].xyz, 1.0));
    const vec3 p2 = vec3(gl_ObjectToWorldEXT *
        vec4(fragmentPositions.values[indices.z].xyz, 1.0));
    const vec2 textureExtent = vec2(max(
        textureSize(baseColorTextures[nonuniformEXT(textureSlot)], 0),
        ivec2(1)));
    const vec2 uv0 = fragmentShading.values[indices.x].texcoord.xy;
    const vec2 uv1 = fragmentShading.values[indices.y].texcoord.xy;
    const vec2 uv2 = fragmentShading.values[indices.z].texcoord.xy;

    float texelsPerWorldUnit = 0.0;
    const float world01 = length(p1 - p0);
    const float world12 = length(p2 - p1);
    const float world20 = length(p0 - p2);
    if (finiteScalar(world01) && world01 > 1.0e-20)
        texelsPerWorldUnit = max(
            texelsPerWorldUnit,
            length((uv1 - uv0) * textureExtent) / world01);
    if (finiteScalar(world12) && world12 > 1.0e-20)
        texelsPerWorldUnit = max(
            texelsPerWorldUnit,
            length((uv2 - uv1) * textureExtent) / world12);
    if (finiteScalar(world20) && world20 > 1.0e-20)
        texelsPerWorldUnit = max(
            texelsPerWorldUnit,
            length((uv0 - uv2) * textureExtent) / world20);

    const float worldFootprint = max(gl_HitTEXT, 0.0) * coneSpread;
    const float texelFootprint = worldFootprint * texelsPerWorldUnit;
    if (!finiteScalar(texelFootprint) || texelFootprint <= 1.0)
        return 0.0;
    const int levelCount = textureQueryLevels(
        baseColorTextures[nonuniformEXT(textureSlot)]);
    return clamp(
        log2(texelFootprint), 0.0, float(max(levelCount - 1, 0)));
}

vec3 safeNormal(vec3 candidate, vec3 fallback)
{
    const float lengthSquared = dot(candidate, candidate);
    if (finiteVector(candidate) && finiteScalar(lengthSquared) &&
        lengthSquared > 1.0e-20)
    {
        return candidate * inversesqrt(lengthSquared);
    }
    const float fallbackLengthSquared = dot(fallback, fallback);
    if (finiteVector(fallback) && finiteScalar(fallbackLengthSquared) &&
        fallbackLengthSquared > 1.0e-20)
    {
        return fallback * inversesqrt(fallbackLengthSquared);
    }
    return vec3(0.0, 1.0, 0.0);
}

vec3 missColor(vec3 rayDirection)
{
    const float horizon = 0.5 + 0.5 * rayDirection.y;
    return mix(
        vec3(0.012, 0.022, 0.045),
        vec3(0.060, 0.105, 0.170),
        clamp(horizon, 0.0, 1.0));
}

bool usableDirection(vec3 value)
{
    const float magnitudeSquared = dot(value, value);
    return finiteVector(value) && finiteScalar(magnitudeSquared) &&
        magnitudeSquared > 1.0e-20;
}

bool geometricUvFrame(uvec3 indices, vec3 referenceNormal,
    out vec3 referenceTangent, out float referenceSign)
{
    const vec3 edge1 = fragmentPositions.values[indices.y].xyz -
        fragmentPositions.values[indices.x].xyz;
    const vec3 edge2 = fragmentPositions.values[indices.z].xyz -
        fragmentPositions.values[indices.x].xyz;
    const vec2 uv1 = fragmentShading.values[indices.y].texcoord.xy -
        fragmentShading.values[indices.x].texcoord.xy;
    const vec2 uv2 = fragmentShading.values[indices.z].texcoord.xy -
        fragmentShading.values[indices.x].texcoord.xy;
    const float uvDeterminant = uv1.x * uv2.y - uv1.y * uv2.x;
    const float uvMagnitude = length(uv1) * length(uv2);
    if (!finiteScalar(uvMagnitude) || !finiteScalar(uvDeterminant) ||
        abs(uvDeterminant) <= max(1.0e-20, 1.0e-8 * uvMagnitude))
        return false;
    referenceTangent = (edge1 * uv2.y - edge2 * uv1.y) / uvDeterminant;
    const vec3 referenceBitangent =
        (edge2 * uv1.x - edge1 * uv2.x) / uvDeterminant;
    const float orientation = dot(
        cross(referenceNormal, referenceTangent), referenceBitangent);
    if (!usableDirection(referenceTangent) ||
        !usableDirection(referenceBitangent) ||
        !finiteScalar(orientation) || abs(orientation) <= 1.0e-20)
        return false;
    referenceSign = orientation < 0.0 ? -1.0 : 1.0;
    return true;
}

vec3 normalMappedWorldNormal(FragmentMaterial material, uvec3 indices,
    vec3 barycentric, vec2 texcoord, int tangentFrameStatus,
    vec3 objectNormal, vec3 worldNormal, mat3 objectToWorld)
{
    // Zero means no map, never interpret the white color fallback as a normal.
    if (material.textureSlots.y == 0u) return worldNormal;
    const float affineDeterminant = determinant(objectToWorld);
    if (!finiteScalar(affineDeterminant) || abs(affineDeterminant) <= 1.0e-20)
        return worldNormal;

    const vec3 referenceNormal = safeNormal(objectNormal, cross(
        fragmentPositions.values[indices.y].xyz - fragmentPositions.values[indices.x].xyz,
        fragmentPositions.values[indices.z].xyz - fragmentPositions.values[indices.x].xyz));
    vec3 referenceTangent = vec3(0.0);
    float referenceSign = float(tangentFrameStatus);
    bool exported = tangentFrameStatus == -1 || tangentFrameStatus == 1;
    if (exported)
        referenceTangent =
            barycentric.x * fragmentShading.values[indices.x].referenceTangent.xyz +
            barycentric.y * fragmentShading.values[indices.y].referenceTangent.xyz +
            barycentric.z * fragmentShading.values[indices.z].referenceTangent.xyz;
    vec3 worldTangent = objectToWorld * referenceTangent;
    worldTangent -= worldNormal * dot(worldNormal, worldTangent);
    if (!exported || !usableDirection(worldTangent))
    {
        // tf=0 and animation-reference geometry use the actual reference
        // triangle UV frame. Missing, mixed, or unusable exported tangents do
        // the same. Degenerate UV/geometry keeps the unperturbed normal.
        if (!geometricUvFrame(indices, referenceNormal, referenceTangent, referenceSign))
            return worldNormal;
        worldTangent = objectToWorld * referenceTangent;
        worldTangent -= worldNormal * dot(worldNormal, worldTangent);
    }
    if (!usableDirection(worldTangent)) return worldNormal;
    worldTangent = normalize(worldTangent);
    // Tangents use L; normals use inverse-transpose(L). A reflection reverses
    // handedness even when the authored or reconstructed UV sign is unchanged.
    const float worldSign = referenceSign * (affineDeterminant < 0.0 ? -1.0 : 1.0);
    const vec3 worldBitangent = cross(worldNormal, worldTangent) * worldSign;
    if (!usableDirection(worldBitangent)) return worldNormal;

    // Normal RGB is linear UNORM, with +Y glTF convention (no green flip).
    // Estimate LOD with this normal image's dimensions, not the color image's.
    const float normalLod = baseColorLod(material.textureSlots.y, indices);
    vec3 tangentNormal = textureLod(
        baseColorTextures[nonuniformEXT(material.textureSlots.y)], texcoord, normalLod).xyz *
        2.0 - 1.0;
    tangentNormal.xy *= material.normalParameters.x;
    if (!usableDirection(tangentNormal)) return worldNormal;
    tangentNormal = normalize(tangentNormal);
    return safeNormal(worldTangent * tangentNormal.x +
        worldBitangent * tangentNormal.y + worldNormal * tangentNormal.z, worldNormal);
}

void main()
{
    const uvec4 range =
        fragmentRanges.values[uint(gl_InstanceCustomIndexEXT)];
    const uint triangleFirstIndex =
        range.z + uint(gl_PrimitiveID) * 3u;
    if (triangleFirstIndex + 2u >= range.z + range.w)
    {
        payload = vec3(1.0, 0.0, 1.0);
        return;
    }
    const uvec3 indices = uvec3(
        fragmentIndices.values[triangleFirstIndex + 0u],
        fragmentIndices.values[triangleFirstIndex + 1u],
        fragmentIndices.values[triangleFirstIndex + 2u]);
    if (any(lessThan(indices, uvec3(range.x))) ||
        any(greaterThanEqual(indices, uvec3(range.x + range.y))))
    {
        payload = vec3(1.0, 0.0, 1.0);
        return;
    }

    const uint triangleOrdinal = triangleFirstIndex / 3u;
    const uint materialIndex =
        fragmentTriangleMaterials.values[triangleOrdinal].x;
    const FragmentMaterial material =
        fragmentMaterials.values[materialIndex];

    const vec3 barycentric = vec3(
        1.0 - triangleBarycentrics.x - triangleBarycentrics.y,
        triangleBarycentrics.x,
        triangleBarycentrics.y);
    const vec3 objectNormal =
        barycentric.x * fragmentShading.values[indices.x].referenceNormal.xyz +
        barycentric.y * fragmentShading.values[indices.y].referenceNormal.xyz +
        barycentric.z * fragmentShading.values[indices.z].referenceNormal.xyz;
    const vec3 vertexColor = clamp(
        barycentric.x * fragmentShading.values[indices.x].baseColor.rgb +
        barycentric.y * fragmentShading.values[indices.y].baseColor.rgb +
        barycentric.z * fragmentShading.values[indices.z].baseColor.rgb,
        vec3(0.0), vec3(1.0));
    const vec2 texcoord =
        barycentric.x * fragmentShading.values[indices.x].texcoord.xy +
        barycentric.y * fragmentShading.values[indices.y].texcoord.xy +
        barycentric.z * fragmentShading.values[indices.z].texcoord.xy;
    // The VK_FORMAT_R8G8B8A8_SRGB view decodes RGB to linear while retaining
    // linear alpha. Slot zero is the immutable white fallback. Ray tracing has
    // no implicit derivatives, so use the primary-ray footprint estimate that
    // any-hit also uses for MASK alpha.
    const float lod = baseColorLod(material.textureSlots.x, indices);
    const vec4 baseColorSample = textureLod(
        baseColorTextures[nonuniformEXT(material.textureSlots.x)],
        texcoord, lod);
    const vec3 baseColor = vertexColor *
        clamp(material.baseColorFactor.rgb, vec3(0.0), vec3(1.0)) *
        clamp(baseColorSample.rgb, vec3(0.0), vec3(1.0));
    const float baseColorAlpha =
        clamp(material.baseColorFactor.a, 0.0, 1.0) *
        clamp(baseColorSample.a, 0.0, 1.0);
    const vec3 emissive = clamp(
        material.emissiveAndMetallic.rgb, vec3(0.0), vec3(1.0));
    const float metallic = clamp(material.emissiveAndMetallic.w, 0.0, 1.0);
    const float roughness = clamp(material.surface.x, 0.0, 1.0);

    const vec3 p0 = fragmentPositions.values[indices.x].xyz;
    const vec3 p1 = fragmentPositions.values[indices.y].xyz;
    const vec3 p2 = fragmentPositions.values[indices.z].xyz;
    const mat3 objectToWorld = mat3(gl_ObjectToWorldEXT);
    const vec3 geometricWorldNormal = cross(
        objectToWorld * (p1 - p0),
        objectToWorld * (p2 - p0));

    // The inverse transpose is the correct normal transform for the affine tet
    // instance. A masked near-singular tet cannot be hit; the geometric normal
    // remains a defined fallback for any unusable interpolated transform.
    const mat3 normalTransform = transpose(mat3(gl_WorldToObjectEXT));
    vec3 worldNormal = safeNormal(
        normalTransform * objectNormal,
        geometricWorldNormal);
    const bool reverseSurface = dot(worldNormal, gl_WorldRayDirectionEXT) > 0.0;
    worldNormal = normalMappedWorldNormal(
        material, indices, barycentric, texcoord,
        int(fragmentTriangleMaterials.values[triangleOrdinal].y),
        objectNormal, worldNormal, objectToWorld);
    // Flip the complete perturbed frame result on double-sided back faces.
    if (reverseSurface)
        worldNormal = -worldNormal;

    const vec3 directionToLight = normalize(vec3(0.45, 0.82, 0.35));
    const vec3 directionToView = safeNormal(
        -gl_WorldRayDirectionEXT, worldNormal);
    const vec3 halfDirection = safeNormal(
        directionToLight + directionToView, worldNormal);
    const float nDotL = max(dot(worldNormal, directionToLight), 0.0);
    const float nDotH = max(dot(worldNormal, halfDirection), 0.0);
    const float specularPower = mix(128.0, 2.0, roughness * roughness);
    const float specularLobe = pow(nDotH, specularPower);
    const vec3 diffuseColor = baseColor * (1.0 - metallic);
    const vec3 specularColor = mix(vec3(0.04), baseColor, metallic);
    float directVisibility = 1.0;
    if (camera.shadowParameters.x >= 0.5 && nDotL > 0.0)
    {
        // Ray hit position is already world space. The normal map must not
        // affect ray origin, sidedness, or the receiving footprint.
        const vec3 hitPosition = gl_WorldRayOriginEXT +
            gl_HitTEXT * gl_WorldRayDirectionEXT;
        const vec2 pixel = vec2(gl_LaunchIDEXT.xy) + vec2(0.5);
        const vec3 centerDirection = primaryDirection(pixel);
        const float coneSpread = max(
            length(primaryDirection(pixel + vec2(1.0, 0.0)) - centerDirection),
            length(primaryDirection(pixel + vec2(0.0, 1.0)) - centerDirection));
        shadowPayload.visible = 0u;
        shadowPayload.worldFootprint = max(gl_HitTEXT, 0.0) * coneSpread;
        shadowPayload.originTet = uint(gl_InstanceCustomIndexEXT);
        shadowPayload.originPrimitive = uint(gl_PrimitiveID);
        const vec3 origin = shadowRayOrigin(hitPosition, geometricWorldNormal,
            directionToLight, camera.shadowParameters.y);
        traceRayEXT(sceneTlas,
            gl_RayFlagsTerminateOnFirstHitEXT | gl_RayFlagsSkipClosestHitShaderEXT,
            0xff, 1, 0, 1, origin, 0.0, directionToLight, 1.0e30, 1);
        directVisibility = float(shadowPayload.visible);
    }
    vec3 shaded = emissive +
        0.18 * diffuseColor +
        directVisibility * 0.82 * nDotL * (diffuseColor + specularColor * specularLobe);

    // MASK intersections below cutoff were rejected in any-hit. BLEND keeps
    // opaque depth in this deliberately single-primary-ray sample and mixes
    // the accepted surface over the known miss gradient using factor times
    // sampled alpha.
    const uint alphaMode = uint(material.surface.z + 0.5);
    if (alphaMode == 2u)
    {
        shaded = mix(
            missColor(gl_WorldRayDirectionEXT),
            shaded,
            baseColorAlpha);
    }
    payload = clamp(shaded, vec3(0.0), vec3(1.0));
}
