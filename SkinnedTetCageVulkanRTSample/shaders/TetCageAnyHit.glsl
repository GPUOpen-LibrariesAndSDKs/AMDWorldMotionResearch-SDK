// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared material acceptance for separately typed primary and shadow hit groups.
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

// x/y are first vertex/count; z/w are first index/count.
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

    // Directional shadow rays inherit the receiver primary-ray footprint;
    // their blocker distance is not a camera-ray distance or new cone spread.
#ifdef TETCAGE_SHADOW_RAY
    const float worldFootprint = shadowPayload.worldFootprint;
#else
    const float worldFootprint = max(gl_HitTEXT, 0.0) * coneSpread;
#endif
    const float texelFootprint = worldFootprint * texelsPerWorldUnit;
    if (!finiteScalar(texelFootprint) || texelFootprint <= 1.0)
        return 0.0;
    const int levelCount = textureQueryLevels(
        baseColorTextures[nonuniformEXT(textureSlot)]);
    return clamp(
        log2(texelFootprint), 0.0, float(max(levelCount - 1, 0)));
}

void main()
{
#ifdef TETCAGE_SHADOW_RAY
    // Ignore only the exact originating triangle; all other triangles in its
    // tet and all other instances still cast shadows. No float index packing.
    if (uint(gl_InstanceCustomIndexEXT) == shadowPayload.originTet &&
        uint(gl_PrimitiveID) == shadowPayload.originPrimitive)
        ignoreIntersectionEXT;
#endif
    const uvec4 range =
        fragmentRanges.values[uint(gl_InstanceCustomIndexEXT)];
    const uint primitive = uint(gl_PrimitiveID);
    if (primitive >= range.w / 3u)
        ignoreIntersectionEXT;

    const uint triangleFirstIndex = range.z + primitive * 3u;
    if (triangleFirstIndex + 2u >= range.z + range.w)
        ignoreIntersectionEXT;
    const uvec3 indices = uvec3(
        fragmentIndices.values[triangleFirstIndex + 0u],
        fragmentIndices.values[triangleFirstIndex + 1u],
        fragmentIndices.values[triangleFirstIndex + 2u]);
    if (any(lessThan(indices, uvec3(range.x))) ||
        any(greaterThanEqual(indices, uvec3(range.x + range.y))))
    {
        ignoreIntersectionEXT;
    }
    const uint materialIndex =
        fragmentTriangleMaterials.values[triangleFirstIndex / 3u].x;
    const FragmentMaterial material =
        fragmentMaterials.values[materialIndex];

    const bool doubleSided = material.surface.w >= 0.5;
    if (!doubleSided &&
        gl_HitKindEXT == gl_HitKindBackFacingTriangleEXT)
    {
        ignoreIntersectionEXT;
    }

    // Core glTF alpha mode values are OPAQUE=0, MASK=1, and BLEND=2. The
    // clipped OBJ stream has RGB COLOR_0; alpha is therefore the material
    // factor times the sRGB texture view's unmodified alpha channel.
    const uint alphaMode = uint(material.surface.z + 0.5);
    if (alphaMode == 1u)
    {
        const vec3 barycentric = vec3(
            1.0 - triangleBarycentrics.x - triangleBarycentrics.y,
            triangleBarycentrics.x,
            triangleBarycentrics.y);
        const vec2 texcoord =
            barycentric.x * fragmentShading.values[indices.x].texcoord.xy +
            barycentric.y * fragmentShading.values[indices.y].texcoord.xy +
            barycentric.z * fragmentShading.values[indices.z].texcoord.xy;
        const float lod = baseColorLod(material.textureSlots.x, indices);
        const float sampledAlpha = textureLod(
            baseColorTextures[nonuniformEXT(material.textureSlots.x)],
            texcoord, lod).a;
        const float alpha =
            clamp(material.baseColorFactor.a, 0.0, 1.0) *
            clamp(sampledAlpha, 0.0, 1.0);
        if (alpha < clamp(material.surface.y, 0.0, 1.0))
            ignoreIntersectionEXT;
    }
}
