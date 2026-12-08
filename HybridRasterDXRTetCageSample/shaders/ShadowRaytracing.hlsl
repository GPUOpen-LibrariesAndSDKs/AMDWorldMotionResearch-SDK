// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// DXR 1.0 hard-shadow pass shared by the two benchmark presentations. Primary
// visibility comes from rasterized receiver data; this library traces only the
// light ray against the TLAS selected for the active representation and writes
// the shadowed composite, avoiding a second primary-ray shading implementation.

struct RasterConstants
{
    float4x4 viewProjection;
    float4 directionToLightAndAmbient;
    float4 baseColorAndExposure;
    float4 shadowParameters; // x=bias, y=strength, z=max distance, w=enabled
    uint4 instanceLayout;
};

cbuffer CameraAndLight : register(b0)
{
    RasterConstants gConstants;
}

RaytracingAccelerationStructure gTetTlas : register(t0);
RWTexture2D<float4> gColor : register(u0);
Texture2D<float4> gReceiver : register(t1);

struct ShadowPayload
{
    uint occluded;
};

float3 srgbToLinear(float3 srgb)
{
    srgb = saturate(srgb);
    const float3 low = srgb / 12.92;
    const float3 high = pow((srgb + 0.055) / 1.055, 2.4);
    return lerp(high, low, 1.0 - step(0.04045.xxx, srgb));
}

#include "../../shaders/shared/TetCageColor.hlsli"


[shader("raygeneration")]
void ShadowRayGen()
{
    const uint2 pixel = DispatchRaysIndex().xy;
    const float4 receiver = gReceiver.Load(int3(pixel, 0));
    if (receiver.w <= 0.5 || gConstants.shadowParameters.w <= 0.5)
        return;

    const float3 directionToLight = normalize(
        gConstants.directionToLightAndAmbient.xyz);
    const float bias = max(gConstants.shadowParameters.x, 0.0);
    const float maxDistance = max(gConstants.shadowParameters.z, bias + 1.0e-4);

    RayDesc ray;
    // Offset toward the light rather than along a fixed ground normal.  This
    // works for ground, object self-shadow, and inter-object receivers while
    // moving the origin away from the surface that generated the pixel.
    ray.Origin = receiver.xyz + directionToLight * bias;
    ray.Direction = directionToLight;
    ray.TMin = 0.0;
    ray.TMax = maxDistance;

    ShadowPayload payload;
    payload.occluded = 1u;
    TraceRay(
        gTetTlas,
        RAY_FLAG_ACCEPT_FIRST_HIT_AND_END_SEARCH |
            RAY_FLAG_SKIP_CLOSEST_HIT_SHADER,
        0xff,
        0,
        1,
        0,
        ray,
        payload);

    if (payload.occluded != 0u)
    {
        const float ambient = saturate(gConstants.directionToLightAndAmbient.w);
        const float diffuse = saturate(receiver.w - 1.0);
        const float unshadowedLighting = max(
            ambient + (1.0 - ambient) * diffuse,
            1.0e-4);
        const float fullyShadowedScale = ambient / unshadowedLighting;
        const float shadowScale = lerp(
            1.0,
            fullyShadowedScale,
            saturate(gConstants.shadowParameters.y));

        float4 color = gColor[pixel];
        color.rgb = linearToSrgb(srgbToLinear(color.rgb) * shadowScale);
        gColor[pixel] = color;
    }
}

[shader("miss")]
void ShadowMiss(inout ShadowPayload payload)
{
    payload.occluded = 0u;
}


// The ray-generation shader sets SKIP_CLOSEST_HIT_SHADER, so this entry point
// is never executed in the benchmark. Keeping an explicit no-op export makes
// the triangle hit-group contract unambiguous across DXR implementations.
[shader("closesthit")]
void ShadowClosestHit(
    inout ShadowPayload payload,
    in BuiltInTriangleIntersectionAttributes attributes)
{
    // The ray flags skip this shader during the benchmark; keep a well-defined
    // payload value for diagnostic dispatches that omit that flag.
    payload.occluded = 1u;
}
