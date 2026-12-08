// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shadow-only interfaces use this exact type; primary payload stays vec3.
struct ShadowRayPayload
{
    uint visible;
    float worldFootprint;
    uint originTet;
    uint originPrimitive;
};

vec3 shadowRayOrigin(vec3 position, vec3 geometricNormal,
    vec3 directionToLight, float sceneBias)
{
    const float lengthSquared = dot(geometricNormal, geometricNormal);
    vec3 offsetDirection = directionToLight;
    if (!any(isnan(geometricNormal)) && !any(isinf(geometricNormal)) &&
        !isnan(lengthSquared) && !isinf(lengthSquared) && lengthSquared > 1.0e-20)
    {
        offsetDirection = geometricNormal * inversesqrt(lengthSquared);
        if (dot(offsetDirection, directionToLight) < 0.0)
            offsetDirection = -offsetDirection;
    }
    const float coordinateMagnitude = max(abs(position.x), max(abs(position.y), abs(position.z)));
    // Keep the offset representable after translation far from the origin.
    const float bias = max(sceneBias, coordinateMagnitude * (8.0 * 1.1920928955078125e-7));
    return position + offsetDirection * bias;
}
