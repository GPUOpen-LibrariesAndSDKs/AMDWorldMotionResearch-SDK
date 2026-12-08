// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Tiny procedural glyph pipeline for the benchmark HUD. The CPU supplies one
// bit-packed glyph instance per character; the shader expands it into quads and
// never samples scene resources, so timing display cannot affect either render
// representation's geometry or shadow workload.

struct HudGlyphInstance
{
    float2 positionPixels;
    float2 sizePixels;
    uint glyphBitsLow;
    uint glyphBitsHigh;
    uint colorRgba8;
    uint reserved;
};

cbuffer HudConstants : register(b0)
{
    float2 viewportSize;
};

StructuredBuffer<HudGlyphInstance> gHudInstances : register(t0);

struct HudVsOutput
{
    float4 position : SV_Position;
    float2 uv : TEXCOORD0;
    nointerpolation uint glyphBitsLow : TEXCOORD1;
    nointerpolation uint glyphBitsHigh : TEXCOORD2;
    nointerpolation uint colorRgba8 : TEXCOORD3;
};

HudVsOutput GpuTimingHudVS(uint vertexId : SV_VertexID, uint instanceId : SV_InstanceID)
{
    static const float2 corners[6] =
    {
        float2(0.0f, 0.0f),
        float2(1.0f, 0.0f),
        float2(0.0f, 1.0f),
        float2(0.0f, 1.0f),
        float2(1.0f, 0.0f),
        float2(1.0f, 1.0f)
    };

    const HudGlyphInstance instance = gHudInstances[instanceId];
    const float2 corner = corners[vertexId];
    const float2 pixel = instance.positionPixels + corner * instance.sizePixels;
    const float2 safeViewport = max(viewportSize, float2(1.0f, 1.0f));
    const float2 ndc = float2(
        pixel.x * (2.0f / safeViewport.x) - 1.0f,
        1.0f - pixel.y * (2.0f / safeViewport.y));

    HudVsOutput output;
    output.position = float4(ndc, 0.0f, 1.0f);
    output.uv = corner;
    output.glyphBitsLow = instance.glyphBitsLow;
    output.glyphBitsHigh = instance.glyphBitsHigh;
    output.colorRgba8 = instance.colorRgba8;
    return output;
}

float4 unpackRgba8(uint packed)
{
    return float4(
        float((packed >> 0u) & 0xffu),
        float((packed >> 8u) & 0xffu),
        float((packed >> 16u) & 0xffu),
        float((packed >> 24u) & 0xffu)) / 255.0f;
}

float4 GpuTimingHudPS(HudVsOutput input) : SV_Target0
{
    const uint x = min((uint)floor(saturate(input.uv.x) * 5.0f), 4u);
    const uint y = min((uint)floor(saturate(input.uv.y) * 7.0f), 6u);
    const uint bitIndex = y * 5u + x;
    const uint bit = bitIndex < 32u
        ? ((input.glyphBitsLow >> bitIndex) & 1u)
        : ((input.glyphBitsHigh >> (bitIndex - 32u)) & 1u);
    if (bit == 0u)
        discard;
    return unpackRgba8(input.colorRgba8);
}
