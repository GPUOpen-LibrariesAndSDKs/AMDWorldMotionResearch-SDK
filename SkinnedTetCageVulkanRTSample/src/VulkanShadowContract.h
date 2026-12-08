// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Startup-only policy shared by both viewers. No Vulkan or Win32 dependency.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>

namespace VulkanShadows
{
inline bool parseEnabled(const std::string& value)
{
    if (value == "on") return true;
    if (value == "off") return false;
    throw std::runtime_error("--shadows expects on or off.");
}

inline std::uint32_t recursionDepth(bool enabled, std::uint32_t deviceLimit)
{
    const std::uint32_t required = enabled ? 2u : 1u;
    if (deviceLimit < required)
        throw std::runtime_error("Directional shadows require Vulkan maxRayRecursionDepth >= 2; use --shadows off for a primary-only device.");
    return required;
}

inline float sceneBias(float referenceRadius)
{
    if (!std::isfinite(referenceRadius) || referenceRadius <= 0.0f)
        throw std::runtime_error("Vulkan shadow reference radius must be finite and positive.");
    // Geometric-normal offset, independent of normal-map scale and camera pose.
    return std::max(referenceRadius * 1.0e-6f, 1.0e-7f);
}

struct SbtLayout
{
    std::uint64_t stride = 0;
    std::uint64_t missOffset = 0;
    std::uint64_t hitOffset = 0;
    std::uint64_t size = 0;
    // Pipeline groups: raygen, primary miss, primary hit, shadow miss, shadow hit.
    std::array<std::uint64_t, 5> groupOffsets{};
};

inline SbtLayout sbtLayout(std::uint32_t handleSize, std::uint32_t handleAlignment,
    std::uint32_t baseAlignment, std::uint32_t maximumStride)
{
    auto powerOfTwo = [](std::uint32_t x) { return x != 0u && (x & (x - 1u)) == 0u; };
    if (handleSize == 0u || !powerOfTwo(handleAlignment) || !powerOfTwo(baseAlignment) ||
        baseAlignment < handleAlignment)
        throw std::runtime_error("Invalid Vulkan shader binding table alignment properties.");
    auto aligned = [](std::uint64_t value, std::uint64_t alignment)
    { return (value + alignment - 1u) & ~(alignment - 1u); };
    SbtLayout result;
    result.stride = aligned(handleSize, handleAlignment);
    if (result.stride > maximumStride)
        throw std::runtime_error("Vulkan shader binding table stride exceeds maxShaderGroupStride.");
    result.missOffset = aligned(result.stride, baseAlignment);
    result.hitOffset = aligned(result.missOffset + 2u * result.stride, baseAlignment);
    result.size = result.hitOffset + 2u * result.stride;
    if (result.size > std::numeric_limits<std::size_t>::max())
        throw std::runtime_error("Vulkan shader binding table does not fit the host address space.");
    result.groupOffsets = {0u, result.missOffset, result.hitOffset,
        result.missOffset + result.stride, result.hitOffset + result.stride};
    return result;
}
} // namespace VulkanShadows
