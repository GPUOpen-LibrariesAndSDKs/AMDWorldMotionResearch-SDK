// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Portable startup qualification shared by both Vulkan viewers. This policy
// deliberately does not change the stricter DXR clipped-tangent contract.
#include "SceneLoader.h"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace VulkanNormalMaps
{
constexpr std::uint32_t MaxTextureDescriptors = 64u;

struct TextureRequest
{
    std::uint32_t sourceTextureIndex = 0;
    bool linearNormal = false;
};

// Slot zero stays white. A normal slot of zero means do not perturb the
// surface; it is never sampled as a normal. Authored slots are keyed by both
// glTF texture (including its sampler) and interpretation, not by image alone.
inline std::uint32_t textureSlot(std::vector<TextureRequest>& requests,
    int textureIndex, std::size_t textureCount, bool linearNormal)
{
    if (textureIndex < 0 || static_cast<std::size_t>(textureIndex) >= textureCount)
        throw std::runtime_error("A Vulkan material texture index is outside textures[].");
    const auto source = static_cast<std::uint32_t>(textureIndex);
    const auto existing = std::find_if(requests.begin(), requests.end(),
        [source, linearNormal](const TextureRequest& request)
        { return request.sourceTextureIndex == source && request.linearNormal == linearNormal; });
    if (existing != requests.end())
        return static_cast<std::uint32_t>(existing - requests.begin()) + 1u;
    if (requests.size() + 1u >= MaxTextureDescriptors)
        throw std::runtime_error("The Vulkan sample supports at most 63 authored color/normal texture views combined.");
    requests.push_back({source, linearNormal});
    return static_cast<std::uint32_t>(requests.size());
}

inline void validateMaterial(const GltfSkinning::Material& material)
{
    if (material.normalTexture < 0) return;
    if (material.normalTexCoord != 0)
        throw std::runtime_error("The Vulkan normal-map path supports normalTexture.texCoord 0 only.");
    if (!std::isfinite(material.normalScale))
        throw std::runtime_error("glTF normalTexture.scale is not finite.");
}

inline std::int32_t qualifyTangentFrame(const MicroMesh& mesh,
    std::size_t triangleIndex)
{
    if (triangleIndex >= mesh.triangles.size())
        throw std::runtime_error("Vulkan normal-map triangle is outside its mini-mesh.");
    const int declared = triangleIndex < mesh.tangentFrameStatus.size()
        ? mesh.tangentFrameStatus[triangleIndex] : 2;
    if (declared != -1 && declared != 0 && declared != 1 && declared != 2)
        throw std::runtime_error("Vulkan normal-map triangle has invalid tf status.");
    bool exported = true;
    int agreedSign = 0;
    for (const std::uint32_t vertex : mesh.triangles[triangleIndex].i)
    {
        if (vertex >= mesh.vertices.size() || vertex >= mesh.texcoords.size() ||
            vertex >= mesh.hasExplicitTexcoord.size() || !mesh.hasExplicitTexcoord[vertex])
            throw std::runtime_error("A normal-mapped Vulkan triangle is missing clipped TEXCOORD_0.");
        const auto& uv = mesh.texcoords[vertex];
        if (!std::isfinite(uv[0]) || !std::isfinite(uv[1]))
            throw std::runtime_error("A normal-mapped Vulkan triangle has non-finite UVs.");
        const bool hasTangent = vertex < mesh.tangents.size() &&
            vertex < mesh.hasExplicitTangent.size() && mesh.hasExplicitTangent[vertex];
        if (!hasTangent)
        {
            if (declared == -1 || declared == 1)
                throw std::runtime_error("An explicit Vulkan tf sign requires all clipped TANGENT values.");
            exported = false;
            continue;
        }
        const auto& tangent = mesh.tangents[vertex];
        for (const float value : tangent)
            if (!std::isfinite(value))
                throw std::runtime_error("A normal-mapped Vulkan triangle has a non-finite tangent.");
        constexpr float signTolerance = 1.0e-4f;
        if ((declared == -1 || declared == 1) &&
            std::fabs(tangent[3] - static_cast<float>(declared)) > signTolerance)
            throw std::runtime_error("An explicit Vulkan tf sign does not match all clipped TANGENT.w values.");
        const int sign = tangent[3] < 0.0f ? -1 : 1;
        if (std::fabs(std::fabs(tangent[3]) - 1.0f) > signTolerance ||
            (agreedSign != 0 && agreedSign != sign)) exported = false;
        agreedSign = sign;
        const double tangentLengthSquared = static_cast<double>(tangent[0]) * tangent[0] +
            static_cast<double>(tangent[1]) * tangent[1] +
            static_cast<double>(tangent[2]) * tangent[2];
        if (tangentLengthSquared <= 1.0e-20) exported = false;
        if (vertex >= mesh.normals.size()) exported = false;
        else
        {
            const auto& n = mesh.normals[vertex];
            if (!std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z))
                throw std::runtime_error("A normal-mapped Vulkan triangle has a non-finite normal.");
            if (static_cast<double>(n.x) * n.x + static_cast<double>(n.y) * n.y +
                static_cast<double>(n.z) * n.z <= 1.0e-20) exported = false;
        }
    }
    // tf=0 is authoritative; never interpolate or majority-vote handedness.
    if (declared == 0 || !exported) return 0;
    return declared == 2 ? agreedSign : declared;
}
} // namespace VulkanNormalMaps
