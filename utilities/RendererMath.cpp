// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared CPU cage quality and animation bounds algorithms. These preserve renderer arithmetic and fallback thresholds while each viewer retains its resource/routing policies.

#include "RendererMath.h"
#include <algorithm>
#include <cmath>
#include <limits>

namespace sample_utilities
{
namespace renderer
{
bool isFiniteVec3(const Vec3& value)
{
    return std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z);
}

Vec3 transformPointCpu(
    const gltf::SkinningAsset::Mat4& matrix,
    const Vec3& point)
{
    const float x = matrix.m[0] * point.x + matrix.m[4] * point.y +
        matrix.m[8] * point.z + matrix.m[12];
    const float y = matrix.m[1] * point.x + matrix.m[5] * point.y +
        matrix.m[9] * point.z + matrix.m[13];
    const float z = matrix.m[2] * point.x + matrix.m[6] * point.y +
        matrix.m[10] * point.z + matrix.m[14];
    const float w = matrix.m[3] * point.x + matrix.m[7] * point.y +
        matrix.m[11] * point.z + matrix.m[15];
    if (std::fabs(w) > 1.0e-20f && std::fabs(w - 1.0f) > 1.0e-6f)
        return { x / w, y / w, z / w };
    return { x, y, z };
}

Vec3 skinCagePointCpu(
    const Vec3& restPoint,
    const std::vector<gltf::Influence>& influences,
    const std::vector<gltf::SkinningAsset::Mat4>& boneMatrices)
{
    Vec3 skinned = {};
    float usedWeight = 0.0f;
    for (const gltf::Influence& influence : influences)
    {
        if (influence.weight <= 0.0f || influence.boneID < 0 ||
            influence.boneID >= static_cast<int>(boneMatrices.size()))
        {
            continue;
        }
        skinned = skinned + transformPointCpu(
            boneMatrices[static_cast<std::size_t>(influence.boneID)],
            restPoint) * influence.weight;
        usedWeight += influence.weight;
    }
    // createGpuCageUpdateResources() inserts a bone-0 fallback item when a
    // cage vertex has no usable influences. Mirror that exact GPU behavior so
    // the conservative CPU quality candidate set cannot miss a GPU-selected tet.
    if (usedWeight > 1.0e-20f)
        return skinned / usedWeight;
    return boneMatrices.empty() ? restPoint : transformPointCpu(boneMatrices[0], restPoint);
}

Vec3 skinCagePointDqsCpu(
    const Vec3& restPoint,
    const std::vector<gltf::Influence>& influences,
    const std::vector<tet_cage_runtime_dqs::DualQuatd>& boneDqs,
    std::uint32_t referenceBone,
    float minimumDqRealNorm)
{
    const auto usable = [&](const gltf::Influence& influence)
    {
        return !(influence.weight <= 0.0f || influence.boneID < 0 ||
            static_cast<std::size_t>(influence.boneID) >= boneDqs.size());
    };
    if (std::none_of(influences.begin(), influences.end(), usable)) return restPoint;
    const auto blend = tet_cage_runtime_dqs::blendNormalizedContributions(
        boneDqs, referenceBone, static_cast<double>(minimumDqRealNorm),
        [&](auto&& emit)
        {
            for (const auto& influence : influences)
                if (usable(influence))
                    emit(static_cast<std::uint32_t>(influence.boneID),
                         static_cast<double>(influence.weight));
        });
    const auto skinned = tet_cage_runtime_dqs::transformPoint(
        blend, {restPoint.x, restPoint.y, restPoint.z});
    return {static_cast<float>(skinned.x), static_cast<float>(skinned.y),
            static_cast<float>(skinned.z)};
}

float signedTetDeterminant(const std::array<Vec3, 4>& vertices)
{
    return SampleMath::dot(
        vertices[1] - vertices[0],
        SampleMath::cross(vertices[2] - vertices[0], vertices[3] - vertices[0]));
}

float minimumTetAltitudeOverMaximumEdge(const std::array<Vec3, 4>& vertices)
{
    const float volume6 = std::fabs(signedTetDeterminant(vertices));
    if (!std::isfinite(volume6) || volume6 <= 1.0e-30f)
        return 0.0f;

    float maximumEdge = 0.0f;
    for (int a = 0; a < 4; ++a)
    {
        for (int b = a + 1; b < 4; ++b)
            maximumEdge = std::max(maximumEdge, SampleMath::length(vertices[b] - vertices[a]));
    }
    if (!std::isfinite(maximumEdge) || maximumEdge <= 1.0e-30f)
        return 0.0f;

    static constexpr int Faces[4][3] = {
        { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 }
    };
    float minimumAltitude = std::numeric_limits<float>::infinity();
    for (int face = 0; face < 4; ++face)
    {
        const Vec3& a = vertices[Faces[face][0]];
        const Vec3& b = vertices[Faces[face][1]];
        const Vec3& c = vertices[Faces[face][2]];
        const float doubledArea = SampleMath::length(SampleMath::cross(b - a, c - a));
        if (!std::isfinite(doubledArea) || doubledArea <= 1.0e-30f)
            return 0.0f;
        minimumAltitude = std::min(minimumAltitude, volume6 / doubledArea);
    }
    return minimumAltitude / maximumEdge;
}

float conservativeCpuQualityThreshold(float threshold, float minimumGuard)
{
    // The GPU repeats the exact user threshold. The CPU only builds a candidate
    // update set, so modestly expanding the threshold is safe and protects the
    // selective-update contract from CPU/GPU FMA and reduction-order differences.
    const float guarded = std::max(threshold, minimumGuard);
    const float expanded = guarded * 1.0001f;
    return std::nextafter(expanded, std::numeric_limits<float>::infinity());
}

bool requiresCpuTetQualityFallback(
    const std::array<Vec3, 4>& animatedTet,
    float signedRestDeterminant,
    float minimumVolumeRatio,
    float minimumShapeRatio)
{
    for (const Vec3& vertex : animatedTet)
    {
        if (!isFiniteVec3(vertex))
            return true;
    }

    if (!std::isfinite(signedRestDeterminant) ||
        std::fabs(signedRestDeterminant) <= 1.0e-30f)
    {
        return true;
    }

    const float animatedDeterminant = signedTetDeterminant(animatedTet);
    if (!std::isfinite(animatedDeterminant) ||
        animatedDeterminant * signedRestDeterminant <= 0.0f)
    {
        return true;
    }

    const float volumeRatio = std::fabs(animatedDeterminant) /
        std::fabs(signedRestDeterminant);
    if (!std::isfinite(volumeRatio) ||
        volumeRatio <= conservativeCpuQualityThreshold(minimumVolumeRatio, 1.0e-6f))
    {
        return true;
    }

    const float shapeRatio = minimumTetAltitudeOverMaximumEdge(animatedTet);
    return !std::isfinite(shapeRatio) ||
        shapeRatio <= conservativeCpuQualityThreshold(minimumShapeRatio, 1.0e-6f);
}

void includePoint(Bounds3& b, const Vec3& p)
{
    b.minp.x = std::min(b.minp.x, p.x);
    b.minp.y = std::min(b.minp.y, p.y);
    b.minp.z = std::min(b.minp.z, p.z);
    b.maxp.x = std::max(b.maxp.x, p.x);
    b.maxp.y = std::max(b.maxp.y, p.y);
    b.maxp.z = std::max(b.maxp.z, p.z);
    b.valid = true;
}

void includePoints(Bounds3& b, const std::vector<Vec3>& points)
{
    for (const Vec3& p : points) includePoint(b, p);
}

Vec3 boundsCenter(const Bounds3& b)
{
    return (b.minp + b.maxp) * 0.5f;
}

float boundsRadiusAround(const Bounds3& b, const Vec3& center)
{
    if (!b.valid) return 1.0f;
    const Vec3 corners[8] = {
        { b.minp.x, b.minp.y, b.minp.z }, { b.maxp.x, b.minp.y, b.minp.z },
        { b.minp.x, b.maxp.y, b.minp.z }, { b.maxp.x, b.maxp.y, b.minp.z },
        { b.minp.x, b.minp.y, b.maxp.z }, { b.maxp.x, b.minp.y, b.maxp.z },
        { b.minp.x, b.maxp.y, b.maxp.z }, { b.maxp.x, b.maxp.y, b.maxp.z }
    };
    float r = 0.0f;
    for (const Vec3& c : corners) r = std::max(r, SampleMath::length(c - center));
    return std::max(r, 0.1f);
}
}
}
