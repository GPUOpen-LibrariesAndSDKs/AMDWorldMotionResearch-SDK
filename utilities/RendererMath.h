// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable CPU quality, point skinning and animation bounds used by the skinned and hybrid DXR viewers; these helpers allocate no renderer resources.

#pragma once
#include "GltfData.h"
#include "TetCageRuntimeDqs.h"

namespace sample_utilities
{
namespace renderer
{
namespace SampleMath = sample_utilities::math;
using SampleMath::Vec3;
struct Bounds3
{
    Vec3 minp = { std::numeric_limits<float>::max(), std::numeric_limits<float>::max(), std::numeric_limits<float>::max() };
    Vec3 maxp = { -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max(), -std::numeric_limits<float>::max() };
    bool valid = false;
};
bool isFiniteVec3(const Vec3& value);
Vec3 transformPointCpu(
    const gltf::SkinningAsset::Mat4& matrix,
    const Vec3& point);
Vec3 skinCagePointCpu(
    const Vec3& restPoint,
    const std::vector<gltf::Influence>& influences,
    const std::vector<gltf::SkinningAsset::Mat4>& boneMatrices);
// Filter unusable sample entries and accumulate DQS directly; empty rows are static.
Vec3 skinCagePointDqsCpu(
    const Vec3& restPoint,
    const std::vector<gltf::Influence>& influences,
    const std::vector<tet_cage_runtime_dqs::DualQuatd>& boneDqs,
    std::uint32_t referenceBone,
    float minimumDqRealNorm);
float signedTetDeterminant(const std::array<Vec3, 4>& vertices);
float minimumTetAltitudeOverMaximumEdge(const std::array<Vec3, 4>& vertices);
float conservativeCpuQualityThreshold(float threshold, float minimumGuard);
bool requiresCpuTetQualityFallback(
    const std::array<Vec3, 4>& animatedTet,
    float signedRestDeterminant,
    float minimumVolumeRatio,
    float minimumShapeRatio);
void includePoint(Bounds3& b, const Vec3& p);
void includePoints(Bounds3& b, const std::vector<Vec3>& points);
Vec3 boundsCenter(const Bounds3& b);
float boundsRadiusAround(const Bounds3& b, const Vec3& center);
}
}
