// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once
#include "../../utilities/SampleMath.h"

// Sample adapters retain each renderer's original degenerate-tet diagnostic.
namespace SampleMath
{
using namespace sample_utilities::math;
inline Mat3 inverse(const Mat3& a)
{
    return sample_utilities::math::inverse(a, "Degenerate rest tetrahedron; cannot build a ray-tracing instance transform.");
}
inline Affine3x4 makeTetInstanceTransform(
    const std::array<Vec3, 4>& referenceTet,
    const std::array<Vec3, 4>& animatedTet)
{
    return sample_utilities::math::makeTetInstanceTransform(referenceTet, animatedTet,
        "Degenerate rest tetrahedron; cannot build a ray-tracing instance transform.");
}
} // namespace SampleMath
