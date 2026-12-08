// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable rigid/uniform-scale conversion and dual-quaternion point evaluation
// shared by the active sample runtime paths.

#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace tet_cage_runtime_dqs
{

struct Vec3d
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Quatd
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

struct DualQuatd
{
    Quatd real{};
    Quatd dual{0.0, 0.0, 0.0, 0.0};
    double uniformScale = 1.0;
};

struct RigidTransformd
{
    // Row-major 3x3 rotation. Translation is supplied separately so the
    // caller's 4x4 row/column convention cannot be misinterpreted here.
    std::array<double, 9> rotation{
        1.0, 0.0, 0.0,
        0.0, 1.0, 0.0,
        0.0, 0.0, 1.0};
    Vec3d translation{};
};

struct ConversionOptions
{
    double rigidityTolerance = 1.0e-3;
    bool rejectNonRigidMatrices = true;
    bool preserveUniformScale = false;
};

struct ConversionResult
{
    bool ok = false;
    DualQuatd value{};
    std::string diagnostic{};
};

inline bool finite(double value) noexcept
{
    return std::isfinite(value) != 0;
}

inline double dot(const Vec3d& a, const Vec3d& b) noexcept
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3d cross(const Vec3d& a, const Vec3d& b) noexcept
{
    return Vec3d{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x};
}

inline double length(const Vec3d& value) noexcept
{
    return std::sqrt(dot(value, value));
}

inline double quatDot(const Quatd& a, const Quatd& b) noexcept
{
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

inline Quatd quatScale(const Quatd& q, double scale) noexcept
{
    return Quatd{q.x * scale, q.y * scale, q.z * scale, q.w * scale};
}

inline Quatd quatAdd(const Quatd& a, const Quatd& b) noexcept
{
    return Quatd{a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w};
}

inline Quatd quatSubtract(const Quatd& a, const Quatd& b) noexcept
{
    return Quatd{a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w};
}

inline Quatd quatConjugate(const Quatd& q) noexcept
{
    return Quatd{-q.x, -q.y, -q.z, q.w};
}

inline Quatd quatMultiply(const Quatd& a, const Quatd& b) noexcept
{
    return Quatd{
        a.w * b.x + b.w * a.x + a.y * b.z - a.z * b.y,
        a.w * b.y + b.w * a.y + a.z * b.x - a.x * b.z,
        a.w * b.z + b.w * a.z + a.x * b.y - a.y * b.x,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z};
}

inline bool normalizeQuaternion(Quatd& q, double minimumNorm = 1.0e-30) noexcept
{
    const double normSquared = quatDot(q, q);
    if (!finite(normSquared) || normSquared < minimumNorm * minimumNorm)
    {
        return false;
    }
    const double inverseNorm = 1.0 / std::sqrt(normSquared);
    q = quatScale(q, inverseNorm);
    return finite(q.x) && finite(q.y) && finite(q.z) && finite(q.w);
}

inline double determinant3x3(const std::array<double, 9>& m) noexcept
{
    return m[0] * (m[4] * m[8] - m[5] * m[7])
         - m[1] * (m[3] * m[8] - m[5] * m[6])
         + m[2] * (m[3] * m[7] - m[4] * m[6]);
}

inline ConversionResult rigidTransformToDualQuaternion(
    const RigidTransformd& transform,
    const ConversionOptions& options = {})
{
    ConversionResult result{};
    auto m = transform.rotation;
    for (double value : m)
    {
        if (!finite(value))
        {
            result.diagnostic = "rotation contains a non-finite value";
            return result;
        }
    }
    if (!finite(transform.translation.x) ||
        !finite(transform.translation.y) ||
        !finite(transform.translation.z))
    {
        result.diagnostic = "translation contains a non-finite value";
        return result;
    }

    double uniformScale = 1.0;
    if (options.preserveUniformScale)
    {
        uniformScale = std::cbrt(determinant3x3(m));
        if (!finite(uniformScale) || uniformScale <= 1.0e-12)
        {
            result.diagnostic = "DQS requires positive finite uniform scale";
            return result;
        }
        for (double& value : m) value /= uniformScale;
    }
    const Vec3d row0{m[0], m[1], m[2]};
    const Vec3d row1{m[3], m[4], m[5]};
    const Vec3d row2{m[6], m[7], m[8]};
    const double maximumBasisError = std::max({
        std::abs(length(row0) - 1.0),
        std::abs(length(row1) - 1.0),
        std::abs(length(row2) - 1.0),
        std::abs(dot(row0, row1)),
        std::abs(dot(row0, row2)),
        std::abs(dot(row1, row2))});
    const double determinantError =
        std::abs(determinant3x3(m) - 1.0);
    if ((options.rejectNonRigidMatrices || options.preserveUniformScale) &&
        (maximumBasisError > options.rigidityTolerance ||
         determinantError > 3.0 * options.rigidityTolerance))
    {
        result.diagnostic = "bone transform is not a proper rigid transform";
        return result;
    }

    // Stable matrix-to-quaternion conversion. Matrix entries are row-major;
    // quaternion storage and multiplication use (x,y,z,w).
    Quatd q{};
    const double trace = m[0] + m[4] + m[8];
    if (trace > 0.0)
    {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (m[7] - m[5]) / s;
        q.y = (m[2] - m[6]) / s;
        q.z = (m[3] - m[1]) / s;
    }
    else if (m[0] > m[4] && m[0] > m[8])
    {
        const double s = std::sqrt(1.0 + m[0] - m[4] - m[8]) * 2.0;
        q.w = (m[7] - m[5]) / s;
        q.x = 0.25 * s;
        q.y = (m[1] + m[3]) / s;
        q.z = (m[2] + m[6]) / s;
    }
    else if (m[4] > m[8])
    {
        const double s = std::sqrt(1.0 + m[4] - m[0] - m[8]) * 2.0;
        q.w = (m[2] - m[6]) / s;
        q.x = (m[1] + m[3]) / s;
        q.y = 0.25 * s;
        q.z = (m[5] + m[7]) / s;
    }
    else
    {
        const double s = std::sqrt(1.0 + m[8] - m[0] - m[4]) * 2.0;
        q.w = (m[3] - m[1]) / s;
        q.x = (m[2] + m[6]) / s;
        q.y = (m[5] + m[7]) / s;
        q.z = 0.25 * s;
    }
    if (!normalizeQuaternion(q))
    {
        result.diagnostic = "rotation could not be converted to a unit quaternion";
        return result;
    }

    const Quatd translationQuaternion{
        transform.translation.x,
        transform.translation.y,
        transform.translation.z,
        0.0};
    const Quatd dual = quatScale(quatMultiply(translationQuaternion, q), 0.5);
    result.ok = true;
    result.value = DualQuatd{q, dual, uniformScale};
    return result;
}

inline Quatd blendRealForValidation(
    const std::vector<DualQuatd>& boneDqs,
    const std::vector<std::uint32_t>& boneIndices,
    const std::vector<double>& weights,
    std::uint32_t referenceBone)
{
    if (boneIndices.size() != weights.size())
    {
        throw std::invalid_argument("bone-index and weight arrays have different sizes");
    }
    if (referenceBone >= boneDqs.size())
    {
        throw std::out_of_range("DQS reference bone is out of range");
    }
    const Quatd reference = boneDqs[referenceBone].real;
    Quatd accumulated{0.0, 0.0, 0.0, 0.0};
    for (std::size_t i = 0; i < boneIndices.size(); ++i)
    {
        if (boneIndices[i] >= boneDqs.size())
        {
            throw std::out_of_range("DQS influence bone is out of range");
        }
        const Quatd candidate = boneDqs[boneIndices[i]].real;
        const double sign = quatDot(candidate, reference) < 0.0 ? -1.0 : 1.0;
        accumulated = quatAdd(accumulated, quatScale(candidate, weights[i] * sign));
    }
    return accumulated;
}

inline double normalizedRealBlendMagnitude(
    const std::vector<DualQuatd>& boneDqs,
    const std::vector<std::uint32_t>& boneIndices,
    const std::vector<double>& weights,
    std::uint32_t referenceBone)
{
    double absoluteWeightSum = 0.0;
    for (double weight : weights)
    {
        absoluteWeightSum += std::abs(weight);
    }
    if (!finite(absoluteWeightSum) || absoluteWeightSum <= 0.0)
    {
        return 0.0;
    }
    const Quatd blended = blendRealForValidation(
        boneDqs, boneIndices, weights, referenceBone);
    return std::sqrt(quatDot(blended, blended)) / absoluteWeightSum;
}

// Strict CPU mirror of TetCageUpdate.hlsl. The reference bone is an asset
// property, not recomputed from optimized weights at runtime.
// Shared blend core consumes contributions without constructing index/weight arrays.
template<class ForEachContribution>
inline DualQuatd blendNormalizedContributions(
    const std::vector<DualQuatd>& boneDqs,
    std::uint32_t referenceBone,
    double minimumNormalizedRealNorm,
    ForEachContribution&& forEachContribution,
    double* normalizedRealNorm = nullptr)
{
    if (referenceBone >= boneDqs.size())
        throw std::out_of_range("DQS reference bone is out of range");

    const Quatd reference = boneDqs[referenceBone].real;
    Quatd real{0.0, 0.0, 0.0, 0.0};
    Quatd dual{0.0, 0.0, 0.0, 0.0};
    double positiveWeightSum = 0.0;
    double scaleSum = 0.0;
    forEachContribution([&](std::uint32_t bone, double weight)
    {
        if (bone >= boneDqs.size())
            throw std::out_of_range("DQS influence bone is out of range");
        if (!finite(weight) || weight < 0.0)
            throw std::invalid_argument(
                "DQS influence weights must be finite and non-negative");
        const DualQuatd& candidate = boneDqs[bone];
        const double sign = quatDot(candidate.real, reference) < 0.0
            ? -1.0 : 1.0;
        real = quatAdd(real, quatScale(candidate.real, weight * sign));
        dual = quatAdd(dual, quatScale(candidate.dual, weight * sign));
        positiveWeightSum += weight;
        if (!finite(candidate.uniformScale) || candidate.uniformScale <= 0.0)
            throw std::invalid_argument("DQS uniform scale must be positive and finite");
        scaleSum += weight * candidate.uniformScale;
    });
    if (!finite(positiveWeightSum) || positiveWeightSum <= 1.0e-20)
        throw std::runtime_error("DQS influence weights have no usable mass");

    const double realNorm = std::sqrt(quatDot(real, real));
    const double relativeNorm = realNorm / positiveWeightSum;
    if (normalizedRealNorm)
        *normalizedRealNorm = relativeNorm;
    if (!finite(relativeNorm) ||
        relativeNorm < std::max(minimumNormalizedRealNorm, 1.0e-8))
    {
        throw std::runtime_error(
            "DQS hemisphere-aligned real blend is too close to cancellation");
    }

    real = quatScale(real, 1.0 / realNorm);
    dual = quatScale(dual, 1.0 / realNorm);
    dual = quatSubtract(dual, quatScale(real, quatDot(real, dual)));
    if (!finite(real.x) || !finite(real.y) || !finite(real.z) ||
        !finite(real.w) || !finite(dual.x) || !finite(dual.y) ||
        !finite(dual.z) || !finite(dual.w))
    {
        throw std::runtime_error("DQS normalization produced a non-finite value");
    }
    return DualQuatd{real, dual, scaleSum / positiveWeightSum};
}

inline DualQuatd blendNormalized(
    const std::vector<DualQuatd>& boneDqs,
    const std::vector<std::uint32_t>& boneIndices,
    const std::vector<double>& weights,
    std::uint32_t referenceBone,
    double minimumNormalizedRealNorm,
    double* normalizedRealNorm = nullptr)
{
    if (boneIndices.size() != weights.size() || boneIndices.empty())
        throw std::invalid_argument(
            "DQS bone-index and weight arrays must be non-empty and equal-sized");
    return blendNormalizedContributions(boneDqs, referenceBone,
        minimumNormalizedRealNorm, [&](auto&& emit)
        {
            for (std::size_t i = 0; i < boneIndices.size(); ++i)
                emit(boneIndices[i], weights[i]);
        }, normalizedRealNorm);
}

inline Vec3d transformPoint(
    const DualQuatd& normalizedDualQuaternion,
    const Vec3d& point) noexcept
{
    const double scale = normalizedDualQuaternion.uniformScale;
    const Quatd pointQuaternion{point.x * scale, point.y * scale, point.z * scale, 0.0};
    const Quatd rotated = quatMultiply(
        quatMultiply(normalizedDualQuaternion.real, pointQuaternion),
        quatConjugate(normalizedDualQuaternion.real));
    const Quatd translation = quatScale(
        quatMultiply(
            normalizedDualQuaternion.dual,
            quatConjugate(normalizedDualQuaternion.real)),
        2.0);
    return Vec3d{
        rotated.x + translation.x,
        rotated.y + translation.y,
        rotated.z + translation.z};
}

inline Vec3d skinPoint(
    const Vec3d& point,
    const std::vector<DualQuatd>& boneDqs,
    const std::vector<std::uint32_t>& boneIndices,
    const std::vector<double>& weights,
    std::uint32_t referenceBone,
    double minimumNormalizedRealNorm)
{
    // SkeletonAdaptive preserves explicit unweighted islands as static rows.
    // Validate every supplied entry before treating zero mass as identity.
    if (boneIndices.size() != weights.size())
        throw std::invalid_argument("DQS bone-index and weight arrays must match");
    double mass = 0.0;
    for (std::size_t i = 0; i < weights.size(); ++i)
    {
        if (!finite(weights[i]) || weights[i] < 0.0 || boneIndices[i] >= boneDqs.size())
            throw std::invalid_argument("DQS static/weighted row has invalid influences");
        mass += weights[i];
    }
    if (mass == 0.0) return point;
    return transformPoint(
        blendNormalized(
            boneDqs,
            boneIndices,
            weights,
            referenceBone,
            minimumNormalizedRealNorm),
        point);
}

} // namespace tet_cage_runtime_dqs
