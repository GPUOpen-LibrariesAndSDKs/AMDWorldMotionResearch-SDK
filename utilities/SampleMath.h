// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Minimal POD-style vector and affine-matrix helpers shared by the portable
// loaders and renderer backends. Operations use explicit CPU conventions;
// API-specific shader and instance packing belongs at each upload boundary.

#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

namespace sample_utilities
{
namespace math
{
struct Vec3
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
inline Vec3 operator-(const Vec3& a, const Vec3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
inline Vec3 operator*(const Vec3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
inline Vec3 operator*(float s, const Vec3& a) { return a * s; }
inline Vec3 operator/(const Vec3& a, float s) { return { a.x / s, a.y / s, a.z / s }; }
inline float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(const Vec3& a, const Vec3& b)
{
    return { a.y * b.z - a.z * b.y,
             a.z * b.x - a.x * b.z,
             a.x * b.y - a.y * b.x };
}
inline float length(const Vec3& v) { return std::sqrt(dot(v, v)); }
inline Vec3 normalize(const Vec3& v)
{
    const float len = length(v);
    return len > 0.0f ? v / len : Vec3{};
}
inline Vec3 lerp(const Vec3& a, const Vec3& b, float t) { return a * (1.0f - t) + b * t; }

// Row-major 3x3 matrix used on the CPU to construct exact ray-tracing instance
// transforms described in the tetrahedral-cage paper:
//     pAnimated = A * inverse(M) * (pRest - v0Rest)
// where M is the affine reference tetrahedron basis and A is the animated basis.
struct Mat3
{
    float m[3][3] = {};
};

inline Mat3 makeBasisColumns(const Vec3& c0, const Vec3& c1, const Vec3& c2)
{
    Mat3 r;
    r.m[0][0] = c0.x; r.m[0][1] = c1.x; r.m[0][2] = c2.x;
    r.m[1][0] = c0.y; r.m[1][1] = c1.y; r.m[1][2] = c2.y;
    r.m[2][0] = c0.z; r.m[2][1] = c1.z; r.m[2][2] = c2.z;
    return r;
}

inline Mat3 multiply(const Mat3& a, const Mat3& b)
{
    Mat3 r;
    for (int y = 0; y < 3; ++y)
        for (int x = 0; x < 3; ++x)
            r.m[y][x] = a.m[y][0] * b.m[0][x] + a.m[y][1] * b.m[1][x] + a.m[y][2] * b.m[2][x];
    return r;
}

inline Vec3 transformVector(const Mat3& m, const Vec3& v)
{
    return {
        m.m[0][0] * v.x + m.m[0][1] * v.y + m.m[0][2] * v.z,
        m.m[1][0] * v.x + m.m[1][1] * v.y + m.m[1][2] * v.z,
        m.m[2][0] * v.x + m.m[2][1] * v.y + m.m[2][2] * v.z
    };
}

inline float determinant(const Mat3& a)
{
    return
        a.m[0][0] * (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) -
        a.m[0][1] * (a.m[1][0] * a.m[2][2] - a.m[1][2] * a.m[2][0]) +
        a.m[0][2] * (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]);
}

inline Mat3 inverse(const Mat3& a, const char* diagnostic)
{
    const float det = determinant(a);
    if (std::fabs(det) < 1.0e-12f)
        throw std::runtime_error(diagnostic);

    const float invDet = 1.0f / det;
    Mat3 r;
    r.m[0][0] =  (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) * invDet;
    r.m[0][1] = -(a.m[0][1] * a.m[2][2] - a.m[0][2] * a.m[2][1]) * invDet;
    r.m[0][2] =  (a.m[0][1] * a.m[1][2] - a.m[0][2] * a.m[1][1]) * invDet;

    r.m[1][0] = -(a.m[1][0] * a.m[2][2] - a.m[1][2] * a.m[2][0]) * invDet;
    r.m[1][1] =  (a.m[0][0] * a.m[2][2] - a.m[0][2] * a.m[2][0]) * invDet;
    r.m[1][2] = -(a.m[0][0] * a.m[1][2] - a.m[0][2] * a.m[1][0]) * invDet;

    r.m[2][0] =  (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]) * invDet;
    r.m[2][1] = -(a.m[0][0] * a.m[2][1] - a.m[0][1] * a.m[2][0]) * invDet;
    r.m[2][2] =  (a.m[0][0] * a.m[1][1] - a.m[0][1] * a.m[1][0]) * invDet;
    return r;
}

struct Affine3x4
{
    // Row-major D3D12_RAYTRACING_INSTANCE_DESC-compatible layout.
    float m[3][4] = {};
};

inline Affine3x4 makeTetInstanceTransform(
    const std::array<Vec3, 4>& referenceTet,
    const std::array<Vec3, 4>& animatedTet,
    const char* diagnostic)
{
    const Vec3 v0 = referenceTet[0];
    const Mat3 referenceBasis = makeBasisColumns(
        referenceTet[1] - v0,
        referenceTet[2] - v0,
        referenceTet[3] - v0);
    const Mat3 invReferenceBasis = inverse(referenceBasis, diagnostic);

    const Vec3 a0 = animatedTet[0];
    const Mat3 animatedBasis = makeBasisColumns(animatedTet[1] - a0, animatedTet[2] - a0, animatedTet[3] - a0);
    const Mat3 linear = multiply(animatedBasis, invReferenceBasis);

    // The micro-mesh BLAS vertices are stored as pReference - v0Reference. Therefore
    // the translation column is a0.  If the BLAS vertices were stored in
    // absolute reference coordinates instead, the correct translation would be
    // a0 - linear * v0Reference.
    Affine3x4 out;
    out.m[0][0] = linear.m[0][0]; out.m[0][1] = linear.m[0][1]; out.m[0][2] = linear.m[0][2]; out.m[0][3] = a0.x;
    out.m[1][0] = linear.m[1][0]; out.m[1][1] = linear.m[1][1]; out.m[1][2] = linear.m[1][2]; out.m[1][3] = a0.y;
    out.m[2][0] = linear.m[2][0]; out.m[2][1] = linear.m[2][1]; out.m[2][2] = linear.m[2][2]; out.m[2][3] = a0.z;
    return out;
}
} // namespace math
} // namespace sample_utilities
