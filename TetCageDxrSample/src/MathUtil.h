// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Minimal math helpers for the DXR sample. The types are deliberately simple
// POD-style float vectors/matrices used for cage transforms, camera basis vectors,
// normal generation, and scene bounds. Matrix helpers are row-major on the CPU
// unless a specific D3D12/DXR structure requires another packing convention.
// -----------------------------------------------------------------------------

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace tetdxr
{
    struct Float3
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct Float4
    {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
        float w = 1.0f;
    };

    struct Matrix3x3
    {
        // Row-major 3x3 matrix. The rest-tet basis M is stored with columns
        // (v1-v0), (v2-v0), and (v3-v0), but represented here row-major for
        // straightforward DirectX-style matrix multiplication.
        float m[3][3] = {};
    };

    struct Matrix3x4
    {
        // Row-major affine matrix used directly for D3D12_RAYTRACING_INSTANCE_DESC::Transform
        // and for D3D12_RAYTRACING_GEOMETRY_TRIANGLES_DESC::Transform3x4.
        float m[3][4] = {};
    };

    struct Bounds3
    {
        Float3 min;
        Float3 max;
        bool valid = false;
    };

    inline Float3 operator+(const Float3& a, const Float3& b) { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
    inline Float3 operator-(const Float3& a, const Float3& b) { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
    inline Float3 operator*(const Float3& a, float s) { return { a.x * s, a.y * s, a.z * s }; }
    inline Float3 operator/(const Float3& a, float s) { return { a.x / s, a.y / s, a.z / s }; }

    inline float dot(const Float3& a, const Float3& b)
    {
        return a.x * b.x + a.y * b.y + a.z * b.z;
    }

    inline Float3 cross(const Float3& a, const Float3& b)
    {
        return {
            a.y * b.z - a.z * b.y,
            a.z * b.x - a.x * b.z,
            a.x * b.y - a.y * b.x
        };
    }

    inline float length(const Float3& a)
    {
        return std::sqrt(dot(a, a));
    }

    inline Float3 normalizeOr(const Float3& a, const Float3& fallback)
    {
        const float len = length(a);
        return len > 1.0e-20f ? a / len : fallback;
    }

    inline void expand(Bounds3& b, const Float3& p)
    {
        if (!b.valid)
        {
            b.min = p;
            b.max = p;
            b.valid = true;
            return;
        }
        b.min.x = std::min(b.min.x, p.x);
        b.min.y = std::min(b.min.y, p.y);
        b.min.z = std::min(b.min.z, p.z);
        b.max.x = std::max(b.max.x, p.x);
        b.max.y = std::max(b.max.y, p.y);
        b.max.z = std::max(b.max.z, p.z);
    }

    inline Float3 center(const Bounds3& b)
    {
        return (b.min + b.max) * 0.5f;
    }

    inline float diagonalLength(const Bounds3& b)
    {
        return length(b.max - b.min);
    }

    inline Matrix3x3 makeRestBasis(const Float3& v0, const Float3& v1, const Float3& v2, const Float3& v3)
    {
        const Float3 c0 = v1 - v0;
        const Float3 c1 = v2 - v0;
        const Float3 c2 = v3 - v0;

        Matrix3x3 m;
        m.m[0][0] = c0.x; m.m[0][1] = c1.x; m.m[0][2] = c2.x;
        m.m[1][0] = c0.y; m.m[1][1] = c1.y; m.m[1][2] = c2.y;
        m.m[2][0] = c0.z; m.m[2][1] = c1.z; m.m[2][2] = c2.z;
        return m;
    }

    inline float determinant(const Matrix3x3& m)
    {
        return
            m.m[0][0] * (m.m[1][1] * m.m[2][2] - m.m[1][2] * m.m[2][1]) -
            m.m[0][1] * (m.m[1][0] * m.m[2][2] - m.m[1][2] * m.m[2][0]) +
            m.m[0][2] * (m.m[1][0] * m.m[2][1] - m.m[1][1] * m.m[2][0]);
    }

    inline bool invert(const Matrix3x3& a, Matrix3x3& invOut)
    {
        const float det = determinant(a);
        if (std::fabs(det) < 1.0e-20f)
        {
            return false;
        }

        const float invDet = 1.0f / det;
        Matrix3x3 r;
        r.m[0][0] =  (a.m[1][1] * a.m[2][2] - a.m[1][2] * a.m[2][1]) * invDet;
        r.m[0][1] = -(a.m[0][1] * a.m[2][2] - a.m[0][2] * a.m[2][1]) * invDet;
        r.m[0][2] =  (a.m[0][1] * a.m[1][2] - a.m[0][2] * a.m[1][1]) * invDet;
        r.m[1][0] = -(a.m[1][0] * a.m[2][2] - a.m[1][2] * a.m[2][0]) * invDet;
        r.m[1][1] =  (a.m[0][0] * a.m[2][2] - a.m[0][2] * a.m[2][0]) * invDet;
        r.m[1][2] = -(a.m[0][0] * a.m[1][2] - a.m[0][2] * a.m[1][0]) * invDet;
        r.m[2][0] =  (a.m[1][0] * a.m[2][1] - a.m[1][1] * a.m[2][0]) * invDet;
        r.m[2][1] = -(a.m[0][0] * a.m[2][1] - a.m[0][1] * a.m[2][0]) * invDet;
        r.m[2][2] =  (a.m[0][0] * a.m[1][1] - a.m[0][1] * a.m[1][0]) * invDet;
        invOut = r;
        return true;
    }

    inline Matrix3x4 multiplyAnimatedBasisByRestInverse(
        const Float3& a0,
        const Float3& a1,
        const Float3& a2,
        const Float3& a3,
        const Matrix3x3& restInverse)
    {
        // This implements the paper's instance-transform variant.
        // The static BLAS stores local positions x = p - rest_v0. M^-1 converts x
        // to coordinates in the rest tetrahedron basis. A maps those coordinates
        // to the current animated tetrahedron.
        const Float3 e0 = a1 - a0;
        const Float3 e1 = a2 - a0;
        const Float3 e2 = a3 - a0;

        const float A[3][3] = {
            { e0.x, e1.x, e2.x },
            { e0.y, e1.y, e2.y },
            { e0.z, e1.z, e2.z }
        };

        Matrix3x4 out;
        for (int r = 0; r < 3; ++r)
        {
            for (int c = 0; c < 3; ++c)
            {
                out.m[r][c] = A[r][0] * restInverse.m[0][c] +
                              A[r][1] * restInverse.m[1][c] +
                              A[r][2] * restInverse.m[2][c];
            }
        }
        out.m[0][3] = a0.x;
        out.m[1][3] = a0.y;
        out.m[2][3] = a0.z;
        return out;
    }

    inline Matrix3x4 translationMatrix(const Float3& t)
    {
        Matrix3x4 m;
        m.m[0][0] = 1.0f; m.m[0][1] = 0.0f; m.m[0][2] = 0.0f; m.m[0][3] = t.x;
        m.m[1][0] = 0.0f; m.m[1][1] = 1.0f; m.m[1][2] = 0.0f; m.m[1][3] = t.y;
        m.m[2][0] = 0.0f; m.m[2][1] = 0.0f; m.m[2][2] = 1.0f; m.m[2][3] = t.z;
        return m;
    }

    inline Float4 colorFromIndex(uint32_t index)
    {
        // Deterministic low-discrepancy-ish color hash for per-tet visualization.
        uint32_t x = index * 1664525u + 1013904223u;
        auto channel = [&x]() -> float {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            return 0.25f + 0.75f * static_cast<float>(x & 0xFFu) / 255.0f;
        };
        return { channel(), channel(), channel(), 1.0f };
    }
}
