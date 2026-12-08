// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable camera math shared by both Vulkan viewers and their regression test.
#pragma once

#include "MathUtil.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

class VulkanSampleCamera
{
public:
    struct Movement
    {
        bool forward = false, backward = false, left = false, right = false;
        bool down = false, up = false, fast = false;
    };

    void frame(const std::vector<SampleMath::Vec3>& vertices)
    {
        if (vertices.empty())
            throw std::runtime_error("Cannot frame an empty Vulkan tet-cage scene.");
        SampleMath::Vec3 minimum = vertices.front(), maximum = minimum;
        for (const auto& point : vertices)
        {
            if (!finite(point))
                throw std::runtime_error("Cannot frame non-finite Vulkan cage vertices.");
            minimum.x = std::min(minimum.x, point.x);
            minimum.y = std::min(minimum.y, point.y);
            minimum.z = std::min(minimum.z, point.z);
            maximum.x = std::max(maximum.x, point.x);
            maximum.y = std::max(maximum.y, point.y);
            maximum.z = std::max(maximum.z, point.z);
        }
        const auto center = minimum * 0.5f + maximum * 0.5f;
        const float radius = std::max(0.5f * SampleMath::length(maximum - minimum), 1.0e-3f);
        m_homePosition = center + SampleMath::Vec3{1.55f, 1.05f, 2.35f} * radius;
        if (!std::isfinite(radius) || !finite(m_homePosition))
            throw std::runtime_error("Vulkan cage bounds exceed camera numeric range.");
        const auto direction = SampleMath::normalize(center - m_homePosition);
        m_homeYaw = std::atan2(direction.x, -direction.z);
        m_homePitch = std::asin(std::clamp(direction.y, -1.0f, 1.0f));
        m_speed = radius * 1.5f;
        reset();
    }

    void reset() noexcept
    {
        m_position = m_homePosition;
        m_yaw = m_homeYaw;
        m_pitch = m_homePitch;
        ++m_revision;
    }

    void look(float horizontalPixels, float verticalPixels) noexcept
    {
        if (!std::isfinite(horizontalPixels) || !std::isfinite(verticalPixels) ||
            (horizontalPixels == 0.0f && verticalPixels == 0.0f)) return;
        constexpr float Sensitivity = 0.003f;
        constexpr float PitchLimit = Pi * 0.5f - 0.01f;
        m_yaw = std::remainder(m_yaw + horizontalPixels * Sensitivity, 2.0f * Pi);
        m_pitch = std::clamp(m_pitch - verticalPixels * Sensitivity, -PitchLimit, PitchLimit);
        ++m_revision;
    }

    void move(float elapsedSeconds, const Movement& input) noexcept
    {
        if (!std::isfinite(elapsedSeconds) || elapsedSeconds <= 0.0f) return;
        const auto direction = forward() * static_cast<float>(int(input.forward) - int(input.backward)) +
            right() * static_cast<float>(int(input.right) - int(input.left)) +
            SampleMath::Vec3{0.0f, 1.0f, 0.0f} * static_cast<float>(int(input.up) - int(input.down));
        if (SampleMath::length(direction) < 1.0e-6f) return;
        // Bound stalled-frame movement and normalize diagonals, including Q/E.
        const auto position = m_position + SampleMath::normalize(direction) *
            (m_speed * std::min(elapsedSeconds, 0.1f) * (input.fast ? 4.0f : 1.0f));
        if (!finite(position)) return;
        m_position = position;
        ++m_revision;
    }

    SampleMath::Vec3 position() const noexcept { return m_position; }
    SampleMath::Vec3 forward() const noexcept
    {
        const float cosine = std::cos(m_pitch);
        return {std::sin(m_yaw) * cosine, std::sin(m_pitch), -std::cos(m_yaw) * cosine};
    }
    SampleMath::Vec3 right() const noexcept { return {std::cos(m_yaw), 0.0f, std::sin(m_yaw)}; }
    SampleMath::Vec3 up() const noexcept { return SampleMath::cross(right(), forward()); }
    std::uint64_t revision() const noexcept { return m_revision; }

    // Preserve the shaders' four vec4 push-constant ABI and 50-degree vertical FOV.
    void writePushConstants(float aspect, float (&rows)[16]) const noexcept
    {
        if (!std::isfinite(aspect) || aspect <= 0.0f) aspect = 1.0f;
        const float tangent = std::tan(25.0f * Pi / 180.0f);
        const SampleMath::Vec3 basis[] = {position(), forward(), right() * (tangent * aspect), up() * tangent};
        for (unsigned row = 0; row < 4; ++row)
        {
            rows[row * 4] = basis[row].x;
            rows[row * 4 + 1] = basis[row].y;
            rows[row * 4 + 2] = basis[row].z;
            rows[row * 4 + 3] = 0.0f;
        }
    }

private:
    static constexpr float Pi = 3.14159265358979323846f;
    static bool finite(const SampleMath::Vec3& point) noexcept
    {
        return std::isfinite(point.x) && std::isfinite(point.y) && std::isfinite(point.z);
    }
    SampleMath::Vec3 m_position{}, m_homePosition{};
    float m_yaw = 0.0f, m_pitch = 0.0f, m_homeYaw = 0.0f, m_homePitch = 0.0f;
    float m_speed = 1.0f;
    std::uint64_t m_revision = 0;
};
