// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Implements an interactive free-fly camera for inspecting animated tet-cage
// scenes. The camera is deliberately independent of animation playback so users
// can pause the cage sequence and continue navigating. Movement is scaled from
// the scene bounds so the default controls remain usable for differently sized
// TetCageBuilder outputs.
// -----------------------------------------------------------------------------
#include "CameraController.h"

#include <algorithm>
#include <cmath>

namespace tetdxr
{
namespace
{
    constexpr float kPi = 3.14159265358979323846f;

    float clampPitch(float value)
    {
        const float limit = 89.0f * kPi / 180.0f;
        return std::clamp(value, -limit, limit);
    }

    Float3 addScaled(Float3 p, const Float3& direction, float scale)
    {
        p.x += direction.x * scale;
        p.y += direction.y * scale;
        p.z += direction.z * scale;
        return p;
    }
}

void CameraController::resetToBounds(const Bounds3& bounds, int width, int height)
{
    m_sceneBounds = bounds;
    m_width = std::max(width, 1);
    m_height = std::max(height, 1);

    const Float3 c = bounds.valid ? center(bounds) : Float3{ 0.0f, 0.0f, 0.0f };
    const float diag = sceneScale();

    // Match the original fixed camera position so existing scenes open with a
    // familiar view, then derive yaw/pitch from the center-looking direction.
    m_eye = c + Float3{ 0.45f * diag, 0.35f * diag, -1.35f * diag };
    setOrientationFromForward(normalizeOr(c - m_eye, { 0.0f, 0.0f, 1.0f }));

    m_forwardKey = m_backwardKey = m_leftKey = m_rightKey = false;
    m_upKey = m_downKey = m_fastKey = false;
    m_lookLeftKey = m_lookRightKey = m_lookUpKey = m_lookDownKey = false;
    m_mouseLook = false;
}

void CameraController::resize(int width, int height)
{
    m_width = std::max(width, 1);
    m_height = std::max(height, 1);
}

void CameraController::update(float deltaSeconds)
{
    const float dt = std::clamp(deltaSeconds, 0.0f, 0.1f);

    float yawDelta = 0.0f;
    float pitchDelta = 0.0f;
    if (m_lookLeftKey)  yawDelta -= m_keyboardLookSpeed * dt;
    if (m_lookRightKey) yawDelta += m_keyboardLookSpeed * dt;
    if (m_lookUpKey)    pitchDelta += m_keyboardLookSpeed * dt;
    if (m_lookDownKey)  pitchDelta -= m_keyboardLookSpeed * dt;
    if (yawDelta != 0.0f || pitchDelta != 0.0f)
    {
        m_yaw += yawDelta;
        m_pitch = clampPitch(m_pitch + pitchDelta);
        updateBasis();
    }

    Float3 move = { 0.0f, 0.0f, 0.0f };
    if (m_forwardKey)  move = move + m_forward;
    if (m_backwardKey) move = move - m_forward;
    if (m_leftKey)     move = move - m_right;
    if (m_rightKey)    move = move + m_right;
    if (m_upKey)       move = move + Float3{ 0.0f, 1.0f, 0.0f };
    if (m_downKey)     move = move - Float3{ 0.0f, 1.0f, 0.0f };

    const float moveLen = length(move);
    if (moveLen > 1.0e-8f)
    {
        const float speed = sceneScale() * m_moveSpeedScale * (m_fastKey ? m_fastMultiplier : 1.0f);
        m_eye = m_eye + (move / moveLen) * (speed * dt);
    }
}

bool CameraController::onKeyDown(WPARAM key)
{
    switch (key)
    {
    case 'W': m_forwardKey = true; return true;
    case 'S': m_backwardKey = true; return true;
    case 'A': m_leftKey = true; return true;
    case 'D': m_rightKey = true; return true;
    case 'E': m_upKey = true; return true;
    case 'Q': m_downKey = true; return true;
    case VK_SHIFT: m_fastKey = true; return true;
    case VK_LEFT: m_lookLeftKey = true; return true;
    case VK_RIGHT: m_lookRightKey = true; return true;
    case VK_UP: m_lookUpKey = true; return true;
    case VK_DOWN: m_lookDownKey = true; return true;
    case 'R': resetToBounds(m_sceneBounds, m_width, m_height); return true;
    default: return false;
    }
}

bool CameraController::onKeyUp(WPARAM key)
{
    switch (key)
    {
    case 'W': m_forwardKey = false; return true;
    case 'S': m_backwardKey = false; return true;
    case 'A': m_leftKey = false; return true;
    case 'D': m_rightKey = false; return true;
    case 'E': m_upKey = false; return true;
    case 'Q': m_downKey = false; return true;
    case VK_SHIFT: m_fastKey = false; return true;
    case VK_LEFT: m_lookLeftKey = false; return true;
    case VK_RIGHT: m_lookRightKey = false; return true;
    case VK_UP: m_lookUpKey = false; return true;
    case VK_DOWN: m_lookDownKey = false; return true;
    default: return false;
    }
}

bool CameraController::onMouseButtonDown(int x, int y)
{
    m_mouseLook = true;
    m_lastMouseX = x;
    m_lastMouseY = y;
    return true;
}

bool CameraController::onMouseButtonUp()
{
    m_mouseLook = false;
    return true;
}

bool CameraController::onMouseMove(int x, int y)
{
    if (!m_mouseLook)
    {
        return false;
    }

    const int dx = x - m_lastMouseX;
    const int dy = y - m_lastMouseY;
    m_lastMouseX = x;
    m_lastMouseY = y;

    m_yaw += static_cast<float>(dx) * m_mouseSensitivity;
    m_pitch = clampPitch(m_pitch - static_cast<float>(dy) * m_mouseSensitivity);
    updateBasis();
    return true;
}

bool CameraController::onMouseWheel(short wheelDelta)
{
    const float notches = static_cast<float>(wheelDelta) / static_cast<float>(WHEEL_DELTA);
    m_eye = addScaled(m_eye, m_forward, notches * sceneScale() * 0.12f);
    return true;
}

CameraView CameraController::view() const
{
    CameraView v;
    v.eye = m_eye;
    v.right = m_right;
    v.up = m_up;
    v.forward = m_forward;
    v.aspect = static_cast<float>(std::max(m_width, 1)) / static_cast<float>(std::max(m_height, 1));
    v.tanHalfFovY = std::tan(m_fovYDegrees * 0.5f * kPi / 180.0f);
    return v;
}

void CameraController::updateBasis()
{
    const float cp = std::cos(m_pitch);
    m_forward = normalizeOr(
        Float3{ std::sin(m_yaw) * cp, std::sin(m_pitch), std::cos(m_yaw) * cp },
        { 0.0f, 0.0f, 1.0f });

    const Float3 worldUp = { 0.0f, 1.0f, 0.0f };
    m_right = normalizeOr(cross(worldUp, m_forward), { 1.0f, 0.0f, 0.0f });
    m_up = normalizeOr(cross(m_forward, m_right), { 0.0f, 1.0f, 0.0f });
}

void CameraController::setOrientationFromForward(const Float3& forward)
{
    const Float3 f = normalizeOr(forward, { 0.0f, 0.0f, 1.0f });
    m_yaw = std::atan2(f.x, f.z);
    m_pitch = clampPitch(std::asin(std::clamp(f.y, -1.0f, 1.0f)));
    updateBasis();
}

float CameraController::sceneScale() const
{
    if (!m_sceneBounds.valid)
    {
        return 5.0f;
    }
    return std::max(diagonalLength(m_sceneBounds), 1.0e-3f);
}
}
