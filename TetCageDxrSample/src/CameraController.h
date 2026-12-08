// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// CameraController stores camera position/orientation and converts user input
// into a CameraView consumed by the ray-generation shader. It exposes a compact
// API for mouse look, keyboard movement, wheel dolly, and reset-to-scene-bounds.
// -----------------------------------------------------------------------------

#include "MathUtil.h"

#include <Windows.h>

namespace tetdxr
{
    // Lightweight camera state passed to the renderer.  It deliberately contains
    // only the vectors needed by Raytracing.hlsl so the D3D12/DXR renderer does
    // not need to know how input devices are interpreted.
    struct CameraView
    {
        Float3 eye;
        Float3 right;
        Float3 up;
        Float3 forward;
        float tanHalfFovY = 0.0f;
        float aspect = 1.0f;
    };

    // Simple first-person style camera controller used by the sample app.
    // Controls:
    //   Right mouse drag: look around.
    //   W/S: forward/backward.
    //   A/D: strafe left/right.
    //   Q/E: down/up.
    //   Arrow keys: keyboard look.
    //   Shift: faster movement.
    //   Mouse wheel: dolly forward/backward.
    //   R: reset camera to the loaded scene bounds.
    class CameraController
    {
    public:
        void resetToBounds(const Bounds3& bounds, int width, int height);
        void resize(int width, int height);
        void update(float deltaSeconds);

        bool onKeyDown(WPARAM key);
        bool onKeyUp(WPARAM key);
        bool onMouseButtonDown(int x, int y);
        bool onMouseButtonUp();
        bool onMouseMove(int x, int y);
        bool onMouseWheel(short wheelDelta);

        CameraView view() const;

    private:
        void updateBasis();
        void setOrientationFromForward(const Float3& forward);
        float sceneScale() const;

        Bounds3 m_sceneBounds;
        int m_width = 1;
        int m_height = 1;

        Float3 m_eye = { 0.0f, 0.0f, -5.0f };
        Float3 m_forward = { 0.0f, 0.0f, 1.0f };
        Float3 m_right = { 1.0f, 0.0f, 0.0f };
        Float3 m_up = { 0.0f, 1.0f, 0.0f };

        float m_yaw = 0.0f;
        float m_pitch = 0.0f;
        float m_fovYDegrees = 60.0f;
        float m_mouseSensitivity = 0.0035f;
        float m_keyboardLookSpeed = 1.8f;
        float m_moveSpeedScale = 0.75f;
        float m_fastMultiplier = 4.0f;

        bool m_forwardKey = false;
        bool m_backwardKey = false;
        bool m_leftKey = false;
        bool m_rightKey = false;
        bool m_upKey = false;
        bool m_downKey = false;
        bool m_fastKey = false;
        bool m_lookLeftKey = false;
        bool m_lookRightKey = false;
        bool m_lookUpKey = false;
        bool m_lookDownKey = false;

        bool m_mouseLook = false;
        int m_lastMouseX = 0;
        int m_lastMouseY = 0;
    };
}
