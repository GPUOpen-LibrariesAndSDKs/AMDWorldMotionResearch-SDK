// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Win32 input adapter shared by both Vulkan viewers; no Vulkan resource ownership.
#pragma once

#include "VulkanSampleCamera.h"
#include "VulkanSampleDiagnostics.h"

#include <windows.h>
#include <array>
#include <chrono>

class VulkanSampleCameraInput
{
public:
    ~VulkanSampleCameraInput() { suspend(); }
    VulkanSampleCameraInput() = default;
    VulkanSampleCameraInput(const VulkanSampleCameraInput&) = delete;
    VulkanSampleCameraInput& operator=(const VulkanSampleCameraInput&) = delete;

    void initialize(HWND window, const VulkanSampleCamera& camera) noexcept
    {
        m_window = window;
        m_camera = camera;
        m_reportedRevision = camera.revision();
        m_lastUpdate = std::chrono::steady_clock::now();
        m_discardElapsed = true;
    }

    void suspend() noexcept
    {
        m_keys.fill(false);
        m_discardElapsed = true;
        stopLook();
    }

    // Caller still passes WM_INPUT to DefWindowProc for foreground raw-input cleanup.
    void handleMessage(UINT message, WPARAM wparam, LPARAM lparam) noexcept
    {
        if (!m_window) return;
        switch (message)
        {
        case WM_KEYDOWN:
        case WM_KEYUP:
            // A held key must be pressed anew after focus/capture suspension.
            if (message == WM_KEYDOWN && (lparam & (LPARAM(1) << 30)) != 0) break;
            if (GetFocus() == m_window && wparam < m_keys.size())
            {
                unsigned key = static_cast<unsigned>(wparam);
                if (key == VK_SHIFT)
                    key = MapVirtualKeyW(static_cast<UINT>((lparam >> 16) & 0xff), MAPVK_VSC_TO_VK_EX);
                if (key < m_keys.size()) m_keys[key] = message == WM_KEYDOWN;
                if (message == WM_KEYDOWN && (lparam & (LPARAM(1) << 30)) == 0)
                {
                    if (wparam == 'R' || wparam == VK_HOME) m_camera.reset();
                    if (wparam == VK_ESCAPE) suspend();
                }
            }
            break;
        case WM_RBUTTONDOWN:
            startLook();
            break;
        case WM_RBUTTONUP:
            stopLook();
            break;
        case WM_INPUT:
            if (m_looking && GetCapture() == m_window && GetFocus() == m_window)
            {
                RAWINPUT input{};
                UINT size = sizeof(input);
                const UINT bytes = GetRawInputData(reinterpret_cast<HRAWINPUT>(lparam),
                    RID_INPUT, &input, &size, sizeof(RAWINPUTHEADER));
                if (bytes == sizeof(input) && input.header.dwType == RIM_TYPEMOUSE &&
                    (input.data.mouse.usFlags & MOUSE_MOVE_ABSOLUTE) == 0)
                    m_camera.look(static_cast<float>(input.data.mouse.lLastX),
                        static_cast<float>(input.data.mouse.lLastY));
            }
            break;
        case WM_CAPTURECHANGED:
            if (m_looking && reinterpret_cast<HWND>(lparam) != m_window) suspend();
            break;
        case WM_KILLFOCUS:
        case WM_CANCELMODE:
        case WM_ENTERSIZEMOVE:
        case WM_CLOSE:
        case WM_DESTROY:
            suspend();
            if (message == WM_DESTROY) m_window = nullptr;
            break;
        case WM_ACTIVATEAPP:
            if (!wparam) suspend();
            else m_discardElapsed = true;
            break;
        case WM_SIZE:
            m_discardElapsed = true;
            if (wparam == SIZE_MINIMIZED || LOWORD(lparam) == 0 || HIWORD(lparam) == 0) suspend();
            else updateClip();
            break;
        case WM_MOVE:
            updateClip();
            break;
        case WM_EXITSIZEMOVE:
        case WM_SETFOCUS:
            m_discardElapsed = true;
            break;
        default:
            break;
        }
    }

    bool update() noexcept
    {
        const auto now = std::chrono::steady_clock::now();
        const float elapsed = m_discardElapsed ? 0.0f :
            std::chrono::duration<float>(now - m_lastUpdate).count();
        m_lastUpdate = now;
        m_discardElapsed = false;
        if (GetFocus() == m_window && !IsIconic(m_window))
            m_camera.move(elapsed, {m_keys['W'], m_keys['S'], m_keys['A'], m_keys['D'],
                m_keys['Q'], m_keys['E'], m_keys[VK_LSHIFT] || m_keys[VK_RSHIFT]});
        if (m_reportedRevision == m_camera.revision()) return false;
        m_reportedRevision = m_camera.revision();
        return true;
    }
    const VulkanSampleCamera& camera() const noexcept { return m_camera; }

private:
    void startLook() noexcept
    {
        if (m_looking || IsIconic(m_window)) return;
        SetFocus(m_window);
        if (GetFocus() != m_window) return;
        RAWINPUTDEVICE device{0x01, 0x02, 0, m_window};
        if (!RegisterRawInputDevices(&device, 1, sizeof(device)))
        {
            vulkanSampleDiagnostics().log("Camera mouse look: raw mouse registration failed.");
            return;
        }
        SetCapture(m_window);
        if (GetCapture() != m_window)
        {
            device.dwFlags = RIDEV_REMOVE;
            device.hwndTarget = nullptr;
            RegisterRawInputDevices(&device, 1, sizeof(device));
            return;
        }
        m_looking = true;
        GetCursorPos(&m_savedCursor);
        do { ++m_cursorHideCalls; } while (ShowCursor(FALSE) >= 0);
        updateClip();
    }

    void stopLook() noexcept
    {
        if (!m_looking) return;
        // Clear ownership before ReleaseCapture synchronously sends WM_CAPTURECHANGED.
        m_looking = false;
        ClipCursor(nullptr);
        RAWINPUTDEVICE device{0x01, 0x02, RIDEV_REMOVE, nullptr};
        RegisterRawInputDevices(&device, 1, sizeof(device));
        if (GetCapture() == m_window) ReleaseCapture();
        while (m_cursorHideCalls > 0) { ShowCursor(TRUE); --m_cursorHideCalls; }
        // Do not move the pointer over another application on focus/capture loss.
        if (GetFocus() == m_window) SetCursorPos(m_savedCursor.x, m_savedCursor.y);
    }

    void updateClip() noexcept
    {
        if (!m_looking) return;
        RECT rectangle{};
        if (!GetClientRect(m_window, &rectangle)) return;
        POINT corners[] = {{rectangle.left, rectangle.top}, {rectangle.right, rectangle.bottom}};
        if (!ClientToScreen(m_window, &corners[0]) || !ClientToScreen(m_window, &corners[1])) return;
        rectangle = {corners[0].x, corners[0].y, corners[1].x, corners[1].y};
        ClipCursor(&rectangle);
    }

    HWND m_window = nullptr;
    VulkanSampleCamera m_camera;
    std::array<bool, 256> m_keys{};
    bool m_looking = false, m_discardElapsed = true;
    unsigned m_cursorHideCalls = 0;
    POINT m_savedCursor{};
    std::uint64_t m_reportedRevision = 0;
    std::chrono::steady_clock::time_point m_lastUpdate{};
};
