// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared Win32 input routing, threshold controls and Vulkan startup layout. Template callbacks preserve sample-specific visibility, renderer and playback policies.

#pragma once
#include "Win32Util.h"
#include <algorithm>
#include <commctrl.h>
#include <windowsx.h>

namespace sample_utilities
{
namespace windows
{
inline bool childContainsParentPoint(HWND parent, HWND child, POINT parentPoint)
{
    if (!child || !IsWindow(child) || !IsWindowVisible(child)) return false;

    RECT r = {};
    if (!GetWindowRect(child, &r)) return false;
    POINT corners[2] = { { r.left, r.top }, { r.right, r.bottom } };
    MapWindowPoints(HWND_DESKTOP, parent, corners, 2);
    RECT parentRect = { corners[0].x, corners[0].y, corners[1].x, corners[1].y };
    return PtInRect(&parentRect, parentPoint) != FALSE;
}

inline bool isMouseLookMessage(UINT msg)
{
    return msg == WM_RBUTTONDOWN || msg == WM_RBUTTONUP || msg == WM_MOUSEMOVE;
}

inline POINT parentClientPointFromMessage(HWND parent, HWND messageHwnd, LPARAM lparam)
{
    // Mouse lParam coordinates are relative to the HWND that received the
    // message.  In the normal path that is the main render HWND, but after the
    // user interacts with the threshold slider the next queued mouse messages
    // can still target a child control.  Convert every handled mouse message
    // into parent-client coordinates before feeding it to the camera.
    POINT p = { GET_X_LPARAM(lparam), GET_Y_LPARAM(lparam) };
    if (messageHwnd && messageHwnd != parent)
        MapWindowPoints(messageHwnd, parent, &p, 1);
    return p;
}

template<class RendererHandle, class Contains, class Begin, class Finish>
bool handleApplicationMouse(HWND hwnd, HWND messageHwnd, UINT msg, WPARAM wparam, LPARAM lparam, RendererHandle& renderer, bool& mouseLookCapture,
    const Contains& contains, const Begin& begin, const Finish& finish)
{
    // Right-button drag controls the free-look camera.  Keep this routing
    // outside the slider itself, but make it application-wide so that using the
    // child trackbar does not permanently steal mouse look from the 3D view.
    if (!renderer || !isMouseLookMessage(msg)) return false;

    const POINT p = parentClientPointFromMessage(hwnd, messageHwnd, lparam);
    switch (msg)
    {
    case WM_RBUTTONDOWN:
        if (contains(hwnd, p)) return false;
        begin(hwnd, p);
        return true;

    case WM_RBUTTONUP:
        if (mouseLookCapture || GetCapture() == hwnd)
        {
            finish(hwnd, true);
            return true;
        }
        return false;

    case WM_MOUSEMOVE:
        if (mouseLookCapture)
        {
            renderer->mouseMove(p.x, p.y);
            return true;
        }

        // Defensive recovery path: if Windows delivered the right-button-down
        // to a child-control queue, the first move with MK_RBUTTON outside the
        // slider still starts camera look rather than leaving the view inert.
        if ((wparam & MK_RBUTTON) != 0 && !contains(hwnd, p))
        {
            begin(hwnd, p);
            return true;
        }
        return false;

    default:
        return false;
    }
}

template<class RendererHandle, class SetSlider, class UpdateLabel, class Repaint>
void createThresholdSliderIfAvailable(HWND hwnd, HINSTANCE instance, RendererHandle& renderer,
    HWND& label, HWND& slider, int sliderID, const SetSlider& setSlider,
    const UpdateLabel& updateLabel, const Repaint& repaint)
{
    // Show the amount UI whenever te records or a skeletal safety selector are
    // available. Zero is the explicit all-affine/tet-only state; moving right
    // activates eligible error and safety selectors.
    if (!renderer || !renderer->dynamicThresholdSliderVisible())
        return;

    label = CreateWindowExW(
        0,
        L"STATIC",
        L"Tet reconstruction error threshold",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS,
        12,
        6,
        720,
        20,
        hwnd,
        nullptr,
        instance,
        nullptr);

    slider = CreateWindowExW(
        0,
        TRACKBAR_CLASSW,
        L"Tet reconstruction error threshold",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | TBS_AUTOTICKS | TBS_HORZ,
        12,
        28,
        360,
        32,
        hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(sliderID)),
        instance,
        nullptr);
    if (slider)
    {
        SendMessage(slider, TBM_SETRANGE, TRUE, MAKELPARAM(0, 1000));
        SendMessage(slider, TBM_SETTICFREQ, 100, 0);
        EnableWindow(slider, renderer->dynamicThresholdSliderEnabled() ? TRUE : FALSE);
        setSlider();
    }
    updateLabel();
    repaint();
}

template<class Application>
LRESULT vulkanWindowProc(
    HWND window,
    UINT message,
    WPARAM wparam,
    LPARAM lparam)
{
    Application* application =
        reinterpret_cast<Application*>(
            GetWindowLongPtrW(window, GWLP_USERDATA));
    if (message == WM_NCCREATE)
    {
        const auto* create =
            reinterpret_cast<const CREATESTRUCTW*>(lparam);
        application = static_cast<Application*>(
            create->lpCreateParams);
        SetWindowLongPtrW(
            window,
            GWLP_USERDATA,
            reinterpret_cast<LONG_PTR>(application));
    }
    if (application)
        return application->handleMessage(
            window, message, wparam, lparam);
    return DefWindowProcW(window, message, wparam, lparam);
}

template<class Application>
LRESULT handleVulkanMessage(Application& application, 
    HWND window,
    UINT message,
    WPARAM wparam,
    LPARAM lparam)
{
    if (application.m_platformReady) application.m_cameraInput.handleMessage(message, wparam, lparam);
    switch (message)
    {
    case WM_CLOSE:
        application.m_exitRequested = true;
        return 0;
    case WM_SIZE:
        application.m_minimized = wparam == SIZE_MINIMIZED ||
                      LOWORD(lparam) == 0 ||
                      HIWORD(lparam) == 0;
        application.layoutStartupControls();
        if (application.m_platformReady && !application.m_minimized && application.m_platform)
            application.m_platform->requestResize();
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_DESTROY:
        application.m_window = nullptr;
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }
    return DefWindowProcW(window, message, wparam, lparam);
}

inline void layoutStartupControls(HWND window, HWND heading, HWND explanation, HWND status, HWND progressBar)
{
    if (!window) return;
    RECT client{};
    GetClientRect(window, &client);
    constexpr int Margin = 24;
    const int width = std::max(
        120,
        static_cast<int>(client.right - client.left) - 2 * Margin);
    if (heading)
        MoveWindow(heading, Margin, 30, width, 24, TRUE);
    if (explanation)
        MoveWindow(explanation, Margin, 60, width, 22, TRUE);
    if (status)
        MoveWindow(status, Margin, 100, width, 22, TRUE);
    if (progressBar)
        MoveWindow(progressBar, Margin, 130, width, 24, TRUE);
}
}
}
