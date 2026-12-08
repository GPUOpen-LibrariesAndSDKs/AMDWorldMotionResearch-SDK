// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "SampleApplication.h"
#include "../../utilities/WindowUtilities.h"

#include "DxrRenderer.h"
#include "SampleConfig.h"
#include "SceneLoader.h"
#include "Win32Util.h"

#include <shellapi.h>
#include <windowsx.h>
#include <commctrl.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
using sample_utilities::windows::isMouseLookMessage;
using sample_utilities::windows::parentClientPointFromMessage;

DxrRenderer* g_renderer = nullptr;
HWND g_startupHeading = nullptr;
HWND g_startupExplanation = nullptr;
HWND g_startupStatus = nullptr;
HWND g_startupProgressBar = nullptr;
bool g_startupActive = false;
bool g_startupCancelled = false;
float g_lastStartupFraction = 0.0f;
// Track right-button capture separately from ordinary window focus.
bool g_mouseLookCapture = false;
constexpr int StartupProgressBarID = 1002;

class StartupCancelled final : public std::exception
{
public:
    const char* what() const noexcept override
    {
        return "Startup was cancelled.";
    }
};

void updateWindowTitle(HWND hwnd);

void layoutStartupProgress(HWND hwnd)
{
    if (!g_startupActive)
        return;

    RECT client = {};
    if (!GetClientRect(hwnd, &client))
        return;
    const int clientWidth = static_cast<int>(
        std::max(1L, client.right - client.left));
    const int clientHeight = static_cast<int>(
        std::max(1L, client.bottom - client.top));
    const int contentWidth = std::max(280, std::min(760, clientWidth - 48));
    const int contentX = std::max(12, (clientWidth - contentWidth) / 2);
    const int contentY = std::max(20, (clientHeight - 132) / 2);

    if (g_startupHeading)
        MoveWindow(g_startupHeading, contentX, contentY, contentWidth, 26, TRUE);
    if (g_startupExplanation)
        MoveWindow(g_startupExplanation, contentX, contentY + 30, contentWidth, 22, TRUE);
    if (g_startupProgressBar)
        MoveWindow(g_startupProgressBar, contentX, contentY + 62, contentWidth, 24, TRUE);
    if (g_startupStatus)
        MoveWindow(g_startupStatus, contentX, contentY + 94, contentWidth, 24, TRUE);
}

bool pumpStartupMessages(HWND hwnd)
{
    MSG message = {};
    while (PeekMessageW(&message, nullptr, 0u, 0u, PM_REMOVE))
    {
        if (message.message == WM_QUIT)
        {
            g_startupCancelled = true;
            return false;
        }
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return !g_startupCancelled && IsWindow(hwnd) != FALSE;
}

void updateStartupProgress(
    HWND hwnd,
    float fraction,
    const std::string& status)
{
    if (!g_startupActive || !IsWindow(hwnd))
        throw StartupCancelled{};

    if (!std::isfinite(fraction))
        fraction = g_lastStartupFraction;
    fraction = std::max(g_lastStartupFraction, std::min(1.0f, fraction));
    g_lastStartupFraction = fraction;
    const int percent = static_cast<int>(std::lround(fraction * 100.0f));

    if (g_startupProgressBar)
        SendMessageW(g_startupProgressBar, PBM_SETPOS, percent, 0);
    if (g_startupStatus)
    {
        std::wostringstream text;
        text << L"Startup progress - " << percent << L"% - "
             << std::wstring(status.begin(), status.end());
        SetWindowTextW(g_startupStatus, text.str().c_str());
    }

    if (g_startupHeading)
        RedrawWindow(g_startupHeading, nullptr, nullptr, RDW_INVALIDATE | RDW_UPDATENOW);
    if (g_startupExplanation)
        RedrawWindow(g_startupExplanation, nullptr, nullptr, RDW_INVALIDATE | RDW_UPDATENOW);
    if (g_startupProgressBar)
        RedrawWindow(g_startupProgressBar, nullptr, nullptr, RDW_INVALIDATE | RDW_UPDATENOW);
    if (g_startupStatus)
        RedrawWindow(g_startupStatus, nullptr, nullptr, RDW_INVALIDATE | RDW_UPDATENOW);
    UpdateWindow(hwnd);

    if (!pumpStartupMessages(hwnd))
        throw StartupCancelled{};
}

void createStartupProgressControls(HWND hwnd, HINSTANCE instance)
{
    g_startupCancelled = false;
    g_lastStartupFraction = 0.0f;
    g_startupActive = true;

    constexpr DWORD staticStyle =
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_CENTER | SS_NOPREFIX;
    g_startupHeading = CreateWindowExW(
        0,
        L"STATIC",
        L"Initializing renderer: loading assets and creating GPU resources...",
        staticStyle,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);
    g_startupExplanation = CreateWindowExW(
        0,
        L"STATIC",
        L"Initialization runs each time you launch the sample.",
        staticStyle,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);
    g_startupProgressBar = CreateWindowExW(
        0,
        PROGRESS_CLASSW,
        L"Startup progress",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | PBS_SMOOTH,
        0, 0, 0, 0,
        hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(StartupProgressBarID)),
        instance,
        nullptr);
    g_startupStatus = CreateWindowExW(
        0,
        L"STATIC",
        L"Startup progress - 0% - Preparing application window",
        staticStyle,
        0, 0, 0, 0,
        hwnd,
        nullptr,
        instance,
        nullptr);
    if (!g_startupHeading || !g_startupExplanation ||
        !g_startupProgressBar || !g_startupStatus)
    {
        throw std::runtime_error("Could not create the startup progress controls.");
    }

    const HFONT font = reinterpret_cast<HFONT>(
        GetStockObject(DEFAULT_GUI_FONT));
    SendMessageW(g_startupHeading, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
    SendMessageW(g_startupExplanation, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
    SendMessageW(g_startupStatus, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
    SendMessageW(g_startupProgressBar, PBM_SETRANGE32, 0, 100);
    SendMessageW(g_startupProgressBar, PBM_SETSTATE, PBST_NORMAL, 0);
    layoutStartupProgress(hwnd);
    SetWindowTextW(
        hwnd,
        L"Hybrid Raster/DXR Tet Cage Sample - Startup");
    // Show only after every startup child exists, so the first visible client
    // paint already contains useful progress rather than a blank render area.
    ShowWindow(hwnd, SW_SHOWDEFAULT);
    UpdateWindow(hwnd);
}

void destroyStartupProgressControls()
{
    const HWND controls[] = {
        g_startupStatus,
        g_startupProgressBar,
        g_startupExplanation,
        g_startupHeading
    };
    for (HWND control : controls)
    {
        if (control && IsWindow(control))
            DestroyWindow(control);
    }
    g_startupStatus = nullptr;
    g_startupProgressBar = nullptr;
    g_startupExplanation = nullptr;
    g_startupHeading = nullptr;
    g_startupActive = false;
}

bool isKeyboardMessage(UINT msg)
{
    return msg == WM_KEYDOWN || msg == WM_KEYUP || msg == WM_SYSKEYDOWN || msg == WM_SYSKEYUP;
}

bool isKeyDownMessage(UINT msg)
{
    return msg == WM_KEYDOWN || msg == WM_SYSKEYDOWN;
}

bool isKeyUpMessage(UINT msg)
{
    return msg == WM_KEYUP || msg == WM_SYSKEYUP;
}

bool isCameraMovementKey(WPARAM key)
{
    // Keyboard letters arrive as uppercase virtual-key values in WM_KEYDOWN.
    // `Y` is kept as an alternate right-strafe key for QWERTZ keyboards, while
    // `D` is the usual QWERTY right-strafe key.
    return key == 'W' || key == 'S' || key == 'A' || key == 'D' || key == 'Y';
}

void releaseCameraMovementKeys()
{
    if (!g_renderer) return;
    g_renderer->setKeyState('W', false);
    g_renderer->setKeyState('S', false);
    g_renderer->setKeyState('A', false);
    g_renderer->setKeyState('Y', false);
    g_renderer->setKeyState('D', false);
}

void beginRenderMouseLook(HWND hwnd, POINT parentPoint)
{
    if (!g_renderer) return;

    // A render-area drag owns keyboard focus and mouse capture.
    SetFocus(hwnd);
    SetCapture(hwnd);
    g_mouseLookCapture = true;
    g_renderer->beginMouseLook(parentPoint.x, parentPoint.y);
}

void finishRenderMouseLook(HWND hwnd, bool releaseCapture)
{
    if (g_renderer) g_renderer->endMouseLook();
    g_mouseLookCapture = false;
    if (releaseCapture && GetCapture() == hwnd)
        ReleaseCapture();
}

bool handleApplicationMouse(HWND hwnd, HWND messageHwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    return sample_utilities::windows::handleApplicationMouse(hwnd, messageHwnd, msg, wparam, lparam, g_renderer, g_mouseLookCapture, [](HWND, POINT) { return false; }, beginRenderMouseLook, finishRenderMouseLook);
}

bool handleApplicationKey(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    // Keep application-wide controls and camera input in one shared route.
    if (!g_renderer || !isKeyboardMessage(msg)) return false;

    if (isKeyDownMessage(msg))
    {
        const bool wasAlreadyDown = (lparam & (1 << 30)) != 0;
        if (wparam == VK_ESCAPE)
        {
            PostQuitMessage(0);
            return true;
        }
        if (wparam == VK_SPACE || wparam == 'P')
        {
            if (!wasAlreadyDown) g_renderer->togglePause();
            return true;
        }
        if (wparam == 'H')
        {
            if (!wasAlreadyDown)
            {
                g_renderer->toggleGpuTimingHud();
                updateWindowTitle(hwnd);
            }
            return true;
        }
        if (wparam == 'N')
        {
            if (!wasAlreadyDown)
            {
                g_renderer->toggleTetNormalMode();
                updateWindowTitle(hwnd);
            }
            return true;
        }
        if (wparam == 'R')
        {
            if (!wasAlreadyDown) g_renderer->resetGpuTimingHistory();
            return true;
        }
        if (wparam == VK_TAB)
        {
            if (!wasAlreadyDown)
            {
                g_renderer->toggleRenderRepresentation();
                updateWindowTitle(hwnd);
            }
            return true;
        }
        if (isCameraMovementKey(wparam))
        {
            g_renderer->setKeyState(wparam, true);
            return true;
        }
    }
    else if (isKeyUpMessage(msg))
    {
        if (isCameraMovementKey(wparam))
        {
            g_renderer->setKeyState(wparam, false);
            return true;
        }
        if (wparam == VK_SPACE || wparam == 'P' ||
            wparam == 'H' || wparam == 'R' || wparam == 'N' || wparam == VK_TAB)
        {
            return true;
        }
    }
    return false;
}

void updateWindowTitle(HWND hwnd)
{
    if (!g_renderer) return;
    std::ostringstream os;
    os << "Hybrid Raster/DXR Tet Cage Sample - "
       << (g_renderer->fullMeshModeActive() ? "FULL SKINNED MESH" : "TET ANIMATED")
       << (g_renderer->canSwitchTetNormals() ? " - N: switch tet normals" : "")
       << " - tet shading: " << g_renderer->activeTetNormalModeName()
       << " - " << g_renderer->instanceCount() << " copies ("
       << g_renderer->instanceGridColumns() << "x" << g_renderer->instanceGridRows() << ")"
       << (g_renderer->gpuTimingHudVisible() ? " - GPU timing HUD" : " - HUD hidden")
       << (g_renderer->independentAnimationPhases() ? " - independent phases" : " - synchronized phases");
    SetWindowTextA(hwnd, os.str().c_str());
}

LRESULT CALLBACK windowProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam)
{
    switch (msg)
    {
    case WM_SIZE:
        layoutStartupProgress(hwnd);
        if (g_renderer && wparam != SIZE_MINIMIZED)
        {
            const uint32_t w = LOWORD(lparam);
            const uint32_t h = HIWORD(lparam);
            g_renderer->resize(w, h);
        }
        return 0;
    case WM_CLOSE:
        if (g_startupActive && !g_renderer)
            g_startupCancelled = true;
        DestroyWindow(hwnd);
        return 0;
    case WM_KEYDOWN:
    case WM_SYSKEYDOWN:
    case WM_KEYUP:
    case WM_SYSKEYUP:
        if (g_startupActive && !g_renderer &&
            isKeyDownMessage(msg) && wparam == VK_ESCAPE)
        {
            g_startupCancelled = true;
            DestroyWindow(hwnd);
            return 0;
        }
        if (handleApplicationKey(hwnd, msg, wparam, lparam)) return 0;
        break;
    case WM_RBUTTONDOWN:
    case WM_RBUTTONUP:
    case WM_MOUSEMOVE:
        if (handleApplicationMouse(hwnd, hwnd, msg, wparam, lparam)) return 0;
        break;
    case WM_CONTEXTMENU:
        // Right mouse drag is used for free-look, so suppress the default
        // context-menu message that Windows may generate after a right click.
        return 0;
    case WM_CAPTURECHANGED:
        // Capture changes during normal right-button release are expected.  Only
        // clear the camera-drag state if capture is stolen while mouse look is
        // active; do not clear keyboard movement here, because releasing the
        // right mouse button while holding W/A/S/D should not stop translation.
        if (g_mouseLookCapture && reinterpret_cast<HWND>(lparam) != hwnd)
            finishRenderMouseLook(hwnd, false);
        break;
    case WM_KILLFOCUS:
    {
        // Preserve capture while focus remains inside this application.
        HWND nextFocus = reinterpret_cast<HWND>(wparam);
        if (!nextFocus || (nextFocus != hwnd && !IsChild(hwnd, nextFocus)))
        {
            finishRenderMouseLook(hwnd, true);
            releaseCameraMovementKeys();
        }
        break;
    }
    case WM_ACTIVATEAPP:
        if (!wparam && g_renderer)
        {
            // Alt-Tab can send a held key's release to another application.
            // Clear movement here to avoid a stuck camera state when returning.
            finishRenderMouseLook(hwnd, true);
            releaseCameraMovementKeys();
        }
        break;
    case WM_DESTROY:
        if (g_startupActive)
            g_startupCancelled = true;
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }
    return DefWindowProc(hwnd, msg, wparam, lparam);
}

HWND createMainWindow(HINSTANCE instance, uint32_t width, uint32_t height)
{
    INITCOMMONCONTROLSEX icc = {};
    icc.dwSize = sizeof(icc);
    icc.dwICC = ICC_PROGRESS_CLASS;
    if (!InitCommonControlsEx(&icc))
        throw std::runtime_error("InitCommonControlsEx failed for startup UI controls.");
    const wchar_t* className = L"HybridRasterDXRTetCageSampleWindow";
    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.lpfnWndProc = windowProc;
    wc.hInstance = instance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = GetSysColorBrush(COLOR_WINDOW);
    wc.lpszClassName = className;
    RegisterClassExW(&wc);

    RECT rect = { 0, 0, static_cast<LONG>(width), static_cast<LONG>(height) };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    HWND hwnd = CreateWindowExW(
        0,
        className,
        L"Hybrid Raster/DXR Tet Cage Sample",
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        rect.right - rect.left,
        rect.bottom - rect.top,
        nullptr,
        nullptr,
        instance,
        nullptr);
    if (!hwnd) throw std::runtime_error("CreateWindowEx failed.");

    // The window is shown immediately after its startup controls are created,
    // before any cage, fragment, or GLB/GLTF file is read.
    return hwnd;
}

void messageBoxError(const std::string& message)
{
    MessageBoxA(nullptr, message.c_str(), "HybridRasterDXRTetCageSample error", MB_ICONERROR | MB_OK);
}
} // namespace

int runSampleApplication(HINSTANCE instance)
{
    try
    {
        int argc = 0;
        wchar_t** argv = CommandLineToArgvW(GetCommandLineW(), &argc);
        if (!argv) throw std::runtime_error("CommandLineToArgvW failed.");
        const SampleConfig config = parseCommandLine(argc, argv);
        LocalFree(argv);

        HWND hwnd = createMainWindow(instance, config.width, config.height);
        createStartupProgressControls(hwnd, instance);
        updateStartupProgress(
            hwnd,
            0.01f,
            "Command line parsed; beginning asset loading");

        const StartupProgressCallback sceneProgress =
            [hwnd](float fraction, const std::string& status)
            {
                updateStartupProgress(
                    hwnd,
                    0.02f + 0.25f * fraction,
                    std::string("Scene loading: ") + status);
            };
        TetCageScene scene = loadTetCageScene(
            config.cageObj,
            config.fragmentsObj,
            config.gltfFile,
            config.animationIndex,
            config.cageAnimationFile,
            std::string{},
            sceneProgress);

        OutputDebugStringA(("Loaded scene: " + sceneStats(scene) + "\n").c_str());
        updateStartupProgress(
            hwnd,
            0.28f,
            "Scene validated; beginning D3D12/DXR initialization");

        const StartupProgressCallback rendererProgress =
            [hwnd](float fraction, const std::string& status)
            {
                updateStartupProgress(
                    hwnd,
                    0.29f + 0.70f * fraction,
                    std::string("Renderer setup: ") + status);
            };
        auto renderer = std::make_unique<DxrRenderer>(
            hwnd,
            config,
            std::move(scene),
            rendererProgress);

        updateStartupProgress(
            hwnd,
            0.992f,
            "Applying the final interactive window size");
        uint32_t appliedClientWidth = config.width;
        uint32_t appliedClientHeight = config.height;
        const auto reconcileClientSize = [&]() -> bool
        {
            RECT client = {};
            if (!GetClientRect(hwnd, &client))
                return false;
            const uint32_t clientWidth = static_cast<uint32_t>(
                std::max(0L, client.right - client.left));
            const uint32_t clientHeight = static_cast<uint32_t>(
                std::max(0L, client.bottom - client.top));
            if (clientWidth != 0u && clientHeight != 0u &&
                (clientWidth != appliedClientWidth ||
                 clientHeight != appliedClientHeight))
            {
                renderer->resize(clientWidth, clientHeight);
                appliedClientWidth = clientWidth;
                appliedClientHeight = clientHeight;
                return true;
            }
            return false;
        };
        reconcileClientSize();

        bool presentedStartupFrame = false;
        while (true)
        {
            updateStartupProgress(
                hwnd,
                0.996f,
                presentedStartupFrame
                    ? "Re-presenting after a startup window-size change"
                    : "Building and presenting the first interactive frame");
            // Keep g_renderer unpublished while startup callbacks pump
            // messages. A startup WM_SIZE can update the overlay layout
            // without re-entering resize against an in-flight frame fence.
            renderer->updateAndRender();
            presentedStartupFrame = true;

            updateStartupProgress(
                hwnd,
                0.998f,
                "Verifying the presented frame against the latest window size");
            if (reconcileClientSize())
                continue;

            // This final ready update pumps once more. If it consumed a
            // deferred WM_SIZE, reconcile and present again before removing
            // the overlay so the exposed back buffer always matches the
            // current client size.
            updateStartupProgress(hwnd, 1.00f, "Ready for interactive rendering");
            if (!reconcileClientSize())
                break;
        }

        renderer->finishStartupProgress();
        g_renderer = renderer.get();
        destroyStartupProgressControls();
        updateWindowTitle(hwnd);

        MSG msg = {};
        while (msg.message != WM_QUIT)
        {
            if (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE))
            {
                if (msg.hwnd == hwnd || IsChild(hwnd, msg.hwnd))
                {
                    if (isKeyboardMessage(msg.message))
                    {
                        // Route application controls before ordinary message translation.
                        if (handleApplicationKey(hwnd, msg.message, msg.wParam, msg.lParam))
                            continue;
                    }
                    if (isMouseLookMessage(msg.message))
                    {
                        // Reuse parent-coordinate camera routing for window messages.
                        if (handleApplicationMouse(hwnd, msg.hwnd, msg.message, msg.wParam, msg.lParam))
                            continue;
                    }
                }
                TranslateMessage(&msg);
                DispatchMessage(&msg);
            }
            else
            {
                renderer->updateAndRender();
            }
        }

        g_renderer = nullptr;
        renderer.reset();
        return 0;
    }
    catch (const StartupCancelled&)
    {
        g_renderer = nullptr;
        destroyStartupProgressControls();
        return 0;
    }
    catch (const std::exception& e)
    {
        messageBoxError(e.what());
        return 1;
    }
}
