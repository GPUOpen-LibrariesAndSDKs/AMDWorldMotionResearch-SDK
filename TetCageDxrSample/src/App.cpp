// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// This translation unit owns the Win32 message loop and high-level playback
// state. It intentionally does not contain D3D12/DXR implementation details; it
// forwards rendering work to DxrRenderer and input/camera work to CameraController.
// The animation clock supports wrap, ping-pong, and one-shot playback, and pause
// keeps the current interpolated pose stable while camera controls remain active.
// -----------------------------------------------------------------------------
#include "App.h"
#include "GltfNormalMap.h"
#include "ObjLoader.h"

#include <CommCtrl.h>
#include <windowsx.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <sstream>
#include <stdexcept>

namespace tetdxr
{
namespace
{
    class StartupCancelled final
    {
    };

    CagePlaybackPose poseFromLinearPosition(double position, size_t frameCount, PlaybackLoopMode mode)
    {
        CagePlaybackPose pose;
        if (frameCount <= 1u)
        {
            pose.frame0 = 0;
            pose.frame1 = 0;
            pose.alpha = 0.0f;
            return pose;
        }

        if (mode == PlaybackLoopMode::Wrap)
        {
            const double period = static_cast<double>(frameCount);
            double phase = std::fmod(position, period);
            if (phase < 0.0)
            {
                phase += period;
            }
            const size_t i0 = static_cast<size_t>(std::floor(phase)) % frameCount;
            pose.frame0 = i0;
            pose.frame1 = (i0 + 1u) % frameCount;
            pose.alpha = static_cast<float>(phase - std::floor(phase));
            return pose;
        }

        if (mode == PlaybackLoopMode::PingPong)
        {
            // Continuous ping-pong tweening does not duplicate endpoint segments.
            // With five frames, the continuous parameter moves 0->4 and then 4->0.
            const double oneWay = static_cast<double>(frameCount - 1u);
            const double period = 2.0 * oneWay;
            double phase = std::fmod(position, period);
            if (phase < 0.0)
            {
                phase += period;
            }
            const double t = (phase <= oneWay) ? phase : (period - phase);
            const size_t i0 = static_cast<size_t>(std::floor(t));
            if (i0 >= frameCount - 1u)
            {
                pose.frame0 = frameCount - 1u;
                pose.frame1 = frameCount - 1u;
                pose.alpha = 0.0f;
                return pose;
            }
            pose.frame0 = i0;
            pose.frame1 = i0 + 1u;
            pose.alpha = static_cast<float>(t - std::floor(t));
            return pose;
        }

        // Once/clamped playback. The last keyframe is held when the position runs
        // beyond the final segment.
        const double maxT = static_cast<double>(frameCount - 1u);
        const double t = std::clamp(position, 0.0, maxT);
        const size_t i0 = static_cast<size_t>(std::floor(t));
        if (i0 >= frameCount - 1u)
        {
            pose.frame0 = frameCount - 1u;
            pose.frame1 = frameCount - 1u;
            pose.alpha = 0.0f;
            return pose;
        }
        pose.frame0 = i0;
        pose.frame1 = i0 + 1u;
        pose.alpha = static_cast<float>(t - std::floor(t));
        return pose;
    }

    double playbackStepsPerSecond(const CommandLineOptions& options, size_t frameCount)
    {
        if (frameCount <= 1u)
        {
            return 0.0;
        }

        if (options.playbackDurationSeconds > 0.0)
        {
            // Duration mode is easier for authored cage sequences than raw FPS:
            // users can say "play this set of keyframes in two seconds" without
            // manually deriving a frame rate from the number of cage files.
            const double steps = (options.loopMode == PlaybackLoopMode::Wrap)
                ? static_cast<double>(frameCount)      // includes the wrap segment N-1 -> 0
                : static_cast<double>(frameCount - 1u); // one forward trip from first to last
            return steps / options.playbackDurationSeconds;
        }

        // In tweening mode, --fps means keyframe intervals per second rather than
        // hard frame switches per second.
        return options.playbackFps;
    }
}
App::App(HINSTANCE instance, int showCommand, CommandLineOptions options)
    : m_instance(instance), m_showCommand(showCommand), m_options(std::move(options))
{
}

int App::run()
{
    createWindow();
    createStartupControls();
    ShowWindow(m_hwnd, m_showCommand);
    UpdateWindow(m_hwnd);

    try
    {
        updateStartupProgress(1, L"Initializing renderer...");

        TetScene scene = loadScene();
        updateStartupProgress(42, L"Validating cage, mini-mesh, and material contracts...");
        validateAndPrepareScene(scene, [this]() { pumpStartupMessages(); });

        // Initialize the sample camera from the scene bounds before moving the
        // scene object into the renderer.  The renderer receives only a CameraView
        // each frame, so all input and camera state stay outside the D3D12/DXR code.
        updateStartupProgress(47, L"Preparing the camera and scene bounds...");
        updateClientSize();
        m_camera.resetToBounds(scene.bounds, m_clientWidth, m_clientHeight);

        updateStartupProgress(50, L"Creating the D3D12/DXR device and swap chain...");
        const int swapChainWidth = m_clientWidth;
        const int swapChainHeight = m_clientHeight;
        m_d3d.initialize(m_hwnd, swapChainWidth, swapChainHeight, m_options.enableDebugLayer);
        updateStartupProgress(57, L"D3D12/DXR context ready; preparing GPU scene resources...");

        const int rendererWidth = m_clientWidth;
        const int rendererHeight = m_clientHeight;
        m_renderer.initialize(
            &m_d3d,
            std::move(scene),
            rendererWidth,
            rendererHeight,
            [this](int percent, const std::wstring& status)
            {
                updateStartupProgress(percent, status);
            });

        // A user may resize the already-visible window while resources are being
        // built. Apply the latest client size only after renderer initialization;
        // WM_SIZE deliberately avoids touching a partially initialized renderer.
        updateClientSize();
        int preparedWidth = rendererWidth;
        int preparedHeight = rendererHeight;
        const auto applyStartupResize =
            [this, &preparedWidth, &preparedHeight](int targetWidth, int targetHeight)
            {
                updateStartupProgress(99, L"Applying the latest startup window size...");
                m_d3d.resize(
                    m_hwnd,
                    targetWidth,
                    targetHeight,
                    [this]()
                    {
                        updateStartupProgress(99, L"Waiting for GPU before the startup resize...");
                    });
                m_renderer.resize(targetWidth, targetHeight);
                m_camera.resize(targetWidth, targetHeight);
                preparedWidth = targetWidth;
                preparedHeight = targetHeight;
            };
        if (m_clientWidth != rendererWidth || m_clientHeight != rendererHeight ||
            m_clientWidth != swapChainWidth || m_clientHeight != swapChainHeight)
        {
            const int targetWidth = m_clientWidth;
            const int targetHeight = m_clientHeight;
            applyStartupResize(targetWidth, targetHeight);
        }

        // Keep the startup overlay visible through a complete first frame. This
        // includes the initial animated-cage/TLAS build, DXR dispatch, fence
        // completion, back-buffer copy, and Present rather than exposing a blank
        // client area at 100% while that work still runs.
        m_playbackPosition = static_cast<double>(std::max(m_options.startFrame, 0));
        for (;;)
        {
            updateStartupProgress(99, L"Building and presenting the first DXR frame...");
            m_renderer.render(
                currentPlaybackPose(),
                m_camera.view(),
                [this]()
                {
                    updateStartupProgress(99, L"Waiting for the first DXR frame to finish on the GPU...");
                });

            // A first-frame or ready-status heartbeat may dispatch WM_SIZE while
            // m_rendererReady is intentionally false. Reconcile and present again
            // at that size; do not remove the overlay over a freshly cleared,
            // resized swap chain. The equality check after the 100% update closes
            // the final deferred-resize race without changing steady-state WM_SIZE.
            updateClientSize();
            if (m_clientWidth != preparedWidth || m_clientHeight != preparedHeight)
            {
                const int targetWidth = m_clientWidth;
                const int targetHeight = m_clientHeight;
                applyStartupResize(targetWidth, targetHeight);
                continue;
            }

            updateStartupProgress(100, L"Ready - the first DXR frame has been presented.");
            updateClientSize();
            if (m_clientWidth == preparedWidth && m_clientHeight == preparedHeight)
            {
                break;
            }
            const int targetWidth = m_clientWidth;
            const int targetHeight = m_clientHeight;
            applyStartupResize(targetWidth, targetHeight);
        }

        m_rendererReady = true;
        destroyStartupControls();
    }
    catch (const StartupCancelled&)
    {
        return 0;
    }

    m_lastFrameTime = std::chrono::steady_clock::now();

    MSG msg = {};
    while (m_running)
    {
        while (PeekMessage(&msg, nullptr, 0, 0, PM_REMOVE))
        {
            if (msg.message == WM_QUIT)
            {
                m_running = false;
                break;
            }
            TranslateMessage(&msg);
            DispatchMessage(&msg);
        }

        if (!m_running)
        {
            break;
        }

        updateFrameTiming();
        m_renderer.render(currentPlaybackPose(), m_camera.view());
    }

    m_d3d.waitForGpu();
    return static_cast<int>(msg.wParam);
}

void App::createWindow()
{
    INITCOMMONCONTROLSEX commonControls = {};
    commonControls.dwSize = sizeof(commonControls);
    commonControls.dwICC = ICC_PROGRESS_CLASS;
    if (!InitCommonControlsEx(&commonControls))
    {
        throw std::runtime_error("InitCommonControlsEx failed.");
    }

    const wchar_t* className = L"TetCageDxrSampleWindow";
    WNDCLASSEXW wc = {};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = App::windowProc;
    wc.hInstance = m_instance;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    wc.hbrBackground = GetSysColorBrush(COLOR_WINDOW);
    wc.lpszClassName = className;
    RegisterClassExW(&wc);

    RECT rect = { 0, 0, m_options.width, m_options.height };
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    m_hwnd = CreateWindowExW(
        0,
        className,
        L"TetCageDxrSample - DXR 1.0 tet cage playback",
        WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        rect.right - rect.left,
        rect.bottom - rect.top,
        nullptr,
        nullptr,
        m_instance,
        this);
    if (!m_hwnd)
    {
        throw std::runtime_error("CreateWindowEx failed.");
    }

    updateClientSize();
}

void App::createStartupControls()
{
    const DWORD textStyle = WS_CHILD | WS_VISIBLE | SS_LEFT;
    m_startupTitle = CreateWindowExW(
        0, L"STATIC", L"Initializing renderer: loading assets and creating GPU resources...",
        textStyle | SS_ENDELLIPSIS, 0, 0, 0, 0, m_hwnd, nullptr, m_instance, nullptr);
    m_startupExplanation = CreateWindowExW(
        0, L"STATIC", L"Initialization runs each time you launch the sample.",
        textStyle, 0, 0, 0, 0, m_hwnd, nullptr, m_instance, nullptr);
    m_startupStatus = CreateWindowExW(
        0, L"STATIC", L"Starting...",
        textStyle | SS_ENDELLIPSIS, 0, 0, 0, 0, m_hwnd, nullptr, m_instance, nullptr);
    m_startupProgress = CreateWindowExW(
        0, PROGRESS_CLASSW, nullptr,
        WS_CHILD | WS_VISIBLE | PBS_SMOOTH, 0, 0, 0, 0,
        m_hwnd, nullptr, m_instance, nullptr);
    m_startupPercent = CreateWindowExW(
        0, L"STATIC", L"0%",
        WS_CHILD | WS_VISIBLE | SS_RIGHT, 0, 0, 0, 0,
        m_hwnd, nullptr, m_instance, nullptr);
    if (!m_startupTitle || !m_startupExplanation || !m_startupStatus ||
        !m_startupProgress || !m_startupPercent)
    {
        throw std::runtime_error("Failed to create startup progress controls.");
    }

    const HFONT font = reinterpret_cast<HFONT>(GetStockObject(DEFAULT_GUI_FONT));
    for (HWND control : { m_startupTitle, m_startupExplanation, m_startupStatus, m_startupPercent })
    {
        SendMessageW(control, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
    }
    SendMessageW(m_startupProgress, PBM_SETRANGE32, 0, 100);
    SendMessageW(m_startupProgress, PBM_SETPOS, 0, 0);
    m_startupActive = true;
    layoutStartupControls(m_clientWidth, m_clientHeight);
}

void App::layoutStartupControls(int width, int height)
{
    if (!m_startupActive)
    {
        return;
    }

    constexpr int margin = 28;
    constexpr int titleHeight = 24;
    constexpr int explanationHeight = 22;
    constexpr int statusHeight = 22;
    constexpr int progressHeight = 24;
    constexpr int percentWidth = 54;
    constexpr int gap = 10;
    const int contentWidth = std::max(width - 2 * margin, 160);
    const int blockHeight = titleHeight + explanationHeight + gap + statusHeight + gap + progressHeight;
    const int top = std::max((height - blockHeight) / 2, margin);

    MoveWindow(m_startupTitle, margin, top, contentWidth, titleHeight, TRUE);
    MoveWindow(m_startupExplanation, margin, top + titleHeight,
        contentWidth, explanationHeight, TRUE);
    MoveWindow(m_startupStatus, margin, top + titleHeight + explanationHeight + gap,
        std::max(contentWidth - percentWidth - gap, 80), statusHeight, TRUE);
    MoveWindow(m_startupPercent, margin + contentWidth - percentWidth,
        top + titleHeight + explanationHeight + gap, percentWidth, statusHeight, TRUE);
    MoveWindow(m_startupProgress, margin,
        top + titleHeight + explanationHeight + gap + statusHeight + gap,
        contentWidth, progressHeight, TRUE);
}

void App::pumpStartupMessages()
{
    MSG msg = {};
    while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
    {
        if (msg.message == WM_QUIT)
        {
            m_running = false;
            break;
        }
        TranslateMessage(&msg);
        DispatchMessageW(&msg);
    }
    if (!m_running)
    {
        throw StartupCancelled{};
    }
}

void App::updateStartupProgress(int percent, const std::wstring& status)
{
    if (!m_startupActive)
    {
        return;
    }

    pumpStartupMessages();
    const int newPercent = std::max(m_startupPercentValue, std::clamp(percent, 0, 100));
    const bool changed = newPercent != m_startupPercentValue || status != m_startupStatusValue;
    m_startupPercentValue = newPercent;
    if (changed)
    {
        m_startupStatusValue = status;
        SetWindowTextW(m_startupStatus, status.c_str());
        const std::wstring percentText = std::to_wstring(m_startupPercentValue) + L"%";
        SetWindowTextW(m_startupPercent, percentText.c_str());
        SendMessageW(m_startupProgress, PBM_SETPOS,
            static_cast<WPARAM>(m_startupPercentValue), 0);
        RedrawWindow(m_hwnd, nullptr, nullptr,
            RDW_INVALIDATE | RDW_UPDATENOW | RDW_ALLCHILDREN);
    }
    pumpStartupMessages();
}

void App::destroyStartupControls()
{
    m_startupActive = false;
    for (HWND* control : { &m_startupTitle, &m_startupExplanation, &m_startupStatus,
                           &m_startupProgress, &m_startupPercent })
    {
        if (*control)
        {
            DestroyWindow(*control);
            *control = nullptr;
        }
    }
    InvalidateRect(m_hwnd, nullptr, TRUE);
}

void App::updateClientSize()
{
    RECT client = {};
    if (GetClientRect(m_hwnd, &client))
    {
        m_clientWidth = static_cast<int>(std::max(client.right - client.left, 1L));
        m_clientHeight = static_cast<int>(std::max(client.bottom - client.top, 1L));
    }
}

TetScene App::loadScene()
{
    TetScene scene;
    updateStartupProgress(4, L"Loading the clipped tet mini-mesh OBJ...");
    scene.miniMeshes = loadCombinedMiniMeshObj(
        m_options.miniMeshPath,
        [this]() { pumpStartupMessages(); });
    updateStartupProgress(15, L"Clipped tet mini-mesh geometry loaded.");
    if (!m_options.gltfPath.empty())
    {
        updateStartupProgress(17, L"Loading GLB/GLTF material and normal-map metadata...");
        scene.gltfMaterials = loadGltfNormalMapPackage(
            m_options.gltfPath,
            [this]() { pumpStartupMessages(); });
        updateStartupProgress(22, L"GLB/GLTF material metadata loaded.");
    }
    else
    {
        updateStartupProgress(22, L"No GLB/GLTF package requested; using OBJ shading data.");
    }

    // Expand cage-list files before deciding which cage is the rest cage.
    // When --rest-cage is omitted, the first expanded playback cage is used
    // both as the reference cage for BLAS-local transforms and as the first
    // visible playback frame.
    for (const std::wstring& listPath : m_options.cageListFiles)
    {
        updateStartupProgress(24, L"Expanding the cage keyframe list...");
        std::vector<std::wstring> list = loadCageListFile(listPath);
        m_options.cageKeyframePaths.insert(m_options.cageKeyframePaths.end(), list.begin(), list.end());
    }

    if (m_options.restCagePath.empty())
    {
        if (m_options.cageKeyframePaths.empty())
        {
            throw std::runtime_error("No rest cage could be inferred. Provide --rest-cage or at least one --cage/--cage-list entry.");
        }
        updateStartupProgress(27, L"Loading the inferred rest tet cage...");
        scene.restCage = loadTetCageObj(
            m_options.cageKeyframePaths.front(),
            [this]() { pumpStartupMessages(); });
    }
    else
    {
        updateStartupProgress(27, L"Loading the rest tet cage...");
        scene.restCage = loadTetCageObj(
            m_options.restCagePath,
            [this]() { pumpStartupMessages(); });
    }

    if (m_options.cageKeyframePaths.empty())
    {
        // Static fallback: an explicit --rest-cage can be viewed without
        // separately listing it as a --cage keyframe.
        scene.cageFrames.push_back(scene.restCage);
    }
    else
    {
        const size_t frameCount = m_options.cageKeyframePaths.size();
        for (size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex)
        {
            const int percent = 31 + static_cast<int>((9u * frameIndex) / std::max<size_t>(frameCount, 1u));
            std::wostringstream status;
            status << L"Loading tet-cage keyframe " << (frameIndex + 1u)
                   << L" of " << frameCount << L"...";
            updateStartupProgress(percent, status.str());
            const std::wstring& cagePath = m_options.cageKeyframePaths[frameIndex];
            TetCage frame = loadTetCageObj(
                cagePath,
                [this]() { pumpStartupMessages(); });
            if (frame.tetrahedra.empty())
            {
                frame.tetrahedra = scene.restCage.tetrahedra;
            }
            scene.cageFrames.push_back(std::move(frame));
        }
    }
    updateStartupProgress(40, L"All scene input files loaded.");
    return scene;
}

CagePlaybackPose App::currentPlaybackPose() const
{
    const size_t count = m_renderer.scene().cageFrames.size();
    if (count == 0u)
    {
        return {};
    }
    return poseFromLinearPosition(m_playbackPosition, count, m_options.loopMode);
}

void App::updateFrameTiming()
{
    const auto now = std::chrono::steady_clock::now();
    float deltaSeconds = 0.0f;
    if (m_lastFrameTime.time_since_epoch().count() != 0)
    {
        deltaSeconds = static_cast<float>(std::chrono::duration<double>(now - m_lastFrameTime).count());
    }
    m_lastFrameTime = now;

    m_camera.update(deltaSeconds);

    if (!m_paused)
    {
        const size_t count = m_renderer.scene().cageFrames.size();
        m_playbackPosition += static_cast<double>(deltaSeconds) * playbackStepsPerSecond(m_options, count);
    }
}

void App::togglePause()
{
    m_paused = !m_paused;
}

LRESULT CALLBACK App::windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
{
    App* app = nullptr;
    if (message == WM_NCCREATE)
    {
        CREATESTRUCTW* cs = reinterpret_cast<CREATESTRUCTW*>(lParam);
        app = reinterpret_cast<App*>(cs->lpCreateParams);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(app));
    }
    else
    {
        app = reinterpret_cast<App*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    }

    if (app)
    {
        return app->handleMessage(hwnd, message, wParam, lParam);
    }
    return DefWindowProcW(hwnd, message, wParam, lParam);
}

LRESULT App::handleMessage(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
{
    switch (message)
    {
    case WM_DESTROY:
        m_running = false;
        PostQuitMessage(0);
        return 0;

    case WM_KEYDOWN:
        if (wParam == VK_ESCAPE)
        {
            DestroyWindow(hwnd);
            return 0;
        }
        if (wParam == VK_SPACE || wParam == 'P')
        {
            // Avoid toggling repeatedly while Windows is generating key-repeat
            // messages for a held Space/P key.
            if ((lParam & (1 << 30)) == 0)
            {
                togglePause();
            }
            return 0;
        }
        if (m_camera.onKeyDown(wParam))
        {
            return 0;
        }
        break;

    case WM_KEYUP:
        if (m_camera.onKeyUp(wParam))
        {
            return 0;
        }
        break;

    case WM_RBUTTONDOWN:
        SetCapture(hwnd);
        m_camera.onMouseButtonDown(GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam));
        return 0;

    case WM_RBUTTONUP:
        m_camera.onMouseButtonUp();
        ReleaseCapture();
        return 0;

    case WM_CAPTURECHANGED:
        m_camera.onMouseButtonUp();
        return 0;

    case WM_MOUSEMOVE:
        if (m_camera.onMouseMove(GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam)))
        {
            return 0;
        }
        break;

    case WM_MOUSEWHEEL:
        m_camera.onMouseWheel(GET_WHEEL_DELTA_WPARAM(wParam));
        return 0;

    case WM_SIZE:
        if (wParam != SIZE_MINIMIZED)
        {
            m_clientWidth = std::max(static_cast<int>(LOWORD(lParam)), 1);
            m_clientHeight = std::max(static_cast<int>(HIWORD(lParam)), 1);
            layoutStartupControls(m_clientWidth, m_clientHeight);
            if (m_rendererReady && m_d3d.device())
            {
                m_d3d.resize(hwnd, m_clientWidth, m_clientHeight);
                m_renderer.resize(m_clientWidth, m_clientHeight);
                m_camera.resize(m_clientWidth, m_clientHeight);
            }
        }
        return 0;
    default:
        break;
    }
    return DefWindowProcW(hwnd, message, wParam, lParam);
}
}
