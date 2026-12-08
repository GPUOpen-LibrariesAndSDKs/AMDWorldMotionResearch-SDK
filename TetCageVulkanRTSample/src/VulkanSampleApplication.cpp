// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Owns the native startup progress UI and maps wrap, ping-pong, or clamped
// keyframe time into the shared Vulkan rendering/presentation backend.

#include "VulkanSampleApplication.h"
#include "../../utilities/WindowUtilities.h"

#include "KeyframeSceneLoader.h"
#include "SceneLoader.h"
#include "StartupProgress.h"
#include "VulkanSampleDiagnostics.h"
#include "VulkanSampleCameraInput.h"
#include "VulkanPlatform.h"

#include <commctrl.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

namespace
{
constexpr wchar_t WindowClassName[] =
    L"TetCageVulkanRTSampleWindow";

class StartupCancelled final : public std::exception
{
public:
    const char* what() const noexcept override
    {
        return "Startup cancelled";
    }
};

class VulkanSampleApplication
{
public:
    VulkanSampleApplication(
        HINSTANCE instance,
        const VulkanSampleConfig& config)
        : m_instance(instance), m_config(config)
    {
    }

    ~VulkanSampleApplication()
    {
        m_cameraInput.suspend();
        m_platform.reset();
        if (m_window && IsWindow(m_window))
            DestroyWindow(m_window);
    }

    int run()
    {
        createWindow();
        const StartupProgressCallback progress =
            [this](float value, const char* status)
            {
                updateStartupProgress(value, status);
            };

        reportStartupProgress(
            progress, 0.00f, "Preparing Vulkan sample startup");
        m_scene = std::make_unique<TetCageScene>(loadKeyframeScene(
            m_config,
            mapStartupProgress(progress, 0.02f, 0.61f)));

        const auto currentCageVertices =
            sampleCageVertices(*m_scene, 0.0f);
        vulkanSampleDiagnostics().log("Loaded scene: " + sceneStats(*m_scene));
        vulkanSampleDiagnostics().log("Sampled cage vertices at t=0: " +
            std::to_string(currentCageVertices.size()));

        reportStartupProgress(
            progress, 0.62f, "Asset data ready; starting Vulkan platform setup");
        m_platform = std::make_unique<VulkanPlatform>();
        const VulkanPlatformOptions platformOptions{
            m_config.gpuIndex,
            m_config.enableValidation,
            m_config.enableVsync,
            m_config.enableShadows};
        m_platform->initialize(
            m_window,
            platformOptions,
            *m_scene,
            mapStartupProgress(progress, 0.63f, 0.96f));

        // WM_SIZE messages are intentionally ignored by the platform while it
        // is under construction. Request one reconciliation before the first
        // present so that the swapchain matches the latest client rectangle.
        m_platform->requestResize();
        reportStartupProgress(
            progress, 0.97f, "Tracing and presenting the first Vulkan frame");
        const float initialTime = playbackTime(0.0f);
        while (!m_platform->drawFrame(*m_scene, initialTime, initialTime))
        {
            pumpMessages();
            if (m_minimized) WaitMessage();
        }
        reportStartupProgress(
            progress, 1.00f, "Ready - Vulkan cage-keyframe rays are presenting");

        vulkanSampleDiagnostics().log("Vulkan platform: " + m_platform->summary());
        destroyStartupControls();
        m_cameraInput.initialize(m_window, m_platform->camera());
        if (GetForegroundWindow() == m_window) SetFocus(m_window);
        m_platformReady = true;
        vulkanSampleDiagnostics().log("Camera: RMB look; WASD move; Q/E down/up; Shift 4x; R/Home reset; Esc release mouse.");
        m_animationStart = std::chrono::steady_clock::now();
        m_previousPresentedTime = initialTime;
        m_platform->requestResize();
        updateWindowTitle();
        if (m_config.frameCount != 0 &&
            m_platform->presentedFrameCount() >= m_config.frameCount)
        {
            m_exitRequested = true;
        }

        bool quit = false;
        while (!quit && !m_exitRequested)
        {
            MSG message{};
            while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE))
            {
                if (message.message == WM_QUIT)
                {
                    quit = true;
                    break;
                }
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
            if (quit || m_exitRequested) break;
            if (m_minimized)
            {
                WaitMessage();
                continue;
            }

            const float elapsedTime = std::chrono::duration<float>(
                std::chrono::steady_clock::now() - m_animationStart).count();
            const float currentTime = playbackTime(elapsedTime);
            if (m_cameraInput.update())
                m_platform->setCamera(m_cameraInput.camera());
            if (m_platform->drawFrame(
                    *m_scene,
                    currentTime,
                    m_previousPresentedTime))
            {
                m_previousPresentedTime = currentTime;
                if (m_config.frameCount != 0 &&
                    m_platform->presentedFrameCount() >= m_config.frameCount)
                {
                    m_exitRequested = true;
                }
            }
        }

        m_cameraInput.suspend();
        m_platform->waitIdle();
        m_platform.reset();
        if (m_window && IsWindow(m_window))
            DestroyWindow(m_window);
        m_window = nullptr;
        return 0;
    }

private:
    template<class Application>
    friend LRESULT sample_utilities::windows::vulkanWindowProc(HWND, UINT, WPARAM, LPARAM);
    template<class Application>
    friend LRESULT sample_utilities::windows::handleVulkanMessage(Application&, HWND, UINT, WPARAM, LPARAM);

    static LRESULT CALLBACK windowProc(
        HWND window,
        UINT message,
        WPARAM wparam,
        LPARAM lparam)
    {
        return sample_utilities::windows::vulkanWindowProc<VulkanSampleApplication>(window, message, wparam, lparam);
    }

    LRESULT handleMessage(
        HWND window,
        UINT message,
        WPARAM wparam,
        LPARAM lparam)
    {
        return sample_utilities::windows::handleVulkanMessage(*this, window, message, wparam, lparam);
    }

    void createWindow()
    {
        INITCOMMONCONTROLSEX commonControls{};
        commonControls.dwSize = sizeof(commonControls);
        commonControls.dwICC = ICC_PROGRESS_CLASS;
        if (!InitCommonControlsEx(&commonControls))
            throw std::runtime_error(
                "InitCommonControlsEx failed for startup progress controls.");

        WNDCLASSEXW windowClass{};
        windowClass.cbSize = sizeof(windowClass);
        windowClass.lpfnWndProc = windowProc;
        windowClass.hInstance = m_instance;
        windowClass.hCursor = LoadCursorW(nullptr, IDC_ARROW);
        windowClass.hbrBackground = GetSysColorBrush(COLOR_WINDOW);
        windowClass.lpszClassName = WindowClassName;
        if (!RegisterClassExW(&windowClass) &&
            GetLastError() != ERROR_CLASS_ALREADY_EXISTS)
        {
            throw std::runtime_error("RegisterClassExW failed.");
        }

        RECT rectangle{
            0,
            0,
            static_cast<LONG>(m_config.width),
            static_cast<LONG>(m_config.height)
        };
        if (!AdjustWindowRect(&rectangle, WS_OVERLAPPEDWINDOW, FALSE))
            throw std::runtime_error("AdjustWindowRect failed.");

        m_window = CreateWindowExW(
            0,
            WindowClassName,
            L"Tet Cage Vulkan RT Sample",
            WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            rectangle.right - rectangle.left,
            rectangle.bottom - rectangle.top,
            nullptr,
            nullptr,
            m_instance,
            this);
        if (!m_window)
            throw std::runtime_error("CreateWindowExW failed.");

        createStartupControls();
        ShowWindow(m_window, SW_SHOWDEFAULT);
        UpdateWindow(m_window);
    }

    void createStartupControls()
    {
        m_heading = CreateWindowExW(
            0,
            L"STATIC",
            L"Initializing renderer: loading assets and creating GPU resources...",
            WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_LEFT,
            0, 0, 0, 0,
            m_window,
            nullptr,
            m_instance,
            nullptr);
        m_explanation = CreateWindowExW(
            0,
            L"STATIC",
            L"Initialization runs each time you launch the sample.",
            WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_LEFT,
            0, 0, 0, 0,
            m_window,
            nullptr,
            m_instance,
            nullptr);
        m_status = CreateWindowExW(
            0,
            L"STATIC",
            L"0% - Preparing startup",
            WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | SS_LEFT,
            0, 0, 0, 0,
            m_window,
            nullptr,
            m_instance,
            nullptr);
        m_progressBar = CreateWindowExW(
            0,
            PROGRESS_CLASSW,
            L"Startup progress",
            WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | PBS_SMOOTH,
            0, 0, 0, 0,
            m_window,
            nullptr,
            m_instance,
            nullptr);
        if (!m_heading || !m_explanation || !m_status || !m_progressBar)
            throw std::runtime_error(
                "Cannot create native startup progress controls.");

        const HFONT font = reinterpret_cast<HFONT>(
            GetStockObject(DEFAULT_GUI_FONT));
        for (HWND control : {m_heading, m_explanation, m_status})
            SendMessageW(
                control, WM_SETFONT, reinterpret_cast<WPARAM>(font), TRUE);
        SendMessageW(m_progressBar, PBM_SETRANGE32, 0, 1000);
        SendMessageW(m_progressBar, PBM_SETPOS, 0, 0);
        layoutStartupControls();
    }

    void layoutStartupControls()
    {
        sample_utilities::windows::layoutStartupControls(m_window, m_heading, m_explanation, m_status, m_progressBar);
    }

    void updateStartupProgress(float value, const char* status)
    {
        m_startupProgress = std::max(
            m_startupProgress,
            std::clamp(value, 0.0f, 1.0f));
        const int progressValue = static_cast<int>(
            std::lround(m_startupProgress * 1000.0f));
        const int percentage = static_cast<int>(
            std::lround(m_startupProgress * 100.0f));
        std::ostringstream label;
        label << percentage << "% - " << (status ? status : "Working");
        const std::string statusText = label.str();

        if (percentage != m_lastProgressPercentage ||
            statusText != m_lastStatus)
        {
            SetWindowTextA(m_status, statusText.c_str());
            SendMessageW(m_progressBar, PBM_SETPOS, progressValue, 0);
            std::ostringstream title;
            title << "Tet Cage Vulkan RT Sample - startup "
                  << percentage << '%';
            SetWindowTextA(m_window, title.str().c_str());
            RedrawWindow(
                m_window,
                nullptr,
                nullptr,
                RDW_INVALIDATE | RDW_UPDATENOW | RDW_ALLCHILDREN);
            m_lastProgressPercentage = percentage;
            m_lastStatus = statusText;
        }
        // UI status may change at the same percent; diagnostic records may not.
        vulkanSampleDiagnostics().progress(percentage, status);
        pumpMessages();
    }

    void pumpMessages()
    {
        MSG message{};
        while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE))
        {
            if (message.message == WM_QUIT)
                m_exitRequested = true;
            else
            {
                TranslateMessage(&message);
                DispatchMessageW(&message);
            }
        }
        if (m_exitRequested || !m_window || !IsWindow(m_window))
            throw StartupCancelled();
    }

    void destroyStartupControls()
    {
        for (HWND control :
             {m_progressBar, m_status, m_explanation, m_heading})
        {
            if (control && IsWindow(control)) DestroyWindow(control);
        }
        m_progressBar = nullptr;
        m_status = nullptr;
        m_explanation = nullptr;
        m_heading = nullptr;
        InvalidateRect(m_window, nullptr, FALSE);
    }

    void updateWindowTitle()
    {
        std::ostringstream title;
        title << "Tet Cage Vulkan RT Sample - keyframe affine ray tracing - "
              << "RMB look | WASD move | Q/E down/up | Shift fast | R reset - "
              << m_platform->summary();
        SetWindowTextA(m_window, title.str().c_str());
    }

    float playbackTime(float elapsedSeconds) const
    {
        const std::size_t frameCount = m_scene
            ? m_scene->cageAnimation.frames.size() : 0u;
        if (frameCount <= 1u) return 0.0f;

        const double oneWayIntervals = static_cast<double>(frameCount - 1u);
        double intervalsPerSecond = m_config.playbackFps;
        if (m_config.playbackDurationSeconds > 0.0)
        {
            const double intervalCount =
                m_config.loopMode == KeyframeLoopMode::Wrap
                ? static_cast<double>(frameCount)
                : oneWayIntervals;
            intervalsPerSecond = intervalCount /
                m_config.playbackDurationSeconds;
        }
        double position = static_cast<double>(m_config.startFrame) +
            static_cast<double>(elapsedSeconds) * intervalsPerSecond;
        if (m_config.loopMode == KeyframeLoopMode::Wrap)
        {
            const double period = static_cast<double>(frameCount);
            position = std::fmod(position, period);
        }
        else if (m_config.loopMode == KeyframeLoopMode::PingPong)
        {
            const double period = 2.0 * oneWayIntervals;
            position = std::fmod(position, period);
            if (position > oneWayIntervals) position = period - position;
        }
        else
        {
            position = std::min(position, oneWayIntervals);
        }
        return static_cast<float>(position / m_config.playbackFps);
    }

    HINSTANCE m_instance = nullptr;
    VulkanSampleConfig m_config;
    HWND m_window = nullptr;
    HWND m_heading = nullptr;
    HWND m_explanation = nullptr;
    HWND m_status = nullptr;
    HWND m_progressBar = nullptr;
    float m_startupProgress = 0.0f;
    int m_lastProgressPercentage = -1;
    std::string m_lastStatus;
    bool m_exitRequested = false;
    bool m_minimized = false;
    bool m_platformReady = false;
    std::chrono::steady_clock::time_point m_animationStart{};
    float m_previousPresentedTime = 0.0f;
    std::unique_ptr<TetCageScene> m_scene;
    std::unique_ptr<VulkanPlatform> m_platform;
    VulkanSampleCameraInput m_cameraInput;
};
} // namespace

int runVulkanSampleApplication(
    HINSTANCE instance,
    const VulkanSampleConfig& config)
{
    VulkanSampleApplication application(instance, config);
    try
    {
        return application.run();
    }
    catch (const StartupCancelled&)
    {
        return 0;
    }
}
