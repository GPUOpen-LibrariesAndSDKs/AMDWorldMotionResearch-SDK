// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// App is the sample application's coordinator. It owns the window, command-line
// options, camera controller, loaded scene, and renderer object. The class keeps
// main.cpp small by hiding platform event dispatch and continuous cage-playback
// timing behind run(), handleMessage(), and currentPlaybackPose().
// -----------------------------------------------------------------------------

#include "CameraController.h"
#include "CommandLine.h"
#include "D3D12Context.h"
#include "DxrRenderer.h"
#include "SceneData.h"

#include <Windows.h>

#include <chrono>
#include <string>

namespace tetdxr
{
    class App
    {
    public:
        App(HINSTANCE instance, int showCommand, CommandLineOptions options);
        int run();

    private:
        static LRESULT CALLBACK windowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam);
        LRESULT handleMessage(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam);

        void createWindow();
        void createStartupControls();
        void layoutStartupControls(int width, int height);
        void updateStartupProgress(int percent, const std::wstring& status);
        void destroyStartupControls();
        void pumpStartupMessages();
        void updateClientSize();
        TetScene loadScene();
        CagePlaybackPose currentPlaybackPose() const;
        void updateFrameTiming();
        void togglePause();

        HINSTANCE m_instance = nullptr;
        int m_showCommand = SW_SHOWNORMAL;
        HWND m_hwnd = nullptr;
        HWND m_startupTitle = nullptr;
        HWND m_startupExplanation = nullptr;
        HWND m_startupStatus = nullptr;
        HWND m_startupProgress = nullptr;
        HWND m_startupPercent = nullptr;
        CommandLineOptions m_options;
        D3D12Context m_d3d;
        DxrRenderer m_renderer;
        bool m_running = true;
        bool m_startupActive = false;
        bool m_rendererReady = false;
        int m_startupPercentValue = 0;
        std::wstring m_startupStatusValue;
        int m_clientWidth = 1;
        int m_clientHeight = 1;
        bool m_paused = false;
        CameraController m_camera;
        double m_playbackPosition = 0.0;
        std::chrono::steady_clock::time_point m_lastFrameTime;
    };
}
