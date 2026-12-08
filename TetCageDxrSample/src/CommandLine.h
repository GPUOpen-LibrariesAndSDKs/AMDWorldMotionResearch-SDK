// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// CommandLineOptions is the sample app's external control surface: scene inputs,
// rest-cage inference, window size, playback timing, loop mode, and debug-layer
// enablement. It is separate from rendering code so option behavior can be
// audited without reading D3D12 or shader code.
// -----------------------------------------------------------------------------

#include <string>
#include <vector>

namespace tetdxr
{
    enum class PlaybackLoopMode
    {
        Wrap,       // 0, 1, 2, ..., N-1, 0, ...
        PingPong,   // 0, 1, 2, ..., N-1, N-2, ..., 1, 0, ...
        Once        // 0, 1, 2, ..., N-1 and then hold on N-1
    };

    struct CommandLineOptions
    {
        std::wstring miniMeshPath;
        // Optional matching source glTF/GLB. Required only when `fm` material
        // provenance should resolve material constants/external normal maps.
        std::wstring gltfPath;
        // Optional. When empty, the first expanded --cage/--cage-list entry is used as the rest/reference cage.
        std::wstring restCagePath;
        std::vector<std::wstring> cageKeyframePaths;
        std::vector<std::wstring> cageListFiles;

        int width = 1280;
        int height = 720;
        // Frame-rate-based playback. Used when playbackDurationSeconds <= 0.
        // With tweening enabled, this is interpreted as cage-keyframe intervals
        // per second rather than hard frame switches per second.
        double playbackFps = 24.0;

        // Duration-based playback speed. A positive value overrides playbackFps.
        // For wrap mode this is the time for one complete cycle including the last-to-first segment.
        // For once and ping-pong modes this is the one-way time from the first to the last frame.
        double playbackDurationSeconds = 0.0;

        int startFrame = 0;
        PlaybackLoopMode loopMode = PlaybackLoopMode::Wrap;
        bool enableDebugLayer = false;
        bool showHelp = false;
    };

    CommandLineOptions parseCommandLine(const wchar_t* commandLine);
    void printUsage();
}
