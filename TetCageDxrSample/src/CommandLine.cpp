// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Parses the DXR sample command line. The parser expands repeated --cage entries
// and --cage-list files, resolves the optional --rest-cage convention, validates
// playback timing and loop modes, and leaves the rest of the app with a typed
// CommandLineOptions struct rather than raw strings.
// -----------------------------------------------------------------------------
#include "CommandLine.h"

#include <Windows.h>
#include <shellapi.h>

#include <stdexcept>
#include <string>

namespace tetdxr
{
namespace
{
    std::wstring requireValue(int& i, int argc, wchar_t** argv, const wchar_t* optionName)
    {
        if (i + 1 >= argc)
        {
            (void)optionName;
            throw std::runtime_error("Missing value for command-line option.");
        }
        ++i;
        return argv[i];
    }

    int toInt(const std::wstring& value, const char* name)
    {
        try { return std::stoi(value); }
        catch (...) { throw std::runtime_error(std::string("Invalid integer value for ") + name); }
    }

    double toDouble(const std::wstring& value, const char* name)
    {
        try { return std::stod(value); }
        catch (...) { throw std::runtime_error(std::string("Invalid floating point value for ") + name); }
    }

    PlaybackLoopMode parseLoopMode(const std::wstring& value)
    {
        if (value == L"wrap" || value == L"loop")
        {
            return PlaybackLoopMode::Wrap;
        }
        if (value == L"pingpong" || value == L"ping-pong" || value == L"ping_pong")
        {
            return PlaybackLoopMode::PingPong;
        }
        if (value == L"once" || value == L"clamp" || value == L"no-loop")
        {
            return PlaybackLoopMode::Once;
        }
        throw std::runtime_error("Invalid value for --loop-mode. Expected wrap, pingpong, or once.");
    }
}

CommandLineOptions parseCommandLine(const wchar_t* commandLine)
{
    int argc = 0;
    wchar_t** argv = CommandLineToArgvW(commandLine, &argc);
    if (!argv)
    {
        throw std::runtime_error("CommandLineToArgvW failed.");
    }

    CommandLineOptions options;

    for (int i = 1; i < argc; ++i)
    {
        const std::wstring arg = argv[i];
        if (arg == L"--help" || arg == L"-h" || arg == L"/?")
        {
            options.showHelp = true;
        }
        else if (arg == L"--mini-mesh" || arg == L"--combined-mini-mesh")
        {
            options.miniMeshPath = requireValue(i, argc, argv, arg.c_str());
        }
        else if (arg == L"--gltf" || arg == L"--glb" || arg == L"--source-gltf")
        {
            options.gltfPath = requireValue(i, argc, argv, arg.c_str());
        }
        else if (arg == L"--rest-cage" || arg == L"--source-cage")
        {
            options.restCagePath = requireValue(i, argc, argv, arg.c_str());
        }
        else if (arg == L"--cage" || arg == L"--cage-keyframe")
        {
            options.cageKeyframePaths.push_back(requireValue(i, argc, argv, arg.c_str()));
        }
        else if (arg == L"--cage-list")
        {
            options.cageListFiles.push_back(requireValue(i, argc, argv, arg.c_str()));
        }
        else if (arg == L"--width")
        {
            options.width = toInt(requireValue(i, argc, argv, arg.c_str()), "--width");
        }
        else if (arg == L"--height")
        {
            options.height = toInt(requireValue(i, argc, argv, arg.c_str()), "--height");
        }
        else if (arg == L"--fps")
        {
            options.playbackFps = toDouble(requireValue(i, argc, argv, arg.c_str()), "--fps");
        }
        else if (arg == L"--playback-seconds" ||
                 arg == L"--playback-duration" ||
                 arg == L"--cycle-seconds" ||
                 arg == L"--seconds-per-cycle")
        {
            options.playbackDurationSeconds = toDouble(requireValue(i, argc, argv, arg.c_str()), "--playback-seconds");
        }
        else if (arg == L"--loop-mode")
        {
            options.loopMode = parseLoopMode(requireValue(i, argc, argv, arg.c_str()));
        }
        else if (arg == L"--ping-pong" || arg == L"--pingpong")
        {
            options.loopMode = PlaybackLoopMode::PingPong;
        }
        else if (arg == L"--wrap" || arg == L"--wrap-loop" || arg == L"--loop")
        {
            options.loopMode = PlaybackLoopMode::Wrap;
        }
        else if (arg == L"--frame")
        {
            options.startFrame = toInt(requireValue(i, argc, argv, arg.c_str()), "--frame");
        }
        else if (arg == L"--no-loop")
        {
            options.loopMode = PlaybackLoopMode::Once;
        }
        else if (arg == L"--debug")
        {
            options.enableDebugLayer = true;
        }
        else
        {
            LocalFree(argv);
            throw std::runtime_error("Unknown command-line option. Use --help for usage.");
        }
    }

    LocalFree(argv);

    if (!options.showHelp)
    {
        if (options.miniMeshPath.empty())
        {
            throw std::runtime_error("Missing --mini-mesh combined OBJ path.");
        }
        if (options.restCagePath.empty() &&
            options.cageKeyframePaths.empty() &&
            options.cageListFiles.empty())
        {
            throw std::runtime_error("Missing cage input. Provide --rest-cage for a static scene, or provide at least one --cage/--cage-list entry so the first cage can be used as the rest cage.");
        }
        if (options.width <= 0 || options.height <= 0)
        {
            throw std::runtime_error("--width and --height must be positive.");
        }
        if (options.playbackFps <= 0.0)
        {
            throw std::runtime_error("--fps must be positive.");
        }
        if (options.playbackDurationSeconds < 0.0)
        {
            throw std::runtime_error("--playback-seconds must be positive when supplied.");
        }
    }

    return options;
}

void printUsage()
{
    MessageBoxW(
        nullptr,
        L"TetCageDxrSample\n\n"
        L"Required:\n"
        L"  --mini-mesh FILE        Combined clipped mini-mesh OBJ.\n"
        L"  --cage FILE             Add a tet-cage keyframe. Can be repeated.\n"
        L"                          If --rest-cage is omitted, the first cage is also the rest cage.\n"
        L"  --cage-list FILE        Text file with one cage OBJ per line. Also participates in rest-cage inference.\n\n"
        L"Optional reference cage:\n"
        L"  --rest-cage FILE        Rest/source tet cage OBJ with v and t records.\n"
        L"                          Use this when playback starts after frame 0, or for a static rest-cage view.\n\n"
        L"Optional matching source asset:\n"
        L"  --gltf FILE             Matching source GLB/GLTF used by OBJ fm material indices.\n"
        L"  --glb FILE              Alias for --gltf. Enables external tangent-space normal PNGs.\n"
        L"                          The OBJ must carry vt/tg/fm (and optional tf) records.\n\n"
        L"Animation:\n"
        L"  --fps F                 Cage-keyframe intervals per second. Default 24. Used unless --playback-seconds is set.\n"
        L"                          Playback is tweened between bracketing tet-cage keyframes on the GPU.\n"
        L"  --playback-seconds S    Duration control. Overrides --fps.\n"
        L"                          wrap: one complete cycle including last->first takes S seconds.\n"
        L"                          pingpong/once: first->last takes S seconds; ping-pong return also takes S.\n"
        L"  --loop-mode MODE        wrap, pingpong, or once. Default wrap.\n"
        L"  --ping-pong             Shortcut for --loop-mode pingpong.\n"
        L"  --wrap                  Shortcut for --loop-mode wrap.\n"
        L"  --no-loop               Shortcut for --loop-mode once.\n"
        L"  --frame N               Initial frame index.\n\n"
        L"Window / diagnostics:\n"
        L"  --width N               Window width. Default 1280.\n"
        L"  --height N              Window height. Default 720.\n"
        L"  --debug                 Enable D3D12 debug layer when available.\n"
        L"  --help                  Show this message.\n\n"
        L"Motion output:\n"
        L"  The ray-tracing pass writes R32G32_FLOAT normalized-UV motion as\n"
        L"  projectedPreviousWorld - projectedCurrentWorld. A TAA pass samples\n"
        L"  history at currentUv + motion.\n\n"
        L"Runtime controls:\n"
        L"  Right mouse drag        Look around.\n"
        L"  W/S/A/D                Move forward/back/left/right.\n"
        L"  Q/E                    Move down/up.\n"
        L"  Arrow keys             Keyboard look.\n"
        L"  Shift                  Faster movement.\n"
        L"  Mouse wheel            Dolly camera forward/backward.\n"
        L"  R                      Reset camera to the scene.\n"
        L"  Space or P             Pause/unpause animation.\n",
        L"TetCageDxrSample usage",
        MB_OK);
}
}
