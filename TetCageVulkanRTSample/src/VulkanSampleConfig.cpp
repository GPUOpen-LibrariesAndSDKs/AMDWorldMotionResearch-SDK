// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Parses the static/keyframe asset, playback, window, and Vulkan device
// options exposed by the separate matching-topology sample executable.

#include "VulkanSampleConfig.h"
#include "../../utilities/StringUtilities.h"
#include "../../SkinnedTetCageVulkanRTSample/src/VulkanShadowContract.h"

#include "Win32Util.h"

#include <sstream>
#include <stdexcept>

namespace
{
using sample_utilities::parseUnsigned;

std::string argumentToUtf8(const wchar_t* argument)
{
    return narrow(std::wstring(argument));
}



double parsePositive(const std::string& text, const char* option)
{
    std::size_t consumed = 0;
    double value = 0.0;
    try
    {
        value = std::stod(text, &consumed);
    }
    catch (const std::exception&)
    {
        throw std::runtime_error(
            std::string(option) + " expects a positive number.");
    }
    if (consumed != text.size() || !(value > 0.0))
        throw std::runtime_error(
            std::string(option) + " expects a positive number.");
    return value;
}

KeyframeLoopMode parseLoopMode(const std::string& value)
{
    if (value == "wrap" || value == "loop") return KeyframeLoopMode::Wrap;
    if (value == "pingpong" || value == "ping-pong" || value == "ping_pong")
        return KeyframeLoopMode::PingPong;
    if (value == "once" || value == "clamp" || value == "no-loop")
        return KeyframeLoopMode::Once;
    throw std::runtime_error(
        "--loop-mode expects wrap, pingpong, or once.");
}
} // namespace

std::string vulkanSampleUsageText()
{
    std::ostringstream output;
    output
        << "TetCageVulkanRTSample - Vulkan matching-topology cage-keyframe ray tracing\n\n"
        << "Usage:\n"
        << "  TetCageVulkanRTSample.exe --mini-mesh clipped.obj --cage frame0.obj [--cage frame1.obj ...] [options]\n\n"
        << "Asset options:\n"
        << "  --mini-mesh <path>      Combined clipped mini-mesh OBJ.\n"
        << "  --gltf <path>           Matching source GLB/GLTF for fm material indices.\n"
        << "  --glb, --source-gltf    Aliases; source animations do not control playback.\n"
        << "  --rest-cage <path>      Optional rest/reference cage OBJ.\n"
        << "  --cage <path>           Cage keyframe OBJ; repeat in playback order.\n"
        << "  --cage-list <path>      Text file containing one cage OBJ path per line.\n"
        << "                          If --rest-cage is omitted, the first keyframe\n"
        << "                          is also the rest/reference cage.\n\n"
        << "Playback options:\n"
        << "  --fps <value>           Keyframe intervals per second. Default: 24.\n"
        << "  --playback-seconds <s>  Wrap-cycle or one-way duration; overrides --fps.\n"
        << "  --loop-mode <mode>      wrap, pingpong, or once. Default: wrap.\n"
        << "  --ping-pong             Shortcut for --loop-mode pingpong.\n"
        << "  --wrap                  Shortcut for --loop-mode wrap.\n"
        << "  --no-loop               Shortcut for --loop-mode once.\n"
        << "  --frame <n>             Initial keyframe index. Default: 0.\n\n"
        << "Window and Vulkan options:\n"
        << "  --width <pixels>        Initial client width. Default: 1280.\n"
        << "  --height <pixels>       Initial client height. Default: 720.\n"
        << "  --gpu-index <n>         Use physical device n from Vulkan enumeration.\n"
        << "  --validation            Require VK_LAYER_KHRONOS_validation.\n"
        << "  --no-validation         Disable validation, including in Debug builds.\n"
        << "  --vsync                 Use FIFO presentation (default).\n"
        << "  --shadows <on|off>     Hard directional shadows. Default: on.\n"
        << "  --no-vsync              Prefer mailbox, then immediate presentation.\n"
        << "  --frame-count <n>       Exit after n presented frames; 0 is interactive.\n"
        << "  --log-file <path>       Write UTF-8 diagnostics to this file (overwrite).\n"
        << "  --help                  Show help; with --log-file, export and exit.\n\n"
        << "Camera controls (after startup):\n"
        << "  Hold right mouse button  Look around with relative mouse movement.\n"
        << "  W/A/S/D                  Move forward/left/backward/right.\n"
        << "  Q/E                      Move down/up along the world vertical axis.\n"
        << "  Hold Shift               Move four times faster.\n"
        << "  R or Home                Reset the initial cage-framing view.\n"
        << "  Escape                   Release mouse capture and held movement.\n\n"
        << "All cage frames must preserve rest-cage vertex and tet topology. Cage\n"
        << "frames are uploaded once and interpolated into current/previous device-\n"
        << "local cage buffers by a Vulkan compute shader. Static per-tet BLASes\n"
        << "are instanced by the resulting affine transforms and one TLAS is updated\n"
        << "for each presented frame. Primary rays use glTF color/normal materials\n"
        << "and optional hard directional shadows.\n";
    return output.str();
}

VulkanSampleConfig parseVulkanSampleCommandLine(int argc, wchar_t** argv)
{
    VulkanSampleConfig config;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument = argumentToUtf8(argv[index]);
        auto next = [&](const char* option) -> std::string
        {
            if (index + 1 >= argc)
                throw std::runtime_error(
                    std::string("Missing value for ") + option);
            return argumentToUtf8(argv[++index]);
        };

        if (argument == "--help" || argument == "-h" || argument == "/?")
            config.helpRequested = true;
        else if (argument == "--mini-mesh" ||
                 argument == "--combined-mini-mesh" ||
                 argument == "--fragments")
            config.miniMeshObj = next("--mini-mesh");
        else if (argument == "--gltf" || argument == "--glb" || argument == "--source-gltf")
        {
            config.gltfFile = next("--gltf");
            if (config.gltfFile.empty()) throw std::runtime_error("--gltf requires a non-empty path.");
        }
        else if (argument == "--rest-cage" || argument == "--source-cage")
            config.restCageObj = next("--rest-cage");
        else if (argument == "--cage" || argument == "--cage-keyframe")
            config.cageKeyframeObjs.push_back(next("--cage"));
        else if (argument == "--cage-list")
            config.cageListFiles.push_back(next("--cage-list"));
        else if (argument == "--fps")
            config.playbackFps = parsePositive(next("--fps"), "--fps");
        else if (argument == "--playback-seconds" ||
                 argument == "--playback-duration" ||
                 argument == "--cycle-seconds" ||
                 argument == "--seconds-per-cycle")
        {
            config.playbackDurationSeconds = parsePositive(
                next("--playback-seconds"), "--playback-seconds");
        }
        else if (argument == "--loop-mode")
            config.loopMode = parseLoopMode(next("--loop-mode"));
        else if (argument == "--ping-pong" || argument == "--pingpong")
            config.loopMode = KeyframeLoopMode::PingPong;
        else if (argument == "--wrap" || argument == "--loop")
            config.loopMode = KeyframeLoopMode::Wrap;
        else if (argument == "--no-loop")
            config.loopMode = KeyframeLoopMode::Once;
        else if (argument == "--frame")
            config.startFrame = parseUnsigned(
                next("--frame"), "--frame", 0, 1000000000);
        else if (argument == "--width")
            config.width = parseUnsigned(next("--width"), "--width", 320, 16384);
        else if (argument == "--height")
            config.height = parseUnsigned(next("--height"), "--height", 240, 16384);
        else if (argument == "--gpu-index")
            config.gpuIndex = parseUnsigned(
                next("--gpu-index"), "--gpu-index", 0, 1023);
        else if (argument == "--validation")
            config.enableValidation = true;
        else if (argument == "--no-validation")
            config.enableValidation = false;
        else if (argument == "--shadows")
        {
            config.enableShadows = VulkanShadows::parseEnabled(next("--shadows"));
        }
        else if (argument == "--vsync")
            config.enableVsync = true;
        else if (argument == "--no-vsync")
            config.enableVsync = false;
        else if (argument == "--log-file")
        {
            config.logFile = next("--log-file");
            if (config.logFile.empty())
                throw std::runtime_error("--log-file requires a nonempty path.");
        }
        else if (argument == "--frame-count")
            config.frameCount = parseUnsigned(
                next("--frame-count"), "--frame-count", 0, 1000000000);
        else
            throw std::runtime_error(
                "Unknown argument: " + argument + "\n\n" +
                vulkanSampleUsageText());
    }

    if (!config.helpRequested)
    {
        if (config.miniMeshObj.empty())
            throw std::runtime_error(
                "--mini-mesh is required.\n\n" + vulkanSampleUsageText());
        if (config.restCageObj.empty() &&
            config.cageKeyframeObjs.empty() && config.cageListFiles.empty())
        {
            throw std::runtime_error(
                "Provide --rest-cage or at least one --cage/--cage-list input.\n\n" +
                vulkanSampleUsageText());
        }
    }
    return config;
}
