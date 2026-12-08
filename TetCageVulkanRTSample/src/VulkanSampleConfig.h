// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

enum class KeyframeLoopMode
{
    Wrap,
    PingPong,
    Once
};

// Command-line surface for the matching-topology cage-keyframe Vulkan sample.
// The asset options intentionally mirror TetCageDxrSample where the Vulkan
// presentation backend has an equivalent feature.
struct VulkanSampleConfig
{
    std::string miniMeshObj;
    std::string restCageObj;
    std::string gltfFile;
    std::vector<std::string> cageKeyframeObjs;
    std::vector<std::string> cageListFiles;
    double playbackFps = 24.0;
    double playbackDurationSeconds = 0.0;
    std::uint32_t startFrame = 0;
    KeyframeLoopMode loopMode = KeyframeLoopMode::Wrap;
    std::uint32_t width = 1280;
    std::uint32_t height = 720;
    std::uint32_t frameCount = 0;
    std::optional<std::uint32_t> gpuIndex;
#if defined(_DEBUG)
    bool enableValidation = true;
#else
    bool enableValidation = false;
#endif
    bool enableVsync = true;
    bool enableShadows = true;
    bool helpRequested = false;
    std::string logFile;
};

VulkanSampleConfig parseVulkanSampleCommandLine(int argc, wchar_t** argv);
std::string vulkanSampleUsageText();
