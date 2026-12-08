// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Command line shared by the asset loader and the Vulkan platform layer.

#pragma once

#include <cstdint>
#include <optional>
#include <string>

struct VulkanSampleConfig
{
    std::string cageObj;
    std::string fragmentsObj;
    std::string gltfFile;
    std::string cageAnimationFile;
    int animationIndex = 0;
    bool allowMissingTextures = false;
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
