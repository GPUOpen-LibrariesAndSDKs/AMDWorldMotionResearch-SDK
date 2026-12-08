// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Windows GUI entry: shared Unicode CLI, scrollable help, diagnostics, and
// exception handling. The process does not allocate or attach a console.

#include "VulkanSampleConfig.h"
#include "VulkanSampleApplication.h"
#include "VulkanSampleGui.h"

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int)
{
    return vulkan_sample_gui::runEntry(
        instance, L"SkinnedTetCageVulkanRTSample",
        parseVulkanSampleCommandLine, vulkanSampleUsageText,
        runVulkanSampleApplication);
}
