// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Native window, startup UI, asset-loading, and frame-loop entry point.

#pragma once

#include "VulkanSampleConfig.h"

#include <windows.h>

int runVulkanSampleApplication(
    HINSTANCE instance,
    const VulkanSampleConfig& config);
