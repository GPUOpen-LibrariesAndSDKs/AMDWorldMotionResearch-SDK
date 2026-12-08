// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include <cstdint>

// Reports the headers selected by CMake or Visual Studio. The platform layer
// separately checks the loader's runtime API version before instance creation.
std::uint32_t compiledVulkanHeaderVersion();
