// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable command-line numeric conversion shared by both Vulkan samples. This helper rejects incomplete conversions and values outside the configured option range.

#pragma once
#include <cstdint>
#include <string>
namespace sample_utilities
{
std::uint32_t parseUnsigned(
    const std::string& text,
    const char* option,
    std::uint32_t minimum,
    std::uint32_t maximum);
}
