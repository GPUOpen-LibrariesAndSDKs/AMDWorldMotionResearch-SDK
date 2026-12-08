// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared strict unsigned option parsing for both Vulkan front ends. Range checks and malformed-input diagnostics retain the original sample behavior.

#include "StringUtilities.h"
#include <sstream>
#include <stdexcept>
namespace sample_utilities
{
std::uint32_t parseUnsigned(
    const std::string& text,
    const char* option,
    std::uint32_t minimum,
    std::uint32_t maximum)
{
    std::size_t consumed = 0;
    unsigned long value = 0;
    try
    {
        value = std::stoul(text, &consumed);
    }
    catch (const std::exception&)
    {
        throw std::runtime_error(
            std::string(option) + " expects an unsigned integer.");
    }
    if (consumed != text.size() || value < minimum || value > maximum)
    {
        std::ostringstream message;
        message << option << " must be in [" << minimum << ", "
                << maximum << "].";
        throw std::runtime_error(message.str());
    }
    return static_cast<std::uint32_t>(value);
}
}
