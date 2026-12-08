// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Builder file writers share this directory preparation step. Create nested
// parents immediately before opening an output file, including reports and
// sidecars outside the primary output directory. A bare filename needs no work;
// filesystem failures propagate with the directory path in their diagnostic.
#include <filesystem>

namespace sample_utilities::io
{
inline void ensureOutputParentDirectory(const std::filesystem::path& outputPath)
{
    const std::filesystem::path parent = outputPath.parent_path();
    if (!parent.empty()) std::filesystem::create_directories(parent);
}
} // namespace sample_utilities::io
