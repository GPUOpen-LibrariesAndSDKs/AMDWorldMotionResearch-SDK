// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// IndexSelection.h
// ----------------
// Dependency-free parsing helpers for the sample app's triangle/vertex
// exclusion CLI. Lists use zero-based IDs and accept comma/semicolon/whitespace
// separators plus inclusive ranges such as 8-12.

#include <filesystem>
#include <string>
#include <vector>

namespace tetcage_app
{

void appendIndexSelectionSpec(
    const std::string& spec,
    const std::string& sourceLabel,
    std::vector<int>& destination);

void appendIndexSelectionFile(
    const std::filesystem::path& path,
    std::vector<int>& destination);

void sortAndUniqueIndices(std::vector<int>& values);

} // namespace tetcage_app
