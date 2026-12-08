// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// TriangleExclusionIo.h
// ---------------------
// Sample-side exports for inspecting the original-domain ownership data returned
// by the header-only triangle exclusion API.

#include "TetCageAPI.h"

#include <filesystem>

namespace tetcage_app
{

void writeTriangleExclusionReport(
    const std::filesystem::path& path,
    const TetCageAPI::TriangleExclusionResult& result);

void writeTriangleOwnershipObj(
    const std::filesystem::path& path,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::TriangleExclusionResult& result,
    bool writeExcludedTriangles);

} // namespace tetcage_app
