// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// ConsoleReport.h
// ---------------
// Small reporting helpers that keep main.cpp free from formatting details.
// These functions print human-readable summaries of parsed options, cage builds,
// and clipped-mesh export results.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   The reporting helpers keep main.cpp as a workflow sketch rather than a long
//   formatting file. Nothing here mutates geometry; it only summarizes already
//   computed API/sample-app data structures.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"
#include "CliOptions.h"
#include "ClippedTetExport.h"

#include <filesystem>
#include <iosfwd>

namespace tetcage_app
{

void printStartupSummary(std::ostream& out, const Options& opt);

void printMeshSummary(
    std::ostream& out,
    const std::filesystem::path& path,
    const TetCageAPI::TriangleMesh& mesh);

void printBuildSummary(
    std::ostream& out,
    const TetCageAPI::CageBuildResult& build,
    const Options& opt);

void printClippedTetWriteStats(std::ostream& out, const ClippedTetWriteStats& stats);
void printCombinedClippedWriteStats(std::ostream& out, const CombinedClippedWriteStats& stats);

} // namespace tetcage_app
