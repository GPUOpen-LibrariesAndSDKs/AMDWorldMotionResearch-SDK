// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// ReconstructionStats.h
// ---------------------
// Sample-side CSV/console reporting for the embedded-surface reconstruction error.
// The numerical distance computation itself is implemented in TetCageAPI.h.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   This header declares sample-side reporting helpers for reconstruction-error
//   diagnostics. The numerical computation is API-level because it is useful both
//   in the sample app and in external tools that want to score cage keyframes.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"
#include "CliOptions.h"

#include <filesystem>
#include <iosfwd>
#include <string>
#include <vector>

namespace tetcage_app
{

struct ReconstructionDistanceStatsRow
{
    std::size_t frameInputIndex = 0;
    std::string inputName;
    std::string stage;
    TetCageAPI::EmbeddedSurfaceDistanceStats stats;
};

bool wantsReconstructionDistanceReport(const Options& opt);
bool wantsPerTetReconstructionErrorOutput(const Options& opt);
bool wantsEmbeddedSurfaceDiagnostics(const Options& opt);
std::filesystem::path reconstructionDistanceStatsOutputPath(const Options& opt);

void printReconstructionDistanceStatsRow(
    std::ostream& out,
    const ReconstructionDistanceStatsRow& row);

void writeReconstructionDistanceStatsCsv(
    const std::filesystem::path& path,
    const std::vector<ReconstructionDistanceStatsRow>& rows);

void mergePerTetDistanceStats(
    std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>& aggregate,
    const TetCageAPI::EmbeddedSurfacePerTetDistanceStats& frameStats);

void mergePerTetDistanceStats(
    std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>& aggregate,
    const std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>& frameStats);

void writeStaticSourceReconstructionDistanceStatsIfRequested(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    std::ostream& out);

} // namespace tetcage_app
