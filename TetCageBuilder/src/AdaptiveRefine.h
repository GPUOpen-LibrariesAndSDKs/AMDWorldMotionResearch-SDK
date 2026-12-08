// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// AdaptiveRefine.h
// ----------------
// File/console adapter for API-owned adaptive keyframe topology refinement.
// TetCageAPI::refineCageForKeyframes owns numerical scoring, selection,
// one-to-four splitting and rebinding; this adapter loads frames and reports.

#include "CliOptions.h"
#include "TetCageAPI.h"

#include <iosfwd>

namespace tetcage_app
{

// Runs optional error-driven local cage refinement before final outputs are
// generated. If disabled, or if no later keyframes are present, this returns the
// input build unchanged. The initial build has already completed optional
// rest-cage compaction before its bindings were created. When enabled, this loop
// evaluates binding-mode cage keyframes, splits high-error tetrahedra, and
// rebuilds bindings for the refined cage without rerunning compaction.
TetCageAPI::CageBuildResult maybeRunAdaptiveCageRefinement(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    TetCageAPI::CageBuildResult initialBuild,
    std::ostream& out);

// Writes optional animated tet-quality CSV diagnostics for the final cage frames
// produced by ordinary deformation or refinement.
void writeAnimatedTetQualityStatsIfRequested(
    const Options& opt,
    const TetCageAPI::TetCageMesh& cage,
    const std::vector<std::vector<TetCageAPI::vec3f>>& cageKeyframes,
    std::ostream& out);

} // namespace tetcage_app
