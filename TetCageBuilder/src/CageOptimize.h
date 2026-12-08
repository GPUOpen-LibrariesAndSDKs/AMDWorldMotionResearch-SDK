// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// CageOptimize.h
// ---------------
// Public sample helper for refinement-mode orchestration. This wraps the
// header-only TetCageAPI optimizer and keeps main.cpp compact.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   This header exposes only the sample-app refinement entry point and a compact
//   run-statistics struct. Applications that want to embed TetCageBuilder should
//   call the TetCageAPI namespace directly instead of depending on this wrapper.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"
#include "CliOptions.h"

#include <iosfwd>
#include <vector>

namespace tetcage_app
{

struct CageOptimizationRunStats
{
    std::size_t keyframes = 0;
    std::size_t embeddedVertices = 0;
    std::size_t embeddedTriangles = 0;
    std::size_t targetPointEvaluations = 0;
    std::size_t totalPcaEvaluationFallbacks = 0;
    std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats> perTetReconstructionErrors;
    std::vector<std::vector<TetCageAPI::vec3f>> cageKeyframes;
};

CageOptimizationRunStats optimizeAndWriteCageKeyframes(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    const std::vector<int>& visualizationFaces,
    std::ostream& out);

} // namespace tetcage_app
