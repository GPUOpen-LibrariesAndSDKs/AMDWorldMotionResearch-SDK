// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// KeyframeDeform.h
// ----------------
// Sample-side wrapper for binding-based keyframe cage generation. The actual
// triangle/PCA binding evaluation lives in the header-only TetCageAPI.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   This is a sample-side wrapper for binding-based deformation. It is useful for
//   file-oriented command-line runs, but the reusable call is
//   TetCageAPI::deformCageVertices(...) or TetCageAPI::deformCageVerticesForKeyframes(...).
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"
#include "CliOptions.h"

#include <iosfwd>
#include <vector>

namespace tetcage_app
{

struct KeyframeDeformStats
{
    std::size_t keyframes = 0;
    std::size_t totalPcaEvaluationFallbacks = 0;
    std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats> perTetReconstructionErrors;
    std::vector<std::vector<TetCageAPI::vec3f>> cageKeyframes;
};

KeyframeDeformStats deformAndWriteKeyframes(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    const std::vector<int>& visualizationFaces,
    std::ostream& out);

} // namespace tetcage_app
