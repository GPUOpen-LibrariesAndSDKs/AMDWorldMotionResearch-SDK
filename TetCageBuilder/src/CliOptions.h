// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// CliOptions.h
// ------------
// Small application-side layer that translates command-line strings into
// strongly typed API option structs. The reusable geometry implementation does
// not depend on this file; it is only for the TetCageBuilder sample executable.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   Options mirrors the command-line surface of the sample app. The no-option
//   path builds one uniform regular-grid cage. Adaptive topology splitting,
//   motion-aware deformation-region separation, fixed-topology cage-keyframe
//   optimization, and rest-cage compaction are all opt-in. Multiple OBJ
//   keyframes still request bindings and deformation, but they do not
//   implicitly enable any refinement path.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace tetcage_app
{

enum class DeformParallelism
{
    CageVertices,
    Keyframes
};

enum class OptimizerBackend
{
    Cpu,
    D3D12
};

struct Options
{
    std::filesystem::path outDir = "tet_cage_output";
    int cellsX = 16;
    int cellsY = 16;
    int cellsZ = 16;
    double paddingFraction = 0.05;
    int threadCount = 0;

    // Special one-tetrahedron cage mode. This bypasses regular-grid cage
    // construction and creates exactly one tet enclosing the source mesh.
    bool singleTetCage = false;
    TetCageAPI::SingleTetConstructionMethod singleTetMethod = TetCageAPI::SingleTetConstructionMethod::Optimize;
    bool singleTetMinYFace = false;
    // Optional vertex shrink is disabled by default. The grow/repair step always
    // guarantees source-vertex containment. When the minimum-Y face constraint
    // is active, base vertices move only in XZ and stay on the required plane.
    bool singleTetShrink = false;
    int singleTetShrinkPasses = 3;
    double singleTetContainmentTolerance = 1.0e-8;

    int pcaNeighborCount = 10;
    DeformParallelism deformParallelism = DeformParallelism::CageVertices;
    bool deformParallelismWasSet = false;

    bool refineCageKeyframes = false;
    bool writeStartingCages = false;
    bool printReconstructionDistanceStats = true;
    bool writeReconstructionDistanceStats = false;
    std::filesystem::path reconstructionDistanceStatsPath;
    bool writePerTetReconstructionErrors = false;

    // Optional error-driven adaptive cage refinement. These CLI fields map to
    // API-owned AdaptiveKeyframeRefinementOptions and refineCageForKeyframes. The initial build has already run
    // optional rest-cage compaction before creating bindings. The loop measures
    // per-tet keyframe reconstruction error, splits selected high-error tets, and
    // rebuilds bindings without rerunning compaction.
    bool adaptiveRefineCageKeyframes = false;
    int adaptiveRefinePasses = 0;
    double targetReconstructionRms = 0.0;
    double targetReconstructionMax = 0.0;
    double adaptiveRefineTopFraction = 0.10;
    int adaptiveRefineMaxTets = 0;
    bool writeAnimatedTetQualityStats = false;
    std::filesystem::path animatedTetQualityStatsPath;

    // Optional motion-aware topology repair for matching-topology keyframes.
    // This pass runs after ordinary adaptive refinement and before deferred
    // frame-0 compaction/binding construction, so independently moving surface
    // sheets (for example, nearby limbs) do not remain in one shared cage star.
    TetCageAPI::DeformationRegionSeparationOptions deformationRegionSeparation;

    // Optional optimizer initialization/stabilization controls. These are passed
    // to CageOptimizationOptions and currently affect the CPU optimizer path.
    bool optLeastSquaresInitialization = false;
    int optLeastSquaresIterations = 8;
    double optLeastSquaresAnchorWeight = 0.05;
    bool optPropagateUnconstrainedVertices = false;
    int optUnconstrainedPropagationIterations = 16;
    double optUnconstrainedVertexThreshold = 1.0e-8;
    double optNormalWeight = 0.0;
    double optGradientClipRelative = 0.0;
    double optMaxStepRelative = 0.0;

    // Optional frame-0 rest cage compaction. Normally buildCage(...) runs it
    // directly. With deformation-region separation it is deliberately deferred
    // until after adaptive refinement and topology separation.
    bool compactCage = false;
    TetCageAPI::CompactionCandidateMode compactionMode = TetCageAPI::CompactionCandidateMode::ConservativeContact;
    double compactionPadding = 0.0;
    double compactionMaxMoveFraction = 0.50;
    double compactionMinVolumeRatio = 0.20;
    double compactionMinAltitudeRatio = 1.0e-4;
    double compactionContainmentEpsilon = 0.0;
    double compactionAreaTolerance = 0.0;
    int compactionIterations = 18;
    bool writePreCompactionCage = false;
    std::filesystem::path preCompactionCagePath;

    int optIterations = 500;
    int optBatchSize = 4096;
    unsigned int optRandomSeed = 1337u;
    // Relative learning rate by default. The API multiplies this value by the
    // target keyframe bounding-box diagonal. optUseAbsoluteLearningRate lets a
    // caller select fixed object-space step sizes exactly.
    double optLearningRate = 1.0e-3;
    bool optUseAbsoluteLearningRate = false;
    double optAbsoluteLearningRate = 1.0e-3;
    double optBeta1 = 0.9;
    double optBeta2 = 0.999;
    double optEpsilon = 1.0e-8;
    double optWeightDecay = 1.0e-4;
    double optDataWeight = 1.0;
    double optAnchorWeight = 0.05;
    double optEdgeLengthWeight = 0.01;
    double optVolumeWeight = 0.01;
    double optLaplacianWeight = 0.01;
    bool optKeepBestCage = true;
    int optBestCageCheckInterval = 1;
    TetCageAPI::CageOptimizerType optOptimizer = TetCageAPI::CageOptimizerType::AdamW;
    OptimizerBackend optimizerBackend = OptimizerBackend::Cpu;
    int gpuBestCageCheckInterval = 10;
    int gpuBatchSize = 65536;
    bool gpuValidateFinalLossOnCpu = false;
    // Shared high-error-tet priority sampler controls. These fields are passed
    // to both the CPU and D3D12 optimizer backends.
    bool gpuPrioritizeHighErrorTets = false;
    int gpuPriorityRefreshInterval = 50;
    double gpuPriorityUniformFraction = 0.30;
    double gpuPriorityAlpha = 0.75;
    double gpuPrioritySampleCountPower = 0.50;

    bool unitNormal = true;
    bool allTetFaces = false;
    bool keepEmptyTets = false;
    bool writeClippedTetObjs = false;
    bool writeCombinedClippedTetObj = false;
    bool clipPlaneOffsetWasSet = false;
    double clipPlaneOffset = 2.5e-6;
    std::filesystem::path combinedClippedTetObjPath;

    // Original-domain triangle ownership selection. IDs are zero-based and can
    // be supplied directly or through the CLI's compact range-list parser.
    std::vector<int> excludedSourceTriangleIndices;
    std::vector<int> excludedSourceVertexIndices;
    bool writeTriangleExclusionReport = false;
    std::filesystem::path triangleExclusionReportPath;
    bool writeTriangleOwnershipObjs = false;

    TetCageAPI::BindingMode bindingMode = TetCageAPI::BindingMode::Triangle;
    std::vector<std::filesystem::path> inputs;
};

Options parseArgs(int argc, char** argv);
void printUsage(const char* exe);

const char* toString(DeformParallelism mode);
const char* toString(OptimizerBackend backend);
bool needsDeformationBindings(const Options& opt);
bool needsCageOptimization(const Options& opt);
bool hasTriangleExclusion(const Options& opt);
bool needsClippedMeshes(const Options& opt);
TetCageAPI::CageBuildOptions makeCageBuildOptions(const Options& opt);
TetCageAPI::ClipOptions makeClipOptions(const Options& opt);
TetCageAPI::DeformOptions makeDeformOptions(const Options& opt);
TetCageAPI::CageOptimizationOptions makeCageOptimizationOptions(const Options& opt);

} // namespace tetcage_app
