// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

/*
Command-line declarations for the skinned sample app. These types translate
user-facing flags into SkinnedTetCageAPI::BuildOptions plus sample-only output
paths.
*/

#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include "GpuAssistD3D12.h"
#include "TetCageAPI.h"

namespace SampleCLI
{

enum class VertexErrorMode
{
    Maximum,
    Rms
};

struct ProgramOptions
{
    ProgramOptions()
    {
        // The sample's no-option path is deliberately conservative: build one
        // uniform cage and leave adaptive splitting, free-vertex compaction,
        // and cage-weight optimization as explicit opt-in workflows.
        build.topology.mode = SkinnedTetCageAPI::TetCageMode::Uniform;
        build.compaction.enabled = false;
        build.optimization.enabled = false;
    }

    std::filesystem::path input;
    std::filesystem::path output;
    SkinnedTetCageAPI::BuildOptions build;

    // Number of equal subintervals evaluated between adjacent authored glTF
    // key times for sampled construction quality and LBS/DQS fitting. One means
    // key times only; four is the high-quality runtime-validation default.
    int runtimeKeyIntervalSubdivisions = 4;
    // Positive values replace authored-key/subinterval sampling with this many
    // evenly spaced poses per animation clip. Zero retains the default policy.
    int runtimeUniformSampleCount = 0;
    // Original-bind matrices in the loaded source bone palette, before optional
    // bind normalization. Explicit banks exclude automatic/feedback resampling.
    std::filesystem::path runtimePoseBank;
    std::filesystem::path runtimePoseBankOutput;
    bool normalizeBindSpace = false;
    bool automaticBuild = false;
    bool automaticDqs = false;
    SkinnedTetCageAPI::BuildConfigurationSearchOptions automaticSearch;
    int automaticErrorSamplesPerClip = 125;
    std::filesystem::path automaticSearchJson;
    bool poseFeedbackEnabled = false;
    int poseFeedbackValidationSamples = 1025;
    SkinnedTetCageAPI::PoseFeedbackOptions poseFeedback;
    int poseHoldoutSamples = 0;
    std::filesystem::path poseQualityJson;
    double poseMinimumVolumeRatio = 0.0;
    double poseMinimumShape = 0.0;

    // Skeleton cage LOD is a sample-side hierarchy policy translated into
    // BuildInput::skeletonCageBoneRemap after the GLB skeleton is loaded.
    // Level 0 retains every bone, level 1 merges distal finger chains into one
    // proximal domain, and level 2 merges complete finger branches into the
    // hand (with a surface-area fallback for unnamed rigs).
    int skeletonCageLodLevel = 0;
    bool skeletonCageLodExplicit = false;
    double skeletonCageLodSmallBranchAreaFraction = 0.015;
    std::vector<std::string> skeletonCagePreserveBones;
    std::vector<std::string> skeletonCageCollapseBones;

    SkinnedTetCageAPI::SurfaceExclusionInput surfaceExclusion;
    std::filesystem::path exclusionBindingsOutput;

    bool writeEdges = false;
    bool writeTetReconstructionErrors = false;

    // Geometry-only OBJ snapshot captured before optional free-vertex
    // compaction. It contains v/f/t and optional l records only.
    std::filesystem::path preCompactionCageObj;

    // Per-tet final reconstruction-error heat map.
    std::filesystem::path reconstructionErrorColorObj;
    double reconstructionErrorColorMax = 0.0;

    // Per-embedded-surface-vertex final reconstruction-error heat map.
    std::filesystem::path vertexErrorColorObj;
    VertexErrorMode vertexErrorMode = VertexErrorMode::Maximum;
    double vertexErrorColorMax = 0.0;

    std::filesystem::path clippedTetSurfaceObj;
    std::filesystem::path skeletonQualityJson;
    double clippedTetSurfacePlaneOffset = 0.0;
    bool clippedTetSurfacePlaneOffsetExplicit = false;
    std::filesystem::path reconstructionErrorReport;

    bool gpuReconstructionError = false;
    bool gpuTetBoneOptimizer = false;
    bool listGpuAdapters = false;
    SampleGpu::GpuAdapterSelector gpuAdapter;
    SampleGpu::GpuOptimizerExecutionOptions gpuOptimizerExecution;
};

void printUsage();
ProgramOptions parseOptions(int argc, char** argv);
// Raise transaction validation floors without changing construction policy.
SkinnedTetCageAPI::BuildOptions poseValidationOptions(const ProgramOptions& options);

} // namespace SampleCLI
