// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

/*
Skinned sample app entry point.

The app loads one skeletal glTF/GLB asset, calls the header-only skinned builder,
and writes cage, clipped-fragment, seam-binding, and diagnostic outputs. It
supports ordinary and skeleton-based rest-space construction. Skeleton builds
use the authored hierarchy and sampled runtime animation. Optional CPU Adam
refines sparse cage weights; adaptive checkpoints preserve cut confinement,
static rows, cage LOD and sampled quality. D3D12 optimization supports ordinary,
SkeletonAdaptive cages with adaptive/aware policy presets. Topology is owned by the API.
SkeletonAdaptive also provides fold repair and star fitting.
*/

#include "pch.h"
#include "../../utilities/OutputDirectories.h"

#include "CommandLine.h"
#include "AutomaticSearchScoring.h"
#include "GpuAssistD3D12.h"
#include "ModelIO.h"
#include "TetCageAPI.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>

namespace
{

double automaticClippedSurfacePlaneOffset(const std::vector<SkinnedTetCageAPI::vec3f>& vertices)
{
    if (vertices.empty()) return 0.0;

    float minX = vertices.front().x, minY = vertices.front().y, minZ = vertices.front().z;
    float maxX = minX, maxY = minY, maxZ = minZ;
    for (const auto& p : vertices)
    {
        minX = std::min(minX, p.x); minY = std::min(minY, p.y); minZ = std::min(minZ, p.z);
        maxX = std::max(maxX, p.x); maxY = std::max(maxY, p.y); maxZ = std::max(maxZ, p.z);
    }

    const double dx = static_cast<double>(maxX) - static_cast<double>(minX);
    const double dy = static_cast<double>(maxY) - static_cast<double>(minY);
    const double dz = static_cast<double>(maxZ) - static_cast<double>(minZ);
    const double diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);
    return diagonal > 0.0 && std::isfinite(diagonal) ? diagonal * 1.0e-5 : 0.0;
}

void printReconstructionStats(
    const char* label,
    const SkinnedTetCageAPI::ReconstructionErrorStats& stats)
{
    if (!stats.computed) return;
    std::cout << label << " reconstruction error: samples = " << stats.sampleVertexCount
              << ", frames = " << stats.frameCount
              << ", observations = " << stats.observationCount
              << ", totalWeight = " << stats.totalObservationWeight
              << ", min = " << stats.minDistance
              << ", weightedAvg = " << stats.averageDistance
              << ", max = " << stats.maxDistance
              << ", weightedRMS = " << stats.rmsDistance
              << ", weightedMSE = " << stats.meanSquaredDistance << "\n";
}

void writeStatsRecord(
    std::ofstream& out,
    const char* prefix,
    const SkinnedTetCageAPI::ReconstructionErrorStats& stats)
{
    out << prefix << "_computed " << (stats.computed ? 1 : 0) << "\n";
    out << prefix << "_sample_vertex_count " << stats.sampleVertexCount << "\n";
    out << prefix << "_frame_count " << stats.frameCount << "\n";
    out << prefix << "_observation_count " << stats.observationCount << "\n";
    out << prefix << "_total_observation_weight " << stats.totalObservationWeight << "\n";
    out << prefix << "_min_distance " << stats.minDistance << "\n";
    out << prefix << "_average_distance " << stats.averageDistance << "\n";
    out << prefix << "_max_distance " << stats.maxDistance << "\n";
    out << prefix << "_rms_distance " << stats.rmsDistance << "\n";
    out << prefix << "_mean_squared_distance " << stats.meanSquaredDistance << "\n";
}

void writePerTetRmsSummaryRecord(
    std::ofstream& out,
    const char* prefix,
    const SkinnedTetCageAPI::TetReconstructionRmsSummary& summary)
{
    out << prefix << "_computed " << (summary.computed ? 1 : 0) << "\n";
    out << prefix << "_non_empty_tet_count " << summary.nonEmptyTetCount << "\n";
    out << std::setprecision(17);
    out << prefix << "_total_sample_weight " << summary.totalSampleWeight << "\n";
    out << prefix << "_weighted_average " << summary.weightedAverageRmsDistance << "\n";
    out << prefix << "_maximum " << summary.maximumRmsDistance << "\n";
}

void printRelativeReconstructionStats(const SkinnedTetCageAPI::RelativeReconstructionErrorStats& stats)
{
    if (!stats.computed) return;
    std::cout << "Final cage relative error: active bind-space diagonal = " << stats.sourceBoundingBoxDiagonal
              << ", mean/RMS/max percent = " << stats.averageDistancePercentOfDiagonal << "/"
              << stats.rmsDistancePercentOfDiagonal << "/" << stats.maxDistancePercentOfDiagonal;
    if (stats.budgetsRequested)
        std::cout << ", final sampled budgets = " << (!stats.budgetsComputed ? "unavailable" :
            (stats.budgetsReached ? "reached" : "not reached"));
    std::cout << "\n";
}

void writeRelativeReconstructionStatsRecord(
    std::ofstream& out, const SkinnedTetCageAPI::RelativeReconstructionErrorStats& stats)
{
    out << std::setprecision(17);
    out << "relative_computed " << stats.computed << "\n";
    out << "relative_scale active_source_bind_space_unpadded_bounding_box_diagonal\n";
    out << "relative_source_diagonal " << stats.sourceBoundingBoxDiagonal << "\n";
    out << "relative_mean_percent " << stats.averageDistancePercentOfDiagonal << "\n";
    out << "relative_rms_percent " << stats.rmsDistancePercentOfDiagonal << "\n";
    out << "relative_max_percent " << stats.maxDistancePercentOfDiagonal << "\n";
    out << "relative_max_tet_frame_rms_percent " << stats.maximumTetFrameRmsPercentOfDiagonal << "\n";
    out << "relative_tet_frame_rms_computed " << stats.tetFrameRmsComputed << "\n";
    out << "relative_mean_budget_percent " << stats.meanBudgetPercentOfDiagonal << "\n";
    out << "relative_rms_budget_percent " << stats.rmsBudgetPercentOfDiagonal << "\n";
    out << "relative_max_budget_percent " << stats.maximumBudgetPercentOfDiagonal << "\n";
    out << "relative_refinement_rms_budget_percent " << stats.refinementRmsBudgetPercentOfDiagonal << "\n";
    out << "relative_budgets_requested " << stats.budgetsRequested << "\n";
    out << "relative_budgets_computed " << stats.budgetsComputed << "\n";
    out << "relative_mean_budget_reached " << stats.meanBudgetReached << "\n";
    out << "relative_rms_budget_reached " << stats.rmsBudgetReached << "\n";
    out << "relative_max_budget_reached " << stats.maximumBudgetReached << "\n";
    out << "relative_refinement_rms_budget_reached " << stats.refinementRmsBudgetReached << "\n";
    out << "relative_budgets_reached " << stats.budgetsReached << "\n";
}

void printDeformationRegionSeparationStats(
    const TetCageAPI::DeformationRegionSeparationStats& stats)
{
    std::cout << "Deformation-region separation: "
              << (stats.enabled ? "executed" : "not executed")
              << ", sampled motion frames = " << stats.sampledMotionFrames
              << ", motion-weld source representatives = "
              << stats.sourceWeldedVertexCount
              << ", mixed tets initial/final = " << stats.initialMixedTetCount
              << "/" << stats.finalMixedTetCount
              << ", refinement passes = " << stats.refinementPassesExecuted
              << ", mixed tets subdivided = " << stats.mixedTetsSubdivided
              << ", empty children removed = " << stats.emptyChildrenRemoved
              << ", unsupported faces cut = " << stats.unsupportedFacesCut
              << ", source-continuation faces preserved = "
              << stats.sourceContinuationMustLinkFaceCount
              << ", conservative faces preserved = "
              << stats.conservativeMustLinkFaceCount
              << ", must-link conflicts = " << stats.mustLinkConflictCount
              << ", unresolved cannot-link pairs = "
              << stats.unresolvedCannotLinkPairCount
              << ", original vertices split = " << stats.originalVerticesSplit
              << ", split copies created = " << stats.splitCopiesCreated
              << ", cut interfaces = " << stats.cutInterfaceCount
              << ", local clipping-domain references = "
              << stats.localClippingDomainTriangleReferenceCount
              << ", final regions = " << stats.finalRegionCount
              << "\n";
}


struct OptimizationResultSummary
{
    bool computed = false;
    bool valid = false;
    bool relativeChangeAvailable = false;
    double initialMse = 0.0;
    double finalMse = 0.0;
    double initialRms = 0.0;
    double finalRms = 0.0;
    double mseChange = 0.0;
    double rmsChange = 0.0;
    double mseRelativeChangePercent = 0.0;
    double rmsRelativeChangePercent = 0.0;
    const char* outcome = "not-computed";
    const char* relativeChangeUnavailableReason = "not-computed";
};

OptimizationResultSummary summarizeOptimizationResult(
    const SkinnedTetCageAPI::BuildResult& result)
{
    OptimizationResultSummary summary;
    summary.computed = result.optimizedTetBoneWeights ||
        result.optimizerBudgetStopping.stoppedOnBudgets ||
        ((result.optimizerBudgetStopping.requested || result.postOptimizerRefinement.requested) && result.finalCandidateScore.absolute.computed);
    if (!summary.computed) return summary;

    summary.initialMse = result.optimizedSkinningInitialLoss;
    summary.finalMse = result.optimizedSkinningFinalLoss;
    summary.valid =
        std::isfinite(summary.initialMse) && summary.initialMse >= 0.0 &&
        std::isfinite(summary.finalMse) && summary.finalMse >= 0.0;
    if (!summary.valid)
    {
        summary.outcome = "invalid-non-finite-or-negative-objective";
        summary.relativeChangeUnavailableReason = "invalid-objective-values";
        return summary;
    }

    summary.initialRms = std::sqrt(summary.initialMse);
    summary.finalRms = std::sqrt(summary.finalMse);
    summary.mseChange = summary.initialMse - summary.finalMse;
    summary.rmsChange = summary.initialRms - summary.finalRms;
    if (summary.initialMse > 0.0)
    {
        summary.mseRelativeChangePercent =
            (summary.mseChange / summary.initialMse) * 100.0;
        summary.rmsRelativeChangePercent =
            (summary.rmsChange / summary.initialRms) * 100.0;
        summary.relativeChangeAvailable =
            std::isfinite(summary.mseRelativeChangePercent) &&
            std::isfinite(summary.rmsRelativeChangePercent);
        summary.relativeChangeUnavailableReason = summary.relativeChangeAvailable
            ? "none"
            : "non-finite-derived-percentage";
    }
    else
    {
        summary.relativeChangeUnavailableReason = "initial-error-is-zero";
    }

    const double comparisonScale = std::max(summary.initialMse, summary.finalMse);
    // The common summary covers a double-precision CPU path and an fp32 GPU
    // reduction path. Treat changes within approximately one part per million
    // as numerically unchanged rather than over-interpreting reduction noise.
    const double comparisonTolerance =
        8.0 * static_cast<double>(std::numeric_limits<float>::epsilon()) * comparisonScale;
    if (summary.mseChange > comparisonTolerance)
        summary.outcome = "improved";
    else if (summary.mseChange < -comparisonTolerance)
        summary.outcome = "regressed";
    else
        summary.outcome = "unchanged";
    
    return summary;
}

void printOptimizationResult(
    const char* backend,
    int iterationCount,
    const SkinnedTetCageAPI::BuildResult& result)
{
    const OptimizationResultSummary summary = summarizeOptimizationResult(result);
    if (!summary.computed) return;

    std::ostringstream out;
    const bool adaptiveCpuMetric = result.skeletonAdaptiveStats.cpuSparseCheckpointCount > 0;
    const bool ordinaryGpuBudgetMetric = (result.optimizerBudgetStopping.requested || result.postOptimizerRefinement.requested || result.skeletonAdaptiveStats.gpuSparseCheckpointCount > 0) && std::string(backend) == "D3D12 GPU Adam";
    out << "Tet skinning optimization result (" << backend << ", "
        << ((result.optimizerBudgetStopping.requested || result.postOptimizerRefinement.requested) ? result.optimizerBudgetStopping.iterationsExecuted : iterationCount) << " Adam iterations):\n"
        << "  metric = "
        << (ordinaryGpuBudgetMetric
                ? "exact initialized/final sparse cage on shared clipped polygon-vertex samples"
                : adaptiveCpuMetric
                ? "accepted sparse cage on clipped-centroid optimizer samples"
                : result.optimizerBudgetStopping.stoppedOnBudgets
                ? "returned sparse budget checkpoint (initial objective retains its initialization convention)"
                :  "dense pre-pruning reconstruction error")
        << ", area-weighted over all " << (ordinaryGpuBudgetMetric ? "shared diagnostic" : "optimizer") << " samples and animation frames\n"
        << "  units = MSE: squared model units; RMS: model units\n"
        << "  note = optional weight-decay regularization is excluded from the reported error values\n"
        << std::scientific << std::setprecision(9)
        << "  initial weighted MSE = " << summary.initialMse;
    if (summary.valid) out << ", weighted RMS = " << summary.initialRms;
    out << "\n"
        << "  final weighted MSE   = " << summary.finalMse;
    if (summary.valid) out << ", weighted RMS = " << summary.finalRms;
    out << "\n";

    if (summary.valid)
    {
        out << "  MSE change (initial - final) = " << summary.mseChange;
        if (summary.relativeChangeAvailable)
            out << std::fixed << std::setprecision(3)
                << " (" << summary.mseRelativeChangePercent << "%)"
                << std::scientific << std::setprecision(9);
        else
            out << " (relative change n/a: "
                << summary.relativeChangeUnavailableReason << ")";
        out << "\n"
            << "  RMS change (initial - final) = " << summary.rmsChange;
        if (summary.relativeChangeAvailable)
            out << std::fixed << std::setprecision(3)
                << " (" << summary.rmsRelativeChangePercent << "%)";
        else
            out << " (relative change n/a: "
                << summary.relativeChangeUnavailableReason << ")";
        out << "\n";
    }
    out << "  outcome = " << summary.outcome << "\n";
    std::cout << out.str();
}

void writeOptimizationResultRecord(
    std::ofstream& out,
    const char* backend,
    int iterationCount,
    const SkinnedTetCageAPI::BuildResult& result)
{
    const OptimizationResultSummary summary = summarizeOptimizationResult(result);
    out << "optimizer_computed " << (summary.computed ? 1 : 0) << "\n";
    out << "optimizer_backend " << backend << "\n";
    out << "optimizer_requested_iterations " << iterationCount << "\n";
    out << "optimizer_executed_iterations "
        << ((result.optimizerBudgetStopping.requested || result.postOptimizerRefinement.requested) ? result.optimizerBudgetStopping.iterationsExecuted :
            (summary.computed ? iterationCount : 0)) << "\n";
    out << "optimizer_metric "
        << ((result.optimizerBudgetStopping.requested || result.postOptimizerRefinement.requested) && std::string(backend) == "d3d12_gpu_adam"
                ? "sparse_shared_polygon_vertex_area_weighted_reconstruction_error_all_samples_all_frames"
                : result.optimizerBudgetStopping.stoppedOnBudgets
                ? "sparse_budget_checkpoint_area_weighted_reconstruction_error_all_samples_all_frames"
                : "dense_prepruning_area_weighted_reconstruction_error_all_samples_all_frames")
        << "\n";
    out << "optimizer_metric_excludes_weight_decay_regularization 1\n";
    out << "optimizer_values_valid " << (summary.valid ? 1 : 0) << "\n";
    out << "optimizer_relative_change_available "
        << (summary.relativeChangeAvailable ? 1 : 0) << "\n";
    out << "optimizer_relative_change_unavailable_reason "
        << summary.relativeChangeUnavailableReason << "\n";
    out << "optimizer_outcome " << summary.outcome << "\n";
    if (!summary.computed) return;

    out << std::setprecision(17);
    out << "optimizer_initial_weighted_mse " << summary.initialMse << "\n";
    out << "optimizer_final_weighted_mse " << summary.finalMse << "\n";
    if (summary.valid)
    {
        out << "optimizer_initial_weighted_rms " << summary.initialRms << "\n";
        out << "optimizer_final_weighted_rms " << summary.finalRms << "\n";
        out << "optimizer_mse_change_initial_minus_final " << summary.mseChange << "\n";
        out << "optimizer_rms_change_initial_minus_final " << summary.rmsChange << "\n";
        if (summary.relativeChangeAvailable)
        {
            out << "optimizer_mse_relative_change_percent "
                << summary.mseRelativeChangePercent << "\n";
            out << "optimizer_rms_relative_change_percent "
                << summary.rmsRelativeChangePercent << "\n";
        }
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        SampleCLI::ProgramOptions opt = SampleCLI::parseOptions(argc, argv);
        SampleIO::AutomaticSearchReportInfo automaticReport;
        automaticReport.objective=opt.automaticSearch.objective;
        if(opt.automaticBuild && opt.automaticSearch.objective==SkinnedTetCageAPI::BuildConfigurationObjective::MeanError)
            opt.automaticSearch.measureError=SampleIO::makeAutomaticSearchErrorMetric(opt.automaticErrorSamplesPerClip,
                automaticReport,opt.automaticSearch.maximumValidationPoses);


        if (opt.listGpuAdapters)
        {
            SampleGpu::printD3D12Adapters();
            return 0;
        }

        std::cout << "Input GLB/glTF: " << opt.input.string() << "\n";
        std::cout << "Output: " << opt.output.string() << "\n";
        std::cout << "Tet cage mode: " << SkinnedTetCageAPI::tetCageModeName(opt.build.topology.mode) << "\n";
        std::cout << "API threads: " << opt.build.execution.threadCount << " (0 means automatic)\n";
        if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::Adaptive)
        {
            std::cout << "Adaptive metric: maximum per-frame area-weighted RMS reconstruction distance"
                      << ", passes = " << opt.build.refinement.maxPasses
                      << ", threshold = " << opt.build.refinement.maxFrameRmsThreshold
                      << " (0 means automatic)\n";
        }
        
        if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive)
        {
            const auto& skeleton = opt.build.skeletonAdaptive;
            std::cout << "SkeletonAdaptive policy: "
                      << (skeleton.constructionPreset == SkinnedTetCageAPI::SkeletonConstructionPreset::Aware ? "aware" : "adaptive")
                      << ", runtime subintervals per authored key interval = "
                      << opt.runtimeKeyIntervalSubdivisions
                      << ", minimum runtime volume ratio/shape = "
                      << skeleton.minimumRuntimeSignedVolumeRatio << "/"
                      << skeleton.minimumRuntimeShape
                      << ", connectivity = "
                      << (skeleton.connectivity == SkinnedTetCageAPI::SkeletonConnectivityPolicy::FaceConnected ? "face" :
                          skeleton.connectivity == SkinnedTetCageAPI::SkeletonConnectivityPolicy::VertexConnected ? "vertex" : "unrestricted")
                      << ", joint continuity = "
                      << (skeleton.jointContinuity == SkinnedTetCageAPI::SkeletonJointContinuityPolicy::SourceContinuationCollars ? "collars" : "contact")
                      << ", branch separation = "
                      << (skeleton.branchSeparation == SkinnedTetCageAPI::SkeletonBranchSeparationPolicy::SampledMotionAndFeatures ? "sampled motion/features" : "hierarchy distance")
                      << ", require dominant-bone coverage = "
                      << (skeleton.requireDominantBoneCoverage ? "yes" : "no")
                      << ", cage LOD = " << opt.skeletonCageLodLevel
                      << ", direct halo = "
                      << skeleton.cageLodDirectTetNeighborLayers
                      << ", runtime repair passes/blend = "
                      << skeleton.runtimeQualityRepairPasses << "/"
                      << skeleton.runtimeQualityRepairBlend
                      << ", feature overlap = " << skeleton.featureOverlapThreshold
                      << ", min motion patch area fraction = "
                      << skeleton.minMotionPatchAreaFraction << "\n";
        }
        if (opt.build.deformationRegionSeparation.enabled)
        {
            const TetCageAPI::DeformationRegionSeparationOptions& separation =
                opt.build.deformationRegionSeparation;
            std::cout << "Deformation-region separation enabled: passes = "
                      << separation.maxRefinementPasses
                      << ", min edge = " << separation.minEdgeLength
                      << ", motion threshold = " << separation.motionThreshold
                      << ", feature overlap threshold = " << separation.featureOverlapThreshold
                      << ", min patch area fraction = " << separation.minPatchAreaFraction
                      << ", source weld tolerance = " << separation.sourceWeldTolerance
                      << ", source weld motion tolerance = " << separation.sourceWeldMotionTolerance
                      << ", max motion samples = " << separation.maxMotionSamples
                      << " (zero values select documented automatic/all-sample behavior)\n";
        }

        const bool adaptiveErrorRefinement =
            (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::Adaptive ||
             opt.build.refinement.enableUniformRefinement) &&
            opt.build.refinement.maxPasses > 0;
        if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive)
            std::cout << "Skeleton construction preset: "
                      << (opt.build.skeletonAdaptive.constructionPreset == SkinnedTetCageAPI::SkeletonConstructionPreset::Aware ? "aware" : "adaptive") << " (SkeletonAdaptive engine)\n";
        const bool needBoneMatrices =
            opt.normalizeBindSpace || !opt.runtimePoseBank.empty() || !opt.runtimePoseBankOutput.empty() ||
            opt.poseFeedbackEnabled || opt.poseHoldoutSamples>0 ||
            opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive ||
            adaptiveErrorRefinement ||
            opt.build.deformationRegionSeparation.enabled ||
            opt.build.optimization.enabled ||
            opt.build.diagnostics.computeReconstructionError ||
            opt.writeTetReconstructionErrors ||
            !opt.reconstructionErrorColorObj.empty() ||
            !opt.vertexErrorColorObj.empty() ||
            opt.gpuReconstructionError ||
            opt.gpuTetBoneOptimizer;
        const bool needPerTetReconstructionErrors =
            opt.build.diagnostics.computeReconstructionError;

        SampleIO::RuntimeSamplingRequest runtimeSampling;
        runtimeSampling.uniformSampleCount = opt.runtimeUniformSampleCount;
        runtimeSampling.runtimeKeyIntervalSubdivisions =
            opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive
                ? opt.runtimeKeyIntervalSubdivisions
                : 1;
        SampleIO::AnimationInput input = SampleIO::loadAnimationInput(
            opt.input,
            needBoneMatrices,
            opt.build.execution.threadCount,
            runtimeSampling);
        if(!opt.runtimePoseBank.empty())SampleIO::readRuntimePoseBank(opt.runtimePoseBank,input);
        if(!opt.runtimePoseBankOutput.empty())SampleIO::writeRuntimePoseBank(opt.runtimePoseBankOutput,input);
        if(opt.automaticBuild)
        {
            try{SampleIO::prepareAutomaticBuildInput(input,opt.build,opt.automaticSearch,&opt.surfaceExclusion);}
            catch(const std::runtime_error& error)
            {
                SkinnedTetCageAPI::BuildConfigurationSearchResult failed;failed.failure=error.what();
                SampleIO::writeBuildConfigurationSearchJson(opt.automaticSearchJson,failed,&automaticReport);throw;
            }
        }
        else if(opt.normalizeBindSpace)SampleIO::normalizeSkinningBindSpace(input,&opt.surfaceExclusion);
        if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive)
        {
            SampleIO::SkeletonCageLodRemapStats lodStats;
            input.skeletonCageBoneRemap =
                SampleIO::buildSkeletonCageLodBoneRemap(
                    input,
                    opt.skeletonCageLodLevel,
                    opt.skeletonCageLodSmallBranchAreaFraction,
                    opt.skeletonCagePreserveBones,
                    opt.skeletonCageCollapseBones,
                    &lodStats);
            const char* profile = opt.skeletonCageLodLevel == 0
                ? "full"
                : (opt.skeletonCageLodLevel == 1
                    ? "finger-chain"
                    : "major-bones");
            std::cout << "Skeleton cage LOD profile: " << profile
                      << ", bones/collapsed = " << lodStats.boneCount << "/"
                      << lodStats.collapsedBoneCount
                      << ", named finger bones = "
                      << lodStats.namedFingerBoneCount
                      << ", unnamed small-branch roots = "
                      << lodStats.areaFallbackRootCount
                      << ", explicit collapse/preserve roots = "
                      << lodStats.explicitCollapseRootCount << "/"
                      << lodStats.explicitPreserveCount << "\n";
        }
        SkinnedTetCageAPI::BuildInput buildInput = SampleIO::makeBuildInput(input);
        buildInput.surfaceExclusion = opt.surfaceExclusion;
        // One owned original-animation evaluator serves feedback and optional
        // support selection; its lifetime also covers native post-build repair.
        SkinnedTetCageAPI::PoseFeedbackInput originalPoses;
        const bool automaticSupport=opt.build.skeletonAdaptive.repairSupport==
            SkinnedTetCageAPI::SkeletonRepairSupportPolicy::Automatic;
        if(opt.automaticBuild || opt.poseFeedbackEnabled || automaticSupport)
            originalPoses=SampleIO::makePoseFeedbackInput(opt.input,
                static_cast<std::size_t>(opt.poseFeedbackValidationSamples));
        if(automaticSupport)buildInput.repairSelectionPoses=&originalPoses;

        if (!opt.surfaceExclusion.sourceVertexIndices.empty() || !opt.surfaceExclusion.boneIDs.empty())
        {
            std::cout << "Surface exclusion selection: explicit source vertices = "
                      << opt.surfaceExclusion.sourceVertexIndices.size()
                      << ", bones = " << opt.surfaceExclusion.boneIDs.size()
                      << ", strict bone weight threshold = "
                      << opt.surfaceExclusion.boneWeightThreshold << "\n";
        }
        else
        {
            std::cout << "Surface exclusion selection: empty; all raw source triangles remain tet-owned\n";
        }

        double clippedSurfacePlaneOffset = opt.clippedTetSurfacePlaneOffset;
        if (!opt.clippedTetSurfaceObj.empty() && !opt.clippedTetSurfacePlaneOffsetExplicit)
        {
            clippedSurfacePlaneOffset = automaticClippedSurfacePlaneOffset(input.sourceBindVertices);
            std::cout << "Auto clipped-surface plane offset: " << clippedSurfacePlaneOffset
                      << " model units. Pass --clipped-surface-plane-offset 0 to disable.\n";
        }

        // The CPU builder creates the final topology and deterministic initial
        // cage weights. When the sample D3D12 optimizer is requested, postpone
        // Adam until after the build and replace those initial weights in-place.
        const bool gpuRefinementRetries=opt.gpuTetBoneOptimizer && opt.build.postOptimizerRefinement.enabled;
        const auto construct=[&](const SkinnedTetCageAPI::BuildInput& source,const SkinnedTetCageAPI::BuildOptions& policy,double offset)
        {
            auto apiBuildOptions=opt.gpuTetBoneOptimizer && !gpuRefinementRetries
                ? SkinnedTetCageAPI::prepareBuildOptionsForExternalOptimization(policy):policy;
            if(!opt.preCompactionCageObj.empty())apiBuildOptions.compaction.capturePreCompactionCage=true;
            return gpuRefinementRetries
                ? SampleGpu::buildTetCageWithD3D12RefinementRetries(source,apiBuildOptions,offset,opt.gpuAdapter,opt.gpuOptimizerExecution)
                : SkinnedTetCageAPI::buildTetCage(source,apiBuildOptions,offset);
        };
        SkinnedTetCageAPI::BuildResult result;
        SkinnedTetCageAPI::PoseFeedbackStats holdout;
        const auto poseValidation=SampleCLI::poseValidationOptions(opt);
        if(opt.poseFeedbackEnabled || opt.poseHoldoutSamples>0)
            std::cout<<"Pose validation floors (separate from construction): ratio/shape/sigma = "
                <<poseValidation.skeletonAdaptive.minimumRuntimeSignedVolumeRatio<<'/'
                <<poseValidation.skeletonAdaptive.minimumRuntimeShape<<'/'
                <<poseValidation.skeletonAdaptive.normalPoseMinimumSingularValue<<'\n';
        const auto transaction=[&](const SkinnedTetCageAPI::BuildInput& source,
            const SkinnedTetCageAPI::BuildOptions& construction,const SkinnedTetCageAPI::BuildOptions& validation,
            double offset,SkinnedTetCageAPI::BuildResult&& previous)
        {
            const bool reuse=!construction.postOptimizerRefinement.enabled &&
                (!construction.optimization.enabled || opt.gpuTetBoneOptimizer) &&
                SkinnedTetCageAPI::tryRepairPoseFeedbackCage(source,validation,previous);
            SkinnedTetCageAPI::BuildResult candidate;
            if(reuse)candidate=std::move(previous);
            else{previous=SkinnedTetCageAPI::BuildResult();candidate=construct(source,construction,offset);}
            if(opt.gpuTetBoneOptimizer && !gpuRefinementRetries)
            {
                try{SampleGpu::optimizeTetBoneWeightsD3D12(source,candidate,construction,opt.gpuAdapter,opt.gpuOptimizerExecution);}
                catch(const std::runtime_error& error)
                {throw SkinnedTetCageAPI::BuildConfigurationError(SkinnedTetCageAPI::BuildConfigurationFailure::Backend,error.what());}
            }
            return candidate;
        };
        if(opt.automaticBuild)
        {
            opt.automaticSearch.minimumVolumeRatio=std::max(opt.automaticSearch.minimumVolumeRatio,poseValidation.skeletonAdaptive.minimumRuntimeSignedVolumeRatio);
            opt.automaticSearch.minimumShape=std::max(opt.automaticSearch.minimumShape,poseValidation.skeletonAdaptive.minimumRuntimeShape);
            opt.automaticSearch.minimumSingularValue=std::max(opt.automaticSearch.minimumSingularValue,poseValidation.skeletonAdaptive.normalPoseMinimumSingularValue);
            SkinnedTetCageAPI::BuildConfigurationSearchResult searched;
            try{searched=SkinnedTetCageAPI::buildTetCageAutomatically(buildInput,opt.build,originalPoses,opt.automaticSearch,transaction,clippedSurfacePlaneOffset);}
            catch(const std::runtime_error& error)
            {searched.failure=error.what();SampleIO::writeBuildConfigurationSearchJson(opt.automaticSearchJson,searched,&automaticReport);throw;}
            opt.automaticSearch.measureError={}; // Release cached scoring source data before exports.
            SampleIO::writeBuildConfigurationSearchJson(opt.automaticSearchJson,searched,&automaticReport);
            if(!searched.accepted)throw std::runtime_error("Automatic build rejected: "+searched.failure);
            opt.build=searched.selectedOptions;
            std::cout<<"Automatic configuration selected attempt "<<searched.selectedAttempt<<": model = "
                <<SkinnedTetCageAPI::skinningModelName(opt.build.optimization.skinningModel)
                <<", selection/holdout poses = "<<searched.selectionPoseCount<<'/'<<searched.holdoutPoseCount<<'\n';
            result=std::move(searched.cage);holdout=std::move(searched.independentHoldout);
            std::cout<<"Independent original-pose holdout: "<<holdout.validationPoseCount<<" disjoint times, no fitting or feedback updates\n";
        }
        else if(opt.poseFeedbackEnabled)
        {
            result=SkinnedTetCageAPI::buildTetCageWithPoseFeedback(buildInput,poseValidation,originalPoses,opt.poseFeedback,
                [&](const SkinnedTetCageAPI::BuildInput& source,const SkinnedTetCageAPI::BuildOptions& validation,double offset,
                    SkinnedTetCageAPI::BuildResult&& previous)
                {
                    return transaction(source,opt.build,validation,offset,std::move(previous));
                },clippedSurfacePlaneOffset);
        }
        else result=construct(buildInput,opt.build,clippedSurfacePlaneOffset);

        std::cout << "Surface ownership: selected vertices = "
                  << result.surfaceExclusion.selectedVertexCount
                  << ", excluded triangles = " << result.surfaceExclusion.excludedTriangleCount
                  << ", active triangles = " << result.surfaceExclusion.activeTriangleCount
                  << ", boundary vertices = " << result.surfaceExclusion.boundarySourceVertexIndices.size()
                  << ", boundary edges = " << result.surfaceExclusion.boundarySourceEdges.size()
                  << ", boundary tet segments = " << result.surfaceExclusion.boundaryTetSegments.size()
                  << "\n";
        if (result.deformationRegionSeparationStats.enabled)
            printDeformationRegionSeparationStats(result.deformationRegionSeparationStats);

        std::vector<int> gpuInitialTetBoneOffsets;
        std::vector<int> gpuInitialTetBoneIDs;
        std::vector<float> gpuInitialTetBoneWeights;
        if (opt.gpuTetBoneOptimizer && !gpuRefinementRetries && needPerTetReconstructionErrors && !opt.build.optimization.stopWhenErrorBudgetsReached &&
            opt.build.topology.mode != SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive)
        {
            // The D3D12 optimizer replaces these arrays in-place. Preserve only
            // the initialized fixed-influence cage so the requested per-tet
            // diagnostic can compare the same metric before and after Adam.
            gpuInitialTetBoneOffsets = result.tetBoneOffsets;
            gpuInitialTetBoneIDs = result.tetBoneIDs;
            gpuInitialTetBoneWeights = result.tetBoneWeights;
        }

        if (opt.gpuTetBoneOptimizer && !gpuRefinementRetries && !opt.poseFeedbackEnabled)
        {
            SampleGpu::optimizeTetBoneWeightsD3D12(buildInput, result, opt.build, opt.gpuAdapter, opt.gpuOptimizerExecution);

        }


        if(opt.poseHoldoutSamples>0 && !opt.automaticBuild)
            holdout=SampleIO::validateOriginalPoseHoldout(opt.input,buildInput,result,poseValidation,
                opt.poseFeedbackEnabled?static_cast<std::size_t>(opt.poseFeedbackValidationSamples):0,
                static_cast<std::size_t>(opt.poseHoldoutSamples));
        if(!opt.poseQualityJson.empty())
            SampleIO::writePoseQualityJson(opt.poseQualityJson,result.poseFeedback,holdout);

        std::cout << "Tet cage bone IDs/weights "
                  << (result.optimizedTetBoneWeights ? "optimized" : "initialized")
                  << " for " << result.tetVertices.size() << " vertices"
                  << " using " << result.tetBoneIDs.size() << " flat influences\n";
        const bool cpuOptimizerRequested = opt.build.optimization.enabled;
        const char* optimizerBackendDisplay = opt.gpuTetBoneOptimizer
            ? "D3D12 GPU Adam"
            : (cpuOptimizerRequested ? "CPU Adam" : "none");
        const char* optimizerBackendRecord = opt.gpuTetBoneOptimizer
            ? "d3d12_gpu_adam"
            : (cpuOptimizerRequested ? "cpu_adam" : "none");
        const int optimizerIterationCount =
            (opt.gpuTetBoneOptimizer || cpuOptimizerRequested)
                ? opt.build.optimization.iterations
                : 0;
        printOptimizationResult(
            optimizerBackendDisplay,
            optimizerIterationCount,
            result);

        if (opt.gpuTetBoneOptimizer && !gpuRefinementRetries &&
            result.optimizedTetBoneWeights &&
            needPerTetReconstructionErrors && !result.optimizerBudgetStopping.requested &&
            opt.build.topology.mode != SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive)
        {
            SkinnedTetCageAPI::TetReconstructionRmsComparison comparison =
                SkinnedTetCageAPI::computeTetReconstructionRmsComparison(
                    buildInput,
                    result,
                    gpuInitialTetBoneOffsets,
                    gpuInitialTetBoneIDs,
                    gpuInitialTetBoneWeights,
                    opt.build);
            result.intermediateTetReconstructionRmsSummary =
                comparison.intermediateSummary;
            result.finalTetReconstructionRmsSummary =
                comparison.finalSummary;
            result.tetReconstructionRmsErrors =
                std::move(comparison.finalPerTetErrors);
            if (opt.build.execution.verbose)
            {
                SkinnedTetCageAPI::writeTetReconstructionRmsSummary(
                    std::cout,
                    opt.build.optimization.skinningModel,
                    result.finalTetReconstructionRmsSummary,
                    &result.intermediateTetReconstructionRmsSummary);
            }
        }
        // The comparison has either consumed the snapshot or been skipped.
        // Release its capacity before the optional D3D12 final-scoring context
        // allocates resources on a UMA adapter.
        std::vector<int>().swap(gpuInitialTetBoneOffsets);
        std::vector<int>().swap(gpuInitialTetBoneIDs);
        std::vector<float>().swap(gpuInitialTetBoneWeights);

        printReconstructionStats(
            (std::string("Intermediate ") +
             SkinnedTetCageAPI::skinningInitializationModeName(opt.build.skinning.initializationMode) +
             " cage").c_str(),
            result.intermediateReconstructionError);
        printReconstructionStats("Final cage", result.finalReconstructionError);

        SkinnedTetCageAPI::ReconstructionErrorStats gpuFinalReconstructionError;
        const bool needGpuFinalReconstructionError =
            opt.gpuReconstructionError ||
            (opt.gpuTetBoneOptimizer && !gpuRefinementRetries && opt.build.diagnostics.computeReconstructionError &&
             !opt.build.optimization.stopWhenErrorBudgetsReached);
        if (needGpuFinalReconstructionError)
        {
            gpuFinalReconstructionError = SampleGpu::computeFinalReconstructionErrorD3D12(
                buildInput,
                result,
                opt.build,
                opt.build.execution.threadCount,
                opt.build.execution.verbose,
                opt.gpuAdapter);
            printReconstructionStats("D3D12 final cage", gpuFinalReconstructionError);
        }

        auto ensureTetReconstructionRmsErrors = [&]()
        {
            const std::size_t tetCount = result.tetIndices.size() / 4;
            if (result.tetReconstructionRmsErrors.size() == tetCount) return;
            result.tetReconstructionRmsErrors = SkinnedTetCageAPI::computeTetReconstructionRmsErrorsWithSummary(
                buildInput,
                result,
                opt.build,
                result.finalTetReconstructionRmsSummary);
        };

        if (needPerTetReconstructionErrors)
            ensureTetReconstructionRmsErrors();

        const bool candidateScoreRequested = opt.build.diagnostics.computeCandidateBudgetContributions ||
            opt.build.diagnostics.meanErrorPercentOfDiagonal > 0.0 ||
            opt.build.diagnostics.rmsErrorPercentOfDiagonal > 0.0 ||
            opt.build.diagnostics.maximumErrorPercentOfDiagonal > 0.0 ||
            opt.build.refinement.maxFrameRmsPercentOfDiagonal > 0.0;
        if (candidateScoreRequested)
        {
            // Score after the external optimizer's prune/control solve and any
            // skeleton-aware repair. GPU diagnostics remain a separate record.
            if (!result.finalCandidateScore.absolute.computed)
                result.finalCandidateScore = SkinnedTetCageAPI::computeReconstructionCandidateScore(
                    buildInput, result, opt.build);
            result.finalReconstructionError = result.finalCandidateScore.absolute;
            result.finalTetReconstructionRmsSummary = result.finalCandidateScore.perTetSummary;
            result.finalRelativeReconstructionError = result.finalCandidateScore.relative;
            printRelativeReconstructionStats(result.finalRelativeReconstructionError);
        }
        else if (opt.build.diagnostics.computeReconstructionError || gpuFinalReconstructionError.computed)
        {
            result.finalRelativeReconstructionError = SkinnedTetCageAPI::normalizeReconstructionError(
                gpuFinalReconstructionError.computed ? gpuFinalReconstructionError : result.finalReconstructionError,
                result.finalTetReconstructionRmsSummary, result.sourceBoundingBoxDiagonal,
                opt.build.diagnostics, opt.build.refinement.maxFrameRmsPercentOfDiagonal);
            printRelativeReconstructionStats(result.finalRelativeReconstructionError);
        }

        if (!opt.reconstructionErrorReport.empty())
        {
            sample_utilities::io::ensureOutputParentDirectory(opt.reconstructionErrorReport);
            std::ofstream out(opt.reconstructionErrorReport);
            if (!out) throw std::runtime_error("Could not open reconstruction error report for writing: " + opt.reconstructionErrorReport.string());
            out << std::setprecision(17);
            out << "SkinnedTetCageBuilder reconstruction error report\n";
            writeStatsRecord(out, "intermediate", result.intermediateReconstructionError);
            writeStatsRecord(out, "final", result.finalReconstructionError);
            writeStatsRecord(out, "d3d12_final", gpuFinalReconstructionError);
            writeRelativeReconstructionStatsRecord(out, result.finalRelativeReconstructionError);
            const auto& stop = result.optimizerBudgetStopping;
            out << "optimizer_budget_stopping_requested " << stop.requested << "\n"
                << "optimizer_stopped_on_budgets " << stop.stoppedOnBudgets << "\n"
                << "optimizer_budget_iterations_executed " << stop.iterationsExecuted << "\n"
                << "optimizer_gpu_updates_submitted " << stop.gpuUpdatesSubmitted << "\n"
                << "optimizer_gpu_lookahead_updates_discarded " << stop.gpuLookaheadUpdatesDiscarded << "\n"
                << "optimizer_budget_checks_performed " << stop.checksPerformed << "\n"
                << "optimizer_stopping_budgets_reached " << stop.stoppingError.budgetsReached << "\n";
            const auto& retries = result.postOptimizerRefinement;
            out << "post_optimizer_refinement_requested " << retries.requested << "\n"
                << "post_optimizer_refinement_outcome " << SkinnedTetCageAPI::postOptimizerRefinementOutcomeName(retries.outcome) << "\n"
                << "post_optimizer_refinement_attempts " << retries.attempts.size() << "\n"
                << "post_optimizer_refinement_retry_limit " << retries.retryLimit << "\n"
                << "post_optimizer_refinement_tet_limit " << retries.tetLimit << "\n"
                << "post_optimizer_refinement_optimizer_work_counts_complete " << retries.optimizerWorkCountsComplete << "\n"
                << "post_optimizer_refinement_initial_rms_percent " << retries.initialError.rmsDistancePercentOfDiagonal << "\n"
                << "post_optimizer_refinement_selected_retry " << retries.selectedRetry << "\n"
                << "post_optimizer_refinement_initial_tets " << retries.initialTetCount << "\n"
                << "post_optimizer_refinement_final_tets " << retries.finalTetCount << "\n"
                << "post_optimizer_refinement_total_optimizer_iterations " << retries.totalOptimizerIterations << "\n"
                << "post_optimizer_refinement_total_budget_checks " << retries.totalBudgetChecks << "\n";
            for (std::size_t retry = 0; retry < retries.attempts.size(); ++retry)
            {
                const auto& attempt = retries.attempts[retry];
                out << "post_optimizer_refinement_attempt " << retry + 1 << " " << attempt.inputTetCount << " "
                    << attempt.candidateTetCount << " " << attempt.optimized << " " << attempt.valid << " "
                    << attempt.selectedAsBest << " " << attempt.budgetsReached << " " << attempt.optimizerIterations << " "
                    << attempt.error.rmsDistancePercentOfDiagonal << " " << attempt.error.maxDistancePercentOfDiagonal << "\n";
                if (!attempt.diagnostic.empty())
                    out << "post_optimizer_refinement_attempt_reason " << retry + 1 << " " << attempt.diagnostic << "\n";
            }
            if (candidateScoreRequested)
            {
                const auto& score = result.finalCandidateScore;
                out << "candidate_score_finite_observations " << score.finiteObservations << "\n"
                    << "candidate_reference_contract_checked " << score.referenceContractChecked << "\n"
                    << "candidate_reference_contract_accepted " << score.referenceContractAccepted << "\n"
                    << "candidate_budget_stopping_eligible " << score.eligibleForBudgetStopping << "\n";
                if (opt.build.diagnostics.computeCandidateBudgetContributions)
                {
                    out << "candidate_tet_columns tet_index observations observation_weight mean_distance_contribution mean_squared_distance_contribution mean_percent_contribution mean_squared_percent_contribution maximum_percent worst_frame_rms_percent\n";
                    for (std::size_t ti = 0; ti < score.perTetContributions.size(); ++ti)
                    {
                        const auto& contribution = score.perTetContributions[ti];
                        out << "candidate_tet " << ti << " " << contribution.observationCount << " "
                            << contribution.observationWeight << " " << contribution.meanDistanceContribution << " "
                            << contribution.meanSquaredDistanceContribution << " " << contribution.meanPercentOfDiagonalContribution << " "
                            << contribution.meanSquaredPercentOfDiagonalContribution << " " << contribution.maximumPercentOfDiagonal << " "
                            << contribution.maximumFrameRmsPercentOfDiagonal << "\n";
                    }
                }
            }
            writeOptimizationResultRecord(
                out,
                optimizerBackendRecord,
                optimizerIterationCount,
                result);
            out << "per_tet_rms_metric maximum_over_frames_of_area_weighted_per_tet_rms_distance\n";
            out << "per_tet_rms_units model_units\n";
            out << "per_tet_rms_representation fixed_influence_cage\n";
            writePerTetRmsSummaryRecord(
                out,
                "per_tet_rms_intermediate",
                result.intermediateTetReconstructionRmsSummary);
            writePerTetRmsSummaryRecord(
                out,
                "per_tet_rms_final",
                result.finalTetReconstructionRmsSummary);
        }

        if (!opt.preCompactionCageObj.empty())
        {
            if (result.preCompactionTetIndices.empty())
                throw std::runtime_error("--write-pre-compaction-cage was requested, but the API did not return a snapshot");
            SampleIO::writeRawTetCageObj(
                opt.preCompactionCageObj,
                result.preCompactionTetVertices,
                result.preCompactionTetIndices,
                opt.writeEdges);
        }

        if (!opt.reconstructionErrorColorObj.empty())
        {
            const std::vector<SkinnedTetCageAPI::vec3f>& colorCageVertices =
                result.tetVertices;
            SampleIO::writeReconstructionErrorColoredTetObj(
                opt.reconstructionErrorColorObj,
                colorCageVertices,
                result.tetIndices,
                result.tetReconstructionRmsErrors,
                opt.reconstructionErrorColorMax);
        }

        if (!opt.vertexErrorColorObj.empty())
        {
            const SkinnedTetCageAPI::ReconstructionErrorSurface errorSurface =
                SkinnedTetCageAPI::computeReconstructionErrorSurface(
                    buildInput,
                    result,
                    opt.build);
            SampleIO::writeReconstructionErrorSurfaceColoredObj(
                opt.vertexErrorColorObj,
                errorSurface,
                opt.vertexErrorMode == SampleCLI::VertexErrorMode::Rms,
                opt.vertexErrorColorMax);
        }

        if (!opt.clippedTetSurfaceObj.empty())
        {
            SampleIO::writeClippedTetSurfaceObj(
                opt.clippedTetSurfaceObj,
                result.clippedTetSurfaceMeshes,
                input.sourceTriangleProvenance,
                input.sourceTriangleTangentFrameSigns,
                clippedSurfacePlaneOffset,
                result.skeletonAdaptiveQuality.computed ? &result.skeletonAdaptiveQuality : nullptr,
                &result.skinningBindTransform);
        }

        if (!opt.skeletonQualityJson.empty())
            SampleIO::writeSkeletonAdaptiveQualityJson(opt.skeletonQualityJson, result, input.sourceTriangleProvenance);

        if (!opt.exclusionBindingsOutput.empty())
            SampleIO::writeSurfaceExclusionBindings(opt.exclusionBindingsOutput, result.surfaceExclusion);

        if (result.tetIndices.empty())
        {
            std::cerr << "No tetrahedra were generated. Try smaller --cells values or verify the source mesh.\n";
            return 2;
        }

        SampleIO::writeTetObj(
            opt.output,
            result.tetVertices,
            result.tetIndices,
            result.tetBoneOffsets,
            result.tetBoneIDs,
            result.tetBoneWeights,
            result.tetReconstructionRmsErrors,
            opt.writeTetReconstructionErrors,
            opt.writeEdges,
            &result);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "Error: " << e.what() << "\n";
        return 1;
    }
}
