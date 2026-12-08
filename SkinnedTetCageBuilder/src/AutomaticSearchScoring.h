// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib
#pragma once

#include "ModelIO.h"
#include <cmath>
#include <functional>
#include <memory>

namespace SampleIO
{

// The report must outlive the search. Cache only owned geometry and evaluated
// matrices; never retain the controller's temporary sampling callback.
inline std::function<double(const SkinnedTetCageAPI::BuildInput&,
    const SkinnedTetCageAPI::BuildResult&, const SkinnedTetCageAPI::BuildOptions&,
    const SkinnedTetCageAPI::PoseFeedbackInput&)>
makeAutomaticSearchErrorMetric(int samplesPerClip, AutomaticSearchReportInfo& report,
    std::size_t maximumPoses = 262144)
{
    namespace api = SkinnedTetCageAPI;
    if (samplesPerClip < 2 || static_cast<std::size_t>(samplesPerClip) > maximumPoses)
        throw std::runtime_error("Automatic error scoring needs a bounded grid of at least two poses per clip");
    report.objective = api::BuildConfigurationObjective::MeanError;
    report.errorSamplesPerClip = samplesPerClip;
    report.errorMetric = "area_weighted_clipped_surface_rms_percent_of_active_source_diagonal";
    report.errorPoses.clear();
    struct State
    {
        api::BuildInput input;
        bool initialized = false;
    };
    auto state = std::make_shared<State>();
    return [state, samplesPerClip, maximumPoses, &report](const api::BuildInput& source,
        const api::BuildResult& candidate, const api::BuildOptions& policy,
        const api::PoseFeedbackInput& common)
    {
        policy.execution.checkBudget();
        const auto poses = api::detail::configurationPoseGrid(common.validationPoses,
            static_cast<std::size_t>(samplesPerClip), maximumPoses);
        if (!state->initialized)
        {
            // The public diagnostic needs these immutable source fields only.
            // Avoid copying the current, candidate-specific fitting frame bank
            // or unrelated vertex attributes and skeleton-construction data.
            auto& input = state->input;
            input.sourceBindVertices = source.sourceBindVertices;
            input.sourceTriangleIndices = source.sourceTriangleIndices;
            input.sourceBoneInfluenceCount = source.sourceBoneInfluenceCount;
            input.sourceBoneIDs = source.sourceBoneIDs;
            input.sourceBoneWeights = source.sourceBoneWeights;
            input.surfaceExclusion = source.surfaceExclusion;
            input.skinningBindTransform = source.skinningBindTransform;
            input.runtimePoseInfo = poses;
            input.boneSkinningMatrices.resize(poses.size());
            for (std::size_t i = 0; i < poses.size(); ++i)
            {
                policy.execution.checkBudget();
                common.samplePose(poses[i], input.boneSkinningMatrices[i]);
            }
            report.errorPoses = poses;
            state->initialized = true;
        }
        else
        {
            if (poses.size() != state->input.runtimePoseInfo.size())
                throw std::runtime_error("Automatic error-scoring pose bank changed between candidates");
            for (std::size_t i = 0; i < poses.size(); ++i)
                if (poses[i].animationIndex != state->input.runtimePoseInfo[i].animationIndex ||
                    poses[i].timeSeconds != state->input.runtimePoseInfo[i].timeSeconds)
                    throw std::runtime_error("Automatic error-scoring pose bank changed between candidates");
        }
        auto measuredPolicy = policy;
        measuredPolicy.execution.verbose = false;
        const auto score = api::computeReconstructionCandidateScore(state->input, candidate, measuredPolicy);
        // Scoring is a synchronous public diagnostic transaction. A late score
        // cannot consume the reserve and then publish an unvalidated field.
        policy.execution.checkBudget();
        const double error = score.relative.rmsDistancePercentOfDiagonal;
        if (!score.finiteObservations || !score.relative.computed ||
            !score.referenceContractAccepted || !std::isfinite(error) || error < 0.0)
            throw api::BuildConfigurationError(api::BuildConfigurationFailure::ConstructionQuality,
                "Automatic common-pose scoring needs finite, positive-area, admissible reconstruction observations");
        return error;
    };
}

} // namespace SampleIO
