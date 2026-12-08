// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// File loading and console/CSV presentation for API-owned keyframe refinement.
// Selection, numerical scoring, topology changes and rebinding live in the header.
#include "pch.h"
#include "../../utilities/OutputDirectories.h"
#include "AdaptiveRefine.h"
#include "ObjIo.h"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <utility>

namespace tetcage_app
{
namespace fs = std::filesystem;

TetCageAPI::CageBuildResult maybeRunAdaptiveCageRefinement(
    const Options& opt, const TetCageAPI::TriangleMesh& sourceMesh,
    TetCageAPI::CageBuildResult initialBuild, std::ostream& out)
{
    using namespace TetCageAPI;
    TriangleMesh scratch;
    KeyframeMeshSequence sequence;
    sequence.frameCount = opt.inputs.empty() ? 0u : opt.inputs.size() - 1u;
    sequence.frame = [&](std::size_t i) -> const TriangleMesh&
    { scratch = loadObjOrThrow(opt.inputs[i + 1u]); return scratch; };
    AdaptiveKeyframeRefinementOptions policy;
    policy.maxPasses = opt.adaptiveRefineCageKeyframes ? opt.adaptiveRefinePasses : 0;
    policy.targetRms = opt.targetReconstructionRms;
    policy.targetMax = opt.targetReconstructionMax;
    policy.splitTopFraction = opt.adaptiveRefineTopFraction;
    policy.maxSplitTetsPerPass = static_cast<std::size_t>(opt.adaptiveRefineMaxTets);
    policy.normalWeight = opt.optNormalWeight;
    policy.observe = [&](AdaptiveKeyframeRefinementEvent event, const AdaptiveKeyframeRefinementPass& pass)
    {
        switch (event)
        {
        case AdaptiveKeyframeRefinementEvent::Started:
            out << "Running error-driven local cage refinement over binding-mode keyframe cages...\n"; break;
        case AdaptiveKeyframeRefinementEvent::Evaluated:
            out << "  adaptive pass " << (pass.passIndex + 1u) << '/' << policy.maxPasses
                << ": RMS=" << pass.rmsDistance << ", max=" << pass.maxDistance << ", samples=" << pass.sampleCount << '\n'; break;
        case AdaptiveKeyframeRefinementEvent::SplitSelected:
            out << "  splitting " << pass.selectedTetCount << " high-error tetrahedron"
                << (pass.selectedTetCount == 1u ? "" : "s") << " with 1-to-4 local refinement.\n"; break;
        case AdaptiveKeyframeRefinementEvent::Refined:
            out << "  refined cage now has " << pass.outputVertexCount << " vertices and " << pass.outputTetCount << " tetrahedra.\n"; break;
        }
    };
    auto result = refineCageForKeyframes(sourceMesh, std::move(initialBuild), sequence, makeCageBuildOptions(opt), policy);
    if (result.stop == AdaptiveKeyframeRefinementStop::SingleTetrahedron)
        out << "Adaptive local cage refinement skipped: --single-tet-cage has no local tet structure to refine.\n";
    else if (result.stop == AdaptiveKeyframeRefinementStop::ErrorTargetReached)
        out << "  adaptive refinement stopped: requested reconstruction-error target reached.\n";
    else if (result.stop == AdaptiveKeyframeRefinementStop::NoEligibleTets)
        out << "  adaptive refinement stopped: no eligible high-error tetrahedra selected.\n";
    return std::move(result.build);
}

void writeAnimatedTetQualityStatsIfRequested(
    const Options& opt,
    const TetCageAPI::TetCageMesh& cage,
    const std::vector<std::vector<TetCageAPI::vec3f>>& cageKeyframes,
    std::ostream& out)
{
    if (!opt.writeAnimatedTetQualityStats || cageKeyframes.empty())
    {
        return;
    }

    const fs::path path = opt.animatedTetQualityStatsPath.empty()
        ? opt.outDir / "animated_tet_quality_stats.csv" : opt.animatedTetQualityStatsPath;
    const TetCageAPI::AnimatedTetQualityStats stats = TetCageAPI::computeAnimatedTetQualityStats(cage, cageKeyframes);

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream file(path, std::ios::binary);
    if (!file)
    {
        throw std::runtime_error("Could not open animated tet quality CSV for writing: " + path.string());
    }
    file << "frame,tet_count,inverted_tets,degenerate_tets,min_signed_volume6,min_abs_volume6,max_abs_volume6,min_volume_ratio_to_reference,min_altitude_over_max_edge,max_edge_length\n";
    file << std::setprecision(17);
    for (std::size_t i = 0; i < stats.perFrame.size(); ++i)
    {
        const TetCageAPI::TetQualityStats& s = stats.perFrame[i];
        file << i << ',' << s.tetCount << ',' << s.invertedTetCount << ',' << s.degenerateTetCount << ','
             << s.minSignedVolume6 << ',' << s.minAbsVolume6 << ',' << s.maxAbsVolume6 << ','
             << s.minVolumeRatioToReference << ',' << s.minAltitudeOverMaxEdge << ',' << s.maxEdgeLength << '\n';
    }
    const TetCageAPI::TetQualityStats& a = stats.aggregate;
    file << "aggregate," << a.tetCount << ',' << a.invertedTetCount << ',' << a.degenerateTetCount << ','
         << a.minSignedVolume6 << ',' << a.minAbsVolume6 << ',' << a.maxAbsVolume6 << ','
         << a.minVolumeRatioToReference << ',' << a.minAltitudeOverMaxEdge << ',' << a.maxEdgeLength << '\n';

    out << "Wrote " << path.string() << '\n';
    if (a.invertedTetCount > 0u || a.degenerateTetCount > 0u)
    {
        out << "  warning: animated tet quality report found " << a.invertedTetCount
            << " inverted and " << a.degenerateTetCount << " degenerate tet instances over the cage sequence.\n";
    }
}

} // namespace tetcage_app
