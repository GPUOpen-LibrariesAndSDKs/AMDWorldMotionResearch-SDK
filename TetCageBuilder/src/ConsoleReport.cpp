// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// ConsoleReport.cpp
// -----------------
// Centralized console output for the sample executable. Keeping reporting here
// avoids mixing formatting with the high-level API call sequence in main.cpp.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   Console output is centralized so the sample app reports the exact runtime
//   defaults that matter for reproducibility: output directory, thread mode, unit
//   vs area-scaled triangle normals, and the active augmented-clipping offset.
//   This is intentionally separate from command-line parsing so tests and future
//   front ends can reuse the same reporting style.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "ConsoleReport.h"

#include <iostream>
#include <string>

namespace tetcage_app
{
namespace
{
const char* singleTetMethodName(TetCageAPI::SingleTetConstructionMethod method)
{
    switch (method)
    {
    case TetCageAPI::SingleTetConstructionMethod::Sphere: return "sphere";
    case TetCageAPI::SingleTetConstructionMethod::Pca: return "pca";
    case TetCageAPI::SingleTetConstructionMethod::Optimize: return "optimize";
    }
    return "optimize";
}

const char* compactionModeName(TetCageAPI::CompactionCandidateMode mode)
{
    switch (mode)
    {
    case TetCageAPI::CompactionCandidateMode::ConservativeContact: return "conservative-contact";
    case TetCageAPI::CompactionCandidateMode::Boundary: return "boundary";
    case TetCageAPI::CompactionCandidateMode::BoundarySplit: return "boundary-split";
    case TetCageAPI::CompactionCandidateMode::BoundaryVertexEdgeSplit: return "boundary-vertex-edge-split";
    }
    return "conservative-contact";
}


}

void printStartupSummary(std::ostream& out, const Options& opt)
{
    out << "TetCageBuilder startup configuration\n";
    out << "  output directory: " << opt.outDir.string() << '\n';
    out << "  clip plane offset: " << opt.clipPlaneOffset << " object units\n";
    out << "  triangle normal basis: " << (opt.unitNormal ? "unit normal" : "area-scaled cross normal") << '\n';
    out << "  worker threads: " << (opt.threadCount == 0 ? std::string("auto") : std::to_string(opt.threadCount)) << '\n';
    out << "  console reconstruction error report: "
        << (opt.printReconstructionDistanceStats ? "enabled" : "disabled") << '\n';
    out << "  per-tet reconstruction error records in source cage OBJ: "
        << (opt.writePerTetReconstructionErrors ? "enabled" : "disabled") << '\n';
    out << "  single-tetrahedron cage: "
        << (opt.singleTetCage
            ? (std::string(singleTetMethodName(opt.singleTetMethod)) +
               (opt.singleTetMinYFace ? " + minimum-Y base face" : "") +
               (opt.singleTetShrink ? " + vertex shrink" : ""))
            : std::string("disabled")) << '\n';
    out << "  frame-0 cage compaction: "
        << (opt.compactCage ? compactionModeName(opt.compactionMode) : "disabled") << '\n';
    out << "  adaptive local cage refinement: "
        << (opt.adaptiveRefineCageKeyframes ? (std::to_string(opt.adaptiveRefinePasses) + " pass(es)") : std::string("disabled")) << '\n';
    out << "  deformation-region separation: "
        << (opt.deformationRegionSeparation.enabled
            ? (std::to_string(opt.deformationRegionSeparation.maxRefinementPasses) +
               " refinement pass(es), " +
               std::to_string(opt.deformationRegionSeparation.maxMotionSamples) +
               " max motion sample(s)")
            : std::string("disabled")) << '\n';
    if (opt.deformationRegionSeparation.enabled)
    {
        const TetCageAPI::DeformationRegionSeparationOptions& rs =
            opt.deformationRegionSeparation;
        out << "    min edge / motion threshold: "
            << rs.minEdgeLength << " / " << rs.motionThreshold
            << " (0=auto)\n";
        out << "    source weld position/motion tolerances: "
            << rs.sourceWeldTolerance << " / " << rs.sourceWeldMotionTolerance
            << " (0=auto)\n";
        out << "    feature overlap / min patch area fraction: "
            << rs.featureOverlapThreshold << " / " << rs.minPatchAreaFraction << '\n';
    }
    out << "  animated tet quality CSV: "
        << (opt.writeAnimatedTetQualityStats ? "enabled" : "disabled") << '\n';
    if (opt.writePreCompactionCage)
    {
        out << "  pre-compaction cage export: enabled" << '\n';
    }
    if (opt.refineCageKeyframes)
    {
        out << "  cage refinement optimizer backend: " << toString(opt.optimizerBackend) << '\n';
    }
    out << "  triangle exclusion input: "
        << opt.excludedSourceTriangleIndices.size() << " explicit triangle ID(s), "
        << opt.excludedSourceVertexIndices.size() << " selected vertex ID(s)\n";
    if (opt.writeReconstructionDistanceStats)
    {
        const std::filesystem::path statsPath = opt.reconstructionDistanceStatsPath.empty()
            ? (opt.outDir / "reconstruction_distance_stats.csv")
            : opt.reconstructionDistanceStatsPath;
        out << "  reconstruction distance stats: " << statsPath.string() << '\n';
    }
}

void printMeshSummary(
    std::ostream& out,
    const std::filesystem::path& path,
    const TetCageAPI::TriangleMesh& mesh)
{
    out << "Loaded source mesh: " << path.string() << '\n';
    out << "  vertices:   " << mesh.positions.size() << '\n';
    out << "  triangles:  " << (mesh.indices.size() / 3u) << '\n';
    out << "  attributes: " << mesh.attributes.size() << '\n';
    for (const TetCageAPI::VertexAttribute& attr : mesh.attributes)
    {
        out << "    " << attr.name << " components=" << attr.components;
        if (attr.postClip == TetCageAPI::AttributePostProcess::NormalizeVec3)
        {
            out << " postClip=NormalizeVec3";
        }
        out << '\n';
    }
}

void printBuildSummary(
    std::ostream& out,
    const TetCageAPI::CageBuildResult& build,
    const Options& opt)
{
    if (opt.singleTetCage)
    {
        out << "Built single-tetrahedron cage with method: "
            << singleTetMethodName(opt.singleTetMethod)
            << (opt.singleTetMinYFace ? " + minimum-Y horizontal base face" : "")
            << (opt.singleTetShrink ? " + vertex shrink" : "") << "\n";
    }
    else
    {
        out << "Built cage grid: "
            << build.cage.nx << " x " << build.cage.ny << " x " << build.cage.nz << " cells\n";
    }
    out << "  API/app worker threads: " << (opt.threadCount == 0 ? std::string("auto") : std::to_string(opt.threadCount)) << '\n';
    if (needsDeformationBindings(opt))
    {
        out << "  keyframe deformation/refinement parallelism: " << toString(opt.deformParallelism) << '\n';
    }
    out << "  initial cage vertices: " << build.cullStats.inputVertices << '\n';
    out << "  initial tetrahedra:    " << build.cullStats.inputTets << '\n';
    if (opt.singleTetCage)
    {
        out << "  regular-grid empty-tet culling skipped because --single-tet-cage was set.\n";
    }
    else if (!opt.keepEmptyTets)
    {
        out << "  kept tetrahedra:       " << build.cullStats.outputTets << " / " << build.cullStats.inputTets << '\n';
        out << "  removed tetrahedra:    " << (build.cullStats.inputTets - build.cullStats.outputTets) << '\n';
        out << "  compacted vertices:    " << build.cullStats.outputVertices << " / " << build.cullStats.inputVertices << '\n';
    }
    else
    {
        out << "  clipping-based culling skipped because --keep-empty-tets was set.\n";
    }
    if (build.deformationRegionSeparationStats.enabled)
    {
        const TetCageAPI::DeformationRegionSeparationStats& rs =
            build.deformationRegionSeparationStats;
        out << "Deformation-region separation:\n";
        out << "  sampled motion frames:        " << rs.sampledMotionFrames << '\n';
        out << "  motion-weld representatives:  " << rs.sourceWeldedVertexCount << '\n';
        out << "  initial/final mixed tets:     "
            << rs.initialMixedTetCount << " / " << rs.finalMixedTetCount << '\n';
        out << "  refinement passes:            " << rs.refinementPassesExecuted << '\n';
        out << "  mixed tets subdivided:        " << rs.mixedTetsSubdivided << '\n';
        out << "  empty refined children culled:" << ' ' << rs.emptyChildrenRemoved << '\n';
        out << "  unsupported faces cut:        " << rs.unsupportedFacesCut << '\n';
        out << "  source-continuation faces kept:" << ' '
            << rs.sourceContinuationMustLinkFaceCount << '\n';
        out << "  conservative faces kept:      "
            << rs.conservativeMustLinkFaceCount << '\n';
        out << "  must-link conflicts/pairs:    "
            << rs.mustLinkConflictCount << " / "
            << rs.unresolvedCannotLinkPairCount << '\n';
        out << "  split originals/copies:       "
            << rs.originalVerticesSplit << " / " << rs.splitCopiesCreated << '\n';
        out << "  cut interfaces:               " << rs.cutInterfaceCount << '\n';
        out << "  local clipping-domain refs:   "
            << rs.localClippingDomainTriangleReferenceCount << '\n';
        out << "  final deformation regions:    " << rs.finalRegionCount << '\n';
        if (rs.finalMixedTetCount != 0u)
        {
            out << "  warning: unresolved mixed tets were retained conservatively; "
                << "increase --region-separation-max-passes or reduce "
                << "--region-separation-min-edge after inspecting the result.\n";
        }
    }
    if (build.compactionStats.enabled)
    {
        const TetCageAPI::CageCompactionStats& cs = build.compactionStats;
        out << "Cage compaction: " << compactionModeName(cs.candidateMode) << '\n';
        out << "  scratch clipped tets:       " << cs.scratchClippedTetCount << '\n';
        out << "  scratch clipped vertices:   " << cs.scratchClippedVertexCount << '\n';
        out << "  scratch area records:       " << cs.scratchAreaRecordCount << '\n';
        out << "  candidates:                 " << cs.candidateCount << '\n';
        out << "  accepted axis moves:        " << cs.acceptedMoveCount << '\n';
        out << "  split copies created/welded/kept: "
            << cs.createdSplitCopies << " / " << cs.weldedSplitCopies << " / " << cs.keptMovedSplitCopies << '\n';
        out << "  rejected containment/new-area/orientation/volume/shape/non-finite: "
            << cs.rejectedContainment << " / "
            << cs.rejectedNewArea << " / "
            << cs.rejectedOrientation << " / "
            << cs.rejectedVolume << " / "
            << cs.rejectedShape << " / "
            << cs.rejectedNonFinite << '\n';
        out << "  max / average accepted move: "
            << cs.maxAcceptedMove << " / " << cs.averageAcceptedMove << '\n';
        out << "  final min/max volume ratio:  "
            << cs.minFinalVolumeRatio << " / " << cs.maxFinalVolumeRatio << '\n';
        out << "  final min altitude ratio:    " << cs.minFinalAltitudeRatio << '\n';
    }
    out << "Final cage vertices: " << build.cage.vertices.size() << '\n';
    out << "Final tetrahedra:    " << (build.cage.tetrahedra.size() / 4u) << '\n';
    out << "Triangle ownership:\n";
    out << "  active source triangles:   " << build.triangleExclusion.activeTriangleCount << '\n';
    out << "  excluded source triangles: " << build.triangleExclusion.excludedTriangleCount << '\n';
    out << "  shared boundary vertices:  " << build.triangleExclusion.sharedBoundaryVertexCount << '\n';
    out << "  ownership boundary edges:  " << build.triangleExclusion.boundaryEdges.size() << '\n';

    if (!needsDeformationBindings(opt))
    {
        out << "Deformation bindings: skipped because only one source mesh was supplied.\n";
    }
    else if (opt.bindingMode == TetCageAPI::BindingMode::Pca)
    {
        out << "Built PCA bindings:               " << build.bindingStats.pcaBindings
            << " using " << opt.pcaNeighborCount << " closest source vertices\n";
        out << "Source fallbacks to triangles:    " << build.bindingStats.pcaSourceFallbacks << '\n';
    }
    else
    {
        out << "Built triangle bindings:          " << build.bindingStats.triangleBindings << '\n';
    }
    if (needsDeformationBindings(opt) &&
        build.deformationRegionSeparationStats.enabled)
    {
        out << "Region-restricted bindings:        "
            << build.bindingStats.regionRestrictedBindings << '\n';
        out << "Missing-region-domain fallbacks:   "
            << build.bindingStats.missingRegionDomainFallbacks << '\n';
        if (build.bindingStats.missingRegionDomainFallbacks != 0u)
        {
            out << "  warning: one or more cage vertices had no region ownership "
                << "domain and used an unrestricted nearest-source fallback.\n";
        }
    }
}

void printClippedTetWriteStats(std::ostream& out, const ClippedTetWriteStats& stats)
{
    out << "  directory:          " << stats.directory.string() << '\n';
    out << "  files written:      " << stats.files << '\n';
    out << "  non-empty files:    " << stats.nonEmptyFiles << '\n';
    out << "  clipped fragments:  " << stats.fragments << '\n';
    out << "  output vertices:    " << stats.outputVertices << '\n';
    out << "  output triangles:   " << stats.outputTriangles << '\n';
}

void printCombinedClippedWriteStats(std::ostream& out, const CombinedClippedWriteStats& stats)
{
    out << "  OBJ:                " << stats.objPath.string() << '\n';
    out << "  MTL:                " << stats.mtlPath.string() << '\n';
    out << "  colored meshes:     " << stats.coloredMeshes << '\n';
    out << "  clipped fragments:  " << stats.fragments << '\n';
    out << "  output vertices:    " << stats.outputVertices << '\n';
    out << "  output triangles:   " << stats.outputTriangles << '\n';
}


} // namespace tetcage_app
