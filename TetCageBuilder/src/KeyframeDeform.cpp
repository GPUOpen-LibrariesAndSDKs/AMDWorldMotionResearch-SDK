// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// KeyframeDeform.cpp
// ------------------
// Orchestrates ordinary binding-based keyframe deformation for the sample program.
// It can parallelize either within each keyframe over cage vertices, or across
// keyframes when --deform-parallelism keyframes is selected.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   This is the non-optimizer keyframe path. It evaluates the triangle/PCA binding
//   records produced for frame 0 on each later OBJ. The two scheduling modes avoid
//   nested oversubscription: vertex-parallel mode uses the API's internal worker
//   threads for one keyframe at a time, while keyframe-parallel mode runs several
//   independent keyframes concurrently and uses one deformation thread per job.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "KeyframeDeform.h"

#include "MeshUtils.h"
#include "ParallelForItems.h"
#include "ObjIo.h"
#include "ReconstructionStats.h"

#include <algorithm>
#include <filesystem>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace tetcage_app
{
namespace
{
namespace fs = std::filesystem;

struct PerKeyframeResult
{
    fs::path outputPath;
    std::size_t pcaEvaluationFallbacks = 0;
    bool hasDistanceStats = false;
    TetCageAPI::EmbeddedSurfaceDistanceStats distanceStats;
    bool hasPerTetDistanceStats = false;
    TetCageAPI::EmbeddedSurfacePerTetDistanceStats perTetDistanceStats;
    std::vector<TetCageAPI::vec3f> cageVertices;
    std::string message;
};

void requireUniqueDeformedOutputPaths(const Options& opt)
{
    std::unordered_set<std::string> paths;
    for (std::size_t i = 1u; i < opt.inputs.size(); ++i)
    {
        const fs::path outPath = opt.outDir / (opt.inputs[i].stem().string() + "_deformed_tet_cage.obj");
        const std::string key = outPath.lexically_normal().string();
        if (!paths.insert(key).second)
        {
            throw std::runtime_error(
                "Two keyframes would write the same deformed cage OBJ path: " + key +
                ". Use distinct input file stems or a separate output directory.");
        }
    }
}

PerKeyframeResult processOneKeyframe(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    const std::vector<int>& visualizationFaces,
    const TetCageAPI::EmbeddedTetSurface* embeddedForDistanceStats,
    std::size_t keyframeInputIndex,
    int perKeyframeDeformThreads)
{
    const fs::path& inputPath = opt.inputs[keyframeInputIndex];
    const TetCageAPI::TriangleMesh keyframeMesh = loadObjOrThrow(inputPath);
    requireSameTopology(sourceMesh, keyframeMesh, inputPath.string());

    TetCageAPI::DeformOptions deformOptions = makeDeformOptions(opt);
    deformOptions.threadCount = perKeyframeDeformThreads;

    PerKeyframeResult result;
    const std::vector<TetCageAPI::vec3f> deformedCageVertices = TetCageAPI::deformCageVertices(
        keyframeMesh,
        build.bindings,
        deformOptions,
        &result.pcaEvaluationFallbacks);

    if (embeddedForDistanceStats)
    {
        if (wantsReconstructionDistanceReport(opt))
        {
            result.distanceStats = TetCageAPI::computeEmbeddedSurfaceDistanceStats(
                keyframeMesh,
                *embeddedForDistanceStats,
                deformedCageVertices,
                perKeyframeDeformThreads);
            result.hasDistanceStats = true;
        }
        if (wantsPerTetReconstructionErrorOutput(opt))
        {
            result.perTetDistanceStats = TetCageAPI::computeEmbeddedSurfacePerTetDistanceStats(
                keyframeMesh,
                *embeddedForDistanceStats,
                deformedCageVertices,
                perKeyframeDeformThreads);
            result.hasPerTetDistanceStats = true;
        }
    }

    result.cageVertices = deformedCageVertices;
    result.outputPath = opt.outDir / (inputPath.stem().string() + "_deformed_tet_cage.obj");
    writeTetObj(
        result.outputPath,
        deformedCageVertices,
        build.cage.tetrahedra,
        visualizationFaces,
        nullptr,
        std::string(),
        &build);

    std::ostringstream msg;
    if (opt.bindingMode == TetCageAPI::BindingMode::Pca && result.pcaEvaluationFallbacks > 0u)
    {
        msg << "  PCA frame fallbacks while deforming "
            << inputPath.filename().string() << ": " << result.pcaEvaluationFallbacks << '\n';
    }
    msg << "Wrote " << result.outputPath.string() << '\n';
    result.message = msg.str();
    return result;
}
} // namespace

KeyframeDeformStats deformAndWriteKeyframes(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    const std::vector<int>& visualizationFaces,
    std::ostream& out)
{
    KeyframeDeformStats stats;
    if (!needsDeformationBindings(opt))
    {
        return stats;
    }

    const std::size_t keyframeCount = opt.inputs.size() - 1u;
    stats.keyframes = keyframeCount;
    stats.cageKeyframes.push_back(build.cage.vertices);
    requireUniqueDeformedOutputPaths(opt);

    out << "Deforming " << keyframeCount << " keyframe"
        << (keyframeCount == 1u ? "" : "s")
        << " using " << toString(opt.deformParallelism) << " parallelism.\n";

    TetCageAPI::EmbeddedTetSurface embeddedForDistanceStats;
    std::vector<ReconstructionDistanceStatsRow> distanceRows;
    const TetCageAPI::EmbeddedTetSurface* embeddedPtr = nullptr;
    if (wantsEmbeddedSurfaceDiagnostics(opt))
    {
        out << "Building embedded clipped source surface for reconstruction error/per-tet diagnostics...\n";
        embeddedForDistanceStats = TetCageAPI::buildEmbeddedSurfaceSamples(sourceMesh, build.cage, opt.threadCount);
        embeddedPtr = &embeddedForDistanceStats;
        out << "  embedded vertices:  " << embeddedForDistanceStats.vertexCount << '\n';
        out << "  embedded triangles: " << embeddedForDistanceStats.triangleCount << '\n';

        if (wantsReconstructionDistanceReport(opt))
        {
            ReconstructionDistanceStatsRow sourceRow;
            sourceRow.frameInputIndex = 0u;
            sourceRow.inputName = opt.inputs.front().filename().string();
            sourceRow.stage = "source";
            sourceRow.stats = TetCageAPI::computeEmbeddedSurfaceDistanceStats(
                sourceMesh,
                embeddedForDistanceStats,
                build.cage.vertices,
                opt.threadCount);
            distanceRows.push_back(sourceRow);
            if (opt.printReconstructionDistanceStats)
            {
                printReconstructionDistanceStatsRow(out, sourceRow);
            }
        }
    }

    std::vector<PerKeyframeResult> results(keyframeCount);

    if (opt.deformParallelism == DeformParallelism::Keyframes)
    {
        detail::parallelForItems(
            keyframeCount,
            opt.threadCount,
            [&](std::size_t localIndex)
            {
                // The outer loop owns the workers in this mode, so each keyframe
                // deformation uses one API worker to avoid nested oversubscription.
                results[localIndex] = processOneKeyframe(
                    opt,
                    sourceMesh,
                    build,
                    visualizationFaces,
                    embeddedPtr,
                    localIndex + 1u,
                    1);
            });
    }
    else
    {
        for (std::size_t localIndex = 0; localIndex < keyframeCount; ++localIndex)
        {
            results[localIndex] = processOneKeyframe(
                opt,
                sourceMesh,
                build,
                visualizationFaces,
                embeddedPtr,
                localIndex + 1u,
                opt.threadCount);
        }
    }

    for (std::size_t localIndex = 0u; localIndex < results.size(); ++localIndex)
    {
        const PerKeyframeResult& r = results[localIndex];
        stats.totalPcaEvaluationFallbacks += r.pcaEvaluationFallbacks;
        stats.cageKeyframes.push_back(r.cageVertices);
        out << r.message;
        if (r.hasPerTetDistanceStats)
        {
            mergePerTetDistanceStats(stats.perTetReconstructionErrors, r.perTetDistanceStats);
        }
        if (r.hasDistanceStats)
        {
            ReconstructionDistanceStatsRow row;
            row.frameInputIndex = localIndex + 1u;
            row.inputName = opt.inputs[localIndex + 1u].filename().string();
            row.stage = "deformed";
            row.stats = r.distanceStats;
            distanceRows.push_back(row);
            if (opt.printReconstructionDistanceStats)
            {
                printReconstructionDistanceStatsRow(out, row);
            }
        }
    }

    if (opt.writeReconstructionDistanceStats)
    {
        const fs::path statsPath = reconstructionDistanceStatsOutputPath(opt);
        writeReconstructionDistanceStatsCsv(statsPath, distanceRows);
        out << "Wrote " << statsPath.string() << '\n';
    }

    return stats;
}

} // namespace tetcage_app
