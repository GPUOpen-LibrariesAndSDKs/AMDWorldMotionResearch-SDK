// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// main.cpp
// --------
// Thin sample executable for the header-only TetCageBuilder API. The intent is
// to show the high-level workflow: load OBJ data, build/cull/compact/bind the
// initial cage, optionally refine topology and rebuild bindings, generate final
// clipped meshes and cage keyframes, and write demonstration output.
// All core geometry and optimization functionality lives in TetCageAPI.h.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   main() is intentionally a short sample of the API workflow rather than the
//   place where algorithms live. The sequence is: parse options, load frame 0,
//   let buildCage(...) cull and optionally compact before creating bindings, run
//   optional topology refinement with binding rebuilds, create final clipped
//   mini-meshes, and then generate or optimize cage keyframes and diagnostics.
//   All reusable geometry and optimization code remains in TetCageAPI.h.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "TetCageAPI.h"
#include "AdaptiveRefine.h"
#include "CageOptimize.h"
#include "CliOptions.h"
#include "ClippedTetExport.h"
#include "ConsoleReport.h"
#include "KeyframeDeform.h"
#include "MeshUtils.h"
#include "ObjIo.h"
#include "ReconstructionStats.h"
#include "TriangleExclusionIo.h"

#include <filesystem>
#include <iostream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

int main(int argc, char** argv)
{
    try
    {
        // Parse and validate the command line once, then keep the rest of main()
        // as a readable example of the API sequence.
        const tetcage_app::Options opt = tetcage_app::parseArgs(argc, argv);
        fs::create_directories(opt.outDir);
        tetcage_app::printStartupSummary(std::cout, opt);

        // Frame 0 is both the static source mesh and the reference keyframe for
        // all later binding/refinement operations.
        const fs::path sourcePath = opt.inputs.front();
        const TetCageAPI::TriangleMesh sourceMesh = tetcage_app::loadObjOrThrow(sourcePath);
        tetcage_app::printMeshSummary(std::cout, sourcePath, sourceMesh);

        // Build the frame-0 tetrahedral cage.  Motion-aware region separation
        // must see the adaptively refined topology before it cuts shared cage
        // stars, and compaction must see the resulting separated stars.  Defer
        // compaction in that workflow; otherwise preserve the traditional
        // build/cull/compact/bind sequence exactly.
        const TetCageAPI::CageBuildOptions finalBuildOptions =
            tetcage_app::makeCageBuildOptions(opt);
        TetCageAPI::CageBuildOptions initialBuildOptions = finalBuildOptions;
        if (opt.deformationRegionSeparation.enabled)
        {
            initialBuildOptions.compaction.enabled = false;
            initialBuildOptions.compaction.storePreCompactionCage = false;
        }
        TetCageAPI::CageBuildResult build = TetCageAPI::buildCage(
            sourceMesh,
            initialBuildOptions);

        // The API owns error-driven scoring, selection, subdivision and rebinding.
        // This wrapper streams OBJ frames and prints the API progress events
        // before any final outputs are generated.
        build = tetcage_app::maybeRunAdaptiveCageRefinement(opt, sourceMesh, std::move(build), std::cout);

        if (opt.deformationRegionSeparation.enabled)
        {
            std::vector<TetCageAPI::TriangleMesh> sampledKeyframes;
            sampledKeyframes.reserve(opt.inputs.size() - 1u);
            for (std::size_t i = 1u; i < opt.inputs.size(); ++i)
            {
                TetCageAPI::TriangleMesh keyframe = tetcage_app::loadObjOrThrow(opt.inputs[i]);
                tetcage_app::requireSameTopology(sourceMesh, keyframe, opt.inputs[i].string());
                sampledKeyframes.push_back(std::move(keyframe));
            }

            std::cout << "Running motion-aware deformation-region separation over "
                << sampledKeyframes.size() << " matching-topology keyframe"
                << (sampledKeyframes.size() == 1u ? "" : "s") << "...\n";

            // The separation entry point owns final topology finalization: it
            // refines/cuts first, then applies the originally requested
            // compaction policy and builds bindings for the final cage.
            const TetCageAPI::TetCullStats initialCullStats = build.cullStats;
            build = TetCageAPI::separateDeformingRegionsForKeyframes(
                sourceMesh,
                sampledKeyframes,
                build.cage,
                opt.deformationRegionSeparation,
                finalBuildOptions);
            build.cullStats = initialCullStats;
        }

        tetcage_app::printBuildSummary(std::cout, build, opt);

        if (opt.writeTriangleExclusionReport)
        {
            const fs::path reportPath = opt.triangleExclusionReportPath.empty()
                ? (opt.outDir / (sourcePath.stem().string() + "_triangle_exclusion_report.txt"))
                : opt.triangleExclusionReportPath;
            tetcage_app::writeTriangleExclusionReport(reportPath, build.triangleExclusion);
            std::cout << "Wrote " << reportPath.string() << '\n';
        }
        if (opt.writeTriangleOwnershipObjs)
        {
            const fs::path activePath =
                opt.outDir / (sourcePath.stem().string() + "_tet_owned_source.obj");
            const fs::path excludedPath =
                opt.outDir / (sourcePath.stem().string() + "_excluded_source.obj");
            tetcage_app::writeTriangleOwnershipObj(
                activePath, sourceMesh, build.triangleExclusion, false);
            tetcage_app::writeTriangleOwnershipObj(
                excludedPath, sourceMesh, build.triangleExclusion, true);
            std::cout << "Wrote " << activePath.string() << '\n';
            std::cout << "Wrote " << excludedPath.string() << '\n';
        }

        std::vector<TetCageAPI::ClippedTetMesh> clippedMeshes;
        if (tetcage_app::needsClippedMeshes(opt))
        {
            std::cout << "Clipping source mesh triangles to augmented tetrahedra via API...\n";
            std::cout << "  augmented clipping plane offset: " << opt.clipPlaneOffset << " object units\n";
            clippedMeshes = TetCageAPI::clipSurfaceToAugmentedTets(
                sourceMesh,
                build.cage,
                tetcage_app::makeClipOptions(opt));
        }

        if (opt.writeClippedTetObjs)
        {
            const fs::path dir = opt.outDir / (sourcePath.stem().string() + "_clipped_tets");
            std::cout << "Writing per-tetrahedron clipped source mesh OBJ files...\n";
            tetcage_app::printClippedTetWriteStats(
                std::cout,
                tetcage_app::writeClippedTetObjDirectory(dir, clippedMeshes, build.cage, opt.clipPlaneOffset));
        }

        if (opt.writeCombinedClippedTetObj)
        {
            const fs::path objPath = opt.combinedClippedTetObjPath.empty()
                ? (opt.outDir / (sourcePath.stem().string() + "_clipped_tets_combined.obj"))
                : opt.combinedClippedTetObjPath;
            std::cout << "Writing combined clipped source mesh OBJ file...\n";
            tetcage_app::printCombinedClippedWriteStats(
                std::cout,
                tetcage_app::writeCombinedClippedTetObjFile(objPath, clippedMeshes, build.cage, opt.clipPlaneOffset));
        }

        // OBJ viewers understand triangle faces, not tetrahedra. Visualization
        // faces are therefore emitted alongside custom `t i j k l` tet records.
        const std::vector<int> visualizationFaces = opt.allTetFaces
            ? TetCageAPI::makeTetFaceTriangleIndices(build.cage.tetrahedra, true)
            : build.cage.boundaryTriangles;

        if (opt.writePreCompactionCage)
        {
            if (opt.singleTetCage)
            {
                std::cout << "Pre-compaction cage export skipped: --single-tet-cage bypasses grid compaction.\n";
            }
            else
            {
                if (build.preCompactionCage.vertices.empty())
                {
                    throw std::runtime_error("--write-pre-compaction-cage was requested, but the API did not return a pre-compaction cage. Did you enable --compact-cage?");
                }
                const std::vector<int> preFaces = opt.allTetFaces
                    ? TetCageAPI::makeTetFaceTriangleIndices(build.preCompactionCage.tetrahedra, true)
                    : build.preCompactionCage.boundaryTriangles;
                const fs::path prePath = opt.preCompactionCagePath.empty()
                    ? (opt.outDir / (sourcePath.stem().string() + "_pre_compaction_tet_cage.obj"))
                    : opt.preCompactionCagePath;
                tetcage_app::writeTetObj(prePath, build.preCompactionCage.vertices, build.preCompactionCage.tetrahedra, preFaces);
                std::cout << "Wrote " << prePath.string() << '\n';
            }
        }

        const fs::path sourceCagePath = opt.outDir / (sourcePath.stem().string() + "_tet_cage.obj");
        tetcage_app::writeTetObj(
            sourceCagePath,
            build.cage.vertices,
            build.cage.tetrahedra,
            visualizationFaces,
            nullptr,
            std::string(),
            &build);
        std::cout << "Wrote " << sourceCagePath.string() << '\n';

        if (tetcage_app::needsDeformationBindings(opt))
        {
            const fs::path bindingsPath = opt.outDir / "cage_bindings.txt";
            tetcage_app::writeBindingFile(bindingsPath, build.bindings);
            std::cout << "Wrote " << bindingsPath.string() << '\n';
        }

        // Later keyframes either use raw binding deformation, or an optional
        // refinement pass that optimizes the binding/start cage against embedded
        // source-surface correspondences.
        std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats> perTetReconstructionErrors;
        if (tetcage_app::needsCageOptimization(opt))
        {
            const tetcage_app::CageOptimizationRunStats runStats = tetcage_app::optimizeAndWriteCageKeyframes(
                opt,
                sourceMesh,
                build,
                visualizationFaces,
                std::cout);
            perTetReconstructionErrors = runStats.perTetReconstructionErrors;
            tetcage_app::writeAnimatedTetQualityStatsIfRequested(
                opt, build.cage, runStats.cageKeyframes, std::cout);
        }
        else
        {
            const tetcage_app::KeyframeDeformStats runStats = tetcage_app::deformAndWriteKeyframes(
                opt,
                sourceMesh,
                build,
                visualizationFaces,
                std::cout);
            perTetReconstructionErrors = runStats.perTetReconstructionErrors;
            tetcage_app::writeAnimatedTetQualityStatsIfRequested(
                opt, build.cage, runStats.cageKeyframes, std::cout);
            if (!tetcage_app::needsDeformationBindings(opt))
            {
                tetcage_app::writeStaticSourceReconstructionDistanceStatsIfRequested(
                    opt,
                    sourceMesh,
                    build,
                    std::cout);

                if (opt.writePerTetReconstructionErrors)
                {
                    const TetCageAPI::EmbeddedTetSurface embedded = TetCageAPI::buildEmbeddedSurfaceSamples(
                        sourceMesh,
                        build.cage,
                        opt.threadCount);
                    const TetCageAPI::EmbeddedSurfacePerTetDistanceStats sourcePerTet =
                        TetCageAPI::computeEmbeddedSurfacePerTetDistanceStats(
                            sourceMesh,
                            embedded,
                            build.cage.vertices,
                            opt.threadCount);
                    tetcage_app::mergePerTetDistanceStats(perTetReconstructionErrors, sourcePerTet);
                }
            }
        }

        if (opt.writePerTetReconstructionErrors)
        {
            if (perTetReconstructionErrors.empty())
            {
                throw std::runtime_error("Per-tet reconstruction error output was requested, but no per-tet statistics were produced.");
            }
            const std::string label = tetcage_app::needsDeformationBindings(opt)
                ? "aggregated over final output cage keyframes"
                : "source cage against source mesh";
            tetcage_app::writeTetObj(
                sourceCagePath,
                build.cage.vertices,
                build.cage.tetrahedra,
                visualizationFaces,
                &perTetReconstructionErrors,
                label,
                &build);
            std::cout << "Updated " << sourceCagePath.string()
                << " with per-tet reconstruction error records.\n";
        }

        std::cout << "Done.\n";
        return 0;
    }
    catch (const std::exception& ex)
    {
        std::cerr << "Error: " << ex.what() << "\n\n";
        tetcage_app::printUsage(argc > 0 ? argv[0] : "TetCageBuilder");
        return 1;
    }
}
