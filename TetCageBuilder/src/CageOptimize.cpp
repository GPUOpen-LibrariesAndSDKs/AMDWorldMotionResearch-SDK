// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// CageOptimize.cpp
// ----------------
// Sample-side orchestration for the cage refinement workflow. The optimizer math
// itself is implemented in include/TetCageAPI.h; this file loads keyframes,
// creates starting cages, calls the API optimizer, and writes OBJ output.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   This file is deliberately not part of the reusable geometry API. It is the
//   sample-app driver for refinement mode: it loads each target OBJ, asks the
//   header API for a binding-mode starting cage, optionally writes that starting
//   cage, prepares reusable D3D12 optimizer data when the GPU backend is selected,
//   calls TetCageAPI::optimizeCageForKeyframe(...), and writes the optimized
//   cage. The important math - embedded-surface correspondences, data/regularizer
//   gradients, Adam/AdamW/SGD updates, and best-cage tracking - remains in
//   include/TetCageAPI.h so another application can use it without this file.
//   The parallel branch below parallelizes independent keyframes; each worker
//   owns its target mesh, optimizer state, and output path to avoid shared mutable
//   data except for fixed source/cage data.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "CageOptimize.h"

#include "MeshUtils.h"
#include "ParallelForItems.h"
#include "ObjIo.h"
#include "ReconstructionStats.h"

#include <algorithm>
#include <filesystem>
#include <memory>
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

#ifdef D3D12_GPU_SUPPORT
using OptionalD3D12OptimizerContext = const TetCageAPI::D3D12CageOptimizerContext*;
using OptionalD3D12PreparedOptimizer = const TetCageAPI::D3D12PreparedCageOptimizer*;

// Sample-owned D3D12 execution context for the optional GPU optimizer backend.
// The reusable TetCageAPI deliberately does not create a device, command queue,
// command allocator, or command list. This sample app creates one such context
// for the whole refinement run and passes raw non-owning pointers into the
// header-only API for each keyframe. Engine integrations should do the same with
// their own frame-graph or compute-queue objects.
struct SampleD3D12OptimizerContext
{
    Microsoft::WRL::ComPtr<ID3D12Device> device;
    Microsoft::WRL::ComPtr<ID3D12CommandQueue> commandQueue;
    Microsoft::WRL::ComPtr<ID3D12CommandAllocator> commandAllocator;
    Microsoft::WRL::ComPtr<ID3D12GraphicsCommandList> commandList;

    TetCageAPI::D3D12CageOptimizerContext view() const
    {
        TetCageAPI::D3D12CageOptimizerContext ctx;
        ctx.device = device.Get();
        ctx.commandQueue = commandQueue.Get();
        ctx.commandAllocator = commandAllocator.Get();
        ctx.commandList = commandList.Get();
        return ctx;
    }
};

void throwIfFailedD3D12(HRESULT hr, const char* where)
{
    if (FAILED(hr))
    {
        std::ostringstream ss;
        ss << where << " failed with HRESULT 0x" << std::hex << static_cast<unsigned long>(hr);
        throw std::runtime_error(ss.str());
    }
}

SampleD3D12OptimizerContext createSampleD3D12OptimizerContext()
{
    SampleD3D12OptimizerContext out;

    // A standalone sample app has no existing renderer or engine device to
    // borrow, so it creates a minimal D3D12 compute-capable execution context
    // here. This is intentionally sample-side code: the API header only consumes
    // the pointers and never performs this setup itself.
    throwIfFailedD3D12(D3D12CreateDevice(
        nullptr,
        D3D_FEATURE_LEVEL_11_0,
        IID_PPV_ARGS(&out.device)), "D3D12CreateDevice");

    D3D12_COMMAND_QUEUE_DESC queueDesc{};
    queueDesc.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    queueDesc.Priority = D3D12_COMMAND_QUEUE_PRIORITY_NORMAL;
    queueDesc.Flags = D3D12_COMMAND_QUEUE_FLAG_NONE;
    queueDesc.NodeMask = 0;
    throwIfFailedD3D12(out.device->CreateCommandQueue(&queueDesc, IID_PPV_ARGS(&out.commandQueue)), "CreateCommandQueue");
    throwIfFailedD3D12(out.device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&out.commandAllocator)), "CreateCommandAllocator");
    throwIfFailedD3D12(out.device->CreateCommandList(
        0,
        D3D12_COMMAND_LIST_TYPE_DIRECT,
        out.commandAllocator.Get(),
        nullptr,
        IID_PPV_ARGS(&out.commandList)), "CreateCommandList");

    // The optimizer API resets the list before recording. A newly-created D3D12
    // graphics command list starts open, so close it before handing it off.
    throwIfFailedD3D12(out.commandList->Close(), "CommandList::Close");
    return out;
}
#else
using OptionalD3D12OptimizerContext = const void*;
using OptionalD3D12PreparedOptimizer = const void*;
#endif

void requireUniqueOptimizedOutputPaths(const Options& opt)
{
    std::unordered_set<std::string> paths;
    for (std::size_t i = 1u; i < opt.inputs.size(); ++i)
    {
        const fs::path optimizedPath = opt.outDir / (opt.inputs[i].stem().string() + "_optimized_tet_cage.obj");
        const std::string optimizedKey = optimizedPath.lexically_normal().string();
        if (!paths.insert(optimizedKey).second)
        {
            throw std::runtime_error(
                "Two keyframes would write the same optimized cage OBJ path: " + optimizedKey +
                ". Use distinct input file stems or a separate output directory.");
        }

        if (opt.writeStartingCages)
        {
            const fs::path startPath = opt.outDir / (opt.inputs[i].stem().string() + "_starting_tet_cage.obj");
            const std::string startKey = startPath.lexically_normal().string();
            if (!paths.insert(startKey).second)
            {
                throw std::runtime_error(
                    "Two keyframes would write the same starting cage OBJ path: " + startKey +
                    ". Use distinct input file stems or a separate output directory.");
            }
        }
    }
}

const char* optimizerName(TetCageAPI::CageOptimizerType optimizer)
{
    switch (optimizer)
    {
    case TetCageAPI::CageOptimizerType::AdamW:
        return "AdamW";
    case TetCageAPI::CageOptimizerType::Adam:
        return "Adam";
    case TetCageAPI::CageOptimizerType::SgdMomentum:
        return "SGD momentum";
    }
    return "AdamW";
}

const char* backendName(OptimizerBackend backend)
{
    switch (backend)
    {
    case OptimizerBackend::Cpu:
        return "CPU";
    case OptimizerBackend::D3D12:
        return "D3D12 compute";
    }
    return "CPU";
}

struct OptimizedFrameResult
{
    fs::path startOutputPath;
    fs::path outputPath;
    std::size_t pcaEvaluationFallbacks = 0;
    TetCageAPI::CageOptimizationStats stats;
    bool hasBindingDistanceStats = false;
    bool hasOptimizedDistanceStats = false;
    TetCageAPI::EmbeddedSurfaceDistanceStats bindingDistanceStats;
    TetCageAPI::EmbeddedSurfaceDistanceStats optimizedDistanceStats;
    bool hasOptimizedPerTetDistanceStats = false;
    TetCageAPI::EmbeddedSurfacePerTetDistanceStats optimizedPerTetDistanceStats;
    std::vector<TetCageAPI::vec3f> optimizedVertices;
    std::string message;
};

OptimizedFrameResult refineOneKeyframeFromBindingCage(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    const TetCageAPI::EmbeddedTetSurface& embedded,
    const std::vector<int>& visualizationFaces,
    const TetCageAPI::CageOptimizationOptions& optimizationOptions,
    std::size_t keyframeInputIndex,
    int perKeyframeThreads,
    OptionalD3D12OptimizerContext d3d12Context,
    OptionalD3D12PreparedOptimizer d3d12Prepared)
{
#ifndef D3D12_GPU_SUPPORT
    // These optional wrapper arguments are used only by the D3D12 optimizer path.
    // Mark them as intentionally unused in portable CPU-only builds so high-warning
    // compilers can still be used for quick syntax checks.
    (void)d3d12Context;
    (void)d3d12Prepared;
#endif
    const fs::path& targetPath = opt.inputs[keyframeInputIndex];
    const TetCageAPI::TriangleMesh targetMesh = loadObjOrThrow(targetPath);
    requireSameTopology(sourceMesh, targetMesh, targetPath.string());

    TetCageAPI::DeformOptions deformOptions = makeDeformOptions(opt);
    deformOptions.threadCount = perKeyframeThreads;

    OptimizedFrameResult result;
    std::vector<TetCageAPI::vec3f> bindingCageVertices = TetCageAPI::deformCageVertices(
        targetMesh,
        build.bindings,
        deformOptions,
        &result.pcaEvaluationFallbacks);

    if (wantsReconstructionDistanceReport(opt))
    {
        result.bindingDistanceStats = TetCageAPI::computeEmbeddedSurfaceDistanceStats(
            targetMesh,
            embedded,
            bindingCageVertices,
            perKeyframeThreads);
        result.hasBindingDistanceStats = true;
    }

    if (opt.writeStartingCages)
    {
        result.startOutputPath = opt.outDir / (targetPath.stem().string() + "_starting_tet_cage.obj");
        writeTetObj(
            result.startOutputPath,
            bindingCageVertices,
            build.cage.tetrahedra,
            visualizationFaces,
            nullptr,
            std::string(),
            &build);
    }

    TetCageAPI::CageOptimizationOptions perFrameOptions = optimizationOptions;
    perFrameOptions.threadCount = perKeyframeThreads;
    perFrameOptions.randomSeed = optimizationOptions.randomSeed +
        static_cast<std::uint32_t>((keyframeInputIndex - 1u) * 1664525u + 1013904223u);

    TetCageAPI::OptimizedCageKeyframe optimized;
    if (opt.optimizerBackend == OptimizerBackend::D3D12)
    {
#ifdef D3D12_GPU_SUPPORT
        if (!d3d12Context || !d3d12Prepared)
        {
            throw std::runtime_error("Internal error: D3D12 backend selected without a reusable optimizer context and prepared optimizer object.");
        }
        // The sample app owns the D3D12 device/queue/allocator/list and passes
        // non-owning pointers into the header-only API. The API records compute
        // work into this reusable context but does not create those execution
        // objects itself.
        TetCageAPI::D3D12CageOptimizationOptions gpuOptions;
        gpuOptions.bestCageCheckInterval = opt.gpuBestCageCheckInterval;
        gpuOptions.batchSize = opt.gpuBatchSize;
        gpuOptions.cpuThreadCount = opt.threadCount;
        gpuOptions.randomSeed = perFrameOptions.randomSeed;
        gpuOptions.validateFinalLossOnCpu = opt.gpuValidateFinalLossOnCpu;
        gpuOptions.prioritizeHighErrorTets = opt.gpuPrioritizeHighErrorTets;
        gpuOptions.priorityRefreshInterval = opt.gpuPriorityRefreshInterval;
        gpuOptions.priorityUniformFraction = static_cast<float>(opt.gpuPriorityUniformFraction);
        gpuOptions.priorityAlpha = static_cast<float>(opt.gpuPriorityAlpha);
        gpuOptions.prioritySampleCountPower = static_cast<float>(opt.gpuPrioritySampleCountPower);
        optimized = TetCageAPI::optimizeCageForKeyframeD3D12(
            *d3d12Context,
            *d3d12Prepared,
            targetMesh,
            bindingCageVertices,
            perFrameOptions,
            gpuOptions);
#else
        throw std::runtime_error(
            "--optimizer-backend d3d12 was requested, but this sample app was not compiled with D3D12_GPU_SUPPORT.");
#endif
    }
    else
    {
        optimized = TetCageAPI::optimizeCageForKeyframe(
            targetMesh,
            build.cage,
            embedded,
            bindingCageVertices,
            perFrameOptions);
    }

    if (wantsReconstructionDistanceReport(opt))
    {
        result.optimizedDistanceStats = TetCageAPI::computeEmbeddedSurfaceDistanceStats(
            targetMesh,
            embedded,
            optimized.vertices,
            perKeyframeThreads);
        result.hasOptimizedDistanceStats = true;
    }
    if (wantsPerTetReconstructionErrorOutput(opt))
    {
        result.optimizedPerTetDistanceStats = TetCageAPI::computeEmbeddedSurfacePerTetDistanceStats(
            targetMesh,
            embedded,
            optimized.vertices,
            perKeyframeThreads);
        result.hasOptimizedPerTetDistanceStats = true;
    }

    result.optimizedVertices = optimized.vertices;
    result.outputPath = opt.outDir / (targetPath.stem().string() + "_optimized_tet_cage.obj");
    writeTetObj(
        result.outputPath,
        optimized.vertices,
        build.cage.tetrahedra,
        visualizationFaces,
        nullptr,
        std::string(),
        &build);
    result.stats = optimized.stats;

    std::ostringstream msg;
    if (opt.bindingMode == TetCageAPI::BindingMode::Pca && result.pcaEvaluationFallbacks > 0u)
    {
        msg << "  PCA frame fallbacks while generating the initial binding cage for "
            << targetPath.filename().string() << ": " << result.pcaEvaluationFallbacks << '\n';
    }
    msg << "  samples:             " << optimized.stats.sampleCount << '\n';
    msg << "  LR scale bbox diag:  " << optimized.stats.learningRateScale << '\n';
    msg << "  effective LR:        " << optimized.stats.effectiveLearningRate
        << (optimized.stats.usedAbsoluteLearningRate ? " absolute" : " relative-scaled") << '\n';
    msg << "  initial data loss:   " << optimized.stats.initialDataLoss << '\n';
    msg << "  initial total loss:  " << optimized.stats.initialTotalLoss << '\n';
    msg << "  best iteration:      " << optimized.stats.bestIteration << '\n';
    msg << "  returned data loss:  " << optimized.stats.finalDataLoss << '\n';
    msg << "  returned total loss: " << optimized.stats.finalTotalLoss << '\n';
    msg << "  target evaluations:  " << optimized.stats.targetPointEvaluations << '\n';
    if (optimized.stats.usedLeastSquaresInitialization)
    {
        msg << "  LS initializer:      enabled\n";
    }
    if (optimized.stats.usedUnconstrainedPropagation)
    {
        msg << "  weak/unconstrained cage vertices: "
            << optimized.stats.weakOrUnconstrainedVertexCount << '\n';
    }
    if (optimized.stats.gradientClipCount > 0u || optimized.stats.stepClipCount > 0u)
    {
        msg << "  gradient/step clamps: " << optimized.stats.gradientClipCount
            << " / " << optimized.stats.stepClipCount << '\n';
    }
    if (!result.startOutputPath.empty())
    {
        msg << "Wrote " << result.startOutputPath.string() << '\n';
    }
    msg << "Wrote " << result.outputPath.string() << '\n';
    result.message = msg.str();
    return result;
}
} // namespace

CageOptimizationRunStats optimizeAndWriteCageKeyframes(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    const std::vector<int>& visualizationFaces,
    std::ostream& out)
{
    CageOptimizationRunStats stats;
    if (!needsCageOptimization(opt))
    {
        return stats;
    }
    if (build.bindings.empty())
    {
        throw std::runtime_error(
            "Cage optimization refinement requires deformation bindings. Build the cage with buildBindings=true.");
    }

    requireUniqueOptimizedOutputPaths(opt);

    out << "Building embedded clipped source surface for cage refinement...\n";
    const TetCageAPI::EmbeddedTetSurface embedded = TetCageAPI::buildEmbeddedSurfaceSamples(
        sourceMesh,
        build.cage,
        opt.threadCount);

    stats.embeddedVertices = embedded.vertexCount;
    stats.embeddedTriangles = embedded.triangleCount;
    out << "  embedded vertices:  " << embedded.vertexCount << '\n';
    out << "  embedded triangles: " << embedded.triangleCount << '\n';
    out << "  per-tet meshes:     " << embedded.tetMeshes.size() << '\n';
    out << "  correspondences:    source triangle index + triangle barycentric coordinates\n";

    stats.cageKeyframes.push_back(build.cage.vertices);

    std::vector<ReconstructionDistanceStatsRow> distanceRows;
    if (wantsReconstructionDistanceReport(opt))
    {
        ReconstructionDistanceStatsRow sourceRow;
        sourceRow.frameInputIndex = 0u;
        sourceRow.inputName = opt.inputs.front().filename().string();
        sourceRow.stage = "source";
        sourceRow.stats = TetCageAPI::computeEmbeddedSurfaceDistanceStats(
            sourceMesh,
            embedded,
            build.cage.vertices,
            opt.threadCount);
        distanceRows.push_back(sourceRow);
        if (opt.printReconstructionDistanceStats)
        {
            printReconstructionDistanceStatsRow(out, sourceRow);
        }
    }

    TetCageAPI::CageOptimizationOptions optimizationOptions = makeCageOptimizationOptions(opt);
    const std::size_t keyframeCount = opt.inputs.size() - 1u;
    out << "Refining " << keyframeCount << " binding-mode cage keyframe"
        << (keyframeCount == 1u ? "" : "s")
        << " using " << toString(opt.deformParallelism) << " parallelism.\n";
    out << "  optimizer:           " << optimizerName(optimizationOptions.optimizer) << '\n';
    out << "  optimizer backend:   " << backendName(opt.optimizerBackend) << '\n';

    const bool cpuPriorityCanAffectThisRun =
        opt.optimizerBackend == OptimizerBackend::Cpu &&
        opt.gpuPrioritizeHighErrorTets &&
        optimizationOptions.batchSize > 0 &&
        static_cast<std::size_t>(optimizationOptions.batchSize) < embedded.vertexCount;
    const bool d3d12PriorityCanAffectThisRun =
        opt.optimizerBackend == OptimizerBackend::D3D12 &&
        opt.gpuPrioritizeHighErrorTets &&
        opt.gpuBatchSize > 0 &&
        static_cast<std::size_t>(opt.gpuBatchSize) < embedded.vertexCount;
    const bool priorityCanAffectThisRun = cpuPriorityCanAffectThisRun || d3d12PriorityCanAffectThisRun;

    out << "  priority batches:    ";
    if (!opt.gpuPrioritizeHighErrorTets)
    {
        out << "off\n";
    }
    else if (!priorityCanAffectThisRun)
    {
        out << "requested but inactive for this run (batch covers the full embedded sample set)\n";
    }
    else
    {
        out << "enabled\n";
    }
    if (opt.gpuPrioritizeHighErrorTets)
    {
        out << "    refresh interval:  " << opt.gpuPriorityRefreshInterval << " iterations\n";
        out << "    uniform fraction:  " << opt.gpuPriorityUniformFraction << '\n';
        out << "    error alpha:       " << opt.gpuPriorityAlpha << '\n';
        out << "    count power:       " << opt.gpuPrioritySampleCountPower << '\n';
        out << "    CPU workers:       "
            << (opt.threadCount == 0 ? std::string("auto") : std::to_string(opt.threadCount))
            << " for priority scoring and compact-batch preparation\n";
    }
    if (opt.optimizerBackend == OptimizerBackend::D3D12)
    {
        out << "  GPU optimizer note:  atomics-free tiled reduction path; static data, influence tiles, and PSOs are prepared once and reused.\n";
        out << "  GPU batch size:      "
            << (opt.gpuBatchSize == 0 ? std::string("full batch") : std::to_string(opt.gpuBatchSize) + " compact mini-batch samples")
            << '\n';
        out << "  GPU best check int:  " << opt.gpuBestCageCheckInterval << '\n';
    }
    out << "  iterations/keyframe: " << optimizationOptions.iterations << '\n';
    out << "  batch size:          " << optimizationOptions.batchSize << '\n';
    if (optimizationOptions.useAbsoluteLearningRate)
    {
        out << "  absolute learning rate: " << optimizationOptions.absoluteLearningRate << " object units\n";
    }
    else
    {
        out << "  relative learning rate: " << optimizationOptions.learningRate
            << " * target bbox diagonal\n";
    }
    out << "  keep best cage:      " << (optimizationOptions.keepBestCage ? "yes" : "no") << '\n';
    out << "  anchor/start weight: " << optimizationOptions.anchorWeight << '\n';
    if (optimizationOptions.normalWeight > 0.0f)
    {
        out << "  normal error weight: " << optimizationOptions.normalWeight
            << " (used for error-driven selection/diagnostics)\n";
    }
    if (optimizationOptions.leastSquaresInitialization)
    {
        out << "  LS initializer:      " << optimizationOptions.leastSquaresInitializationIterations
            << " block-Jacobi iterations, anchor="
            << optimizationOptions.leastSquaresInitializationAnchorWeight << '\n';
    }
    if (optimizationOptions.propagateUnconstrainedVertices)
    {
        out << "  unconstrained propagation: "
            << optimizationOptions.unconstrainedPropagationIterations << " iterations, threshold="
            << optimizationOptions.unconstrainedVertexWeightThreshold << '\n';
    }
    if (optimizationOptions.gradientClipRelative > 0.0f || optimizationOptions.maxStepRelative > 0.0f)
    {
        out << "  optimizer safeguards: gradientClipRel=" << optimizationOptions.gradientClipRelative
            << ", maxStepRel=" << optimizationOptions.maxStepRelative << '\n';
    }
    if (opt.writeStartingCages)
    {
        out << "  writing starting cages before optimization.\n";
    }

#ifdef D3D12_GPU_SUPPORT
    std::unique_ptr<SampleD3D12OptimizerContext> d3d12OwnedContext;
    TetCageAPI::D3D12CageOptimizerContext d3d12ContextView{};
    if (opt.optimizerBackend == OptimizerBackend::D3D12)
    {
        d3d12OwnedContext = std::make_unique<SampleD3D12OptimizerContext>(createSampleD3D12OptimizerContext());
        d3d12ContextView = d3d12OwnedContext->view();
        out << "  D3D12 context reuse: sample-owned device/queue/allocator/list passed to the API for all refined keyframes.\n";
    }
    std::unique_ptr<TetCageAPI::D3D12PreparedCageOptimizer> d3d12PreparedOptimizer;
    if (opt.optimizerBackend == OptimizerBackend::D3D12)
    {
        TetCageAPI::D3D12CageOptimizationOptions gpuPrepareOptions;
        gpuPrepareOptions.bestCageCheckInterval = opt.gpuBestCageCheckInterval;
        gpuPrepareOptions.batchSize = opt.gpuBatchSize;
        gpuPrepareOptions.cpuThreadCount = opt.threadCount;
        gpuPrepareOptions.randomSeed = optimizationOptions.randomSeed;
        gpuPrepareOptions.validateFinalLossOnCpu = opt.gpuValidateFinalLossOnCpu;
        gpuPrepareOptions.prioritizeHighErrorTets = opt.gpuPrioritizeHighErrorTets;
        gpuPrepareOptions.priorityRefreshInterval = opt.gpuPriorityRefreshInterval;
        gpuPrepareOptions.priorityUniformFraction = static_cast<float>(opt.gpuPriorityUniformFraction);
        gpuPrepareOptions.priorityAlpha = static_cast<float>(opt.gpuPriorityAlpha);
        gpuPrepareOptions.prioritySampleCountPower = static_cast<float>(opt.gpuPrioritySampleCountPower);
        out << "  Preparing reusable D3D12 optimizer static data, compact mini-batches, tiled reductions, and cached PSOs...\n";
        d3d12PreparedOptimizer = std::make_unique<TetCageAPI::D3D12PreparedCageOptimizer>(
            TetCageAPI::prepareD3D12CageOptimizer(
                d3d12ContextView,
                sourceMesh,
                build.cage,
                embedded,
                gpuPrepareOptions));
        out << "  D3D12 prepared samples: " << d3d12PreparedOptimizer->sampleCount
            << ", batches: " << d3d12PreparedOptimizer->batchCount << '\n';
    }
    OptionalD3D12OptimizerContext d3d12ContextForCalls =
        (opt.optimizerBackend == OptimizerBackend::D3D12) ? &d3d12ContextView : nullptr;
    OptionalD3D12PreparedOptimizer d3d12PreparedForCalls =
        (opt.optimizerBackend == OptimizerBackend::D3D12) ? d3d12PreparedOptimizer.get() : nullptr;
#else
    OptionalD3D12OptimizerContext d3d12ContextForCalls = nullptr;
    OptionalD3D12PreparedOptimizer d3d12PreparedForCalls = nullptr;
#endif

    std::vector<OptimizedFrameResult> results(keyframeCount);
    if (opt.optimizerBackend == OptimizerBackend::D3D12 && opt.deformParallelism == DeformParallelism::Keyframes)
    {
        out << "D3D12 optimizer backend selected: processing keyframes sequentially in the sample app; "
            << "one reusable D3D12 context is passed into the header-only API and each keyframe uses GPU parallelism internally.\n";
    }

    if (opt.deformParallelism == DeformParallelism::Keyframes && opt.optimizerBackend != OptimizerBackend::D3D12)
    {
        // Refinement jobs are independent after the starting cage has been
        // computed for each target keyframe. In this mode, --threads controls how
        // many keyframes are optimized concurrently. Each keyframe optimizer is
        // forced to one internal worker to avoid nested oversubscription.
        detail::parallelForItems(
            keyframeCount,
            opt.threadCount,
            [&](std::size_t localIndex)
            {
                results[localIndex] = refineOneKeyframeFromBindingCage(
                    opt,
                    sourceMesh,
                    build,
                    embedded,
                    visualizationFaces,
                    optimizationOptions,
                    localIndex + 1u,
                    1,
                    d3d12ContextForCalls,
                    d3d12PreparedForCalls);
            });
    }
    else
    {
        // Vertex-parallel mode is still available for very long cages or for
        // debugging: process one keyframe at a time and let the API parallelize
        // inside deform/optimize calls.
        for (std::size_t localIndex = 0u; localIndex < keyframeCount; ++localIndex)
        {
            out << "Refining cage for " << opt.inputs[localIndex + 1u].filename().string() << "...\n";
            results[localIndex] = refineOneKeyframeFromBindingCage(
                opt,
                sourceMesh,
                build,
                embedded,
                visualizationFaces,
                optimizationOptions,
                localIndex + 1u,
                opt.threadCount,
                d3d12ContextForCalls,
                d3d12PreparedForCalls);
        }
    }

    for (std::size_t localIndex = 0u; localIndex < results.size(); ++localIndex)
    {
        const OptimizedFrameResult& r = results[localIndex];
        stats.totalPcaEvaluationFallbacks += r.pcaEvaluationFallbacks;
        stats.targetPointEvaluations += r.stats.targetPointEvaluations;
        stats.cageKeyframes.push_back(r.optimizedVertices);
        ++stats.keyframes;
        out << r.message;

        if (r.hasOptimizedPerTetDistanceStats)
        {
            mergePerTetDistanceStats(stats.perTetReconstructionErrors, r.optimizedPerTetDistanceStats);
        }
        if (r.hasBindingDistanceStats)
        {
            ReconstructionDistanceStatsRow row;
            row.frameInputIndex = localIndex + 1u;
            row.inputName = opt.inputs[localIndex + 1u].filename().string();
            row.stage = "binding_initial";
            row.stats = r.bindingDistanceStats;
            distanceRows.push_back(row);
            if (opt.printReconstructionDistanceStats)
            {
                printReconstructionDistanceStatsRow(out, row);
            }
        }
        if (r.hasOptimizedDistanceStats)
        {
            ReconstructionDistanceStatsRow row;
            row.frameInputIndex = localIndex + 1u;
            row.inputName = opt.inputs[localIndex + 1u].filename().string();
            row.stage = "optimized";
            row.stats = r.optimizedDistanceStats;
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
