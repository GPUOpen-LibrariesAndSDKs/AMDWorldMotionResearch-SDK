// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

/*
D3D12 GPU-assist glue for the sample app.

This module is intentionally not part of the core API.  It demonstrates how a
host application can use the optional D3D12 helpers exposed through
TetCageAPI.h and the supported portable external-optimizer boundary. The
core builder remains header-only and portable; this
sample module creates a small D3D12 device/queue, uploads buffers, records the
compute dispatches, waits for completion, and downloads compact results.
*/

#pragma once

#include "TetCageAPI.h"

#include <cstdint>
#include <string>
#include <limits>
#include <stdexcept>
#include <vector>

namespace SampleGpu
{

// Portable command-line representation of a D3D12 adapter selection.  The
// sample-side implementation resolves it against the same stable adapter list
// for availability probes and actual GPU work; no Windows SDK types leak into
// the CPU-only interface.
enum class GpuAdapterSelectorKind
{
    Automatic,
    Index,
    Luid,
    NameSubstring
};

struct GpuAdapterSelector
{
    GpuAdapterSelectorKind kind = GpuAdapterSelectorKind::Automatic;
    std::uint32_t index = 0;
    std::int32_t luidHighPart = 0;
    std::uint32_t luidLowPart = 0;
    std::string nameSubstring;
};

// Highly experimental sample-owned GPU scheduling controls. A checkpoint may
// accept an earlier sparse field while later submitted updates are discarded.
struct GpuOptimizerExecutionOptions
{
    int updatesPerSubmission = 8; // bounded immutable upload slots, 1..8
    bool overlapCheckpoints = true;
};

namespace detail
{
inline void validateGpuOptimizerExecution(const GpuOptimizerExecutionOptions& execution)
{
    if (execution.updatesPerSubmission < 1 || execution.updatesPerSubmission > 8)
        throw std::runtime_error("GPU optimizer updates per submission must be in [1,8]");
}

// One upload allocation contains immutable slots until the submission fence.
// Three DEFAULT input buffers are reused through ordered SRV/copy transitions.
struct GpuOptimizerUploadLayout
{
    std::size_t frameBytes=0, sampleBytes=0, rangeBytes=0;
    std::size_t sampleOffset=0, rangeOffset=0, slotBytes=0, totalBytes=0;
    std::size_t slots=0;
    static std::size_t product(std::size_t a,std::size_t c)
    {
        if(c && a>std::numeric_limits<std::size_t>::max()/c)
            throw std::runtime_error("GPU optimizer upload layout overflow");
        return a*c;
    }
    static std::size_t sum(std::size_t a,std::size_t c)
    {
        if(a>std::numeric_limits<std::size_t>::max()-c)
            throw std::runtime_error("GPU optimizer upload layout overflow");
        return a+c;
    }
    static std::size_t align16(std::size_t n) { return sum(n,15u)&~std::size_t(15u); }
    GpuOptimizerUploadLayout(std::size_t frames,std::size_t samples,std::size_t tets,std::size_t count)
        : slots(count)
    {
        if(!frames || !samples || !tets || count<1 || count>8)
            throw std::runtime_error("GPU optimizer upload layout has invalid dimensions");
        frameBytes=product(frames,sizeof(std::uint32_t));
        sampleBytes=product(samples,sizeof(std::uint32_t));
        rangeBytes=product(tets,2u*sizeof(std::uint32_t));
        sampleOffset=align16(frameBytes);
        rangeOffset=sum(sampleOffset,align16(sampleBytes));
        slotBytes=sum(rangeOffset,align16(rangeBytes));
        totalBytes=product(slotBytes,count);
    }
    std::size_t slotOffset(std::size_t index) const
    {
        if(index>=slots)throw std::runtime_error("GPU optimizer upload slot is out of range");
        return product(index,slotBytes);
    }
};
} // namespace detail

struct GpuAvailability
{
    bool compiledWithD3D12 = false;
    bool available = false;
    std::string message;
};

namespace detail
{
// Shared preparation/checkpoint policy lives in the portable API.
using SkinnedTetCageAPI::external::validateGpuBudgetStoppingRequest;
using SkinnedTetCageAPI::external::validateOrdinaryGpuBudgetStoppingRequest;
using SkinnedTetCageAPI::external::ordinaryGpuBudgetCheckpointDue;
using SkinnedTetCageAPI::external::OrdinaryGpuBudgetCandidate;
using SkinnedTetCageAPI::external::pruneOrdinaryGpuDenseWeights;
using SkinnedTetCageAPI::external::scoreOrdinaryGpuBudgetCandidate;
using SkinnedTetCageAPI::external::recordOrdinaryGpuBudgetScore;
using SkinnedTetCageAPI::external::installOrdinaryGpuBudgetCandidate;
using SkinnedTetCageAPI::external::fixedGpuTetInfluenceCount;
using SkinnedTetCageAPI::external::AdaptiveGpuOptimizationSession;
} // namespace detail

// Lists every enumerated hardware adapter, its capability status, zero-based
// selection index, LUID, identity, and current memory budget. This entry point remains present
// in CPU-only builds so --list-gpu-adapters can report that D3D12 was not
// compiled without pulling Windows declarations into the CLI.
void printD3D12Adapters();

GpuAvailability queryD3D12Availability(
    const GpuAdapterSelector& adapterSelector = {});

// Computes sampled final reconstruction error using installed LBS/DQS controls.
// The canonical sample builder uses rest-space barycentrics and source positions. This diagnostic entry does not modify the installed cage.
SkinnedTetCageAPI::ReconstructionErrorStats computeFinalReconstructionErrorD3D12(
    const SkinnedTetCageAPI::BuildInput& buildInput,
    const SkinnedTetCageAPI::BuildResult& result,
    const SkinnedTetCageAPI::BuildOptions& options,
    int threadCount,
    bool verbose,
    const GpuAdapterSelector& adapterSelector = {});

void optimizeTetBoneWeightsD3D12(
    const SkinnedTetCageAPI::BuildInput& buildInput,
    SkinnedTetCageAPI::BuildResult& result,
    const SkinnedTetCageAPI::BuildOptions& options,
    const GpuAdapterSelector& adapterSelector = {},
    const GpuOptimizerExecutionOptions& execution = {});

namespace detail
{
// Shared host orchestration for the sample's external optimizer. The callback
// owns a fresh optimizer context per invocation; no CPU Adam runs in the seed
// pipeline. It may change sparse influences/DQS references, never rest geometry or topology.
using SkinnedTetCageAPI::external::buildWithExternalOptimizerRefinement;
} // namespace detail

// Opt-in GPU topology retries. The header-only builder remains portable;
// topology/initialization, acceptance/repair and installed-field scoring are
// host work, while each fresh D3D12 context owns logits, moments and dispatches.
inline SkinnedTetCageAPI::BuildResult buildTetCageWithD3D12RefinementRetries(
    const SkinnedTetCageAPI::BuildInput& input,const SkinnedTetCageAPI::BuildOptions& options,
    double clippedSurfacePlaneOffset=0.0,const GpuAdapterSelector& adapterSelector={},
    const GpuOptimizerExecutionOptions& execution={})
{
    namespace api = SkinnedTetCageAPI;
    detail::validateGpuOptimizerExecution(execution);
#ifdef D3D12_GPU_SUPPORT
    return detail::buildWithExternalOptimizerRefinement(input,options,clippedSurfacePlaneOffset,
        [&](const SkinnedTetCageAPI::BuildInput& source,SkinnedTetCageAPI::BuildResult& candidate,
            const SkinnedTetCageAPI::BuildOptions& policy)
        { optimizeTetBoneWeightsD3D12(source,candidate,policy,adapterSelector,execution); },true);
#else
    (void)input;
    (void)options;
    (void)clippedSurfacePlaneOffset;
    (void)adapterSelector;
    throw std::runtime_error("This build was not compiled with D3D12_GPU_SUPPORT.");
#endif
}

} // namespace SampleGpu
