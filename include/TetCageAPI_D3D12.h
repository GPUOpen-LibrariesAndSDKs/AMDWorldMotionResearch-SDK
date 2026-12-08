// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Optional Direct3D 12 types, resources, embedded compute shaders and GPU builder helpers.
// Adam/AdamW kernels use [KingmaBa2015] and [LoshchilovHutter2019]; DQS
// evaluation uses [Kavan2008]. Full references are in the TetCageAPI.h entry.
// Include TetCageAPI.h so feature selection and dependency ordering are shared.
#if !defined(TETCAGEAPI_INTERNAL_INCLUDE_ACTIVE)
#error "Include TetCageAPI.h instead of this companion header"
#endif

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d12.h>
#include <dxgi1_6.h>
#include <d3dcompiler.h>
#include <wrl/client.h>
#ifdef _MSC_VER
#pragma comment(lib, "d3d12.lib")
#pragma comment(lib, "dxgi.lib")
#pragma comment(lib, "d3dcompiler.lib")
#endif

namespace TetCageAPI { namespace detail {
namespace d3d12
{
// Shared by the static and skinned GPU helpers. Successful calls allocate no
// diagnostic objects; failures include the operation and HRESULT value.
inline void throwIfFailed(HRESULT hr, const char* where)
{
    if (FAILED(hr))
    {
        std::ostringstream ss;
        ss << where << " failed with HRESULT 0x" << std::hex << static_cast<unsigned long>(hr);
        throw std::runtime_error(ss.str());
    }
}

// Compiles an embedded compute shader with D3DCompile and returns its bytecode.
inline Microsoft::WRL::ComPtr<ID3DBlob> compileComputeShader(
    const char* source,
    const char* sourceName,
    const char* entryPoint,
    const char* target = "cs_5_1")
{
    if (!source || !entryPoint || !target)
        throw std::runtime_error("D3DCompile received a null shader argument");
    UINT flags = D3DCOMPILE_ENABLE_STRICTNESS | D3DCOMPILE_OPTIMIZATION_LEVEL3;
#if defined(_DEBUG)
    flags |= D3DCOMPILE_DEBUG;
#endif
    Microsoft::WRL::ComPtr<ID3DBlob> code;
    Microsoft::WRL::ComPtr<ID3DBlob> errors;
    const HRESULT hr = D3DCompile(
        source, std::strlen(source), sourceName, nullptr, nullptr, entryPoint, target,
        flags, 0, &code, &errors);
    if (FAILED(hr))
    {
        std::ostringstream message;
        message << "D3DCompile failed for " << entryPoint << " (" << target << ")";
        if (errors && errors->GetBufferPointer() && errors->GetBufferSize() != 0u)
            message << ": " << std::string(
                static_cast<const char*>(errors->GetBufferPointer()),
                errors->GetBufferSize());
        throw std::runtime_error(message.str());
    }
    return code;
}
} // namespace d3d12

} }
#if defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME)
namespace TetCageAPI {
// =============================================================================
// Static/keyframe D3D12 cage-position optimizer
// =============================================================================
// The CPU optimizer remains available in every build. This block exists only
// when D3D12_GPU_SUPPORT is defined and assumes the caller already owns a D3D12
// execution context.
//
// Current GPU design:
//   * The caller owns the D3D12 device, queue, allocator, and command list.
//     The API never creates those execution objects.
//   * prepareD3D12CageOptimizer(...) builds the fixed GPU optimizer state once:
//     embedded samples, full-batch influence ranges, compact mini-batch ranges,
//     cage topology, source triangle topology, root signature, and compute PSOs.
//   * optimizeCageForKeyframeD3D12(...) reuses the prepared object for each
//     target keyframe and uploads only per-keyframe data: target positions,
//     starting cage vertices, rest edge lengths, and rest tet volumes.
//   * Mini-batches are atomics-free. The CPU precomputes compact per-batch
//     sample lists and 256-record influence tiles. The shader first evaluates
//     sample residuals, then reduces influence tiles into partial gradients, and
//     finally gathers those partials per cage vertex. This keeps the no-atomics
//     property while giving the GPU much more work than a per-vertex serial loop.
//   * The backend records many optimizer iterations between best-cage/full-loss
//     checks. This reduces CPU/GPU synchronization while preserving best-cage
//     tracking.

namespace detail_d3d12 { struct PreparedStaticGpuOptimizerData; }

// Caller-owned Direct3D 12 execution context passed to the optional GPU optimizer.
// The API records work into the supplied device, queue, allocator, and command list; it does not
// create these execution objects.
struct D3D12CageOptimizerContext
{
    // Required for the GPU backend. The header-only API deliberately does not
    // create D3D12 execution objects. The caller supplies a valid device,
    // command queue, command allocator, and graphics command list.
    //
    // Ownership/lifetime contract:
    //   * The pointed-to objects remain alive for the entire optimizer call.
    //   * The allocator/list are not used by other GPU work while the optimizer
    //     runs; the API resets them before recording command batches.
    //   * The command list should be closed before the call, as is usual before
    //     calling ID3D12GraphicsCommandList::Reset.
    ID3D12Device* device = nullptr;
    ID3D12CommandQueue* commandQueue = nullptr;
    ID3D12CommandAllocator* commandAllocator = nullptr;
    ID3D12GraphicsCommandList* commandList = nullptr;
};

// Controls the optional D3D12 compute optimizer backend.
// These settings cover compact GPU mini-batches, best-cage loss-check frequency, and optional CPU
// validation.
struct D3D12CageOptimizationOptions
{
    // Full data-error evaluation interval for best-cage tracking. Larger values
    // reduce CPU/GPU synchronization. Smaller values track the best cage more
    // aggressively but perform more readbacks.
    int bestCageCheckInterval = 10;

    // 0 means full-batch GPU optimization. A positive value smaller than the
    // embedded sample count enables compact, atomics-free GPU mini-batches.
    // Default: 64k samples per mini-batch.
    int batchSize = 65536;

    // Seed used to shuffle embedded samples into compact GPU mini-batches.
    // 0 means use a deterministic fallback seed.
    std::uint32_t randomSeed = 0u;

    // When true, the returned final/best total-loss fields are recomputed on the
    // CPU after the GPU has returned the best cage. This is useful for debugging
    // CPU/GPU agreement, but it can be expensive for large embedded surfaces.
    bool validateFinalLossOnCpu = false;

    // CPU worker count used by GPU-backend preprocessing steps such as compact
    // batch construction and optional high-error-tet score computation. 0 uses
    // the API convention for automatic hardware-concurrency selection, 1 forces
    // serial preprocessing, and N uses up to N workers. This does not control
    // shader dispatches; it only accelerates CPU work needed to feed the GPU.
    int cpuThreadCount = 0;

    // Optional D3D12 sampling policy matching the CPU priority sampler. When enabled, compact mini-batches are
    // rebuilt from tetrahedron reconstruction errors so a configurable fraction
    // of each mini-batch is drawn from high-error tets. Uniform sampling remains
    // the default because it is unbiased and cheaper to prepare. The priority
    // mode is intentionally conservative: it mixes prioritized and uniform
    // samples, keeps full-data best-cage tracking, and avoids floating-point
    // atomics by rebuilding compact influence tiles.
    bool prioritizeHighErrorTets = false;

    // How often, in optimizer iterations, the CPU reads back the current cage,
    // recomputes per-tet errors, and rebuilds prioritized compact mini-batches.
    // Set 0 or a value larger than the iteration count to prioritize only from
    // the initial binding cage. The refresh is optional because it adds CPU/GPU
    // synchronization and CPU-side batch preparation work.
    int priorityRefreshInterval = 50;

    // Fraction of every prioritized GPU mini-batch that stays uniformly sampled
    // from the whole embedded surface. The rest is sampled from tets according
    // to their current reconstruction-error score. This guards against overfitting
    // a few difficult or noisy tets.
    float priorityUniformFraction = 0.30f;

    // Exponent applied to the per-tet mean squared error before sampling. Values
    // below 1 soften the distribution; larger values focus harder on high-error
    // tets. The default is intentionally moderate.
    float priorityAlpha = 0.75f;

    // Exponent applied to the tet sample count when building priorities. The
    // default score is approximately meanError^alpha * sqrt(sampleCount), which
    // prefers locally bad tets while still favoring reliable, well-sampled tets.
    float prioritySampleCountPower = 0.50f;
};

// Reusable prepared GPU optimizer object shared across keyframes.
// It caches static GPU buffers, root signatures, and compute PSOs so per-keyframe optimization only
// uploads dynamic data.
struct D3D12PreparedCageOptimizer
{
    // Opaque shared implementation. Keeping this as an API object lets clients
    // prepare fixed GPU data once and reuse it across many keyframes without
    // exposing D3D12 resource internals.
    std::shared_ptr<detail_d3d12::PreparedStaticGpuOptimizerData> impl;

    std::size_t vertexCount = 0;
    std::size_t sampleCount = 0;
    std::size_t batchCount = 0;
    std::size_t gpuBatchSize = 0;
};

namespace detail_d3d12
{
using Microsoft::WRL::ComPtr;

// Reuse the shared GPU error policy in both feature configurations.
using TetCageAPI::detail::d3d12::throwIfFailed;

// GPU buffer element storing a float4 value with explicit C++ layout.
// Using float4 avoids float3 stride ambiguity between C++ structured buffers and HLSL.
struct Float4Gpu { float x, y, z, w; };
// GPU buffer element storing two unsigned integers.
// Used for compact offset/count ranges in prepared optimizer buffers.
struct Uint2Gpu { std::uint32_t x, y; };
// GPU buffer element storing four unsigned integers.
// Used for tetrahedron and triangle index records uploaded to HLSL.
struct Uint4Gpu { std::uint32_t x, y, z, w; };

// Packed GPU optimizer sample matching the HLSL GpuSample layout.
// It mirrors OptimizerSample data in a float4/uint-compatible form for compute shaders.
struct GpuSample
{
    std::uint32_t cageVertex[4];
    std::uint32_t sourceTriangleIndex;
    float tetBary[4];
    float sourceTriBary[4];
    std::uint32_t pad[3];
};

// Packed contribution record from one optimizer sample to one cage vertex.
// Influences are grouped and tiled so GPU gradient accumulation can avoid floating-point atomics.
struct GpuInfluence
{
    std::uint32_t sampleIndex;
    float weight;
    std::uint32_t pad0;
    std::uint32_t pad1;
};

// Tile descriptor for atomics-free GPU gradient gathering. One thread group reduces a contiguous
// influence range for one cage vertex; a second pass combines the resulting partial gradients.
struct GpuInfluenceTile
{
    std::uint32_t influenceOffset;
    std::uint32_t influenceCount;
    std::uint32_t vertexIndex;
    std::uint32_t pad0;
};

// Root-constant block shared by the D3D12 optimizer compute shaders.
// The structure is intentionally kept below the D3D12 root-constant size limit and mirrored in
// HLSL.
struct GpuConstants
{
    std::uint32_t vertexCount;
    std::uint32_t sampleCount;
    std::uint32_t edgeCount;
    std::uint32_t tetCount;

    std::uint32_t optimizerType;
    std::uint32_t iteration;
    std::uint32_t lossBlockCount;
    std::uint32_t activeSampleCount;

    std::uint32_t useMiniBatch;
    std::uint32_t batchIndex;
    std::uint32_t batchCount;
    std::uint32_t pad0;

    float dataWeight;
    float anchorWeight;
    float edgeWeight;
    float volumeWeight;

    float laplacianWeight;
    float learningRate;
    float beta1;
    float beta2;

    float epsilon;
    float weightDecay;
    float oneMinusBeta1Pow;
    float oneMinusBeta2Pow;
};

static_assert(sizeof(GpuConstants) <= 256u, "D3D12 root constants must fit the 256-byte root-constant limit used by this backend.");
static_assert((sizeof(GpuConstants) % sizeof(std::uint32_t)) == 0u, "GpuConstants must contain a whole number of 32-bit root constants.");

// Returns the embedded HLSL compute shader source for the D3D12 optimizer.
// Keeping the shader in the header preserves the optional header-only GPU backend.
static const char* optimizerShaderSource()
{
    return R"HLSL(
// Packed GPU sample linking one embedded point to tet and source-triangle barycentrics.
struct GpuSample
{
    uint4 cageVertex;
    uint sourceTriangleIndex;
    float4 tetBary;
    float4 sourceTriBary;
    uint3 pad;
};

// One sample-to-cage-vertex influence used by atomics-free GPU gradient gathering.
struct GpuInfluence
{
    uint sampleIndex;
    float weight;
    uint pad0;
    uint pad1;
};

// Fixed-size range of influences reduced by one GPU workgroup tile.
struct GpuInfluenceTile
{
    uint influenceOffset;
    uint influenceCount;
    uint vertexIndex;
    uint pad0;
};

cbuffer OptimizerConstants : register(b0)
{
    uint gVertexCount;
    uint gSampleCount;
    uint gEdgeCount;
    uint gTetCount;

    uint gOptimizerType;
    uint gIteration;
    uint gLossBlockCount;
    uint gActiveSampleCount;

    uint gUseMiniBatch;
    uint gBatchIndex;
    uint gBatchCount;
    uint gPad0;

    float gDataWeight;
    float gAnchorWeight;
    float gEdgeWeight;
    float gVolumeWeight;

    float gLaplacianWeight;
    float gLearningRate;
    float gBeta1;
    float gBeta2;

    float gEpsilon;
    float gWeightDecay;
    float gOneMinusBeta1Pow;
    float gOneMinusBeta2Pow;
};

StructuredBuffer<GpuSample>         gSamples                : register(t0);
StructuredBuffer<uint4>             gTargetTriangles        : register(t1);
StructuredBuffer<float4>            gTargetPositions        : register(t2);
StructuredBuffer<GpuInfluence>      gInfluences             : register(t3);
StructuredBuffer<uint2>             gInfluenceRanges        : register(t4);  // fixed root-layout slot; the tiled path reads t18/t19
StructuredBuffer<uint4>             gTets                   : register(t5);
StructuredBuffer<uint2>             gEdgeRanges             : register(t6);
StructuredBuffer<uint2>             gEdgeIncidents          : register(t7);
StructuredBuffer<uint2>             gEdges                  : register(t8);
StructuredBuffer<float>             gRestEdgeLengths        : register(t9);
StructuredBuffer<uint2>             gTetRanges              : register(t10);
StructuredBuffer<uint2>             gTetIncidents           : register(t11);
StructuredBuffer<float>             gRestVolumes6           : register(t12);
StructuredBuffer<float4>            gStartCage              : register(t13);
StructuredBuffer<GpuInfluence>      gBatchInfluences        : register(t14);
StructuredBuffer<uint2>             gBatchInfluenceRanges   : register(t15); // fixed root-layout slot; the tiled path reads t20/t21
StructuredBuffer<uint>              gBatchSamples           : register(t16);
StructuredBuffer<uint2>             gBatchSampleRanges      : register(t17);
StructuredBuffer<GpuInfluenceTile>  gFullInfluenceTiles     : register(t18);
StructuredBuffer<uint2>             gFullVertexTileRanges   : register(t19);
StructuredBuffer<GpuInfluenceTile>  gBatchInfluenceTiles    : register(t20);
StructuredBuffer<uint2>             gBatchVertexTileRanges  : register(t21);
StructuredBuffer<uint2>             gBatchTileRanges        : register(t22);

RWStructuredBuffer<float4> gCurrentCage      : register(u0);
RWStructuredBuffer<float4> gGradient         : register(u1);
RWStructuredBuffer<float4> gAdamM            : register(u2);
RWStructuredBuffer<float4> gAdamV            : register(u3);
RWStructuredBuffer<float4> gBestCage         : register(u4);
RWStructuredBuffer<float>  gLossBlocks       : register(u5);
RWStructuredBuffer<float4> gSampleResiduals  : register(u6);
RWStructuredBuffer<float4> gPartialGradients : register(u7);

groupshared float  gSharedLoss[256];
groupshared float3 gSharedGradient[256];

float3 xyz(float4 v) { return v.xyz; }

float signedVolume6(uint4 tet)
{
    float3 a = xyz(gCurrentCage[tet.x]);
    float3 b = xyz(gCurrentCage[tet.y]);
    float3 c = xyz(gCurrentCage[tet.z]);
    float3 d = xyz(gCurrentCage[tet.w]);
    return dot(b - a, cross(c - a, d - a));
}

float3 sampleRecombinedPosition(GpuSample s)
{
    return s.tetBary.x * xyz(gCurrentCage[s.cageVertex.x]) +
           s.tetBary.y * xyz(gCurrentCage[s.cageVertex.y]) +
           s.tetBary.z * xyz(gCurrentCage[s.cageVertex.z]) +
           s.tetBary.w * xyz(gCurrentCage[s.cageVertex.w]);
}

float3 sampleTargetPosition(GpuSample s)
{
    uint4 tri = gTargetTriangles[s.sourceTriangleIndex];
    return s.sourceTriBary.x * xyz(gTargetPositions[tri.x]) +
           s.sourceTriBary.y * xyz(gTargetPositions[tri.y]) +
           s.sourceTriBary.z * xyz(gTargetPositions[tri.z]);
}

uint activeSampleIndexFromDispatch(uint dispatchSampleIndex)
{
    if (gUseMiniBatch != 0)
    {
        uint2 range = gBatchSampleRanges[gBatchIndex];
        return gBatchSamples[range.x + dispatchSampleIndex];
    }
    return dispatchSampleIndex;
}

void reduceSharedLossToBlock(uint groupIndex, uint blockIndex)
{
    GroupMemoryBarrierWithGroupSync();
    for (uint stride = 128; stride > 0; stride >>= 1)
    {
        if (groupIndex < stride)
        {
            gSharedLoss[groupIndex] += gSharedLoss[groupIndex + stride];
        }
        GroupMemoryBarrierWithGroupSync();
    }
    if (groupIndex == 0)
    {
        gLossBlocks[blockIndex] = gSharedLoss[0];
    }
}

[numthreads(128, 1, 1)]
void ClearOptimizerBuffersCS(uint3 tid : SV_DispatchThreadID)
{
    const uint i = tid.x;
    if (i >= gVertexCount) return;
    gGradient[i] = float4(0, 0, 0, 0);
    gAdamM[i] = float4(0, 0, 0, 0);
    gAdamV[i] = float4(0, 0, 0, 0);
}

// SampleResidualCS is the first half of the no-atomics tiled gradient path.
// It parallelizes over embedded surface samples, computes the current residual
// once per active sample, stores it for the influence-tile pass, and also writes
// optional loss block sums. Mini-batch mode uses compact sample-index ranges, so
// this shader touches only the active batch rather than scanning all samples.
[numthreads(256, 1, 1)]
void SampleResidualCS(uint3 tid : SV_DispatchThreadID, uint groupIndex : SV_GroupIndex, uint3 gid : SV_GroupID)
{
    const uint localSampleIndex = tid.x;
    const uint activeCount = (gUseMiniBatch != 0) ? gActiveSampleCount : gSampleCount;
    float loss = 0.0;

    if (localSampleIndex < activeCount)
    {
        const uint sampleIndex = activeSampleIndexFromDispatch(localSampleIndex);
        GpuSample sample = gSamples[sampleIndex];
        float3 residual = sampleRecombinedPosition(sample) - sampleTargetPosition(sample);
        gSampleResiduals[sampleIndex] = float4(residual, 0.0);
        loss = gDataWeight * dot(residual, residual) / max((float)activeCount, 1.0);
    }

    gSharedLoss[groupIndex] = loss;
    reduceSharedLossToBlock(groupIndex, gid.x);
}

// InfluenceTileGradientCS is the second half of the data-gradient path. Each
// thread group processes a small tile of influence records that all contribute
// to one cage vertex. The group performs a local reduction and writes one
// partial gradient. This avoids floating-point atomics while exposing many more
// thread groups than a single serial gather loop per cage vertex.
[numthreads(256, 1, 1)]
void InfluenceTileGradientCS(uint3 tid : SV_DispatchThreadID, uint groupIndex : SV_GroupIndex, uint3 gid : SV_GroupID)
{
    const uint tileLocalIndex = gid.x;
    GpuInfluenceTile tile;
    uint partialIndex = tileLocalIndex;

    if (gUseMiniBatch != 0)
    {
        uint2 tileRange = gBatchTileRanges[gBatchIndex];
        partialIndex = tileRange.x + tileLocalIndex;
        tile = gBatchInfluenceTiles[partialIndex];
    }
    else
    {
        tile = gFullInfluenceTiles[tileLocalIndex];
    }

    float3 grad = float3(0, 0, 0);
    if (groupIndex < tile.influenceCount)
    {
        // HLSL allows the conditional operator for numeric scalar/vector/matrix
        // values, but not for user-defined struct values.  Select the influence
        // record with an explicit branch so the same shader compiles reliably
        // across D3DCompile/FXC versions and Windows SDKs.
        GpuInfluence inf;
        if (gUseMiniBatch != 0)
        {
            inf = gBatchInfluences[tile.influenceOffset + groupIndex];
        }
        else
        {
            inf = gInfluences[tile.influenceOffset + groupIndex];
        }
        float3 residual = xyz(gSampleResiduals[inf.sampleIndex]);
        const uint dataNormalizationCount = (gUseMiniBatch != 0 && gActiveSampleCount > 0) ? gActiveSampleCount : gSampleCount;
        const float invSamples = (dataNormalizationCount > 0) ? (1.0 / (float)dataNormalizationCount) : 0.0;
        grad = (2.0 * gDataWeight * invSamples * inf.weight) * residual;
    }

    gSharedGradient[groupIndex] = grad;
    GroupMemoryBarrierWithGroupSync();

    for (uint stride = 128; stride > 0; stride >>= 1)
    {
        if (groupIndex < stride)
        {
            gSharedGradient[groupIndex] += gSharedGradient[groupIndex + stride];
        }
        GroupMemoryBarrierWithGroupSync();
    }

    if (groupIndex == 0)
    {
        gPartialGradients[partialIndex] = float4(gSharedGradient[0], 0.0);
    }
}

// ReduceAndRegularizationGradientCS finishes the no-atomics gradient. Each cage
// vertex gathers the small number of partial tile gradients that were produced
// for that vertex, then adds anchor/edge/laplacian/volume regularization. The
// final gradient is written exactly once per vertex, so no atomics are needed.
[numthreads(128, 1, 1)]
void ReduceAndRegularizationGradientCS(uint3 tid : SV_DispatchThreadID)
{
    const uint vid = tid.x;
    if (vid >= gVertexCount) return;

    float3 grad = float3(0, 0, 0);
    uint2 tileRange = (gUseMiniBatch != 0) ?
        gBatchVertexTileRanges[gBatchIndex * gVertexCount + vid] :
        gFullVertexTileRanges[vid];

    for (uint j = 0; j < tileRange.y; ++j)
    {
        grad += xyz(gPartialGradients[tileRange.x + j]);
    }

    if (gAnchorWeight > 0.0 && gVertexCount > 0)
    {
        float scale = 2.0 * gAnchorWeight / (float)gVertexCount;
        grad += scale * (xyz(gCurrentCage[vid]) - xyz(gStartCage[vid]));
    }

    if ((gEdgeWeight > 0.0 || gLaplacianWeight > 0.0) && gEdgeCount > 0)
    {
        const uint2 er = gEdgeRanges[vid];
        for (uint j = 0; j < er.y; ++j)
        {
            const uint edgeIndex = gEdgeIncidents[er.x + j].x;
            const uint2 e = gEdges[edgeIndex];
            const uint a = e.x;
            const uint b = e.y;
            const float3 pa = xyz(gCurrentCage[a]);
            const float3 pb = xyz(gCurrentCage[b]);
            const float sign = (vid == a) ? 1.0 : -1.0;
            const float3 diff = pa - pb;
            const float len = max(length(diff), 1.0e-15);

            if (gEdgeWeight > 0.0)
            {
                const float delta = len - gRestEdgeLengths[edgeIndex];
                grad += sign * (2.0 * gEdgeWeight / (float)gEdgeCount) * (delta / len) * diff;
            }

            if (gLaplacianWeight > 0.0)
            {
                const float3 da = pa - xyz(gStartCage[a]);
                const float3 db = pb - xyz(gStartCage[b]);
                grad += sign * (2.0 * gLaplacianWeight / (float)gEdgeCount) * (da - db);
            }
        }
    }

    if (gVolumeWeight > 0.0 && gTetCount > 0)
    {
        const uint2 tr = gTetRanges[vid];
        for (uint j = 0; j < tr.y; ++j)
        {
            const uint2 inc = gTetIncidents[tr.x + j];
            const uint tetIndex = inc.x;
            const uint corner = inc.y;
            const uint4 tet = gTets[tetIndex];
            const float3 a = xyz(gCurrentCage[tet.x]);
            const float3 b = xyz(gCurrentCage[tet.y]);
            const float3 c = xyz(gCurrentCage[tet.z]);
            const float3 d = xyz(gCurrentCage[tet.w]);
            const float vol6 = dot(b - a, cross(c - a, d - a));
            const float rest = gRestVolumes6[tetIndex];
            const float denom = max(abs(rest), 1.0e-15);
            const float rel = (vol6 - rest) / denom;
            const float scale = 2.0 * gVolumeWeight / (float)gTetCount * rel / denom;
            const float3 gb = cross(c - a, d - a);
            const float3 gc = cross(d - a, b - a);
            const float3 gd = cross(b - a, c - a);
            const float3 ga = -(gb + gc + gd);
            float3 localGrad = (corner == 0) ? ga : ((corner == 1) ? gb : ((corner == 2) ? gc : gd));
            grad += scale * localGrad;
        }
    }

    gGradient[vid] = float4(grad, 0.0);
}

[numthreads(128, 1, 1)]
void OptimizerUpdateCS(uint3 tid : SV_DispatchThreadID)
{
    const uint i = tid.x;
    if (i >= gVertexCount) return;

    float3 current = xyz(gCurrentCage[i]);
    float3 start = xyz(gStartCage[i]);
    float3 g = xyz(gGradient[i]);

    if (gOptimizerType == 2) // SGD momentum
    {
        float3 velocity = xyz(gAdamM[i]) * gBeta1 + g * gLearningRate;
        current -= velocity;
        gAdamM[i] = float4(velocity, 0.0);
    }
    else
    {
        float3 m = xyz(gAdamM[i]) * gBeta1 + g * (1.0 - gBeta1);
        float3 v = xyz(gAdamV[i]) * gBeta2 + g * g * (1.0 - gBeta2);
        float3 mh = m / max(gOneMinusBeta1Pow, 1.0e-20);
        float3 vh = v / max(gOneMinusBeta2Pow, 1.0e-20);
        if (gOptimizerType == 0 && gWeightDecay > 0.0) // AdamW
        {
            current -= gLearningRate * gWeightDecay * (current - start);
        }
        current -= gLearningRate * mh / (sqrt(max(vh, float3(0,0,0))) + gEpsilon);
        gAdamM[i] = float4(m, 0.0);
        gAdamV[i] = float4(v, 0.0);
    }

    gCurrentCage[i] = float4(current, 0.0);
}

[numthreads(256, 1, 1)]
void FullDataLossCS(uint3 tid : SV_DispatchThreadID, uint groupIndex : SV_GroupIndex, uint3 gid : SV_GroupID)
{
    const uint i = tid.x;
    float loss = 0.0;
    if (i < gSampleCount)
    {
        GpuSample sample = gSamples[i];
        float3 residual = sampleRecombinedPosition(sample) - sampleTargetPosition(sample);
        loss = gDataWeight * dot(residual, residual) / max((float)gSampleCount, 1.0);
    }
    gSharedLoss[groupIndex] = loss;
    reduceSharedLossToBlock(groupIndex, gid.x);
}

[numthreads(128, 1, 1)]
void CopyCurrentToBestCS(uint3 tid : SV_DispatchThreadID)
{
    const uint i = tid.x;
    if (i < gVertexCount)
    {
        gBestCage[i] = gCurrentCage[i];
    }
}
)HLSL";
}

// Compiles one HLSL compute entry point with D3DCompile (FXC).
// Prepared GPU optimizers compile and cache all required shader entry points once.
static ComPtr<ID3DBlob> compileComputeShader(const char* entryPoint)
{
    return TetCageAPI::detail::d3d12::compileComputeShader(
        optimizerShaderSource(),
        "TetCageAPI_StaticOptimizer.hlsl",
        entryPoint,
        "cs_5_1");
}

// Creates a D3D12 buffer resource descriptor.
// All GPU optimizer buffers are structured buffers or readback buffers described by this helper.
static D3D12_RESOURCE_DESC bufferDesc(std::uint64_t byteSize, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE)
{
    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Alignment = 0;
    desc.Width = std::max<std::uint64_t>(1u, byteSize);
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.Format = DXGI_FORMAT_UNKNOWN;
    desc.SampleDesc.Count = 1;
    desc.SampleDesc.Quality = 0;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    desc.Flags = flags;
    return desc;
}

// Allocates a D3D12 buffer resource on the requested heap type.
// The GPU optimizer uses DEFAULT, UPLOAD, and READBACK heaps according to resource lifetime.
static ComPtr<ID3D12Resource> createBuffer(ID3D12Device* device, std::uint64_t byteSize, D3D12_HEAP_TYPE heapType, D3D12_RESOURCE_STATES initialState, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE)
{
    D3D12_HEAP_PROPERTIES heap{};
    heap.Type = heapType;
    heap.CPUPageProperty = D3D12_CPU_PAGE_PROPERTY_UNKNOWN;
    heap.MemoryPoolPreference = D3D12_MEMORY_POOL_UNKNOWN;
    heap.CreationNodeMask = 1;
    heap.VisibleNodeMask = 1;

    D3D12_RESOURCE_DESC desc = bufferDesc(byteSize, flags);
    ComPtr<ID3D12Resource> resource;
    throwIfFailed(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, initialState, nullptr, IID_PPV_ARGS(&resource)), "CreateCommittedResource(buffer)");
    D3D12_HEAP_PROPERTIES actualHeap{};
    D3D12_HEAP_FLAGS actualFlags = D3D12_HEAP_FLAG_NONE;
    throwIfFailed(
        resource->GetHeapProperties(&actualHeap, &actualFlags),
        "GetHeapProperties(buffer)");
    if (actualHeap.Type != heapType)
    {
        throw std::runtime_error(
            "D3D12 cage optimizer created a buffer in a different heap type than requested.");
    }
    return resource;
}

// Creates and fills an UPLOAD buffer from a typed vector.
template <typename T>
static ComPtr<ID3D12Resource> createUploadBuffer(ID3D12Device* device, const std::vector<T>& values)
{
    const std::uint64_t bytes = std::max<std::uint64_t>(static_cast<std::uint64_t>(sizeof(T)), static_cast<std::uint64_t>(values.size() * sizeof(T)));
    ComPtr<ID3D12Resource> buffer = createBuffer(device, bytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    if (!values.empty())
    {
        void* mapped = nullptr;
        throwIfFailed(buffer->Map(0, nullptr, &mapped), "Map(upload buffer)");
        std::memcpy(mapped, values.data(), values.size() * sizeof(T));
        buffer->Unmap(0, nullptr);
    }
    return buffer;
}

// Pairs a GPU-local DEFAULT resource with the temporary UPLOAD resource used to initialize it.
// The D3D12 optimizer keeps uploads alive until the setup copy has completed.
struct DefaultUploadBuffer
{
    ComPtr<ID3D12Resource> resource;
    ComPtr<ID3D12Resource> upload;
    std::uint64_t bytes = 0;
    std::uint64_t dataBytes = 0;
};

// Creates a GPU-local DEFAULT buffer initialized through an UPLOAD staging buffer.
template <typename T>
static DefaultUploadBuffer createDefaultBufferWithUpload(ID3D12Device* device, const std::vector<T>& values)
{
    DefaultUploadBuffer out;
    out.dataBytes = static_cast<std::uint64_t>(values.size() * sizeof(T));
    out.bytes = std::max<std::uint64_t>(static_cast<std::uint64_t>(sizeof(T)), out.dataBytes);
    out.resource = createBuffer(device, out.bytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST);
    out.upload = createUploadBuffer(device, values);
    return out;
}

// Inserts a UAV barrier for all unordered-access writes.
// The optimizer uses this between compute passes that consume previous UAV outputs.
static void uavBarrier(ID3D12GraphicsCommandList* commandList)
{
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    barrier.UAV.pResource = nullptr;
    commandList->ResourceBarrier(1, &barrier);
}

// Transitions one D3D12 resource between states.
// Setup copies and readbacks require explicit state transitions.
static void transitionBarrier(ID3D12GraphicsCommandList* commandList, ID3D12Resource* resource, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
{
    if (before == after) return;
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Transition.pResource = resource;
    barrier.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    barrier.Transition.StateBefore = before;
    barrier.Transition.StateAfter = after;
    commandList->ResourceBarrier(1, &barrier);
}

// Records the copy from an upload staging buffer into its DEFAULT resource.
// After the copy, the buffer is transitioned to the final shader-readable state.
static void copyDefaultBufferFromUpload(ID3D12GraphicsCommandList* commandList, const DefaultUploadBuffer& buffer, D3D12_RESOURCE_STATES finalState)
{
    if (buffer.dataBytes > 0u)
    {
        commandList->CopyBufferRegion(buffer.resource.Get(), 0, buffer.upload.Get(), 0, buffer.dataBytes);
    }
    transitionBarrier(commandList, buffer.resource.Get(), D3D12_RESOURCE_STATE_COPY_DEST, finalState);
}

// Creates an SRV descriptor for a structured buffer.
// The descriptor layout matches the HLSL register table used by the compute shaders.
static void createStructuredSrv(ID3D12Device* device, ID3D12Resource* resource, std::uint32_t elementCount, std::uint32_t stride, D3D12_CPU_DESCRIPTOR_HANDLE handle)
{
    D3D12_SHADER_RESOURCE_VIEW_DESC desc{};
    desc.Format = DXGI_FORMAT_UNKNOWN;
    desc.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    desc.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    desc.Buffer.FirstElement = 0;
    desc.Buffer.NumElements = std::max<std::uint32_t>(1u, elementCount);
    desc.Buffer.StructureByteStride = stride;
    desc.Buffer.Flags = D3D12_BUFFER_SRV_FLAG_NONE;
    device->CreateShaderResourceView(resource, &desc, handle);
}

// Creates a UAV descriptor for a structured buffer.
// Writable optimizer buffers such as gradients, moments, and residuals use this descriptor type.
static void createStructuredUav(ID3D12Device* device, ID3D12Resource* resource, std::uint32_t elementCount, std::uint32_t stride, D3D12_CPU_DESCRIPTOR_HANDLE handle)
{
    D3D12_UNORDERED_ACCESS_VIEW_DESC desc{};
    desc.Format = DXGI_FORMAT_UNKNOWN;
    desc.ViewDimension = D3D12_UAV_DIMENSION_BUFFER;
    desc.Buffer.FirstElement = 0;
    desc.Buffer.NumElements = std::max<std::uint32_t>(1u, elementCount);
    desc.Buffer.StructureByteStride = stride;
    desc.Buffer.CounterOffsetInBytes = 0;
    desc.Buffer.Flags = D3D12_BUFFER_UAV_FLAG_NONE;
    device->CreateUnorderedAccessView(resource, nullptr, &desc, handle);
}

// Small D3D12 command-list/fence helper used by the GPU optimizer implementation.
// It resets the caller-owned list, executes recorded work, and waits at synchronization points.
struct CommandSession
{
    D3D12CageOptimizerContext context;
    ComPtr<ID3D12Fence> fence;
    HANDLE fenceEvent = nullptr;
    std::uint64_t fenceValue = 0;

    ~CommandSession()
    {
        if (fenceEvent) CloseHandle(fenceEvent);
    }

    // Initializes a command session from caller-owned D3D12 objects.
    // It also creates a fence used for explicit synchronization checkpoints.
    void initialize(const D3D12CageOptimizerContext& in)
    {
        context = in;
        if (!context.device || !context.commandQueue || !context.commandAllocator || !context.commandList)
        {
            throw std::runtime_error("D3D12 cage optimizer requires non-null device, commandQueue, commandAllocator, and commandList.");
        }
        throwIfFailed(context.device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&fence)), "CreateFence");
        fenceEvent = CreateEvent(nullptr, FALSE, FALSE, nullptr);
        if (!fenceEvent) throw std::runtime_error("CreateEvent failed for D3D12 cage optimizer fence.");
    }

    // Resets the caller-owned allocator and command list for recording optimizer work.
    // The API requires exclusive use of these objects during the optimizer call.
    ID3D12GraphicsCommandList* reset()
    {
        throwIfFailed(context.commandAllocator->Reset(), "CommandAllocator::Reset");
        throwIfFailed(context.commandList->Reset(context.commandAllocator, nullptr), "CommandList::Reset");
        return context.commandList;
    }

    // Closes and submits the recorded D3D12 command list.
    // Execution is separated from waiting so batches can be grouped between loss checks.
    void execute()
    {
        throwIfFailed(context.commandList->Close(), "CommandList::Close");
        ID3D12CommandList* lists[] = { context.commandList };
        context.commandQueue->ExecuteCommandLists(1, lists);
        ++fenceValue;
        throwIfFailed(context.commandQueue->Signal(fence.Get(), fenceValue), "CommandQueue::Signal");
    }

    // Waits for the submitted GPU work to reach the session fence.
    // Used at setup, loss-readback, and final-readback synchronization points.
    void wait()
    {
        if (fence->GetCompletedValue() < fenceValue)
        {
            throwIfFailed(fence->SetEventOnCompletion(fenceValue, fenceEvent), "Fence::SetEventOnCompletion");
            WaitForSingleObject(fenceEvent, INFINITE);
        }
    }

    // Submits the current command list and waits immediately.
    // Convenience wrapper used for setup and readback phases that must complete before CPU access.
    void executeAndWait()
    {
        execute();
        wait();
    }
};

// Caches the D3D12 root signature and compute PSOs used by the GPU optimizer.
// Prepared optimizers reuse this cache across keyframes to avoid recompilation and PSO creation in
// the hot path.
struct GpuPipelineCache
{
    ComPtr<ID3D12RootSignature> rootSignature;
    ComPtr<ID3D12PipelineState> clearPso;
    ComPtr<ID3D12PipelineState> sampleResidualPso;
    ComPtr<ID3D12PipelineState> influenceTileGradientPso;
    ComPtr<ID3D12PipelineState> reduceGradientPso;
    ComPtr<ID3D12PipelineState> updatePso;
    ComPtr<ID3D12PipelineState> lossPso;
    ComPtr<ID3D12PipelineState> copyBestPso;

    // Creates and caches the D3D12 root signature and compute PSOs.
    // The prepared optimizer reuses these objects across all keyframes in one refinement run.
    void initialize(ID3D12Device* device)
    {
        if (rootSignature) return;

        D3D12_DESCRIPTOR_RANGE ranges[2]{};
        ranges[0].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        ranges[0].NumDescriptors = 23;
        ranges[0].BaseShaderRegister = 0;
        ranges[0].RegisterSpace = 0;
        ranges[0].OffsetInDescriptorsFromTableStart = D3D12_DESCRIPTOR_RANGE_OFFSET_APPEND;
        ranges[1].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
        ranges[1].NumDescriptors = 8;
        ranges[1].BaseShaderRegister = 0;
        ranges[1].RegisterSpace = 0;
        ranges[1].OffsetInDescriptorsFromTableStart = D3D12_DESCRIPTOR_RANGE_OFFSET_APPEND;

        D3D12_ROOT_PARAMETER params[3]{};
        params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        params[0].Constants.ShaderRegister = 0;
        params[0].Constants.RegisterSpace = 0;
        params[0].Constants.Num32BitValues = static_cast<UINT>(sizeof(GpuConstants) / sizeof(std::uint32_t));
        params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        params[1].DescriptorTable.NumDescriptorRanges = 1;
        params[1].DescriptorTable.pDescriptorRanges = &ranges[0];
        params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        params[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        params[2].DescriptorTable.NumDescriptorRanges = 1;
        params[2].DescriptorTable.pDescriptorRanges = &ranges[1];
        params[2].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

        D3D12_ROOT_SIGNATURE_DESC desc{};
        desc.NumParameters = 3;
        desc.pParameters = params;
        desc.NumStaticSamplers = 0;
        desc.pStaticSamplers = nullptr;
        desc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;
        ComPtr<ID3DBlob> sigBlob;
        ComPtr<ID3DBlob> errBlob;
        throwIfFailed(D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &sigBlob, &errBlob), "D3D12SerializeRootSignature");
        throwIfFailed(device->CreateRootSignature(0, sigBlob->GetBufferPointer(), sigBlob->GetBufferSize(), IID_PPV_ARGS(&rootSignature)), "CreateRootSignature");

        auto makePso = [&](const char* entry) -> ComPtr<ID3D12PipelineState>
        {
            ComPtr<ID3DBlob> shader = compileComputeShader(entry);
            D3D12_COMPUTE_PIPELINE_STATE_DESC psoDesc{};
            psoDesc.pRootSignature = rootSignature.Get();
            psoDesc.CS.pShaderBytecode = shader->GetBufferPointer();
            psoDesc.CS.BytecodeLength = shader->GetBufferSize();
            ComPtr<ID3D12PipelineState> pso;
            throwIfFailed(device->CreateComputePipelineState(&psoDesc, IID_PPV_ARGS(&pso)), "CreateComputePipelineState");
            return pso;
        };

        clearPso = makePso("ClearOptimizerBuffersCS");
        sampleResidualPso = makePso("SampleResidualCS");
        influenceTileGradientPso = makePso("InfluenceTileGradientCS");
        reduceGradientPso = makePso("ReduceAndRegularizationGradientCS");
        updatePso = makePso("OptimizerUpdateCS");
        lossPso = makePso("FullDataLossCS");
        copyBestPso = makePso("CopyCurrentToBestCS");
    }
};

// CPU-side prepared static data for the D3D12 optimizer.
// It contains flattened samples, compact mini-batches, influence tiles, and regularization topology
// before upload.
struct GpuStaticCpuData
{
    std::vector<GpuSample> samples;
    // CPU-only mapping from embedded sample index to containing tetrahedron. It
    // is used by optional high-error-tet prioritized GPU batching; the shaders
    // do not need this buffer because the compact batch lists are prepared on
    // the CPU and uploaded as normal sample/influence arrays.
    std::vector<std::uint32_t> sampleTetIndices;
    std::vector<Uint4Gpu> targetTriangles;
    std::vector<GpuInfluence> influences;
    std::vector<Uint2Gpu> influenceRanges;
    std::vector<GpuInfluenceTile> fullInfluenceTiles;
    std::vector<Uint2Gpu> fullVertexTileRanges;
    std::vector<GpuInfluence> batchInfluences;
    std::vector<Uint2Gpu> batchInfluenceRanges;
    std::vector<GpuInfluenceTile> batchInfluenceTiles;
    std::vector<Uint2Gpu> batchVertexTileRanges;
    std::vector<Uint2Gpu> batchTileRanges;
    std::vector<std::uint32_t> batchSamples;
    std::vector<Uint2Gpu> batchSampleRanges;
    std::vector<std::uint32_t> batchSampleCounts;
    std::vector<Uint4Gpu> tets;
    std::vector<Uint2Gpu> edgeRanges;
    std::vector<Uint2Gpu> edgeIncidents;
    std::vector<Uint2Gpu> edges;
    std::vector<Uint2Gpu> tetRanges;
    std::vector<Uint2Gpu> tetIncidents;

    // Original source vertex IDs used only to compute bbox-relative learning-
    // rate scale from the active tet-owned surface on each target keyframe.
    // Empty means use the complete target mesh.
    std::vector<int> learningRateSourceVertexIndices;

    std::size_t referenceVertexCount = 0;
    std::uint32_t requestedBatchSize = 0;
};

// Internal mini-batch container used before uploading batch SRV data.
// Uniform prepared mini-batches live in GpuStaticCpuData. Optional high-error priority batches use
// this same layout but are rebuilt from keyframe-specific per-tet reconstruction-error scores.
struct GpuBatchCpuData
{
    std::vector<GpuInfluence> batchInfluences;
    std::vector<Uint2Gpu> batchInfluenceRanges;
    std::vector<GpuInfluenceTile> batchInfluenceTiles;
    std::vector<Uint2Gpu> batchVertexTileRanges;
    std::vector<Uint2Gpu> batchTileRanges;
    std::vector<std::uint32_t> batchSamples;
    std::vector<Uint2Gpu> batchSampleRanges;
    std::vector<std::uint32_t> batchSampleCounts;
    std::uint32_t requestedBatchSize = 0;
};

// Internal D3D12 resource bundle for dynamic prioritized mini-batches.
// The resource layout matches the prepared uniform batch descriptors, so the same HLSL shaders can
// consume either uniform or prioritized batches.
struct GpuBatchResources
{
    GpuBatchCpuData cpu;
    DefaultUploadBuffer batchInfluences;
    DefaultUploadBuffer batchInfluenceRanges;
    DefaultUploadBuffer batchInfluenceTiles;
    DefaultUploadBuffer batchVertexTileRanges;
    DefaultUploadBuffer batchTileRanges;
    DefaultUploadBuffer batchSamples;
    DefaultUploadBuffer batchSampleRanges;
    std::uint32_t batchCount = 0;
    std::uint32_t requestedBatchSize = 0;
    bool valid = false;
};

// GPU-resident prepared static optimizer data plus cached pipelines.
// This is the implementation payload behind the public D3D12PreparedCageOptimizer handle.
struct PreparedStaticGpuOptimizerData
{
    GpuPipelineCache pipeline;
    GpuStaticCpuData cpu;

    DefaultUploadBuffer samples;
    DefaultUploadBuffer targetTriangles;
    DefaultUploadBuffer influences;
    DefaultUploadBuffer influenceRanges;
    DefaultUploadBuffer fullInfluenceTiles;
    DefaultUploadBuffer fullVertexTileRanges;
    DefaultUploadBuffer batchInfluences;
    DefaultUploadBuffer batchInfluenceRanges;
    DefaultUploadBuffer batchInfluenceTiles;
    DefaultUploadBuffer batchVertexTileRanges;
    DefaultUploadBuffer batchTileRanges;
    DefaultUploadBuffer batchSamples;
    DefaultUploadBuffer batchSampleRanges;
    DefaultUploadBuffer tets;
    DefaultUploadBuffer edgeRanges;
    DefaultUploadBuffer edgeIncidents;
    DefaultUploadBuffer edges;
    DefaultUploadBuffer tetRanges;
    DefaultUploadBuffer tetIncidents;

    std::uint32_t vertexCount = 0;
    std::uint32_t sampleCount = 0;
    std::uint32_t edgeCount = 0;
    std::uint32_t tetCount = 0;
    std::uint32_t batchCount = 0;
    std::uint32_t gpuBatchSize = 0;
    bool useMiniBatch = false;
    std::size_t embeddedTriangleCount = 0;
};

// Converts a public vec3f to a padded GPU float4.
// The w component is set to zero for positions and buffer alignment.
static Float4Gpu toFloat4(const vec3f& v)
{
    return Float4Gpu{ v.x, v.y, v.z, 0.0f };
}

// Adds the four sample-to-cage-vertex influences for one optimizer sample.
// Influence records are the basis of the no-atomics GPU gradient reduction.
static void appendFullInfluence(std::vector<std::vector<GpuInfluence>>& byVertex, const GpuSample& s, std::uint32_t sampleIndex)
{
    for (int k = 0; k < 4; ++k)
    {
        byVertex[static_cast<std::size_t>(s.cageVertex[k])].push_back(GpuInfluence{ sampleIndex, s.tetBary[k], 0u, 0u });
    }
}

static constexpr std::uint32_t kGpuInfluenceTileSize = 256u;

// Adds tile descriptors for a contiguous influence range belonging to one cage vertex. Each tile
// becomes one compute shader thread group in the D3D12 backend. The tile size matches the shader's
// 256-thread reduction group.
// Builds 256-record influence tiles for one cage vertex.
// The returned offset/count lets the reduction shader find all partial gradients for that vertex.
static Uint2Gpu appendInfluenceTilesForVertex(
    std::vector<GpuInfluenceTile>& tiles,
    std::uint32_t influenceOffset,
    std::uint32_t influenceCount,
    std::uint32_t vertexIndex)
{
    const std::uint32_t firstTile = static_cast<std::uint32_t>(tiles.size());
    for (std::uint32_t local = 0; local < influenceCount; local += kGpuInfluenceTileSize)
    {
        const std::uint32_t n = std::min(kGpuInfluenceTileSize, influenceCount - local);
        tiles.push_back(GpuInfluenceTile{ influenceOffset + local, n, vertexIndex, 0u });
    }

    return Uint2Gpu{ firstTile, static_cast<std::uint32_t>(tiles.size()) - firstTile };
}

// Internal helper shared by uniform and high-error-tet priority batch construction.
// The sample order may contain each sample once, as in uniform shuffled epochs, or may contain
// repeated samples, as in priority sampling. The resulting buffers are grouped by cage vertex and
// tiled so the HLSL reduction path never needs floating-point atomics.
static GpuBatchCpuData buildGpuBatchDataFromSampleOrder(
    const GpuStaticCpuData& data,
    std::size_t vertexCount,
    std::size_t batchSize,
    const std::vector<std::uint32_t>& sampleOrder,
    int requestedThreadCount)
{
    if (batchSize == 0u || sampleOrder.empty())
    {
        throw std::runtime_error("Internal error: buildGpuBatchDataFromSampleOrder requires a non-empty sample order and positive batch size.");
    }

    // Each compact mini-batch is independent until the final flattening step.
    // Build those per-batch influence lists in parallel on the CPU so the
    // optional D3D12 priority sampler does not become CPU-bound while the GPU is
    // idle. The output is still deterministic because each worker writes only to
    // its own BatchTemporary slot; the final concatenation is done in batch order.
    struct BatchTemporary
    {
        std::vector<GpuInfluence> influences;
        std::vector<Uint2Gpu> influenceRanges;
        std::vector<GpuInfluenceTile> tiles;
        std::vector<Uint2Gpu> vertexTileRanges;
    };

    const std::size_t batchCount = (sampleOrder.size() + batchSize - 1u) / batchSize;
    std::vector<BatchTemporary> batchTemps(batchCount);

    auto buildOneBatch = [&](std::size_t b)
    {
        const std::size_t begin = b * batchSize;
        const std::size_t end = std::min(sampleOrder.size(), begin + batchSize);
        std::vector<std::vector<GpuInfluence>> byVertex(vertexCount);
        for (std::size_t p = begin; p < end; ++p)
        {
            const std::uint32_t sampleIndex = sampleOrder[p];
            if (static_cast<std::size_t>(sampleIndex) >= data.samples.size())
            {
                throw std::runtime_error("Internal error: GPU mini-batch sample index is out of range.");
            }
            appendFullInfluence(byVertex, data.samples[sampleIndex], sampleIndex);
        }

        BatchTemporary temp;
        temp.influenceRanges.resize(vertexCount);
        temp.vertexTileRanges.resize(vertexCount);
        temp.influences.reserve((end - begin) * 4u);
        for (std::size_t v = 0; v < vertexCount; ++v)
        {
            const std::uint32_t offset = static_cast<std::uint32_t>(temp.influences.size());
            const std::uint32_t count = static_cast<std::uint32_t>(byVertex[v].size());
            temp.influenceRanges[v] = Uint2Gpu{ offset, count };
            temp.influences.insert(temp.influences.end(), byVertex[v].begin(), byVertex[v].end());
            temp.vertexTileRanges[v] = appendInfluenceTilesForVertex(
                temp.tiles, offset, count, static_cast<std::uint32_t>(v));
        }
        batchTemps[b] = std::move(temp);
    };

    detail::parallelForRanges(
        batchCount,
        requestedThreadCount,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t b = begin; b < end; ++b)
            {
                buildOneBatch(b);
            }
        });

    GpuBatchCpuData out;
    out.requestedBatchSize = static_cast<std::uint32_t>(batchSize);
    out.batchSampleCounts.resize(batchCount);
    out.batchInfluenceRanges.resize(batchCount * vertexCount);
    out.batchVertexTileRanges.resize(batchCount * vertexCount);
    out.batchTileRanges.resize(batchCount);
    out.batchSampleRanges.resize(batchCount);
    out.batchSamples = sampleOrder;
    out.batchInfluences.reserve(sampleOrder.size() * 4u);

    for (std::size_t b = 0; b < batchCount; ++b)
    {
        const std::size_t begin = b * batchSize;
        const std::size_t end = std::min(sampleOrder.size(), begin + batchSize);
        const std::uint32_t countSamples = static_cast<std::uint32_t>(end - begin);
        out.batchSampleCounts[b] = countSamples;
        out.batchSampleRanges[b] = Uint2Gpu{ static_cast<std::uint32_t>(begin), countSamples };

        const BatchTemporary& temp = batchTemps[b];
        const std::uint32_t influenceBase = static_cast<std::uint32_t>(out.batchInfluences.size());
        const std::uint32_t tileBase = static_cast<std::uint32_t>(out.batchInfluenceTiles.size());

        out.batchInfluences.insert(out.batchInfluences.end(), temp.influences.begin(), temp.influences.end());
        for (GpuInfluenceTile tile : temp.tiles)
        {
            tile.influenceOffset += influenceBase;
            out.batchInfluenceTiles.push_back(tile);
        }

        for (std::size_t v = 0; v < vertexCount; ++v)
        {
            const Uint2Gpu localInfluenceRange = temp.influenceRanges[v];
            const Uint2Gpu localTileRange = temp.vertexTileRanges[v];
            out.batchInfluenceRanges[b * vertexCount + v] = Uint2Gpu{ influenceBase + localInfluenceRange.x, localInfluenceRange.y };
            out.batchVertexTileRanges[b * vertexCount + v] = Uint2Gpu{ tileBase + localTileRange.x, localTileRange.y };
        }
        out.batchTileRanges[b] = Uint2Gpu{ tileBase, static_cast<std::uint32_t>(temp.tiles.size()) };
    }

    return out;
}

// Internal helper used for the default unbiased GPU mini-batch mode.
// Every sample appears once per prepared epoch, then iterations cycle through the compact batches.
// This remains the default GPU sampler.
static GpuBatchCpuData buildUniformGpuBatchData(
    const GpuStaticCpuData& data,
    std::size_t vertexCount,
    std::size_t batchSize,
    std::uint32_t seed,
    int requestedThreadCount)
{
    std::vector<std::uint32_t> permutation(data.samples.size());
    for (std::size_t i = 0; i < permutation.size(); ++i) permutation[i] = static_cast<std::uint32_t>(i);
    std::uint32_t rng = seed != 0u ? seed : 0x517cc1b7u;
    for (std::size_t i = permutation.size(); i > 1u; --i)
    {
        const std::size_t j = static_cast<std::size_t>(detail::nextRandomU32(rng)) % i;
        std::swap(permutation[i - 1u], permutation[j]);
    }
    return buildGpuBatchDataFromSampleOrder(data, vertexCount, batchSize, permutation, requestedThreadCount);
}

// Internal helper for optional high-error-tet prioritized GPU batches.
// Scores use mean squared error softened by priorityAlpha and multiplied by
// sampleCount^prioritySampleCountPower. This emphasizes locally bad tets while still preferring
// tets with enough samples to produce stable gradients.
static std::vector<double> computeTetPriorityScores(
    const GpuStaticCpuData& data,
    const TriangleMesh& targetKeyframeMesh,
    const std::vector<vec3f>& currentCageVertices,
    const D3D12CageOptimizationOptions& gpuOptions,
    int requestedThreadCount)
{
    if (data.sampleTetIndices.size() != data.samples.size())
    {
        throw std::runtime_error("Internal error: GPU priority sampling requires a sample-to-tet map.");
    }

    const std::size_t tetCount = data.tets.size();
    std::vector<double> sumError(tetCount, 0.0);
    std::vector<std::uint32_t> sampleCounts(tetCount, 0u);
    const std::vector<detail::Vec3> current = detail::toVec3Vector(currentCageVertices);
    const detail::ObjMesh targetInternal = detail::toInternalMesh(targetKeyframeMesh);

    auto accumulateOneRange = [&](std::size_t begin, std::size_t end,
                                  std::vector<double>& localSum,
                                  std::vector<std::uint32_t>& localCounts)
    {
        for (std::size_t i = begin; i < end; ++i)
        {
            const GpuSample& s = data.samples[i];
            const std::uint32_t tetIndex = data.sampleTetIndices[i];
            if (static_cast<std::size_t>(tetIndex) >= tetCount) continue;
            const detail::Vec3 p =
                current[s.cageVertex[0]] * static_cast<double>(s.tetBary[0]) +
                current[s.cageVertex[1]] * static_cast<double>(s.tetBary[1]) +
                current[s.cageVertex[2]] * static_cast<double>(s.tetBary[2]) +
                current[s.cageVertex[3]] * static_cast<double>(s.tetBary[3]);
            const Uint4Gpu tri = data.targetTriangles[s.sourceTriangleIndex];
            const detail::Vec3 q =
                targetInternal.vertices[tri.x] * static_cast<double>(s.sourceTriBary[0]) +
                targetInternal.vertices[tri.y] * static_cast<double>(s.sourceTriBary[1]) +
                targetInternal.vertices[tri.z] * static_cast<double>(s.sourceTriBary[2]);
            localSum[tetIndex] += detail::norm2(p - q);
            ++localCounts[tetIndex];
        }
    };

    // The priority sampler can be refreshed during optimization, so this pass can
    // occur many times. Parallelize it over embedded samples and merge local
    // per-tet accumulators once per dynamic work range. This avoids atomics in
    // the CPU preprocessing path and lets --threads accelerate priority refreshes.
    std::mutex mergeMutex;
    detail::parallelForRanges(
        data.samples.size(),
        requestedThreadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::vector<double> localSum(tetCount, 0.0);
            std::vector<std::uint32_t> localCounts(tetCount, 0u);
            accumulateOneRange(begin, end, localSum, localCounts);
            std::lock_guard<std::mutex> lock(mergeMutex);
            for (std::size_t t = 0; t < tetCount; ++t)
            {
                sumError[t] += localSum[t];
                sampleCounts[t] += localCounts[t];
            }
        });

    const double alpha = std::max(0.0, static_cast<double>(gpuOptions.priorityAlpha));
    const double countPower = std::max(0.0, static_cast<double>(gpuOptions.prioritySampleCountPower));
    std::vector<double> scores(tetCount, 0.0);
    for (std::size_t t = 0; t < tetCount; ++t)
    {
        if (sampleCounts[t] == 0u) continue;
        const double meanError = sumError[t] / static_cast<double>(sampleCounts[t]);
        const double softenedError = (alpha == 0.0) ? 1.0 : std::pow(std::max(0.0, meanError), alpha);
        const double countTerm = (countPower == 0.0) ? 1.0 : std::pow(static_cast<double>(sampleCounts[t]), countPower);
        scores[t] = softenedError * countTerm;
    }
    return scores;
}

// Internal optional priority sampler for the D3D12 optimizer.
// This does not change the full objective or best-cage metric. It only changes the stochastic
// mini-batches used for data-gradient iterations.
static GpuBatchCpuData buildPriorityGpuBatchData(
    const GpuStaticCpuData& data,
    std::size_t vertexCount,
    std::size_t batchSize,
    const TriangleMesh& targetKeyframeMesh,
    const std::vector<vec3f>& currentCageVertices,
    const D3D12CageOptimizationOptions& gpuOptions,
    std::uint32_t seed,
    int requestedThreadCount)
{
    if (batchSize == 0u || data.samples.empty())
    {
        throw std::runtime_error("Internal error: priority GPU batching requires a positive batch size and non-empty samples.");
    }

    std::vector<std::vector<std::uint32_t>> samplesByTet(data.tets.size());
    for (std::size_t i = 0; i < data.samples.size(); ++i)
    {
        const std::uint32_t tetIndex = data.sampleTetIndices[i];
        if (static_cast<std::size_t>(tetIndex) < samplesByTet.size())
        {
            samplesByTet[tetIndex].push_back(static_cast<std::uint32_t>(i));
        }
    }

    std::vector<double> scores = computeTetPriorityScores(data, targetKeyframeMesh, currentCageVertices, gpuOptions, requestedThreadCount);
    std::vector<double> cumulative;
    std::vector<std::uint32_t> weightedTets;
    cumulative.reserve(scores.size());
    weightedTets.reserve(scores.size());
    double totalScore = 0.0;
    for (std::size_t t = 0; t < scores.size(); ++t)
    {
        if (scores[t] > 0.0 && !samplesByTet[t].empty())
        {
            totalScore += scores[t];
            weightedTets.push_back(static_cast<std::uint32_t>(t));
            cumulative.push_back(totalScore);
        }
    }

    const std::size_t sampleCount = data.samples.size();
    const std::size_t batchCount = (sampleCount + batchSize - 1u) / batchSize;
    std::vector<std::uint32_t> sampleOrder;
    sampleOrder.reserve(sampleCount);
    std::uint32_t rng = seed != 0u ? seed : 0x9e3779b9u;
    const double uniformFraction = std::min(1.0, std::max(0.0, static_cast<double>(gpuOptions.priorityUniformFraction)));

    auto random01 = [&]() -> double
    {
        return static_cast<double>(detail::nextRandomU32(rng)) / static_cast<double>(std::numeric_limits<std::uint32_t>::max());
    };
    auto uniformSample = [&]() -> std::uint32_t
    {
        return static_cast<std::uint32_t>(static_cast<std::size_t>(detail::nextRandomU32(rng)) % sampleCount);
    };
    auto prioritySample = [&]() -> std::uint32_t
    {
        if (weightedTets.empty() || totalScore <= 0.0) return uniformSample();
        const double r = random01() * totalScore;
        const auto it = std::lower_bound(cumulative.begin(), cumulative.end(), r);
        const std::size_t idx = static_cast<std::size_t>(std::min<std::ptrdiff_t>(std::distance(cumulative.begin(), it), static_cast<std::ptrdiff_t>(weightedTets.size() - 1u)));
        const std::vector<std::uint32_t>& tetSamples = samplesByTet[weightedTets[idx]];
        return tetSamples[static_cast<std::size_t>(detail::nextRandomU32(rng)) % tetSamples.size()];
    };

    for (std::size_t b = 0; b < batchCount; ++b)
    {
        const std::size_t begin = b * batchSize;
        const std::size_t end = std::min(sampleCount, begin + batchSize);
        const std::size_t count = end - begin;
        for (std::size_t i = 0; i < count; ++i)
        {
            sampleOrder.push_back((random01() < uniformFraction) ? uniformSample() : prioritySample());
        }
    }

    return buildGpuBatchDataFromSampleOrder(data, vertexCount, batchSize, sampleOrder, requestedThreadCount);
}

// Prepares CPU-side static data for the D3D12 optimizer.
// This includes flattened samples, compact mini-batches, tiled influences, and regularization
// topology.
static GpuStaticCpuData prepareStaticCpuData(
    const TriangleMesh& referenceTopologyMesh,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embedded,
    const D3D12CageOptimizationOptions& gpuOptions)
{
    detail::validateTriangleMesh(referenceTopologyMesh);
    if (cageTopology.vertices.empty()) throw std::runtime_error("D3D12 optimizer requires at least one cage vertex.");

    std::vector<detail::OptimizerSample> cpuSamples = detail::flattenEmbeddedSurfaceSamples(embedded);
    if (cpuSamples.empty()) throw std::runtime_error("EmbeddedTetSurface contains no samples for D3D12 optimization.");
    if (gpuOptions.batchSize < 0) throw std::runtime_error("D3D12CageOptimizationOptions::batchSize must be non-negative. Use 0 for full batch.");

    // Keep a CPU-only sample -> tet map in the same order as
    // flattenEmbeddedSurfaceSamples(...). The optional high-error priority
    // sampler uses this map to aggregate reconstruction error per tetrahedron.
    std::vector<std::uint32_t> sampleTetIndices;
    sampleTetIndices.reserve(cpuSamples.size());
    for (const EmbeddedTetMesh& tetMesh : embedded.tetMeshes)
    {
        if (tetMesh.tetIndex < 0) throw std::runtime_error("EmbeddedTetSurface contains a negative tet index.");
        for (std::size_t i = 0; i < tetMesh.vertices.size(); ++i)
        {
            sampleTetIndices.push_back(static_cast<std::uint32_t>(tetMesh.tetIndex));
        }
    }
    if (sampleTetIndices.size() != cpuSamples.size())
    {
        throw std::runtime_error("EmbeddedTetSurface sample/tet mapping size mismatch during D3D12 preparation.");
    }

    GpuStaticCpuData data;
    data.sampleTetIndices = std::move(sampleTetIndices);
    data.referenceVertexCount = referenceTopologyMesh.positions.size();
    if (!cageTopology.sourceTriangleExcluded.empty())
    {
        const TriangleExclusionResult exclusion = resolveTriangleExclusion(
            referenceTopologyMesh,
            cageTopology.sourceTriangleExcluded);
        data.learningRateSourceVertexIndices =
            exclusion.activeSourceVertexOriginalIndices;
    }
    data.samples.reserve(cpuSamples.size());
    std::vector<std::vector<GpuInfluence>> influencesByVertex(cageTopology.vertices.size());

    for (std::size_t i = 0; i < cpuSamples.size(); ++i)
    {
        const detail::OptimizerSample& s = cpuSamples[i];
        GpuSample gs{};
        for (int k = 0; k < 4; ++k)
        {
            gs.cageVertex[k] = static_cast<std::uint32_t>(s.cageVertex[static_cast<std::size_t>(k)]);
            gs.tetBary[k] = static_cast<float>(s.bary[static_cast<std::size_t>(k)]);
        }
        gs.sourceTriangleIndex = static_cast<std::uint32_t>(s.sourceTriangleIndex);
        gs.sourceTriBary[0] = static_cast<float>(s.sourceTriangleBary[0]);
        gs.sourceTriBary[1] = static_cast<float>(s.sourceTriangleBary[1]);
        gs.sourceTriBary[2] = static_cast<float>(s.sourceTriangleBary[2]);
        gs.sourceTriBary[3] = 0.0f;
        data.samples.push_back(gs);
        appendFullInfluence(influencesByVertex, gs, static_cast<std::uint32_t>(i));
    }

    data.influenceRanges.resize(cageTopology.vertices.size());
    data.fullVertexTileRanges.resize(cageTopology.vertices.size());
    for (std::size_t v = 0; v < influencesByVertex.size(); ++v)
    {
        const std::uint32_t offset = static_cast<std::uint32_t>(data.influences.size());
        const std::uint32_t count = static_cast<std::uint32_t>(influencesByVertex[v].size());
        data.influenceRanges[v] = Uint2Gpu{ offset, count };
        data.influences.insert(data.influences.end(), influencesByVertex[v].begin(), influencesByVertex[v].end());
        data.fullVertexTileRanges[v] = appendInfluenceTilesForVertex(data.fullInfluenceTiles, offset, count, static_cast<std::uint32_t>(v));
    }

    for (std::size_t i = 0; i + 2u < referenceTopologyMesh.indices.size(); i += 3u)
    {
        data.targetTriangles.push_back(Uint4Gpu{
            static_cast<std::uint32_t>(referenceTopologyMesh.indices[i]),
            static_cast<std::uint32_t>(referenceTopologyMesh.indices[i + 1u]),
            static_cast<std::uint32_t>(referenceTopologyMesh.indices[i + 2u]), 0u });
    }

    const detail::OptimizerTopology topo = detail::makeOptimizerTopology(cageTopology);
    data.tets.reserve(topo.tets.size());
    for (const detail::Tet& tet : topo.tets) data.tets.push_back(Uint4Gpu{ tet.v[0], tet.v[1], tet.v[2], tet.v[3] });

    data.edges.reserve(topo.edges.size());
    std::vector<std::vector<Uint2Gpu>> edgeIncidentsByVertex(cageTopology.vertices.size());
    for (std::size_t e = 0; e < topo.edges.size(); ++e)
    {
        const std::uint32_t a = topo.edges[e].first;
        const std::uint32_t b = topo.edges[e].second;
        data.edges.push_back(Uint2Gpu{ a, b });
        edgeIncidentsByVertex[a].push_back(Uint2Gpu{ static_cast<std::uint32_t>(e), 0u });
        edgeIncidentsByVertex[b].push_back(Uint2Gpu{ static_cast<std::uint32_t>(e), 0u });
    }
    data.edgeRanges.resize(cageTopology.vertices.size());
    for (std::size_t v = 0; v < edgeIncidentsByVertex.size(); ++v)
    {
        data.edgeRanges[v] = Uint2Gpu{ static_cast<std::uint32_t>(data.edgeIncidents.size()), static_cast<std::uint32_t>(edgeIncidentsByVertex[v].size()) };
        data.edgeIncidents.insert(data.edgeIncidents.end(), edgeIncidentsByVertex[v].begin(), edgeIncidentsByVertex[v].end());
    }

    std::vector<std::vector<Uint2Gpu>> tetIncidentsByVertex(cageTopology.vertices.size());
    for (std::size_t ti = 0; ti < topo.tets.size(); ++ti)
    {
        const detail::Tet& tet = topo.tets[ti];
        for (std::uint32_t corner = 0; corner < 4u; ++corner)
        {
            tetIncidentsByVertex[tet.v[corner]].push_back(Uint2Gpu{ static_cast<std::uint32_t>(ti), corner });
        }
    }
    data.tetRanges.resize(cageTopology.vertices.size());
    for (std::size_t v = 0; v < tetIncidentsByVertex.size(); ++v)
    {
        data.tetRanges[v] = Uint2Gpu{ static_cast<std::uint32_t>(data.tetIncidents.size()), static_cast<std::uint32_t>(tetIncidentsByVertex[v].size()) };
        data.tetIncidents.insert(data.tetIncidents.end(), tetIncidentsByVertex[v].begin(), tetIncidentsByVertex[v].end());
    }

    const std::size_t sampleCount = data.samples.size();
    const std::size_t vertexCount = cageTopology.vertices.size();
    const bool useMiniBatch = gpuOptions.batchSize > 0 && static_cast<std::size_t>(gpuOptions.batchSize) < sampleCount;
    data.requestedBatchSize = useMiniBatch ? static_cast<std::uint32_t>(gpuOptions.batchSize) : 0u;

    if (useMiniBatch)
    {
        const std::size_t batchSize = static_cast<std::size_t>(gpuOptions.batchSize);
        const GpuBatchCpuData batches = buildUniformGpuBatchData(
            data,
            vertexCount,
            batchSize,
            gpuOptions.randomSeed,
            gpuOptions.cpuThreadCount);
        data.batchInfluences = batches.batchInfluences;
        data.batchInfluenceRanges = batches.batchInfluenceRanges;
        data.batchInfluenceTiles = batches.batchInfluenceTiles;
        data.batchVertexTileRanges = batches.batchVertexTileRanges;
        data.batchTileRanges = batches.batchTileRanges;
        data.batchSamples = batches.batchSamples;
        data.batchSampleRanges = batches.batchSampleRanges;
        data.batchSampleCounts = batches.batchSampleCounts;
    }
    else
    {
        data.batchSampleCounts.push_back(static_cast<std::uint32_t>(sampleCount));
        data.batchSamples.push_back(0u);
        data.batchSampleRanges.push_back(Uint2Gpu{ 0u, 0u });
        data.batchInfluences.push_back(GpuInfluence{ 0u, 0.0f, 0u, 0u });
        data.batchInfluenceRanges.resize(vertexCount, Uint2Gpu{ 0u, 0u });
        data.batchInfluenceTiles.push_back(GpuInfluenceTile{ 0u, 0u, 0u, 0u });
        data.batchVertexTileRanges.resize(vertexCount, Uint2Gpu{ 0u, 0u });
        data.batchTileRanges.push_back(Uint2Gpu{ 0u, 0u });
    }

    return data;
}

// Converts a keyframe position array to GPU float4 layout.
// The GPU backend uploads target mesh positions and cage vertices in this layout.
static std::vector<Float4Gpu> makeFloat4Positions(const std::vector<vec3f>& positions)
{
    std::vector<Float4Gpu> out;
    out.reserve(positions.size());
    for (const vec3f& p : positions) out.push_back(toFloat4(p));
    return out;
}

// Computes starting-cage edge lengths for GPU regularization.
// Each keyframe has its own starting cage, so these dynamic values are uploaded per keyframe.
static std::vector<float> makeRestEdgeLengths(const GpuStaticCpuData& staticData, const std::vector<vec3f>& startCage)
{
    std::vector<detail::Vec3> startInternal = detail::toVec3Vector(startCage);
    std::vector<float> out;
    out.reserve(staticData.edges.size());
    for (const Uint2Gpu& e : staticData.edges)
    {
        out.push_back(static_cast<float>(detail::norm(startInternal[e.x] - startInternal[e.y])));
    }
    return out;
}

// Computes starting-cage signed tet volumes for GPU regularization.
// The volume penalty compares current optimized tets against these per-keyframe rest volumes.
static std::vector<float> makeRestVolumes6(const GpuStaticCpuData& staticData, const std::vector<vec3f>& startCage)
{
    std::vector<detail::Vec3> startInternal = detail::toVec3Vector(startCage);
    std::vector<float> out;
    out.reserve(staticData.tets.size());
    for (const Uint4Gpu& t : staticData.tets)
    {
        out.push_back(static_cast<float>(detail::signedTetVolume6(startInternal[t.x], startInternal[t.y], startInternal[t.z], startInternal[t.w])));
    }
    return out;
}

// Maps and sums GPU loss blocks on the CPU.
// Only small scalar reduction buffers are read back for best-cage tracking.
static double sumLossReadback(ID3D12Resource* readback, std::uint32_t lossBlockCount)
{
    void* mapped = nullptr;
    throwIfFailed(readback->Map(0, nullptr, &mapped), "Map(loss readback)");
    const float* values = static_cast<const float*>(mapped);
    double sum = 0.0;
    for (std::uint32_t i = 0; i < lossBlockCount; ++i) sum += static_cast<double>(values[i]);
    readback->Unmap(0, nullptr);
    return sum;
}

// Reads a GPU cage buffer back into public vec3f vertices.
// The optimized best cage is copied to a readback buffer once at the end of each keyframe.
static std::vector<vec3f> readbackCageVertices(ID3D12Resource* readback, std::size_t vertexCount)
{
    void* mapped = nullptr;
    throwIfFailed(readback->Map(0, nullptr, &mapped), "Map(cage readback)");
    const Float4Gpu* values = static_cast<const Float4Gpu*>(mapped);
    std::vector<vec3f> out(vertexCount);
    for (std::size_t i = 0; i < vertexCount; ++i) out[i] = vec3f(values[i].x, values[i].y, values[i].z);
    readback->Unmap(0, nullptr);
    return out;
}

// Internal helper for optional dynamic high-error priority batches.
// Static uniform batches are stored in PreparedStaticGpuOptimizerData. Priority batches are rebuilt
// per keyframe or refresh interval, so they live in a small replaceable resource bundle.
static GpuBatchResources createGpuBatchResources(ID3D12Device* device, GpuBatchCpuData cpuData)
{
    GpuBatchResources out;
    out.cpu = std::move(cpuData);
    out.batchCount = static_cast<std::uint32_t>(out.cpu.batchSampleCounts.size());
    out.requestedBatchSize = out.cpu.requestedBatchSize;
    out.valid = out.batchCount > 0u;
    if (!out.valid)
    {
        return out;
    }
    out.batchInfluences = createDefaultBufferWithUpload(device, out.cpu.batchInfluences);
    out.batchInfluenceRanges = createDefaultBufferWithUpload(device, out.cpu.batchInfluenceRanges);
    out.batchInfluenceTiles = createDefaultBufferWithUpload(device, out.cpu.batchInfluenceTiles);
    out.batchVertexTileRanges = createDefaultBufferWithUpload(device, out.cpu.batchVertexTileRanges);
    out.batchTileRanges = createDefaultBufferWithUpload(device, out.cpu.batchTileRanges);
    out.batchSamples = createDefaultBufferWithUpload(device, out.cpu.batchSamples);
    out.batchSampleRanges = createDefaultBufferWithUpload(device, out.cpu.batchSampleRanges);
    return out;
}

// Internal D3D12 helper for replacing priority batch SRV buffers.
// The command list must be executed and waited before prior batch resources are discarded or new
// descriptors are used by optimizer dispatches.
static void uploadGpuBatchResources(ID3D12GraphicsCommandList* cl, GpuBatchResources& batch)
{
    if (!batch.valid) return;
    copyDefaultBufferFromUpload(cl, batch.batchInfluences, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, batch.batchInfluenceRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, batch.batchInfluenceTiles, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, batch.batchVertexTileRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, batch.batchTileRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, batch.batchSamples, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, batch.batchSampleRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
}

// Internal memory cleanup helper for dynamic priority batches.
// Resource lifetime is safe after the upload command list has completed.
static void releaseGpuBatchUploads(GpuBatchResources& batch)
{
    batch.batchInfluences.upload.Reset();
    batch.batchInfluenceRanges.upload.Reset();
    batch.batchInfluenceTiles.upload.Reset();
    batch.batchVertexTileRanges.upload.Reset();
    batch.batchTileRanges.upload.Reset();
    batch.batchSamples.upload.Reset();
    batch.batchSampleRanges.upload.Reset();
}

} // namespace detail_d3d12

// Prepares reusable D3D12 optimizer state: embedded samples, source topology, cage topology,
// full/mini-batch influence layouts, root signature, and compute PSOs. Reuse the result for every
// keyframe that shares the frame-0 embedded surface; execution objects remain caller-owned.
inline D3D12PreparedCageOptimizer prepareD3D12CageOptimizer(
    const D3D12CageOptimizerContext& d3d12Context,
    const TriangleMesh& referenceTopologyMesh,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embeddedSurface,
    const D3D12CageOptimizationOptions& gpuOptions = D3D12CageOptimizationOptions())
{
    using namespace detail_d3d12;
    if (!d3d12Context.device || !d3d12Context.commandQueue || !d3d12Context.commandAllocator || !d3d12Context.commandList)
    {
        throw std::runtime_error("prepareD3D12CageOptimizer requires a complete caller-owned D3D12CageOptimizerContext.");
    }

    D3D12PreparedCageOptimizer out;
    out.impl = std::make_shared<PreparedStaticGpuOptimizerData>();
    PreparedStaticGpuOptimizerData& prepared = *out.impl;
    prepared.cpu = prepareStaticCpuData(referenceTopologyMesh, cageTopology, embeddedSurface, gpuOptions);
    prepared.vertexCount = static_cast<std::uint32_t>(cageTopology.vertices.size());
    prepared.sampleCount = static_cast<std::uint32_t>(prepared.cpu.samples.size());
    prepared.edgeCount = static_cast<std::uint32_t>(prepared.cpu.edges.size());
    prepared.tetCount = static_cast<std::uint32_t>(prepared.cpu.tets.size());
    prepared.gpuBatchSize = prepared.cpu.requestedBatchSize;
    prepared.batchCount = static_cast<std::uint32_t>(prepared.cpu.batchSampleCounts.size());
    prepared.useMiniBatch = prepared.gpuBatchSize > 0u && prepared.batchCount > 1u;
    prepared.embeddedTriangleCount = embeddedSurface.triangleCount;

    CommandSession commands;
    commands.initialize(d3d12Context);
    ID3D12Device* device = d3d12Context.device;
    prepared.pipeline.initialize(device);

    prepared.samples = createDefaultBufferWithUpload(device, prepared.cpu.samples);
    prepared.targetTriangles = createDefaultBufferWithUpload(device, prepared.cpu.targetTriangles);
    prepared.influences = createDefaultBufferWithUpload(device, prepared.cpu.influences);
    prepared.influenceRanges = createDefaultBufferWithUpload(device, prepared.cpu.influenceRanges);
    prepared.fullInfluenceTiles = createDefaultBufferWithUpload(device, prepared.cpu.fullInfluenceTiles);
    prepared.fullVertexTileRanges = createDefaultBufferWithUpload(device, prepared.cpu.fullVertexTileRanges);
    prepared.batchInfluences = createDefaultBufferWithUpload(device, prepared.cpu.batchInfluences);
    prepared.batchInfluenceRanges = createDefaultBufferWithUpload(device, prepared.cpu.batchInfluenceRanges);
    prepared.batchInfluenceTiles = createDefaultBufferWithUpload(device, prepared.cpu.batchInfluenceTiles);
    prepared.batchVertexTileRanges = createDefaultBufferWithUpload(device, prepared.cpu.batchVertexTileRanges);
    prepared.batchTileRanges = createDefaultBufferWithUpload(device, prepared.cpu.batchTileRanges);
    prepared.batchSamples = createDefaultBufferWithUpload(device, prepared.cpu.batchSamples);
    prepared.batchSampleRanges = createDefaultBufferWithUpload(device, prepared.cpu.batchSampleRanges);
    prepared.tets = createDefaultBufferWithUpload(device, prepared.cpu.tets);
    prepared.edgeRanges = createDefaultBufferWithUpload(device, prepared.cpu.edgeRanges);
    prepared.edgeIncidents = createDefaultBufferWithUpload(device, prepared.cpu.edgeIncidents);
    prepared.edges = createDefaultBufferWithUpload(device, prepared.cpu.edges);
    prepared.tetRanges = createDefaultBufferWithUpload(device, prepared.cpu.tetRanges);
    prepared.tetIncidents = createDefaultBufferWithUpload(device, prepared.cpu.tetIncidents);

    ID3D12GraphicsCommandList* cl = commands.reset();
    copyDefaultBufferFromUpload(cl, prepared.samples, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.targetTriangles, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.influences, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.influenceRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.fullInfluenceTiles, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.fullVertexTileRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchInfluences, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchInfluenceRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchInfluenceTiles, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchVertexTileRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchTileRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchSamples, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.batchSampleRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.tets, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.edgeRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.edgeIncidents, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.edges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.tetRanges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    copyDefaultBufferFromUpload(cl, prepared.tetIncidents, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    commands.executeAndWait();

    prepared.samples.upload.Reset();
    prepared.targetTriangles.upload.Reset();
    prepared.influences.upload.Reset();
    prepared.influenceRanges.upload.Reset();
    prepared.fullInfluenceTiles.upload.Reset();
    prepared.fullVertexTileRanges.upload.Reset();
    prepared.batchInfluences.upload.Reset();
    prepared.batchInfluenceRanges.upload.Reset();
    prepared.batchInfluenceTiles.upload.Reset();
    prepared.batchVertexTileRanges.upload.Reset();
    prepared.batchTileRanges.upload.Reset();
    prepared.batchSamples.upload.Reset();
    prepared.batchSampleRanges.upload.Reset();
    prepared.tets.upload.Reset();
    prepared.edgeRanges.upload.Reset();
    prepared.edgeIncidents.upload.Reset();
    prepared.edges.upload.Reset();
    prepared.tetRanges.upload.Reset();
    prepared.tetIncidents.upload.Reset();

    out.vertexCount = prepared.vertexCount;
    out.sampleCount = prepared.sampleCount;
    out.batchCount = prepared.batchCount;
    out.gpuBatchSize = prepared.gpuBatchSize;
    return out;
}

// Refines one cage keyframe with a prepared D3D12 optimizer. Static topology, sample buffers, and
// PSOs are reused; this call uploads only keyframe-specific positions and regularization data.
inline OptimizedCageKeyframe optimizeCageForKeyframeD3D12(
    const D3D12CageOptimizerContext& d3d12Context,
    const D3D12PreparedCageOptimizer& preparedHandle,
    const TriangleMesh& targetKeyframeMesh,
    const std::vector<vec3f>& initialCageVertices,
    const CageOptimizationOptions& options,
    const D3D12CageOptimizationOptions& gpuOptions = D3D12CageOptimizationOptions())
{
    if (!preparedHandle.impl) throw std::runtime_error("optimizeCageForKeyframeD3D12 requires a prepared D3D12 optimizer object.");
    if (options.iterations < 0) throw std::runtime_error("CageOptimizationOptions::iterations must be non-negative.");
    if (options.learningRate < 0.0f || options.absoluteLearningRate < 0.0f) throw std::runtime_error("Cage optimizer learning rates must be non-negative.");
    if (options.beta1 < 0.0f || options.beta1 >= 1.0f || options.beta2 < 0.0f || options.beta2 >= 1.0f) throw std::runtime_error("CageOptimizationOptions beta values must be in [0, 1).");

    using namespace detail_d3d12;
    detail::validateTriangleMesh(targetKeyframeMesh);
    PreparedStaticGpuOptimizerData& prepared = *preparedHandle.impl;
    if (targetKeyframeMesh.positions.size() != prepared.cpu.referenceVertexCount) throw std::runtime_error("D3D12 optimizer target keyframe vertex count does not match the prepared topology mesh.");
    if (initialCageVertices.size() != prepared.vertexCount) throw std::runtime_error("D3D12 optimizer initial cage size does not match the prepared cage topology.");
    if (gpuOptions.batchSize != static_cast<int>(prepared.gpuBatchSize) && !(gpuOptions.batchSize >= static_cast<int>(prepared.sampleCount) && prepared.gpuBatchSize == 0u))
    {
        // The compact mini-batch ranges are part of the prepared static object.
        // Use prepareD3D12CageOptimizer again if a different GPU batch size is required.
        throw std::runtime_error("D3D12 optimizer GPU batch size differs from the prepared optimizer object.");
    }

    CommandSession commands;
    commands.initialize(d3d12Context);
    ID3D12Device* device = d3d12Context.device;

    detail::ObjMesh targetInternal = detail::toInternalMesh(targetKeyframeMesh);
    detail::ObjMesh activeScaleInternal;
    const detail::ObjMesh* learningRateScaleMesh = &targetInternal;
    if (!prepared.cpu.learningRateSourceVertexIndices.empty())
    {
        activeScaleInternal.vertices.reserve(
            prepared.cpu.learningRateSourceVertexIndices.size());
        for (int sourceVertexIndex : prepared.cpu.learningRateSourceVertexIndices)
        {
            if (sourceVertexIndex < 0 ||
                static_cast<std::size_t>(sourceVertexIndex) >= targetInternal.vertices.size())
            {
                throw std::runtime_error(
                    "D3D12 optimizer active learning-rate vertex mapping is outside the target keyframe domain.");
            }
            activeScaleInternal.vertices.push_back(
                targetInternal.vertices[static_cast<std::size_t>(sourceVertexIndex)]);
        }
        learningRateScaleMesh = &activeScaleInternal;
    }
    double learningRateScale = 1.0;
    const double lrDouble = detail::effectiveOptimizationLearningRate(
        *learningRateScaleMesh,
        options,
        &learningRateScale);
    const float lr = static_cast<float>(lrDouble);

    const std::uint32_t vertexCount = prepared.vertexCount;
    const std::uint32_t sampleCount = prepared.sampleCount;
    const std::uint32_t edgeCount = prepared.edgeCount;
    const std::uint32_t tetCount = prepared.tetCount;
    const std::uint32_t lossBlockCount = std::max<std::uint32_t>(1u, (sampleCount + 255u) / 256u);
    const bool useGpuMiniBatch = prepared.useMiniBatch;
    const bool usePriorityGpuMiniBatch = useGpuMiniBatch && gpuOptions.prioritizeHighErrorTets;
    const int lossCheckInterval = gpuOptions.bestCageCheckInterval > 0 ? gpuOptions.bestCageCheckInterval : std::max(1, options.bestCageCheckInterval);
    const int priorityRefreshInterval = (usePriorityGpuMiniBatch && gpuOptions.priorityRefreshInterval > 0) ? gpuOptions.priorityRefreshInterval : 0;
    int iterationChunkSize = std::max(1, lossCheckInterval);
    if (priorityRefreshInterval > 0)
    {
        iterationChunkSize = std::max(1, std::min(iterationChunkSize, priorityRefreshInterval));
    }

    std::vector<Float4Gpu> targetPositionsCpu = makeFloat4Positions(targetKeyframeMesh.positions);
    std::vector<Float4Gpu> startCageCpu = makeFloat4Positions(initialCageVertices);
    std::vector<float> restEdgeLengthsCpu = makeRestEdgeLengths(prepared.cpu, initialCageVertices);
    std::vector<float> restVolumesCpu = makeRestVolumes6(prepared.cpu, initialCageVertices);

    DefaultUploadBuffer targetPositions = createDefaultBufferWithUpload(device, targetPositionsCpu);
    DefaultUploadBuffer startCage = createDefaultBufferWithUpload(device, startCageCpu);
    DefaultUploadBuffer restEdgeLengths = createDefaultBufferWithUpload(device, restEdgeLengthsCpu);
    DefaultUploadBuffer restVolumes = createDefaultBufferWithUpload(device, restVolumesCpu);

    const std::uint64_t cageBytes = static_cast<std::uint64_t>(startCageCpu.size() * sizeof(Float4Gpu));

    // Optional priority batching is keyframe-specific because the priority scores
    // depend on the current target mesh and the current cage. Build an initial
    // prioritized batch set from the binding cage before allocating descriptors.
    // Later refreshes can replace this resource bundle after reading back the
    // current cage at a coarse interval. Uniform prepared batches remain cached
    // in the reusable prepared object.
    GpuBatchResources priorityBatchResources;
    if (usePriorityGpuMiniBatch)
    {
        GpuBatchCpuData priorityCpu = buildPriorityGpuBatchData(
            prepared.cpu,
            vertexCount,
            std::max<std::size_t>(1u, prepared.gpuBatchSize),
            targetKeyframeMesh,
            initialCageVertices,
            gpuOptions,
            gpuOptions.randomSeed != 0u ? gpuOptions.randomSeed : options.randomSeed,
            gpuOptions.cpuThreadCount != 0 ? gpuOptions.cpuThreadCount : options.threadCount);
        priorityBatchResources = createGpuBatchResources(device, std::move(priorityCpu));
    }

    const std::uint32_t dynamicBatchTileCapacity = usePriorityGpuMiniBatch
        ? static_cast<std::uint32_t>(std::max<std::size_t>(priorityBatchResources.cpu.batchInfluenceTiles.size(), static_cast<std::size_t>(prepared.gpuBatchSize) * 4u + vertexCount))
        : static_cast<std::uint32_t>(prepared.cpu.batchInfluenceTiles.size());
    const std::uint32_t partialGradientCount = std::max<std::uint32_t>(1u, std::max(
        static_cast<std::uint32_t>(prepared.cpu.fullInfluenceTiles.size()),
        dynamicBatchTileCapacity));
    ComPtr<ID3D12Resource> current = createBuffer(device, cageBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> gradient = createBuffer(device, cageBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> adamM = createBuffer(device, cageBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> adamV = createBuffer(device, cageBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> best = createBuffer(device, cageBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> lossBlocks = createBuffer(device, static_cast<std::uint64_t>(lossBlockCount * sizeof(float)), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> sampleResiduals = createBuffer(device, static_cast<std::uint64_t>(sampleCount * sizeof(Float4Gpu)), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> partialGradients = createBuffer(device, static_cast<std::uint64_t>(partialGradientCount * sizeof(Float4Gpu)), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    ComPtr<ID3D12Resource> lossReadback = createBuffer(device, static_cast<std::uint64_t>(lossBlockCount * sizeof(float)), D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
    ComPtr<ID3D12Resource> cageReadback = createBuffer(device, cageBytes, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);

    D3D12_DESCRIPTOR_HEAP_DESC heapDesc{};
    heapDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
    heapDesc.NumDescriptors = 31;
    heapDesc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
    ComPtr<ID3D12DescriptorHeap> heap;
    throwIfFailed(device->CreateDescriptorHeap(&heapDesc, IID_PPV_ARGS(&heap)), "CreateDescriptorHeap");
    const UINT descriptorSize = device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
    auto cpuHandle = [&](UINT index)
    {
        D3D12_CPU_DESCRIPTOR_HANDLE h = heap->GetCPUDescriptorHandleForHeapStart();
        h.ptr += static_cast<SIZE_T>(index) * descriptorSize;
        return h;
    };

    createStructuredSrv(device, prepared.samples.resource.Get(), sampleCount, sizeof(GpuSample), cpuHandle(0));
    createStructuredSrv(device, prepared.targetTriangles.resource.Get(), static_cast<std::uint32_t>(prepared.cpu.targetTriangles.size()), sizeof(Uint4Gpu), cpuHandle(1));
    createStructuredSrv(device, targetPositions.resource.Get(), static_cast<std::uint32_t>(targetPositionsCpu.size()), sizeof(Float4Gpu), cpuHandle(2));
    createStructuredSrv(device, prepared.influences.resource.Get(), static_cast<std::uint32_t>(prepared.cpu.influences.size()), sizeof(GpuInfluence), cpuHandle(3));
    createStructuredSrv(device, prepared.influenceRanges.resource.Get(), vertexCount, sizeof(Uint2Gpu), cpuHandle(4));
    createStructuredSrv(device, prepared.tets.resource.Get(), tetCount, sizeof(Uint4Gpu), cpuHandle(5));
    createStructuredSrv(device, prepared.edgeRanges.resource.Get(), vertexCount, sizeof(Uint2Gpu), cpuHandle(6));
    createStructuredSrv(device, prepared.edgeIncidents.resource.Get(), static_cast<std::uint32_t>(prepared.cpu.edgeIncidents.size()), sizeof(Uint2Gpu), cpuHandle(7));
    createStructuredSrv(device, prepared.edges.resource.Get(), edgeCount, sizeof(Uint2Gpu), cpuHandle(8));
    createStructuredSrv(device, restEdgeLengths.resource.Get(), edgeCount, sizeof(float), cpuHandle(9));
    createStructuredSrv(device, prepared.tetRanges.resource.Get(), vertexCount, sizeof(Uint2Gpu), cpuHandle(10));
    createStructuredSrv(device, prepared.tetIncidents.resource.Get(), static_cast<std::uint32_t>(prepared.cpu.tetIncidents.size()), sizeof(Uint2Gpu), cpuHandle(11));
    createStructuredSrv(device, restVolumes.resource.Get(), tetCount, sizeof(float), cpuHandle(12));
    createStructuredSrv(device, startCage.resource.Get(), vertexCount, sizeof(Float4Gpu), cpuHandle(13));
    auto activeBatchCpu = [&]() -> const GpuBatchCpuData*
    {
        return usePriorityGpuMiniBatch ? &priorityBatchResources.cpu : nullptr;
    };
    auto batchInfluencesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchInfluences.resource.Get() : prepared.batchInfluences.resource.Get();
    };
    auto batchInfluenceRangesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchInfluenceRanges.resource.Get() : prepared.batchInfluenceRanges.resource.Get();
    };
    auto batchSamplesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchSamples.resource.Get() : prepared.batchSamples.resource.Get();
    };
    auto batchSampleRangesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchSampleRanges.resource.Get() : prepared.batchSampleRanges.resource.Get();
    };
    auto batchInfluenceTilesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchInfluenceTiles.resource.Get() : prepared.batchInfluenceTiles.resource.Get();
    };
    auto batchVertexTileRangesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchVertexTileRanges.resource.Get() : prepared.batchVertexTileRanges.resource.Get();
    };
    auto batchTileRangesResource = [&]() -> ID3D12Resource*
    {
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchTileRanges.resource.Get() : prepared.batchTileRanges.resource.Get();
    };
    auto createOrUpdateBatchSrvs = [&]()
    {
        const GpuBatchCpuData* dyn = activeBatchCpu();
        createStructuredSrv(device, batchInfluencesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchInfluences.size()) : static_cast<std::uint32_t>(prepared.cpu.batchInfluences.size()), sizeof(GpuInfluence), cpuHandle(14));
        createStructuredSrv(device, batchInfluenceRangesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchInfluenceRanges.size()) : static_cast<std::uint32_t>(prepared.cpu.batchInfluenceRanges.size()), sizeof(Uint2Gpu), cpuHandle(15));
        createStructuredSrv(device, batchSamplesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchSamples.size()) : static_cast<std::uint32_t>(prepared.cpu.batchSamples.size()), sizeof(std::uint32_t), cpuHandle(16));
        createStructuredSrv(device, batchSampleRangesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchSampleRanges.size()) : static_cast<std::uint32_t>(prepared.cpu.batchSampleRanges.size()), sizeof(Uint2Gpu), cpuHandle(17));
        createStructuredSrv(device, batchInfluenceTilesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchInfluenceTiles.size()) : static_cast<std::uint32_t>(prepared.cpu.batchInfluenceTiles.size()), sizeof(GpuInfluenceTile), cpuHandle(20));
        createStructuredSrv(device, batchVertexTileRangesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchVertexTileRanges.size()) : static_cast<std::uint32_t>(prepared.cpu.batchVertexTileRanges.size()), sizeof(Uint2Gpu), cpuHandle(21));
        createStructuredSrv(device, batchTileRangesResource(), dyn ? static_cast<std::uint32_t>(dyn->batchTileRanges.size()) : static_cast<std::uint32_t>(prepared.cpu.batchTileRanges.size()), sizeof(Uint2Gpu), cpuHandle(22));
    };
    createOrUpdateBatchSrvs();
    createStructuredSrv(device, prepared.fullInfluenceTiles.resource.Get(), static_cast<std::uint32_t>(prepared.cpu.fullInfluenceTiles.size()), sizeof(GpuInfluenceTile), cpuHandle(18));
    createStructuredSrv(device, prepared.fullVertexTileRanges.resource.Get(), static_cast<std::uint32_t>(prepared.cpu.fullVertexTileRanges.size()), sizeof(Uint2Gpu), cpuHandle(19));

    createStructuredUav(device, current.Get(), vertexCount, sizeof(Float4Gpu), cpuHandle(23));
    createStructuredUav(device, gradient.Get(), vertexCount, sizeof(Float4Gpu), cpuHandle(24));
    createStructuredUav(device, adamM.Get(), vertexCount, sizeof(Float4Gpu), cpuHandle(25));
    createStructuredUav(device, adamV.Get(), vertexCount, sizeof(Float4Gpu), cpuHandle(26));
    createStructuredUav(device, best.Get(), vertexCount, sizeof(Float4Gpu), cpuHandle(27));
    createStructuredUav(device, lossBlocks.Get(), lossBlockCount, sizeof(float), cpuHandle(28));
    createStructuredUav(device, sampleResiduals.Get(), sampleCount, sizeof(Float4Gpu), cpuHandle(29));
    createStructuredUav(device, partialGradients.Get(), partialGradientCount, sizeof(Float4Gpu), cpuHandle(30));

    D3D12_GPU_DESCRIPTOR_HANDLE srvTable = heap->GetGPUDescriptorHandleForHeapStart();
    D3D12_GPU_DESCRIPTOR_HANDLE uavTable = heap->GetGPUDescriptorHandleForHeapStart();
    uavTable.ptr += static_cast<UINT64>(23u) * descriptorSize;

    auto activeBatchCount = [&]() -> std::uint32_t
    {
        if (!useGpuMiniBatch) return 0u;
        return usePriorityGpuMiniBatch ? priorityBatchResources.batchCount : prepared.batchCount;
    };
    auto batchIndexForIteration = [&](std::uint32_t iteration) -> std::uint32_t
    {
        const std::uint32_t n = activeBatchCount();
        if (!useGpuMiniBatch || n == 0u) return 0u;
        return (iteration == 0u ? 0u : (iteration - 1u) % n);
    };
    auto activeCountForIteration = [&](std::uint32_t iteration) -> std::uint32_t
    {
        if (!useGpuMiniBatch) return sampleCount;
        const std::uint32_t b = batchIndexForIteration(iteration);
        return usePriorityGpuMiniBatch ? priorityBatchResources.cpu.batchSampleCounts[b] : prepared.cpu.batchSampleCounts[b];
    };
    auto tileCountForIteration = [&](std::uint32_t iteration) -> std::uint32_t
    {
        if (!useGpuMiniBatch) return static_cast<std::uint32_t>(prepared.cpu.fullInfluenceTiles.size());
        const std::uint32_t b = batchIndexForIteration(iteration);
        return usePriorityGpuMiniBatch ? priorityBatchResources.cpu.batchTileRanges[b].y : prepared.cpu.batchTileRanges[b].y;
    };
    auto makeConstants = [&](std::uint32_t iteration) -> GpuConstants
    {
        GpuConstants c{};
        c.vertexCount = vertexCount;
        c.sampleCount = sampleCount;
        c.edgeCount = edgeCount;
        c.tetCount = tetCount;
        c.optimizerType = static_cast<std::uint32_t>(options.optimizer == CageOptimizerType::AdamW ? 0u : (options.optimizer == CageOptimizerType::Adam ? 1u : 2u));
        c.iteration = iteration;
        c.lossBlockCount = lossBlockCount;
        c.activeSampleCount = activeCountForIteration(iteration);
        c.useMiniBatch = useGpuMiniBatch ? 1u : 0u;
        c.batchIndex = batchIndexForIteration(iteration);
        c.batchCount = activeBatchCount();
        c.dataWeight = options.dataWeight;
        c.anchorWeight = options.anchorWeight;
        c.edgeWeight = options.edgeLengthWeight;
        c.volumeWeight = options.volumeWeight;
        c.laplacianWeight = options.laplacianWeight;
        c.learningRate = lr;
        c.beta1 = options.beta1;
        c.beta2 = options.beta2;
        c.epsilon = options.epsilon;
        c.weightDecay = options.weightDecay;
        c.oneMinusBeta1Pow = 1.0f - std::pow(options.beta1, static_cast<float>(std::max<std::uint32_t>(1u, iteration)));
        c.oneMinusBeta2Pow = 1.0f - std::pow(options.beta2, static_cast<float>(std::max<std::uint32_t>(1u, iteration)));
        return c;
    };
    auto setConstants = [&](ID3D12GraphicsCommandList* cl, std::uint32_t iteration)
    {
        const GpuConstants c = makeConstants(iteration);
        cl->SetComputeRoot32BitConstants(0, static_cast<UINT>(sizeof(GpuConstants) / sizeof(std::uint32_t)), &c, 0);
    };
    auto bindCommon = [&](ID3D12GraphicsCommandList* cl)
    {
        ID3D12DescriptorHeap* heaps[] = { heap.Get() };
        cl->SetDescriptorHeaps(1, heaps);
        cl->SetComputeRootSignature(prepared.pipeline.rootSignature.Get());
        cl->SetComputeRootDescriptorTable(1, srvTable);
        cl->SetComputeRootDescriptorTable(2, uavTable);
    };
    auto dispatchVertex = [](ID3D12GraphicsCommandList* cl, std::uint32_t count)
    {
        cl->Dispatch((count + 127u) / 128u, 1u, 1u);
    };

    {
        ID3D12GraphicsCommandList* cl = commands.reset();
        copyDefaultBufferFromUpload(cl, targetPositions, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        copyDefaultBufferFromUpload(cl, startCage, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        copyDefaultBufferFromUpload(cl, restEdgeLengths, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        copyDefaultBufferFromUpload(cl, restVolumes, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        if (usePriorityGpuMiniBatch)
        {
            uploadGpuBatchResources(cl, priorityBatchResources);
        }
        cl->CopyBufferRegion(current.Get(), 0, startCage.upload.Get(), 0, cageBytes);
        cl->CopyBufferRegion(best.Get(), 0, startCage.upload.Get(), 0, cageBytes);
        transitionBarrier(cl, current.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        transitionBarrier(cl, best.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        bindCommon(cl);
        setConstants(cl, 1u);
        cl->SetPipelineState(prepared.pipeline.clearPso.Get());
        dispatchVertex(cl, vertexCount);
        uavBarrier(cl);
        commands.executeAndWait();
        targetPositions.upload.Reset();
        startCage.upload.Reset();
        restEdgeLengths.upload.Reset();
        restVolumes.upload.Reset();
        if (usePriorityGpuMiniBatch)
        {
            releaseGpuBatchUploads(priorityBatchResources);
        }
    }

    auto evaluateGpuDataLoss = [&](std::uint32_t iteration) -> double
    {
        ID3D12GraphicsCommandList* cl = commands.reset();
        bindCommon(cl);
        setConstants(cl, std::max<std::uint32_t>(1u, iteration));
        cl->SetPipelineState(prepared.pipeline.lossPso.Get());
        cl->Dispatch(lossBlockCount, 1u, 1u);
        uavBarrier(cl);
        transitionBarrier(cl, lossBlocks.Get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyBufferRegion(lossReadback.Get(), 0, lossBlocks.Get(), 0, static_cast<UINT64>(lossBlockCount * sizeof(float)));
        transitionBarrier(cl, lossBlocks.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        commands.executeAndWait();
        return sumLossReadback(lossReadback.Get(), lossBlockCount);
    };

    auto copyCurrentToBest = [&](std::uint32_t iteration)
    {
        ID3D12GraphicsCommandList* cl = commands.reset();
        bindCommon(cl);
        setConstants(cl, std::max<std::uint32_t>(1u, iteration));
        cl->SetPipelineState(prepared.pipeline.copyBestPso.Get());
        dispatchVertex(cl, vertexCount);
        uavBarrier(cl);
        commands.executeAndWait();
    };

    auto readCurrentCageForPriorityRefresh = [&]() -> std::vector<vec3f>
    {
        ID3D12GraphicsCommandList* cl = commands.reset();
        transitionBarrier(cl, current.Get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyBufferRegion(cageReadback.Get(), 0, current.Get(), 0, cageBytes);
        transitionBarrier(cl, current.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        commands.executeAndWait();
        return readbackCageVertices(cageReadback.Get(), prepared.vertexCount);
    };

    auto refreshPriorityMiniBatches = [&](std::uint32_t iteration)
    {
        if (!usePriorityGpuMiniBatch) return;
        const std::vector<vec3f> currentCpu = readCurrentCageForPriorityRefresh();
        GpuBatchCpuData priorityCpu = buildPriorityGpuBatchData(
            prepared.cpu,
            vertexCount,
            std::max<std::size_t>(1u, prepared.gpuBatchSize),
            targetKeyframeMesh,
            currentCpu,
            gpuOptions,
            (gpuOptions.randomSeed != 0u ? gpuOptions.randomSeed : options.randomSeed) ^ (iteration * 747796405u + 2891336453u),
            gpuOptions.cpuThreadCount != 0 ? gpuOptions.cpuThreadCount : options.threadCount);
        GpuBatchResources newResources = createGpuBatchResources(device, std::move(priorityCpu));

        ID3D12GraphicsCommandList* cl = commands.reset();
        uploadGpuBatchResources(cl, newResources);
        commands.executeAndWait();
        releaseGpuBatchUploads(newResources);

        priorityBatchResources = std::move(newResources);
        createOrUpdateBatchSrvs();
    };

    OptimizedCageKeyframe result;
    result.stats.sampleCount = sampleCount;
    result.stats.embeddedTriangleCount = prepared.embeddedTriangleCount;
    result.stats.learningRateScale = static_cast<float>(learningRateScale);
    result.stats.effectiveLearningRate = lr;
    result.stats.usedAbsoluteLearningRate = options.useAbsoluteLearningRate;
    result.stats.targetPointEvaluations = 0;

    const double initialDataLoss = evaluateGpuDataLoss(1u);
    result.stats.initialDataLoss = static_cast<float>(initialDataLoss);
    result.stats.initialTotalLoss = static_cast<float>(initialDataLoss);
    double bestLoss = initialDataLoss;
    int bestIteration = 0;

    for (int chunkStart = 1; chunkStart <= options.iterations; chunkStart += iterationChunkSize)
    {
        const int chunkEnd = std::min(options.iterations, chunkStart + iterationChunkSize - 1);
        ID3D12GraphicsCommandList* cl = commands.reset();
        bindCommon(cl);
        for (int iter = chunkStart; iter <= chunkEnd; ++iter)
        {
            const std::uint32_t iter32 = static_cast<std::uint32_t>(iter);
            setConstants(cl, iter32);

            const std::uint32_t activeSamples = activeCountForIteration(iter32);
            if (activeSamples > 0u)
            {
                cl->SetPipelineState(prepared.pipeline.sampleResidualPso.Get());
                cl->Dispatch((activeSamples + 255u) / 256u, 1u, 1u);
                uavBarrier(cl);
            }

            const std::uint32_t activeTiles = tileCountForIteration(iter32);
            if (activeTiles > 0u)
            {
                cl->SetPipelineState(prepared.pipeline.influenceTileGradientPso.Get());
                cl->Dispatch(activeTiles, 1u, 1u);
                uavBarrier(cl);
            }

            cl->SetPipelineState(prepared.pipeline.reduceGradientPso.Get());
            dispatchVertex(cl, vertexCount);
            uavBarrier(cl);

            cl->SetPipelineState(prepared.pipeline.updatePso.Get());
            dispatchVertex(cl, vertexCount);
            uavBarrier(cl);
            result.stats.targetPointEvaluations += activeSamples;
        }
        commands.executeAndWait();
        result.stats.iterationsRun = chunkEnd;

        if (options.keepBestCage && (chunkEnd == options.iterations || (chunkEnd % lossCheckInterval) == 0))
        {
            const double loss = evaluateGpuDataLoss(static_cast<std::uint32_t>(chunkEnd));
            result.stats.targetPointEvaluations += sampleCount;
            if (loss <= bestLoss)
            {
                bestLoss = loss;
                bestIteration = chunkEnd;
                copyCurrentToBest(static_cast<std::uint32_t>(chunkEnd));
            }
        }

        if (priorityRefreshInterval > 0 && chunkEnd < options.iterations && (chunkEnd % priorityRefreshInterval) == 0)
        {
            // Optional high-error-tet priority refresh. This reads back the current
            // cage, recomputes per-tet reconstruction-error scores on the CPU,
            // uploads a new compact prioritized batch set, and updates the SRV
            // descriptors. It is off by default because it adds synchronization;
            // when enabled it can steer later stochastic iterations toward tets
            // that currently dominate the reconstruction error.
            refreshPriorityMiniBatches(static_cast<std::uint32_t>(chunkEnd));
        }
    }

    if (!options.keepBestCage)
    {
        bestIteration = options.iterations;
        bestLoss = evaluateGpuDataLoss(static_cast<std::uint32_t>(std::max(1, options.iterations)));
        copyCurrentToBest(static_cast<std::uint32_t>(std::max(1, options.iterations)));
    }

    {
        ID3D12GraphicsCommandList* cl = commands.reset();
        transitionBarrier(cl, best.Get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_COPY_SOURCE);
        cl->CopyBufferRegion(cageReadback.Get(), 0, best.Get(), 0, cageBytes);
        transitionBarrier(cl, best.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        commands.executeAndWait();
    }

    result.vertices = readbackCageVertices(cageReadback.Get(), prepared.vertexCount);
    result.stats.bestDataLoss = static_cast<float>(bestLoss);
    result.stats.bestTotalLoss = static_cast<float>(bestLoss);
    result.stats.bestIteration = bestIteration;
    result.stats.finalDataLoss = static_cast<float>(bestLoss);
    result.stats.finalTotalLoss = static_cast<float>(bestLoss);

    if (gpuOptions.validateFinalLossOnCpu)
    {
        // Optional validation path. It is intentionally opt-in because it walks
        // all embedded samples and regularizer topology on the CPU after the GPU
        // has already produced the optimized cage. This makes the reported total
        // loss comparable to the CPU optimizer, but it should be disabled for
        // performance timing runs.
        std::vector<detail::Vec3> finalCurrent = detail::toVec3Vector(result.vertices);
        std::vector<detail::Vec3> finalStart = detail::toVec3Vector(initialCageVertices);
        double cpuDataLoss = 0.0;
        for (const GpuSample& s : prepared.cpu.samples)
        {
            const detail::Vec3 p =
                finalCurrent[s.cageVertex[0]] * static_cast<double>(s.tetBary[0]) +
                finalCurrent[s.cageVertex[1]] * static_cast<double>(s.tetBary[1]) +
                finalCurrent[s.cageVertex[2]] * static_cast<double>(s.tetBary[2]) +
                finalCurrent[s.cageVertex[3]] * static_cast<double>(s.tetBary[3]);
            const Uint4Gpu tri = prepared.cpu.targetTriangles[s.sourceTriangleIndex];
            const detail::Vec3 q =
                targetInternal.vertices[tri.x] * static_cast<double>(s.sourceTriBary[0]) +
                targetInternal.vertices[tri.y] * static_cast<double>(s.sourceTriBary[1]) +
                targetInternal.vertices[tri.z] * static_cast<double>(s.sourceTriBary[2]);
            cpuDataLoss += options.dataWeight * detail::norm2(p - q) / static_cast<double>(std::max<std::uint32_t>(1u, sampleCount));
        }

        detail::OptimizerTopology cpuTopo;
        cpuTopo.edges.reserve(prepared.cpu.edges.size());
        for (const Uint2Gpu& e : prepared.cpu.edges) cpuTopo.edges.emplace_back(e.x, e.y);
        cpuTopo.tets.reserve(prepared.cpu.tets.size());
        for (const Uint4Gpu& t : prepared.cpu.tets)
        {
            detail::Tet tet{};
            tet.v[0] = t.x; tet.v[1] = t.y; tet.v[2] = t.z; tet.v[3] = t.w;
            cpuTopo.tets.push_back(tet);
        }
        // Use distinct names for the CPU-validation copies so builds with warning level 4 do not
        // report C4456 shadowing against the D3D12 buffer objects created earlier in this function.
        std::vector<double> restEdgeLengthsForCpuValidation;
        restEdgeLengthsForCpuValidation.reserve(restEdgeLengthsCpu.size());
        for (float v : restEdgeLengthsCpu) restEdgeLengthsForCpuValidation.push_back(static_cast<double>(v));
        std::vector<double> restVolumes6ForCpuValidation;
        restVolumes6ForCpuValidation.reserve(restVolumesCpu.size());
        for (float v : restVolumesCpu) restVolumes6ForCpuValidation.push_back(static_cast<double>(v));
        const double cpuTotalLoss = cpuDataLoss + detail::addRegularizationLossAndGradient(
            finalCurrent, finalStart, cpuTopo, restEdgeLengthsForCpuValidation, restVolumes6ForCpuValidation, options, nullptr);
        result.stats.bestDataLoss = static_cast<float>(cpuDataLoss);
        result.stats.bestTotalLoss = static_cast<float>(cpuTotalLoss);
        result.stats.finalDataLoss = static_cast<float>(cpuDataLoss);
        result.stats.finalTotalLoss = static_cast<float>(cpuTotalLoss);
    }

    return result;
}

// Convenience D3D12 overload that prepares static GPU data and optimizes one keyframe. Reuse a
// D3D12PreparedCageOptimizer when processing several keyframes.
inline OptimizedCageKeyframe optimizeCageForKeyframeD3D12(
    const D3D12CageOptimizerContext& d3d12Context,
    const TriangleMesh& targetKeyframeMesh,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& initialCageVertices,
    const CageOptimizationOptions& options,
    const D3D12CageOptimizationOptions& gpuOptions = D3D12CageOptimizationOptions())
{
    D3D12PreparedCageOptimizer prepared = prepareD3D12CageOptimizer(d3d12Context, targetKeyframeMesh, cageTopology, embeddedSurface, gpuOptions);
    return optimizeCageForKeyframeD3D12(d3d12Context, prepared, targetKeyframeMesh, initialCageVertices, options, gpuOptions);
}

// Refines one binding-mode cage keyframe with the D3D12 compute optimizer.
// The target surface correspondence comes from embedded source-triangle barycentrics, not
// closest-point search.
inline OptimizedCageKeyframe optimizeCageForKeyframeD3D12(
    const D3D12CageOptimizerContext& d3d12Context,
    const std::vector<vec3f>& targetPositions,
    const std::vector<int>& targetTriangleIndices,
    const std::vector<VertexAttribute>& targetAttributes,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& initialCageVertices,
    const CageOptimizationOptions& options,
    const D3D12CageOptimizationOptions& gpuOptions = D3D12CageOptimizationOptions())
{
    TriangleMesh mesh;
    mesh.positions = targetPositions;
    mesh.indices = targetTriangleIndices;
    mesh.attributes = targetAttributes;
    return optimizeCageForKeyframeD3D12(d3d12Context, mesh, cageTopology, embeddedSurface, initialCageVertices, options, gpuOptions);
}


} // namespace TetCageAPI
#endif
#if defined(TETCAGEAPI_ENABLE_SKINNED)
namespace TetCageAPI { namespace skinned {

// =============================================================================
// Skinned D3D12 weight-optimization and reconstruction-error kernels
// =============================================================================
// Optional D3D12 GPU-assist layer
// This section is deliberately isolated behind D3D12_GPU_SUPPORT so the normal
// header-only CPU API remains portable and does not require Windows or Direct3D
// headers.  The D3D12 path is intentionally a hybrid accelerator, not a second
// independent builder implementation.  The restrictions are the same ones used
// by the CPU-facing API contract:
//
//   * sourceBoneInfluenceCount is fixed for every source vertex;
//   * source and final cage influences have independent fixed strides;
//     sourceInfluenceCount and tetInfluenceCount describe their GPU buffers;
//   * adaptive tet refinement, all topology mutation, and vertex compaction are
//     CPU-owned;
//   * mini-mesh clipping remains CPU-owned and fp64, because the clipping stage
//     carries attributes and benefits from double-precision half-space tests;
//   * D3D12 is used only for dense numeric passes where many independent
//     vertices, triangles, frames, or reconstruction samples can run in parallel.
//
// The helper layer exposes two kinds of entry points:
//
//   1. Packing helpers such as makeD3D12GpuVec3Buffer() and
//      makeD3D12GpuOptimizationSamples().  These convert existing API arrays
//      into fixed-stride GPU structs.
//
//   2. Command-recording helpers such as recordD3D12ReconstructionErrorCommands()
//      and the Adam optimizer dispatch helpers. These bind root
//      descriptors, constants, and PSOs, then dispatch compute kernels.
//
// The API header provides buffer creation/upload/readback helpers as a
// convenience, but a host application still owns the D3D12 device, command
// queue, command-list submission, fence synchronization, and high-level lifetime
// policy. Packing, command-recording, and readback helpers are provided so
// callers can integrate the kernels without transferring device ownership.

struct D3D12BufferRef
{
    ID3D12Resource* resource = nullptr;
    UINT64 byteOffset = 0;

    // Returns a GPU virtual address while tolerating null D3D12 resources. D3D12 dispatch
    // descriptors use this for optional buffers and validation-friendly binding code.
    D3D12_GPU_VIRTUAL_ADDRESS gpuAddress() const
    {
        return resource ? resource->GetGPUVirtualAddress() + byteOffset : 0;
    }
};

// Packed fp32 vector layout used by D3D12 compute kernels. The CPU path converts internal fp64
// geometry into this layout only when dense GPU-assist workloads are requested.
struct D3D12GpuVec3
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Packed GPU record for one clipped optimizer/reconstruction sample. It contains rest position,
// area weight, barycentric coordinates, tet vertex IDs, and fixed-count source bone influences.
struct D3D12GpuOptimizationSample
{
    float restPosition[3]{};
    float sampleWeight = 0.0f;
    float bary[4]{};
    std::uint32_t tetVertex[4]{};

    // The optimizer GPU path accumulates gradients per tet corner first and
    // then reduces those corner gradients into shared tet vertices.  That
    // requires knowing which final tetrahedron produced each sample.  The
    // reconstruction-error kernels ignore this field.
    std::uint32_t tetIndex = 0;
    std::uint32_t pad0 = 0;
    std::uint32_t pad1 = 0;
    std::uint32_t pad2 = 0;
};

// GPU matrix layout matching mat4f's column-major storage.  HLSL treats these
// as four float4 columns and applies c0*x + c1*y + c2*z + c3.
struct D3D12GpuMat4
{
    float c0[4]{};
    float c1[4]{};
    float c2[4]{};
    float c3[4]{};
};

// Packed dual quaternion used by D3D12 DQS optimizer/reconstruction kernels. real and dual store
// (w,x,y,z); scale.x is the positive uniform factor (1 for rigid DQS).
// The CPU derives these from frame-major bone matrices. Rebuild host upload
// code for this 48-byte element stride when upgrading from the rigid-only ABI.
struct D3D12GpuDualQuaternion
{
    float real[4]{};
    float dual[4]{};
    float scale[4]{1.0f,0.0f,0.0f,0.0f};
};

// GPU-side partial reduction record for reconstruction-error diagnostics. Each thread-group writes
// compact weighted statistics that the CPU or another reduction step combines.
struct D3D12GpuPartialErrorStats
{
    float sumDistance = 0.0f;
    float sumDistanceSquared = 0.0f;
    float minDistance = 0.0f;
    float maxDistance = 0.0f;
    float totalWeight = 0.0f;
    std::uint32_t observationCount = 0;
    float pad0 = 0.0f;
    float pad1 = 0.0f;
};

// Cached unnormalized dual-quaternion blend for one tet vertex in one optimizer
// frame slot.  Keeping this state beside the pre-skinned tet position lets the
// residual and gradient passes reuse the O(boneCount) blend instead of rebuilding
// it once for every sample/corner/bone derivative.
struct D3D12GpuDqState
{
    float real[4]{};
    float dual[4]{};
    float scale[4]{1.0f,0.0f,0.0f,0.0f};
};

static_assert(sizeof(D3D12GpuVec3) == 12, "D3D12GpuVec3 must match HLSL float3 stride");
static_assert(sizeof(D3D12GpuOptimizationSample) == 64, "D3D12GpuOptimizationSample must match HLSL GpuSample");
static_assert(sizeof(D3D12GpuMat4) == 64, "D3D12GpuMat4 must match HLSL GpuMat4");
static_assert(sizeof(D3D12GpuDualQuaternion) == 48, "D3D12GpuDualQuaternion must match HLSL GpuDualQuat");
static_assert(sizeof(D3D12GpuPartialErrorStats) == 32, "D3D12GpuPartialErrorStats must match HLSL PartialStats");
static_assert(sizeof(D3D12GpuDqState) == 48, "D3D12GpuDqState must match HLSL GpuDqState");

struct D3D12GpuPackedOptimizationSamples
{
    std::vector<D3D12GpuOptimizationSample> samples;
    std::vector<std::uint32_t> sampleBoneIDs;
    std::vector<float> sampleBoneWeights;
};

// Descriptor object for GPU reconstruction-error evaluation. It provides final cage data,
// fixed-count tet weights, samples, bone matrices, and output stats buffers to the D3D12 kernels.
struct D3D12GpuReconstructionDispatchDesc
{
    D3D12BufferRef samples;              // StructuredBuffer<D3D12GpuOptimizationSample>
    D3D12BufferRef sampleBoneIDs;        // StructuredBuffer<uint>, sampleCount * sourceInfluenceCount
    D3D12BufferRef sampleBoneWeights;    // StructuredBuffer<float>, sampleCount * sourceInfluenceCount
    D3D12BufferRef tetVertices;          // StructuredBuffer<float3>, tetVertexCount
    D3D12BufferRef tetBoneIDs;           // StructuredBuffer<uint>, tetVertexCount * tetInfluenceCount
    D3D12BufferRef tetBoneWeights;       // StructuredBuffer<float>, tetVertexCount * tetInfluenceCount
    D3D12BufferRef boneMatrices;         // StructuredBuffer<D3D12GpuMat4>, totalFrameCount * boneCount
    D3D12BufferRef boneDualQuaternions;  // StructuredBuffer<D3D12GpuDualQuaternion>, totalFrameCount * boneCount; bound in DQS mode
    D3D12BufferRef tetDqReferenceBones;  // StructuredBuffer<uint>, tetVertexCount; fixed DQ sign-reference bone per tet vertex
    D3D12BufferRef frameIndices;         // StructuredBuffer<uint>, batchFrameCount; use identity indices for full evaluation
    D3D12BufferRef sampleIndices;        // StructuredBuffer<uint>, batchSampleCount; use identity indices for full evaluation
    D3D12BufferRef denseTetWeights;      // StructuredBuffer<float>, tetVertexCount * boneCount; used only by optimizer-loss dispatch
    D3D12BufferRef partialStatsOut;      // RWStructuredBuffer<D3D12GpuPartialErrorStats>, batchFrameCount * ceil(batchSampleCount / 128)
    std::uint32_t batchFrameCount = 0;
    std::uint32_t batchSampleCount = 0;
    std::uint32_t tetVertexCount = 0;
    std::uint32_t boneCount = 0;
    std::uint32_t sourceInfluenceCount = 4;
    std::uint32_t tetInfluenceCount = 4;
    std::uint32_t skinningModel = 0;      // 0 = LBS, 1 = rigid DQS, 2 = positive-uniform-scale DQS.
    float dualQuaternionNormalizeEpsilon = 1.0e-8f;
    // Appended to preserve positional aggregate initialization of the original
    // descriptor fields for existing integrations.
    D3D12BufferRef cachedTetPositions;    // StructuredBuffer<float3>, batchFrameCount * tetVertexCount; cached optimizer-loss only
};

struct D3D12GpuUint2
{
    std::uint32_t x = 0;
    std::uint32_t y = 0;
};
static_assert(sizeof(D3D12GpuUint2) == 8, "D3D12GpuUint2 must match HLSL uint2");

// Reverse-adjacency record mapping a shared tet vertex to one incident tet corner. The GPU Adam
// optimizer uses these records to reduce per-tet-corner gradients into shared vertex gradients.
struct D3D12GpuCornerRef
{
    std::uint32_t tetIndex = 0;
    std::uint32_t corner = 0;
};
static_assert(sizeof(D3D12GpuCornerRef) == 8, "D3D12GpuCornerRef must match HLSL uint2");

struct D3D12GpuOptimizerDispatchDesc
{
    // Static optimization sample data produced by CPU/fp64 clipping.
    D3D12BufferRef samples;
    D3D12BufferRef sampleBoneIDs;
    D3D12BufferRef sampleBoneWeights;

    // Static cage data.  tetIndices stores one uint4 per tetrahedron.
    D3D12BufferRef tetVertices;
    D3D12BufferRef tetIndices;
    // One range per tet into the compact, tet-grouped batchSampleIndices array.
    // Empty/unselected tets have count zero.
    D3D12BufferRef tetSampleRanges;
    D3D12BufferRef tetCornerRanges;
    D3D12BufferRef tetCornerRefs;
    D3D12BufferRef boneMatrices;
    D3D12BufferRef boneDualQuaternions;
    D3D12BufferRef tetDqReferenceBones;
    D3D12BufferRef frameIndices;
    // Minibatch sample slots are explicitly packed and grouped by tet.  The
    // corresponding tetSampleRanges entries index this buffer (not Samples),
    // so a requested sample budget is a hard GPU work bound.
    D3D12BufferRef batchSampleIndices;

    // Dense optimizer state kept resident on the GPU across Adam iterations.
    D3D12BufferRef initialWeights; // negative entries disable a vertex/bone component (adaptive constraints)
    D3D12BufferRef logits;
    D3D12BufferRef weights;
    D3D12BufferRef gradW;
    D3D12BufferRef adamM;
    D3D12BufferRef adamV;
    D3D12BufferRef partialTetCornerGrad; // float, tetCount * 4 * boneCount
    D3D12BufferRef batchTetPositions;    // D3D12GpuVec3, batchFrameCount * tetVertexCount
    D3D12BufferRef batchTetDqStates;     // D3D12GpuDqState, batchFrameCount * tetVertexCount
    D3D12BufferRef batchResiduals;       // D3D12GpuVec3, batchFrameCount * batchSampleCount
    D3D12BufferRef sampleCornerBoneGrad; // float, batchSampleCount * 4 * boneCount
    D3D12BufferRef dqsClipScales;        // float, batchFrameCount * batchSampleCount * 4

    std::uint32_t batchFrameCount = 0;
    std::uint32_t batchSampleCount = 0;
    std::uint32_t tetVertexCount = 0;
    std::uint32_t tetCount = 0;
    std::uint32_t boneCount = 0;
    std::uint32_t sourceInfluenceCount = 4;
    std::uint32_t iteration = 1;
    float learningRate = 0.01f;
    float weightDecay = 0.0f;
    float inverseBatchWeight = 1.0f;
    std::uint32_t skinningModel = 0;      // 0 = LBS, 1 = rigid DQS, 2 = positive-uniform-scale DQS.
    float dualQuaternionNormalizeEpsilon = 1.0e-8f;
    float dualQuaternionGradientClip = 0.0f;
};

// Packs public vec3f data into the compact GPU-side float3 storage layout. The D3D12 reconstruction
// and optimizer kernels consume this upload format.
inline std::vector<D3D12GpuVec3> makeD3D12GpuVec3Buffer(const std::vector<vec3f>& v)
{
    std::vector<D3D12GpuVec3> out(v.size());
    for (std::size_t i = 0; i < v.size(); ++i) out[i] = D3D12GpuVec3{ v[i].x, v[i].y, v[i].z };
    return out;
}

// Flattens bone skinning matrices into frame-major GPU storage. GPU reconstruction and optimizer
// kernels use this table to skin source samples and tet vertices.
inline std::vector<D3D12GpuMat4> makeD3D12GpuFlattenedBoneMatrices(const std::vector<std::vector<mat4f>>& frames)
{
    std::vector<D3D12GpuMat4> out;
    if (frames.empty()) return out;
    const std::size_t boneCount = frames.front().size();
    if (boneCount != 0 && frames.size() > std::numeric_limits<std::size_t>::max() / boneCount)
        throw std::runtime_error("D3D12 frame-bone matrix table size overflows size_t");
    out.resize(frames.size() * boneCount);
    for (std::size_t f = 0; f < frames.size(); ++f)
    {
        if (frames[f].size() != boneCount) throw std::runtime_error("All boneSkinningMatrices frames must have the same bone count for D3D12 GPU kernels");
        for (std::size_t b = 0; b < boneCount; ++b)
        {
            const mat4f& m = frames[f][b];
            D3D12GpuMat4 g{};
            for (int r = 0; r < 4; ++r)
            {
                g.c0[r] = m.m[0 * 4 + r];
                g.c1[r] = m.m[1 * 4 + r];
                g.c2[r] = m.m[2 * 4 + r];
                g.c3[r] = m.m[3 * 4 + r];
            }
            out[f * boneCount + b] = g;
        }
    }
    return out;
}

// Converts supported frame-major bone matrices to packed D3D12 dual quaternions.
// Both DQS models use this path; rigid DQS stores a scale factor of one. The shared LBS/DQS root layout
// still requires a valid binding in LBS mode; conservative hosts should bind a zero-filled table
// with the same frame-major extent instead of a one-record dummy.
inline std::vector<D3D12GpuDualQuaternion> makeD3D12GpuFlattenedDualQuaternionsFromFrames(
    const std::vector<std::vector<detail::DualQuaternion>>& dqs)
{
    std::vector<D3D12GpuDualQuaternion> out;
    if (dqs.empty() || dqs.front().empty()) throw std::runtime_error("D3D12 DQS mode requires non-empty boneSkinningMatrices frames");
    const std::size_t boneCount = dqs.front().size();
    if (boneCount == 0) throw std::runtime_error("D3D12 DQS mode requires at least one bone per frame");
    if (dqs.size() > std::numeric_limits<std::size_t>::max() / boneCount)
        throw std::runtime_error("D3D12 frame-bone dual-quaternion table size overflows size_t");
    out.resize(dqs.size() * boneCount);
    for (std::size_t f = 0; f < dqs.size(); ++f)
    {
        if (dqs[f].size() != boneCount) throw std::runtime_error("All DQS frames must have the same bone count for D3D12 GPU assist");
        for (std::size_t b = 0; b < boneCount; ++b)
        {
            const detail::DualQuaternion& dq = dqs[f][b];
            D3D12GpuDualQuaternion packed{};
            packed.real[0] = static_cast<float>(dq.real.w);
            packed.real[1] = static_cast<float>(dq.real.x);
            packed.real[2] = static_cast<float>(dq.real.y);
            packed.real[3] = static_cast<float>(dq.real.z);
            packed.dual[0] = static_cast<float>(dq.dual.w);
            packed.dual[1] = static_cast<float>(dq.dual.x);
            packed.dual[2] = static_cast<float>(dq.dual.y);
            packed.dual[3] = static_cast<float>(dq.dual.z);
            packed.scale[0] = static_cast<float>(dq.uniformScale);
            out[f * boneCount + b] = packed;
        }
    }
    return out;
}
inline std::vector<D3D12GpuDualQuaternion> makeD3D12GpuFlattenedDualQuaternionsFromFrames(
    const external::DualQuaternionFrames& frames)
{ return makeD3D12GpuFlattenedDualQuaternionsFromFrames(detail::ExternalSkinningAccess::frames(frames)); }

inline std::vector<D3D12GpuDualQuaternion> makeD3D12GpuFlattenedDualQuaternions(
    const std::vector<std::vector<mat4f>>& frames, const BuildOptions& options)
{
    return makeD3D12GpuFlattenedDualQuaternionsFromFrames(detail::buildDualQuaternionFrames(frames,options));
}


// Creates a sequential index buffer used when a GPU pass processes all frames or samples. It avoids
// special shader cases for the full-batch path.
inline std::vector<std::uint32_t> makeD3D12GpuIdentityIndexBuffer(std::size_t count)
{
    if (count > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) throw std::runtime_error("D3D12 GPU index buffer too large");
    std::vector<std::uint32_t> out(count);
    for (std::size_t i = 0; i < count; ++i) out[i] = static_cast<std::uint32_t>(i);
    return out;
}

// Packs CPU fp64 optimization samples into fixed GPU records. The GPU reconstruction and optimizer
// kernels consume positions, barycentrics, tet vertex IDs, and source weights from this layout.
inline D3D12GpuPackedOptimizationSamples makeD3D12GpuOptimizationSamples(
    const std::vector<detail::OptimizationSample>& cpuSamples,
    int sourceBoneInfluenceCount)
{
    // Pack CPU-built clipped reconstruction/optimization samples into the
    // fixed-stride layout consumed by the D3D12 reconstruction kernels.  The
    // samples themselves are still generated by fp64 CPU clipping against the
    // non-augmented tetrahedra; the GPU only evaluates their animated error.
    if (sourceBoneInfluenceCount <= 0) throw std::runtime_error("sourceBoneInfluenceCount must be positive when packing D3D12 optimization samples");

    const std::size_t influenceCount = static_cast<std::size_t>(sourceBoneInfluenceCount);
    const std::size_t u32Max = static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
    if (cpuSamples.size() > u32Max) throw std::runtime_error("Too many optimization samples for the D3D12 GPU layout");
    if (influenceCount > u32Max) throw std::runtime_error("sourceBoneInfluenceCount is too large for the D3D12 GPU layout");
    if (influenceCount != 0 && cpuSamples.size() > std::numeric_limits<std::size_t>::max() / influenceCount)
        throw std::runtime_error("D3D12 optimization sample influence table size overflows size_t");
    const std::size_t flatInfluenceCount = cpuSamples.size() * influenceCount;

    D3D12GpuPackedOptimizationSamples packed;
    packed.samples.resize(cpuSamples.size());
    packed.sampleBoneIDs.assign(flatInfluenceCount, 0);
    packed.sampleBoneWeights.assign(flatInfluenceCount, 0.0f);

    for (std::size_t si = 0; si < cpuSamples.size(); ++si)
    {
        const detail::OptimizationSample& s = cpuSamples[si];
        D3D12GpuOptimizationSample g{};
        g.restPosition[0] = static_cast<float>(s.restPosition.x);
        g.restPosition[1] = static_cast<float>(s.restPosition.y);
        g.restPosition[2] = static_cast<float>(s.restPosition.z);
        g.sampleWeight = static_cast<float>(std::max(0.0, s.sampleWeight));
        for (int k = 0; k < 4; ++k)
        {
            g.bary[k] = s.bary[k];
            if (s.tetVertex[k] < 0) throw std::runtime_error("D3D12 optimization sample contains a negative tet vertex index");
            g.tetVertex[k] = static_cast<std::uint32_t>(s.tetVertex[k]);
        }
        if (s.tetIndex < 0) throw std::runtime_error("D3D12 optimization sample contains a negative tet index");
        g.tetIndex = static_cast<std::uint32_t>(s.tetIndex);
        packed.samples[si] = g;

        const int copyCount = std::min<int>(sourceBoneInfluenceCount, static_cast<int>(s.sourceInfluences.size()));
        for (int k = 0; k < copyCount; ++k)
        {
            const auto& influence = s.sourceInfluences[static_cast<std::size_t>(k)];
            if (influence.weight > 0.0 && influence.boneID < 0)
                throw std::runtime_error("D3D12 optimization sample contains a negative bone ID with positive weight");
            const std::size_t outIndex = si * influenceCount + static_cast<std::size_t>(k);
            packed.sampleBoneIDs[outIndex] = static_cast<std::uint32_t>(std::max(0, influence.boneID));
            packed.sampleBoneWeights[outIndex] = static_cast<float>(std::max(0.0, influence.weight));
        }
    }
    return packed;
}

// Builds reconstruction samples from BuildInput/BuildResult, then packs them into the fixed GPU
// layout used by the reconstruction and optimizer kernels.
inline D3D12GpuPackedOptimizationSamples makeD3D12GpuOptimizationSamples(
    const external::OptimizationSamples& samples,int sourceBoneInfluenceCount)
{ return makeD3D12GpuOptimizationSamples(detail::ExternalSkinningAccess::samples(samples),sourceBoneInfluenceCount); }

inline D3D12GpuPackedOptimizationSamples makeD3D12GpuOptimizationSamples(
    const BuildInput& input,
    const BuildResult& result,
    int threadCount)
{
    const detail::ResolvedSurfaceExclusion resolvedExclusion =
        detail::resolveSurfaceExclusion(input, false);
    detail::TetMesh tetMesh;
    tetMesh.vertices.resize(result.tetVertices.size());
    for (std::size_t i = 0; i < result.tetVertices.size(); ++i) tetMesh.vertices[i] = detail::toVec3(result.tetVertices[i]);
    if (result.tetIndices.size() % 4 != 0) throw std::runtime_error("BuildResult::tetIndices must contain four entries per tetrahedron");
    tetMesh.tets.resize(result.tetIndices.size() / 4);
    for (std::size_t ti = 0; ti < tetMesh.tets.size(); ++ti)
    {
        for (int k = 0; k < 4; ++k)
        {
            const int idx = result.tetIndices[ti * 4 + static_cast<std::size_t>(k)];
            if (idx < 0 || static_cast<std::size_t>(idx) >= tetMesh.vertices.size()) throw std::runtime_error("BuildResult::tetIndices contains an invalid vertex index");
            tetMesh.tets[ti].v[k] = idx;
        }
    }

    std::vector<detail::OptimizationSample> cpuSamples = detail::buildReconstructionErrorSamples(
        tetMesh,
        input.sourceBindVertices,
        resolvedExclusion.activeSourceTriangleIndices,
        input.sourceBoneInfluenceCount,
        input.sourceBoneIDs,
        input.sourceBoneWeights,
        false,
        threadCount);

    return makeD3D12GpuOptimizationSamples(cpuSamples, input.sourceBoneInfluenceCount);
}


// Four-integer GPU utility record for tetrahedron index data. Each entry holds the four shared cage
// vertex indices of one tet in a shader-friendly layout.
struct D3D12GpuUint4
{
    std::uint32_t x = 0;
    std::uint32_t y = 0;
    std::uint32_t z = 0;
    std::uint32_t w = 0;
};
static_assert(sizeof(D3D12GpuUint4) == 16, "D3D12GpuUint4 must match HLSL uint4");

// Packs the flat tet index buffer into uint4 records for GPU kernels. Each record represents the
// four shared cage vertices of one tetrahedron.
inline std::vector<D3D12GpuUint4> makeD3D12GpuTetIndex4Buffer(const std::vector<int>& tetIndices)
{
    if (tetIndices.size() % 4 != 0) throw std::runtime_error("tetIndices must contain four entries per tetrahedron");
    std::vector<D3D12GpuUint4> out(tetIndices.size() / 4);
    for (std::size_t ti = 0; ti < out.size(); ++ti)
    {
        D3D12GpuUint4 t{};
        const int a = tetIndices[4 * ti + 0];
        const int b = tetIndices[4 * ti + 1];
        const int c = tetIndices[4 * ti + 2];
        const int d = tetIndices[4 * ti + 3];
        if (a < 0 || b < 0 || c < 0 || d < 0) throw std::runtime_error("D3D12 optimizer tet index buffer does not accept negative indices");
        t.x = static_cast<std::uint32_t>(a);
        t.y = static_cast<std::uint32_t>(b);
        t.z = static_cast<std::uint32_t>(c);
        t.w = static_cast<std::uint32_t>(d);
        out[ti] = t;
    }
    return out;
}

// Builds per-tet sample ranges for GPU optimizer gradient accumulation. Grouping samples by tet
// makes the per-tet-corner gradient buffer possible; prioritized hard-tet batching reuses the same
// layout with count zero for unselected tets.
inline std::vector<D3D12GpuUint2> makeD3D12GpuTetSampleRanges(
    const std::vector<D3D12GpuOptimizationSample>& samples,
    std::size_t tetCount)
{
    if (tetCount > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) throw std::runtime_error("Too many tets for D3D12 sample range buffer");
    std::vector<D3D12GpuUint2> ranges(tetCount);
    std::vector<std::uint32_t> counts(tetCount, 0);
    std::vector<unsigned char> closed(tetCount, 0);
    std::uint32_t currentTet = std::numeric_limits<std::uint32_t>::max();
    for (std::size_t i = 0; i < samples.size(); ++i)
    {
        const std::uint32_t t = samples[i].tetIndex;
        if (static_cast<std::size_t>(t) >= tetCount) throw std::runtime_error("Optimization sample tet index is outside the tet range");
        if (t != currentTet)
        {
            if (currentTet != std::numeric_limits<std::uint32_t>::max()) closed[currentTet] = 1;
            if (closed[t] || counts[t] != 0) throw std::runtime_error("D3D12 optimizer samples for each tetrahedron must be contiguous");
            ranges[t].x = static_cast<std::uint32_t>(i);
            currentTet = t;
        }
        ++counts[t];
    }
    for (std::size_t t = 0; t < tetCount; ++t) ranges[t].y = counts[t];
    return ranges;
}

// Builds the reverse map from shared tet vertex to incident tet corners. The GPU optimizer reduces
// per-tet-corner gradients back to shared vertex gradients with this adjacency.
inline void makeD3D12GpuTetCornerAdjacency(
    const std::vector<int>& tetIndices,
    std::size_t tetVertexCount,
    std::vector<D3D12GpuUint2>& vertexCornerRanges,
    std::vector<D3D12GpuCornerRef>& cornerRefs)
{
    if (tetIndices.size() % 4 != 0) throw std::runtime_error("tetIndices must contain four entries per tetrahedron");
    const std::size_t tetCount = tetIndices.size() / 4;
    std::vector<std::vector<D3D12GpuCornerRef>> perVertex(tetVertexCount);
    for (std::size_t ti = 0; ti < tetCount; ++ti)
    {
        for (int c = 0; c < 4; ++c)
        {
            const int v = tetIndices[4 * ti + static_cast<std::size_t>(c)];
            if (v < 0 || static_cast<std::size_t>(v) >= tetVertexCount) throw std::runtime_error("Tet index is outside the tet vertex range");
            perVertex[static_cast<std::size_t>(v)].push_back(D3D12GpuCornerRef{ static_cast<std::uint32_t>(ti), static_cast<std::uint32_t>(c) });
        }
    }
    vertexCornerRanges.resize(tetVertexCount);
    cornerRefs.clear();
    std::size_t offset = 0;
    for (std::size_t v = 0; v < tetVertexCount; ++v)
    {
        if (offset > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max())) throw std::runtime_error("Too many tet-corner references for D3D12");
        vertexCornerRanges[v].x = static_cast<std::uint32_t>(offset);
        vertexCornerRanges[v].y = static_cast<std::uint32_t>(perVertex[v].size());
        cornerRefs.insert(cornerRefs.end(), perVertex[v].begin(), perVertex[v].end());
        offset = cornerRefs.size();
    }
}

// Reduces GPU partial reconstruction-error statistics into the public CPU result struct. Only
// compact statistics are read back instead of every per-pixel or per-sample error.
inline ReconstructionErrorStats reduceD3D12GpuPartialErrorStats(
    const std::vector<D3D12GpuPartialErrorStats>& partials,
    std::size_t sampleCount,
    std::size_t frameCount)
{
    ReconstructionErrorStats stats;
    stats.computed = true;
    stats.sampleVertexCount = sampleCount;
    stats.frameCount = frameCount;

    double minD = std::numeric_limits<double>::infinity();
    double maxD = 0.0;
    double sumD = 0.0;
    double sumD2 = 0.0;
    double weight = 0.0;
    std::size_t obs = 0;
    for (const D3D12GpuPartialErrorStats& p : partials)
    {
        if (p.observationCount == 0 || p.totalWeight <= 0.0f) continue;
        minD = std::min(minD, static_cast<double>(p.minDistance));
        maxD = std::max(maxD, static_cast<double>(p.maxDistance));
        sumD += static_cast<double>(p.sumDistance);
        sumD2 += static_cast<double>(p.sumDistanceSquared);
        weight += static_cast<double>(p.totalWeight);
        obs += static_cast<std::size_t>(p.observationCount);
    }
    stats.observationCount = obs;
    stats.totalObservationWeight = weight;
    if (obs > 0 && weight > 1e-30)
    {
        stats.minDistance = std::isfinite(minD) ? minD : 0.0;
        stats.maxDistance = maxD;
        stats.averageDistance = sumD / weight;
        stats.meanSquaredDistance = sumD2 / weight;
        stats.rmsDistance = std::sqrt(stats.meanSquaredDistance);
    }
    return stats;
}

namespace d3d12_detail
{
// Returns the shared HLSL scalar, matrix, quaternion, and dual-quaternion type block.
inline const char* sharedSkinningTypesHlsl()
{
    return R"WM_SKIN_TYPES(#define SKINNING_MODEL_LBS 0u
#define SKINNING_MODEL_DQS 1u
#define SKINNING_MODEL_DQS_SCALE 2u

// GPU copy of D3D12GpuMat4.  The CPU stores matrices as column-major float4
// columns, so TransformPoint intentionally evaluates c0*x + c1*y + c2*z + c3.
struct GpuMat4
{
    float4 c0;
    float4 c1;
    float4 c2;
    float4 c3;
};

// GPU copy of D3D12GpuDualQuaternion.  real and dual are (w,x,y,z).
// DQS mode signs each bone relative to a fixed reference bone before blending;
// LBS mode binds this buffer but never reads it.
struct GpuDualQuat
{
    float4 real;
    float4 dual;
    float4 scale;
};

// HLSL-visible reconstruction sample used by the skinned GPU kernels.
struct GpuSample
{
    float3 restPosition;
    float sampleWeight;
    float4 bary;
    uint4 tetVertex;
    uint tetIndex;
    uint3 pad;
};

)WM_SKIN_TYPES";
}

// Returns HLSL helpers for sparse source-vertex LBS and DQS evaluation.
inline const char* sharedSourceSkinningHlsl()
{
    return R"WM_SKIN_SOURCE(bool UsesDqsSkinning()
{
    return SkinningModel == SKINNING_MODEL_DQS || SkinningModel == SKINNING_MODEL_DQS_SCALE;
}

float3 TransformPoint(GpuMat4 m, float3 p)
{
    float4 q = m.c0 * p.x + m.c1 * p.y + m.c2 * p.z + m.c3;
    if (abs(q.w) > 1.0e-20f && abs(q.w - 1.0f) > 1.0e-6f) return q.xyz / q.w;
    return q.xyz;
}

float3 TransformPointDq(float4 U, float4 V, float3 rest)
{
    float s = U.x;
    float e = V.x;
    float3 u = U.yzw;
    float3 v = V.yzw;
    float3 rotated = rest + 2.0f * s * cross(u, rest) + 2.0f * cross(u, cross(u, rest));
    float3 translated = 2.0f * (s * v - e * u + cross(u, v));
    return rotated + translated;
}

uint DominantSourceBone(uint sampleIndex)
{
    uint base = sampleIndex * SourceInfluenceCount;
    uint bestBone = 0;
    float bestWeight = -1.0f;
    for (uint k = 0; k < SourceInfluenceCount; ++k)
    {
        uint bone = SampleBoneIDs[base + k];
        float w = SampleBoneWeights[base + k];
        if (bone < BoneCount && w > bestWeight)
        {
            bestWeight = w;
            bestBone = bone;
        }
    }
    return bestBone;
}

float DqSign(uint frameIndex, uint bone, uint refBone)
{
    if (bone >= BoneCount || refBone >= BoneCount) return 1.0f;
    float4 refReal = BoneDualQuats[frameIndex * BoneCount + refBone].real;
    float4 real = BoneDualQuats[frameIndex * BoneCount + bone].real;
    return dot(refReal, real) < 0.0f ? -1.0f : 1.0f;
}

float3 SkinSourceDqs(uint sampleIndex, uint frameIndex, float3 restPosition)
{
    uint refBone = DominantSourceBone(sampleIndex);
    uint base = sampleIndex * SourceInfluenceCount;
    float4 R = 0.0f;
    float4 D = 0.0f;
    float scaleSum = 0.0f;
    float sumW = 0.0f;
    for (uint k = 0; k < SourceInfluenceCount; ++k)
    {
        uint bone = SampleBoneIDs[base + k];
        float w = SampleBoneWeights[base + k];
        if (w > 0.0f && bone < BoneCount)
        {
            float sign = DqSign(frameIndex, bone, refBone);
            GpuDualQuat dq = BoneDualQuats[frameIndex * BoneCount + bone];
            R += dq.real * (sign * w);
            D += dq.dual * (sign * w);
            scaleSum += w * dq.scale.x;
            sumW += w;
        }
    }
    if (sumW <= 1.0e-20f) return restPosition;
    R /= sumW;
    D /= sumW;
    float n = sqrt(max(dot(R, R), max(1.0e-20f, DualQuaternionNormalizeEpsilon)));
    return TransformPointDq(R / n, D / n, restPosition * (scaleSum / sumW));
}

float3 SkinSourceLbs(uint sampleIndex, uint frameIndex, float3 restPosition)
{
    float3 outP = float3(0.0f, 0.0f, 0.0f);
    float sumW = 0.0f;
    uint base = sampleIndex * SourceInfluenceCount;
    for (uint k = 0; k < SourceInfluenceCount; ++k)
    {
        uint bone = SampleBoneIDs[base + k];
        float w = SampleBoneWeights[base + k];
        if (w > 0.0f && bone < BoneCount)
        {
            outP += TransformPoint(BoneMatrices[frameIndex * BoneCount + bone], restPosition) * w;
            sumW += w;
        }
    }
    return sumW > 1.0e-20f ? outP / sumW : restPosition;
}

float3 SkinSource(uint sampleIndex, uint frameIndex, float3 restPosition)
{
    return UsesDqsSkinning() ? SkinSourceDqs(sampleIndex, frameIndex, restPosition) : SkinSourceLbs(sampleIndex, frameIndex, restPosition);
}

)WM_SKIN_SOURCE";
}

// Returns HLSL helpers for dense cage-vertex LBS and DQS evaluation.
inline const char* sharedDenseTetSkinningHlsl()
{
    return R"WM_SKIN_DENSE(float3 SkinTetDenseDqs(uint tetVertex, uint frameIndex)
{
    float3 rest = TetVertices[tetVertex];
    uint refBone = TetDqReferenceBones[tetVertex];
    uint base = tetVertex * BoneCount;
    float4 R = 0.0f;
    float4 D = 0.0f;
    float scaleSum = 0.0f;
    float sumW = 0.0f;
    for (uint bone = 0; bone < BoneCount; ++bone)
    {
        float w = DENSE_TET_WEIGHT_BUFFER[base + bone];
        if (w > 0.0f)
        {
            float sign = DqSign(frameIndex, bone, refBone);
            GpuDualQuat dq = BoneDualQuats[frameIndex * BoneCount + bone];
            R += dq.real * (sign * w);
            D += dq.dual * (sign * w);
            scaleSum += w * dq.scale.x;
            sumW += w;
        }
    }
    if (sumW <= 1.0e-20f) return rest;
    R /= sumW;
    D /= sumW;
    float n = sqrt(max(dot(R, R), max(1.0e-20f, DualQuaternionNormalizeEpsilon)));
    return TransformPointDq(R / n, D / n, rest * (scaleSum / sumW));
}

float3 SkinTetDenseLbs(uint tetVertex, uint frameIndex)
{
    float3 rest = TetVertices[tetVertex];
    float3 outP = float3(0.0f, 0.0f, 0.0f);
    float sumW = 0.0f;
    uint base = tetVertex * BoneCount;
    for (uint bone = 0; bone < BoneCount; ++bone)
    {
        float w = DENSE_TET_WEIGHT_BUFFER[base + bone];
        if (w > 0.0f)
        {
            outP += TransformPoint(BoneMatrices[frameIndex * BoneCount + bone], rest) * w;
            sumW += w;
        }
    }
    return sumW > 1.0e-20f ? outP / sumW : rest;
}

float3 SkinTetDense(uint tetVertex, uint frameIndex)
{
    return UsesDqsSkinning() ? SkinTetDenseDqs(tetVertex, frameIndex) : SkinTetDenseLbs(tetVertex, frameIndex);
}

)WM_SKIN_DENSE";
}
} // namespace d3d12_detail

// Returns embedded HLSL for GPU reconstruction-error and dense-weight loss kernels.
// Shared source and dense-tet skinning fragments are assembled once so the two
// independently compiled compute programs cannot drift in their LBS/DQS math.
inline const char* d3d12GpuReconstructionHlsl()
{
    static const std::string source = []()
    {
        std::string hlsl;
        hlsl.reserve(12000u);
        hlsl += R"WM_RECON_PRE(
#define GROUP_SIZE 128
)WM_RECON_PRE";
        hlsl += d3d12_detail::sharedSkinningTypesHlsl();
        hlsl += R"WM_RECON_DECL(struct PartialStats
{
    float sumDistance;
    float sumDistanceSquared;
    float minDistance;
    float maxDistance;
    float totalWeight;
    uint observationCount;
    float pad0;
    float pad1;
};

cbuffer ReconstructionConstants : register(b0)
{
    uint BatchFrameCount;
    uint BatchSampleCount;
    uint SampleBlockCount;
    uint TetVertexCount;
    uint BoneCount;
    uint SourceInfluenceCount;
    uint TetInfluenceCount;
    uint SkinningModel;
    float DualQuaternionNormalizeEpsilon;
    uint Pad0;
    uint Pad1;
    uint Pad2;
    uint Pad3;
    uint Pad4;
    uint Pad5;
    uint Pad6;
};

StructuredBuffer<GpuSample> Samples : register(t0);
StructuredBuffer<uint> SampleBoneIDs : register(t1);
StructuredBuffer<float> SampleBoneWeights : register(t2);
StructuredBuffer<float3> TetVertices : register(t3);
StructuredBuffer<uint> TetBoneIDs : register(t4);
StructuredBuffer<float> TetBoneWeights : register(t5);
StructuredBuffer<GpuMat4> BoneMatrices : register(t6);
StructuredBuffer<uint> FrameIndices : register(t7);
StructuredBuffer<uint> SampleIndices : register(t8);
StructuredBuffer<float> DenseTetWeights : register(t9);
StructuredBuffer<GpuDualQuat> BoneDualQuats : register(t10);
StructuredBuffer<uint> TetDqReferenceBones : register(t11);
StructuredBuffer<float3> CachedTetPositions : register(t12);
RWStructuredBuffer<PartialStats> PartialStatsOut : register(u0);

groupshared float gSumD[GROUP_SIZE];
groupshared float gSumD2[GROUP_SIZE];
groupshared float gWeight[GROUP_SIZE];
groupshared float gMinD[GROUP_SIZE];
groupshared float gMaxD[GROUP_SIZE];
groupshared uint gCount[GROUP_SIZE];

)WM_RECON_DECL";
        hlsl += d3d12_detail::sharedSourceSkinningHlsl();
        hlsl += R"WM_RECON_FIX(float3 SkinTetFixedDqs(uint tetVertex, uint frameIndex)
{
    float3 rest = TetVertices[tetVertex];
    uint refBone = TetDqReferenceBones[tetVertex];
    uint base = tetVertex * TetInfluenceCount;
    float4 R = 0.0f;
    float4 D = 0.0f;
    float scaleSum = 0.0f;
    float sumW = 0.0f;
    for (uint k = 0; k < TetInfluenceCount; ++k)
    {
        uint bone = TetBoneIDs[base + k];
        float w = TetBoneWeights[base + k];
        if (w > 0.0f && bone < BoneCount)
        {
            float sign = DqSign(frameIndex, bone, refBone);
            GpuDualQuat dq = BoneDualQuats[frameIndex * BoneCount + bone];
            R += dq.real * (sign * w);
            D += dq.dual * (sign * w);
            scaleSum += w * dq.scale.x;
            sumW += w;
        }
    }
    if (sumW <= 1.0e-20f) return rest;
    R /= sumW;
    D /= sumW;
    float n = sqrt(max(dot(R, R), max(1.0e-20f, DualQuaternionNormalizeEpsilon)));
    return TransformPointDq(R / n, D / n, rest * (scaleSum / sumW));
}

float3 SkinTetFixedLbs(uint tetVertex, uint frameIndex)
{
    float3 rest = TetVertices[tetVertex];
    float3 outP = float3(0.0f, 0.0f, 0.0f);
    float sumW = 0.0f;
    uint base = tetVertex * TetInfluenceCount;
    for (uint k = 0; k < TetInfluenceCount; ++k)
    {
        uint bone = TetBoneIDs[base + k];
        float w = TetBoneWeights[base + k];
        if (w > 0.0f && bone < BoneCount)
        {
            outP += TransformPoint(BoneMatrices[frameIndex * BoneCount + bone], rest) * w;
            sumW += w;
        }
    }
    return sumW > 1.0e-20f ? outP / sumW : rest;
}

float3 SkinTetFixed(uint tetVertex, uint frameIndex)
{
    return UsesDqsSkinning() ? SkinTetFixedDqs(tetVertex, frameIndex) : SkinTetFixedLbs(tetVertex, frameIndex);
}

)WM_RECON_FIX";
        hlsl += R"WM_RECON_DENSE(#define DENSE_TET_WEIGHT_BUFFER DenseTetWeights
)WM_RECON_DENSE";
        hlsl += d3d12_detail::sharedDenseTetSkinningHlsl();
        hlsl += R"WM_RECON_BODY(#undef DENSE_TET_WEIGHT_BUFFER

void EvaluateCommon(uint predictionMode, uint3 gid, uint gtid)
{
    uint frameSlot = gid.y;
    uint block = gid.x;
    uint sampleSlot = block * GROUP_SIZE + gtid;
    float sumD = 0.0f;
    float sumD2 = 0.0f;
    float weight = 0.0f;
    float minD = 3.402823466e+38f;
    float maxD = 0.0f;
    uint count = 0;

    if (frameSlot < BatchFrameCount && sampleSlot < BatchSampleCount)
    {
        uint frameIndex = FrameIndices[frameSlot];
        uint sampleIndex = SampleIndices[sampleSlot];
        GpuSample s = Samples[sampleIndex];
        float w = max(0.0f, s.sampleWeight);
        if (w > 0.0f)
        {
            float3 target = SkinSource(sampleIndex, frameIndex, s.restPosition);
            float3 pred = float3(0.0f, 0.0f, 0.0f);
            [unroll]
            for (uint a = 0; a < 4; ++a)
            {
                uint tv = s.tetVertex[a];
                float lambda = s.bary[a];
                if (tv < TetVertexCount && abs(lambda) > 1.0e-20f)
                {
                    float3 tetPosition;
                    // Every entry point passes a literal prediction mode. With
                    // the shared O3 compile path this specializes the branch;
                    // cached loss contains no dense BoneCount skinning loop.
                    if (predictionMode == 2u)
                        tetPosition = CachedTetPositions[frameSlot * TetVertexCount + tv];
                    else if (predictionMode == 1u)
                        tetPosition = SkinTetDense(tv, frameIndex);
                    else
                        tetPosition = SkinTetFixed(tv, frameIndex);
                    pred += tetPosition * lambda;
                }
            }
            float d = length(pred - target);
            sumD = w * d;
            sumD2 = w * d * d;
            weight = w;
            minD = d;
            maxD = d;
            count = 1;
        }
    }

    gSumD[gtid] = sumD;
    gSumD2[gtid] = sumD2;
    gWeight[gtid] = weight;
    gMinD[gtid] = minD;
    gMaxD[gtid] = maxD;
    gCount[gtid] = count;
    GroupMemoryBarrierWithGroupSync();

    for (uint stride = GROUP_SIZE / 2; stride > 0; stride >>= 1)
    {
        if (gtid < stride)
        {
            gSumD[gtid] += gSumD[gtid + stride];
            gSumD2[gtid] += gSumD2[gtid + stride];
            gWeight[gtid] += gWeight[gtid + stride];
            gMinD[gtid] = min(gMinD[gtid], gMinD[gtid + stride]);
            gMaxD[gtid] = max(gMaxD[gtid], gMaxD[gtid + stride]);
            gCount[gtid] += gCount[gtid + stride];
        }
        GroupMemoryBarrierWithGroupSync();
    }

    if (gtid == 0)
    {
        PartialStats ps;
        ps.sumDistance = gSumD[0];
        ps.sumDistanceSquared = gSumD2[0];
        ps.minDistance = gCount[0] > 0 ? gMinD[0] : 0.0f;
        ps.maxDistance = gMaxD[0];
        ps.totalWeight = gWeight[0];
        ps.observationCount = gCount[0];
        ps.pad0 = 0.0f;
        ps.pad1 = 0.0f;
        PartialStatsOut[frameSlot * SampleBlockCount + block] = ps;
    }
}

[numthreads(GROUP_SIZE, 1, 1)]
void ReconstructionFixedTetWeightsCS(uint3 gid : SV_GroupID, uint3 gtid3 : SV_GroupThreadID)
{
    EvaluateCommon(0, gid, gtid3.x);
}

[numthreads(GROUP_SIZE, 1, 1)]
void OptimizerDenseTetWeightsLossCS(uint3 gid : SV_GroupID, uint3 gtid3 : SV_GroupThreadID)
{
    EvaluateCommon(1, gid, gtid3.x);
}

[numthreads(GROUP_SIZE, 1, 1)]
void OptimizerCachedTetWeightsLossCS(uint3 gid : SV_GroupID, uint3 gtid3 : SV_GroupThreadID)
{
    EvaluateCommon(2, gid, gtid3.x);
}
)WM_RECON_BODY";
        return hlsl;
    }();
    return source.c_str();
}

// Returns embedded HLSL for the GPU Adam optimizer passes.  Dense tet skinning is
// evaluated once per frame/vertex, residuals once per frame/sample, and each
// sample/corner/bone derivative then consumes those caches.  This changes the
// former O(samples * frames * bones^2) gradient into O(samples * frames * bones)
// work and gives every dispatched dimension a direct minibatch bound.
inline const char* d3d12GpuAdamOptimizerHlsl()
{
    static const std::string source = []()
    {
        std::string hlsl;
        hlsl.reserve(22000u);
        hlsl += R"WM_ADAM_PRE(
#define OPT_GROUP_SIZE 64
)WM_ADAM_PRE";
        hlsl += d3d12_detail::sharedSkinningTypesHlsl();
        hlsl += R"WM_ADAM_DECL(struct GpuDqState
{
    float4 real;
    float4 dual;
    float4 scaleMass;
};

cbuffer OptimizerConstants : register(b0)
{
    uint BatchFrameCount;
    uint BatchSampleCount;
    uint TetVertexCount;
    uint TetCount;
    uint BoneCount;
    uint SourceInfluenceCount;
    float LearningRate;
    float WeightDecay;
    float InverseBatchWeight;
    float Beta1Pow;
    float Beta2Pow;
    uint SkinningModel;
    float DualQuaternionNormalizeEpsilon;
    float DualQuaternionGradientClip;
};

StructuredBuffer<GpuSample> Samples : register(t0);
StructuredBuffer<uint> SampleBoneIDs : register(t1);
StructuredBuffer<float> SampleBoneWeights : register(t2);
StructuredBuffer<float3> TetVertices : register(t3);
StructuredBuffer<uint4> TetIndices : register(t4);
StructuredBuffer<uint2> TetSampleRanges : register(t5);
StructuredBuffer<uint2> TetCornerRanges : register(t6);
StructuredBuffer<uint2> TetCornerRefs : register(t7);
StructuredBuffer<GpuMat4> BoneMatrices : register(t8);
StructuredBuffer<uint> FrameIndices : register(t9);
StructuredBuffer<float> InitialWeights : register(t10);
StructuredBuffer<GpuDualQuat> BoneDualQuats : register(t11);
StructuredBuffer<uint> TetDqReferenceBones : register(t12);
StructuredBuffer<uint> BatchSampleIndices : register(t13);

RWStructuredBuffer<float> Logits : register(u0);
RWStructuredBuffer<float> Weights : register(u1);
RWStructuredBuffer<float> GradW : register(u2);
RWStructuredBuffer<float> AdamM : register(u3);
RWStructuredBuffer<float> AdamV : register(u4);
RWStructuredBuffer<float> PartialTetCornerGrad : register(u5);
RWStructuredBuffer<float3> BatchTetPositions : register(u6);
RWStructuredBuffer<GpuDqState> BatchTetDqStates : register(u7);
RWStructuredBuffer<float3> BatchResiduals : register(u8);
RWStructuredBuffer<float> SampleCornerBoneGrad : register(u9);
RWStructuredBuffer<float> DqsClipScales : register(u10);

)WM_ADAM_DECL";
        hlsl += d3d12_detail::sharedSourceSkinningHlsl();
        hlsl += R"WM_ADAM_BODY(

uint BatchTetIndex(uint frameSlot, uint tetVertex)
{
    return frameSlot * TetVertexCount + tetVertex;
}

uint BatchResidualIndex(uint frameSlot, uint sampleSlot)
{
    return frameSlot * BatchSampleCount + sampleSlot;
}

uint ClipScaleIndex(uint frameSlot, uint sampleSlot, uint corner)
{
    return (BatchResidualIndex(frameSlot, sampleSlot) * 4u) + corner;
}

uint SampleGradientIndex(uint sampleSlot, uint corner, uint bone)
{
    return ((sampleSlot * 4u + corner) * BoneCount) + bone;
}

uint TetVertexAt(uint4 value, uint corner)
{
    return corner == 0u ? value.x : (corner == 1u ? value.y : (corner == 2u ? value.z : value.w));
}

// Converts dLoss/d(skinned position) into derivatives for the cached raw DQ
// blend.  The O(boneCount) blend itself was already computed by
// OptimizerPrecomputeTetCS; this helper is O(1).
void DqsBlendGradient(
    uint tetVertex,
    uint frameSlot,
    float3 upstream,
    out float4 gR,
    out float4 gD,
    out float gScale,
    out float meanScale)
{
    GpuDqState state = BatchTetDqStates[BatchTetIndex(frameSlot, tetVertex)];
    float4 R = state.real;
    float4 D = state.dual;
    float mass = max(state.scaleMass.y, 1.0e-20f);
    meanScale = state.scaleMass.x / mass;
    float3 originalRest = TetVertices[tetVertex];
    float3 rest = originalRest * meanScale;

    float eps = max(1.0e-20f, DualQuaternionNormalizeEpsilon);
    float n2 = dot(R, R);
    float n = sqrt(max(n2, eps));
    float4 U = R / n;
    float4 V = D / n;

    float s = U.x;
    float e = V.x;
    float3 u = U.yzw;
    float3 v = V.yzw;
    float3 h = upstream;
    float3 rotatedRest = originalRest + 2.0f * s * cross(u, originalRest) + 2.0f * cross(u, cross(u, originalRest));
    gScale = dot(h, rotatedRest) / mass;

    float a_s = 2.0f * dot(h, cross(u, rest)) + 2.0f * dot(h, v);
    float3 a_u =
        2.0f * s * cross(rest, h) +
        2.0f * cross(cross(u, rest), h) +
        2.0f * (h * dot(u, rest) - u * dot(h, rest)) -
        2.0f * e * h +
        2.0f * cross(v, h);
    float a_e = -2.0f * dot(h, u);
    float3 a_v = 2.0f * s * h + 2.0f * cross(h, u);

    float4 aU = float4(a_s, a_u);
    float4 aV = float4(a_e, a_v);
    gD = aV / n;
    gR = n2 > eps ? (aU - U * (dot(aU, U) + dot(aV, V))) / n : aU / n;
}

[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerPrecomputeTetCS(uint3 tid : SV_DispatchThreadID)
{
    uint tetVertex = tid.x;
    uint frameSlot = tid.y;
    if (tetVertex >= TetVertexCount || frameSlot >= BatchFrameCount) return;

    uint frameIndex = FrameIndices[frameSlot];
    uint row = tetVertex * BoneCount;
    float3 rest = TetVertices[tetVertex];
    uint outIndex = BatchTetIndex(frameSlot, tetVertex);

    GpuDqState state;
    state.real = 0.0f;
    state.dual = 0.0f;
    state.scaleMass = 0.0f;

    if (UsesDqsSkinning())
    {
        uint refBone = TetDqReferenceBones[tetVertex];
        float sumW = 0.0f;
        for (uint bone = 0; bone < BoneCount; ++bone)
        {
            float w = Weights[row + bone];
            if (w > 0.0f)
            {
                float sign = DqSign(frameIndex, bone, refBone);
                GpuDualQuat dq = BoneDualQuats[frameIndex * BoneCount + bone];
                state.real += dq.real * (sign * w);
                state.dual += dq.dual * (sign * w);
                state.scaleMass.x += w * dq.scale.x;
                state.scaleMass.y += w;
                sumW += w;
            }
        }
        if (sumW > 1.0e-20f)
        {
            // Softmax weights sum to one.  Retaining the raw blend here keeps
            // the weight derivative simple; the common scale cancels during
            // DQ normalization and the softmax Jacobian removes its null mode.
            float n = sqrt(max(dot(state.real, state.real), max(1.0e-20f, DualQuaternionNormalizeEpsilon)));
            BatchTetPositions[outIndex] = TransformPointDq(state.real / n, state.dual / n, rest * (state.scaleMass.x / sumW));
        }
        else
        {
            BatchTetPositions[outIndex] = rest;
        }
    }
    else
    {
        float3 position = 0.0f;
        float sumW = 0.0f;
        for (uint bone = 0; bone < BoneCount; ++bone)
        {
            float w = Weights[row + bone];
            if (w > 0.0f)
            {
                position += TransformPoint(BoneMatrices[frameIndex * BoneCount + bone], rest) * w;
                sumW += w;
            }
        }
        BatchTetPositions[outIndex] = sumW > 1.0e-20f ? position / sumW : rest;
    }

    BatchTetDqStates[outIndex] = state;
}

[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerResidualCS(uint3 tid : SV_DispatchThreadID)
{
    uint sampleSlot = tid.x;
    uint frameSlot = tid.y;
    if (sampleSlot >= BatchSampleCount || frameSlot >= BatchFrameCount) return;

    uint sampleIndex = BatchSampleIndices[sampleSlot];
    uint frameIndex = FrameIndices[frameSlot];
    GpuSample s = Samples[sampleIndex];
    float3 target = SkinSource(sampleIndex, frameIndex, s.restPosition);
    float3 pred = 0.0f;
    [unroll]
    for (uint corner = 0; corner < 4u; ++corner)
    {
        uint tetVertex = TetVertexAt(s.tetVertex, corner);
        if (tetVertex < TetVertexCount)
            pred += BatchTetPositions[BatchTetIndex(frameSlot, tetVertex)] * s.bary[corner];
    }
    BatchResiduals[BatchResidualIndex(frameSlot, sampleSlot)] = pred - target;
}

// One thread computes the complete dense DQ gradient norm for an observation
// corner.  That O(boneCount) work is reused by every bone derivative and is
// skipped entirely when clipping is disabled or LBS is selected.
[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerDqsClipScaleCS(uint3 tid : SV_DispatchThreadID)
{
    uint sampleSlot = tid.x;
    uint frameCorner = tid.y;
    uint frameSlot = frameCorner / 4u;
    uint corner = frameCorner % 4u;
    if (sampleSlot >= BatchSampleCount || frameSlot >= BatchFrameCount) return;

    uint outIndex = ClipScaleIndex(frameSlot, sampleSlot, corner);
    if (!UsesDqsSkinning() || DualQuaternionGradientClip <= 0.0f)
    {
        DqsClipScales[outIndex] = 1.0f;
        return;
    }

    uint sampleIndex = BatchSampleIndices[sampleSlot];
    GpuSample s = Samples[sampleIndex];
    uint tetVertex = TetVertexAt(s.tetVertex, corner);
    float lambda = s.bary[corner];
    float sampleWeight = max(0.0f, s.sampleWeight);
    if (tetVertex >= TetVertexCount || abs(lambda) <= 1.0e-20f || sampleWeight <= 0.0f)
    {
        DqsClipScales[outIndex] = 1.0f;
        return;
    }

    float3 upstream = sampleWeight * 2.0f * lambda * BatchResiduals[BatchResidualIndex(frameSlot, sampleSlot)];
    float4 gR;
    float4 gD;
    float gScale, meanScale;
    DqsBlendGradient(tetVertex, frameSlot, upstream, gR, gD, gScale, meanScale);
    uint frameIndex = FrameIndices[frameSlot];
    uint refBone = TetDqReferenceBones[tetVertex];
    float norm2 = 0.0f;
    for (uint bone = 0; bone < BoneCount; ++bone)
    {
        if (InitialWeights[tetVertex * BoneCount + bone] < 0.0f) continue;
        float sign = DqSign(frameIndex, bone, refBone);
        GpuDualQuat dq = BoneDualQuats[frameIndex * BoneCount + bone];
        float gb = dot(gR, dq.real * sign) + dot(gD, dq.dual * sign) + gScale * (dq.scale.x - meanScale);
        norm2 += gb * gb;
    }
    float clip2 = DualQuaternionGradientClip * DualQuaternionGradientClip;
    DqsClipScales[outIndex] = norm2 > clip2
        ? DualQuaternionGradientClip / sqrt(max(1.0e-20f, norm2))
        : 1.0f;
}

[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerSoftmaxCS(uint3 tid : SV_DispatchThreadID)
{
    uint vertex = tid.x;
    if (vertex >= TetVertexCount) return;
    uint row = vertex * BoneCount;
    float maxLogit = -3.402823466e+38f;
    for (uint b = 0; b < BoneCount; ++b)
        if (InitialWeights[row + b] >= 0.0f) maxLogit = max(maxLogit, Logits[row + b]);
    float sumW = 0.0f;
    for (uint b = 0; b < BoneCount; ++b)
    {
        float e = InitialWeights[row + b] < 0.0f ? 0.0f : exp(clamp(Logits[row + b] - maxLogit, -80.0f, 80.0f));
        Weights[row + b] = e;
        sumW += e;
    }
    float inv = sumW > 1.0e-20f ? rcp(sumW) : (1.0f / max(1.0f, (float)BoneCount));
    for (uint b = 0; b < BoneCount; ++b) Weights[row + b] = InitialWeights[row + b] < 0.0f ? 0.0f : (sumW > 1.0e-20f ? Weights[row + b] * inv : inv);
}

[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerSampleCornerBoneGradientCS(uint3 tid : SV_DispatchThreadID)
{
    // Keep adjacent lanes on adjacent bone components for coalesced writes and
    // frame-major transform reads. The bounded sample slot is the dispatch Y
    // coordinate; unlike the former layout this does not stride a wave across
    // multi-kilobyte per-sample rows.
    uint cornerBone = tid.x;
    uint sampleSlot = tid.y;
    if (sampleSlot >= BatchSampleCount || cornerBone >= 4u * BoneCount) return;

    uint bone = cornerBone % BoneCount;
    uint corner = cornerBone / BoneCount;
    uint sampleIndex = BatchSampleIndices[sampleSlot];
    GpuSample s = Samples[sampleIndex];
    uint tetVertex = TetVertexAt(s.tetVertex, corner);
    float lambda = s.bary[corner];
    float sampleWeight = max(0.0f, s.sampleWeight);
    uint outIndex = SampleGradientIndex(sampleSlot, corner, bone);
    if (tetVertex >= TetVertexCount || InitialWeights[tetVertex * BoneCount + bone] < 0.0f || abs(lambda) <= 1.0e-20f || sampleWeight <= 0.0f)
    {
        SampleCornerBoneGrad[outIndex] = 0.0f;
        return;
    }

    float grad = 0.0f;
    float3 restTet = TetVertices[tetVertex];
    uint refBone = UsesDqsSkinning() ? TetDqReferenceBones[tetVertex] : 0u;
    for (uint frameSlot = 0; frameSlot < BatchFrameCount; ++frameSlot)
    {
        uint frameIndex = FrameIndices[frameSlot];
        float3 err = BatchResiduals[BatchResidualIndex(frameSlot, sampleSlot)];
        if (UsesDqsSkinning())
        {
            float3 upstream = sampleWeight * 2.0f * lambda * err;
            float4 gR;
            float4 gD;
    float gScale, meanScale;
            DqsBlendGradient(tetVertex, frameSlot, upstream, gR, gD, gScale, meanScale);
            float sign = DqSign(frameIndex, bone, refBone);
            GpuDualQuat dq = BoneDualQuats[frameIndex * BoneCount + bone];
            float component = dot(gR, dq.real * sign) + dot(gD, dq.dual * sign) + gScale * (dq.scale.x - meanScale);
            if (DualQuaternionGradientClip > 0.0f)
                component *= DqsClipScales[ClipScaleIndex(frameSlot, sampleSlot, corner)];
            grad += component;
        }
        else
        {
            float3 basis = TransformPoint(BoneMatrices[frameIndex * BoneCount + bone], restTet);
            grad += sampleWeight * 2.0f * lambda * dot(err, basis);
        }
    }

    SampleCornerBoneGrad[outIndex] = grad;
}

// BatchSampleIndices are grouped by tet and TetSampleRanges addresses those
// compact slots.  Consequently this reduction visits exactly the samples in
// the requested minibatch, including intentional duplicate draws.
[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerTetCornerGradientCS(uint3 tid : SV_DispatchThreadID)
{
    uint bone = tid.x;
    uint tetCorner = tid.y;
    if (bone >= BoneCount || tetCorner >= TetCount * 4u) return;
    uint tetIndex = tetCorner / 4u;
    uint corner = tetCorner % 4u;
    uint2 range = TetSampleRanges[tetIndex];
    float grad = 0.0f;
    if (range.x <= BatchSampleCount)
    {
        uint count = min(range.y, BatchSampleCount - range.x);
        for (uint local = 0; local < count; ++local)
            grad += SampleCornerBoneGrad[SampleGradientIndex(range.x + local, corner, bone)];
    }
    PartialTetCornerGrad[(tetCorner * BoneCount) + bone] = grad * InverseBatchWeight;
}

[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerReduceVertexGradientCS(uint3 tid : SV_DispatchThreadID)
{
    uint bone = tid.x;
    uint vertex = tid.y;
    if (bone >= BoneCount || vertex >= TetVertexCount) return;
    uint2 range = TetCornerRanges[vertex];
    float g = 0.0f;
    for (uint i = 0; i < range.y; ++i)
    {
        uint2 ref = TetCornerRefs[range.x + i];
        uint tet = ref.x;
        uint corner = ref.y;
        g += PartialTetCornerGrad[(tet * 4u + corner) * BoneCount + bone];
    }
    GradW[vertex * BoneCount + bone] = g;
}

[numthreads(OPT_GROUP_SIZE, 1, 1)]
void OptimizerAdamUpdateCS(uint3 tid : SV_DispatchThreadID)
{
    uint vertex = tid.x;
    if (vertex >= TetVertexCount) return;
    uint row = vertex * BoneCount;

    float wDotGrad = 0.0f;
    for (uint b = 0; b < BoneCount; ++b)
    {
        if (InitialWeights[row + b] < 0.0f) continue;
        float w = Weights[row + b];
        float gw = GradW[row + b] + 2.0f * WeightDecay * (w - InitialWeights[row + b]);
        wDotGrad += w * gw;
    }

    for (uint b = 0; b < BoneCount; ++b)
    {
        uint id = row + b;
        if (InitialWeights[id] < 0.0f) continue;
        float w = Weights[id];
        float gw = GradW[id] + 2.0f * WeightDecay * (w - InitialWeights[id]);
        float gradZ = w * (gw - wDotGrad);
        const float beta1 = 0.9f;
        const float beta2 = 0.999f;
        const float adamEps = 1.0e-8f;
        float m = beta1 * AdamM[id] + (1.0f - beta1) * gradZ;
        float v = beta2 * AdamV[id] + (1.0f - beta2) * gradZ * gradZ;
        AdamM[id] = m;
        AdamV[id] = v;
        float mHat = m / max(1.0e-20f, 1.0f - Beta1Pow);
        float vHat = v / max(1.0e-20f, 1.0f - Beta2Pow);
        Logits[id] = clamp(Logits[id] - LearningRate * mHat / (sqrt(vHat) + adamEps), -80.0f, 80.0f);
    }
}
)WM_ADAM_BODY";
        return hlsl;
    }();
    return source.c_str();
}

inline Microsoft::WRL::ComPtr<ID3DBlob> d3d12CompileComputeShader(
    const char* source,
    const char* entryPoint,
    const char* target)
{
    return TetCageAPI::detail::d3d12::compileComputeShader(
        source,
        "TetCageAPI_SkinnedOptimizer.hlsl",
        entryPoint,
        target);
}

// Creates a simple compute root signature for D3D12 helper kernels. The command-recording functions
// bind SRV/UAV buffers and constants through this signature.
inline Microsoft::WRL::ComPtr<ID3D12RootSignature> d3d12CreateRootSignature(
    ID3D12Device* device,
    const std::vector<D3D12_ROOT_PARAMETER>& parameters)
{
    if (!device) throw std::runtime_error("D3D12 device is null");
    D3D12_ROOT_SIGNATURE_DESC desc{};
    desc.NumParameters = static_cast<UINT>(parameters.size());
    desc.pParameters = parameters.data();
    desc.NumStaticSamplers = 0;
    desc.pStaticSamplers = nullptr;
    desc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    Microsoft::WRL::ComPtr<ID3DBlob> blob;
    Microsoft::WRL::ComPtr<ID3DBlob> errors;
    HRESULT hr = D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &blob, &errors);
    if (FAILED(hr))
    {
        std::string msg = "D3D12SerializeRootSignature failed";
        if (errors) msg += ": " + std::string(static_cast<const char*>(errors->GetBufferPointer()), errors->GetBufferSize());
        throw std::runtime_error(msg);
    }

    Microsoft::WRL::ComPtr<ID3D12RootSignature> rs;
    TetCageAPI::detail::d3d12::throwIfFailed(device->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(), IID_PPV_ARGS(&rs)), "CreateRootSignature");
    return rs;
}

// Creates a compute pipeline state object from a compiled shader blob. Each GPU-assist stage has
// its own pipeline so the sample can dispatch it explicitly.
inline Microsoft::WRL::ComPtr<ID3D12PipelineState> d3d12CreateComputePipeline(
    ID3D12Device* device,
    ID3D12RootSignature* rootSignature,
    ID3DBlob* shaderBlob)
{
    if (!device || !rootSignature || !shaderBlob) throw std::runtime_error("Invalid D3D12 compute pipeline input");
    D3D12_COMPUTE_PIPELINE_STATE_DESC desc{};
    desc.pRootSignature = rootSignature;
    desc.CS.pShaderBytecode = shaderBlob->GetBufferPointer();
    desc.CS.BytecodeLength = shaderBlob->GetBufferSize();
    Microsoft::WRL::ComPtr<ID3D12PipelineState> pso;
    TetCageAPI::detail::d3d12::throwIfFailed(device->CreateComputePipelineState(&desc, IID_PPV_ARGS(&pso)), "CreateComputePipelineState");
    return pso;
}

// Container for compiled D3D12 compute pipeline objects used by the GPU-assist path. Call
// initialize() once after device creation, then reuse these pipelines when recording reconstruction
// or optimizer dispatches.
struct D3D12GpuBuilderKernels
{
    Microsoft::WRL::ComPtr<ID3D12RootSignature> reconstructionRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> reconstructionFixedPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerDenseLossPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerCachedLossPSO;

    // Full GPU Adam optimizer kernels.  The CPU still creates the fp64 clipped
    // samples and an explicitly grouped minibatch.  Pre-skinned positions,
    // residuals, DQ clipping, sample gradients, reductions, and Adam state remain
    // GPU-resident for the duration of one bounded iteration.
    Microsoft::WRL::ComPtr<ID3D12RootSignature> adamOptimizerRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerSoftmaxPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerPrecomputeTetPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerResidualPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerDqsClipScalePSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerSampleCornerBoneGradientPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerTetCornerGradientPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerReduceVertexGradientPSO;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> optimizerAdamUpdatePSO;

    // Compiles embedded D3D12 compute shaders and creates the pipeline objects needed by the GPU
    // assist layer. Callers own device creation and command submission; this helper only prepares
    // reusable kernels.
    void initialize(ID3D12Device* device, const char* shaderTarget = "cs_5_1")
    {
        if (!device) throw std::runtime_error("D3D12GpuBuilderKernels::initialize received a null device");

        // Root-signature cost: 16 DWORD constants + 13 * 2 DWORD SRV root
        // descriptors + one 2 DWORD UAV root descriptor = 44 DWORDs.
        std::vector<D3D12_ROOT_PARAMETER> reconParams(15);
        reconParams[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        reconParams[0].Constants.ShaderRegister = 0;
        reconParams[0].Constants.RegisterSpace = 0;
        reconParams[0].Constants.Num32BitValues = 16;
        reconParams[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        for (UINT i = 0; i < 13; ++i)
        {
            reconParams[1 + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
            reconParams[1 + i].Descriptor.ShaderRegister = i;
            reconParams[1 + i].Descriptor.RegisterSpace = 0;
            reconParams[1 + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        }
        reconParams[14].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
        reconParams[14].Descriptor.ShaderRegister = 0;
        reconParams[14].Descriptor.RegisterSpace = 0;
        reconParams[14].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        reconstructionRootSignature = d3d12CreateRootSignature(device, reconParams);

        Microsoft::WRL::ComPtr<ID3DBlob> reconCS = d3d12CompileComputeShader(d3d12GpuReconstructionHlsl(), "ReconstructionFixedTetWeightsCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> denseLossCS = d3d12CompileComputeShader(d3d12GpuReconstructionHlsl(), "OptimizerDenseTetWeightsLossCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> cachedLossCS = d3d12CompileComputeShader(d3d12GpuReconstructionHlsl(), "OptimizerCachedTetWeightsLossCS", shaderTarget);
        reconstructionFixedPSO = d3d12CreateComputePipeline(device, reconstructionRootSignature.Get(), reconCS.Get());
        optimizerDenseLossPSO = d3d12CreateComputePipeline(device, reconstructionRootSignature.Get(), denseLossCS.Get());
        optimizerCachedLossPSO = d3d12CreateComputePipeline(device, reconstructionRootSignature.Get(), cachedLossCS.Get());

        // Root-signature cost: 14 DWORD constants + 14 * 2 DWORD SRV root
        // descriptors + 11 * 2 DWORD UAV root descriptors = exactly 64 DWORDs.
        std::vector<D3D12_ROOT_PARAMETER> adamParams(26);
        adamParams[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        adamParams[0].Constants.ShaderRegister = 0;
        adamParams[0].Constants.RegisterSpace = 0;
        adamParams[0].Constants.Num32BitValues = 14;
        adamParams[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        for (UINT i = 0; i < 14; ++i)
        {
            adamParams[1 + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
            adamParams[1 + i].Descriptor.ShaderRegister = i;
            adamParams[1 + i].Descriptor.RegisterSpace = 0;
            adamParams[1 + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        }
        for (UINT i = 0; i < 11; ++i)
        {
            adamParams[15 + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
            adamParams[15 + i].Descriptor.ShaderRegister = i;
            adamParams[15 + i].Descriptor.RegisterSpace = 0;
            adamParams[15 + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
        }
        adamOptimizerRootSignature = d3d12CreateRootSignature(device, adamParams);

        Microsoft::WRL::ComPtr<ID3DBlob> softmaxCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerSoftmaxCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> precomputeTetCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerPrecomputeTetCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> residualCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerResidualCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> dqsClipScaleCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerDqsClipScaleCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> sampleGradCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerSampleCornerBoneGradientCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> cornerGradCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerTetCornerGradientCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> reduceGradCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerReduceVertexGradientCS", shaderTarget);
        Microsoft::WRL::ComPtr<ID3DBlob> adamUpdateCS = d3d12CompileComputeShader(d3d12GpuAdamOptimizerHlsl(), "OptimizerAdamUpdateCS", shaderTarget);
        optimizerSoftmaxPSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), softmaxCS.Get());
        optimizerPrecomputeTetPSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), precomputeTetCS.Get());
        optimizerResidualPSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), residualCS.Get());
        optimizerDqsClipScalePSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), dqsClipScaleCS.Get());
        optimizerSampleCornerBoneGradientPSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), sampleGradCS.Get());
        optimizerTetCornerGradientPSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), cornerGradCS.Get());
        optimizerReduceVertexGradientPSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), reduceGradCS.Get());
        optimizerAdamUpdatePSO = d3d12CreateComputePipeline(device, adamOptimizerRootSignature.Get(), adamUpdateCS.Get());
    }
};

inline void recordD3D12UavBarrier(ID3D12GraphicsCommandList* commandList, ID3D12Resource* resource = nullptr)
{
    if (!commandList) throw std::runtime_error("D3D12 command list is null");
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    barrier.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
    barrier.UAV.pResource = resource;
    commandList->ResourceBarrier(1, &barrier);
}

// Records an all-subresource transition for the internal reference candidate
// composition. The caller supplies the known state at the composition
// boundary; D3D12 resources do not expose their current state for validation.
inline void recordD3D12TransitionBarrier(
    ID3D12GraphicsCommandList* commandList,
    ID3D12Resource* resource,
    D3D12_RESOURCE_STATES before,
    D3D12_RESOURCE_STATES after)
{
    if (!commandList) throw std::runtime_error("D3D12 command list is null");
    if (!resource)
        throw std::runtime_error("D3D12 transition resource is null");
    if (before == after) return;
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
    barrier.Transition.pResource = resource;
    barrier.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    barrier.Transition.StateBefore = before;
    barrier.Transition.StateAfter = after;
    commandList->ResourceBarrier(1, &barrier);
}

// Computes the number of thread groups needed for a one-dimensional compute dispatch. D3D12
// Dispatch() has a finite per-dimension thread-group limit. The earlier helper silently returned
// oversized group counts, which could make a very large optimizer/reconstruction workload fail
// later as a device removal or as an apparently unrelated Map(readback) failure. Keep the
// validation here so every GPU-assist entry point fails before command recording with a message
// that names the oversized dimension. Workloads larger than this need to be tiled by the host or
// reduced with smaller optimizer diagnostics.
inline UINT d3d12DispatchCount(UINT64 elementCount, UINT groupSize, const char* label = "D3D12 dispatch")
{
    if (groupSize == 0) throw std::runtime_error("D3D12 dispatch group size is zero");
    const UINT64 groups = (elementCount + static_cast<UINT64>(groupSize) - 1ull) / static_cast<UINT64>(groupSize);
    if (groups > static_cast<UINT64>(D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION))
    {
        std::ostringstream oss;
        oss << label << " requires " << groups
            << " thread groups in one dimension, but this D3D12 path records a single Dispatch() and the per-dimension limit is "
            << D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION
            << "; reduce the workload or split it into smaller GPU passes";
        throw std::runtime_error(oss.str());
    }
    return static_cast<UINT>(groups);
}

// Validates a compute dispatch dimension against D3D12's per-axis limit.
inline void d3d12ValidateDispatchDimension(UINT64 groups, const char* label)
{
    if (groups > static_cast<UINT64>(D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION))
    {
        std::ostringstream oss;
        oss << label << " uses " << groups
            << " D3D12 thread groups in one dimension, exceeding "
            << D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION
            << "; reduce the batch/frame count or split the pass";
        throw std::runtime_error(oss.str());
    }
}

// HLSL structured-buffer indices are uint. Validate every flattened optimizer
// extent before recording so an otherwise legal Dispatch cannot wrap its buffer
// address arithmetic and turn into a device-removal fault.
inline UINT64 d3d12CheckedOptimizerIndexProduct(UINT64 a, UINT64 b, const char* label)
{
    if (a != 0 && b > static_cast<UINT64>(std::numeric_limits<std::uint32_t>::max()) / a)
    {
        std::ostringstream oss;
        oss << label << " exceeds the 32-bit HLSL structured-buffer index range";
        throw std::runtime_error(oss.str());
    }
    return a * b;
}

// Packs the optimizer's 14-DWORD root-constant block. Adam beta/epsilon values
// are shader constants; only the iteration-dependent bias powers are uploaded.
inline void d3d12PackOptimizerConstants(
    const D3D12GpuOptimizerDispatchDesc& desc,
    std::uint32_t constants[14])
{
    constants[0] = desc.batchFrameCount;
    constants[1] = desc.batchSampleCount;
    constants[2] = desc.tetVertexCount;
    constants[3] = desc.tetCount;
    constants[4] = desc.boneCount;
    constants[5] = desc.sourceInfluenceCount;
    auto packFloat = [](float f) -> std::uint32_t { std::uint32_t u = 0; std::memcpy(&u, &f, sizeof(float)); return u; };
    constants[6] = packFloat(desc.learningRate);
    constants[7] = packFloat(desc.weightDecay);
    constants[8] = packFloat(desc.inverseBatchWeight);
    constants[9] = packFloat(std::pow(0.9f, static_cast<float>(std::max<std::uint32_t>(1, desc.iteration))));
    constants[10] = packFloat(std::pow(0.999f, static_cast<float>(std::max<std::uint32_t>(1, desc.iteration))));
    constants[11] = desc.skinningModel;
    constants[12] = packFloat(desc.dualQuaternionNormalizeEpsilon);
    constants[13] = packFloat(desc.dualQuaternionGradientClip);
}

// Binds all common GPU optimizer buffers to the command list. Softmax, gradient, and Adam update
// passes share the same resource layout.
inline void d3d12BindOptimizerRoot(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuOptimizerDispatchDesc& desc,
    ID3D12PipelineState* pso)
{
    if (!commandList) throw std::runtime_error("D3D12 command list is null");
    if (!kernels.adamOptimizerRootSignature || !pso) throw std::runtime_error("D3D12 Adam optimizer kernels were not initialized");
    if (desc.tetVertexCount == 0 || desc.tetCount == 0 || desc.boneCount == 0) throw std::runtime_error("D3D12 Adam optimizer dispatch has empty cage dimensions");
    std::uint32_t constants[14]{};
    d3d12PackOptimizerConstants(desc, constants);
    commandList->SetComputeRootSignature(kernels.adamOptimizerRootSignature.Get());
    commandList->SetPipelineState(pso);
    commandList->SetComputeRoot32BitConstants(0, 14, constants, 0);
    commandList->SetComputeRootShaderResourceView(1, desc.samples.gpuAddress());
    commandList->SetComputeRootShaderResourceView(2, desc.sampleBoneIDs.gpuAddress());
    commandList->SetComputeRootShaderResourceView(3, desc.sampleBoneWeights.gpuAddress());
    commandList->SetComputeRootShaderResourceView(4, desc.tetVertices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(5, desc.tetIndices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(6, desc.tetSampleRanges.gpuAddress());
    commandList->SetComputeRootShaderResourceView(7, desc.tetCornerRanges.gpuAddress());
    commandList->SetComputeRootShaderResourceView(8, desc.tetCornerRefs.gpuAddress());
    commandList->SetComputeRootShaderResourceView(9, desc.boneMatrices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(10, desc.frameIndices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(11, desc.initialWeights.gpuAddress());
    commandList->SetComputeRootShaderResourceView(12, desc.boneDualQuaternions.gpuAddress());
    commandList->SetComputeRootShaderResourceView(13, desc.tetDqReferenceBones.gpuAddress());
    commandList->SetComputeRootShaderResourceView(14, desc.batchSampleIndices.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(15, desc.logits.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(16, desc.weights.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(17, desc.gradW.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(18, desc.adamM.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(19, desc.adamV.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(20, desc.partialTetCornerGrad.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(21, desc.batchTetPositions.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(22, desc.batchTetDqStates.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(23, desc.batchResiduals.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(24, desc.sampleCornerBoneGrad.gpuAddress());
    commandList->SetComputeRootUnorderedAccessView(25, desc.dqsClipScales.gpuAddress());
}

// Records the GPU softmax pass that converts logits to dense tet weights. This pass runs before
// loss/gradient evaluation and before final weight readback.
inline void recordD3D12OptimizerSoftmaxCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuOptimizerDispatchDesc& desc)
{
    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerSoftmaxPSO.Get());
    commandList->Dispatch(d3d12DispatchCount(desc.tetVertexCount, 64, "D3D12 optimizer softmax dispatch"), 1, 1);
    recordD3D12UavBarrier(commandList, desc.weights.resource);
}

// Records only the dense tet-position precompute used by the optimizer.  This
// is exposed separately so a host can pre-skin the cage once for a frame tile,
// then evaluate any number of cached reconstruction-loss sample tiles without
// repeating the O(tetVertexCount * boneCount) skinning work. The caller owns
// the subsequent UAV-to-NON_PIXEL_SHADER_RESOURCE state transition for
// batchTetPositions before binding it as cachedTetPositions.
inline void recordD3D12OptimizerPrecomputeTetCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuOptimizerDispatchDesc& desc)
{
    if (desc.batchFrameCount == 0)
        throw std::runtime_error("D3D12 optimizer tet precompute dispatch has an empty frame batch");

    const UINT64 frameTetCount = d3d12CheckedOptimizerIndexProduct(
        desc.batchFrameCount,
        desc.tetVertexCount,
        "D3D12 optimizer cached tet-position extent");
    const UINT64 denseWeightCount = d3d12CheckedOptimizerIndexProduct(
        desc.tetVertexCount,
        desc.boneCount,
        "D3D12 optimizer dense tet-weight extent");
    (void)frameTetCount;
    (void)denseWeightCount;
    d3d12ValidateDispatchDimension(desc.batchFrameCount, "D3D12 optimizer tet-precompute frame dispatch");

    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerPrecomputeTetPSO.Get());
    commandList->Dispatch(
        d3d12DispatchCount(desc.tetVertexCount, 64, "D3D12 optimizer tet precompute dispatch"),
        desc.batchFrameCount,
        1);
    recordD3D12UavBarrier(commandList, desc.batchTetPositions.resource);
    recordD3D12UavBarrier(commandList, desc.batchTetDqStates.resource);
}

// Records one bounded GPU minibatch gradient sequence. Each stage overwrites
// its complete logical output before the following UAV barrier; no stale
// accumulation or explicit clear pass is required.
inline void recordD3D12OptimizerGradientCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuOptimizerDispatchDesc& desc)
{
    if (desc.batchFrameCount == 0 || desc.batchSampleCount == 0)
        throw std::runtime_error("D3D12 Adam gradient dispatch has an empty minibatch");

    const UINT64 frameTetCount = d3d12CheckedOptimizerIndexProduct(desc.batchFrameCount, desc.tetVertexCount, "D3D12 optimizer cached tet-position extent");
    const UINT64 frameSampleCount = d3d12CheckedOptimizerIndexProduct(desc.batchFrameCount, desc.batchSampleCount, "D3D12 optimizer residual extent");
    const UINT64 clipScaleCount = d3d12CheckedOptimizerIndexProduct(frameSampleCount, 4u, "D3D12 optimizer DQS clip-scale extent");
    const UINT64 sampleCornerCount = d3d12CheckedOptimizerIndexProduct(desc.batchSampleCount, 4u, "D3D12 optimizer sample-corner extent");
    const UINT64 sampleGradientCount = d3d12CheckedOptimizerIndexProduct(sampleCornerCount, desc.boneCount, "D3D12 optimizer sample-gradient extent");
    const UINT64 tetCornerCount = d3d12CheckedOptimizerIndexProduct(desc.tetCount, 4u, "D3D12 optimizer tet-corner extent");
    const UINT64 tetCornerGradientCount = d3d12CheckedOptimizerIndexProduct(tetCornerCount, desc.boneCount, "D3D12 optimizer tet-corner gradient extent");
    const UINT64 vertexGradientCount = d3d12CheckedOptimizerIndexProduct(desc.tetVertexCount, desc.boneCount, "D3D12 optimizer vertex-gradient extent");
    (void)frameTetCount;
    (void)clipScaleCount;
    (void)sampleGradientCount;
    (void)tetCornerGradientCount;
    (void)vertexGradientCount;

    const UINT sampleGroups = d3d12DispatchCount(desc.batchSampleCount, 64, "D3D12 optimizer minibatch-sample dispatch");
    const UINT boneGroups = d3d12DispatchCount(desc.boneCount, 64, "D3D12 optimizer bone dispatch");
    const UINT cornerBoneGroups = d3d12DispatchCount(
        static_cast<UINT64>(desc.boneCount) * 4ull,
        64,
        "D3D12 optimizer corner-bone dispatch");
    d3d12ValidateDispatchDimension(desc.batchFrameCount, "D3D12 optimizer batch-frame dispatch");
    d3d12ValidateDispatchDimension(static_cast<UINT64>(desc.batchFrameCount) * 4ull, "D3D12 optimizer frame-corner dispatch");
    d3d12ValidateDispatchDimension(desc.batchSampleCount, "D3D12 optimizer sample-gradient dispatch");
    d3d12ValidateDispatchDimension(tetCornerCount, "D3D12 optimizer tet-corner dispatch");
    d3d12ValidateDispatchDimension(desc.tetVertexCount, "D3D12 optimizer vertex dispatch");

    recordD3D12OptimizerPrecomputeTetCommands(commandList, kernels, desc);

    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerResidualPSO.Get());
    commandList->Dispatch(sampleGroups, desc.batchFrameCount, 1);
    recordD3D12UavBarrier(commandList, desc.batchResiduals.resource);

    if ((desc.skinningModel == 1u || desc.skinningModel == 2u) && desc.dualQuaternionGradientClip > 0.0f)
    {
        d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerDqsClipScalePSO.Get());
        commandList->Dispatch(sampleGroups, desc.batchFrameCount * 4u, 1);
        recordD3D12UavBarrier(commandList, desc.dqsClipScales.resource);
    }

    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerSampleCornerBoneGradientPSO.Get());
    commandList->Dispatch(cornerBoneGroups, desc.batchSampleCount, 1);
    recordD3D12UavBarrier(commandList, desc.sampleCornerBoneGrad.resource);

    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerTetCornerGradientPSO.Get());
    commandList->Dispatch(boneGroups, static_cast<UINT>(tetCornerCount), 1);
    recordD3D12UavBarrier(commandList, desc.partialTetCornerGrad.resource);

    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerReduceVertexGradientPSO.Get());
    commandList->Dispatch(boneGroups, desc.tetVertexCount, 1);
    recordD3D12UavBarrier(commandList, desc.gradW.resource);
}

// Records one GPU Adam update over the dense all-bone tet logits. Moments and logits remain
// GPU-resident across iterations for performance.
inline void recordD3D12OptimizerAdamUpdateCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuOptimizerDispatchDesc& desc)
{
    d3d12BindOptimizerRoot(commandList, kernels, desc, kernels.optimizerAdamUpdatePSO.Get());
    commandList->Dispatch(d3d12DispatchCount(desc.tetVertexCount, 64, "D3D12 optimizer Adam-update dispatch"), 1, 1);
    recordD3D12UavBarrier(commandList, desc.logits.resource);
    recordD3D12UavBarrier(commandList, desc.adamM.resource);
    recordD3D12UavBarrier(commandList, desc.adamV.resource);
}

// Records the shared GPU reconstruction-loss reduction used by diagnostics and Adam.
inline void recordD3D12ReconstructionLossCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuReconstructionDispatchDesc& desc,
    ID3D12PipelineState* pipelineState,
    const char* operationName)
{
    if (!commandList) throw std::runtime_error("D3D12 command list is null");
    if (!kernels.reconstructionRootSignature || !pipelineState)
        throw std::runtime_error(std::string(operationName) + " kernels were not initialized");
    if (desc.batchFrameCount == 0 || desc.batchSampleCount == 0 ||
        desc.tetVertexCount == 0 || desc.boneCount == 0)
        throw std::runtime_error(std::string(operationName) + " dispatch has empty input dimensions");

    const std::string sampleDispatchName = std::string(operationName) + " sample-block dispatch";
    const std::string frameDispatchName = std::string(operationName) + " frame dispatch";
    const std::uint32_t sampleBlockCount = d3d12DispatchCount(
        desc.batchSampleCount,
        128,
        sampleDispatchName.c_str());
    d3d12ValidateDispatchDimension(desc.batchFrameCount, frameDispatchName.c_str());
    const UINT64 partialStatsCount = d3d12CheckedOptimizerIndexProduct(
        desc.batchFrameCount,
        sampleBlockCount,
        "D3D12 reconstruction partial-statistics extent");
    (void)partialStatsCount;

    auto packFloat = [](float value) -> std::uint32_t
    {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &value, sizeof(value));
        return bits;
    };
    const std::uint32_t constants[16] = {
        desc.batchFrameCount,
        desc.batchSampleCount,
        sampleBlockCount,
        desc.tetVertexCount,
        desc.boneCount,
        desc.sourceInfluenceCount,
        desc.tetInfluenceCount,
        desc.skinningModel,
        packFloat(desc.dualQuaternionNormalizeEpsilon),
        0, 0, 0, 0, 0, 0, 0
    };

    commandList->SetComputeRootSignature(kernels.reconstructionRootSignature.Get());
    commandList->SetPipelineState(pipelineState);
    commandList->SetComputeRoot32BitConstants(0, 16, constants, 0);
    commandList->SetComputeRootShaderResourceView(1, desc.samples.gpuAddress());
    commandList->SetComputeRootShaderResourceView(2, desc.sampleBoneIDs.gpuAddress());
    commandList->SetComputeRootShaderResourceView(3, desc.sampleBoneWeights.gpuAddress());
    commandList->SetComputeRootShaderResourceView(4, desc.tetVertices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(5, desc.tetBoneIDs.gpuAddress());
    commandList->SetComputeRootShaderResourceView(6, desc.tetBoneWeights.gpuAddress());
    commandList->SetComputeRootShaderResourceView(7, desc.boneMatrices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(8, desc.frameIndices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(9, desc.sampleIndices.gpuAddress());
    commandList->SetComputeRootShaderResourceView(10, desc.denseTetWeights.gpuAddress());
    commandList->SetComputeRootShaderResourceView(11, desc.boneDualQuaternions.gpuAddress());
    commandList->SetComputeRootShaderResourceView(12, desc.tetDqReferenceBones.gpuAddress());
    // Existing fixed/dense shaders do not read t12, but bind a valid fallback
    // root descriptor for validation-friendly use of their shared root signature.
    const D3D12_GPU_VIRTUAL_ADDRESS cachedTetPositionsAddress = desc.cachedTetPositions.resource
        ? desc.cachedTetPositions.gpuAddress()
        : desc.tetVertices.gpuAddress();
    commandList->SetComputeRootShaderResourceView(13, cachedTetPositionsAddress);
    commandList->SetComputeRootUnorderedAccessView(14, desc.partialStatsOut.gpuAddress());
    commandList->Dispatch(sampleBlockCount, desc.batchFrameCount, 1);
    recordD3D12UavBarrier(commandList, desc.partialStatsOut.resource);
}

// Records reconstruction-error diagnostics for fixed-count cage influences.
inline void recordD3D12ReconstructionErrorCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuReconstructionDispatchDesc& desc)
{
    const UINT64 fixedWeightCount = d3d12CheckedOptimizerIndexProduct(
        desc.tetVertexCount,
        desc.tetInfluenceCount,
        "D3D12 reconstruction fixed tet-weight extent");
    (void)fixedWeightCount;
    recordD3D12ReconstructionLossCommands(
        commandList,
        kernels,
        desc,
        kernels.reconstructionFixedPSO.Get(),
        "D3D12 reconstruction");
}

// Records dense-weight loss evaluation for optimizer validation.
inline void recordD3D12OptimizerDenseLossCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuReconstructionDispatchDesc& desc)
{
    const UINT64 denseWeightCount = d3d12CheckedOptimizerIndexProduct(
        desc.tetVertexCount,
        desc.boneCount,
        "D3D12 optimizer dense-loss tet-weight extent");
    (void)denseWeightCount;
    recordD3D12ReconstructionLossCommands(
        commandList,
        kernels,
        desc,
        kernels.optimizerDenseLossPSO.Get(),
        "D3D12 optimizer dense-loss");
}

// Records optimizer loss evaluation from positions produced by
// recordD3D12OptimizerPrecomputeTetCommands().  Cached positions are indexed by
// local frame slot, so the reconstruction and precompute descriptors must use
// the same frame batch/order. Sample-index buffers may be independently tiled.
inline void recordD3D12OptimizerCachedLossCommands(
    ID3D12GraphicsCommandList* commandList,
    const D3D12GpuBuilderKernels& kernels,
    const D3D12GpuReconstructionDispatchDesc& desc)
{
    if (!desc.cachedTetPositions.resource)
        throw std::runtime_error("D3D12 optimizer cached-loss dispatch has no cached tet-position buffer");
    const UINT64 frameTetCount = d3d12CheckedOptimizerIndexProduct(
        desc.batchFrameCount,
        desc.tetVertexCount,
        "D3D12 optimizer cached-loss tet-position extent");
    (void)frameTetCount;
    recordD3D12ReconstructionLossCommands(
        commandList,
        kernels,
        desc,
        kernels.optimizerCachedLossPSO.Get(),
        "D3D12 optimizer cached-loss");
}

// Creates a D3D12 buffer in the requested heap and initial state. Callers that track states should
// prefer COMMON for default-heap buffers and record explicit copy/SRV/UAV transitions.
inline Microsoft::WRL::ComPtr<ID3D12Resource> createD3D12Buffer(
    ID3D12Device* device,
    UINT64 byteSize,
    D3D12_HEAP_TYPE heapType,
    D3D12_RESOURCE_STATES initialState,
    D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE)
{
    if (!device) throw std::runtime_error("D3D12 device is null");
    D3D12_HEAP_PROPERTIES heap{};
    heap.Type = heapType;
    heap.CPUPageProperty = D3D12_CPU_PAGE_PROPERTY_UNKNOWN;
    heap.MemoryPoolPreference = D3D12_MEMORY_POOL_UNKNOWN;
    heap.CreationNodeMask = 1;
    heap.VisibleNodeMask = 1;

    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Alignment = 0;
    desc.Width = std::max<UINT64>(1, byteSize);
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.Format = DXGI_FORMAT_UNKNOWN;
    desc.SampleDesc.Count = 1;
    desc.SampleDesc.Quality = 0;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    desc.Flags = flags;

    Microsoft::WRL::ComPtr<ID3D12Resource> resource;
    TetCageAPI::detail::d3d12::throwIfFailed(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, initialState, nullptr, IID_PPV_ARGS(&resource)), "CreateCommittedResource(buffer)");
    D3D12_HEAP_PROPERTIES actualHeap{};
    D3D12_HEAP_FLAGS actualFlags = D3D12_HEAP_FLAG_NONE;
    TetCageAPI::detail::d3d12::throwIfFailed(
        resource->GetHeapProperties(&actualHeap, &actualFlags),
        "GetHeapProperties(buffer)");
    if (actualHeap.Type != heapType)
    {
        throw std::runtime_error(
            "D3D12 buffer was created in a different heap type than requested.");
    }
    return resource;
}

template <class T>
inline Microsoft::WRL::ComPtr<ID3D12Resource> createAndFillD3D12UploadBuffer(ID3D12Device* device, const std::vector<T>& data)
{
    if (sizeof(T) != 0 && data.size() > static_cast<std::size_t>(std::numeric_limits<UINT64>::max() / sizeof(T)))
    {
        throw std::runtime_error("D3D12 upload buffer byte size overflows UINT64");
    }
    // Empty typed uploads still need to be large enough for callers that copy
    // max(1, elementCount) typed elements into a matching default buffer.
    const UINT64 byteSize = std::max<UINT64>(
        static_cast<UINT64>(sizeof(T)),
        static_cast<UINT64>(data.size()) * static_cast<UINT64>(sizeof(T)));
    Microsoft::WRL::ComPtr<ID3D12Resource> upload = createD3D12Buffer(device, byteSize, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    void* mapped = nullptr;
    D3D12_RANGE noRead{ 0, 0 };
    TetCageAPI::detail::d3d12::throwIfFailed(upload->Map(0, &noRead, &mapped), "Map(upload buffer)");
    if (!data.empty()) std::memcpy(mapped, data.data(), data.size() * sizeof(T));
    upload->Unmap(0, nullptr);
    return upload;
}

// Records a copy from an upload buffer to a default GPU buffer. The caller still submits and waits
// on the command queue outside the header.
inline void recordD3D12BufferUpload(
    ID3D12GraphicsCommandList* commandList,
    ID3D12Resource* destinationDefaultBuffer,
    ID3D12Resource* sourceUploadBuffer,
    UINT64 byteSize)
{
    if (!commandList || !destinationDefaultBuffer || !sourceUploadBuffer) throw std::runtime_error("Invalid D3D12 upload copy input");
    commandList->CopyBufferRegion(destinationDefaultBuffer, 0, sourceUploadBuffer, 0, byteSize);
}

// Records a copy from a default GPU buffer to a readback buffer.
inline void recordD3D12BufferReadback(
    ID3D12GraphicsCommandList* commandList,
    ID3D12Resource* destinationReadbackBuffer,
    ID3D12Resource* sourceDefaultBuffer,
    UINT64 byteSize)
{
    if (!commandList || !destinationReadbackBuffer || !sourceDefaultBuffer) throw std::runtime_error("Invalid D3D12 readback copy input");
    commandList->CopyBufferRegion(destinationReadbackBuffer, 0, sourceDefaultBuffer, 0, byteSize);
}

// Maps a D3D12 readback buffer into a typed CPU vector.
template <class T>
inline std::vector<T> mapD3D12ReadbackBuffer(ID3D12Resource* readbackBuffer, std::size_t elementCount)
{
    if (!readbackBuffer) throw std::runtime_error("Readback buffer is null");
    std::vector<T> out(elementCount);
    if (elementCount == 0) return out;
    void* mapped = nullptr;
    D3D12_RANGE readRange{ 0, elementCount * sizeof(T) };
    const HRESULT mapHr = readbackBuffer->Map(0, &readRange, &mapped);
    if (FAILED(mapHr))
    {
        std::ostringstream oss;
        oss << "Map(readback buffer) failed for " << (elementCount * sizeof(T))
            << " bytes (HRESULT 0x" << std::hex << static_cast<unsigned long>(mapHr) << std::dec << ")";
        Microsoft::WRL::ComPtr<ID3D12Device> device;
        if (SUCCEEDED(readbackBuffer->GetDevice(IID_PPV_ARGS(&device))) && device)
        {
            const HRESULT removed = device->GetDeviceRemovedReason();
            if (FAILED(removed))
            {
                oss << "; device removed reason 0x" << std::hex << static_cast<unsigned long>(removed) << std::dec;
            }
        }
        throw std::runtime_error(oss.str());
    }
    std::memcpy(out.data(), mapped, elementCount * sizeof(T));
    D3D12_RANGE noWrite{ 0, 0 };
    readbackBuffer->Unmap(0, &noWrite);
    return out;
}


} } // namespace TetCageAPI::skinned
#endif
