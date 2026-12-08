// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Optional D3D12 backend for skinned cage-weight optimization and final
// reconstruction-error evaluation. This sample layer selects and reports an
// adapter, stages CPU data into GPU-local DEFAULT buffers, executes bounded
// compute batches, reads only explicit results back to the CPU, and translates
// device-removal/DRED information into actionable diagnostics. Topology,
// clipping, ownership, and file-format work remain in the portable CPU path.
//
// Reading map:
//   1. Adapter enumeration/selection establishes capabilities and memory budget.
//   2. Tracked buffer helpers enforce DEFAULT, UPLOAD-staging, and READBACK roles.
//   3. The optimizer path prepares immutable samples, runs tiled Adam dispatches,
//      reuses input buffers across bounded submissions, and overlaps exact
//      CPU checkpoint scoring/repair with GPU lookahead when host threads allow.
//   4. The diagnostic path evaluates the same direct reconstruction contract and
//      reads back only aggregate/per-tet results.
//   5. Failure helpers name the active stage and correlate DRED evidence with
//      tracked allocation names, heap types, sizes, and GPU virtual addresses.

#include "pch.h"

#include "GpuAssistD3D12.h"

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <cmath>
#include <stdexcept>
#include <string>
#include <sstream>
#include <utility>
#include <vector>
#include <future>
#include <chrono>

#ifdef D3D12_GPU_SUPPORT
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <d3d12.h>
#include <d3d12sdklayers.h>
#include <dxgi1_6.h>
#include <wrl/client.h>

#pragma comment(lib, "d3d12.lib")
#pragma comment(lib, "dxgi.lib")
#pragma comment(lib, "d3dcompiler.lib")

namespace SampleGpu
{
namespace
{
using Microsoft::WRL::ComPtr;

void throwIfFailed(HRESULT hr, const char* what);

constexpr std::size_t kD3D12SampleTileSize = 32768;
constexpr std::size_t kD3D12FrameTileSize = 1;
constexpr std::size_t kD3D12OptimizerFrameCap = 16;
constexpr std::size_t kD3D12MaxOptimizerSampleGradientBytes = 128ull * 1024ull * 1024ull;
constexpr std::size_t kPriorityRefreshSampleCap = 4096;
constexpr std::size_t kPriorityRefreshFrameCap = 4;

static_assert(sizeof(SkinnedTetCageAPI::D3D12GpuVec3) == 12, "D3D12GpuVec3 must match HLSL float3");
static_assert(sizeof(SkinnedTetCageAPI::D3D12GpuDualQuaternion) == 48, "D3D12GpuDualQuaternion must match HLSL GpuDualQuat");
static_assert(sizeof(SkinnedTetCageAPI::D3D12GpuDqState) == 48, "D3D12GpuDqState must match HLSL GpuDqState");
static_assert(sizeof(float) == 4, "D3D12 optimizer shaders require 32-bit float");

std::string narrowAdapterName(const wchar_t* name)
{
    if (!name || !*name) return std::string("<unnamed adapter>");
    const int count = WideCharToMultiByte(CP_UTF8, 0, name, -1, nullptr, 0, nullptr, nullptr);
    if (count <= 1) return std::string("<adapter name conversion failed>");
    std::string out(static_cast<std::size_t>(count), '\0');
    WideCharToMultiByte(CP_UTF8, 0, name, -1, &out[0], count, nullptr, nullptr);
    out.pop_back();
    return out;
}

std::wstring widenUtf8(const std::string& text)
{
    if (text.empty()) return std::wstring();
    const int count = MultiByteToWideChar(
        CP_UTF8,
        MB_ERR_INVALID_CHARS,
        text.data(),
        static_cast<int>(text.size()),
        nullptr,
        0);
    if (count <= 0)
    {
        // Debug labels are diagnostic-only. Preserve ASCII labels even when a
        // caller supplies malformed UTF-8 rather than allowing naming to alter
        // execution or throw from an allocation helper.
        return std::wstring(text.begin(), text.end());
    }
    std::wstring out(static_cast<std::size_t>(count), L'\0');
    MultiByteToWideChar(
        CP_UTF8,
        MB_ERR_INVALID_CHARS,
        text.data(),
        static_cast<int>(text.size()),
        &out[0],
        count);
    return out;
}

std::string dredObjectName(const char* ansiName, const wchar_t* wideName, const char* fallback)
{
    if (wideName && *wideName) return narrowAdapterName(wideName);
    if (ansiName && *ansiName) return std::string(ansiName);
    return std::string(fallback);
}

const char* breadcrumbOperationName(D3D12_AUTO_BREADCRUMB_OP op)
{
    // Numeric operation codes avoid depending on SDK enum availability.
    switch (static_cast<unsigned int>(op))
    {
    case 0: return "SetMarker";
    case 1: return "BeginEvent";
    case 2: return "EndEvent";
    case 3: return "DrawInstanced";
    case 4: return "DrawIndexedInstanced";
    case 5: return "ExecuteIndirect";
    case 6: return "Dispatch";
    case 7: return "CopyBufferRegion";
    case 8: return "CopyTextureRegion";
    case 9: return "CopyResource";
    case 10: return "CopyTiles";
    case 11: return "ResolveSubresource";
    case 12: return "ClearRenderTargetView";
    case 13: return "ClearUnorderedAccessView";
    case 14: return "ClearDepthStencilView";
    case 15: return "ResourceBarrier";
    case 16: return "ExecuteBundle";
    case 17: return "Present";
    case 18: return "ResolveQueryData";
    case 19: return "BeginSubmission";
    case 20: return "EndSubmission";
    case 21: return "DecodeFrame";
    case 22: return "ProcessFrames";
    case 23: return "AtomicCopyBufferUINT";
    case 24: return "AtomicCopyBufferUINT64";
    case 25: return "ResolveSubresourceRegion";
    case 26: return "WriteBufferImmediate";
    case 27: return "DecodeFrame1";
    case 28: return "SetProtectedResourceSession";
    case 29: return "DecodeFrame2";
    case 30: return "ProcessFrames1";
    case 31: return "BuildRaytracingAccelerationStructure";
    case 32: return "EmitRaytracingAccelerationStructurePostbuildInfo";
    case 33: return "CopyRaytracingAccelerationStructure";
    case 34: return "DispatchRays";
    case 35: return "InitializeMetaCommand";
    case 36: return "ExecuteMetaCommand";
    case 37: return "EstimateMotion";
    case 38: return "ResolveMotionVectorHeap";
    case 39: return "SetPipelineState1";
    case 40: return "InitializeExtensionCommand";
    case 41: return "ExecuteExtensionCommand";
    case 42: return "DispatchMesh";
    case 43: return "EncodeFrame";
    case 44: return "ResolveEncoderOutputMetadata";
    case 45: return "Barrier";
    case 46: return "BeginCommandList";
    case 47: return "DispatchGraph";
    case 48: return "SetProgram";
    case 49: return "ProcessFrames2";
    default: return "Unknown";
    }
}

const char* dredAllocationTypeName(D3D12_DRED_ALLOCATION_TYPE type)
{
    // DRED allocation values are DDI handle values and are intentionally not
    // contiguous. Numeric matching avoids references to enum members introduced
    // only by newer SDK revisions.
    switch (static_cast<unsigned int>(type))
    {
    case 19: return "command queue";
    case 20: return "command allocator";
    case 21: return "pipeline state";
    case 22: return "command list";
    case 23: return "fence";
    case 24: return "descriptor heap";
    case 25: return "heap";
    case 27: return "query heap";
    case 28: return "command signature";
    case 29: return "pipeline library";
    case 30: return "video decoder";
    case 32: return "video processor";
    case 34: return "resource";
    case 35: return "pass";
    case 36: return "crypto session";
    case 37: return "crypto-session policy";
    case 38: return "protected-resource session";
    case 39: return "video-decoder heap";
    case 40: return "command pool";
    case 41: return "command recorder";
    case 42: return "state object";
    case 43: return "meta command";
    case 44: return "scheduling group";
    case 45: return "video motion estimator";
    case 46: return "video motion-vector heap";
    case 47: return "video extension command";
    case 48: return "video encoder";
    case 49: return "video-encoder heap";
    case 0xffffffffu: return "invalid";
    default: return "unknown";
    }
}

const char* d3d12HeapTypeName(D3D12_HEAP_TYPE type)
{
    switch (type)
    {
    case D3D12_HEAP_TYPE_DEFAULT: return "DEFAULT";
    case D3D12_HEAP_TYPE_UPLOAD: return "UPLOAD";
    case D3D12_HEAP_TYPE_READBACK: return "READBACK";
    case D3D12_HEAP_TYPE_CUSTOM: return "CUSTOM";
    default: return "UNKNOWN";
    }
}

void setD3D12ObjectName(ID3D12Object* object, const wchar_t* name)
{
    if (object && name) object->SetName(name);
}

void configureD3D12Diagnostics()
{
#if defined(_DEBUG)
    ComPtr<ID3D12Debug> debug;
    if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&debug)))) debug->EnableDebugLayer();
#endif
    ComPtr<ID3D12DeviceRemovedExtendedDataSettings> settings;
    if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&settings))))
    {
        settings->SetAutoBreadcrumbsEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
        settings->SetPageFaultEnablement(D3D12_DRED_ENABLEMENT_FORCED_ON);
    }
}

struct SelectedAdapter
{
    ComPtr<IDXGIAdapter1> adapter;
    DXGI_ADAPTER_DESC1 desc{};
    std::size_t selectionIndex = 0;
};

struct AdapterCandidate
{
    ComPtr<IDXGIAdapter1> adapter;
    DXGI_ADAPTER_DESC1 desc{};
    bool software = false;
    bool usable = false;
    D3D_FEATURE_LEVEL maxFeatureLevel = D3D_FEATURE_LEVEL_11_0;
    D3D12_RESOURCE_BINDING_TIER resourceBindingTier = D3D12_RESOURCE_BINDING_TIER_1;
    bool architectureKnown = false;
    bool uma = false;
    bool cacheCoherentUma = false;
    bool tileBasedRenderer = false;
    std::string rejectionReason;
};

ComPtr<IDXGIFactory4> createDxgiFactory()
{
    UINT factoryFlags = 0;
#if defined(_DEBUG)
    factoryFlags |= DXGI_CREATE_FACTORY_DEBUG;
#endif
    ComPtr<IDXGIFactory4> factoryBase;
    HRESULT factoryHr = CreateDXGIFactory2(factoryFlags, IID_PPV_ARGS(&factoryBase));
#if defined(_DEBUG)
    // The DXGI debug component is optional even in a Debug build. Retry without
    // the flag rather than making GPU support depend on Graphics Tools.
    if (FAILED(factoryHr)) factoryHr = CreateDXGIFactory2(0, IID_PPV_ARGS(&factoryBase));
#endif
    if (FAILED(factoryHr)) throwIfFailed(factoryHr, "CreateDXGIFactory2 failed");
    return factoryBase;
}

bool sameLuid(const LUID& a, const LUID& b)
{
    return a.HighPart == b.HighPart && a.LowPart == b.LowPart;
}

std::string asciiLower(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c)
    {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

void probeAdapterCandidate(AdapterCandidate& candidate)
{
    candidate.software = (candidate.desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) != 0;
    if (candidate.software)
    {
        candidate.rejectionReason = "software adapter";
        return;
    }

    ComPtr<ID3D12Device> probe;
    const HRESULT createHr = D3D12CreateDevice(
        candidate.adapter.Get(),
        D3D_FEATURE_LEVEL_11_0,
        IID_PPV_ARGS(&probe));
    if (FAILED(createHr))
    {
        std::ostringstream reason;
        reason << "D3D12 feature level 11_0 device creation failed (HRESULT 0x"
               << std::hex << static_cast<unsigned long>(createHr) << std::dec << ")";
        candidate.rejectionReason = reason.str();
        return;
    }

    D3D12_FEATURE_DATA_D3D12_OPTIONS bindingOptions{};
    if (FAILED(probe->CheckFeatureSupport(
            D3D12_FEATURE_D3D12_OPTIONS,
            &bindingOptions,
            sizeof(bindingOptions))))
    {
        candidate.rejectionReason = "D3D12_OPTIONS query failed";
        return;
    }
    candidate.resourceBindingTier = bindingOptions.ResourceBindingTier;

    const D3D_FEATURE_LEVEL requestedLevels[] = {
        D3D_FEATURE_LEVEL_12_1,
        D3D_FEATURE_LEVEL_12_0,
        D3D_FEATURE_LEVEL_11_1,
        D3D_FEATURE_LEVEL_11_0
    };
    D3D12_FEATURE_DATA_FEATURE_LEVELS featureLevels{};
    featureLevels.NumFeatureLevels = static_cast<UINT>(
        sizeof(requestedLevels) / sizeof(requestedLevels[0]));
    featureLevels.pFeatureLevelsRequested = requestedLevels;
    if (FAILED(probe->CheckFeatureSupport(
            D3D12_FEATURE_FEATURE_LEVELS,
            &featureLevels,
            sizeof(featureLevels))))
    {
        candidate.rejectionReason = "D3D12 feature-level query failed";
        return;
    }
    candidate.maxFeatureLevel = featureLevels.MaxSupportedFeatureLevel;

    D3D12_FEATURE_DATA_ARCHITECTURE1 architecture{};
    architecture.NodeIndex = 0;
    if (SUCCEEDED(probe->CheckFeatureSupport(
            D3D12_FEATURE_ARCHITECTURE1,
            &architecture,
            sizeof(architecture))))
    {
        candidate.architectureKnown = true;
        candidate.uma = architecture.UMA != FALSE;
        candidate.cacheCoherentUma = architecture.CacheCoherentUMA != FALSE;
        candidate.tileBasedRenderer = architecture.TileBasedRenderer != FALSE;
    }

    // The optimizer root signature exposes u0..u10. Tier 1 at FL 11_0
    // guarantees only eight UAV bindings; Tier 2+ or FL 11_1+ is sufficient.
    candidate.usable = candidate.resourceBindingTier >= D3D12_RESOURCE_BINDING_TIER_2 ||
                       candidate.maxFeatureLevel >= D3D_FEATURE_LEVEL_11_1;
    if (!candidate.usable)
    {
        candidate.rejectionReason =
            "requires Resource Binding Tier 2 or feature level 11_1 for 11 UAV root bindings";
    }
}

std::vector<AdapterCandidate> enumerateAdapterCandidates()
{
    ComPtr<IDXGIFactory4> factoryBase = createDxgiFactory();
    ComPtr<IDXGIFactory6> factory;
    factoryBase.As(&factory);

    std::vector<AdapterCandidate> candidates;
    auto appendUnique = [&](ComPtr<IDXGIAdapter1> adapter)
    {
        if (!adapter) return;
        DXGI_ADAPTER_DESC1 desc{};
        if (FAILED(adapter->GetDesc1(&desc))) return;
        for (const AdapterCandidate& existing : candidates)
        {
            if (sameLuid(existing.desc.AdapterLuid, desc.AdapterLuid)) return;
        }
        AdapterCandidate candidate;
        candidate.adapter = std::move(adapter);
        candidate.desc = desc;
        probeAdapterCandidate(candidate);
        candidates.push_back(std::move(candidate));
    };

    for (UINT index = 0; factory; ++index)
    {
        ComPtr<IDXGIAdapter1> adapter;
        const HRESULT hr = factory->EnumAdapterByGpuPreference(
            index,
            DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE,
            IID_PPV_ARGS(&adapter));
        if (hr == DXGI_ERROR_NOT_FOUND) break;
        if (FAILED(hr)) throwIfFailed(hr, "EnumAdapterByGpuPreference failed");
        appendUnique(std::move(adapter));
    }

    // Append anything omitted by preference enumeration, preserving the
    // high-performance order above while remaining complete on hybrid systems.
    for (UINT index = 0;; ++index)
    {
        ComPtr<IDXGIAdapter1> adapter;
        const HRESULT hr = factoryBase->EnumAdapters1(index, &adapter);
        if (hr == DXGI_ERROR_NOT_FOUND) break;
        if (FAILED(hr)) throwIfFailed(hr, "EnumAdapters1 failed");
        appendUnique(std::move(adapter));
    }
    return candidates;
}

void printAdapterCandidate(const AdapterCandidate& candidate, std::size_t index, std::ostream& output)
{
    constexpr double invGiB = 1.0 / (1024.0 * 1024.0 * 1024.0);
    output << "  [" << index << "] " << narrowAdapterName(candidate.desc.Description)
           << " (vendor 0x" << std::hex << candidate.desc.VendorId
           << ", device 0x" << candidate.desc.DeviceId << std::dec
           << ", LUID " << candidate.desc.AdapterLuid.HighPart << ":"
           << static_cast<unsigned long>(candidate.desc.AdapterLuid.LowPart)
           << ", dedicated VRAM "
           << static_cast<double>(candidate.desc.DedicatedVideoMemory) * invGiB << " GiB"
           << ", max FL 0x" << std::hex
           << static_cast<unsigned int>(candidate.maxFeatureLevel) << std::dec
           << ", binding tier " << static_cast<unsigned int>(candidate.resourceBindingTier);
    if (candidate.architectureKnown)
    {
        output << ", UMA " << (candidate.uma ? "yes" : "no")
               << ", cache-coherent UMA " << (candidate.cacheCoherentUma ? "yes" : "no")
               << ", tile-based " << (candidate.tileBasedRenderer ? "yes" : "no");
    }
    output << ") - " << (candidate.usable ? "usable" : "rejected");
    if (!candidate.usable && !candidate.rejectionReason.empty())
        output << ": " << candidate.rejectionReason;
    output << "\n";

    ComPtr<IDXGIAdapter3> adapter3;
    if (SUCCEEDED(candidate.adapter.As(&adapter3)) && adapter3)
    {
        for (const auto group : { DXGI_MEMORY_SEGMENT_GROUP_LOCAL, DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL })
        {
            DXGI_QUERY_VIDEO_MEMORY_INFO info{};
            if (SUCCEEDED(adapter3->QueryVideoMemoryInfo(0, group, &info)))
            {
                output << "      "
                       << (group == DXGI_MEMORY_SEGMENT_GROUP_LOCAL ? "LOCAL" : "NON_LOCAL")
                       << " budget " << static_cast<double>(info.Budget) * invGiB
                       << " GiB, usage " << static_cast<double>(info.CurrentUsage) * invGiB
                       << " GiB\n";
            }
        }
    }
}

SelectedAdapter selectAdapter(const GpuAdapterSelector& selector, bool logCandidates)
{
    const std::vector<AdapterCandidate> candidates = enumerateAdapterCandidates();
    if (logCandidates)
    {
        std::cout << "D3D12 adapter candidates (stable high-performance order):\n";
        for (std::size_t i = 0; i < candidates.size(); ++i)
            printAdapterCandidate(candidates[i], i, std::cout);
    }
    if (candidates.empty()) throw std::runtime_error("DXGI enumerated no adapters");

    std::vector<std::size_t> matches;
    switch (selector.kind)
    {
    case GpuAdapterSelectorKind::Automatic:
        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            if (candidates[i].usable)
            {
                matches.push_back(i);
                break;
            }
        }
        break;
    case GpuAdapterSelectorKind::Index:
        if (selector.index >= candidates.size())
        {
            std::ostringstream message;
            message << "D3D12 adapter index " << selector.index
                    << " is out of range; enumerated " << candidates.size() << " adapters";
            throw std::runtime_error(message.str());
        }
        matches.push_back(static_cast<std::size_t>(selector.index));
        break;
    case GpuAdapterSelectorKind::Luid:
        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            if (candidates[i].desc.AdapterLuid.HighPart == selector.luidHighPart &&
                candidates[i].desc.AdapterLuid.LowPart == selector.luidLowPart)
                matches.push_back(i);
        }
        break;
    case GpuAdapterSelectorKind::NameSubstring:
    {
        const std::string needle = asciiLower(selector.nameSubstring);
        if (needle.empty()) throw std::runtime_error("D3D12 adapter name selector is empty");
        for (std::size_t i = 0; i < candidates.size(); ++i)
        {
            if (asciiLower(narrowAdapterName(candidates[i].desc.Description)).find(needle) != std::string::npos)
                matches.push_back(i);
        }
        break;
    }
    }

    if (matches.empty())
        throw std::runtime_error("No D3D12 adapter matches the requested selector and capability requirements");
    if (matches.size() > 1)
    {
        std::ostringstream message;
        message << "D3D12 adapter selector is ambiguous; matching indices";
        for (std::size_t index : matches) message << " " << index;
        throw std::runtime_error(message.str());
    }
    const std::size_t index = matches.front();
    const AdapterCandidate& candidate = candidates[index];
    if (!candidate.usable)
    {
        std::ostringstream message;
        message << "D3D12 adapter [" << index << "] "
                << narrowAdapterName(candidate.desc.Description) << " is unusable: "
                << candidate.rejectionReason;
        throw std::runtime_error(message.str());
    }
    if (logCandidates)
        std::cout << "D3D12 selected adapter [" << index << "]: "
                  << narrowAdapterName(candidate.desc.Description) << "\n";
    return SelectedAdapter{ candidate.adapter, candidate.desc, index };
}

void throwIfFailed(HRESULT hr, const char* what)
{
    if (FAILED(hr))
    {
        std::ostringstream oss;
        oss << what << " (HRESULT 0x" << std::hex << static_cast<unsigned long>(hr) << std::dec << ")";
        throw std::runtime_error(oss.str());
    }
}

std::size_t checkedSizeProduct(std::size_t a, std::size_t b, const char* label)
{
    if (b != 0 && a > std::numeric_limits<std::size_t>::max() / b)
    {
        std::ostringstream oss;
        oss << label << " overflows size_t (" << a << " * " << b << ")";
        throw std::runtime_error(oss.str());
    }
    return a * b;
}

std::uint32_t checkedU32Count(std::size_t value, const char* label)
{
    if (value > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
    {
        std::ostringstream oss;
        oss << label << " exceeds uint32 indexing (" << value << ")";
        throw std::runtime_error(oss.str());
    }
    return static_cast<std::uint32_t>(value);
}

struct PartialStatsAccumulator
{
    double sumDistance = 0.0;
    double sumDistanceSquared = 0.0;
    double minDistance = std::numeric_limits<double>::infinity();
    double maxDistance = 0.0;
    double totalWeight = 0.0;
    std::size_t observationCount = 0;

    void add(const std::vector<SkinnedTetCageAPI::D3D12GpuPartialErrorStats>& partials)
    {
        for (const auto& p : partials)
        {
            if (p.observationCount == 0 || p.totalWeight <= 0.0f) continue;
            sumDistance += static_cast<double>(p.sumDistance);
            sumDistanceSquared += static_cast<double>(p.sumDistanceSquared);
            minDistance = std::min(minDistance, static_cast<double>(p.minDistance));
            maxDistance = std::max(maxDistance, static_cast<double>(p.maxDistance));
            totalWeight += static_cast<double>(p.totalWeight);
            observationCount += static_cast<std::size_t>(p.observationCount);
        }
    }

    SkinnedTetCageAPI::ReconstructionErrorStats finish(std::size_t sampleCount, std::size_t frameCount) const
    {
        SkinnedTetCageAPI::ReconstructionErrorStats stats;
        stats.computed = true;
        stats.sampleVertexCount = sampleCount;
        stats.frameCount = frameCount;
        stats.observationCount = observationCount;
        stats.totalObservationWeight = totalWeight;
        if (observationCount > 0 && totalWeight > 1.0e-30)
        {
            stats.minDistance = std::isfinite(minDistance) ? minDistance : 0.0;
            stats.maxDistance = maxDistance;
            stats.averageDistance = sumDistance / totalWeight;
            stats.meanSquaredDistance = sumDistanceSquared / totalWeight;
            stats.rmsDistance = std::sqrt(stats.meanSquaredDistance);
        }
        return stats;
    }
};

template <class T>
UINT64 checkedByteSizeForCount(std::size_t count, const char* label)
{
    const std::size_t bytes = checkedSizeProduct(std::max<std::size_t>(1, count), sizeof(T), label);
    return static_cast<UINT64>(bytes);
}

// Minimal state-transition helper used by the sample app's one-shot GPU jobs.
// The API header records compute dispatches but intentionally does not own
// command submission or global resource-state tracking.  This sample keeps a
// small state value next to each temporary buffer and emits explicit barriers
// before copies/readbacks.
void transition(ID3D12GraphicsCommandList* cl, ID3D12Resource* r, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
{
    if (before == after) return;
    D3D12_RESOURCE_BARRIER b{};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    b.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
    b.Transition.pResource = r;
    b.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    b.Transition.StateBefore = before;
    b.Transition.StateAfter = after;
    cl->ResourceBarrier(1, &b);
}

// Self-contained D3D12 context for the sample app.  A production integration
// would normally reuse an existing device, queue, allocator pool, and fence.
// Here we create a private device/queue so that reconstruction diagnostics
// and the optional tet-weight optimizer can be exercised without changing the public
// header-only API contract.
struct GpuContext
{
    struct BufferAllocationRecord
    {
        std::string name;
        std::string role;
        D3D12_HEAP_TYPE heapType = D3D12_HEAP_TYPE_CUSTOM;
        UINT64 logicalBytes = 0;
        UINT64 allocationBytes = 0;
        D3D12_GPU_VIRTUAL_ADDRESS vaBegin = 0;
        D3D12_GPU_VIRTUAL_ADDRESS vaEnd = 0;
    };

    ComPtr<IDXGIAdapter1> adapter;
    ComPtr<IDXGIAdapter3> adapter3;
    DXGI_ADAPTER_DESC1 adapterDesc{};
    ComPtr<ID3D12Device> device;
    ComPtr<ID3D12CommandQueue> queue;
    ComPtr<ID3D12CommandAllocator> allocator;
    ComPtr<ID3D12GraphicsCommandList> commandList;
    ComPtr<ID3D12Fence> fence;
    HANDLE fenceEvent = nullptr;
    UINT64 fenceValue = 0;
    std::string activeStage = "initialization";
    bool architectureInfoAvailable = false;
    bool isUma = false;
    bool isCacheCoherentUma = false;
    bool isTileBasedRenderer = false;
    UINT64 nextBufferAllocationId = 0;
    std::size_t printedBufferAllocationCount = 0;
    bool printedBufferAllocationSuppression = false;
    std::vector<BufferAllocationRecord> bufferAllocationHistory;
    SkinnedTetCageAPI::D3D12GpuBuilderKernels kernels;

    BufferAllocationRecord trackBufferAllocation(
        ID3D12Resource* resource,
        const char* suppliedLabel,
        const char* role,
        D3D12_HEAP_TYPE expectedHeapType,
        UINT64 logicalBytes)
    {
        BufferAllocationRecord record;
        record.role = role && *role ? role : "buffer";
        record.logicalBytes = logicalBytes;
        record.heapType = expectedHeapType;
        if (!resource) return record;

        const std::string baseLabel = suppliedLabel && *suppliedLabel
                                          ? std::string(suppliedLabel)
                                          : std::string("unlabeled buffer");
        std::ostringstream name;
        name << "TetCage " << baseLabel << " [" << record.role << "] #"
             << ++nextBufferAllocationId;
        record.name = name.str();
        const std::wstring wideName = widenUtf8(record.name);
        if (!wideName.empty()) resource->SetName(wideName.c_str());

        D3D12_HEAP_PROPERTIES heapProperties{};
        D3D12_HEAP_FLAGS heapFlags = D3D12_HEAP_FLAG_NONE;
        checkWorkHr(
            resource->GetHeapProperties(&heapProperties, &heapFlags),
            "GetHeapProperties failed during GPU-local resource audit");
        record.heapType = heapProperties.Type;
        if (record.heapType != expectedHeapType)
        {
            throw std::runtime_error(
                "D3D12 GPU-local resource policy violation for \"" +
                record.name + "\": expected " +
                d3d12HeapTypeName(expectedHeapType) + " heap, got " +
                d3d12HeapTypeName(record.heapType) + ".");
        }

        const D3D12_RESOURCE_DESC desc = resource->GetDesc();
        const D3D12_RESOURCE_ALLOCATION_INFO allocation =
            device->GetResourceAllocationInfo(0, 1, &desc);
        record.allocationBytes = allocation.SizeInBytes == std::numeric_limits<UINT64>::max()
                                     ? desc.Width
                                     : allocation.SizeInBytes;
        record.vaBegin = resource->GetGPUVirtualAddress();
        if (record.vaBegin != 0)
        {
            record.vaEnd = record.allocationBytes > std::numeric_limits<UINT64>::max() - record.vaBegin
                               ? std::numeric_limits<UINT64>::max()
                               : record.vaBegin + record.allocationBytes;
        }

        bufferAllocationHistory.push_back(record);

        // The complete history remains available for page-fault correlation.
        // Keep routine stdout bounded because iteration-local upload buffers can
        // otherwise produce thousands of lines in a long optimizer run.
        constexpr std::size_t routinePrintCap = 128;
        constexpr UINT64 alwaysPrintThreshold = 64ull * 1024ull * 1024ull;
        if (printedBufferAllocationCount < routinePrintCap ||
            record.allocationBytes >= alwaysPrintThreshold)
        {
            ++printedBufferAllocationCount;
            std::cout << "D3D12 buffer: \"" << record.name << "\", heap "
                      << d3d12HeapTypeName(record.heapType)
                      << ", logical " << record.logicalBytes
                      << " bytes, allocation " << record.allocationBytes << " bytes";
            if (record.vaBegin != 0)
            {
                std::cout << ", GPU VA [0x" << std::hex
                          << static_cast<unsigned long long>(record.vaBegin)
                          << ", 0x" << static_cast<unsigned long long>(record.vaEnd)
                          << ")" << std::dec;
            }
            else
            {
                std::cout << ", GPU VA unavailable";
            }
            std::cout << "\n";
        }
        else if (!printedBufferAllocationSuppression)
        {
            printedBufferAllocationSuppression = true;
            std::cout << "D3D12 buffer: routine allocation logging capped after "
                      << routinePrintCap
                      << " records; names and VA ranges remain tracked for DRED correlation\n";
        }
        return record;
    }

    void reportTrackedAllocationsForVa(D3D12_GPU_VIRTUAL_ADDRESS faultVa) const
    {
        if (faultVa == 0) return;
        std::size_t matchCount = 0;
        for (auto it = bufferAllocationHistory.rbegin();
             it != bufferAllocationHistory.rend();
             ++it)
        {
            if (it->vaBegin == 0 || faultVa < it->vaBegin || faultVa >= it->vaEnd) continue;
            std::cerr << "    tracked-history[" << matchCount << "] \"" << it->name
                      << "\": role " << it->role
                      << ", heap " << d3d12HeapTypeName(it->heapType)
                      << ", logical " << it->logicalBytes
                      << " bytes, allocation " << it->allocationBytes
                      << " bytes, GPU VA [0x" << std::hex
                      << static_cast<unsigned long long>(it->vaBegin)
                      << ", 0x" << static_cast<unsigned long long>(it->vaEnd)
                      << ")" << std::dec << "\n";
            if (++matchCount == 64) break;
        }
        if (matchCount == 0)
        {
            std::cerr << "    tracked-history: no recorded TetCage buffer range contains the fault VA\n";
        }
        else if (matchCount == 64)
        {
            std::cerr << "    tracked-history: output truncated after 64 matching allocation records\n";
        }
    }

    HRESULT queryVideoMemoryInfo(
        DXGI_MEMORY_SEGMENT_GROUP group,
        DXGI_QUERY_VIDEO_MEMORY_INFO& info) const
    {
        info = DXGI_QUERY_VIDEO_MEMORY_INFO{};
        if (!adapter3) return E_NOINTERFACE;
        return adapter3->QueryVideoMemoryInfo(0, group, &info);
    }

    UINT64 availableBudgetBytes(DXGI_MEMORY_SEGMENT_GROUP group) const
    {
        DXGI_QUERY_VIDEO_MEMORY_INFO info{};
        if (FAILED(queryVideoMemoryInfo(group, info))) return 0;
        return info.Budget > info.CurrentUsage ? info.Budget - info.CurrentUsage : 0;
    }

    // A caller planning a large allocation should not consume the complete
    // process budget. Keep both a fixed reserve for driver/runtime allocations
    // and a proportional reserve for concurrent desktop activity. Returning
    // zero on an unavailable query makes it impossible to mistake an unknown
    // budget for permission to allocate an unbounded buffer.
    UINT64 safeAvailableBudgetBytes(
        DXGI_MEMORY_SEGMENT_GROUP group,
        UINT64 fixedReserveBytes = 64ull * 1024ull * 1024ull,
        double usableFraction = 0.80) const
    {
        const UINT64 available = availableBudgetBytes(group);
        if (available <= fixedReserveBytes) return 0;
        const double clampedFraction = std::max(0.0, std::min(1.0, usableFraction));
        const long double safe = static_cast<long double>(available - fixedReserveBytes) * clampedFraction;
        return safe >= static_cast<long double>(std::numeric_limits<UINT64>::max())
                   ? std::numeric_limits<UINT64>::max()
                   : static_cast<UINT64>(safe);
    }

    UINT64 safeAvailablePrimaryBudgetBytes(
        UINT64 fixedReserveBytes = 64ull * 1024ull * 1024ull,
        double usableFraction = 0.80) const
    {
        // On UMA, DXGI's LOCAL segment is the shared physical memory available
        // to the GPU; on discrete adapters it is dedicated video memory. Thus
        // LOCAL is the appropriate first budget for default-heap resources on
        // both architectures. Fall back only for unusual drivers that expose
        // the query solely through NON_LOCAL.
        DXGI_QUERY_VIDEO_MEMORY_INFO local{};
        if (SUCCEEDED(queryVideoMemoryInfo(DXGI_MEMORY_SEGMENT_GROUP_LOCAL, local)) &&
            local.Budget != 0)
        {
            return safeAvailableBudgetBytes(
                DXGI_MEMORY_SEGMENT_GROUP_LOCAL,
                fixedReserveBytes,
                usableFraction);
        }
        return safeAvailableBudgetBytes(
            DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL,
            fixedReserveBytes,
            usableFraction);
    }

    void logVideoMemoryInfo(const char* reason, std::ostream& output = std::cout) const
    {
        const char* label = reason && *reason ? reason : "snapshot";
        constexpr double invGiB = 1.0 / (1024.0 * 1024.0 * 1024.0);
        auto printGroup = [&](DXGI_MEMORY_SEGMENT_GROUP group, const char* groupName)
        {
            DXGI_QUERY_VIDEO_MEMORY_INFO info{};
            const HRESULT hr = queryVideoMemoryInfo(group, info);
            if (FAILED(hr))
            {
                output << "D3D12 video-memory " << label << " " << groupName
                       << ": QueryVideoMemoryInfo unavailable (HRESULT 0x"
                       << std::hex << static_cast<unsigned long>(hr) << std::dec << ")\n";
                return;
            }
            const UINT64 available = info.Budget > info.CurrentUsage ? info.Budget - info.CurrentUsage : 0;
            output << "D3D12 video-memory " << label << " " << groupName
                   << ": budget " << static_cast<double>(info.Budget) * invGiB
                   << " GiB, current usage " << static_cast<double>(info.CurrentUsage) * invGiB
                   << " GiB, available " << static_cast<double>(available) * invGiB
                   << " GiB, current reservation " << static_cast<double>(info.CurrentReservation) * invGiB
                   << " GiB, available for reservation " << static_cast<double>(info.AvailableForReservation) * invGiB
                   << " GiB\n";
        };
        printGroup(DXGI_MEMORY_SEGMENT_GROUP_LOCAL, "LOCAL");
        printGroup(DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, "NON_LOCAL");
    }

    explicit GpuContext(const GpuAdapterSelector& adapterSelector = {})
    {
        configureD3D12Diagnostics();
        SelectedAdapter selected = selectAdapter(adapterSelector, true);
        adapter = selected.adapter;
        adapterDesc = selected.desc;
        throwIfFailed(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(&device)), "D3D12CreateDevice failed");
        adapter.As(&adapter3);

        D3D12_FEATURE_DATA_ARCHITECTURE1 architecture{};
        architecture.NodeIndex = 0;
        if (SUCCEEDED(device->CheckFeatureSupport(
                D3D12_FEATURE_ARCHITECTURE1,
                &architecture,
                sizeof(architecture))))
        {
            architectureInfoAvailable = true;
            isUma = architecture.UMA != FALSE;
            isCacheCoherentUma = architecture.CacheCoherentUMA != FALSE;
            isTileBasedRenderer = architecture.TileBasedRenderer != FALSE;
        }

        const double dedicatedGiB = static_cast<double>(adapterDesc.DedicatedVideoMemory) / (1024.0 * 1024.0 * 1024.0);
        std::cout << "D3D12 adapter [" << selected.selectionIndex << "]: "
                  << narrowAdapterName(adapterDesc.Description)
                  << " (vendor 0x" << std::hex << adapterDesc.VendorId
                  << ", device 0x" << adapterDesc.DeviceId << std::dec
                  << ", LUID " << adapterDesc.AdapterLuid.HighPart << ":"
                  << static_cast<unsigned long>(adapterDesc.AdapterLuid.LowPart)
                  << ", dedicated VRAM " << dedicatedGiB << " GiB)\n";
        if (architectureInfoAvailable)
        {
            std::cout << "D3D12 architecture: UMA " << (isUma ? "yes" : "no")
                      << ", cache-coherent UMA " << (isCacheCoherentUma ? "yes" : "no")
                      << ", tile-based renderer " << (isTileBasedRenderer ? "yes" : "no") << "\n";
        }
        else
        {
            std::cout << "D3D12 architecture: D3D12_FEATURE_ARCHITECTURE1 unavailable\n";
        }
        logVideoMemoryInfo("initial");

        D3D12_COMMAND_QUEUE_DESC q{};
        q.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
        q.Priority = D3D12_COMMAND_QUEUE_PRIORITY_NORMAL;
        q.Flags = D3D12_COMMAND_QUEUE_FLAG_NONE;
        q.NodeMask = 0;
        throwIfFailed(device->CreateCommandQueue(&q, IID_PPV_ARGS(&queue)), "CreateCommandQueue failed");
        throwIfFailed(device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&allocator)), "CreateCommandAllocator failed");
        throwIfFailed(device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, allocator.Get(), nullptr, IID_PPV_ARGS(&commandList)), "CreateCommandList failed");
        throwIfFailed(commandList->Close(), "Close initial command list failed");
        throwIfFailed(device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&fence)), "CreateFence failed");
        setD3D12ObjectName(device.Get(), L"TetCage D3D12 device");
        setD3D12ObjectName(queue.Get(), L"TetCage D3D12 direct queue");
        setD3D12ObjectName(allocator.Get(), L"TetCage D3D12 command allocator");
        setD3D12ObjectName(commandList.Get(), L"TetCage D3D12 command list");
        setD3D12ObjectName(fence.Get(), L"TetCage D3D12 fence");
        kernels.initialize(device.Get());
        // Allocate the raw Win32 handle only after every throwing COM/PSO
        // initialization step so a constructor failure cannot leak it.
        fenceEvent = CreateEvent(nullptr, FALSE, FALSE, nullptr);
        if (!fenceEvent) throw std::runtime_error("CreateEvent failed for D3D12 fence");
    }

    ~GpuContext()
    {
        if (fenceEvent) CloseHandle(fenceEvent);
    }

    void begin(const char* stage = nullptr)
    {
        throwIfFailed(allocator->Reset(), "Command allocator reset failed");
        throwIfFailed(commandList->Reset(allocator.Get(), nullptr), "Command list reset failed");
        if (stage) markStage(stage);
    }

    void markStage(const std::string& stage)
    {
        activeStage = stage.empty() ? std::string("unspecified GPU work") : stage;
        commandList->SetMarker(0, activeStage.data(), static_cast<UINT>(activeStage.size()));
    }

    void reportDeviceRemoved(HRESULT reason) const
    {
        std::cerr << "D3D12 device removal diagnostics: stage = \"" << activeStage
                  << "\", reason = 0x" << std::hex
                  << static_cast<std::uint32_t>(reason) << std::dec << "\n";
        logVideoMemoryInfo("device-removed", std::cerr);

        ComPtr<ID3D12DeviceRemovedExtendedData> dred;
        if (FAILED(device.As(&dred)) || !dred)
        {
            std::cerr << "  DRED is unavailable from this device/runtime.\n";
            return;
        }

        D3D12_DRED_AUTO_BREADCRUMBS_OUTPUT breadcrumbs{};
        if (SUCCEEDED(dred->GetAutoBreadcrumbsOutput(&breadcrumbs)))
        {
            std::size_t nodeCount = 0;
            for (const D3D12_AUTO_BREADCRUMB_NODE* node = breadcrumbs.pHeadAutoBreadcrumbNode;
                 node && nodeCount < 32;
                 node = node->pNext, ++nodeCount)
            {
                const UINT completedRaw = node->pLastBreadcrumbValue ? *node->pLastBreadcrumbValue : 0;
                const UINT completed = std::min(completedRaw, node->BreadcrumbCount);
                const std::string listName = dredObjectName(
                    node->pCommandListDebugNameA,
                    node->pCommandListDebugNameW,
                    "<unnamed command list>");
                const std::string queueName = dredObjectName(
                    node->pCommandQueueDebugNameA,
                    node->pCommandQueueDebugNameW,
                    "<unnamed command queue>");
                std::cerr << "  breadcrumb[" << nodeCount << "] command list \"" << listName
                          << "\", queue \"" << queueName << "\": completed "
                          << completedRaw << " of " << node->BreadcrumbCount << " commands\n";

                if (node->pCommandHistory && node->BreadcrumbCount != 0)
                {
                    // Show a bounded window around the first unfinished op.
                    // It gives a useful dispatch/barrier/copy sequence without
                    // flooding logs from a long command list.
                    constexpr UINT historyRadius = 12;
                    const UINT first = completed > historyRadius ? completed - historyRadius : 0;
                    const UINT last = std::min(node->BreadcrumbCount, completed + historyRadius + 1);
                    std::cerr << "    operation history [" << first << ".." << (last - 1) << "]:\n";
                    for (UINT i = first; i < last; ++i)
                    {
                        const D3D12_AUTO_BREADCRUMB_OP op = node->pCommandHistory[i];
                        const char* status = i < completed ? "completed" : (i == completed ? "next/possibly active" : "pending");
                        std::cerr << "      [" << i << "] " << breadcrumbOperationName(op)
                                  << " (op " << static_cast<unsigned int>(op) << ", " << status << ")\n";
                    }
                    if (first != 0 || last != node->BreadcrumbCount)
                    {
                        std::cerr << "      (history window truncated; total operations "
                                  << node->BreadcrumbCount << ")\n";
                    }
                }
                else
                {
                    std::cerr << "    operation history unavailable.\n";
                }
            }
            if (nodeCount == 0) std::cerr << "  DRED auto-breadcrumb chain is empty.\n";
            else if (nodeCount == 32) std::cerr << "  DRED auto-breadcrumb chain truncated after 32 command lists.\n";
        }

        D3D12_DRED_PAGE_FAULT_OUTPUT pageFault{};
        if (SUCCEEDED(dred->GetPageFaultAllocationOutput(&pageFault)))
        {
            std::size_t liveCount = 0;
            for (const D3D12_DRED_ALLOCATION_NODE* node = pageFault.pHeadExistingAllocationNode;
                 node && liveCount < 1024;
                 node = node->pNext) ++liveCount;
            std::size_t freedCount = 0;
            for (const D3D12_DRED_ALLOCATION_NODE* node = pageFault.pHeadRecentFreedAllocationNode;
                 node && freedCount < 1024;
                 node = node->pNext) ++freedCount;
            std::cerr << "  page-fault VA = 0x" << std::hex
                      << static_cast<unsigned long long>(pageFault.PageFaultVA) << std::dec
                      << ", matching live allocations (capped) = " << liveCount
                      << ", recent freed allocations (capped) = " << freedCount << "\n";
            reportTrackedAllocationsForVa(pageFault.PageFaultVA);

            auto printAllocations = [](
                const char* category,
                const D3D12_DRED_ALLOCATION_NODE* head)
            {
                std::size_t index = 0;
                constexpr std::size_t printCap = 64;
                for (const D3D12_DRED_ALLOCATION_NODE* node = head;
                     node && index < printCap;
                     node = node->pNext, ++index)
                {
                    const std::string name = dredObjectName(
                        node->ObjectNameA,
                        node->ObjectNameW,
                        "<unnamed allocation>");
                    std::cerr << "    " << category << "[" << index << "] \"" << name
                              << "\": type " << dredAllocationTypeName(node->AllocationType)
                              << " (" << static_cast<unsigned int>(node->AllocationType) << ")\n";
                }
                if (index == 0) std::cerr << "    " << category << ": none\n";
                else if (index == printCap) std::cerr << "    " << category << ": output truncated after " << printCap << " allocations\n";
            };
            printAllocations("live", pageFault.pHeadExistingAllocationNode);
            printAllocations("recent-freed", pageFault.pHeadRecentFreedAllocationNode);
        }
    }

    [[noreturn]] void throwDeviceRemoved(HRESULT reason) const
    {
        reportDeviceRemoved(reason);
        std::ostringstream oss;
        oss << "D3D12 device was removed or reset while executing stage \"" << activeStage
            << "\" (reason 0x" << std::hex << static_cast<std::uint32_t>(reason) << std::dec << ")";
        throw std::runtime_error(oss.str());
    }

    void checkWorkHr(HRESULT hr, const char* what) const
    {
        if (SUCCEEDED(hr)) return;
        const HRESULT removed = device ? device->GetDeviceRemovedReason() : S_OK;
        if (FAILED(removed)) throwDeviceRemoved(removed);
        throwIfFailed(hr, what);
    }

    void waitForFenceValue(UINT64 requiredFenceValue, const std::string& stage)
    {
        activeStage = stage.empty() ? std::string("unspecified GPU fence wait") : stage;
        const UINT64 initiallyCompleted = fence->GetCompletedValue();
        if (initiallyCompleted == std::numeric_limits<UINT64>::max())
        {
            const HRESULT removed = device->GetDeviceRemovedReason();
            throwDeviceRemoved(FAILED(removed) ? removed : DXGI_ERROR_DEVICE_REMOVED);
        }
        if (initiallyCompleted < requiredFenceValue)
        {
            checkWorkHr(
                fence->SetEventOnCompletion(requiredFenceValue, fenceEvent),
                "SetEventOnCompletion failed");
            for (;;)
            {
                const DWORD waitResult = WaitForSingleObject(fenceEvent, 1000);
                if (waitResult == WAIT_OBJECT_0) break;
                if (waitResult == WAIT_TIMEOUT)
                {
                    const HRESULT removed = device->GetDeviceRemovedReason();
                    if (FAILED(removed)) throwDeviceRemoved(removed);
                    continue;
                }
                std::ostringstream oss;
                oss << "D3D12 fence wait failed during stage \"" << activeStage
                    << "\" (WaitForSingleObject result " << waitResult << ")";
                throw std::runtime_error(oss.str());
            }
        }
        const HRESULT removed = device->GetDeviceRemovedReason();
        if (FAILED(removed)) throwDeviceRemoved(removed);
    }

    void submitAndWait(const std::string& stage)
    {
        markStage(stage);
        checkWorkHr(commandList->Close(), "Command list close failed");
        ID3D12CommandList* lists[] = { commandList.Get() };
        queue->ExecuteCommandLists(1, lists);
        ++fenceValue;
        checkWorkHr(queue->Signal(fence.Get(), fenceValue), "Queue fence signal failed");
        waitForFenceValue(fenceValue, stage);
    }
};

// Temporary structured-buffer wrapper.  GPU work uses default-heap buffers.
// Upload/readback buffers are kept alive until the command list has completed;
// this is essential because D3D12 copy commands only reference resources, they
// do not copy immediately when the command is recorded.
struct GpuBuffer
{
    ComPtr<ID3D12Resource> gpu;
    ComPtr<ID3D12Resource> upload;
    ComPtr<ID3D12Resource> readback;
    GpuContext::BufferAllocationRecord gpuAllocation;
    GpuContext::BufferAllocationRecord uploadAllocation;
    GpuContext::BufferAllocationRecord readbackAllocation;
    UINT64 bytes = 0;
    D3D12_RESOURCE_STATES state = D3D12_RESOURCE_STATE_COMMON;

    SkinnedTetCageAPI::D3D12BufferRef ref() const { return SkinnedTetCageAPI::D3D12BufferRef{ gpu.Get(), 0 }; }

    // Upload buffers only need to survive until the command list containing the
    // copy has completed.  The optimizer can allocate very large sample and
    // dense state buffers, so retaining every upload heap until function exit
    // substantially increases memory pressure and can turn the next readback Map
    // into the first visible failure.
    void releaseUpload() { upload.Reset(); }
};

struct OptimizerInputUploads
{
    GpuBuffer frames, samples, ranges;
    detail::GpuOptimizerUploadLayout layout;
    ComPtr<ID3D12Resource> upload;
    unsigned char* mapped=nullptr;
    OptimizerInputUploads(GpuContext& ctx,const detail::GpuOptimizerUploadLayout& inputLayout)
        : layout(inputLayout)
    {
        auto create=[&](GpuBuffer& buffer,std::size_t bytes,const char* label)
        {
            buffer.bytes=bytes;
            buffer.gpu=SkinnedTetCageAPI::createD3D12Buffer(ctx.device.Get(),bytes,
                D3D12_HEAP_TYPE_DEFAULT,D3D12_RESOURCE_STATE_COMMON);
            buffer.gpuAllocation=ctx.trackBufferAllocation(buffer.gpu.Get(),label,"persistent input",
                D3D12_HEAP_TYPE_DEFAULT,bytes);
        };
        create(frames,layout.frameBytes,"optimizer persistent frame indices");
        create(samples,layout.sampleBytes,"optimizer persistent sample indices");
        create(ranges,layout.rangeBytes,"optimizer persistent tet ranges");
        upload=SkinnedTetCageAPI::createD3D12Buffer(ctx.device.Get(),layout.totalBytes,
            D3D12_HEAP_TYPE_UPLOAD,D3D12_RESOURCE_STATE_GENERIC_READ);
        ctx.trackBufferAllocation(upload.Get(),"optimizer immutable input slots","upload staging",
            D3D12_HEAP_TYPE_UPLOAD,layout.totalBytes);
        void* data=nullptr;D3D12_RANGE noRead{0,0};
        ctx.checkWorkHr(upload->Map(0,&noRead,&data),"Map optimizer persistent input upload failed");
        mapped=static_cast<unsigned char*>(data);
    }
    OptimizerInputUploads(const OptimizerInputUploads&)=delete;
    OptimizerInputUploads& operator=(const OptimizerInputUploads&)=delete;
    ~OptimizerInputUploads()
    {
        if(mapped){D3D12_RANGE written{0,layout.totalBytes};upload->Unmap(0,&written);}
    }
    void writeAndRecord(GpuContext& ctx,std::size_t slot,
        const std::vector<std::uint32_t>& frameIndices,
        const std::vector<std::uint32_t>& sampleIndices,
        const std::vector<SkinnedTetCageAPI::D3D12GpuUint2>& tetRanges)
    {
        const std::size_t base=layout.slotOffset(slot);
        auto copy=[&](GpuBuffer& destination,std::size_t offset,const void* source,std::size_t bytes)
        {
            if(bytes>destination.bytes)throw std::runtime_error("GPU input exceeds its persistent capacity");
            std::memcpy(mapped+base+offset,source,bytes);
            transition(ctx.commandList.Get(),destination.gpu.Get(),destination.state,D3D12_RESOURCE_STATE_COPY_DEST);
            ctx.commandList->CopyBufferRegion(destination.gpu.Get(),0,upload.Get(),base+offset,bytes);
            transition(ctx.commandList.Get(),destination.gpu.Get(),D3D12_RESOURCE_STATE_COPY_DEST,
                D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
            destination.state=D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
        };
        copy(frames,0,frameIndices.data(),frameIndices.size()*sizeof(std::uint32_t));
        copy(samples,layout.sampleOffset,sampleIndices.data(),sampleIndices.size()*sizeof(std::uint32_t));
        copy(ranges,layout.rangeOffset,tetRanges.data(),tetRanges.size()*sizeof(tetRanges[0]));
    }
};

template <class T>
GpuBuffer uploadStructuredBuffer(
    GpuContext& ctx,
    const std::vector<T>& data,
    const char* label = nullptr)
{
    // The API helper fills an upload buffer on the CPU.  We then copy it into a
    // default-heap buffer and transition that buffer to an SRV state because the
    // compute shaders consume all input arrays through root SRV descriptors.
    GpuBuffer b;
    const char* effectiveLabel = label && *label ? label : "structured input";
    b.bytes = checkedByteSizeForCount<T>(data.size(), "D3D12 structured upload buffer");
    // Buffers are effectively created in COMMON on modern D3D12 runtimes.  Be
    // explicit here instead of requesting COPY_DEST/UAV at creation time; this
    // avoids debug-layer CREATERESOURCE_STATE_IGNORED noise and keeps the small
    // GpuBuffer::state tracker aligned with the actual transition history.
    b.gpu = SkinnedTetCageAPI::createD3D12Buffer(ctx.device.Get(), b.bytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COMMON);
    b.upload = SkinnedTetCageAPI::createAndFillD3D12UploadBuffer(ctx.device.Get(), data);
    b.gpuAllocation = ctx.trackBufferAllocation(
        b.gpu.Get(), effectiveLabel, "default SRV", D3D12_HEAP_TYPE_DEFAULT, b.bytes);
    b.uploadAllocation = ctx.trackBufferAllocation(
        b.upload.Get(), effectiveLabel, "upload staging", D3D12_HEAP_TYPE_UPLOAD, b.bytes);
    transition(ctx.commandList.Get(), b.gpu.Get(), D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_STATE_COPY_DEST);
    SkinnedTetCageAPI::recordD3D12BufferUpload(ctx.commandList.Get(), b.gpu.Get(), b.upload.Get(), b.bytes);
    transition(ctx.commandList.Get(), b.gpu.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    b.state = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    return b;
}

template <class T>
GpuBuffer makeUavOutputBuffer(
    GpuContext& ctx,
    std::size_t count,
    const char* label = nullptr)
{
    GpuBuffer b;
    const char* effectiveLabel = label && *label ? label : "UAV output";
    b.bytes = checkedByteSizeForCount<T>(count, "D3D12 UAV output buffer");
    b.gpu = SkinnedTetCageAPI::createD3D12Buffer(
        ctx.device.Get(),
        b.bytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COMMON,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    transition(ctx.commandList.Get(), b.gpu.Get(), D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    b.readback = SkinnedTetCageAPI::createD3D12Buffer(ctx.device.Get(), b.bytes, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
    b.gpuAllocation = ctx.trackBufferAllocation(
        b.gpu.Get(), effectiveLabel, "default UAV", D3D12_HEAP_TYPE_DEFAULT, b.bytes);
    b.readbackAllocation = ctx.trackBufferAllocation(
        b.readback.Get(), effectiveLabel, "readback", D3D12_HEAP_TYPE_READBACK, b.bytes);
    b.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    return b;
}

template <class T>
GpuBuffer uploadUavBuffer(
    GpuContext& ctx,
    const std::vector<T>& data,
    bool createReadback = false,
    const char* label = nullptr)
{
    // Mutable optimizer arrays such as logits and Adam moments live in
    // default-heap UAV buffers.  Only buffers that are explicitly read by the
    // CPU need a readback heap, keeping dense optimizer memory proportional
    // to the GPU state rather than duplicating every array for CPU access.
    GpuBuffer b;
    const char* effectiveLabel = label && *label ? label : "uploaded UAV";
    b.bytes = checkedByteSizeForCount<T>(data.size(), "D3D12 uploaded UAV buffer");
    b.gpu = SkinnedTetCageAPI::createD3D12Buffer(
        ctx.device.Get(),
        b.bytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COMMON,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    b.upload = SkinnedTetCageAPI::createAndFillD3D12UploadBuffer(ctx.device.Get(), data);
    if (createReadback) b.readback = SkinnedTetCageAPI::createD3D12Buffer(ctx.device.Get(), b.bytes, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
    b.gpuAllocation = ctx.trackBufferAllocation(
        b.gpu.Get(), effectiveLabel, "default UAV", D3D12_HEAP_TYPE_DEFAULT, b.bytes);
    b.uploadAllocation = ctx.trackBufferAllocation(
        b.upload.Get(), effectiveLabel, "upload staging", D3D12_HEAP_TYPE_UPLOAD, b.bytes);
    if (b.readback)
    {
        b.readbackAllocation = ctx.trackBufferAllocation(
            b.readback.Get(), effectiveLabel, "readback", D3D12_HEAP_TYPE_READBACK, b.bytes);
    }
    transition(ctx.commandList.Get(), b.gpu.Get(), D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_STATE_COPY_DEST);
    SkinnedTetCageAPI::recordD3D12BufferUpload(ctx.commandList.Get(), b.gpu.Get(), b.upload.Get(), b.bytes);
    transition(ctx.commandList.Get(), b.gpu.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    b.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    return b;
}

template <class T>
GpuBuffer makeUninitializedUavBuffer(
    GpuContext& ctx,
    std::size_t count,
    bool createReadback = false,
    const char* label = nullptr)
{
    // For buffers completely overwritten by a shader before any read, no CPU
    // upload is needed.  This is used for softmax weights, gradients, and
    // per-tet-corner partials.  The final softmax weight buffer still requests a
    // readback heap because the CPU prunes the dense all-bone weights to the
    // exported fixed influence count after Adam completes.
    GpuBuffer b;
    const char* effectiveLabel = label && *label ? label : "uninitialized UAV";
    b.bytes = checkedByteSizeForCount<T>(count, "D3D12 uninitialized UAV buffer");
    b.gpu = SkinnedTetCageAPI::createD3D12Buffer(
        ctx.device.Get(),
        b.bytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COMMON,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    transition(ctx.commandList.Get(), b.gpu.Get(), D3D12_RESOURCE_STATE_COMMON, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    if (createReadback) b.readback = SkinnedTetCageAPI::createD3D12Buffer(ctx.device.Get(), b.bytes, D3D12_HEAP_TYPE_READBACK, D3D12_RESOURCE_STATE_COPY_DEST);
    b.gpuAllocation = ctx.trackBufferAllocation(
        b.gpu.Get(), effectiveLabel, "default UAV", D3D12_HEAP_TYPE_DEFAULT, b.bytes);
    if (b.readback)
    {
        b.readbackAllocation = ctx.trackBufferAllocation(
            b.readback.Get(), effectiveLabel, "readback", D3D12_HEAP_TYPE_READBACK, b.bytes);
    }
    b.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    return b;
}

template <class T>
std::vector<T> readbackVector(GpuContext& ctx, GpuBuffer& b, std::size_t count, const std::string& stage)
{
    // Readback is a synchronization point: transition the UAV/default buffer to
    // COPY_SOURCE, copy into a readback heap, submit the command list, wait for
    // the fence, then map the CPU-visible readback resource.  The caller starts
    // a new command list after this if more GPU work/readbacks are required.
    if (!b.readback) throw std::runtime_error("Internal D3D12 error: readback requested for a buffer that was created without a readback heap");
    transition(ctx.commandList.Get(), b.gpu.Get(), b.state, D3D12_RESOURCE_STATE_COPY_SOURCE);
    b.state = D3D12_RESOURCE_STATE_COPY_SOURCE;
    SkinnedTetCageAPI::recordD3D12BufferReadback(ctx.commandList.Get(), b.readback.Get(), b.gpu.Get(), b.bytes);
    ctx.submitAndWait(stage);
    try
    {
        return SkinnedTetCageAPI::mapD3D12ReadbackBuffer<T>(b.readback.Get(), count);
    }
    catch (...)
    {
        const HRESULT removed = ctx.device->GetDeviceRemovedReason();
        if (FAILED(removed)) ctx.throwDeviceRemoved(removed);
        throw;
    }
}


} // namespace

void printD3D12Adapters()
{
    configureD3D12Diagnostics();
    const std::vector<AdapterCandidate> candidates = enumerateAdapterCandidates();
    std::cout << "D3D12 adapter candidates (stable high-performance order):\n";
    if (candidates.empty())
    {
        std::cout << "  <none>\n";
        return;
    }
    for (std::size_t i = 0; i < candidates.size(); ++i)
        printAdapterCandidate(candidates[i], i, std::cout);
}

GpuAvailability queryD3D12Availability(const GpuAdapterSelector& adapterSelector)
{
    GpuAvailability a;
    a.compiledWithD3D12 = true;
    try
    {
        configureD3D12Diagnostics();
        const SelectedAdapter selected = selectAdapter(adapterSelector, true);
        ComPtr<ID3D12Device> device;
        throwIfFailed(D3D12CreateDevice(selected.adapter.Get(), D3D_FEATURE_LEVEL_11_0, IID_PPV_ARGS(&device)), "D3D12CreateDevice failed");
        a.available = true;
        a.message = "D3D12 device creation succeeded on " + narrowAdapterName(selected.desc.Description);
    }
    catch (const std::exception& e)
    {
        a.available = false;
        a.message = e.what();
    }
    return a;
}

SkinnedTetCageAPI::ReconstructionErrorStats computeFinalReconstructionErrorD3D12(
    const SkinnedTetCageAPI::BuildInput& buildInput,
    const SkinnedTetCageAPI::BuildResult& result,
    const SkinnedTetCageAPI::BuildOptions& options,
    int threadCount,
    bool verbose,
    const GpuAdapterSelector& adapterSelector)
{
    // GPU reconstruction-error evaluation is a diagnostic/validation path.  The
    // CPU first builds the same non-augmented fp64 clipped samples that the CPU
    // diagnostic uses.  The GPU then evaluates all frame/sample observations and
    // reduces them to partial statistics.  This keeps variable-output clipping
    // and all topology-dependent work on the CPU while moving the very large
    // per-keyframe arithmetic to D3D12.
    if (buildInput.boneSkinningMatrices.empty()) throw std::runtime_error("D3D12 reconstruction error requires BuildInput::boneSkinningMatrices");
    if (buildInput.sourceBoneInfluenceCount <= 0) throw std::runtime_error("D3D12 reconstruction error requires a positive fixed sourceBoneInfluenceCount");
    const int cageInfluenceCount = detail::fixedGpuTetInfluenceCount(result);
    const std::size_t expectedTetInfluenceCount = checkedSizeProduct(
        result.tetVertices.size(),
        static_cast<std::size_t>(cageInfluenceCount),
        "D3D12 reconstruction fixed tet-influence count");
    if (result.tetBoneIDs.size() != expectedTetInfluenceCount ||
        result.tetBoneWeights.size() != result.tetBoneIDs.size())
    {
        throw std::runtime_error("D3D12 reconstruction error expects fixed-count tet bone IDs/weights: tetVertexCount * cageInfluenceCount entries");
    }
    if (buildInput.boneSkinningMatrices.front().empty()) throw std::runtime_error("D3D12 reconstruction error requires at least one bone matrix per frame");
    for (std::size_t f = 1; f < buildInput.boneSkinningMatrices.size(); ++f)
    {
        if (buildInput.boneSkinningMatrices[f].size() != buildInput.boneSkinningMatrices.front().size())
            throw std::runtime_error("D3D12 reconstruction error requires a constant bone count across frames");
    }

    SkinnedTetCageAPI::external::OptimizationMesh tetMesh = SkinnedTetCageAPI::external::makeOptimizationMesh(result);

    // Use the API's canonical diagnostic sample builder. Besides honoring
    // surface exclusion, it understands adaptive static source domains. Rest
    // positions and barycentrics remain fixed while LBS/DQS evaluates motion.
    SkinnedTetCageAPI::BuildOptions diagnosticOptions = options;
    diagnosticOptions.execution.threadCount = threadCount;
    diagnosticOptions.execution.verbose = verbose;
    SkinnedTetCageAPI::external::OptimizationSamples samples =
        SkinnedTetCageAPI::external::makeReconstructionSamplesForDiagnostics(
            buildInput,
            tetMesh,
            result,
            diagnosticOptions,
            "D3D12 reconstruction error");

    if (samples.empty())
    {
        SkinnedTetCageAPI::ReconstructionErrorStats empty;
        empty.computed = false;
        return empty;
    }

    SkinnedTetCageAPI::D3D12GpuPackedOptimizationSamples packed = SkinnedTetCageAPI::makeD3D12GpuOptimizationSamples(samples, buildInput.sourceBoneInfluenceCount);
    std::vector<SkinnedTetCageAPI::D3D12GpuVec3> tetVerts = SkinnedTetCageAPI::makeD3D12GpuVec3Buffer(result.tetVertices);
    std::vector<std::uint32_t> tetBoneIDs(result.tetBoneIDs.size());
    for (std::size_t i = 0; i < tetBoneIDs.size(); ++i) tetBoneIDs[i] = static_cast<std::uint32_t>(std::max(0, result.tetBoneIDs[i]));
    std::vector<float> tetBoneWeights = result.tetBoneWeights;
    const std::size_t boneCount = buildInput.boneSkinningMatrices.front().size();
    checkedSizeProduct(buildInput.boneSkinningMatrices.size(), boneCount, "D3D12 reconstruction frame-bone table count");
    std::vector<SkinnedTetCageAPI::D3D12GpuMat4> boneMatrices = SkinnedTetCageAPI::makeD3D12GpuFlattenedBoneMatrices(buildInput.boneSkinningMatrices);
    const bool useDqsSkinning = SkinnedTetCageAPI::usesDualQuaternion(options.optimization.skinningModel);
    // The D3D12 reconstruction root signature is shared by LBS and DQS. DQS
    // dispatches upload a frame-major table matching boneMatrices:
    //   BoneDualQuats[frame * boneCount + bone].
    // LBS binds an equally sized zero table. Although the selected LBS shader
    // branch never reads it logically, a full extent avoids exposing a tiny
    // root SRV to speculative or validation-time indexing on UMA drivers.
    std::vector<SkinnedTetCageAPI::D3D12GpuDualQuaternion> boneDqs =
        useDqsSkinning ? SkinnedTetCageAPI::makeD3D12GpuFlattenedDualQuaternions(buildInput.boneSkinningMatrices, options)
                       : std::vector<SkinnedTetCageAPI::D3D12GpuDualQuaternion>(boneMatrices.size());

    std::vector<std::uint32_t> tetDqRefs(result.tetVertices.empty() ? 1u : result.tetVertices.size(), 0u);
    if (useDqsSkinning)
    {
        const std::vector<int> refs =
            SkinnedTetCageAPI::external::persistedDqReferenceBonesForDiagnostics(
                result, options, "D3D12 reconstruction error");
        tetDqRefs.resize(refs.empty() ? 1u : refs.size());
        for (std::size_t i = 0; i < refs.size(); ++i)
        {
            if (refs[i] < 0 || static_cast<std::size_t>(refs[i]) >= boneCount)
                throw std::runtime_error(
                    "D3D12 reconstruction DQS reference bone is out of range");
            tetDqRefs[i] = static_cast<std::uint32_t>(refs[i]);
        }
    }
    const std::uint32_t gpuReconTetVertexCount = checkedU32Count(result.tetVertices.size(), "D3D12 reconstruction tet vertex count");
    const std::uint32_t gpuReconBoneCount = checkedU32Count(boneCount, "D3D12 reconstruction bone count");
    const std::uint32_t gpuReconFrameCount = checkedU32Count(buildInput.boneSkinningMatrices.size(), "D3D12 reconstruction frame count");
    const std::uint32_t gpuReconSampleCount = checkedU32Count(packed.samples.size(), "D3D12 reconstruction sample count");
    const std::uint32_t gpuReconInfluenceCount = checkedU32Count(static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 reconstruction source influence count");
    checkedU32Count(checkedSizeProduct(buildInput.boneSkinningMatrices.size(), boneCount, "D3D12 reconstruction frame-bone table count"), "D3D12 reconstruction frame-bone table count");
    checkedU32Count(checkedSizeProduct(packed.samples.size(), static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 reconstruction sample-influence table count"), "D3D12 reconstruction sample-influence table count");
    checkedU32Count(checkedSizeProduct(result.tetVertices.size(), static_cast<std::size_t>(cageInfluenceCount), "D3D12 reconstruction tet-influence table count"), "D3D12 reconstruction tet-influence table count");

    std::vector<std::uint32_t> frameIndices = SkinnedTetCageAPI::makeD3D12GpuIdentityIndexBuffer(buildInput.boneSkinningMatrices.size());
    std::vector<std::uint32_t> sampleIndices = SkinnedTetCageAPI::makeD3D12GpuIdentityIndexBuffer(packed.samples.size());
    std::vector<float> denseTetWeights =  std::vector<float>(1u, 0.0f);

    std::cout << "D3D12 GPU final reconstruction error"
              << ( "")
              << ": samples = " << packed.samples.size()
              << ", frames = " << buildInput.boneSkinningMatrices.size()
              << ", tiled to at most " << kD3D12SampleTileSize
              << " samples x " << kD3D12FrameTileSize << " frame per submission\n";

    GpuContext ctx(adapterSelector);
    ctx.begin("reconstruction static uploads");
    GpuBuffer sampleB = uploadStructuredBuffer(ctx, packed.samples, "reconstruction samples");
    GpuBuffer sampleIdB = uploadStructuredBuffer(ctx, packed.sampleBoneIDs, "reconstruction source bone IDs");
    GpuBuffer sampleWB = uploadStructuredBuffer(ctx, packed.sampleBoneWeights, "reconstruction source bone weights");
    GpuBuffer tetVertB = uploadStructuredBuffer(ctx, tetVerts, "reconstruction tet vertices");
    GpuBuffer tetIdB = uploadStructuredBuffer(ctx, tetBoneIDs, "reconstruction tet bone IDs");
    GpuBuffer tetWB = uploadStructuredBuffer(ctx, tetBoneWeights, "reconstruction tet bone weights");
    GpuBuffer boneB = uploadStructuredBuffer(ctx, boneMatrices, "reconstruction bone matrices");
    GpuBuffer boneDqB = uploadStructuredBuffer(ctx, boneDqs, "reconstruction bone dual quaternions");
    GpuBuffer tetDqRefB = uploadStructuredBuffer(ctx, tetDqRefs, "reconstruction DQ reference bones");
    GpuBuffer frameIdxB = uploadStructuredBuffer(ctx, frameIndices, "reconstruction frame indices");
    GpuBuffer sampleIdxB = uploadStructuredBuffer(ctx, sampleIndices, "reconstruction sample indices");
    GpuBuffer denseB = uploadStructuredBuffer(
        ctx,
        denseTetWeights,
         "reconstruction dense-weight dummy");

    const std::size_t maxReconstructionSampleTile =
        std::min<std::size_t>(kD3D12SampleTileSize, packed.samples.size());
    const std::size_t maxReconstructionPartialCount =
        checkedSizeProduct(
            std::min<std::size_t>(kD3D12FrameTileSize, buildInput.boneSkinningMatrices.size()),
            (maxReconstructionSampleTile + 127u) / 128u,
            "D3D12 reconstruction maximum tile partial count");
    GpuBuffer statsOut = makeUavOutputBuffer<SkinnedTetCageAPI::D3D12GpuPartialErrorStats>(
        ctx,
        maxReconstructionPartialCount,
        "reconstruction reusable partial statistics");

    SkinnedTetCageAPI::D3D12GpuReconstructionDispatchDesc desc{};
    desc.samples = sampleB.ref();
    desc.sampleBoneIDs = sampleIdB.ref();
    desc.sampleBoneWeights = sampleWB.ref();
    desc.tetVertices = tetVertB.ref();
    desc.tetBoneIDs = tetIdB.ref();
    desc.tetBoneWeights = tetWB.ref();
    desc.boneMatrices = boneB.ref();
    desc.boneDualQuaternions = boneDqB.ref();
    desc.tetDqReferenceBones = tetDqRefB.ref();
    desc.frameIndices = frameIdxB.ref();
    desc.sampleIndices = sampleIdxB.ref();
    desc.denseTetWeights = denseB.ref();
    desc.tetVertexCount = gpuReconTetVertexCount;
    desc.boneCount = gpuReconBoneCount;
    desc.sourceInfluenceCount = gpuReconInfluenceCount;
    desc.tetInfluenceCount = checkedU32Count(static_cast<std::size_t>(cageInfluenceCount), "D3D12 reconstruction cage influence count");
    desc.skinningModel = static_cast<std::uint32_t>(options.optimization.skinningModel);
    desc.dualQuaternionNormalizeEpsilon = static_cast<float>(options.optimization.dualQuaternion.normalizeEpsilon);

    // Make upload lifetime explicit. No scoring command can refer to an upload
    // allocation, and all staging heaps are released before the tiled loop.

    ctx.submitAndWait("reconstruction static upload fence");

    for (GpuBuffer* b : { &sampleB, &sampleIdB, &sampleWB, &tetVertB, &tetIdB, &tetWB,
                         &boneB, &boneDqB, &tetDqRefB, &frameIdxB, &sampleIdxB, &denseB })
    {
        b->releaseUpload();
    }

    ctx.logVideoMemoryInfo("reconstruction scoring ready");
    ctx.begin("reconstruction first tile");

    PartialStatsAccumulator accumulatedStats;
    const std::size_t frameTotal = static_cast<std::size_t>(gpuReconFrameCount);
    const std::size_t sampleTotal = static_cast<std::size_t>(gpuReconSampleCount);
    for (std::size_t frameBegin = 0; frameBegin < frameTotal; frameBegin += kD3D12FrameTileSize)
    {
        const std::size_t frameTile = std::min(kD3D12FrameTileSize, frameTotal - frameBegin);

        for (std::size_t sampleBegin = 0; sampleBegin < sampleTotal; sampleBegin += kD3D12SampleTileSize)
        {
            const std::size_t sampleTile = std::min(kD3D12SampleTileSize, sampleTotal - sampleBegin);
            const std::size_t partialCount = checkedSizeProduct(frameTile, (sampleTile + 127u) / 128u, "D3D12 reconstruction tile partial count");
            if (statsOut.state != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
            {
                transition(
                    ctx.commandList.Get(),
                    statsOut.gpu.Get(),
                    statsOut.state,
                    D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
                statsOut.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
            }
            desc.frameIndices = frameIdxB.ref();
            desc.frameIndices.byteOffset = static_cast<UINT64>(checkedSizeProduct(frameBegin, sizeof(std::uint32_t), "D3D12 reconstruction frame-index offset"));
            desc.sampleIndices = sampleIdxB.ref();
            desc.sampleIndices.byteOffset = static_cast<UINT64>(checkedSizeProduct(sampleBegin, sizeof(std::uint32_t), "D3D12 reconstruction sample-index offset"));
            desc.partialStatsOut = statsOut.ref();
            desc.batchFrameCount = checkedU32Count(frameTile, "D3D12 reconstruction tile frame count");
            desc.batchSampleCount = checkedU32Count(sampleTile, "D3D12 reconstruction tile sample count");

                SkinnedTetCageAPI::recordD3D12ReconstructionErrorCommands(
                    ctx.commandList.Get(), ctx.kernels, desc);

            std::ostringstream stage;
            stage << "reconstruction tile frames " << frameBegin << ".." << (frameBegin + frameTile - 1)
                  << ", samples " << sampleBegin << ".." << (sampleBegin + sampleTile - 1);
            std::vector<SkinnedTetCageAPI::D3D12GpuPartialErrorStats> tilePartials =
                readbackVector<SkinnedTetCageAPI::D3D12GpuPartialErrorStats>(ctx, statsOut, partialCount, stage.str());
            accumulatedStats.add(tilePartials);
            ctx.begin("next reconstruction tile");
        }
    }

    return accumulatedStats.finish(packed.samples.size(), buildInput.boneSkinningMatrices.size());
}

void optimizeTetBoneWeightsD3D12(
    const SkinnedTetCageAPI::BuildInput& buildInput,
    SkinnedTetCageAPI::BuildResult& result,
    const SkinnedTetCageAPI::BuildOptions& options,
    const GpuAdapterSelector& adapterSelector,
    const GpuOptimizerExecutionOptions& execution)
{
    detail::validateGpuOptimizerExecution(execution);
    // GPU Adam optimizer path.  The CPU still builds the final tet cage and the
    // fp64 optimization samples.  D3D12 takes over the repeated dense numeric
    // loop: softmax over all-bone logits, minibatch loss-gradient evaluation,
    // gradient reduction from tet corners to shared vertices, and Adam updates.
    detail::validateGpuBudgetStoppingRequest(result, options);

    if (buildInput.boneSkinningMatrices.empty()) throw std::runtime_error("D3D12 tet skinning optimizer requires BuildInput::boneSkinningMatrices");
    if (buildInput.sourceBoneInfluenceCount <= 0) throw std::runtime_error("D3D12 tet skinning optimizer requires positive sourceBoneInfluenceCount");
    if (result.tetVertices.empty() || result.tetIndices.empty()) throw std::runtime_error("D3D12 tet skinning optimizer requires a built tet cage");
    if (buildInput.boneSkinningMatrices.front().empty()) throw std::runtime_error("D3D12 tet skinning optimizer requires at least one bone matrix");
    for (std::size_t f = 1; f < buildInput.boneSkinningMatrices.size(); ++f)
    {
        if (buildInput.boneSkinningMatrices[f].size() != buildInput.boneSkinningMatrices.front().size())
            throw std::runtime_error("D3D12 tet skinning optimizer requires the same bone count in every frame");
    }
    if (options.optimization.iterations < 0) throw std::runtime_error("--skin-opt-iterations must be non-negative for D3D12 optimizer");
    if (options.optimization.batchFrames <= 0 || options.optimization.batchFragments <= 0) throw std::runtime_error("D3D12 optimizer batch sizes must be positive");
    if (options.optimization.learningRate <= 0.0 || !std::isfinite(options.optimization.learningRate)) throw std::runtime_error("D3D12 optimizer learning rate must be positive and finite");
    if (options.optimization.initialNoise < 0.0 || !std::isfinite(options.optimization.initialNoise)) throw std::runtime_error("D3D12 optimizer initial noise must be finite and non-negative");
    if (options.optimization.weightDecay < 0.0 || !std::isfinite(options.optimization.weightDecay)) throw std::runtime_error("D3D12 optimizer weight decay must be finite and non-negative");
    if (options.optimization.priority.mix < 0.0 || options.optimization.priority.mix > 1.0 || !std::isfinite(options.optimization.priority.mix)) throw std::runtime_error("D3D12 optimizer priority mix must be finite and in [0,1]");
    if (options.optimization.priority.alpha < 0.0 || !std::isfinite(options.optimization.priority.alpha)) throw std::runtime_error("D3D12 optimizer priority alpha must be finite and non-negative");
    if (options.optimization.priority.refreshInterval < 0) throw std::runtime_error("D3D12 optimizer priority refresh must be non-negative");
    if (options.optimization.priority.warmupIterations < 0 || options.optimization.priority.finalUniformIterations < 0) throw std::runtime_error("D3D12 optimizer priority warmup/final-uniform iterations must be non-negative");
    if (options.optimization.priority.epsilon < 0.0 || !std::isfinite(options.optimization.priority.epsilon)) throw std::runtime_error("D3D12 optimizer priority epsilon must be finite and non-negative");
    if (options.optimization.dualQuaternion.normalizeEpsilon <= 0.0 || !std::isfinite(options.optimization.dualQuaternion.normalizeEpsilon)) throw std::runtime_error("D3D12 optimizer DQS normalize epsilon must be positive and finite");
    if (options.optimization.dualQuaternion.gradientClip < 0.0 || !std::isfinite(options.optimization.dualQuaternion.gradientClip)) throw std::runtime_error("D3D12 optimizer DQS gradient clip must be finite and non-negative");
    if (options.optimization.dualQuaternion.rigidityTolerance < 0.0 || !std::isfinite(options.optimization.dualQuaternion.rigidityTolerance)) throw std::runtime_error("D3D12 optimizer DQS rigidity tolerance must be finite and non-negative");

    const int hostThreadBudget=SkinnedTetCageAPI::external::resolveThreadCount(
        options.execution.threadCount,std::numeric_limits<std::size_t>::max());
    const bool overlapCheckpoints=execution.overlapCheckpoints && hostThreadBudget>1;
    auto checkpointOptions=options;
    if(overlapCheckpoints)checkpointOptions.execution.threadCount=hostThreadBudget-1;
    const bool budgetStoppingRequested = options.optimization.stopWhenErrorBudgetsReached;
    result.optimizerBudgetStopping = SkinnedTetCageAPI::OptimizerBudgetStoppingStats();
    const bool adaptiveGpu = options.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive;
    std::unique_ptr<detail::AdaptiveGpuOptimizationSession> adaptiveSession;
    if (adaptiveGpu) adaptiveSession = std::make_unique<detail::AdaptiveGpuOptimizationSession>(buildInput,result,checkpointOptions);
    detail::OrdinaryGpuBudgetCandidate selectedBudgetCandidate;
    SkinnedTetCageAPI::ReconstructionCandidateScore budgetInitialScore;
    if (adaptiveGpu)
    {
        budgetInitialScore = adaptiveSession->initialScore();
        const bool stopped = budgetStoppingRequested && detail::recordOrdinaryGpuBudgetScore(
            budgetInitialScore,0,result.optimizerBudgetStopping);
        if (stopped || options.optimization.iterations == 0)
        {
            adaptiveSession->install(result,result.optimizerBudgetStopping);
            return; // exact sparse preflight precedes device/resource creation
        }
    }
    if (!adaptiveGpu && budgetStoppingRequested)
    {
        // The exact sparse seed precedes noise, dense initialization, adapter
        // creation and all GPU resource allocation. Zero-update misses retain it.
        budgetInitialScore = SkinnedTetCageAPI::computeReconstructionCandidateScore(buildInput, result, options);
        result.optimizedSkinningInitialLoss = budgetInitialScore.absolute.meanSquaredDistance;
        result.intermediateReconstructionError = budgetInitialScore.absolute;
        result.intermediateTetReconstructionRmsSummary = budgetInitialScore.perTetSummary;
        result.intermediateRelativeReconstructionError = budgetInitialScore.relative;
        const bool stopped = budgetStoppingRequested && detail::recordOrdinaryGpuBudgetScore(
            budgetInitialScore, 0, result.optimizerBudgetStopping);
        if (stopped || options.optimization.iterations == 0)
        {
            selectedBudgetCandidate.score = std::move(budgetInitialScore);
            detail::installOrdinaryGpuBudgetCandidate(result, std::move(selectedBudgetCandidate), false);
            result.optimizedTetBoneWeights = false;
            if (options.execution.verbose)
                std::cout << "D3D12 optimizer retained the exact sparse seed: "
                    << (stopped ? "sampled budgets reached" : "zero Adam updates requested") << "\n";
            return;
        }
    }

    const auto ordinaryTetMesh = adaptiveGpu ? SkinnedTetCageAPI::external::OptimizationMesh{} : SkinnedTetCageAPI::external::makeOptimizationMesh(result);
    const auto& tetMesh = adaptiveGpu ? adaptiveSession->restMesh() : ordinaryTetMesh;
    auto sampling = SkinnedTetCageAPI::external::prepareOptimizationSampling(buildInput, result, options, tetMesh);
    const auto& resolvedExclusion = sampling.exclusion;
    const auto& samplingTetMesh = tetMesh;
    const auto& samplingSourceVertices = buildInput.sourceBindVertices;
    auto& cpuSamples = sampling.samples;

    if (cpuSamples.empty())
    {
        std::cout << "D3D12 tet skinning optimizer skipped because no CPU/fp64 clipped samples were generated; keeping the existing tet weights.\n";
        if (adaptiveGpu) adaptiveSession->install(result,result.optimizerBudgetStopping);
        else if (budgetStoppingRequested)
        {
            selectedBudgetCandidate.score = std::move(budgetInitialScore);
            detail::installOrdinaryGpuBudgetCandidate(result, std::move(selectedBudgetCandidate), false);
        }
        result.optimizedTetBoneWeights = false;
        return;
    }

    const std::size_t vertexCount = result.tetVertices.size();
    const std::size_t tetCount = result.tetIndices.size() / 4;
    const std::size_t boneCount = buildInput.boneSkinningMatrices.front().size();
    const std::size_t frameCount = buildInput.boneSkinningMatrices.size();
    const std::size_t sampleCount = cpuSamples.size();
    const int keepN = adaptiveGpu && options.skeletonAdaptive.cageInfluenceCount > 0
        ? options.skeletonAdaptive.cageInfluenceCount : buildInput.sourceBoneInfluenceCount;
    const std::vector<std::vector<int>> regionCandidateSourceVertices =
        SkinnedTetCageAPI::expandVertexRegionSourceVertexDomains(result);
    const std::vector<SkinnedTetCageAPI::external::OptimizationTetSampleRange> cpuTetSampleRanges =
        SkinnedTetCageAPI::external::buildOptimizationTetSampleRanges(cpuSamples, tetCount);
    if (boneCount == 0) throw std::runtime_error("D3D12 optimizer bone count is zero");

    // The embedded HLSL uses uint indices for samples, frames, tets, vertices,
    // and bones.  Validate every public-size value before the later casts so a
    // huge asset fails with a clear error rather than silently wrapping a GPU
    // buffer index.
    checkedU32Count(vertexCount, "D3D12 optimizer tet vertex count");
    checkedU32Count(tetCount, "D3D12 optimizer tet count");
    checkedU32Count(boneCount, "D3D12 optimizer bone count");
    checkedU32Count(frameCount, "D3D12 optimizer frame count");
    checkedU32Count(sampleCount, "D3D12 optimizer sample count");
    checkedU32Count(static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 optimizer source influence count");
    checkedU32Count(static_cast<std::size_t>(std::max(1, options.optimization.iterations)), "D3D12 optimizer iteration count");

    const std::size_t denseWeightCount = checkedSizeProduct(vertexCount, boneCount, "D3D12 optimizer dense vertex-bone weight count");
    const std::size_t tetCornerCount = checkedSizeProduct(tetCount, static_cast<std::size_t>(4), "D3D12 optimizer tet-corner count");
    const std::size_t partialTetCornerGradCount = checkedSizeProduct(tetCornerCount, boneCount, "D3D12 optimizer partial tet-corner gradient count");
    checkedU32Count(denseWeightCount, "D3D12 optimizer dense vertex-bone weight count");
    checkedU32Count(tetCornerCount, "D3D12 optimizer tet-corner count");
    checkedU32Count(partialTetCornerGradCount, "D3D12 optimizer partial tet-corner gradient count");
    checkedU32Count(checkedSizeProduct(frameCount, boneCount, "D3D12 optimizer frame-bone table count"), "D3D12 optimizer frame-bone table count");
    checkedU32Count(checkedSizeProduct(sampleCount, static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 optimizer sample-influence table count"), "D3D12 optimizer sample-influence table count");

    std::vector<double> initialWeightsDoubleForInit =
        (budgetStoppingRequested || options.postOptimizerRefinement.enabled || adaptiveGpu)
        ? SkinnedTetCageAPI::external::fixedTetInfluencesToDense(vertexCount, boneCount,
            result.tetBoneOffsets, result.tetBoneIDs, result.tetBoneWeights,
            options.optimization.initialNoise, options.optimization.seed,
            options.execution.threadCount, "D3D12 budget-aware initialized field", adaptiveGpu)
        : SkinnedTetCageAPI::external::buildInitialDenseTetSkinningWeights(
            samplingTetMesh,
            cpuSamples,
            samplingSourceVertices,
            resolvedExclusion.activeSourceTriangleIndices,
            resolvedExclusion.activeSourceVertices,
            buildInput.sourceBoneInfluenceCount,
            buildInput.sourceBoneIDs,
            buildInput.sourceBoneWeights,
            boneCount,
            options,
            options.optimization.initialNoise,
            options.optimization.seed,
            nullptr,
            regionCandidateSourceVertices.empty()
                ? nullptr
                : &regionCandidateSourceVertices);
    if (initialWeightsDoubleForInit.size() != denseWeightCount)
        throw std::runtime_error("D3D12 optimizer initialization produced an unexpected dense weight count");
    std::vector<float> initialWeights(denseWeightCount, 0.0f);
    std::vector<float> logits(denseWeightCount, 0.0f);
    for (std::size_t i = 0; i < denseWeightCount; ++i)
    {
        initialWeights[i] = static_cast<float>(initialWeightsDoubleForInit[i]);
        logits[i] = std::log(std::max(1.0e-12f, initialWeights[i]));
    }

    if (adaptiveGpu) adaptiveSession->markInitialization(initialWeights);

    std::vector<float> adamM(denseWeightCount, 0.0f);
    std::vector<float> adamV(denseWeightCount, 0.0f);

    SkinnedTetCageAPI::D3D12GpuPackedOptimizationSamples packed = SkinnedTetCageAPI::makeD3D12GpuOptimizationSamples(cpuSamples, buildInput.sourceBoneInfluenceCount);
    std::vector<SkinnedTetCageAPI::D3D12GpuVec3> tetVerts = SkinnedTetCageAPI::makeD3D12GpuVec3Buffer(result.tetVertices);
    std::vector<SkinnedTetCageAPI::D3D12GpuUint4> tetIndex4 = SkinnedTetCageAPI::makeD3D12GpuTetIndex4Buffer(result.tetIndices);
    std::vector<SkinnedTetCageAPI::D3D12GpuUint2> tetSampleRanges = SkinnedTetCageAPI::makeD3D12GpuTetSampleRanges(packed.samples, tetCount);
    std::vector<SkinnedTetCageAPI::D3D12GpuUint2> vertexCornerRanges;
    std::vector<SkinnedTetCageAPI::D3D12GpuCornerRef> cornerRefs;
    SkinnedTetCageAPI::makeD3D12GpuTetCornerAdjacency(result.tetIndices, vertexCount, vertexCornerRanges, cornerRefs);
    std::vector<SkinnedTetCageAPI::D3D12GpuMat4> boneMatrices = SkinnedTetCageAPI::makeD3D12GpuFlattenedBoneMatrices(buildInput.boneSkinningMatrices);
    const bool useDqsSkinning = SkinnedTetCageAPI::usesDualQuaternion(options.optimization.skinningModel);
    // DQS uses the same high-level optimizer state as LBS: dense logits,
    // softmax weights, tet-corner gradients, shared-vertex reduction, and Adam
    // moments.  The extra uploaded data is strictly transform-model data.
    // boneDqs stores sign-ambiguous dual quaternions derived from the per-frame
    // matrices; tetDqRefs stores one fixed reference bone per optimized cage
    // vertex so the shader can sign-correct candidate bones consistently while
    // Adam changes the weights. In LBS mode the DQ shader branch is inactive,
    // but keep a fully sized zero table. Some drivers may speculatively issue
    // memory transactions across a dynamic branch, and a one-record dummy is
    // not a safe substitute for the declared frameCount * boneCount extent.
    std::vector<SkinnedTetCageAPI::D3D12GpuDualQuaternion> boneDqs =
        useDqsSkinning ? (adaptiveGpu
            ? SkinnedTetCageAPI::makeD3D12GpuFlattenedDualQuaternionsFromFrames(adaptiveSession->dualQuaternionFrames())
            : SkinnedTetCageAPI::makeD3D12GpuFlattenedDualQuaternions(buildInput.boneSkinningMatrices, options))
                       : std::vector<SkinnedTetCageAPI::D3D12GpuDualQuaternion>(
                             checkedSizeProduct(frameCount, boneCount, "D3D12 optimizer LBS dummy DQ table count"));
    std::vector<double> initialWeightsDouble = std::move(initialWeightsDoubleForInit);
    std::vector<std::uint32_t> tetDqRefs(vertexCount == 0 ? 1u : vertexCount, 0u);
    std::vector<int> cpuDqReferenceBones;
    SkinnedTetCageAPI::external::DualQuaternionFrames ownedCpuBoneDualQuaternions;
    const auto& cpuBoneDualQuaternions = adaptiveGpu ? adaptiveSession->dualQuaternionFrames() : ownedCpuBoneDualQuaternions;
    if (useDqsSkinning)
    {
        cpuDqReferenceBones =
            SkinnedTetCageAPI::external::persistedDqReferenceBonesForDiagnostics(
                result, options, "D3D12 cage-weight optimizer");
        if (!adaptiveGpu) ownedCpuBoneDualQuaternions = SkinnedTetCageAPI::external::buildDualQuaternionFrames(buildInput.boneSkinningMatrices, options);
        for (std::size_t i = 0; i < cpuDqReferenceBones.size(); ++i)
        {
            if (cpuDqReferenceBones[i] < 0 ||
                static_cast<std::size_t>(cpuDqReferenceBones[i]) >= boneCount)
            {
                throw std::runtime_error(
                    "D3D12 optimizer DQS reference bone is out of range");
            }
            tetDqRefs[i] =
                static_cast<std::uint32_t>(cpuDqReferenceBones[i]);
        }
    }

    const std::size_t requestedBatchFrames = std::min<std::size_t>(static_cast<std::size_t>(options.optimization.batchFrames), frameCount);
    const std::size_t batchFrames = std::min(requestedBatchFrames, kD3D12OptimizerFrameCap);
    const std::size_t requestedBatchSamples = std::min<std::size_t>(static_cast<std::size_t>(options.optimization.batchFragments), sampleCount);
    if (batchFrames == 0 || requestedBatchSamples == 0) throw std::runtime_error("D3D12 optimizer effective batch is empty");

    // Create/select the adapter before fixing the sample batch. QueryVideoMemoryInfo
    // describes the process budget that is actually available on this adapter,
    // including an UMA iGPU's shared-memory budget, rather than the usually tiny
    // DedicatedVideoMemory number reported for an integrated Radeon.
    GpuContext ctx(adapterSelector);

    const std::size_t bytesPerBatchSampleGradient = checkedSizeProduct(
        checkedSizeProduct(static_cast<std::size_t>(4), boneCount, "D3D12 optimizer per-sample corner/bone count"),
        sizeof(float),
        "D3D12 optimizer per-sample gradient byte count");
    if (bytesPerBatchSampleGradient == 0 || bytesPerBatchSampleGradient > kD3D12MaxOptimizerSampleGradientBytes)
        throw std::runtime_error("D3D12 optimizer bone count is too large for one safely bounded sample-gradient row");
    const std::size_t maxSamplesByGradientMemory = kD3D12MaxOptimizerSampleGradientBytes / bytesPerBatchSampleGradient;

    // OptimizerSampleCornerBoneGradientCS loops over every selected frame for
    // each sample/corner/bone element. Bound that work independently of memory;
    // a large UMA budget must not turn one dispatch into hundreds of millions
    // of serial inner-loop contributions and trip Windows TDR.
    constexpr UINT64 kMaxCornerBoneFrameContributions = 64000000ull;
    const UINT64 contributionsPerSample =
        static_cast<UINT64>(batchFrames) * 4ull * static_cast<UINT64>(boneCount);
    const std::size_t maxSamplesByGradientWork = static_cast<std::size_t>(std::max<UINT64>(
        1ull,
        kMaxCornerBoneFrameContributions / std::max<UINT64>(1ull, contributionsPerSample)));
    const std::size_t preBudgetBatchSamples = std::min({
        requestedBatchSamples,
        kD3D12SampleTileSize,
        maxSamplesByGradientMemory,
        maxSamplesByGradientWork });

    // Estimate each committed buffer separately at D3D12's 64 KiB placement
    // granularity. This intentionally includes upload/readback heaps on UMA,
    // where those allocations consume the same physical-memory budget as the
    // default-heap resources. It models the three relevant peaks: static
    // upload, deferred optimizer-state upload, and a live Adam iteration.
    constexpr UINT64 kCommittedResourceAlignment = 64ull * 1024ull;
    auto committedResourceBytes = [&](std::size_t count, std::size_t elementBytes, const char* label) -> UINT64
    {
        const std::size_t logical = checkedSizeProduct(
            std::max<std::size_t>(1, count),
            elementBytes,
            label);
        const UINT64 bytes = static_cast<UINT64>(logical);
        if (bytes > std::numeric_limits<UINT64>::max() - (kCommittedResourceAlignment - 1ull))
            throw std::runtime_error(std::string(label) + " exceeds the D3D12 committed-resource size range");
        return (bytes + kCommittedResourceAlignment - 1ull) & ~(kCommittedResourceAlignment - 1ull);
    };
    auto addCommitted = [&](UINT64& total, std::size_t count, std::size_t elementBytes, const char* label, UINT copies = 1)
    {
        const UINT64 bytes = committedResourceBytes(count, elementBytes, label);
        for (UINT copy = 0; copy < copies; ++copy)
        {
            if (total > std::numeric_limits<UINT64>::max() - bytes)
                throw std::runtime_error("D3D12 optimizer committed-resource estimate overflowed");
            total += bytes;
        }
    };

    const std::size_t maxLossPartialCount =
        (std::min(sampleCount, kD3D12SampleTileSize) + 127u) / 128u;
    UINT64 persistentDefaultBytes = 0;
    UINT64 staticUploadBytes = 0;
    auto addStaticUploaded = [&](std::size_t count, std::size_t elementBytes, const char* label)
    {
        addCommitted(persistentDefaultBytes, count, elementBytes, label);
        addCommitted(staticUploadBytes, count, elementBytes, label);
    };
    addStaticUploaded(packed.samples.size(), sizeof(SkinnedTetCageAPI::D3D12GpuOptimizationSample), "D3D12 optimizer samples estimate");
    addStaticUploaded(packed.sampleBoneIDs.size(), sizeof(std::uint32_t), "D3D12 optimizer sample bone IDs estimate");
    addStaticUploaded(packed.sampleBoneWeights.size(), sizeof(float), "D3D12 optimizer sample bone weights estimate");
    addStaticUploaded(tetVerts.size(), sizeof(SkinnedTetCageAPI::D3D12GpuVec3), "D3D12 optimizer tet vertices estimate");
    addStaticUploaded(boneMatrices.size(), sizeof(SkinnedTetCageAPI::D3D12GpuMat4), "D3D12 optimizer bone matrices estimate");
    addStaticUploaded(boneDqs.size(), sizeof(SkinnedTetCageAPI::D3D12GpuDualQuaternion), "D3D12 optimizer bone DQ estimate");
    addStaticUploaded(tetDqRefs.size(), sizeof(std::uint32_t), "D3D12 optimizer tet DQ references estimate");
    addStaticUploaded(logits.size(), sizeof(float), "D3D12 optimizer logits estimate");
    addStaticUploaded(initialWeights.size(), sizeof(float), "D3D12 optimizer initial weights estimate");
    addStaticUploaded(frameCount, sizeof(std::uint32_t), "D3D12 optimizer full frame indices estimate");
    addStaticUploaded(sampleCount, sizeof(std::uint32_t), "D3D12 optimizer full sample indices estimate");
    addCommitted(persistentDefaultBytes, denseWeightCount, sizeof(float), "D3D12 optimizer weights estimate", 2); // default + readback
    addCommitted(persistentDefaultBytes, vertexCount, sizeof(SkinnedTetCageAPI::D3D12GpuVec3), "D3D12 optimizer one-frame loss cache estimate");
    addCommitted(persistentDefaultBytes, vertexCount, sizeof(SkinnedTetCageAPI::D3D12GpuDqState), "D3D12 optimizer one-frame loss DQ cache estimate");
    addCommitted(persistentDefaultBytes, maxLossPartialCount, sizeof(SkinnedTetCageAPI::D3D12GpuPartialErrorStats), "D3D12 optimizer loss stats estimate", 2); // default + readback
    const UINT64 staticUploadPeakBytes = persistentDefaultBytes + staticUploadBytes;

    UINT64 deferredDefaultBytes = 0;
    UINT64 deferredUploadBytes = 0;
    auto addDeferredUploaded = [&](std::size_t count, std::size_t elementBytes, const char* label)
    {
        addCommitted(deferredDefaultBytes, count, elementBytes, label);
        addCommitted(deferredUploadBytes, count, elementBytes, label);
    };
    addDeferredUploaded(tetIndex4.size(), sizeof(SkinnedTetCageAPI::D3D12GpuUint4), "D3D12 optimizer tet indices estimate");
    addDeferredUploaded(tetSampleRanges.size(), sizeof(SkinnedTetCageAPI::D3D12GpuUint2), "D3D12 optimizer tet sample ranges estimate");
    addDeferredUploaded(vertexCornerRanges.size(), sizeof(SkinnedTetCageAPI::D3D12GpuUint2), "D3D12 optimizer corner ranges estimate");
    addDeferredUploaded(std::max<std::size_t>(1, cornerRefs.size()), sizeof(SkinnedTetCageAPI::D3D12GpuCornerRef), "D3D12 optimizer corner references estimate");
    addDeferredUploaded(adamM.size(), sizeof(float), "D3D12 optimizer Adam M estimate");
    addDeferredUploaded(adamV.size(), sizeof(float), "D3D12 optimizer Adam V estimate");
    addCommitted(deferredDefaultBytes, denseWeightCount, sizeof(float), "D3D12 optimizer dense gradient estimate");
    addCommitted(deferredDefaultBytes, partialTetCornerGradCount, sizeof(float), "D3D12 optimizer partial corner gradient estimate");
    addCommitted(deferredDefaultBytes, checkedSizeProduct(batchFrames, vertexCount, "D3D12 optimizer batch tet cache estimate count"), sizeof(SkinnedTetCageAPI::D3D12GpuVec3), "D3D12 optimizer batch tet cache estimate");
    addCommitted(deferredDefaultBytes, checkedSizeProduct(batchFrames, vertexCount, "D3D12 optimizer batch DQ cache estimate count"), sizeof(SkinnedTetCageAPI::D3D12GpuDqState), "D3D12 optimizer batch DQ cache estimate");

    int submissionSlots = execution.updatesPerSubmission;
    auto estimatedPeakBytesForBatch = [&](std::size_t candidateSamples) -> UINT64
    {
        UINT64 scratchBytes = 0;
        const std::size_t residualCount = checkedSizeProduct(batchFrames, candidateSamples, "D3D12 optimizer estimated residual count");
        const std::size_t gradientCount = checkedSizeProduct(
            checkedSizeProduct(candidateSamples, static_cast<std::size_t>(4), "D3D12 optimizer estimated sample-corner count"),
            boneCount,
            "D3D12 optimizer estimated sample-corner-bone count");
        const std::size_t clipCount = useDqsSkinning && options.optimization.dualQuaternion.gradientClip > 0.0
            ? checkedSizeProduct(residualCount, static_cast<std::size_t>(4), "D3D12 optimizer estimated DQS clip count")
            : static_cast<std::size_t>(1);
        addCommitted(scratchBytes, residualCount, sizeof(SkinnedTetCageAPI::D3D12GpuVec3), "D3D12 optimizer residual scratch estimate");
        addCommitted(scratchBytes, gradientCount, sizeof(float), "D3D12 optimizer sample gradient scratch estimate");
        addCommitted(scratchBytes, clipCount, sizeof(float), "D3D12 optimizer DQS clip scratch estimate");

        const detail::GpuOptimizerUploadLayout inputs(batchFrames,candidateSamples,tetCount,
            static_cast<std::size_t>(submissionSlots));
        UINT64 iterationUploadBytes = 0;
        addCommitted(iterationUploadBytes, inputs.frameBytes, 1, "GPU persistent frame input");
        addCommitted(iterationUploadBytes, inputs.sampleBytes, 1, "GPU persistent sample input");
        addCommitted(iterationUploadBytes, inputs.rangeBytes, 1, "GPU persistent range input");
        addCommitted(iterationUploadBytes, inputs.totalBytes, 1, "GPU immutable input upload slots");

        const UINT64 deferredUploadPeak = persistentDefaultBytes + deferredDefaultBytes + deferredUploadBytes + scratchBytes + iterationUploadBytes;
        const UINT64 iterationPeak = persistentDefaultBytes + deferredDefaultBytes + scratchBytes + iterationUploadBytes;
        return std::max(staticUploadPeakBytes, std::max(deferredUploadPeak, iterationPeak));
    };

    DXGI_QUERY_VIDEO_MEMORY_INFO primaryMemoryInfo{};
    HRESULT primaryMemoryHr = ctx.queryVideoMemoryInfo(DXGI_MEMORY_SEGMENT_GROUP_LOCAL, primaryMemoryInfo);
    if (FAILED(primaryMemoryHr) || primaryMemoryInfo.Budget == 0)
        primaryMemoryHr = ctx.queryVideoMemoryInfo(DXGI_MEMORY_SEGMENT_GROUP_NON_LOCAL, primaryMemoryInfo);
    const bool memoryBudgetKnown = SUCCEEDED(primaryMemoryHr) && primaryMemoryInfo.Budget != 0;
    const UINT64 queriedSafeBudgetBytes = ctx.safeAvailablePrimaryBudgetBytes();
    // If IDXGIAdapter3 budgeting is unavailable, Retain a bounded,
    // conservative fallback instead of treating an unavailable query as an
    // unlimited allocation allowance.
    const UINT64 planningBudgetBytes = memoryBudgetKnown
        ? queriedSafeBudgetBytes
        : 256ull * 1024ull * 1024ull;

    while(submissionSlots>1 && estimatedPeakBytesForBatch(1)>planningBudgetBytes) --submissionSlots;
    const UINT64 minimumPeakBytes = estimatedPeakBytesForBatch(1);
    if (planningBudgetBytes < minimumPeakBytes)
    {
        std::ostringstream oss;
        oss << "D3D12 optimizer requires an estimated "
            << (minimumPeakBytes / (1024ull * 1024ull))
            << " MiB committed-resource peak even for one sample, but the safe adapter budget is "
            << (planningBudgetBytes / (1024ull * 1024ull)) << " MiB";
        throw std::runtime_error(oss.str());
    }

    std::size_t maxSamplesByAdapterBudget = 1;
    std::size_t low = 1;
    std::size_t high = preBudgetBatchSamples;
    while (low <= high)
    {
        const std::size_t mid = low + (high - low) / 2;
        if (estimatedPeakBytesForBatch(mid) <= planningBudgetBytes)
        {
            maxSamplesByAdapterBudget = mid;
            low = mid + 1;
        }
        else
        {
            if (mid == 0) break;
            high = mid - 1;
        }
    }
    const std::size_t batchSamples = std::min(preBudgetBatchSamples, maxSamplesByAdapterBudget);
    if (batchSamples == 0) throw std::runtime_error("D3D12 optimizer effective batch is empty");
    const UINT64 selectedPeakEstimateBytes = estimatedPeakBytesForBatch(batchSamples);

    const bool priorityRequested = options.optimization.priority.enabled && batchSamples < sampleCount;
    const int priorityWarmupIterations = std::min(options.optimization.iterations, options.optimization.priority.warmupIterations);
    const int priorityFinalUniformIterations = std::min(options.optimization.iterations - priorityWarmupIterations, options.optimization.priority.finalUniformIterations);
    const int priorityLastIterationExclusive = options.optimization.iterations - priorityFinalUniformIterations;
    const int priorityRefresh = options.optimization.priority.refreshInterval;

    std::mt19937 rng(options.optimization.seed);
    std::uniform_int_distribution<std::size_t> frameDist(0, frameCount - 1);
    std::uniform_int_distribution<std::size_t> sampleDist(0, sampleCount - 1);
    const bool useAllFrames = batchFrames == frameCount;
    const bool useAllSamples = batchSamples == sampleCount;

    struct CompactGpuBatch
    {
        std::vector<std::uint32_t> sampleIndices;
        std::vector<SkinnedTetCageAPI::D3D12GpuUint2> tetRanges;
        double sampleWeightSum = 0.0;
    } compact;
    compact.sampleIndices.reserve(batchSamples);
    compact.tetRanges.resize(tetCount);
    std::vector<std::size_t> compactCounts(tetCount), compactCursor(tetCount);
    auto compactBatchByTet = [&](const std::vector<std::size_t>& selectedSampleIndices)
    {
        compact.sampleWeightSum=0.0;
        std::fill(compactCounts.begin(),compactCounts.end(),0u);
        for(std::size_t sampleIndex:selectedSampleIndices)
        {
            if(sampleIndex>=sampleCount)throw std::runtime_error("D3D12 optimizer selected sample index is out of range");
            const int tet=cpuSamples.tetIndex(sampleIndex);
            if(tet<0 || static_cast<std::size_t>(tet)>=tetCount)
                throw std::runtime_error("D3D12 optimizer sample has an invalid tet index");
            ++compactCounts[static_cast<std::size_t>(tet)];
            compact.sampleWeightSum+=std::max(0.0,cpuSamples.sampleWeight(sampleIndex));
        }
        std::size_t offset=0;
        for(std::size_t tet=0;tet<tetCount;++tet)
        {
            compactCursor[tet]=offset;
            compact.tetRanges[tet]={checkedU32Count(offset,"GPU compact begin"),
                checkedU32Count(compactCounts[tet],"GPU compact count")};
            offset+=compactCounts[tet];
        }
        compact.sampleIndices.resize(selectedSampleIndices.size());
        for(std::size_t index:selectedSampleIndices)
            compact.sampleIndices[compactCursor[static_cast<std::size_t>(cpuSamples.tetIndex(index))]++]=
                checkedU32Count(index,"GPU compact sample index");
    };

    auto toDoubleWeights = [&](const std::vector<float>& gpuWeights)
    {
        std::vector<double> out(gpuWeights.size(), 0.0);
        for (std::size_t i = 0; i < gpuWeights.size(); ++i) out[i] = static_cast<double>(gpuWeights[i]);
        return out;
    };

    std::cout << "D3D12 GPU tet skinning optimizer enabled (HIGHLY EXPERIMENTAL):\n";
    std::cout << "  updates per submission = " << submissionSlots
              << ", CPU checkpoint overlap = " << (overlapCheckpoints ? "enabled" : "disabled (or one host thread)") << "\n";
    std::cout << "  tet vertices = " << vertexCount << ", tets = " << tetCount
              << ", bones = " << boneCount << ", samples = " << sampleCount
              << ", iterations = " << options.optimization.iterations << "\n";
    std::cout << "  effective batch frames = " << batchFrames
              << ", effective random sample batch = " << batchSamples
              << ", final influences per tet vertex = " << keepN << "\n";
    std::cout << "  adapter-aware committed-resource budget = "
              << (planningBudgetBytes / (1024ull * 1024ull)) << " MiB"
              << (memoryBudgetKnown ? " (QueryVideoMemoryInfo, after safety reserve)" : " (conservative fallback; query unavailable)")
              << ", estimated peak = " << (selectedPeakEstimateBytes / (1024ull * 1024ull)) << " MiB\n";
    if (batchFrames < requestedBatchFrames)
    {
        std::cout << "  GPU frame batch capped from " << requestedBatchFrames << " to " << batchFrames
                  << " to bound per-dispatch optimizer work\n";
    }
    if (batchSamples < requestedBatchSamples)
    {
        std::cout << "  GPU sample batch capped from " << requestedBatchSamples << " to " << batchSamples
                  << " (tile cap " << kD3D12SampleTileSize
                  << ", sample-gradient cap " << maxSamplesByGradientMemory
                  << ", ~64M corner/bone/frame work cap " << maxSamplesByGradientWork
                  << ", adapter-budget cap " << maxSamplesByAdapterBudget << ")\n";
    }
    std::cout << "  skinning model = " << SkinnedTetCageAPI::skinningModelName(options.optimization.skinningModel);
    if (useDqsSkinning)
    {
        std::cout << " (DQS eps = " << options.optimization.dualQuaternion.normalizeEpsilon
                  << ", gradient clip = " << options.optimization.dualQuaternion.gradientClip
                  << ", non-rigid matrices = " << (options.optimization.dualQuaternion.rejectNonRigidMatrices ? "reject" : "project") << ")";
    }
    std::cout << "\n";
    std::cout << "  initialization = "
              << SkinnedTetCageAPI::skinningInitializationModeName(
                     options.skinning.initializationMode)
              << "\n";
    if (priorityRequested)
    {
        std::cout << "  prioritized high-error tet batching = enabled"
                  << " (mix = " << options.optimization.priority.mix
                  << ", alpha = " << options.optimization.priority.alpha
                  << ", refresh = " << priorityRefresh
                  << ", warmup = " << priorityWarmupIterations
                  << ", final uniform = " << priorityFinalUniformIterations
                  << "; GPU Adam remains active, CPU schedules tet batches at refresh points)\n";
    }
    else if (options.optimization.priority.enabled)
    {
        std::cout << "  prioritized high-error tet batching requested but skipped because the effective batch already covers all samples.\n";
    }

    // Priority refreshes use a deterministic, representative CPU subset.  They
    // are scheduling heuristics, so rescoring every sample against every frame
    // would defeat the bounded GPU path and dominate a long optimizer run.
    SkinnedTetCageAPI::external::OptimizationSamples priorityEvaluationSamples;
    std::vector<SkinnedTetCageAPI::external::OptimizationTetSampleRange> priorityEvaluationTetRanges;
    std::vector<std::vector<SkinnedTetCageAPI::mat4f>> priorityEvaluationFrames;
    SkinnedTetCageAPI::external::DualQuaternionFrames priorityEvaluationDqs;
    if (priorityRequested)
    {
        const std::size_t prioritySampleCount = std::min(batchSamples, kPriorityRefreshSampleCap);
        const std::size_t priorityFrameCount = std::min(batchFrames, kPriorityRefreshFrameCap);
        priorityEvaluationSamples = SkinnedTetCageAPI::external::representativeOptimizationSamples(cpuSamples,prioritySampleCount);
        priorityEvaluationTetRanges = SkinnedTetCageAPI::external::buildOptimizationTetSampleRanges(priorityEvaluationSamples, tetCount);
        priorityEvaluationFrames.reserve(priorityFrameCount);
        for (std::size_t i = 0; i < priorityFrameCount; ++i)
        {
            const std::size_t fi = checkedSizeProduct(i, frameCount, "D3D12 priority representative frame index") / priorityFrameCount;
            priorityEvaluationFrames.push_back(buildInput.boneSkinningMatrices[std::min(fi, frameCount - 1)]);
        }
        if (useDqsSkinning) priorityEvaluationDqs = SkinnedTetCageAPI::external::representativeDualQuaternionFrames(cpuBoneDualQuaternions,priorityFrameCount);
        std::cout << "  priority refresh scoring is bounded to " << priorityEvaluationSamples.size()
                  << " representative samples x " << priorityEvaluationFrames.size() << " representative frames\n";
    }

    ctx.begin("optimizer static uploads");
    GpuBuffer sampleB = uploadStructuredBuffer(ctx, packed.samples, "optimizer samples");
    GpuBuffer sampleIdB = uploadStructuredBuffer(ctx, packed.sampleBoneIDs, "optimizer sample bone IDs");
    GpuBuffer sampleWB = uploadStructuredBuffer(ctx, packed.sampleBoneWeights, "optimizer sample bone weights");
    GpuBuffer tetVertB = uploadStructuredBuffer(ctx, tetVerts, "optimizer tet vertices");
    GpuBuffer boneB = uploadStructuredBuffer(ctx, boneMatrices, "optimizer bone matrices");
    GpuBuffer boneDqB = uploadStructuredBuffer(ctx, boneDqs, "optimizer bone dual quaternions");
    GpuBuffer tetDqRefB = uploadStructuredBuffer(ctx, tetDqRefs, "optimizer tet DQ reference bones");
    GpuBuffer logitsB = uploadUavBuffer(ctx, logits, false, "optimizer logits");
    // Softmax reads the full cage-weight eligibility table even on its first
    // dispatch. Source-sample weights have a different extent and no mask.
    GpuBuffer initialB = uploadStructuredBuffer(ctx, initialWeights, "optimizer initial weights");
    GpuBuffer weightsB = makeUninitializedUavBuffer<float>(ctx, denseWeightCount, true, "optimizer dense weights");
    std::vector<std::uint32_t> fullFrameIndices = SkinnedTetCageAPI::makeD3D12GpuIdentityIndexBuffer(frameCount);
    std::vector<std::uint32_t> fullSampleIndices = SkinnedTetCageAPI::makeD3D12GpuIdentityIndexBuffer(sampleCount);
    GpuBuffer fullFrameIdxB = uploadStructuredBuffer(ctx, fullFrameIndices, "optimizer full frame indices");
    GpuBuffer fullSampleIdxB = uploadStructuredBuffer(ctx, fullSampleIndices, "optimizer full sample indices");

    // Full-data reconstruction scoring needs only one skinned-cage frame at a time. Keep
    // this small cache separate from the later maximum minibatch scratch so the
    // large optimizer-only allocations do not exist during the initial score.
    GpuBuffer lossTetPositionB = makeUninitializedUavBuffer<SkinnedTetCageAPI::D3D12GpuVec3>(
        ctx, vertexCount, false, "optimizer one-frame loss tet positions");
    GpuBuffer lossTetDqStateB = makeUninitializedUavBuffer<SkinnedTetCageAPI::D3D12GpuDqState>(
        ctx, vertexCount, false, "optimizer one-frame loss DQ states");
    GpuBuffer lossStatsB = makeUavOutputBuffer<SkinnedTetCageAPI::D3D12GpuPartialErrorStats>(
        ctx, maxLossPartialCount, "optimizer reusable cached-loss statistics");

    // Optimizer-only resources are deliberately declared now but allocated only
    // after the initial full-data reconstruction pass and its fence.
    GpuBuffer tetIndexB;
    GpuBuffer sampleRangeB;
    GpuBuffer cornerRangeB;
    GpuBuffer cornerRefB;
    GpuBuffer gradWB;
    GpuBuffer adamMB;
    GpuBuffer adamVB;
    GpuBuffer partialCornerB;
    GpuBuffer batchTetPositionB;
    GpuBuffer batchTetDqStateB;
    GpuBuffer batchResidualB;
    GpuBuffer sampleCornerBoneGradB;
    GpuBuffer dqsClipScaleB;

    SkinnedTetCageAPI::D3D12GpuOptimizerDispatchDesc optDesc{};
    optDesc.samples = sampleB.ref();
    optDesc.sampleBoneIDs = sampleIdB.ref();
    optDesc.sampleBoneWeights = sampleWB.ref();
    optDesc.tetVertices = tetVertB.ref();
    // Softmax and tet precompute do not access topology/gradient descriptors.
    // Bind live resident resources until the real deferred buffers exist; root
    // GPU virtual-address descriptors must never point at null/freed resources,
    // even for a shader that does not consume the corresponding register.
    optDesc.tetIndices = sampleB.ref();
    optDesc.tetSampleRanges = sampleB.ref();
    optDesc.tetCornerRanges = sampleB.ref();
    optDesc.tetCornerRefs = sampleB.ref();
    optDesc.boneMatrices = boneB.ref();
    optDesc.boneDualQuaternions = boneDqB.ref();
    optDesc.tetDqReferenceBones = tetDqRefB.ref();
    optDesc.frameIndices = fullFrameIdxB.ref();
    optDesc.batchSampleIndices = fullSampleIdxB.ref();
    optDesc.initialWeights = initialB.ref();
    optDesc.logits = logitsB.ref();
    optDesc.weights = weightsB.ref();
    optDesc.gradW = weightsB.ref();
    optDesc.adamM = weightsB.ref();
    optDesc.adamV = weightsB.ref();
    optDesc.partialTetCornerGrad = weightsB.ref();
    optDesc.batchTetPositions = lossTetPositionB.ref();
    optDesc.batchTetDqStates = lossTetDqStateB.ref();
    optDesc.batchResiduals = weightsB.ref();
    optDesc.sampleCornerBoneGrad = weightsB.ref();
    optDesc.dqsClipScales = weightsB.ref();
    optDesc.batchFrameCount = 1;
    optDesc.batchSampleCount = 1;
    optDesc.tetVertexCount = checkedU32Count(vertexCount, "D3D12 optimizer tet vertex count");
    optDesc.tetCount = checkedU32Count(tetCount, "D3D12 optimizer tet count");
    optDesc.boneCount = checkedU32Count(boneCount, "D3D12 optimizer bone count");
    optDesc.sourceInfluenceCount = checkedU32Count(static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 optimizer source influence count");
    optDesc.learningRate = static_cast<float>(options.optimization.learningRate);
    optDesc.weightDecay = static_cast<float>(options.optimization.weightDecay);
    optDesc.inverseBatchWeight = 1.0f;
    optDesc.skinningModel = static_cast<std::uint32_t>(options.optimization.skinningModel);
    optDesc.dualQuaternionNormalizeEpsilon = static_cast<float>(options.optimization.dualQuaternion.normalizeEpsilon);
    optDesc.dualQuaternionGradientClip = static_cast<float>(options.optimization.dualQuaternion.gradientClip);

    SkinnedTetCageAPI::D3D12GpuReconstructionDispatchDesc lossDesc{};
    lossDesc.samples = sampleB.ref();
    lossDesc.sampleBoneIDs = sampleIdB.ref();
    lossDesc.sampleBoneWeights = sampleWB.ref();
    lossDesc.tetVertices = tetVertB.ref();
    lossDesc.tetBoneIDs = sampleIdB.ref(); // unused by dense-loss shader
    lossDesc.tetBoneWeights = sampleWB.ref(); // unused by dense-loss shader
    lossDesc.boneMatrices = boneB.ref();
    lossDesc.boneDualQuaternions = boneDqB.ref();
    lossDesc.tetDqReferenceBones = tetDqRefB.ref();
    lossDesc.denseTetWeights = sampleWB.ref(); // unused by cached-loss shader; keep an SRV-state binding
    lossDesc.cachedTetPositions = lossTetPositionB.ref();
    lossDesc.partialStatsOut = lossStatsB.ref();
    lossDesc.tetVertexCount = checkedU32Count(vertexCount, "D3D12 optimizer dense-loss tet vertex count");
    lossDesc.boneCount = checkedU32Count(boneCount, "D3D12 optimizer dense-loss bone count");
    lossDesc.sourceInfluenceCount = checkedU32Count(static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 optimizer dense-loss source influence count");
    lossDesc.tetInfluenceCount = checkedU32Count(static_cast<std::size_t>(buildInput.sourceBoneInfluenceCount), "D3D12 optimizer dense-loss tet influence count");
    lossDesc.skinningModel = static_cast<std::uint32_t>(options.optimization.skinningModel);
    lossDesc.dualQuaternionNormalizeEpsilon = static_cast<float>(options.optimization.dualQuaternion.normalizeEpsilon);

    // Finish every copy and the first softmax before dropping upload heaps. This
    // makes their lifetime unambiguous and prevents later allocator reuse from
    // leaving a command list that still references released staging memory.
    SkinnedTetCageAPI::recordD3D12OptimizerSoftmaxCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
    ctx.submitAndWait("optimizer static uploads and initial softmax");
    for (GpuBuffer* b : { &sampleB, &sampleIdB, &sampleWB, &tetVertB, &boneB, &boneDqB,
                         &tetDqRefB, &logitsB, &initialB, &fullFrameIdxB, &fullSampleIdxB })
    {
        b->releaseUpload();
    }
    ctx.logVideoMemoryInfo("after optimizer static-upload fence");
    ctx.begin("optimizer initial cached-loss scoring");

    auto evaluateCachedLossTiled = [&](const std::string& label)
    {
        PartialStatsAccumulator accumulatedStats;
        for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex)
        {
            if (lossTetPositionB.state != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
            {
                transition(ctx.commandList.Get(), lossTetPositionB.gpu.Get(), lossTetPositionB.state, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
                lossTetPositionB.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
            }
            optDesc.frameIndices = fullFrameIdxB.ref();
            optDesc.frameIndices.byteOffset = static_cast<UINT64>(checkedSizeProduct(
                frameIndex, sizeof(std::uint32_t), "D3D12 cached-loss precompute frame-index offset"));
            optDesc.batchFrameCount = 1;
            optDesc.batchSampleCount = 1;
            optDesc.batchTetPositions = lossTetPositionB.ref();
            optDesc.batchTetDqStates = lossTetDqStateB.ref();
            SkinnedTetCageAPI::recordD3D12OptimizerPrecomputeTetCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
            transition(
                ctx.commandList.Get(),
                lossTetPositionB.gpu.Get(),
                lossTetPositionB.state,
                D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
            lossTetPositionB.state = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

            lossDesc.frameIndices = fullFrameIdxB.ref();
            lossDesc.frameIndices.byteOffset = static_cast<UINT64>(checkedSizeProduct(
                frameIndex, sizeof(std::uint32_t), "D3D12 cached-loss frame-index offset"));
            lossDesc.batchFrameCount = 1;
            for (std::size_t sampleBegin = 0; sampleBegin < sampleCount; sampleBegin += kD3D12SampleTileSize)
            {
                const std::size_t sampleTile = std::min(kD3D12SampleTileSize, sampleCount - sampleBegin);
                const std::size_t partialCount = (sampleTile + 127u) / 128u;
                if (lossStatsB.state != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
                {
                    transition(ctx.commandList.Get(), lossStatsB.gpu.Get(), lossStatsB.state, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
                    lossStatsB.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
                }
                lossDesc.sampleIndices = fullSampleIdxB.ref();
                lossDesc.sampleIndices.byteOffset = static_cast<UINT64>(checkedSizeProduct(
                    sampleBegin, sizeof(std::uint32_t), "D3D12 cached-loss sample-index offset"));
                lossDesc.batchSampleCount = checkedU32Count(sampleTile, "D3D12 cached-loss tile sample count");
                SkinnedTetCageAPI::recordD3D12OptimizerCachedLossCommands(ctx.commandList.Get(), ctx.kernels, lossDesc);
                std::ostringstream stage;
                stage << label << " frame " << frameIndex
                      << ", samples " << sampleBegin << ".." << (sampleBegin + sampleTile - 1);
                accumulatedStats.add(readbackVector<SkinnedTetCageAPI::D3D12GpuPartialErrorStats>(ctx, lossStatsB, partialCount, stage.str()));
                ctx.begin("next optimizer cached-loss tile");
            }
            // The last tile submitted the SRV reads and waited for them. Queue
            // the cache transition back to UAV for the next frame (or for the
            // next scoring pass) without allocating another cache.
            transition(
                ctx.commandList.Get(),
                lossTetPositionB.gpu.Get(),
                lossTetPositionB.state,
                D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
            lossTetPositionB.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
        }
        return accumulatedStats.finish(sampleCount, frameCount);
    };

    if (!budgetStoppingRequested && !adaptiveGpu)
        result.optimizedSkinningInitialLoss =
            evaluateCachedLossTiled("optimizer initial cached-loss tile").meanSquaredDistance;

    // Allocate topology, Adam state, gradients, and persistent maximum-sized
    // minibatch scratch only after the initial scoring buffers have completed.
    // The cache transition queued by evaluateCachedLossTiled is submitted with
    // this upload list.
    tetIndexB = uploadStructuredBuffer(ctx, tetIndex4, "optimizer tet indices");
    sampleRangeB = uploadStructuredBuffer(ctx, tetSampleRanges, "optimizer full tet sample ranges");
    cornerRangeB = uploadStructuredBuffer(ctx, vertexCornerRanges, "optimizer vertex-corner ranges");
    cornerRefB = uploadStructuredBuffer(
        ctx,
        cornerRefs.empty()
            ? std::vector<SkinnedTetCageAPI::D3D12GpuCornerRef>{ SkinnedTetCageAPI::D3D12GpuCornerRef{} }
            : cornerRefs,
        "optimizer corner references");
    gradWB = makeUninitializedUavBuffer<float>(ctx, denseWeightCount, false, "optimizer dense weight gradient");
    adamMB = uploadUavBuffer(ctx, adamM, false, "optimizer Adam first moment");
    adamVB = uploadUavBuffer(ctx, adamV, false, "optimizer Adam second moment");
    partialCornerB = makeUninitializedUavBuffer<float>(
        ctx, partialTetCornerGradCount, false, "optimizer partial tet-corner gradients");

    const std::size_t maxBatchTetPositionCount = checkedSizeProduct(batchFrames, vertexCount, "D3D12 optimizer maximum batch tet-position count");
    const std::size_t maxBatchResidualCount = checkedSizeProduct(batchFrames, batchSamples, "D3D12 optimizer maximum batch residual count");
    const std::size_t maxSampleCornerBoneGradCount = checkedSizeProduct(
        checkedSizeProduct(batchSamples, static_cast<std::size_t>(4), "D3D12 optimizer maximum batch sample-corner count"),
        boneCount,
        "D3D12 optimizer maximum sample-corner-bone gradient count");
    const std::size_t maxDqsClipScaleCount = useDqsSkinning && options.optimization.dualQuaternion.gradientClip > 0.0
        ? checkedSizeProduct(maxBatchResidualCount, static_cast<std::size_t>(4), "D3D12 optimizer maximum DQS clip-scale count")
        : static_cast<std::size_t>(1);
    checkedU32Count(maxBatchTetPositionCount, "D3D12 optimizer maximum batch tet-position count");
    checkedU32Count(maxBatchResidualCount, "D3D12 optimizer maximum batch residual count");
    checkedU32Count(maxSampleCornerBoneGradCount, "D3D12 optimizer maximum sample-corner-bone gradient count");
    checkedU32Count(maxDqsClipScaleCount, "D3D12 optimizer maximum DQS clip-scale count");
    batchTetPositionB = makeUninitializedUavBuffer<SkinnedTetCageAPI::D3D12GpuVec3>(
        ctx, maxBatchTetPositionCount, false, "optimizer maximum cached tet positions");
    batchTetDqStateB = makeUninitializedUavBuffer<SkinnedTetCageAPI::D3D12GpuDqState>(
        ctx, maxBatchTetPositionCount, false, "optimizer maximum cached DQ states");
    batchResidualB = makeUninitializedUavBuffer<SkinnedTetCageAPI::D3D12GpuVec3>(
        ctx, maxBatchResidualCount, false, "optimizer maximum batch residuals");
    sampleCornerBoneGradB = makeUninitializedUavBuffer<float>(
        ctx, maxSampleCornerBoneGradCount, false, "optimizer maximum sample gradients");
    dqsClipScaleB = makeUninitializedUavBuffer<float>(
        ctx, maxDqsClipScaleCount, false, "optimizer maximum DQS clip scales");

    optDesc.tetIndices = tetIndexB.ref();
    optDesc.tetSampleRanges = sampleRangeB.ref();
    optDesc.tetCornerRanges = cornerRangeB.ref();
    optDesc.tetCornerRefs = cornerRefB.ref();
    optDesc.initialWeights = initialB.ref();
    optDesc.gradW = gradWB.ref();
    optDesc.adamM = adamMB.ref();
    optDesc.adamV = adamVB.ref();
    optDesc.partialTetCornerGrad = partialCornerB.ref();
    optDesc.batchTetPositions = batchTetPositionB.ref();
    optDesc.batchTetDqStates = batchTetDqStateB.ref();
    optDesc.batchResiduals = batchResidualB.ref();
    optDesc.sampleCornerBoneGrad = sampleCornerBoneGradB.ref();
    optDesc.dqsClipScales = dqsClipScaleB.ref();
    optDesc.frameIndices = fullFrameIdxB.ref();
    optDesc.batchSampleIndices = fullSampleIdxB.ref();
    optDesc.batchFrameCount = 1;
    optDesc.batchSampleCount = 1;

    OptimizerInputUploads inputUploads(ctx,detail::GpuOptimizerUploadLayout(
        batchFrames,batchSamples,tetCount,static_cast<std::size_t>(submissionSlots)));

    ctx.submitAndWait("optimizer deferred state and scratch uploads");
    for (GpuBuffer* b : { &tetIndexB, &sampleRangeB, &cornerRangeB, &cornerRefB,
                         &adamMB, &adamVB })
    {
        b->releaseUpload();
    }
    ctx.logVideoMemoryInfo("after optimizer deferred-upload fence");
    ctx.begin("optimizer Adam work");

    auto bindResidentOptimizerDummies = [&]()
    {
        optDesc.tetSampleRanges = sampleRangeB.ref();
        optDesc.frameIndices = fullFrameIdxB.ref();
        optDesc.batchSampleIndices = fullSampleIdxB.ref();
        optDesc.batchTetPositions = batchTetPositionB.ref();
        optDesc.batchTetDqStates = batchTetDqStateB.ref();
        optDesc.batchResiduals = batchResidualB.ref();
        optDesc.sampleCornerBoneGrad = sampleCornerBoneGradB.ref();
        optDesc.dqsClipScales = dqsClipScaleB.ref();
        optDesc.batchFrameCount = 1;
        optDesc.batchSampleCount = 1;
    };

    SkinnedTetCageAPI::external::OptimizationTetPrioritySampler prioritySampler;
    int priorityLastRefreshIteration = std::numeric_limits<int>::min();
    auto refreshPrioritySampler = [&](int iter)
    {
        bindResidentOptimizerDummies();
        SkinnedTetCageAPI::recordD3D12OptimizerSoftmaxCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
        std::ostringstream stage;
        stage << "optimizer priority weight readback before iteration " << (iter + 1);
        std::vector<float> gpuWeights = readbackVector<float>(ctx, weightsB, vertexCount * boneCount, stage.str());
        std::vector<double> denseWeights = toDoubleWeights(gpuWeights);
        std::vector<double> tetRms;
        const auto evaluatePriority = [&] { return SkinnedTetCageAPI::external::evaluateOptimizationTetRmsErrors(
            priorityEvaluationSamples,
            priorityEvaluationTetRanges,
            tetMesh,
            priorityEvaluationFrames,
            priorityEvaluationDqs,
            denseWeights,
            boneCount,
            cpuDqReferenceBones,
            options,
            options.execution.threadCount); };
        try { tetRms = evaluatePriority(); }
        catch (const std::runtime_error&)
        {
            if (!adaptiveGpu) throw;
            adaptiveSession->bestDenseWeights(denseWeights);
            tetRms = evaluatePriority();
        }
        prioritySampler = SkinnedTetCageAPI::external::buildOptimizationTetPrioritySampler(cpuTetSampleRanges, tetRms, options);
        priorityLastRefreshIteration = iter;
        if (options.execution.verbose)
        {
            const auto e = SkinnedTetCageAPI::external::summarizeOptimizationTetRmsErrors(tetRms, priorityEvaluationTetRanges);
            std::cout << "  D3D12 bounded priority refresh at iter " << (iter + 1)
                      << ": representative tet RMS avg = " << e.weightedAverageRms
                      << ", p95 = " << e.p95Rms << ", p99 = " << e.p99Rms
                      << ", max = " << e.maxRms << ", sampled tets = " << e.nonEmptyTetCount << "\n";
        }
        ctx.begin("optimizer work after priority refresh");
        transition(ctx.commandList.Get(), weightsB.gpu.Get(), weightsB.state, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        weightsB.state = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    };

    std::vector<float> finalWeights;
    int submittedUpdates=0, recordedUpdates=0, queuedUpdates=0;
    bool budgetStopped=false;
    auto scoreGpuBudgets = [&](std::vector<float> dense,int completedUpdates)
    {
        bool stopped = false;
        if (adaptiveGpu)
            stopped = adaptiveSession->checkpoint(dense,completedUpdates,result.optimizerBudgetStopping);
        else
        {
            auto candidate = detail::pruneOrdinaryGpuDenseWeights(dense, vertexCount, boneCount, keepN);
            detail::scoreOrdinaryGpuBudgetCandidate(buildInput, result, checkpointOptions, candidate);
            stopped = detail::recordOrdinaryGpuBudgetScore(candidate.score, completedUpdates, result.optimizerBudgetStopping);
            if (stopped || completedUpdates == options.optimization.iterations)
                selectedBudgetCandidate = std::move(candidate);
        }
        if(stopped || completedUpdates==options.optimization.iterations) finalWeights=std::move(dense);
        if(options.execution.verbose)
            std::cout << "  D3D12 sampled budget checkpoint after " << completedUpdates
                      << " Adam updates: " << (stopped ? "reached" : "not reached") << "\n";
        return stopped;
    };
    // Declared after every captured scoring object: future destruction joins
    // the CPU task before those objects leave scope on any exceptional exit.
    std::future<bool> pendingBudget;
    auto finishPendingBudget = [&]() { return pendingBudget.valid() && pendingBudget.get(); };
    auto pendingReady = [&]()
    {
        return pendingBudget.valid() && pendingBudget.wait_for(std::chrono::seconds(0))==std::future_status::ready;
    };
    auto flushUpdates = [&]()
    {
        if(!queuedUpdates)return;
        std::ostringstream stage;
        stage << "optimizer Adam submission " << (recordedUpdates-queuedUpdates+1) << ".." << recordedUpdates;
        ctx.submitAndWait(stage.str());
        submittedUpdates=recordedUpdates;
        queuedUpdates=0; // upload slots may be overwritten only after this fence
        ctx.begin("next optimizer submission");
    };
    auto checkGpuBudgets = [&](int completedUpdates)
    {
        // Finish queued work while the previous CPU checkpoint is still busy.
        // One checkpoint at a time bounds lookahead to the next checkpoint or
        // priority refresh. Accepted output always comes from its own snapshot.
        if(pendingBudget.valid() && !pendingReady())flushUpdates();
        if(finishPendingBudget())return true;
        bindResidentOptimizerDummies();
        SkinnedTetCageAPI::recordD3D12OptimizerSoftmaxCommands(ctx.commandList.Get(),ctx.kernels,optDesc);
        std::ostringstream stage;
        stage << "optimizer budget dense-weight readback after " << completedUpdates << " Adam updates";
        auto dense=readbackVector<float>(ctx,weightsB,denseWeightCount,stage.str());
        submittedUpdates=completedUpdates;
        queuedUpdates=0;
        ctx.begin("optimizer continuation after checkpoint snapshot");
        transition(ctx.commandList.Get(),weightsB.gpu.Get(),weightsB.state,D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        weightsB.state=D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
        if(overlapCheckpoints && completedUpdates<options.optimization.iterations)
        {
            auto snapshot=std::make_shared<std::vector<float>>(std::move(dense));
            try
            {
                pendingBudget=std::async(std::launch::async,[&,snapshot,completedUpdates]()
                    { return scoreGpuBudgets(std::move(*snapshot),completedUpdates); });
                return false;
            }
            catch(const std::system_error&)
            {
                // Thread launch failure is safe: this snapshot has no owner
                // other than the caller if async could not start its task.
                return scoreGpuBudgets(std::move(*snapshot),completedUpdates);
            }
        }
        return scoreGpuBudgets(std::move(dense),completedUpdates);
    };
    std::vector<std::uint32_t> iterationFrames;
    iterationFrames.reserve(batchFrames);
    std::vector<std::size_t> selectedSamples;
    selectedSamples.reserve(batchSamples);
    SkinnedTetCageAPI::external::OptimizationTetBatchScratch priorityBatchScratch;

    for (int iter = 0; iter < options.optimization.iterations; ++iter)
    {
        // Match CPU RNG ordering: frames first, optional deterministic priority
        // refresh second, and random samples/tets last.
        if(pendingReady() && finishPendingBudget()){budgetStopped=true;break;}
        iterationFrames.clear();
        if (useAllFrames)
        {
            for (std::size_t f = 0; f < frameCount; ++f) iterationFrames.push_back(checkedU32Count(f, "D3D12 optimizer frame index"));
        }
        else
        {
            for (std::size_t f = 0; f < batchFrames; ++f) iterationFrames.push_back(checkedU32Count(frameDist(rng), "D3D12 optimizer random frame index"));
        }

        const bool usePriorityThisIteration = priorityRequested
            && iter >= priorityWarmupIterations
            && iter < priorityLastIterationExclusive;
        if (usePriorityThisIteration &&
            (!prioritySampler.usable() || iter == priorityWarmupIterations ||
             (priorityRefresh > 0 && iter - priorityLastRefreshIteration >= priorityRefresh)))
        {
            if(pendingBudget.valid())
            {
                if(!pendingReady())flushUpdates();
                if(finishPendingBudget()){budgetStopped=true;break;}
            }
            refreshPrioritySampler(iter);
            submittedUpdates=recordedUpdates;
            queuedUpdates=0;
        }

        selectedSamples.clear();
        if (useAllSamples)
        {
            selectedSamples.resize(sampleCount);
            std::iota(selectedSamples.begin(), selectedSamples.end(), static_cast<std::size_t>(0));
        }
        else if (usePriorityThisIteration && prioritySampler.usable())
        {
            const auto& tetBatch = SkinnedTetCageAPI::external::selectOptimizationTetBatch(
                cpuTetSampleRanges,prioritySampler,batchSamples,rng,priorityBatchScratch);
            SkinnedTetCageAPI::external::fillOptimizationSampleIndicesForTetBatch(cpuTetSampleRanges,tetBatch,selectedSamples);
            // Whole-tet selection may overshoot its target. The GPU scratch and
            // dispatch budget is a hard safety boundary, so truncate the final
            // selected tet's tail while retaining every earlier selected sample.
            if (selectedSamples.size() > batchSamples) selectedSamples.resize(batchSamples);
        }
        if (selectedSamples.empty())
        {
            selectedSamples.reserve(batchSamples);
            for (std::size_t i = 0; i < batchSamples; ++i) selectedSamples.push_back(sampleDist(rng));
        }

        compactBatchByTet(selectedSamples);
        if (compact.sampleIndices.empty()) throw std::runtime_error("D3D12 optimizer produced an empty compact minibatch");
        const std::size_t actualBatchSamples = compact.sampleIndices.size();
        const std::size_t batchTetPositionCount = checkedSizeProduct(iterationFrames.size(), vertexCount, "D3D12 optimizer batch tet-position count");
        const std::size_t batchResidualCount = checkedSizeProduct(iterationFrames.size(), actualBatchSamples, "D3D12 optimizer batch residual count");
        const std::size_t sampleCornerBoneGradCount = checkedSizeProduct(
            checkedSizeProduct(actualBatchSamples, static_cast<std::size_t>(4), "D3D12 optimizer batch sample-corner count"),
            boneCount,
            "D3D12 optimizer batch sample-corner-bone gradient count");
        const std::size_t dqsClipScaleCount = useDqsSkinning && options.optimization.dualQuaternion.gradientClip > 0.0
            ? checkedSizeProduct(batchResidualCount, static_cast<std::size_t>(4), "D3D12 optimizer DQS clip-scale count")
            : static_cast<std::size_t>(1);
        const std::size_t sampleCornerBoneGradBytes = checkedSizeProduct(sampleCornerBoneGradCount, sizeof(float), "D3D12 optimizer sample-gradient buffer bytes");
        if (sampleCornerBoneGradBytes > kD3D12MaxOptimizerSampleGradientBytes)
            throw std::runtime_error("Internal D3D12 optimizer minibatch exceeded the hard sample-gradient memory budget");
        checkedU32Count(batchTetPositionCount, "D3D12 optimizer batch tet-position count");
        checkedU32Count(batchResidualCount, "D3D12 optimizer batch residual count");
        checkedU32Count(sampleCornerBoneGradCount, "D3D12 optimizer sample-corner-bone gradient count");
        checkedU32Count(dqsClipScaleCount, "D3D12 optimizer DQS clip-scale count");

        inputUploads.writeAndRecord(ctx,static_cast<std::size_t>(queuedUpdates),
            iterationFrames,compact.sampleIndices,compact.tetRanges);

        optDesc.tetSampleRanges = inputUploads.ranges.ref();
        optDesc.frameIndices = inputUploads.frames.ref();
        optDesc.batchSampleIndices = inputUploads.samples.ref();
        optDesc.batchTetPositions = batchTetPositionB.ref();
        optDesc.batchTetDqStates = batchTetDqStateB.ref();
        optDesc.batchResiduals = batchResidualB.ref();
        optDesc.sampleCornerBoneGrad = sampleCornerBoneGradB.ref();
        optDesc.dqsClipScales = dqsClipScaleB.ref();
        optDesc.batchFrameCount = checkedU32Count(iterationFrames.size(), "D3D12 optimizer actual batch frame count");
        optDesc.batchSampleCount = checkedU32Count(actualBatchSamples, "D3D12 optimizer actual batch sample count");
        optDesc.iteration = checkedU32Count(static_cast<std::size_t>(iter + 1), "D3D12 optimizer iteration");
        const double totalBatchWeight = compact.sampleWeightSum * static_cast<double>(iterationFrames.size());
        optDesc.inverseBatchWeight = static_cast<float>(totalBatchWeight > 1.0e-30 ? 1.0 / totalBatchWeight : 1.0);

        SkinnedTetCageAPI::recordD3D12OptimizerSoftmaxCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
        SkinnedTetCageAPI::recordD3D12OptimizerGradientCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
        SkinnedTetCageAPI::recordD3D12OptimizerAdamUpdateCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
        // Order scratch reads before the next update writes those buffers
        // within the same submission.
        SkinnedTetCageAPI::recordD3D12UavBarrier(ctx.commandList.Get());
        recordedUpdates=iter+1;
        ++queuedUpdates;
        const bool checkpointDue=detail::ordinaryGpuBudgetCheckpointDue(iter+1,options) ||
            (adaptiveGpu && ((iter+1)==options.optimization.iterations ||
                (iter+1)%options.optimization.budgetCheckInterval==0));
        if(checkpointDue)
        {
            if(checkGpuBudgets(iter+1)){budgetStopped=true;break;}
        }
        else if(queuedUpdates==submissionSlots || (iter+1)==options.optimization.iterations)
            flushUpdates();
    }

    if(finishPendingBudget())budgetStopped=true;
    if(!budgetStopped)result.optimizerBudgetStopping.iterationsExecuted=recordedUpdates;
    result.optimizerBudgetStopping.gpuUpdatesSubmitted=submittedUpdates;
    result.optimizerBudgetStopping.gpuLookaheadUpdatesDiscarded=budgetStopped
        ? std::max(0,submittedUpdates-result.optimizerBudgetStopping.iterationsExecuted) : 0;
    if(budgetStoppingRequested || adaptiveGpu)
    {
        // All submitted work has already reached a fence. Do not execute a
        // partially recorded speculative submission after accepting an older
        // checkpoint. Its CPU/GPU input buffers can now be released safely.
        ctx.checkWorkHr(ctx.commandList->Close(),"Close unused optimizer continuation failed");
    }
    if(options.execution.verbose)
        std::cout << "  GPU Adam updates submitted = " << submittedUpdates
                  << ", discarded lookahead = " << result.optimizerBudgetStopping.gpuLookaheadUpdatesDiscarded << "\n";

    if (!budgetStoppingRequested && !adaptiveGpu)
    {
        // Use the dense objective and final readback when budget stopping is off.
        bindResidentOptimizerDummies();
        SkinnedTetCageAPI::recordD3D12OptimizerSoftmaxCommands(ctx.commandList.Get(), ctx.kernels, optDesc);
        result.optimizedSkinningFinalLoss =
            evaluateCachedLossTiled("optimizer final cached-loss tile").meanSquaredDistance;
        finalWeights = readbackVector<float>(ctx, weightsB, denseWeightCount, "optimizer final dense-weight readback");
    }

    if (priorityRequested && options.execution.verbose)
    {
        std::vector<double> denseWeights = toDoubleWeights(finalWeights);
        std::vector<double> finalTetRms;
        const auto evaluatePriority = [&] { return SkinnedTetCageAPI::external::evaluateOptimizationTetRmsErrors(
            priorityEvaluationSamples,
            priorityEvaluationTetRanges,
            tetMesh,
            priorityEvaluationFrames,
            priorityEvaluationDqs,
            denseWeights,
            boneCount,
            cpuDqReferenceBones,
            options,
            options.execution.threadCount); };
        try { finalTetRms = evaluatePriority(); }
        catch (const std::runtime_error&)
        {
            if (!adaptiveGpu) throw;
            adaptiveSession->bestDenseWeights(denseWeights);
            finalTetRms = evaluatePriority();
        }
        const SkinnedTetCageAPI::external::OptimizationTetErrorSummary e =
            SkinnedTetCageAPI::external::summarizeOptimizationTetRmsErrors(finalTetRms, priorityEvaluationTetRanges);
        std::cout << "  final bounded representative D3D12 per-tet RMS tail after prioritized batching:"
                  << " avg = " << e.weightedAverageRms
                  << ", p95 = " << e.p95Rms
                  << ", p99 = " << e.p99Rms
                  << ", max = " << e.maxRms << "\n";
    }

    if (adaptiveGpu)
        adaptiveSession->install(result,result.optimizerBudgetStopping);
    else if (budgetStoppingRequested)
    {
        detail::installOrdinaryGpuBudgetCandidate(result, std::move(selectedBudgetCandidate), true);
    }
    else
    {
        auto candidate = detail::pruneOrdinaryGpuDenseWeights(finalWeights, vertexCount, boneCount, keepN);
        result.tetBoneOffsets = std::move(candidate.offsets);
        result.tetBoneIDs = std::move(candidate.ids);
        result.tetBoneWeights = std::move(candidate.weights);
        result.finalCandidateScore = SkinnedTetCageAPI::ReconstructionCandidateScore();
        result.finalReconstructionError = SkinnedTetCageAPI::ReconstructionErrorStats();
        result.finalRelativeReconstructionError = SkinnedTetCageAPI::RelativeReconstructionErrorStats();
        result.finalTetReconstructionRmsSummary = SkinnedTetCageAPI::TetReconstructionRmsSummary();
        result.tetReconstructionRmsErrors.clear();
    }

    if (!adaptiveGpu) result.optimizedTetBoneWeights = true;

    SkinnedTetCageAPI::external::validateOptimizationRestGeometry(tetMesh,result);
    if (options.execution.verbose)
    {
        std::cout << "D3D12 GPU tet skinning optimizer backend finished; returned influences = "
                  << result.tetBoneIDs.size() << "\n";
    }
}

} // namespace SampleGpu

#else // D3D12_GPU_SUPPORT

namespace SampleGpu
{
void printD3D12Adapters()
{
    std::cout << "This build was not compiled with D3D12_GPU_SUPPORT.\n";
}

GpuAvailability queryD3D12Availability(const GpuAdapterSelector&)
{
    return GpuAvailability{ false, false, "This build was not compiled with D3D12_GPU_SUPPORT." };
}

SkinnedTetCageAPI::ReconstructionErrorStats computeFinalReconstructionErrorD3D12(
    const SkinnedTetCageAPI::BuildInput&,
    const SkinnedTetCageAPI::BuildResult&,
    const SkinnedTetCageAPI::BuildOptions&,
    int,
    bool,
    const GpuAdapterSelector&)
{
    throw std::runtime_error("This build was not compiled with D3D12_GPU_SUPPORT.");
}

void optimizeTetBoneWeightsD3D12(
    const SkinnedTetCageAPI::BuildInput&,
    SkinnedTetCageAPI::BuildResult&,
    const SkinnedTetCageAPI::BuildOptions&,
    const GpuAdapterSelector&,
    const GpuOptimizerExecutionOptions& execution)
{
    detail::validateGpuOptimizerExecution(execution);
    throw std::runtime_error("This build was not compiled with D3D12_GPU_SUPPORT.");
}
} // namespace SampleGpu

#endif // D3D12_GPU_SUPPORT
