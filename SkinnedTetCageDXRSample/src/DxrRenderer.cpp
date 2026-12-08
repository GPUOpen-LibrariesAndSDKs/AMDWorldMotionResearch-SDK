// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "DxrRenderer.h"
#include "../../utilities/DxrUtilities.h"
#include "../../utilities/RendererMath.h"
#include "Win32Util.h"
#include "TetCageRuntimeDqs.h"

#include <dxcapi.h>
#include <d3d12shader.h>
#include <d3d12sdklayers.h>
#include <wincodec.h>

#include <algorithm>
#include <filesystem>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <exception>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>

// Renderer architecture notes for maintainers:
//
// * buildStaticBlases() creates one static reference-local BLAS for each
//   non-empty clipped mini-mesh. The BLAS vertices are stored as
//   pReference - tet.v0Reference, so
//   the TLAS instance transform can be exactly A * inverse(M) with translation
//   a0.
// * With glTF/GLB input, the CPU samples animation curves and stages current
//   and previous bone matrices for copies into DEFAULT-heap GPU buffers.
//   TetCageUpdate.hlsl skins cage vertices, skins
//   only mini-mesh vertices whose owning tets currently use dynamic BLASes,
//   writes TLAS instance descriptors, and keeps current/previous cage poses for
//   world-space current-tet barycentric TAA motion. When every tet uses the
//   affine path, the mini-mesh dispatch and all dynamic-BLAS updates are skipped.
// * The slider-controlled hybrid fallback is driven only by builder `te`
//   records. Each value is the maximum, over sampled animation frames, of
//   area-weighted RMS direct reconstruction distance. Values above the runtime
//   threshold reference a dynamic world-space BLAS; lower values keep the cheap
//   static-BLAS affine instance path.
// * A loader audit detects geometrically coincident copied cage faces
//   that are crossed by matching source-triangle fragment borders. Both tets on
//   such an interface are direct-BLAS safety candidates whenever the slider is
//   above zero. The exact zero endpoint suspends every dynamic selector so it
//   really is a no-update tet-only diagnostic state.
//   The GPU receives +INF in its private error-selection buffer for these tets;
//   the finite builder `te` values remain intact for reporting.
// * An optional animated-tet quality safety fallback can additionally force the
//   direct path for current or previous tets that are inverted, non-finite,
//   collapsed relative to the affine-reference volume, or badly shaped. The
//   quality predicate
//   runs in BuildInstanceDescsCS and is conservatively mirrored by a multi-
//   threaded CPU pass so only the required dynamic BLAS updates are recorded.
//   The loader classifies actual cross-tet shared mini-mesh edges through a
//   geometric boundary weld, source-triangle IDs, tet-face adjacency, and
//   projected segment overlap. Dynamic/dynamic interfaces stay
//   directly skinned; only the dynamic side of a dynamic/affine interface is
//   snapped to the tet-affine map.
//   Dynamic BLAS scratch storage must be sized for the initial build as well as
//   later updates; UpdateScratchDataSizeInBytes alone is not sufficient for the
//   first BuildRaytracingAccelerationStructure call.
// * Without glTF/GLB input, the cage-keyframe path builds TLAS descriptors on
//   the CPU from rest/keyframed cage vertices. It does not use dynamic BLASes
//   because no skeleton-driven mini-mesh skinning pass is available.

using Microsoft::WRL::ComPtr;
using SampleMath::Affine3x4;
using SampleMath::Vec3;

namespace
{
using sample_utilities::dxr::bufferDesc;
using sample_utilities::dxr::heapProps;

using sample_utilities::renderer::isFiniteVec3;
using sample_utilities::renderer::transformPointCpu;
using sample_utilities::renderer::skinCagePointCpu;
using sample_utilities::renderer::signedTetDeterminant;
using sample_utilities::renderer::minimumTetAltitudeOverMaximumEdge;
using sample_utilities::renderer::conservativeCpuQualityThreshold;
using sample_utilities::renderer::requiresCpuTetQualityFallback;
using sample_utilities::renderer::includePoint;
using sample_utilities::renderer::includePoints;
using sample_utilities::renderer::boundsCenter;
using sample_utilities::renderer::boundsRadiusAround;
using sample_utilities::renderer::Bounds3;

using sample_utilities::dxr::alignTo;

uint32_t normalizedWorkerCount(uint32_t requestedThreadCount, std::size_t itemCount)
{
    if (itemCount <= 1u)
        return 1u;

    uint32_t workerCount = requestedThreadCount;
    if (workerCount == 0u)
    {
        workerCount = std::thread::hardware_concurrency();
        if (workerCount == 0u)
            workerCount = 1u;
    }

    // This path runs every rendered skeletal frame. Avoid creating dozens of
    // short-lived workers for the common few-hundred-vertex/few-hundred-tet
    // case while still scaling to large cages. An explicit N remains a maximum.
    constexpr std::size_t MinimumItemsPerWorker = 128u;
    const std::size_t workLimitedWorkerCount = std::max<std::size_t>(
        1u,
        (itemCount + MinimumItemsPerWorker - 1u) / MinimumItemsPerWorker);
    return static_cast<uint32_t>(std::min<std::size_t>(
        workerCount,
        workLimitedWorkerCount));
}

template <typename RangeFunction>
void parallelForRanges(
    std::size_t itemCount,
    uint32_t requestedThreadCount,
    const RangeFunction& function)
{
    if (itemCount == 0u)
        return;

    const uint32_t workerCount = normalizedWorkerCount(requestedThreadCount, itemCount);
    if (workerCount <= 1u)
    {
        function(0u, itemCount);
        return;
    }

    const std::size_t chunkSize = std::max<std::size_t>(
        1u,
        itemCount / (static_cast<std::size_t>(workerCount) * 8u));
    std::atomic<std::size_t> nextBegin(0u);
    std::exception_ptr firstException;
    std::mutex exceptionMutex;

    auto worker = [&]()
    {
        for (;;)
        {
            const std::size_t begin = nextBegin.fetch_add(chunkSize, std::memory_order_relaxed);
            if (begin >= itemCount)
                break;
            const std::size_t end = std::min(itemCount, begin + chunkSize);
            try
            {
                function(begin, end);
            }
            catch (...)
            {
                {
                    std::lock_guard<std::mutex> lock(exceptionMutex);
                    if (!firstException)
                        firstException = std::current_exception();
                }
                nextBegin.store(itemCount, std::memory_order_relaxed);
                break;
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(workerCount - 1u));
    for (uint32_t workerIndex = 1u; workerIndex < workerCount; ++workerIndex)
        workers.emplace_back(worker);
    worker();
    for (std::thread& thread : workers)
        thread.join();
    if (firstException)
        std::rethrow_exception(firstException);
}


tet_cage_runtime_dqs::RigidTransformd runtimeRigidTransformCpu(
    const GltfSkinning::SkinningAsset::Mat4& matrix)
{
    tet_cage_runtime_dqs::RigidTransformd transform;
    transform.rotation = {
        matrix.m[0], matrix.m[4], matrix.m[8],
        matrix.m[1], matrix.m[5], matrix.m[9],
        matrix.m[2], matrix.m[6], matrix.m[10] };
    transform.translation = {
        matrix.m[12], matrix.m[13], matrix.m[14] };
    return transform;
}

std::vector<tet_cage_runtime_dqs::DualQuatd> runtimeBoneDqsCpu(
    const std::vector<GltfSkinning::SkinningAsset::Mat4>& matrices,
    tet_cage_sample::RuntimeSkinningModel model)
{
    std::vector<tet_cage_runtime_dqs::DualQuatd> result;
    result.reserve(matrices.size());
    for (std::size_t bone = 0; bone < matrices.size(); ++bone)
    {
        const auto converted =
            tet_cage_runtime_dqs::rigidTransformToDualQuaternion(
                runtimeRigidTransformCpu(matrices[bone]),
                {1.0e-3, true, model == tet_cage_sample::RuntimeSkinningModel::DualQuaternionUniformScale});
        if (!converted.ok)
        {
            throw std::runtime_error(
                "Runtime bone " + std::to_string(bone) +
                " cannot be represented by DQS: " + converted.diagnostic);
        }
        result.push_back(converted.value);
    }
    return result;
}





struct CpuNormalMip
{
    uint32_t width = 0;
    uint32_t height = 0;
    std::vector<std::uint8_t> rgba;
};

struct CpuNormalImage
{
    std::vector<CpuNormalMip> mips;
};

class ScopedComInitialization
{
public:
    ScopedComInitialization()
    {
        m_result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        if (FAILED(m_result) && m_result != RPC_E_CHANGED_MODE)
            throwIfFailed(m_result, "CoInitializeEx for WIC normal-map decoding");
    }
    ~ScopedComInitialization()
    {
        if (SUCCEEDED(m_result)) CoUninitialize();
    }

private:
    HRESULT m_result = E_FAIL;
};

std::uint8_t encodeNormalComponent(float value)
{
    const float encoded = std::clamp(value * 0.5f + 0.5f, 0.0f, 1.0f);
    return static_cast<std::uint8_t>(std::lround(encoded * 255.0f));
}

CpuNormalMip makeNextWrappedNormalMip(const CpuNormalMip& source)
{
    CpuNormalMip destination;
    destination.width = std::max(1u, source.width / 2u);
    destination.height = std::max(1u, source.height / 2u);
    destination.rgba.resize(
        static_cast<std::size_t>(destination.width) * destination.height * 4u);

    for (uint32_t y = 0; y < destination.height; ++y)
    {
        const double sourceYBegin =
            static_cast<double>(y) * source.height / destination.height;
        const double sourceYEnd =
            static_cast<double>(y + 1u) * source.height / destination.height;
        const uint32_t firstSourceY = static_cast<uint32_t>(
            std::floor(sourceYBegin));
        const uint32_t lastSourceY = std::min(
            source.height,
            static_cast<uint32_t>(std::ceil(sourceYEnd)));
        for (uint32_t x = 0; x < destination.width; ++x)
        {
            const double sourceXBegin =
                static_cast<double>(x) * source.width / destination.width;
            const double sourceXEnd =
                static_cast<double>(x + 1u) * source.width / destination.width;
            const uint32_t firstSourceX = static_cast<uint32_t>(
                std::floor(sourceXBegin));
            const uint32_t lastSourceX = std::min(
                source.width,
                static_cast<uint32_t>(std::ceil(sourceXEnd)));
            Vec3 accumulated = {};
            for (uint32_t sy = firstSourceY; sy < lastSourceY; ++sy)
            {
                const double yCoverage = std::max(
                    0.0,
                    std::min(sourceYEnd, static_cast<double>(sy + 1u)) -
                        std::max(sourceYBegin, static_cast<double>(sy)));
                for (uint32_t sx = firstSourceX; sx < lastSourceX; ++sx)
                {
                    const double xCoverage = std::max(
                        0.0,
                        std::min(sourceXEnd, static_cast<double>(sx + 1u)) -
                            std::max(sourceXBegin, static_cast<double>(sx)));
                    const float coverage = static_cast<float>(
                        xCoverage * yCoverage);
                    const std::size_t sourceOffset =
                        (static_cast<std::size_t>(sy) * source.width + sx) * 4u;
                    accumulated.x += coverage * (
                        static_cast<float>(source.rgba[sourceOffset + 0u]) /
                            127.5f - 1.0f);
                    accumulated.y += coverage * (
                        static_cast<float>(source.rgba[sourceOffset + 1u]) /
                            127.5f - 1.0f);
                    accumulated.z += coverage * (
                        static_cast<float>(source.rgba[sourceOffset + 2u]) /
                            127.5f - 1.0f);
                }
            }
            const float lengthSquared = SampleMath::dot(accumulated, accumulated);
            const Vec3 normal = lengthSquared > 1.0e-20f
                ? accumulated / std::sqrt(lengthSquared)
                : Vec3{ 0.0f, 0.0f, 1.0f };
            const std::size_t destinationOffset =
                (static_cast<std::size_t>(y) * destination.width + x) * 4u;
            destination.rgba[destinationOffset + 0u] = encodeNormalComponent(normal.x);
            destination.rgba[destinationOffset + 1u] = encodeNormalComponent(normal.y);
            destination.rgba[destinationOffset + 2u] = encodeNormalComponent(normal.z);
            destination.rgba[destinationOffset + 3u] = 255u;
        }
    }
    return destination;
}

CpuNormalImage buildNormalAwareMipChain(CpuNormalMip base)
{
    if (base.width == 0u || base.height == 0u ||
        base.rgba.size() !=
            static_cast<std::size_t>(base.width) * base.height * 4u)
    {
        throw std::runtime_error("Decoded normal map has invalid dimensions or byte count.");
    }

    CpuNormalImage image;
    image.mips.push_back(std::move(base));
    while (image.mips.back().width > 1u || image.mips.back().height > 1u)
        image.mips.push_back(makeNextWrappedNormalMip(image.mips.back()));
    return image;
}

CpuNormalImage flatNormalImage()
{
    CpuNormalMip base;
    base.width = 1u;
    base.height = 1u;
    base.rgba = { 128u, 128u, 255u, 255u };
    return buildNormalAwareMipChain(std::move(base));
}

CpuNormalImage decodeLinearPngNormalMap(const std::string& utf8Path)
{
    ScopedComInitialization com;
    ComPtr<IWICImagingFactory> factory;
    throwIfFailed(
        CoCreateInstance(
            CLSID_WICImagingFactory,
            nullptr,
            CLSCTX_INPROC_SERVER,
            IID_PPV_ARGS(&factory)),
        "Create WIC imaging factory");

    ComPtr<IWICBitmapDecoder> decoder;
    const std::wstring path = widen(utf8Path);
    throwIfFailed(
        factory->CreateDecoderFromFilename(
            path.c_str(),
            nullptr,
            GENERIC_READ,
            WICDecodeMetadataCacheOnDemand,
            &decoder),
        "Open external normal-map PNG");
    GUID containerFormat = {};
    throwIfFailed(decoder->GetContainerFormat(&containerFormat), "Query normal-map container format");
    if (!IsEqualGUID(containerFormat, GUID_ContainerFormatPng))
        throw std::runtime_error("A glTF normal-map image is not a PNG: " + utf8Path);

    ComPtr<IWICBitmapFrameDecode> frame;
    throwIfFailed(decoder->GetFrame(0u, &frame), "Decode normal-map PNG frame");
    UINT width = 0u;
    UINT height = 0u;
    throwIfFailed(frame->GetSize(&width, &height), "Query normal-map PNG dimensions");
    if (width == 0u || height == 0u)
        throw std::runtime_error("Normal-map PNG has zero width or height: " + utf8Path);

    ComPtr<IWICFormatConverter> converter;
    throwIfFailed(factory->CreateFormatConverter(&converter), "Create WIC normal-map converter");
    throwIfFailed(
        converter->Initialize(
            frame.Get(),
            GUID_WICPixelFormat32bppRGBA,
            WICBitmapDitherTypeNone,
            nullptr,
            0.0,
            WICBitmapPaletteTypeCustom),
        "Convert normal-map PNG to linear RGBA8 bytes");

    const uint64_t rowBytes = static_cast<uint64_t>(width) * 4u;
    const uint64_t totalBytes = rowBytes * height;
    if (rowBytes > std::numeric_limits<UINT>::max() ||
        totalBytes > std::numeric_limits<UINT>::max() ||
        totalBytes > std::numeric_limits<std::size_t>::max())
    {
        throw std::runtime_error("Normal-map PNG is too large for WIC CopyPixels.");
    }

    CpuNormalMip base;
    base.width = width;
    base.height = height;
    base.rgba.resize(static_cast<std::size_t>(totalBytes));
    throwIfFailed(
        converter->CopyPixels(
            nullptr,
            static_cast<UINT>(rowBytes),
            static_cast<UINT>(totalBytes),
            base.rgba.data()),
        "Read normal-map PNG pixels");
    return buildNormalAwareMipChain(std::move(base));
}

using sample_utilities::dxr::transitionBarrier;

using sample_utilities::dxr::uavBarrier;

using sample_utilities::dxr::alignedAccelerationStructureBytes;

using sample_utilities::dxr::validateAccelerationPrebuildInfo;

using sample_utilities::dxr::requiredInitialBuildScratchBytes;

using sample_utilities::dxr::requiredBuildOrUpdateScratchBytes;

ComPtr<IDxcBlob> compileDxrLibrary(const std::wstring& filePath)
{
    ComPtr<IDxcUtils> utils;
    ComPtr<IDxcCompiler3> compiler;
    throwIfFailed(DxcCreateInstance(CLSID_DxcUtils, IID_PPV_ARGS(&utils)), "DxcCreateInstance(CLSID_DxcUtils)");
    throwIfFailed(DxcCreateInstance(CLSID_DxcCompiler, IID_PPV_ARGS(&compiler)), "DxcCreateInstance(CLSID_DxcCompiler)");

    ComPtr<IDxcBlobEncoding> source;
    throwIfFailed(utils->LoadFile(filePath.c_str(), nullptr, &source), "DXC LoadFile");

    DxcBuffer sourceBuffer = {};
    sourceBuffer.Ptr = source->GetBufferPointer();
    sourceBuffer.Size = source->GetBufferSize();
    sourceBuffer.Encoding = DXC_CP_UTF8;

    std::vector<LPCWSTR> args;
    args.push_back(filePath.c_str());
    args.push_back(L"-T");
    args.push_back(L"lib_6_3");
    args.push_back(L"-HV");
    args.push_back(L"2021");
#if defined(_DEBUG)
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
#else
    args.push_back(L"-O3");
#endif

    ComPtr<IDxcIncludeHandler> includeHandler;
    throwIfFailed(utils->CreateDefaultIncludeHandler(&includeHandler), "DXC CreateDefaultIncludeHandler");
    const std::wstring includeDirectory = std::filesystem::path(filePath).parent_path().wstring();
    if (!includeDirectory.empty())
    {
        args.push_back(L"-I");
        args.push_back(includeDirectory.c_str());
    }

    ComPtr<IDxcResult> result;
    throwIfFailed(compiler->Compile(&sourceBuffer, args.data(), static_cast<uint32_t>(args.size()), includeHandler.Get(), IID_PPV_ARGS(&result)), "DXC Compile");

    ComPtr<IDxcBlobUtf8> errors;
    result->GetOutput(DXC_OUT_ERRORS, IID_PPV_ARGS(&errors), nullptr);
    if (errors && errors->GetStringLength() > 0)
        OutputDebugStringA(errors->GetStringPointer());

    HRESULT status = S_OK;
    throwIfFailed(result->GetStatus(&status), "DXC GetStatus");
    if (FAILED(status))
    {
        std::string message = errors ? errors->GetStringPointer() : "DXC failed without diagnostics.";
        throw std::runtime_error(message);
    }

    ComPtr<IDxcBlob> dxil;
    throwIfFailed(result->GetOutput(DXC_OUT_OBJECT, IID_PPV_ARGS(&dxil), nullptr), "DXC GetOutput(DXIL)");
    return dxil;
}


ComPtr<IDxcBlob> compileComputeShader(const std::wstring& filePath, const wchar_t* entryPoint)
{
    ComPtr<IDxcUtils> utils;
    ComPtr<IDxcCompiler3> compiler;
    throwIfFailed(DxcCreateInstance(CLSID_DxcUtils, IID_PPV_ARGS(&utils)), "DxcCreateInstance(CLSID_DxcUtils)");
    throwIfFailed(DxcCreateInstance(CLSID_DxcCompiler, IID_PPV_ARGS(&compiler)), "DxcCreateInstance(CLSID_DxcCompiler)");

    ComPtr<IDxcBlobEncoding> source;
    throwIfFailed(utils->LoadFile(filePath.c_str(), nullptr, &source), "DXC LoadFile(compute)");

    DxcBuffer sourceBuffer = {};
    sourceBuffer.Ptr = source->GetBufferPointer();
    sourceBuffer.Size = source->GetBufferSize();
    sourceBuffer.Encoding = DXC_CP_UTF8;

    std::vector<LPCWSTR> args;
    args.push_back(filePath.c_str());
    args.push_back(L"-E");
    args.push_back(entryPoint);
    args.push_back(L"-T");
    args.push_back(L"cs_6_0");
    args.push_back(L"-HV");
    args.push_back(L"2021");
#if defined(_DEBUG)
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
#else
    args.push_back(L"-O3");
#endif

    ComPtr<IDxcIncludeHandler> includeHandler;
    throwIfFailed(utils->CreateDefaultIncludeHandler(&includeHandler), "DXC CreateDefaultIncludeHandler");
    const std::wstring includeDirectory = std::filesystem::path(filePath).parent_path().wstring();
    if (!includeDirectory.empty())
    {
        args.push_back(L"-I");
        args.push_back(includeDirectory.c_str());
    }

    ComPtr<IDxcResult> result;
    throwIfFailed(compiler->Compile(&sourceBuffer, args.data(), static_cast<uint32_t>(args.size()), includeHandler.Get(), IID_PPV_ARGS(&result)), "DXC Compile(compute)");

    ComPtr<IDxcBlobUtf8> errors;
    result->GetOutput(DXC_OUT_ERRORS, IID_PPV_ARGS(&errors), nullptr);
    if (errors && errors->GetStringLength() > 0)
        OutputDebugStringA(errors->GetStringPointer());

    HRESULT status = S_OK;
    throwIfFailed(result->GetStatus(&status), "DXC GetStatus(compute)");
    if (FAILED(status))
    {
        std::string message = errors ? errors->GetStringPointer() : "DXC compute shader compilation failed without diagnostics.";
        throw std::runtime_error(message);
    }

    ComPtr<IDxcBlob> dxil;
    throwIfFailed(result->GetOutput(DXC_OUT_OBJECT, IID_PPV_ARGS(&dxil), nullptr), "DXC GetOutput(compute DXIL)");
    return dxil;
}

std::wstring executableDirectory()
{
    wchar_t path[MAX_PATH] = {};
    const DWORD len = GetModuleFileNameW(nullptr, path, MAX_PATH);
    std::wstring s(path, path + len);
    const std::size_t slash = s.find_last_of(L"\\/");
    return slash == std::wstring::npos ? L"." : s.substr(0, slash);
}

bool fileExists(const std::wstring& path)
{
    const DWORD attrs = GetFileAttributesW(path.c_str());
    return attrs != INVALID_FILE_ATTRIBUTES && !(attrs & FILE_ATTRIBUTE_DIRECTORY);
}


}

DxrRenderer::DxrRenderer(
    HWND hwnd,
    const SampleConfig& config,
    TetCageScene scene,
    const StartupProgressCallback& progress)
    : m_config(config), m_scene(std::move(scene)), m_hwnd(hwnd), m_paused(config.pause)
{
    try
    {
    reportStartupProgress(progress, 0.0f, "Preparing renderer scene state");
    m_startTime = std::chrono::steady_clock::now();
    m_lastFrameTime = m_startTime;

    m_maxTetReconstructionError = m_scene.tetReconstructionErrors.empty()
        ? 0.0f
        : *std::max_element(m_scene.tetReconstructionErrors.begin(), m_scene.tetReconstructionErrors.end());
    // Error-driven dynamic rendering requires skeletal playback, explicit te
    // records, and at least one positive reconstruction error. The optional
    // quality fallback, copied-surface seam defense, and cage-LOD detail can
    // independently require dynamic BLASes even when te is absent/all zero.
    m_errorDrivenDynamicBlasAvailable = m_scene.hasSkeletalPlayback() &&
        m_scene.hasTetReconstructionErrors &&
        m_maxTetReconstructionError > 0.0f;
    m_tetQualityFallbackEnabled = m_scene.hasSkeletalPlayback() &&
        config.directSkinPoorQualityTets;
    m_forcedDirectFallbackEnabled = m_scene.hasSkeletalPlayback() &&
        m_scene.combinedForcedDirectTetCount != 0u;
    if (m_scene.combinedForcedDirectTetCount != 0u &&
        !m_scene.hasSkeletalPlayback() && !m_scene.cageAnimation.empty())
    {
        throw std::runtime_error(
            "The cage contains cage-LOD or copied-interface tets that require direct fragment skinning, "
            "but cage-keyframe playback has no such fallback. Supply the original skinned glTF/GLB asset "
            "or rebuild without cage LOD/deformation-region separation.");
    }
    m_hybridDynamicBlasAvailable = m_errorDrivenDynamicBlasAvailable ||
        m_tetQualityFallbackEnabled || m_forcedDirectFallbackEnabled;
    if (config.dynamicReconstructionErrorThreshold >= 0.0f)
        setDynamicReconstructionErrorThreshold(config.dynamicReconstructionErrorThreshold);
    else
        setDirectSkinSliderFraction(0.0f);

    initializeCameraFit(mapStartupProgress(progress, 0.03f, 0.09f));

    reportStartupProgress(progress, 0.09f, "Creating D3D12 device and checking DXR support");
    createDeviceObjects(hwnd);
    reportStartupProgress(progress, 0.15f, "Creating GPU command queue and synchronization objects");
    createCommandObjects();
    reportStartupProgress(progress, 0.20f, "Creating presentation swap chain");
    createSwapChain(hwnd);
    reportStartupProgress(progress, 0.25f, "Resolving GLB normal-map texture bindings");
    prepareNormalMapTextureBindings();
    reportStartupProgress(progress, 0.28f, "Creating shader-visible descriptor heaps");
    createDescriptorHeaps();
    reportStartupProgress(progress, 0.31f, "Creating swap-chain render-target views");
    createBackBufferRtvs();
    reportStartupProgress(progress, 0.34f, "Creating ray-tracing output and motion-vector textures");
    createOutputTexture();
    reportStartupProgress(progress, 0.37f, "Creating camera GPU resources");
    createCameraBuffer();
    createRaytracingPipeline(mapStartupProgress(progress, 0.40f, 0.50f));
    if (m_scene.hasSkeletalPlayback())
    {
        createGpuCageUpdatePipeline(mapStartupProgress(progress, 0.50f, 0.57f));
    }
    reportStartupProgress(progress, 0.57f, "Creating ray-tracing shader table");
    createShaderTable();
    buildStaticBlases(mapStartupProgress(progress, 0.60f, 0.91f));
    if (m_scene.hasSkeletalPlayback())
    {
        createGpuCageUpdateResources(mapStartupProgress(progress, 0.92f, 0.99f));
    }
    else
    {
        reportStartupProgress(progress, 0.92f, "Creating static/default animation resources");
        createDefaultRaytracingBoneBuffer();
        createDefaultCageMotionResources();
    }
    reportStartupProgress(progress, 1.0f, "Renderer initialization complete");
    }
    catch (...)
    {
        // A constructor-time Close/error can occur after the Win32 fence event
        // was created. GPU submission paths drain before rethrowing; close the
        // raw HANDLE here because a failed constructor does not run ~DxrRenderer.
        if (m_fenceEvent)
        {
            CloseHandle(m_fenceEvent);
            m_fenceEvent = nullptr;
        }
        throw;
    }
}

DxrRenderer::~DxrRenderer()
{
    // Destructors must not terminate the process while an earlier runtime
    // qualification failure is being converted into its JSON result. Normal
    // success paths perform an explicit checked wait before teardown.
    try
    {
        if (m_device) waitForGpu();
    }
    catch (...)
    {
    }
    if (m_fenceEvent) CloseHandle(m_fenceEvent);
}

void DxrRenderer::setDynamicReconstructionErrorThreshold(float threshold)
{
    m_dynamicReconstructionErrorThreshold = std::max(0.0f, threshold);
    m_directSkinSliderFraction = (m_maxTetReconstructionError > 0.0f)
        ? std::max(
            0.0f,
            std::min(
                1.0f,
                1.0f - m_dynamicReconstructionErrorThreshold /
                    m_maxTetReconstructionError))
        : 0.0f;
}

void DxrRenderer::setDirectSkinSliderFraction(float fraction)
{
    const float clamped = std::max(0.0f, std::min(1.0f, fraction));
    m_directSkinSliderFraction = clamped;
    if (!(m_maxTetReconstructionError > 0.0f) || clamped <= 0.0f)
    {
        // The selector is strictly `te > threshold`. One representable step
        // above the maximum therefore gives the slider's exact affine-only
        // endpoint without changing the selector or perturbing stored scores.
        m_dynamicReconstructionErrorThreshold = std::nextafter(
            m_maxTetReconstructionError,
            std::numeric_limits<float>::infinity());
        return;
    }
    m_dynamicReconstructionErrorThreshold =
        (1.0f - clamped) * m_maxTetReconstructionError;
}

float DxrRenderer::directSkinSliderFraction() const
{
    return m_directSkinSliderFraction;
}

bool DxrRenderer::usesDynamicMicroMesh(uint32_t tetIndex) const
{
    // Mandatory adaptive routing precedes the optional slider selectors.
    if (!m_hybridDynamicBlasAvailable ||
        tetIndex >= m_scene.tets.size())
        return false;
    if (pureTetOnlyAnimationEnabled()) return false;

    const bool forcedDirectFallback = m_forcedDirectFallbackEnabled &&
        tetIndex < m_scene.forceDirectSkinningTets.size() &&
        m_scene.forceDirectSkinningTets[static_cast<std::size_t>(tetIndex)] != 0u;
    const bool errorFallback = m_errorDrivenDynamicBlasAvailable &&
        tetIndex < m_scene.tetReconstructionErrors.size() &&
        m_scene.tetReconstructionErrors[static_cast<std::size_t>(tetIndex)] >
            m_dynamicReconstructionErrorThreshold;
    const bool qualityFallback = m_tetQualityFallbackEnabled &&
        tetIndex < m_cpuTetQualityCandidates.size() &&
        m_cpuTetQualityCandidates[static_cast<std::size_t>(tetIndex)] != 0u;
    const bool adaptiveRequired = tetIndex < m_scene.adaptiveDirectRequiredTets.size() &&
        m_scene.adaptiveDirectRequiredTets[tetIndex] != 0u;
    return tet_cage_sample::selectDynamicMicroMesh(m_hybridDynamicBlasAvailable,adaptiveRequired,
        m_directSkinSliderFraction > 0.0f,forcedDirectFallback || errorFallback || qualityFallback);
}

void DxrRenderer::createDeviceObjects(HWND hwnd)
{
    (void)hwnd;
#if defined(_DEBUG)
    ComPtr<ID3D12Debug> debug;
    if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&debug)))) debug->EnableDebugLayer();
#endif

    UINT factoryFlags = 0;
#if defined(_DEBUG)
    factoryFlags |= DXGI_CREATE_FACTORY_DEBUG;
#endif
    throwIfFailed(CreateDXGIFactory2(factoryFlags, IID_PPV_ARGS(&m_factory)), "CreateDXGIFactory2");

    ComPtr<IDXGIAdapter1> adapter;
    for (UINT i = 0; m_factory->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&adapter)) != DXGI_ERROR_NOT_FOUND; ++i)
    {
        DXGI_ADAPTER_DESC1 desc = {};
        adapter->GetDesc1(&desc);
        if (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) continue;
        if (SUCCEEDED(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_12_1, IID_PPV_ARGS(&m_device)))) break;
    }
    if (!m_device) throw std::runtime_error("No hardware D3D12 device with feature level 12_1 was found.");

    D3D12_FEATURE_DATA_D3D12_OPTIONS5 options5 = {};
    throwIfFailed(m_device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS5, &options5, sizeof(options5)), "CheckFeatureSupport(D3D12_OPTIONS5)");
    if (options5.RaytracingTier < D3D12_RAYTRACING_TIER_1_0)
        throw std::runtime_error("The selected adapter does not expose DXR tier 1.0.");
}

void DxrRenderer::createCommandObjects()
{
    D3D12_COMMAND_QUEUE_DESC q = {};
    q.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    throwIfFailed(m_device->CreateCommandQueue(&q, IID_PPV_ARGS(&m_commandQueue)), "CreateCommandQueue");
    for (uint32_t i = 0; i < FrameCount; ++i)
        throwIfFailed(m_device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&m_commandAllocators[i])), "CreateCommandAllocator");
    throwIfFailed(m_device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, m_commandAllocators[0].Get(), nullptr, IID_PPV_ARGS(&m_commandList)), "CreateCommandList");
    throwIfFailed(m_commandList->Close(), "Close initial command list");
    throwIfFailed(m_device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&m_fence)), "CreateFence");
    m_fenceEvent = CreateEvent(nullptr, FALSE, FALSE, nullptr);
    if (!m_fenceEvent) throw std::runtime_error("CreateEvent failed.");
}

void DxrRenderer::createSwapChain(HWND hwnd)
{
    m_swapChain = sample_utilities::dxr::createSwapChain(m_factory.Get(), m_commandQueue.Get(), hwnd, FrameCount, m_config.width, m_config.height);
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void DxrRenderer::createDescriptorHeaps()
{
    D3D12_DESCRIPTOR_HEAP_DESC rtv = {};
    rtv.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
    rtv.NumDescriptors = FrameCount;
    throwIfFailed(m_device->CreateDescriptorHeap(&rtv, IID_PPV_ARGS(&m_rtvHeap)), "CreateDescriptorHeap(RTV)");
    m_rtvDescriptorSize = m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);

    D3D12_DESCRIPTOR_HEAP_DESC uav = {};
    uav.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
    // Descriptors 0/1 are the color and motion UAVs. The remaining range is a
    // linear normal-map SRV table beginning with a permanent flat-normal dummy
    // so the no-normal-map path has a valid descriptor table too.
    uav.NumDescriptors = 2u + m_normalTextureDescriptorCount;
    uav.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
    throwIfFailed(m_device->CreateDescriptorHeap(&uav, IID_PPV_ARGS(&m_uavHeap)), "CreateDescriptorHeap(UAV)");
    m_uavDescriptorSize = m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
}

void DxrRenderer::prepareNormalMapTextureBindings()
{
    const std::vector<GltfSkinning::Image>& images = m_scene.skinningAsset.images();
    const std::vector<GltfSkinning::Texture>& textures = m_scene.skinningAsset.textures();
    const std::vector<GltfSkinning::Material>& materials = m_scene.skinningAsset.materials();
    m_normalTextureDescriptorForImage.assign(images.size(), -1);
    m_normalTexturePaths.clear();

    std::unordered_map<std::string, uint32_t> descriptorByCanonicalPath;
    for (const GltfSkinning::Material& material : materials)
    {
        if (material.normalTexture < 0) continue;
        if (static_cast<std::size_t>(material.normalTexture) >= textures.size())
            throw std::runtime_error("Material normal texture index is outside the GLB texture table.");
        const GltfSkinning::Texture& texture =
            textures[static_cast<std::size_t>(material.normalTexture)];
        if (texture.source < 0 ||
            static_cast<std::size_t>(texture.source) >= images.size())
        {
            throw std::runtime_error("Material normal texture source is outside the GLB image table.");
        }
        const std::string& path = images[static_cast<std::size_t>(texture.source)].resolvedPath;
        if (path.empty())
            throw std::runtime_error("Material normal texture has no resolved external image path.");

        const auto inserted = descriptorByCanonicalPath.emplace(
            path,
            static_cast<uint32_t>(m_normalTexturePaths.size() + 1u));
        if (inserted.second) m_normalTexturePaths.push_back(path);
        m_normalTextureDescriptorForImage[static_cast<std::size_t>(texture.source)] =
            static_cast<int32_t>(inserted.first->second);
    }
    m_normalTextureDescriptorCount = static_cast<uint32_t>(
        std::max<std::size_t>(1u, m_normalTexturePaths.size() + 1u));
}

void DxrRenderer::createBackBufferRtvs()
{
    D3D12_CPU_DESCRIPTOR_HANDLE handle = m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    for (uint32_t i = 0; i < FrameCount; ++i)
    {
        throwIfFailed(m_swapChain->GetBuffer(i, IID_PPV_ARGS(&m_renderTargets[i])), "SwapChain GetBuffer");
        m_device->CreateRenderTargetView(m_renderTargets[i].Get(), nullptr, handle);
        handle.ptr += m_rtvDescriptorSize;
    }
}

void DxrRenderer::createOutputTexture()
{
    D3D12_RESOURCE_DESC tex = {};
    tex.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    tex.Width = m_config.width;
    tex.Height = m_config.height;
    tex.DepthOrArraySize = 1;
    tex.MipLevels = 1;
    tex.SampleDesc.Count = 1;
    tex.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
    tex.Flags = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;

    D3D12_HEAP_PROPERTIES hp = heapProps(D3D12_HEAP_TYPE_DEFAULT);

    tex.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    throwIfFailed(m_device->CreateCommittedResource(&hp, D3D12_HEAP_FLAG_NONE, &tex, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, nullptr, IID_PPV_ARGS(&m_outputTexture)), "Create color output texture");

    D3D12_UNORDERED_ACCESS_VIEW_DESC colorUav = {};
    colorUav.Format = tex.Format;
    colorUav.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    D3D12_CPU_DESCRIPTOR_HANDLE colorHandle = m_uavHeap->GetCPUDescriptorHandleForHeapStart();
    m_device->CreateUnorderedAccessView(m_outputTexture.Get(), nullptr, &colorUav, colorHandle);

    // TAA motion is a two-component normalized-UV offset:
    // projectedPreviousWorld - projectedCurrentWorld. A temporal pass samples history at
    // currentUv + motion. Misses and invalid projections write zero.
    tex.Format = DXGI_FORMAT_R32G32_FLOAT;
    throwIfFailed(m_device->CreateCommittedResource(&hp, D3D12_HEAP_FLAG_NONE, &tex, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, nullptr, IID_PPV_ARGS(&m_motionVectorTexture)), "Create TAA motion-vector texture");

    D3D12_UNORDERED_ACCESS_VIEW_DESC motionUav = {};
    motionUav.Format = tex.Format;
    motionUav.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    D3D12_CPU_DESCRIPTOR_HANDLE motionHandle = colorHandle;
    motionHandle.ptr += m_uavDescriptorSize;
    m_device->CreateUnorderedAccessView(m_motionVectorTexture.Get(), nullptr, &motionUav, motionHandle);
}

void DxrRenderer::resize(
    uint32_t width,
    uint32_t height,
    const StartupProgressCallback& startupProgress)
{
    if (width == 0 || height == 0) return;
    if (width == m_config.width && height == m_config.height) return;
    if (startupProgress)
    {
        reportStartupProgress(
            startupProgress,
            0.0f,
            "Waiting for GPU before applying the startup window size");
        waitForGpuDuringStartup(
            startupProgress,
            0.35f,
            "Waiting for GPU before applying the startup window size");
        reportStartupProgress(
            startupProgress,
            0.55f,
            "Recreating swap-chain resources for the startup window size");
    }
    else
    {
        waitForGpu();
    }
    for (auto& r : m_renderTargets) r.Reset();
    m_outputTexture.Reset();
    m_motionVectorTexture.Reset();
    m_config.width = width;
    m_config.height = height;
    m_cameraHistoryInitialized = false;
    throwIfFailed(m_swapChain->ResizeBuffers(FrameCount, width, height, DXGI_FORMAT_R8G8B8A8_UNORM, 0), "ResizeBuffers");
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
    createBackBufferRtvs();
    createOutputTexture();
    reportStartupProgress(
        startupProgress,
        1.0f,
        "Startup window-size resources ready");
}

DxrRenderer::GpuBuffer DxrRenderer::createBuffer(uint64_t size, D3D12_HEAP_TYPE heapType, D3D12_RESOURCE_STATES initialState, D3D12_RESOURCE_FLAGS flags)
{
    return sample_utilities::dxr::createBuffer<GpuBuffer>(m_device.Get(), size, heapType, initialState, flags);
}

DxrRenderer::GpuBuffer DxrRenderer::createUploadStagingBufferWithData(
    const void* data,
    uint64_t size)
{
    GpuBuffer b = createBuffer(size, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    if (size != 0u)
    {
        writeUploadBuffer(b, data, size, "Map upload staging buffer");
    }
    else
    {
        const uint8_t zero = 0u;
        writeUploadBuffer(b, &zero, sizeof(zero), "Map dummy upload staging buffer");
    }
    return b;
}

DxrRenderer::GpuBuffer DxrRenderer::createDefaultBufferWithDataRecorded(
    const void* data,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState,
    std::vector<GpuBuffer>& uploadStagingBuffers,
    D3D12_RESOURCE_FLAGS flags)
{
    GpuBuffer destination = createBuffer(
        size,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST,
        flags);
    uploadStagingBuffers.push_back(createUploadStagingBufferWithData(data, size));
    const GpuBuffer& staging = uploadStagingBuffers.back();
    m_commandList->CopyBufferRegion(
        destination.resource.Get(),
        0u,
        staging.resource.Get(),
        0u,
        destination.size);
    if (finalState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        const D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            destination.resource.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            finalState);
        m_commandList->ResourceBarrier(1u, &barrier);
    }
    return destination;
}

DxrRenderer::GpuBuffer DxrRenderer::createDefaultBufferWithDataImmediate(
    const void* data,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState,
    D3D12_RESOURCE_FLAGS flags)
{
    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for immediate DEFAULT upload");
    throwIfFailed(
        m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr),
        "Reset command list for immediate DEFAULT upload");
    std::vector<GpuBuffer> staging;
    staging.reserve(1u);
    GpuBuffer destination = createDefaultBufferWithDataRecorded(
        data, size, finalState, staging, flags);
    throwIfFailed(m_commandList->Close(), "Close immediate DEFAULT upload command list");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1u, lists);
    waitForGpu();
    return destination;
}

void DxrRenderer::writeUploadBuffer(
    GpuBuffer& uploadBuffer,
    const void* data,
    uint64_t size,
    const char* context)
{
    if (!uploadBuffer.resource || uploadBuffer.heapType != D3D12_HEAP_TYPE_UPLOAD)
        throw std::runtime_error(std::string(context) + ": destination is not an UPLOAD buffer.");
    if (size > uploadBuffer.size)
        throw std::runtime_error(std::string(context) + ": write exceeds the upload buffer.");
    if (size != 0u && data == nullptr)
        throw std::runtime_error(std::string(context) + ": non-empty upload has null source data.");

    void* destination = nullptr;
    const D3D12_RANGE noRead = { 0u, 0u };
    throwIfFailed(uploadBuffer.resource->Map(0u, &noRead, &destination), context);
    if (size != 0u)
        std::memcpy(destination, data, static_cast<std::size_t>(size));
    const D3D12_RANGE written = { 0u, static_cast<SIZE_T>(size) };
    uploadBuffer.resource->Unmap(0u, &written);
}

void DxrRenderer::recordUploadToDefault(
    GpuBuffer& destination,
    D3D12_RESOURCE_STATES& destinationState,
    const GpuBuffer& uploadBuffer,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState)
{
    if (!destination.resource || destination.heapType != D3D12_HEAP_TYPE_DEFAULT)
        throw std::runtime_error("Per-frame upload destination is not a DEFAULT buffer.");
    if (!uploadBuffer.resource || uploadBuffer.heapType != D3D12_HEAP_TYPE_UPLOAD)
        throw std::runtime_error("Per-frame upload source is not UPLOAD staging.");
    if (size > destination.size || size > uploadBuffer.size)
        throw std::runtime_error("Per-frame upload exceeds its source or destination buffer.");

    if (destinationState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        const D3D12_RESOURCE_BARRIER toCopy = transitionBarrier(
            destination.resource.Get(),
            destinationState,
            D3D12_RESOURCE_STATE_COPY_DEST);
        m_commandList->ResourceBarrier(1u, &toCopy);
    }
    m_commandList->CopyBufferRegion(
        destination.resource.Get(),
        0u,
        uploadBuffer.resource.Get(),
        0u,
        size);
    if (finalState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        const D3D12_RESOURCE_BARRIER toFinal = transitionBarrier(
            destination.resource.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            finalState);
        m_commandList->ResourceBarrier(1u, &toFinal);
    }
    destinationState = finalState;
}

void DxrRenderer::validateGpuLocalResourcePolicy() const
{
    uint64_t defaultHeapBytes = 0u;
    uint64_t uploadStagingBytes = 0u;
    size_t defaultBufferCount = 0u;
    size_t uploadStagingCount = 0u;
    size_t defaultTextureCount = 0u;

    const auto actualHeapType = [](const char* name, ID3D12Resource* resource)
    {
        if (!resource)
            throw std::runtime_error(std::string("GPU-local resource audit: missing ") + name + ".");
        D3D12_HEAP_PROPERTIES properties = {};
        D3D12_HEAP_FLAGS flags = D3D12_HEAP_FLAG_NONE;
        throwIfFailed(resource->GetHeapProperties(&properties, &flags), name);
        return properties.Type;
    };
    const auto requireDefault = [
        &actualHeapType,
        &defaultHeapBytes,
        &defaultBufferCount](const char* name, const GpuBuffer& buffer)
    {
        if (!buffer.resource)
            throw std::runtime_error(std::string("GPU-local resource audit: missing ") + name + ".");
        if (buffer.heapType != D3D12_HEAP_TYPE_DEFAULT ||
            actualHeapType(name, buffer.resource.Get()) != D3D12_HEAP_TYPE_DEFAULT)
        {
            throw std::runtime_error(
                std::string("GPU-local resource policy violation: ") + name +
                " is renderer-visible but is not in a DEFAULT heap.");
        }
        defaultHeapBytes += buffer.size;
        ++defaultBufferCount;
    };
    const auto requireOptionalDefault = [&requireDefault](
        const char* name,
        const GpuBuffer& buffer)
    {
        if (buffer.resource) requireDefault(name, buffer);
    };
    const auto requireUpload = [
        &actualHeapType,
        &uploadStagingBytes,
        &uploadStagingCount](const char* name, const GpuBuffer& buffer)
    {
        if (!buffer.resource)
            throw std::runtime_error(std::string("GPU-local resource audit: missing ") + name + ".");
        if (buffer.heapType != D3D12_HEAP_TYPE_UPLOAD ||
            actualHeapType(name, buffer.resource.Get()) != D3D12_HEAP_TYPE_UPLOAD)
        {
            throw std::runtime_error(
                std::string("Upload-staging policy violation: ") + name +
                " is not in an UPLOAD heap.");
        }
        uploadStagingBytes += buffer.size;
        ++uploadStagingCount;
    };
    const auto requireDefaultTexture = [
        &actualHeapType,
        &defaultTextureCount](const char* name, ID3D12Resource* resource)
    {
        if (actualHeapType(name, resource) != D3D12_HEAP_TYPE_DEFAULT)
        {
            throw std::runtime_error(
                std::string("GPU-local texture policy violation: ") + name +
                " is not in a DEFAULT heap.");
        }
        ++defaultTextureCount;
    };

    requireDefault("shader table", m_shaderTable);
    requireDefault("camera constants", m_cameraBuffer);
    requireDefault("TLAS result", m_tlasResult);
    requireDefault("TLAS scratch", m_tlasScratch);
    requireDefault("current bone matrices", m_gpuBoneMatrices);
    requireDefault("tet metadata", m_gpuTets);

    for (const Blas& blas : m_blases)
    {
        requireDefault("static mini-mesh BLAS", blas.result);
        requireOptionalDefault("dynamic-BLAS index topology", blas.indexBuffer);
        requireOptionalDefault("retained static BLAS vertex input", blas.vertexBuffer);
    }
    for (const DynamicBlas& blas : m_dynamicBlases)
    {
        requireOptionalDefault("dynamic mini-mesh BLAS", blas.result);
        requireOptionalDefault("dynamic mini-mesh BLAS scratch", blas.scratch);
    }

    requireDefault("micro-mesh ranges", m_gpuMicroMeshRanges);
    requireDefault("micro-mesh indices", m_gpuMicroMeshIndices);
    requireDefault("micro-mesh normals", m_gpuMicroMeshNormals);
    requireDefault("micro-mesh colors", m_gpuMicroMeshColors);
    requireDefault("micro-mesh texcoords", m_gpuMicroMeshTexcoords);
    requireDefault("micro-mesh tangents", m_gpuMicroMeshTangents);
    requireDefault("micro reference-local positions", m_gpuMicroReferenceLocalVertices);
    requireDefault("material table", m_gpuMaterials);
    requireDefault("micro influence ranges", m_gpuMicroMeshInfluenceRanges);
    requireDefault("micro influences", m_gpuMicroMeshInfluences);
    requireDefault("micro bind-world positions", m_gpuMicroBindWorldVertices);
    requireDefault("micro tet/face masks", m_gpuMicroVertexTetAndFaceMask);
    requireDefault("tet face neighbors", m_gpuTetFaceNeighbors);
    requireDefault("current direct micro vertices", m_gpuMicroSkinnedVertices);
    requireDefault("previous direct micro vertices", m_gpuPrevMicroSkinnedVertices);
    requireDefault("direct micro normals", m_gpuMicroSkinnedNormals);
    requireDefault("direct micro tangents", m_gpuMicroSkinnedTangents);
    requireDefault("tet reconstruction errors", m_gpuTetReconstructionErrors);
    requireDefault("tet quality candidates", m_gpuTetQualityCandidates);
    requireDefault("tet render modes", m_gpuTetRenderModes);

    if (m_scene.hasSkeletalPlayback())
    {
        requireDefault("animation constants", m_gpuAnimationConstants);
        requireDefault("previous bone matrices", m_gpuPrevBoneMatrices);
        requireDefault("rest cage vertices", m_gpuRestVertices);
        requireDefault("cage influence ranges", m_gpuInfluenceRanges);
        requireDefault("cage influences", m_gpuInfluences);
        requireDefault("BLAS address metadata", m_gpuInstanceInfos);
        requireDefault("current skinned cage", m_gpuSkinnedVertices);
        requireDefault("previous skinned cage", m_gpuPrevSkinnedVertices);
        requireDefault("GPU TLAS instance descriptors", m_gpuInstanceDescs);
        for (const GpuBuffer& staging : m_gpuAnimationConstantsUpload)
            requireUpload("animation-constant staging", staging);
        for (const GpuBuffer& staging : m_gpuBoneMatricesUpload)
            requireUpload("current-bone staging", staging);
        for (const GpuBuffer& staging : m_gpuPrevBoneMatricesUpload)
            requireUpload("previous-bone staging", staging);
    }
    else
    {
        requireDefault("current CPU-authored cage", m_gpuSkinnedVertices);
        requireDefault("previous CPU-authored cage", m_gpuPrevSkinnedVertices);
        requireDefault("CPU-authored TLAS instance descriptors", m_cpuInstanceDescs);
        for (const GpuBuffer& staging : m_cpuSkinnedVerticesUpload)
            requireUpload("current CPU-cage staging", staging);
        for (const GpuBuffer& staging : m_cpuPrevSkinnedVerticesUpload)
            requireUpload("previous CPU-cage staging", staging);
        for (const GpuBuffer& staging : m_cpuInstanceDescUpload)
            requireUpload("CPU instance-descriptor staging", staging);
    }

    for (const GpuBuffer& staging : m_cameraUpload)
        requireUpload("camera staging", staging);
    for (const GpuBuffer& staging : m_gpuTetQualityCandidatesUpload)
        requireUpload("tet-quality staging", staging);

    requireDefaultTexture("raytracing output", m_outputTexture.Get());
    requireDefaultTexture("motion-vector output", m_motionVectorTexture.Get());
    for (const ComPtr<ID3D12Resource>& texture : m_normalMapTextures)
        requireDefaultTexture("normal-map texture", texture.Get());

    std::cout
        << "GPU-local resource audit: DEFAULT buffers=" << defaultBufferCount
        << " (" << defaultHeapBytes << " bytes), DEFAULT textures="
        << defaultTextureCount << ", persistent UPLOAD staging="
        << uploadStagingCount << " (" << uploadStagingBytes
        << " bytes). No renderer-visible buffer remains in an UPLOAD heap.\n";
}

void DxrRenderer::recordNormalMapTextureUploads(
    std::vector<GpuBuffer>& uploadBuffers,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Decoding normal maps and building mip chains");
    m_normalMapTextures.clear();
    m_normalMapTextures.resize(m_normalTextureDescriptorCount);

    for (uint32_t descriptorIndex = 0u;
         descriptorIndex < m_normalTextureDescriptorCount;
         ++descriptorIndex)
    {
        const float textureFraction = m_normalTextureDescriptorCount == 0u
            ? 1.0f
            : static_cast<float>(descriptorIndex) /
                static_cast<float>(m_normalTextureDescriptorCount);
        reportStartupProgress(
            progress,
            textureFraction,
            "Decoding normal maps and building mip chains");
        const CpuNormalImage cpuImage = descriptorIndex == 0u
            ? flatNormalImage()
            : decodeLinearPngNormalMap(
                  m_normalTexturePaths[static_cast<std::size_t>(descriptorIndex - 1u)]);
        if (cpuImage.mips.empty() ||
            cpuImage.mips.size() > std::numeric_limits<UINT16>::max())
        {
            throw std::runtime_error("Normal-map mip chain has an unsupported number of levels.");
        }

        D3D12_RESOURCE_DESC textureDesc = {};
        textureDesc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        textureDesc.Width = cpuImage.mips[0].width;
        textureDesc.Height = cpuImage.mips[0].height;
        textureDesc.DepthOrArraySize = 1u;
        textureDesc.MipLevels = static_cast<UINT16>(cpuImage.mips.size());
        textureDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        textureDesc.SampleDesc.Count = 1u;
        textureDesc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;

        const D3D12_HEAP_PROPERTIES defaultHeap = heapProps(D3D12_HEAP_TYPE_DEFAULT);
        ComPtr<ID3D12Resource> texture;
        throwIfFailed(
            m_device->CreateCommittedResource(
                &defaultHeap,
                D3D12_HEAP_FLAG_NONE,
                &textureDesc,
                D3D12_RESOURCE_STATE_COPY_DEST,
                nullptr,
                IID_PPV_ARGS(&texture)),
            "Create linear normal-map texture");

        const UINT mipCount = static_cast<UINT>(cpuImage.mips.size());
        std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> footprints(mipCount);
        std::vector<UINT> rowCounts(mipCount);
        std::vector<UINT64> rowSizes(mipCount);
        UINT64 uploadBytes = 0u;
        m_device->GetCopyableFootprints(
            &textureDesc,
            0u,
            mipCount,
            0u,
            footprints.data(),
            rowCounts.data(),
            rowSizes.data(),
            &uploadBytes);
        if (uploadBytes == 0u)
            throw std::runtime_error("D3D12 returned a zero-sized normal-map upload footprint.");

        uploadBuffers.push_back(createBuffer(
            uploadBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ));
        GpuBuffer& upload = uploadBuffers.back();
        void* mappedBytes = nullptr;
        throwIfFailed(
            upload.resource->Map(0u, nullptr, &mappedBytes),
            "Map normal-map upload buffer");
        std::uint8_t* mapped = static_cast<std::uint8_t*>(mappedBytes);
        for (UINT mip = 0u; mip < mipCount; ++mip)
        {
            const CpuNormalMip& source = cpuImage.mips[mip];
            const std::size_t sourceRowBytes =
                static_cast<std::size_t>(source.width) * 4u;
            if (rowCounts[mip] != source.height || rowSizes[mip] < sourceRowBytes)
                throw std::runtime_error("Unexpected D3D12 normal-map upload footprint.");
            std::uint8_t* destination = mapped + footprints[mip].Offset;
            for (UINT row = 0u; row < rowCounts[mip]; ++row)
            {
                std::memcpy(
                    destination +
                        static_cast<std::size_t>(row) * footprints[mip].Footprint.RowPitch,
                    source.rgba.data() +
                        static_cast<std::size_t>(row) * sourceRowBytes,
                    sourceRowBytes);
            }
        }
        upload.resource->Unmap(0u, nullptr);

        for (UINT mip = 0u; mip < mipCount; ++mip)
        {
            D3D12_TEXTURE_COPY_LOCATION destination = {};
            destination.pResource = texture.Get();
            destination.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
            destination.SubresourceIndex = mip;
            D3D12_TEXTURE_COPY_LOCATION source = {};
            source.pResource = upload.resource.Get();
            source.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
            source.PlacedFootprint = footprints[mip];
            m_commandList->CopyTextureRegion(
                &destination, 0u, 0u, 0u, &source, nullptr);
        }

        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            texture.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        m_commandList->ResourceBarrier(1u, &barrier);

        D3D12_SHADER_RESOURCE_VIEW_DESC srv = {};
        srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srv.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srv.Texture2D.MostDetailedMip = 0u;
        srv.Texture2D.MipLevels = mipCount;
        srv.Texture2D.ResourceMinLODClamp = 0.0f;
        D3D12_CPU_DESCRIPTOR_HANDLE handle =
            m_uavHeap->GetCPUDescriptorHandleForHeapStart();
        handle.ptr += static_cast<SIZE_T>(2u + descriptorIndex) *
            m_uavDescriptorSize;
        m_device->CreateShaderResourceView(texture.Get(), &srv, handle);
        m_normalMapTextures[descriptorIndex] = std::move(texture);
    }
    reportStartupProgress(progress, 1.0f, "Normal-map GPU uploads recorded");
}

void DxrRenderer::createCameraBuffer()
{
    const uint64_t byteCount = alignTo(
        sizeof(CameraConstants),
        D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
    m_cameraBuffer = createBuffer(
        byteCount,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_cameraBufferState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (GpuBuffer& staging : m_cameraUpload)
    {
        staging = createBuffer(
            byteCount,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }
}

std::wstring DxrRenderer::findShaderPath() const
{
    const std::wstring configured = widen(m_config.shaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error("Cannot find HLSL shader file: " + m_config.shaderFile);
}

std::wstring DxrRenderer::findTetUpdateShaderPath() const
{
    const std::wstring configured = widen(m_config.tetUpdateShaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error("Cannot find HLSL compute shader file: " + m_config.tetUpdateShaderFile);
}

void DxrRenderer::createRaytracingPipeline(
    const StartupProgressCallback& progress)
{
    reportStartupProgress(
        progress,
        0.0f,
        "Compiling DXR ray-generation, hit, miss, and shadow shaders");
    ComPtr<IDxcBlob> dxil = compileDxrLibrary(findShaderPath());
    reportStartupProgress(progress, 0.55f, "Creating DXR global root signature");

    D3D12_DESCRIPTOR_RANGE uavRange = {};
    uavRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
    uavRange.NumDescriptors = 2;
    uavRange.BaseShaderRegister = 0;
    uavRange.RegisterSpace = 0;
    uavRange.OffsetInDescriptorsFromTableStart = D3D12_DESCRIPTOR_RANGE_OFFSET_APPEND;

    D3D12_DESCRIPTOR_RANGE normalTextureRange = {};
    normalTextureRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    // HLSL declares an unbounded Texture2D array. This is the final range in
    // its table, so UINT_MAX is the matching D3D12 unbounded-range contract;
    // the shader-visible heap itself contains exactly the uploaded descriptors.
    normalTextureRange.NumDescriptors = UINT_MAX;
    normalTextureRange.BaseShaderRegister = 0u;
    normalTextureRange.RegisterSpace = 2u;
    normalTextureRange.OffsetInDescriptorsFromTableStart =
        D3D12_DESCRIPTOR_RANGE_OFFSET_APPEND;

    // Global DXR root signature.  The closest-hit shader needs more than the
    // TLAS and camera now: it fetches the hit mini-mesh triangle's normals and
    // clipped skinning weights, then skins the normal with the current bone
    // matrices. It also reads tet topology plus current/previous cage vertices
    // for affine-path motion reconstruction. Fragment COLOR_0 modulation and
    // the GLB material/normal-map streams occupy t14..t20. All buffers are root
    // SRVs; the linear normal textures use a separate t0/space2 table.
    D3D12_ROOT_PARAMETER params[23] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;      // t0: TLAS
    params[0].Descriptor.ShaderRegister = 0;
    params[0].Descriptor.RegisterSpace = 0;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE; // u0/u1: color and TAA-motion UAVs
    params[1].DescriptorTable.NumDescriptorRanges = 1;
    params[1].DescriptorTable.pDescriptorRanges = &uavRange;
    params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;      // b0: camera
    params[2].Descriptor.ShaderRegister = 0;
    params[2].Descriptor.RegisterSpace = 0;
    params[2].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    // t1..t6 hold mini-mesh shading/skinning input. Register t7 is unused;
    // t8..t13 hold render modes, previous dynamic geometry, tet data, and
    // current/previous cage poses used by motion reconstruction.
    for (int i = 3; i <= 8; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        params[i].Descriptor.ShaderRegister = static_cast<UINT>(i - 2); // t1..t6
        params[i].Descriptor.RegisterSpace = 0;
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    for (int i = 9; i <= 14; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        params[i].Descriptor.ShaderRegister = static_cast<UINT>(i - 1); // t8..t13
        params[i].Descriptor.RegisterSpace = 0;
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    for (int i = 15; i <= 20; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        params[i].Descriptor.ShaderRegister = static_cast<UINT>(i - 1); // t14..t19
        params[i].Descriptor.RegisterSpace = 0;
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    params[21].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    params[21].DescriptorTable.NumDescriptorRanges = 1u;
    params[21].DescriptorTable.pDescriptorRanges = &normalTextureRange;
    params[21].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    params[22].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[22].Descriptor.ShaderRegister = 20u; // current dynamic tangent frame
    params[22].Descriptor.RegisterSpace = 0u;
    params[22].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    D3D12_STATIC_SAMPLER_DESC normalSampler = {};
    normalSampler.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
    normalSampler.AddressU = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.AddressV = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.MipLODBias = 0.0f;
    normalSampler.MaxAnisotropy = 1u;
    normalSampler.ComparisonFunc = D3D12_COMPARISON_FUNC_ALWAYS;
    normalSampler.BorderColor = D3D12_STATIC_BORDER_COLOR_OPAQUE_BLACK;
    normalSampler.MinLOD = 0.0f;
    normalSampler.MaxLOD = D3D12_FLOAT32_MAX;
    normalSampler.ShaderRegister = 0u;
    normalSampler.RegisterSpace = 2u;
    normalSampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    D3D12_ROOT_SIGNATURE_DESC rs = {};
    rs.NumParameters = _countof(params);
    rs.pParameters = params;
    rs.NumStaticSamplers = 1u;
    rs.pStaticSamplers = &normalSampler;
    rs.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> sig;
    ComPtr<ID3DBlob> err;
    HRESULT hr = D3D12SerializeRootSignature(&rs, D3D_ROOT_SIGNATURE_VERSION_1, &sig, &err);
    if (FAILED(hr))
    {
        if (err) OutputDebugStringA(static_cast<const char*>(err->GetBufferPointer()));
        throwIfFailed(hr, "D3D12SerializeRootSignature");
    }
    throwIfFailed(m_device->CreateRootSignature(0, sig->GetBufferPointer(), sig->GetBufferSize(), IID_PPV_ARGS(&m_globalRootSignature)), "CreateRootSignature");
    reportStartupProgress(progress, 0.75f, "Creating DXR state object and hit group");

    const wchar_t* raygen = L"RayGen";
    const wchar_t* miss = L"Miss";
    const wchar_t* shadowMiss = L"ShadowMiss";
    const wchar_t* closestHit = L"ClosestHit";
    const wchar_t* anyHit = L"MaterialAnyHit";
    const wchar_t* hitGroup = L"HitGroup";

    D3D12_EXPORT_DESC exports[5] = {};
    exports[0].Name = raygen;
    exports[1].Name = miss;
    exports[2].Name = shadowMiss;
    exports[3].Name = closestHit;
    exports[4].Name = anyHit;

    D3D12_DXIL_LIBRARY_DESC lib = {};
    lib.DXILLibrary.pShaderBytecode = dxil->GetBufferPointer();
    lib.DXILLibrary.BytecodeLength = dxil->GetBufferSize();
    lib.NumExports = _countof(exports);
    lib.pExports = exports;

    D3D12_HIT_GROUP_DESC hg = {};
    hg.HitGroupExport = hitGroup;
    hg.Type = D3D12_HIT_GROUP_TYPE_TRIANGLES;
    hg.ClosestHitShaderImport = closestHit;
    hg.AnyHitShaderImport = anyHit;

    D3D12_RAYTRACING_SHADER_CONFIG shaderConfig = {};
    shaderConfig.MaxPayloadSizeInBytes = 32;
    shaderConfig.MaxAttributeSizeInBytes = 8;

    D3D12_GLOBAL_ROOT_SIGNATURE globalRoot = {};
    globalRoot.pGlobalRootSignature = m_globalRootSignature.Get();

    D3D12_RAYTRACING_PIPELINE_CONFIG pipelineConfig = {};
    pipelineConfig.MaxTraceRecursionDepth = 2;

    D3D12_STATE_SUBOBJECT subobjects[5] = {};
    subobjects[0].Type = D3D12_STATE_SUBOBJECT_TYPE_DXIL_LIBRARY;
    subobjects[0].pDesc = &lib;
    subobjects[1].Type = D3D12_STATE_SUBOBJECT_TYPE_HIT_GROUP;
    subobjects[1].pDesc = &hg;
    subobjects[2].Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_SHADER_CONFIG;
    subobjects[2].pDesc = &shaderConfig;
    subobjects[3].Type = D3D12_STATE_SUBOBJECT_TYPE_GLOBAL_ROOT_SIGNATURE;
    subobjects[3].pDesc = &globalRoot;
    subobjects[4].Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_PIPELINE_CONFIG;
    subobjects[4].pDesc = &pipelineConfig;

    D3D12_STATE_OBJECT_DESC stateDesc = {};
    stateDesc.Type = D3D12_STATE_OBJECT_TYPE_RAYTRACING_PIPELINE;
    stateDesc.NumSubobjects = _countof(subobjects);
    stateDesc.pSubobjects = subobjects;
    throwIfFailed(m_device->CreateStateObject(&stateDesc, IID_PPV_ARGS(&m_rtStateObject)), "CreateStateObject(DXR pipeline)");
    throwIfFailed(m_rtStateObject.As(&m_rtStateProperties), "Query ID3D12StateObjectProperties");
    reportStartupProgress(progress, 1.0f, "DXR shader pipeline ready");
}

void DxrRenderer::createGpuCageUpdatePipeline(
    const StartupProgressCallback& progress)
{
    const std::wstring shaderPath = findTetUpdateShaderPath();
    reportStartupProgress(progress, 0.0f, "Compiling GPU cage-skinning compute shader");
    ComPtr<IDxcBlob> skinDxil = compileComputeShader(shaderPath, L"SkinCageCS");
    reportStartupProgress(progress, 0.24f, "Compiling GPU fragment-skinning compute shader");
    ComPtr<IDxcBlob> microDxil = compileComputeShader(shaderPath, L"SkinMicroMeshesCS");
    reportStartupProgress(progress, 0.48f, "Compiling GPU TLAS-instance compute shader");
    ComPtr<IDxcBlob> instanceDxil = compileComputeShader(shaderPath, L"BuildInstanceDescsCS");
    reportStartupProgress(progress, 0.68f, "Creating GPU animation root signature");

    D3D12_ROOT_PARAMETER params[26] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
    params[0].Descriptor.ShaderRegister = 0;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    for (int i = 1; i <= 15; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        params[i].Descriptor.ShaderRegister = static_cast<UINT>(i - 1); // t0..t14
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    // u0..u2 are the current cage, TLAS instance descriptions, and previous
    // cage. Register u3 is intentionally unused. u4..u7 carry dynamic
    // mini-mesh state and per-tet render modes.
    for (int i = 16; i <= 18; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
        params[i].Descriptor.ShaderRegister = static_cast<UINT>(i - 16); // u0..u2
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    for (int i = 19; i <= 22; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
        params[i].Descriptor.ShaderRegister = static_cast<UINT>(i - 15); // u4..u7
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    // Append the normal-map frame resources without disturbing the established
    // root indices above: t15 is the rest float4 tangent stream and u8 is the
    // current-pose float4 tangent stream written beside dynamic BLAS vertices.
    params[23].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[23].Descriptor.ShaderRegister = 15u;
    params[23].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    params[24].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
    params[24].Descriptor.ShaderRegister = 8u;
    params[24].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    // t16 is the affine-reference-local fragment stream used when a
    // directly skinned border vertex must snap to an affine neighbor.
    params[25].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[25].Descriptor.ShaderRegister = 16u;
    params[25].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    D3D12_ROOT_SIGNATURE_DESC rs = {};
    rs.NumParameters = _countof(params);
    rs.pParameters = params;
    rs.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> sig;
    ComPtr<ID3DBlob> err;
    HRESULT hr = D3D12SerializeRootSignature(&rs, D3D_ROOT_SIGNATURE_VERSION_1, &sig, &err);
    if (FAILED(hr))
    {
        if (err) OutputDebugStringA(static_cast<const char*>(err->GetBufferPointer()));
        throwIfFailed(hr, "D3D12SerializeRootSignature(tet update)");
    }
    throwIfFailed(m_device->CreateRootSignature(0, sig->GetBufferPointer(), sig->GetBufferSize(), IID_PPV_ARGS(&m_tetUpdateRootSignature)), "CreateRootSignature(tet update)");
    reportStartupProgress(progress, 0.82f, "Creating GPU animation pipeline states");

    D3D12_COMPUTE_PIPELINE_STATE_DESC pso = {};
    pso.pRootSignature = m_tetUpdateRootSignature.Get();
    pso.CS.pShaderBytecode = skinDxil->GetBufferPointer();
    pso.CS.BytecodeLength = skinDxil->GetBufferSize();
    throwIfFailed(m_device->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_skinCagePso)), "CreateComputePipelineState(SkinCageCS)");

    pso.CS.pShaderBytecode = microDxil->GetBufferPointer();
    pso.CS.BytecodeLength = microDxil->GetBufferSize();
    throwIfFailed(m_device->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_skinMicroMeshesPso)), "CreateComputePipelineState(SkinMicroMeshesCS)");

    pso.CS.pShaderBytecode = instanceDxil->GetBufferPointer();
    pso.CS.BytecodeLength = instanceDxil->GetBufferSize();
    throwIfFailed(m_device->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_buildInstancesPso)), "CreateComputePipelineState(BuildInstanceDescsCS)");
    reportStartupProgress(progress, 1.0f, "GPU animation shader pipeline ready");
}

void DxrRenderer::createGpuCageUpdateResources(
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Flattening optimized cage bone assignments for the GPU");
    if (!m_scene.hasSkeletalPlayback())
        return;
    if (m_blases.empty())
        throw std::runtime_error("Cannot create GPU cage-update resources before BLASes exist.");

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset command allocator for GPU animation uploads");
    throwIfFailed(
        m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr),
        "Reset command list for GPU animation uploads");
    std::vector<GpuBuffer> uploadStagingBuffers;

    m_gpuBoneCount = static_cast<uint32_t>(std::max<std::size_t>(1, m_scene.skinningAsset.boneCount()));
    const bool useDqs = tet_cage_sample::usesDualQuaternion(m_scene.skinningModel);
    if (useDqs &&
        m_scene.cageVertexDqReferenceBones.size() !=
            m_scene.restVertices.size())
    {
        throw std::runtime_error(
            "DQS cage reference-bone count does not match the cage vertex count.");
    }

    std::vector<GpuInfluenceRange> ranges(m_scene.restVertices.size());
    std::vector<GpuInfluenceItem> items;
    for (std::size_t vi = 0; vi < m_scene.restVertices.size(); ++vi)
    {
        if ((vi & 255u) == 0u)
        {
            const float fraction = m_scene.restVertices.empty()
                ? 1.0f
                : static_cast<float>(vi) /
                    static_cast<float>(m_scene.restVertices.size());
            reportStartupProgress(
                progress,
                0.02f + 0.28f * fraction,
                "Flattening optimized cage bone assignments for the GPU");
        }
        ranges[vi].offset = static_cast<uint32_t>(items.size());
        const std::vector<GltfSkinning::Influence>& src = m_scene.cageVertexInfluences[vi];
        float bestWeight = -1.0f;
        std::uint32_t dominantBone = 0u;
        for (const GltfSkinning::Influence& inf : src)
        {
            if (inf.weight <= 0.0f || inf.boneID < 0 || inf.boneID >= static_cast<int>(m_gpuBoneCount))
                continue;
            GpuInfluenceItem gi;
            gi.boneID = static_cast<uint32_t>(inf.boneID);
            gi.weight = inf.weight;
            items.push_back(gi);
            if (inf.weight > bestWeight ||
                (inf.weight == bestWeight && gi.boneID < dominantBone))
            {
                bestWeight = inf.weight;
                dominantBone = gi.boneID;
            }
        }
        // Adaptive explicit zero rows represent static surface, not bone 0.
        if (items.size() == ranges[vi].offset && !m_scene.hasAdaptiveQuality)
        {
            GpuInfluenceItem gi;
            gi.boneID = 0;
            gi.weight = 1.0f;
            items.push_back(gi);
        }
        ranges[vi].count = static_cast<uint32_t>(items.size() - ranges[vi].offset);
        ranges[vi].referenceBone = useDqs
            ? m_scene.cageVertexDqReferenceBones[vi] : dominantBone;
        if (ranges[vi].referenceBone >= m_gpuBoneCount)
            throw std::runtime_error(
                "Cage DQS reference bone is outside the GPU bone buffer.");
    }

    // Keep the GPU buffer nonempty without changing any static row's count.
    if (items.empty()) items.push_back(GpuInfluenceItem{});
    reportStartupProgress(progress, 0.34f, "Uploading tetrahedron rest transforms and BLAS addresses");
    createTetDataBufferRecorded(uploadStagingBuffers);

    std::vector<GpuInstanceInfo> infos(m_blases.size());
    for (std::size_t i = 0; i < m_blases.size(); ++i)
    {
        if ((i & 63u) == 0u)
        {
            const float fraction = m_blases.empty()
                ? 1.0f
                : static_cast<float>(i) /
                    static_cast<float>(m_blases.size());
            reportStartupProgress(
                progress,
                0.40f + 0.20f * fraction,
                "Preparing static and updateable BLAS addresses");
        }
        const uint64_t address = m_blases[i].result.resource->GetGPUVirtualAddress();
        infos[i].tetIndex = m_blasTetIndices[i];
        infos[i].blasAddressLow = static_cast<uint32_t>(address & 0xffffffffull);
        infos[i].blasAddressHigh = static_cast<uint32_t>(address >> 32);
        const uint64_t dynamicAddress = (i < m_dynamicBlases.size() && m_dynamicBlases[i].result.resource) ? m_dynamicBlases[i].result.resource->GetGPUVirtualAddress() : address;
        infos[i].dynamicBlasAddressLow = static_cast<uint32_t>(dynamicAddress & 0xffffffffull);
        infos[i].dynamicBlasAddressHigh = static_cast<uint32_t>(dynamicAddress >> 32);
    }

    reportStartupProgress(progress, 0.64f, "Creating GPU bone, cage, and TLAS-instance buffers");
    const uint64_t constSize = alignTo(sizeof(GpuAnimationConstants), D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
    const uint64_t boneBytes =
        sizeof(GpuBoneMatrix) * static_cast<uint64_t>(m_gpuBoneCount);
    m_gpuAnimationConstants = createBuffer(
        constSize, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuAnimationConstantsState = D3D12_RESOURCE_STATE_COPY_DEST;
    m_gpuBoneMatrices = createBuffer(
        boneBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    m_gpuPrevBoneMatrices = createBuffer(
        boneBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuPrevBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (uint32_t frame = 0u; frame < FrameCount; ++frame)
    {
        m_gpuAnimationConstantsUpload[frame] = createBuffer(
            constSize, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
        m_gpuBoneMatricesUpload[frame] = createBuffer(
            boneBytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
        m_gpuPrevBoneMatricesUpload[frame] = createBuffer(
            boneBytes, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    }

    m_gpuRestVertices = createDefaultBufferWithDataRecorded(
        m_scene.restVertices.data(),
        sizeof(Vec3) * m_scene.restVertices.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuInfluenceRanges = createDefaultBufferWithDataRecorded(
        ranges.data(),
        sizeof(GpuInfluenceRange) * ranges.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuInfluences = createDefaultBufferWithDataRecorded(
        items.data(),
        sizeof(GpuInfluenceItem) * items.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuInstanceInfos = createDefaultBufferWithDataRecorded(
        infos.data(),
        sizeof(GpuInstanceInfo) * infos.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);

    m_gpuSkinnedVertices = createBuffer(sizeof(Vec3) * m_scene.restVertices.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuPrevSkinnedVertices = createBuffer(sizeof(Vec3) * m_scene.restVertices.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    m_gpuPrevSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    m_gpuInstanceDescs = createBuffer(sizeof(D3D12_RAYTRACING_INSTANCE_DESC) * m_blases.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuInstanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    throwIfFailed(m_commandList->Close(), "Close GPU animation upload command list");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1u, lists);
    waitForGpuDuringStartup(
        progress,
        0.98f,
        "Waiting for GPU animation resource uploads");
    uploadStagingBuffers.clear();
    reportStartupProgress(progress, 1.0f, "GPU skeletal-animation resources ready");
}

void DxrRenderer::uploadBoneMatricesForCurrentFrame(float playbackTime, float previousPlaybackTime)
{
    if (!m_scene.hasSkeletalPlayback())
        return;

    const std::vector<GltfSkinning::SkinningAsset::Mat4> currentCpuBones =
        m_scene.skinningAsset.sampleBoneMatrices(playbackTime);
    const std::vector<GltfSkinning::SkinningAsset::Mat4> previousCpuBones =
        m_scene.skinningAsset.sampleBoneMatrices(previousPlaybackTime);

    updateCpuTetQualityCandidates(currentCpuBones, previousCpuBones);

    auto convertBones = [&](const std::vector<GltfSkinning::SkinningAsset::Mat4>& cpuBones)
    {
        std::vector<GpuBoneMatrix> gpuBones(m_gpuBoneCount);
        for (uint32_t boneIndex = 0; boneIndex < m_gpuBoneCount; ++boneIndex)
        {
            GltfSkinning::SkinningAsset::Mat4 matrix = {};
            if (boneIndex < cpuBones.size())
                matrix = cpuBones[boneIndex];
            else
                matrix.m[0] = matrix.m[5] = matrix.m[10] = matrix.m[15] = 1.0f;

            gpuBones[boneIndex].c0 = DirectX::XMFLOAT4(
                matrix.m[0], matrix.m[1], matrix.m[2], matrix.m[3]);
            gpuBones[boneIndex].c1 = DirectX::XMFLOAT4(
                matrix.m[4], matrix.m[5], matrix.m[6], matrix.m[7]);
            gpuBones[boneIndex].c2 = DirectX::XMFLOAT4(
                matrix.m[8], matrix.m[9], matrix.m[10], matrix.m[11]);
            gpuBones[boneIndex].c3 = DirectX::XMFLOAT4(
                matrix.m[12], matrix.m[13], matrix.m[14], matrix.m[15]);
        }
        return gpuBones;
    };

    const std::vector<GpuBoneMatrix> currentBones = convertBones(currentCpuBones);
    const std::vector<GpuBoneMatrix> previousBones = convertBones(previousCpuBones);
    const uint64_t boneBytes =
        sizeof(GpuBoneMatrix) * static_cast<uint64_t>(m_gpuBoneCount);

    GpuAnimationConstants constants;
    constants.vertexCount = static_cast<uint32_t>(m_scene.restVertices.size());
    constants.instanceCount = static_cast<uint32_t>(m_blases.size());
    constants.boneCount = m_gpuBoneCount;
    constants.microVertexCount = m_totalMicroVertexCount;
    constants.reconstructionErrorThreshold = m_dynamicReconstructionErrorThreshold;
    const bool dynamicSelectorsActive =
        m_hybridDynamicBlasAvailable && m_directSkinSliderFraction > 0.0f;
    constants.dynamicFallbackEnabled = dynamicSelectorsActive ? 1u : 0u;
    constants.tetQualityFallbackEnabled =
        dynamicSelectorsActive && m_tetQualityFallbackEnabled ? 1u : 0u;
    constants.minimumTetShapeRatio = m_config.directSkinMinimumTetShapeRatio;
    constants.skinningModel = static_cast<std::uint32_t>(m_scene.skinningModel);
    constants.minimumDqRealNorm =
        tet_cage_sample::usesDualQuaternion(m_scene.skinningModel)
        ? m_scene.minimumDqRealNorm : 0.0f;
    GpuBuffer& constantStaging = m_gpuAnimationConstantsUpload[m_frameIndex];
    GpuBuffer& currentBoneStaging = m_gpuBoneMatricesUpload[m_frameIndex];
    GpuBuffer& previousBoneStaging = m_gpuPrevBoneMatricesUpload[m_frameIndex];
    writeUploadBuffer(
        constantStaging, &constants, sizeof(constants),
        "Map GPU animation-constant staging");
    writeUploadBuffer(
        currentBoneStaging, currentBones.data(), boneBytes,
        "Map current GPU bone staging");
    writeUploadBuffer(
        previousBoneStaging, previousBones.data(), boneBytes,
        "Map previous GPU bone staging");

    recordUploadToDefault(
        m_gpuAnimationConstants,
        m_gpuAnimationConstantsState,
        constantStaging,
        sizeof(constants),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
    recordUploadToDefault(
        m_gpuBoneMatrices,
        m_gpuBoneMatricesState,
        currentBoneStaging,
        boneBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    recordUploadToDefault(
        m_gpuPrevBoneMatrices,
        m_gpuPrevBoneMatricesState,
        previousBoneStaging,
        boneBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    if (m_tetQualityFallbackEnabled)
    {
        recordUploadToDefault(
            m_gpuTetQualityCandidates,
            m_gpuTetQualityCandidateState,
            m_gpuTetQualityCandidatesUpload[m_frameIndex],
            sizeof(uint32_t) * m_cpuTetQualityCandidates.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    }
}

void DxrRenderer::updateCpuTetQualityCandidates(
    const std::vector<GltfSkinning::SkinningAsset::Mat4>& currentBones,
    const std::vector<GltfSkinning::SkinningAsset::Mat4>& previousBones)
{
    m_currentTetQualityFallbackCandidateCount = 0u;
    if (!m_tetQualityFallbackEnabled || m_directSkinSliderFraction <= 0.0f)
        return;

    if (m_scene.cageVertexInfluences.size() != m_scene.restVertices.size())
        throw std::runtime_error("Cage skinning influence count does not match the rest cage.");
    if (m_referenceTetSignedDeterminants.size() != m_scene.tets.size())
        throw std::runtime_error("Reference-tet determinant cache is not initialized.");
    if (m_cpuTetQualityCandidates.size() < m_scene.tets.size())
        throw std::runtime_error("CPU tet-quality candidate buffer is too small.");

    const bool useDqs = tet_cage_sample::usesDualQuaternion(m_scene.skinningModel);
    if (useDqs && m_scene.cageVertexDqReferenceBones.size() !=
        m_scene.restVertices.size())
    {
        throw std::runtime_error(
            "DQS cage reference-bone count does not match the rest cage.");
    }
    const std::vector<tet_cage_runtime_dqs::DualQuatd> currentBoneDqs =
        useDqs ? runtimeBoneDqsCpu(currentBones, m_scene.skinningModel)
               : std::vector<tet_cage_runtime_dqs::DualQuatd>{};
    const std::vector<tet_cage_runtime_dqs::DualQuatd> previousBoneDqs =
        useDqs ? runtimeBoneDqsCpu(previousBones, m_scene.skinningModel)
               : std::vector<tet_cage_runtime_dqs::DualQuatd>{};

    m_cpuQualityCurrentCageVertices.resize(m_scene.restVertices.size());
    m_cpuQualityPreviousCageVertices.resize(m_scene.restVertices.size());
    parallelForRanges(
        m_scene.restVertices.size(),
        m_config.directSkinQualityThreadCount,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t vertexIndex = begin; vertexIndex < end; ++vertexIndex)
            {
                const Vec3& rest = m_scene.restVertices[vertexIndex];
                const std::vector<GltfSkinning::Influence>& influences =
                    m_scene.cageVertexInfluences[vertexIndex];
                if (useDqs)
                {
                    const std::uint32_t referenceBone =
                        m_scene.cageVertexDqReferenceBones[vertexIndex];
                    m_cpuQualityCurrentCageVertices[vertexIndex] =
                        sample_utilities::renderer::skinCagePointDqsCpu(
                            rest,
                            influences,
                            currentBoneDqs,
                            referenceBone,
                            m_scene.minimumDqRealNorm);
                    m_cpuQualityPreviousCageVertices[vertexIndex] =
                        sample_utilities::renderer::skinCagePointDqsCpu(
                            rest,
                            influences,
                            previousBoneDqs,
                            referenceBone,
                            m_scene.minimumDqRealNorm);
                }
                else
                {
                    m_cpuQualityCurrentCageVertices[vertexIndex] =
                        skinCagePointCpu(rest, influences, currentBones);
                    m_cpuQualityPreviousCageVertices[vertexIndex] =
                        skinCagePointCpu(rest, influences, previousBones);
                }
            }
        });

    std::fill(m_cpuTetQualityCandidates.begin(), m_cpuTetQualityCandidates.end(), 0u);
    std::atomic<std::size_t> qualityCandidateCount(0u);
    // Only non-empty mini-meshes own BLASes and can use the direct path. Classify
    // that compact list rather than every cage tet, while retaining a full-size
    // per-tet mask for direct indexing in C++ and HLSL.
    parallelForRanges(
        m_blasTetIndices.size(),
        m_config.directSkinQualityThreadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::size_t localCount = 0u;
            for (std::size_t blasIndex = begin; blasIndex < end; ++blasIndex)
            {
                const std::size_t tetIndex = static_cast<std::size_t>(m_blasTetIndices[blasIndex]);
                if (tetIndex >= m_scene.tets.size())
                    throw std::runtime_error("BLAS-to-tet mapping is out of range during quality classification.");
                const Tet& tet = m_scene.tets[tetIndex];
                std::array<Vec3, 4> currentTet;
                std::array<Vec3, 4> previousTet;
                for (int corner = 0; corner < 4; ++corner)
                {
                    const int vertexIndex = tet.v[static_cast<std::size_t>(corner)];
                    if (vertexIndex < 0 ||
                        static_cast<std::size_t>(vertexIndex) >= m_scene.restVertices.size())
                    {
                        throw std::runtime_error(
                            "Tet references a cage vertex outside the rest cage during quality classification.");
                    }
                    currentTet[static_cast<std::size_t>(corner)] =
                        m_cpuQualityCurrentCageVertices[static_cast<std::size_t>(vertexIndex)];
                    previousTet[static_cast<std::size_t>(corner)] =
                        m_cpuQualityPreviousCageVertices[static_cast<std::size_t>(vertexIndex)];
                }

                const bool qualityFallback = requiresCpuTetQualityFallback(
                        currentTet,
                        m_referenceTetSignedDeterminants[tetIndex],
                        m_config.directSkinMinimumTetVolumeRatio,
                        m_config.directSkinMinimumTetShapeRatio) ||
                    requiresCpuTetQualityFallback(
                        previousTet,
                        m_referenceTetSignedDeterminants[tetIndex],
                        m_config.directSkinMinimumTetVolumeRatio,
                        m_config.directSkinMinimumTetShapeRatio);
                m_cpuTetQualityCandidates[tetIndex] = qualityFallback ? 1u : 0u;
                if (qualityFallback)
                    ++localCount;
            }
            qualityCandidateCount.fetch_add(localCount, std::memory_order_relaxed);
        });
    m_currentTetQualityFallbackCandidateCount =
        qualityCandidateCount.load(std::memory_order_relaxed);

    GpuBuffer& staging = m_gpuTetQualityCandidatesUpload[m_frameIndex];
    writeUploadBuffer(
        staging,
        m_cpuTetQualityCandidates.data(),
        sizeof(uint32_t) * m_cpuTetQualityCandidates.size(),
        "Map CPU tet-quality candidate staging");
}

void DxrRenderer::transitionInstanceDescBuffer(D3D12_RESOURCE_STATES newState)
{
    if (!m_gpuInstanceDescs.resource || m_gpuInstanceDescState == newState)
        return;
    D3D12_RESOURCE_BARRIER b = transitionBarrier(m_gpuInstanceDescs.resource.Get(), m_gpuInstanceDescState, newState);
    m_commandList->ResourceBarrier(1, &b);
    m_gpuInstanceDescState = newState;
}

void DxrRenderer::transitionCageMotionBuffers(D3D12_RESOURCE_STATES newState)
{
    D3D12_RESOURCE_BARRIER barriers[2] = {};
    UINT count = 0;
    if (m_gpuSkinnedVertices.resource && m_gpuSkinnedVertexState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_gpuSkinnedVertices.resource.Get(),
            m_gpuSkinnedVertexState,
            newState);
        m_gpuSkinnedVertexState = newState;
    }
    if (m_gpuPrevSkinnedVertices.resource && m_gpuPrevSkinnedVertexState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_gpuPrevSkinnedVertices.resource.Get(),
            m_gpuPrevSkinnedVertexState,
            newState);
        m_gpuPrevSkinnedVertexState = newState;
    }
    if (count != 0)
        m_commandList->ResourceBarrier(count, barriers);
}

void DxrRenderer::transitionDynamicMicroVertexBuffer(D3D12_RESOURCE_STATES newState)
{
    if (!m_gpuMicroSkinnedVertices.resource || m_gpuMicroSkinnedVertexState == newState)
        return;
    D3D12_RESOURCE_BARRIER b = transitionBarrier(m_gpuMicroSkinnedVertices.resource.Get(), m_gpuMicroSkinnedVertexState, newState);
    m_commandList->ResourceBarrier(1, &b);
    m_gpuMicroSkinnedVertexState = newState;
}

void DxrRenderer::transitionDynamicMicroReadBuffers(D3D12_RESOURCE_STATES newState)
{
    D3D12_RESOURCE_BARRIER barriers[3] = {};
    UINT count = 0;
    if (m_gpuMicroSkinnedNormals.resource && m_gpuMicroSkinnedNormalState != newState)
    {
        barriers[count++] = transitionBarrier(m_gpuMicroSkinnedNormals.resource.Get(), m_gpuMicroSkinnedNormalState, newState);
        m_gpuMicroSkinnedNormalState = newState;
    }
    if (m_gpuMicroSkinnedTangents.resource &&
        m_gpuMicroSkinnedTangentState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_gpuMicroSkinnedTangents.resource.Get(),
            m_gpuMicroSkinnedTangentState,
            newState);
        m_gpuMicroSkinnedTangentState = newState;
    }
    if (m_gpuPrevMicroSkinnedVertices.resource && m_gpuPrevMicroSkinnedVertexState != newState)
    {
        barriers[count++] = transitionBarrier(m_gpuPrevMicroSkinnedVertices.resource.Get(), m_gpuPrevMicroSkinnedVertexState, newState);
        m_gpuPrevMicroSkinnedVertexState = newState;
    }
    if (count != 0) m_commandList->ResourceBarrier(count, barriers);
}

void DxrRenderer::updateDynamicMicroMeshBlases()
{
    if (m_dynamicBlases.empty() || !m_gpuMicroSkinnedVertices.resource)
        return;

    transitionDynamicMicroVertexBuffer(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

    for (std::size_t i = 0; i < m_dynamicBlases.size(); ++i)
    {
        // Dynamic BLASes are allocated for every non-empty mini-mesh so the
        // threshold slider and optional tet-quality fallback can change at
        // runtime without reallocating GPU acceleration structures. Only the
        // CPU-selected error/quality subset is updated this frame; all other
        // tets stay on the cheaper static-BLAS affine instance path.
        const uint32_t tetIndex = (i < m_blasTetIndices.size())
            ? m_blasTetIndices[i]
            : std::numeric_limits<uint32_t>::max();
        if (!usesDynamicMicroMesh(tetIndex))
            continue;

        DynamicBlas& dyn = m_dynamicBlases[i];
        if (!dyn.result.resource || dyn.vertexCount == 0 || dyn.indexCount == 0)
            continue;
        if (!dyn.scratch.resource || dyn.scratch.size < dyn.updateScratchSize)
        {
            std::ostringstream os;
            os << "Dynamic BLAS update scratch buffer is too small for tet " << tetIndex
               << ": scratch=" << dyn.scratch.size << " required=" << dyn.updateScratchSize;
            throw std::runtime_error(os.str());
        }

        D3D12_RAYTRACING_GEOMETRY_DESC geom = {};
        geom.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
        // MaterialAnyHit rejects single-sided back faces for both primary and
        // shadow rays. Keep geometry non-opaque so the shader is actually run.
        geom.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_NONE;
        geom.Triangles.VertexBuffer.StartAddress = m_gpuMicroSkinnedVertices.resource->GetGPUVirtualAddress() + static_cast<uint64_t>(dyn.vertexOffset) * sizeof(Vec3);
        geom.Triangles.VertexBuffer.StrideInBytes = sizeof(Vec3);
        geom.Triangles.VertexCount = dyn.vertexCount;
        geom.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
        geom.Triangles.IndexBuffer = m_blases[i].indexBuffer.resource->GetGPUVirtualAddress();
        geom.Triangles.IndexCount = dyn.indexCount;
        geom.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
        inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
        inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
        inputs.NumDescs = 1;
        inputs.pGeometryDescs = &geom;
        inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_ALLOW_UPDATE | D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PERFORM_UPDATE | D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_BUILD;

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
        build.Inputs = inputs;
        build.SourceAccelerationStructureData = dyn.result.resource->GetGPUVirtualAddress();
        build.DestAccelerationStructureData = dyn.result.resource->GetGPUVirtualAddress();
        build.ScratchAccelerationStructureData = dyn.scratch.resource->GetGPUVirtualAddress();
        m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
        D3D12_RESOURCE_BARRIER b = uavBarrier(dyn.result.resource.Get());
        m_commandList->ResourceBarrier(1, &b);
    }
}

void DxrRenderer::dispatchGpuCageUpdate()
{
    if (!m_scene.hasSkeletalPlayback())
        return;

    // Per-frame skeletal update order:
    //   1. Skin current and previous tet-cage vertices.
    //   2. Classify every non-empty tet and build its TLAS instance descriptor.
    //      The shader applies the strict te > threshold rule and, when enabled,
    //      repeats the animated-tet quality test for current and previous poses.
    //   3. Skin only vertices whose GPU render mode selected the dynamic path.
    //   4. Update only the conservative CPU-selected dynamic-BLAS subset.
    //      CPU quality candidates gate the GPU quality decision, so a small
    //      CPU/GPU floating-point difference may cause an extra update but can
    //      never leave a GPU-selected dynamic BLAS stale.
    const bool anyDynamicMicroMeshes = std::any_of(
        m_blasTetIndices.begin(),
        m_blasTetIndices.end(),
        [this](uint32_t tetIndex) { return usesDynamicMicroMesh(tetIndex); });

    transitionInstanceDescBuffer(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    transitionCageMotionBuffers(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    if (anyDynamicMicroMeshes)
    {
        transitionDynamicMicroVertexBuffer(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        transitionDynamicMicroReadBuffers(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    }
    if (m_gpuTetRenderModes.resource &&
        m_gpuTetRenderModeState != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
    {
        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            m_gpuTetRenderModes.resource.Get(),
            m_gpuTetRenderModeState,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        m_commandList->ResourceBarrier(1, &barrier);
        m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    }

    m_commandList->SetComputeRootSignature(m_tetUpdateRootSignature.Get());
    m_commandList->SetComputeRootConstantBufferView(
        0, m_gpuAnimationConstants.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        1, m_gpuRestVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        2, m_gpuInfluenceRanges.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        3, m_gpuInfluences.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        4, m_gpuBoneMatrices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        5, m_gpuTets.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        6, m_gpuInstanceInfos.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        7, m_gpuPrevBoneMatrices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        8, m_gpuMicroBindWorldVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        9, m_gpuMicroVertexTetAndFaceMask.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        10, m_gpuTetFaceNeighbors.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        11, m_gpuMicroMeshNormals.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        12, m_gpuMicroMeshInfluenceRanges.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        13, m_gpuMicroMeshInfluences.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        14, m_gpuTetReconstructionErrors.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        15, m_gpuTetQualityCandidates.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        16, m_gpuSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        17, m_gpuInstanceDescs.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        18, m_gpuPrevSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        19, m_gpuMicroSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        20, m_gpuPrevMicroSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        21, m_gpuMicroSkinnedNormals.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        22, m_gpuTetRenderModes.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        23, m_gpuMicroMeshTangents.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        24, m_gpuMicroSkinnedTangents.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        25, m_gpuMicroReferenceLocalVertices.resource->GetGPUVirtualAddress());

    const uint32_t vertexGroups =
        (static_cast<uint32_t>(m_scene.restVertices.size()) + 127u) / 128u;
    m_commandList->SetPipelineState(m_skinCagePso.Get());
    if (vertexGroups > 0u)
        m_commandList->Dispatch(vertexGroups, 1, 1);

    D3D12_RESOURCE_BARRIER cageBarriers[2] = {
        uavBarrier(m_gpuSkinnedVertices.resource.Get()),
        uavBarrier(m_gpuPrevSkinnedVertices.resource.Get())
    };
    m_commandList->ResourceBarrier(2, cageBarriers);

    const uint32_t instanceGroups =
        (static_cast<uint32_t>(m_blases.size()) + 127u) / 128u;
    m_commandList->SetPipelineState(m_buildInstancesPso.Get());
    if (instanceGroups > 0u)
        m_commandList->Dispatch(instanceGroups, 1, 1);

    D3D12_RESOURCE_BARRIER instanceBarriers[2] = {
        uavBarrier(m_gpuInstanceDescs.resource.Get()),
        uavBarrier(m_gpuTetRenderModes.resource.Get())
    };
    m_commandList->ResourceBarrier(2, instanceBarriers);

    if (anyDynamicMicroMeshes)
    {
        const uint32_t microGroups = (m_totalMicroVertexCount + 127u) / 128u;
        m_commandList->SetPipelineState(m_skinMicroMeshesPso.Get());
        if (microGroups > 0u)
            m_commandList->Dispatch(microGroups, 1, 1);

        D3D12_RESOURCE_BARRIER microBarriers[4] = {
            uavBarrier(m_gpuMicroSkinnedVertices.resource.Get()),
            uavBarrier(m_gpuPrevMicroSkinnedVertices.resource.Get()),
            uavBarrier(m_gpuMicroSkinnedNormals.resource.Get()),
            uavBarrier(m_gpuMicroSkinnedTangents.resource.Get())
        };
        m_commandList->ResourceBarrier(4, microBarriers);
        updateDynamicMicroMeshBlases();
    }

    transitionInstanceDescBuffer(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    transitionCageMotionBuffers(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    if (anyDynamicMicroMeshes)
        transitionDynamicMicroReadBuffers(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    if (m_gpuTetRenderModeState != D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE)
    {
        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            m_gpuTetRenderModes.resource.Get(),
            m_gpuTetRenderModeState,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        m_commandList->ResourceBarrier(1, &barrier);
        m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    }
}

void DxrRenderer::buildOrUpdateTlasFromGpuInstances()
{
    if (!m_scene.hasSkeletalPlayback())
        return;

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.InstanceDescs = m_gpuInstanceDescs.resource->GetGPUVirtualAddress();
    inputs.NumDescs = static_cast<uint32_t>(m_blases.size());
    inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
    m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
    validateAccelerationPrebuildInfo(info, "GPU-generated TLAS");
    const uint64_t tlasResultBytes = alignTo(info.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT);
    const uint64_t tlasScratchBytes = requiredInitialBuildScratchBytes(info);
    if (!m_tlasResult.resource || m_tlasResult.size < tlasResultBytes)
        m_tlasResult = createBuffer(tlasResultBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    if (!m_tlasScratch.resource || m_tlasScratch.size < tlasScratchBytes)
        m_tlasScratch = createBuffer(tlasScratchBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
    build.Inputs = inputs;
    build.DestAccelerationStructureData = m_tlasResult.resource->GetGPUVirtualAddress();
    build.ScratchAccelerationStructureData = m_tlasScratch.resource->GetGPUVirtualAddress();

    m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
    D3D12_RESOURCE_BARRIER barrier = uavBarrier(m_tlasResult.resource.Get());
    m_commandList->ResourceBarrier(1, &barrier);
}

void DxrRenderer::createShaderTable()
{
    const uint32_t idSize = D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES;
    // This compact allocation contains three logical shader tables (raygen,
    // miss, and hit group). D3D12 requires the StartAddress of every table to
    // be D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT aligned. Using that
    // stronger alignment as the shared record stride keeps records 1 and 3,
    // which begin the miss and hit-group tables, valid as well.
    const uint32_t stride = static_cast<uint32_t>(alignTo(
        idSize, D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT));
    const uint32_t tableSize = static_cast<uint32_t>(alignTo(stride * 4ull, D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT));
    std::vector<uint8_t> data(tableSize, 0);

    auto copyId = [&](uint32_t record, const wchar_t* name)
    {
        void* id = m_rtStateProperties->GetShaderIdentifier(name);
        if (!id) throw std::runtime_error("Shader identifier not found.");
        std::memcpy(data.data() + record * stride, id, idSize);
    };
    copyId(0, L"RayGen");
    copyId(1, L"Miss");
    copyId(2, L"ShadowMiss");
    copyId(3, L"HitGroup");

    m_shaderTable = createDefaultBufferWithDataImmediate(
        data.data(),
        data.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
}

void DxrRenderer::buildStaticBlases(const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Preparing mini-mesh materials and acceleration structures");
    std::vector<GpuBuffer> scratchBuffers;
    std::vector<GpuBuffer> normalMapUploadBuffers;
    std::vector<GpuBuffer> bufferUploadStagingBuffers;
    std::vector<GpuMicroMeshRange> microRanges(m_scene.tets.size());
    std::vector<GpuMicroTriangle> microIndices;
    std::vector<Vec3> microNormals;
    std::vector<Vec3> microColors;
    std::vector<DirectX::XMFLOAT2> microTexcoords;
    std::vector<DirectX::XMFLOAT4> microTangents;
    // Hybrid vertices deliberately keep two position streams. Bind-world is
    // the input to direct LBS/DQS. Reference-local is p_reference-v0_reference:
    // the coordinate used by the static BLAS and, on a mixed border, by the
    // direct-side tet-affine snap. Packing the four real-continuation face bits
    // with the owning tet lets the compute pass decide from final render modes.
    std::vector<Vec3> microReferenceLocalVertices;
    std::vector<Vec3> microBindWorldVertices;
    std::vector<uint32_t> microVertexTetAndFaceMask;
    std::vector<GpuInfluenceRange> microInfluenceRanges;
    std::vector<GpuInfluenceItem> microInfluences;

    const std::vector<GltfSkinning::Material>& sourceMaterials =
        m_scene.skinningAsset.materials();
    const std::vector<GltfSkinning::Texture>& sourceTextures =
        m_scene.skinningAsset.textures();
    if (sourceMaterials.size() >= 0x40000000ull)
    {
        throw std::runtime_error("Too many GLB materials for packed tangent-frame GPU indices.");
    }

    std::vector<GpuMaterial> gpuMaterials;
    gpuMaterials.reserve(sourceMaterials.size() + 1u);
    for (const GltfSkinning::Material& material : sourceMaterials)
    {
        GpuMaterial gpu{};
        gpu.baseColorFactor = DirectX::XMFLOAT4(
            material.baseColorFactor.r,
            material.baseColorFactor.g,
            material.baseColorFactor.b,
            material.baseColorFactor.a);
        gpu.specularColorAndFactor = DirectX::XMFLOAT4(
            material.specularColorFactor.r,
            material.specularColorFactor.g,
            material.specularColorFactor.b,
            material.specularFactor);
        gpu.pbrAndFlags = DirectX::XMFLOAT4(
            material.metallicFactor,
            material.roughnessFactor,
            material.ior,
            material.doubleSided ? 1.0f : 0.0f);
        gpu.alphaMetadata = DirectX::XMFLOAT4(
            material.alphaCutoff,
            static_cast<float>(static_cast<uint32_t>(material.alphaMode)),
            0.0f,
            0.0f);
        gpu.normalTextureData = DirectX::XMFLOAT4(
            -1.0f, material.normalScale, 1.0f, 1.0f);
        gpuMaterials.push_back(gpu);
    }

    // Invalid or absent fm.sourceMaterialIndex values deliberately resolve to
    // a visibly conservative fallback rather than silently selecting material
    // zero. It is white, nonmetallic, maximally rough, and diffuse-only.
    const uint32_t fallbackMaterialIndex =
        static_cast<uint32_t>(gpuMaterials.size());
    GpuMaterial fallback{};
    fallback.baseColorFactor = DirectX::XMFLOAT4(1.0f, 1.0f, 1.0f, 1.0f);
    fallback.specularColorAndFactor = DirectX::XMFLOAT4(1.0f, 1.0f, 1.0f, 0.0f);
    // Unknown provenance has no authored winding/sidedness contract. Preserve
    // the two-sided visibility while still keeping this
    // diffuse fallback distinct from every real GLB material.
    fallback.pbrAndFlags = DirectX::XMFLOAT4(0.0f, 1.0f, 1.5f, 1.0f);
    fallback.alphaMetadata = DirectX::XMFLOAT4(0.5f, 0.0f, 0.0f, 0.0f);
    fallback.normalTextureData = DirectX::XMFLOAT4(-1.0f, 1.0f, 1.0f, 1.0f);
    gpuMaterials.push_back(fallback);

    if (m_scene.tetFaceNeighbors.size() != m_scene.tets.size())
        throw std::runtime_error("Tet-face adjacency must be built before GPU mini-mesh buffers are created.");
    if (m_scene.tets.size() > 0x10000000ull)
        throw std::runtime_error("Selective seam packing supports at most 2^28 tetrahedra.");

    throwIfFailed(m_commandAllocators[m_frameIndex]->Reset(), "Reset command allocator");
    throwIfFailed(m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr), "Reset command list");
    recordNormalMapTextureUploads(
        normalMapUploadBuffers,
        mapStartupProgress(progress, 0.03f, 0.18f));

    for (std::size_t materialIndex = 0u;
         materialIndex < sourceMaterials.size();
         ++materialIndex)
    {
        const GltfSkinning::Material& material = sourceMaterials[materialIndex];
        if (material.normalTexture < 0) continue;
        const GltfSkinning::Texture& texture =
            sourceTextures[static_cast<std::size_t>(material.normalTexture)];
        const int32_t descriptorIndex =
            m_normalTextureDescriptorForImage[static_cast<std::size_t>(texture.source)];
        if (descriptorIndex <= 0 ||
            static_cast<std::size_t>(descriptorIndex) >= m_normalMapTextures.size() ||
            !m_normalMapTextures[static_cast<std::size_t>(descriptorIndex)])
        {
            throw std::runtime_error("A normal-mapped GLB material has no uploaded texture descriptor.");
        }
        const D3D12_RESOURCE_DESC desc =
            m_normalMapTextures[static_cast<std::size_t>(descriptorIndex)]->GetDesc();
        gpuMaterials[materialIndex].normalTextureData = DirectX::XMFLOAT4(
            static_cast<float>(descriptorIndex),
            material.normalScale,
            static_cast<float>(std::max<UINT64>(desc.Width, desc.Height)),
            static_cast<float>(desc.MipLevels));
    }

    for (uint32_t tetIndex = 0; tetIndex < m_scene.tets.size(); ++tetIndex)
    {
        if ((tetIndex & 15u) == 0u)
        {
            const float fraction = m_scene.tets.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(m_scene.tets.size());
            reportStartupProgress(
                progress,
                0.20f + 0.38f * fraction,
                "Building static per-tetrahedron DXR BLASes");
        }
        MicroMesh mesh = makeMicroMeshLocalToReferenceTetV0(m_scene, tetIndex);
        if (mesh.vertices.empty() || mesh.triangles.empty()) continue;
        if (mesh.normals.size() != mesh.vertices.size())
            mesh.normals.assign(mesh.vertices.size(), Vec3{ 0.0f, 1.0f, 0.0f });
        if (mesh.colors.size() != mesh.vertices.size())
            mesh.colors.assign(mesh.vertices.size(), Vec3{ 1.0f, 1.0f, 1.0f });
        if (mesh.texcoords.size() != mesh.vertices.size())
            mesh.texcoords.assign(mesh.vertices.size(), std::array<float, 2>{ { 0.0f, 0.0f } });
        if (mesh.tangents.size() != mesh.vertices.size())
            mesh.tangents.assign(mesh.vertices.size(), std::array<float, 4>{ { 1.0f, 0.0f, 0.0f, 1.0f } });
        if (mesh.vertexInfluences.size() != mesh.vertices.size())
            mesh.vertexInfluences.assign(mesh.vertices.size(), std::vector<GltfSkinning::Influence>{ GltfSkinning::Influence{ 0, 1.0f } });
        if (mesh.sharedBorderFaceMask.size() != mesh.vertices.size())
            throw std::runtime_error("Mini-mesh selective seam mask does not match its vertex count.");
        if (mesh.triangleProvenance.size() != mesh.triangles.size())
            throw std::runtime_error("Mini-mesh material provenance does not match its triangle count.");

        GpuMicroMeshRange range;
        range.vertexOffset = static_cast<uint32_t>(microNormals.size());
        range.triangleOffset = static_cast<uint32_t>(microIndices.size());
        range.vertexCount = static_cast<uint32_t>(mesh.vertices.size());
        range.triangleCount = static_cast<uint32_t>(mesh.triangles.size());

        for (std::size_t vi = 0; vi < mesh.vertices.size(); ++vi)
        {
            microNormals.push_back(SampleMath::normalize(mesh.normals[vi]));
            const Vec3 color = mesh.colors[vi];
            if (!std::isfinite(color.x) || !std::isfinite(color.y) ||
                !std::isfinite(color.z))
            {
                throw std::runtime_error("Mini-mesh vc color contains a non-finite value.");
            }
            microColors.push_back(color);
            const std::array<float, 2>& uv = mesh.texcoords[vi];
            const std::array<float, 4>& tangent = mesh.tangents[vi];
            microTexcoords.emplace_back(uv[0], uv[1]);
            microTangents.emplace_back(
                tangent[0], tangent[1], tangent[2], tangent[3]);
            microReferenceLocalVertices.push_back(mesh.vertices[vi]);
            microBindWorldVertices.push_back(microMeshSkinningVertices(m_scene.microMeshes[tetIndex])[vi]);
            // The high nibble is not generic cage adjacency. Each bit proves
            // that this render vertex belongs to an overlapping boundary
            // segment of the same clipped source triangle across that face.
            const uint32_t faceMask = static_cast<uint32_t>(mesh.sharedBorderFaceMask[vi] & 0x0fu);
            microVertexTetAndFaceMask.push_back(tetIndex | (faceMask << 28u));

            GpuInfluenceRange r;
            r.offset = static_cast<uint32_t>(microInfluences.size());
            float bestWeight = -1.0f;
            std::uint32_t dominantBone = 0u;
            for (const GltfSkinning::Influence& inf : mesh.vertexInfluences[vi])
            {
                if (inf.weight <= 0.0f || inf.boneID < 0) continue;
                GpuInfluenceItem item;
                item.boneID = static_cast<uint32_t>(inf.boneID);
                item.weight = inf.weight;
                microInfluences.push_back(item);
                if (inf.weight > bestWeight ||
                    (inf.weight == bestWeight && item.boneID < dominantBone))
                {
                    bestWeight = inf.weight;
                    dominantBone = item.boneID;
                }
            }
            if (microInfluences.size() == r.offset && !m_scene.hasAdaptiveQuality)
            {
                GpuInfluenceItem item;
                item.boneID = 0;
                item.weight = 1.0f;
                microInfluences.push_back(item);
            }
            r.count = static_cast<uint32_t>(microInfluences.size() - r.offset);
            r.referenceBone = dominantBone;
            microInfluenceRanges.push_back(r);
        }

        for (std::size_t triangleIndex = 0;
             triangleIndex < mesh.triangles.size();
             ++triangleIndex)
        {
            const Triangle& tri = mesh.triangles[triangleIndex];
            GpuMicroTriangle gt;
            gt.i0 = tri.i[0];
            gt.i1 = tri.i[1];
            gt.i2 = tri.i[2];
            const int sourceMaterialIndex =
                mesh.triangleProvenance[triangleIndex].sourceMaterialIndex;
            const uint32_t materialIndex =
                sourceMaterialIndex >= 0 &&
                static_cast<std::size_t>(sourceMaterialIndex) < sourceMaterials.size()
                    ? static_cast<uint32_t>(sourceMaterialIndex)
                    : fallbackMaterialIndex;
            const std::int8_t tangentStatus =
                triangleIndex < mesh.tangentFrameStatus.size()
                    ? mesh.tangentFrameStatus[triangleIndex]
                    : static_cast<std::int8_t>(1);
            constexpr uint32_t NegativeTangentSignBit = 0x40000000u;
            constexpr uint32_t GeometricTangentFallbackBit = 0x80000000u;
            gt.materialIndex = materialIndex |
                (tangentStatus < 0 ? NegativeTangentSignBit : 0u) |
                (tangentStatus == 0 ? GeometricTangentFallbackBit : 0u);
            microIndices.push_back(gt);
        }
        microRanges[tetIndex] = range;

        Blas blas;
        blas.vertexCount = static_cast<uint32_t>(mesh.vertices.size());
        blas.indexCount = static_cast<uint32_t>(mesh.triangles.size() * 3);
        blas.vertexBuffer = createDefaultBufferWithDataRecorded(
            mesh.vertices.data(),
            sizeof(Vec3) * mesh.vertices.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            bufferUploadStagingBuffers);
        blas.indexBuffer = createDefaultBufferWithDataRecorded(
            mesh.triangles.data(),
            sizeof(Triangle) * mesh.triangles.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            bufferUploadStagingBuffers);

        D3D12_RAYTRACING_GEOMETRY_DESC geom = {};
        geom.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
        geom.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_NONE;
        geom.Triangles.VertexBuffer.StartAddress = blas.vertexBuffer.resource->GetGPUVirtualAddress();
        geom.Triangles.VertexBuffer.StrideInBytes = sizeof(Vec3);
        geom.Triangles.VertexCount = blas.vertexCount;
        geom.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
        geom.Triangles.IndexBuffer = blas.indexBuffer.resource->GetGPUVirtualAddress();
        geom.Triangles.IndexCount = blas.indexCount;
        geom.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
        inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
        inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
        inputs.NumDescs = 1;
        inputs.pGeometryDescs = &geom;
        inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
        m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
        validateAccelerationPrebuildInfo(info, "static mini-mesh BLAS");
        blas.result = createBuffer(alignTo(info.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        scratchBuffers.push_back(createBuffer(requiredInitialBuildScratchBytes(info), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS));
        GpuBuffer& scratch = scratchBuffers.back();

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
        build.Inputs = inputs;
        build.DestAccelerationStructureData = blas.result.resource->GetGPUVirtualAddress();
        build.ScratchAccelerationStructureData = scratch.resource->GetGPUVirtualAddress();
        m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
        D3D12_RESOURCE_BARRIER barrier = uavBarrier(blas.result.resource.Get());
        m_commandList->ResourceBarrier(1, &barrier);

        m_blases.push_back(std::move(blas));
        m_blasTetIndices.push_back(tetIndex);
    }

    if (m_blases.empty()) throw std::runtime_error("No non-empty micro-mesh BLASes were created.");

    reportStartupProgress(progress, 0.60f, "Uploading mini-mesh shading and seam metadata");

    if (microRanges.empty()) microRanges.push_back(GpuMicroMeshRange{});
    if (microIndices.empty()) microIndices.push_back(GpuMicroTriangle{});
    if (microNormals.empty()) microNormals.push_back(Vec3{ 0.0f, 1.0f, 0.0f });
    if (microColors.empty()) microColors.push_back(Vec3{ 1.0f, 1.0f, 1.0f });
    if (microTexcoords.empty()) microTexcoords.emplace_back(0.0f, 0.0f);
    if (microTangents.empty()) microTangents.emplace_back(1.0f, 0.0f, 0.0f, 1.0f);
    if (microReferenceLocalVertices.empty()) microReferenceLocalVertices.push_back(Vec3{});
    if (microBindWorldVertices.empty()) microBindWorldVertices.push_back(Vec3{ 0.0f, 0.0f, 0.0f });
    if (microVertexTetAndFaceMask.empty()) microVertexTetAndFaceMask.push_back(0);
    if (microInfluenceRanges.empty())
        microInfluenceRanges.push_back(GpuInfluenceRange{ 0, 1, 0, 0 });
    if (microInfluences.empty())
    {
        GpuInfluenceItem item;
        item.boneID = 0;
        item.weight = 1.0f;
        microInfluences.push_back(item);
    }

    m_totalMicroVertexCount = static_cast<uint32_t>(microBindWorldVertices.size());
    const auto createStaticBuffer = [this, &bufferUploadStagingBuffers](
        const void* data,
        uint64_t size)
    {
        return createDefaultBufferWithDataRecorded(
            data,
            size,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            bufferUploadStagingBuffers);
    };
    m_gpuMicroMeshRanges = createStaticBuffer(
        microRanges.data(), sizeof(GpuMicroMeshRange) * microRanges.size());
    m_gpuMicroMeshIndices = createStaticBuffer(
        microIndices.data(), sizeof(GpuMicroTriangle) * microIndices.size());
    m_gpuMicroMeshNormals = createStaticBuffer(
        microNormals.data(), sizeof(Vec3) * microNormals.size());
    m_gpuMicroMeshColors = createStaticBuffer(
        microColors.data(), sizeof(Vec3) * microColors.size());
    m_gpuMicroMeshTexcoords = createStaticBuffer(
        microTexcoords.data(), sizeof(DirectX::XMFLOAT2) * microTexcoords.size());
    m_gpuMicroMeshTangents = createStaticBuffer(
        microTangents.data(), sizeof(DirectX::XMFLOAT4) * microTangents.size());
    m_gpuMicroReferenceLocalVertices = createStaticBuffer(
        microReferenceLocalVertices.data(), sizeof(Vec3) * microReferenceLocalVertices.size());
    m_gpuMaterials = createStaticBuffer(
        gpuMaterials.data(), sizeof(GpuMaterial) * gpuMaterials.size());
    m_gpuMicroMeshInfluenceRanges = createStaticBuffer(
        microInfluenceRanges.data(), sizeof(GpuInfluenceRange) * microInfluenceRanges.size());
    m_gpuMicroMeshInfluences = createStaticBuffer(
        microInfluences.data(), sizeof(GpuInfluenceItem) * microInfluences.size());
    m_gpuMicroBindWorldVertices = createStaticBuffer(
        microBindWorldVertices.data(), sizeof(Vec3) * microBindWorldVertices.size());
    m_gpuMicroVertexTetAndFaceMask = createStaticBuffer(
        microVertexTetAndFaceMask.data(), sizeof(uint32_t) * microVertexTetAndFaceMask.size());

    std::vector<std::array<uint32_t, 4>> tetFaceNeighbors(
        std::max<std::size_t>(1u, m_scene.tetFaceNeighbors.size()),
        std::array<uint32_t, 4>{ {
            std::numeric_limits<uint32_t>::max(),
            std::numeric_limits<uint32_t>::max(),
            std::numeric_limits<uint32_t>::max(),
            std::numeric_limits<uint32_t>::max() } });
    for (std::size_t tetIndex = 0; tetIndex < m_scene.tetFaceNeighbors.size(); ++tetIndex)
    {
        for (int face = 0; face < 4; ++face)
        {
            const int neighbor = m_scene.tetFaceNeighbors[tetIndex][static_cast<std::size_t>(face)];
            if (neighbor < 0) continue;
            if (static_cast<std::size_t>(neighbor) >= m_scene.tets.size())
                throw std::runtime_error("Tet-face adjacency references a tet outside the scene.");
            tetFaceNeighbors[tetIndex][static_cast<std::size_t>(face)] = static_cast<uint32_t>(neighbor);
        }
    }
    static_assert(sizeof(std::array<uint32_t, 4>) == 16u, "Tet face-neighbor records must match HLSL uint4 layout.");
    m_gpuTetFaceNeighbors = createStaticBuffer(
        tetFaceNeighbors.data(), sizeof(std::array<uint32_t, 4>) * tetFaceNeighbors.size());

    std::vector<float> tetReconstructionErrors = m_scene.tetReconstructionErrors;
    if (tetReconstructionErrors.size() < m_scene.tets.size())
        tetReconstructionErrors.resize(m_scene.tets.size(), 0.0f);
    if (tetReconstructionErrors.empty()) tetReconstructionErrors.push_back(0.0f);
    // BuildInstanceDescsCS already performs the strict error > threshold test.
    // Reuse that stable ABI for copied-seam and cage-LOD candidates by
    // uploading +INF only for explicitly forced tets. The global selector bit
    // suppresses this optional marker at exact slider zero. Adaptive rows are
    // overwritten with the mandatory negative marker below. Original finite `te`
    // values, max-error reporting, and the UI range remain unchanged.
    for (std::size_t tetIndex = 0;
         tetIndex < m_scene.forceDirectSkinningTets.size() &&
         tetIndex < tetReconstructionErrors.size();
         ++tetIndex)
    {
        if (m_scene.forceDirectSkinningTets[tetIndex] != 0u)
            tetReconstructionErrors[tetIndex] = std::numeric_limits<float>::infinity();
    }
    // A distinct negative marker is mandatory even when optional selectors
    // are disabled. This private buffer never changes the scene/UI te values.
    for (std::size_t t = 0; t < m_scene.adaptiveDirectRequiredTets.size(); ++t)
        if (m_scene.adaptiveDirectRequiredTets[t])
            tetReconstructionErrors[t] = tet_cage_sample::AdaptiveDirectMarker;
    m_gpuTetReconstructionErrors = createStaticBuffer(
        tetReconstructionErrors.data(), sizeof(float) * tetReconstructionErrors.size());

    const std::size_t qualityCandidateCount = std::max<std::size_t>(1u, m_scene.tets.size());
    m_cpuTetQualityCandidates.assign(qualityCandidateCount, 0u);
    m_cpuQualityCurrentCageVertices.resize(m_scene.restVertices.size());
    m_cpuQualityPreviousCageVertices.resize(m_scene.restVertices.size());
    const uint64_t qualityCandidateBytes =
        sizeof(uint32_t) * qualityCandidateCount;
    m_gpuTetQualityCandidates = createStaticBuffer(
        m_cpuTetQualityCandidates.data(), qualityCandidateBytes);
    m_gpuTetQualityCandidateState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    for (GpuBuffer& staging : m_gpuTetQualityCandidatesUpload)
    {
        staging = createUploadStagingBufferWithData(
            m_cpuTetQualityCandidates.data(), qualityCandidateBytes);
    }

    std::vector<uint32_t> renderModes(std::max<std::size_t>(1, m_scene.tets.size()), 0u);
    GpuBuffer renderModeUpload = createUploadStagingBufferWithData(
        renderModes.data(), sizeof(uint32_t) * renderModes.size());
    m_gpuTetRenderModes = createBuffer(sizeof(uint32_t) * renderModes.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_commandList->CopyBufferRegion(m_gpuTetRenderModes.resource.Get(), 0, renderModeUpload.resource.Get(), 0, sizeof(uint32_t) * renderModes.size());
    D3D12_RESOURCE_BARRIER renderModeInit = transitionBarrier(m_gpuTetRenderModes.resource.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    m_commandList->ResourceBarrier(1, &renderModeInit);
    m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    // Dynamic BLAS vertices are stored in world space.  They are initialized to
    // the bind-space mini-mesh positions here, then overwritten every frame by the
    // SkinMicroMeshesCS compute pass before in-place BLAS updates.
    GpuBuffer bindMicroUpload = createUploadStagingBufferWithData(
        microBindWorldVertices.data(), sizeof(Vec3) * microBindWorldVertices.size());
    m_gpuMicroSkinnedVertices = createBuffer(sizeof(Vec3) * microBindWorldVertices.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuPrevMicroSkinnedVertices = createBuffer(sizeof(Vec3) * microBindWorldVertices.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_commandList->CopyBufferRegion(m_gpuMicroSkinnedVertices.resource.Get(), 0, bindMicroUpload.resource.Get(), 0, sizeof(Vec3) * microBindWorldVertices.size());
    m_commandList->CopyBufferRegion(m_gpuPrevMicroSkinnedVertices.resource.Get(), 0, bindMicroUpload.resource.Get(), 0, sizeof(Vec3) * microBindWorldVertices.size());
    D3D12_RESOURCE_BARRIER vertexInitBarriers[2] = {
        transitionBarrier(m_gpuMicroSkinnedVertices.resource.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE),
        transitionBarrier(m_gpuPrevMicroSkinnedVertices.resource.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE)
    };
    m_commandList->ResourceBarrier(2, vertexInitBarriers);
    m_gpuMicroSkinnedVertexState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    m_gpuPrevMicroSkinnedVertexState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    GpuBuffer restNormalUpload = createUploadStagingBufferWithData(
        microNormals.data(), sizeof(Vec3) * microNormals.size());
    m_gpuMicroSkinnedNormals = createBuffer(sizeof(Vec3) * microNormals.size(), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_commandList->CopyBufferRegion(m_gpuMicroSkinnedNormals.resource.Get(), 0, restNormalUpload.resource.Get(), 0, sizeof(Vec3) * microNormals.size());
    D3D12_RESOURCE_BARRIER normalInit = transitionBarrier(m_gpuMicroSkinnedNormals.resource.Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    m_commandList->ResourceBarrier(1, &normalInit);
    m_gpuMicroSkinnedNormalState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    // Keep a current-pose tangent stream parallel to the dynamic normal stream.
    // It starts in the exported source frame for no-skeletal/first-frame paths, then
    // SkinMicroMeshesCS overwrites every selected dynamic vertex each frame.
    const uint64_t tangentBytes =
        sizeof(DirectX::XMFLOAT4) * microTangents.size();
    m_gpuMicroSkinnedTangents = createDefaultBufferWithDataRecorded(
        microTangents.data(),
        tangentBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        bufferUploadStagingBuffers,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuMicroSkinnedTangentState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    // Build one updateable dynamic BLAS per non-empty mini-mesh only when an
    // active selector can reference it: positive te records, the optional
    // animated-tet quality fallback, copied-surface seam defense, or cage-LOD
    // detail. Only optional selectors stay dormant at slider zero; adaptive-required
    // meshes remain active. The preallocated resources permit immediate
    // interactive activation without rebuilding renderer ownership.
    const bool buildDynamicBlases = m_hybridDynamicBlasAvailable;
    m_dynamicBlases.clear();
    if (buildDynamicBlases)
    {
        // These BLASes share the static BLAS triangle topology but read vertices
        // from the global skinned world-space mini-mesh vertex buffer.  They are
        // allocated up front so the UI threshold can be moved at runtime without
        // reallocating acceleration structures; updateDynamicMicroMeshBlases()
        // updates only the CPU-selected error/quality/seam-safety subset. The GPU
        // instance builder repeats the quality test before referencing a dynamic
        // BLAS, so a conservative CPU candidate can cause an extra update but
        // can never leave a GPU-selected BLAS stale.
        m_dynamicBlases.resize(m_blases.size());
        for (std::size_t i = 0; i < m_blases.size(); ++i)
        {
            if ((i & 15u) == 0u)
            {
                const float fraction = m_blases.empty()
                    ? 1.0f
                    : static_cast<float>(i) /
                        static_cast<float>(m_blases.size());
                reportStartupProgress(
                    progress,
                    0.72f + 0.22f * fraction,
                    "Building updateable direct-skinning DXR BLASes");
            }
            const uint32_t tetIndex = m_blasTetIndices[i];
            const GpuMicroMeshRange& range = microRanges[tetIndex];

            D3D12_RAYTRACING_GEOMETRY_DESC geom = {};
            geom.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
            geom.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_NONE;
            geom.Triangles.VertexBuffer.StartAddress = m_gpuMicroSkinnedVertices.resource->GetGPUVirtualAddress() + static_cast<uint64_t>(range.vertexOffset) * sizeof(Vec3);
            geom.Triangles.VertexBuffer.StrideInBytes = sizeof(Vec3);
            geom.Triangles.VertexCount = range.vertexCount;
            geom.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
            geom.Triangles.IndexBuffer = m_blases[i].indexBuffer.resource->GetGPUVirtualAddress();
            geom.Triangles.IndexCount = m_blases[i].indexCount;
            geom.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;

            D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
            inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
            inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
            inputs.NumDescs = 1;
            inputs.pGeometryDescs = &geom;
            inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_ALLOW_UPDATE | D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_BUILD;

            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
            m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
            validateAccelerationPrebuildInfo(info, "dynamic mini-mesh BLAS");
            DynamicBlas dyn;
            dyn.vertexOffset = range.vertexOffset;
            dyn.vertexCount = range.vertexCount;
            dyn.indexCount = m_blases[i].indexCount;
            dyn.initialBuildScratchSize = requiredInitialBuildScratchBytes(info);
            dyn.updateScratchSize = alignedAccelerationStructureBytes(info.UpdateScratchDataSizeInBytes ? info.UpdateScratchDataSizeInBytes : info.ScratchDataSizeInBytes);
            dyn.result = createBuffer(alignTo(info.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
            dyn.scratch = createBuffer(requiredBuildOrUpdateScratchBytes(info), D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);

            D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
            build.Inputs = inputs;
            build.DestAccelerationStructureData = dyn.result.resource->GetGPUVirtualAddress();
            build.ScratchAccelerationStructureData = dyn.scratch.resource->GetGPUVirtualAddress();
            m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
            D3D12_RESOURCE_BARRIER barrier = uavBarrier(dyn.result.resource.Get());
            m_commandList->ResourceBarrier(1, &barrier);
            m_dynamicBlases[i] = std::move(dyn);
        }
    }

    reportStartupProgress(progress, 0.95f, "Submitting acceleration-structure builds to the GPU");
    throwIfFailed(m_commandList->Close(), "Close BLAS build command list");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1, lists);
    waitForGpuDuringStartup(
        progress,
        0.98f,
        "Waiting for GPU acceleration-structure construction");
    bufferUploadStagingBuffers.clear();
    normalMapUploadBuffers.clear();
    scratchBuffers.clear();
    // Static vertex inputs are startup-only. Static index inputs remain only
    // when updateable mini-BLASes reuse their topology every frame.
    for (Blas& blas : m_blases)
    {
        blas.vertexBuffer = {};
        if (!buildDynamicBlases)
            blas.indexBuffer = {};
    }
    reportStartupProgress(progress, 1.0f, "DXR BLASes and normal-map resources ready");
}

void DxrRenderer::createDefaultRaytracingBoneBuffer()
{
    m_gpuBoneCount = 1;
    GpuBoneMatrix identity;
    identity.c0 = DirectX::XMFLOAT4(1.0f, 0.0f, 0.0f, 0.0f);
    identity.c1 = DirectX::XMFLOAT4(0.0f, 1.0f, 0.0f, 0.0f);
    identity.c2 = DirectX::XMFLOAT4(0.0f, 0.0f, 1.0f, 0.0f);
    identity.c3 = DirectX::XMFLOAT4(0.0f, 0.0f, 0.0f, 1.0f);
    m_gpuBoneMatrices = createDefaultBufferWithDataImmediate(
        &identity,
        sizeof(identity),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    m_gpuBoneMatricesState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
}

void DxrRenderer::createTetDataBufferRecorded(
    std::vector<GpuBuffer>& uploadStagingBuffers)
{
    if (m_scene.tets.empty())
        throw std::runtime_error("Cannot create ray-tracing tet data for an empty cage.");


    std::vector<GpuTetData> tets(m_scene.tets.size());
    m_referenceTetSignedDeterminants.resize(m_scene.tets.size());
    for (std::size_t ti = 0; ti < m_scene.tets.size(); ++ti)
    {
        const Tet& tet = m_scene.tets[ti];
        std::array<Vec3, 4> referenceTet;
        for (int k = 0; k < 4; ++k)
            referenceTet[k] = cageReferenceVertices(m_scene)[static_cast<std::size_t>(tet.v[k])];

        const SampleMath::Mat3 referenceBasis = SampleMath::makeBasisColumns(
            referenceTet[1] - referenceTet[0],
            referenceTet[2] - referenceTet[0],
            referenceTet[3] - referenceTet[0]);
        const float referenceDeterminant = SampleMath::determinant(referenceBasis);
        m_referenceTetSignedDeterminants[ti] = referenceDeterminant;
        const SampleMath::Mat3 invReference = SampleMath::inverse(referenceBasis);

        GpuTetData gt;
        gt.vertexIndex = DirectX::XMUINT4(
            static_cast<uint32_t>(tet.v[0]),
            static_cast<uint32_t>(tet.v[1]),
            static_cast<uint32_t>(tet.v[2]),
            static_cast<uint32_t>(tet.v[3]));
        gt.invReferenceRow0 = DirectX::XMFLOAT4(
            invReference.m[0][0], invReference.m[0][1],
            invReference.m[0][2], referenceDeterminant);
        gt.invReferenceRow1 = DirectX::XMFLOAT4(
            invReference.m[1][0], invReference.m[1][1],
            invReference.m[1][2], 0.0f);
        gt.invReferenceRow2 = DirectX::XMFLOAT4(
            invReference.m[2][0], invReference.m[2][1],
            invReference.m[2][2], 0.0f);
        tets[ti] = gt;
    }

    m_gpuTets = createDefaultBufferWithDataRecorded(
        tets.data(),
        sizeof(GpuTetData) * tets.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
}

void DxrRenderer::createDefaultCageMotionResources()
{
    // The CPU cage-keyframe path still needs the same tet topology and
    // current/previous cage vertex streams as the skeletal GPU path. Upload
    // staging is rewritten once per frame, then copied into GPU-local buffers.
    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset command allocator for default cage-motion resources");
    throwIfFailed(
        m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr),
        "Reset command list for default cage-motion resources");
    std::vector<GpuBuffer> uploadStagingBuffers;
    createTetDataBufferRecorded(uploadStagingBuffers);

    const std::size_t vertexCount = std::max<std::size_t>(1, m_scene.restVertices.size());
    const uint64_t byteCount = sizeof(Vec3) * vertexCount;
    m_gpuSkinnedVertices = createBuffer(
        byteCount,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuPrevSkinnedVertices = createBuffer(
        byteCount,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuSkinnedVertexState = D3D12_RESOURCE_STATE_COPY_DEST;
    m_gpuPrevSkinnedVertexState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (uint32_t frame = 0u; frame < FrameCount; ++frame)
    {
        m_cpuSkinnedVerticesUpload[frame] = createBuffer(
            byteCount,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        m_cpuPrevSkinnedVerticesUpload[frame] = createBuffer(
            byteCount,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }

    const uint64_t instanceDescBytes =
        sizeof(D3D12_RAYTRACING_INSTANCE_DESC) *
        std::max<std::size_t>(1u, m_blases.size());
    m_cpuInstanceDescs = createBuffer(
        instanceDescBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_cpuInstanceDescState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (GpuBuffer& staging : m_cpuInstanceDescUpload)
    {
        staging = createBuffer(
            instanceDescBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }

    throwIfFailed(m_commandList->Close(), "Close default cage-motion resource uploads");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1u, lists);
    waitForGpu();
    uploadStagingBuffers.clear();

    m_cpuPreviousCageVertices = m_scene.restVertices;
    m_cpuCageHistoryInitialized = false;
}

void DxrRenderer::buildOrUpdateTlasCpuFallback(const std::vector<Vec3>& animatedVertices)
{
    if (animatedVertices.size() != m_scene.restVertices.size())
        throw std::runtime_error("Animated cage vertex count mismatch.");
    if (!m_gpuSkinnedVertices.resource || !m_gpuPrevSkinnedVertices.resource)
        throw std::runtime_error("CPU cage-motion buffers were not created.");

    const std::vector<Vec3>& previousVertices =
        m_cpuCageHistoryInitialized ? m_cpuPreviousCageVertices : animatedVertices;

    const uint64_t cageVertexBytes = sizeof(Vec3) * animatedVertices.size();
    GpuBuffer& currentCageStaging = m_cpuSkinnedVerticesUpload[m_frameIndex];
    GpuBuffer& previousCageStaging = m_cpuPrevSkinnedVerticesUpload[m_frameIndex];
    writeUploadBuffer(
        currentCageStaging,
        animatedVertices.data(),
        cageVertexBytes,
        "Map current CPU cage-motion staging");
    writeUploadBuffer(
        previousCageStaging,
        previousVertices.data(),
        cageVertexBytes,
        "Map previous CPU cage-motion staging");
    recordUploadToDefault(
        m_gpuSkinnedVertices,
        m_gpuSkinnedVertexState,
        currentCageStaging,
        cageVertexBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    recordUploadToDefault(
        m_gpuPrevSkinnedVertices,
        m_gpuPrevSkinnedVertexState,
        previousCageStaging,
        cageVertexBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

    std::vector<D3D12_RAYTRACING_INSTANCE_DESC> instances(m_blases.size());
    for (std::size_t i = 0; i < m_blases.size(); ++i)
    {
        const uint32_t tetIndex = m_blasTetIndices[i];
        const Tet& tet = m_scene.tets[tetIndex];
        std::array<Vec3, 4> referenceTet;
        std::array<Vec3, 4> animTet;
        for (int k = 0; k < 4; ++k)
        {
            referenceTet[k] = cageReferenceVertices(m_scene)[static_cast<std::size_t>(tet.v[k])];
            animTet[k] = animatedVertices[static_cast<std::size_t>(tet.v[k])];
        }

        // This is the key method from the paper, implemented literally on the
        // actual cage vertices for the current animation frame:
        //   M  = [v1-v0, v2-v0, v3-v0]
        //   A  = [a1-a0, a2-a0, a3-a0, a0]
        //   DXR instance-to-world transform = A * inverse(M)
        // because the static BLAS stores pReference-v0Reference locally.
        const SampleMath::Mat3 referenceBasis = SampleMath::makeBasisColumns(
            referenceTet[1] - referenceTet[0],
            referenceTet[2] - referenceTet[0],
            referenceTet[3] - referenceTet[0]);
        const SampleMath::Mat3 animatedBasis = SampleMath::makeBasisColumns(animTet[1] - animTet[0], animTet[2] - animTet[0], animTet[3] - animTet[0]);
        const float relativeTetThreshold = std::max(
            std::fabs(SampleMath::determinant(referenceBasis)) * 1.0e-10f,
            1.0e-30f);
        const bool animatedTetIsUsable = std::fabs(SampleMath::determinant(animatedBasis)) > relativeTetThreshold;
        const Affine3x4 transform = animatedTetIsUsable
            ? SampleMath::makeTetInstanceTransform(referenceTet, animTet)
            : SampleMath::makeTetInstanceTransform(referenceTet, referenceTet);

        D3D12_RAYTRACING_INSTANCE_DESC desc = {};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 4; ++c)
                desc.Transform[r][c] = transform.m[r][c];
        desc.InstanceID = tetIndex;
        desc.InstanceMask = animatedTetIsUsable ? 0xFF : 0x00;
        desc.InstanceContributionToHitGroupIndex = 0;
        // Builder fragments preserve glTF's counter-clockwise object-space
        // winding. Explicitly disable fixed-function triangle culling because
        // mixed single-/double-sided materials are filtered by MaterialAnyHit.
        // Do not toggle either flag for a mirrored/negative TLAS affine
        // transform; DXR facing is defined in BLAS object space.
        desc.Flags =
            D3D12_RAYTRACING_INSTANCE_FLAG_TRIANGLE_CULL_DISABLE |
            D3D12_RAYTRACING_INSTANCE_FLAG_TRIANGLE_FRONT_COUNTERCLOCKWISE;
        desc.AccelerationStructure = m_blases[i].result.resource->GetGPUVirtualAddress();
        instances[i] = desc;
    }

    // CPU cage-keyframe path. The glTF/GLB skeletal path writes its descriptor
    // buffer on the GPU instead. Keep this AS input GPU-local too.
    const uint64_t instanceDescBytes =
        sizeof(D3D12_RAYTRACING_INSTANCE_DESC) * instances.size();
    GpuBuffer& instanceStaging = m_cpuInstanceDescUpload[m_frameIndex];
    writeUploadBuffer(
        instanceStaging,
        instances.data(),
        instanceDescBytes,
        "Map CPU TLAS instance-descriptor staging");
    recordUploadToDefault(
        m_cpuInstanceDescs,
        m_cpuInstanceDescState,
        instanceStaging,
        instanceDescBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.InstanceDescs = m_cpuInstanceDescs.resource->GetGPUVirtualAddress();
    inputs.NumDescs = static_cast<uint32_t>(instances.size());
    inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
    m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
    validateAccelerationPrebuildInfo(info, "CPU-fallback TLAS");
    const uint64_t tlasResultBytes = alignTo(info.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT);
    const uint64_t tlasScratchBytes = requiredInitialBuildScratchBytes(info);
    if (!m_tlasResult.resource || m_tlasResult.size < tlasResultBytes)
        m_tlasResult = createBuffer(tlasResultBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    if (!m_tlasScratch.resource || m_tlasScratch.size < tlasScratchBytes)
        m_tlasScratch = createBuffer(tlasScratchBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
    build.Inputs = inputs;
    build.DestAccelerationStructureData = m_tlasResult.resource->GetGPUVirtualAddress();
    build.ScratchAccelerationStructureData = m_tlasScratch.resource->GetGPUVirtualAddress();

    m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
    D3D12_RESOURCE_BARRIER barrier = uavBarrier(m_tlasResult.resource.Get());
    m_commandList->ResourceBarrier(1, &barrier);

    m_cpuPreviousCageVertices = animatedVertices;
    m_cpuCageHistoryInitialized = true;
}

void DxrRenderer::initializeCameraFit(
    const StartupProgressCallback& progress)
{
    reportStartupProgress(
        progress,
        0.0f,
        "Fitting camera to bind/reference cage and clipped fragments");
    Bounds3 b;

    // Skinning controls and the affine basis use the same rest geometry.
    includePoints(b, m_scene.restVertices);
    for (const MicroMesh& mesh : m_scene.microMeshes)
    {
        includePoints(b, mesh.vertices);
    }

    // If an animation is available, estimate an animated bounding box too. The
    // TLAS instances are driven by skinned cage vertices, so a static-only
    // bound can be too tight for characters with large limb motion. Use all
    // actual glTF sampler times when available and add a moderate uniform time
    // grid to catch in-between extrema caused by rotation interpolation. The
    // cage has far fewer vertices than the source character, so this CPU pass is
    // cheap and only runs once during initialization.
    std::size_t cameraFitAnimationSamples = 0;
    if (m_scene.hasSkeletalPlayback() && m_scene.skinningAsset.durationSeconds() > 0.0f)
    {
        const float duration = m_scene.skinningAsset.durationSeconds();
        std::vector<float> times = m_scene.skinningAsset.selectedAnimationSampleTimes();
        constexpr int UniformAnimationBoundsSamples = 64;
        times.reserve(times.size() + UniformAnimationBoundsSamples);
        for (int i = 0; i < UniformAnimationBoundsSamples; ++i)
        {
            const float u = UniformAnimationBoundsSamples > 1 ? static_cast<float>(i) / static_cast<float>(UniformAnimationBoundsSamples - 1) : 0.0f;
            times.push_back(u * duration);
        }
        std::sort(times.begin(), times.end());
        times.erase(std::unique(times.begin(), times.end(), [](float a, float c) { return std::abs(a - c) <= 1.0e-5f; }), times.end());
        std::size_t processedTimeCount = 0u;
        for (float t : times)
        {
            const float fraction = times.empty()
                ? 1.0f
                : static_cast<float>(processedTimeCount) /
                    static_cast<float>(times.size());
            reportStartupProgress(
                progress,
                0.12f + 0.82f * fraction,
                "Fitting camera across skeletal animation poses");
            includePoints(b, sampleCageVertices(m_scene, t));
            ++cameraFitAnimationSamples;
            ++processedTimeCount;
        }
    }
    else if (!m_scene.cageAnimation.frames.empty())
    {
        std::size_t processedFrameCount = 0u;
        for (const std::vector<Vec3>& frame : m_scene.cageAnimation.frames)
        {
            const float fraction = m_scene.cageAnimation.frames.empty()
                ? 1.0f
                : static_cast<float>(processedFrameCount) /
                    static_cast<float>(m_scene.cageAnimation.frames.size());
            reportStartupProgress(
                progress,
                0.12f + 0.82f * fraction,
                "Fitting camera across cage-keyframe animation poses");
            includePoints(b, frame);
            ++processedFrameCount;
        }
    }

    if (!b.valid)
    {
        m_cameraTarget = { 0.0f, 0.0f, 0.0f };
        m_cameraOrbitDistance = m_config.cameraDistance > 0.0f ? m_config.cameraDistance : 3.0f;
        initializeFreeCameraFromFit();
        reportStartupProgress(progress, 1.0f, "Camera fit ready");
        return;
    }

    m_cameraTarget = boundsCenter(b);
    const float radius = boundsRadiusAround(b, m_cameraTarget);

    const float aspect = static_cast<float>(std::max<uint32_t>(1, m_config.width)) /
                         static_cast<float>(std::max<uint32_t>(1, m_config.height));
    const float tanY = std::tan(55.0f * 3.1415926535f / 180.0f * 0.5f);
    const float tanX = tanY * aspect;
    const float minHalfFov = std::atan(std::max(1.0e-4f, std::min(tanX, tanY)));

    // Choose the smallest distance that fits the estimated animation bounds.
    // A positive --camera-distance acts only as a user-requested minimum; it no
    // longer adds a fixed two-unit backoff. The small margin protects against
    // numerical precision and the finite animation sampling above without
    // unnecessarily pulling the camera far away from small assets.
    const float fitDistance = (radius * 1.05f) / std::sin(std::max(0.01f, minHalfFov));
    const float userMinimum = m_config.cameraDistance > 0.0f ? m_config.cameraDistance : 0.1f;
    m_cameraOrbitDistance = std::max(userMinimum, fitDistance);

    std::cout << "Camera fit: target=(" << m_cameraTarget.x << ", " << m_cameraTarget.y << ", " << m_cameraTarget.z
              << "), radius=" << radius
              << ", fit distance=" << fitDistance
              << ", user minimum=" << (m_config.cameraDistance > 0.0f ? m_config.cameraDistance : 0.0f)
              << ", orbit distance=" << m_cameraOrbitDistance
              << ", animation samples=" << cameraFitAnimationSamples << "\n";

    initializeFreeCameraFromFit();
    reportStartupProgress(progress, 1.0f, "Camera fit ready");
}

void DxrRenderer::initializeFreeCameraFromFit()
{
    sample_utilities::dxr::initializeFreeCameraFromFit(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight});
}

DirectX::XMVECTOR DxrRenderer::cameraForwardVector() const
{
    return sample_utilities::dxr::cameraForwardVector(m_cameraPitch, m_cameraYaw);
}

DirectX::XMVECTOR DxrRenderer::cameraRightVector() const
{
    return sample_utilities::dxr::cameraRightVector(m_cameraPitch, m_cameraYaw);
}

void DxrRenderer::setKeyState(WPARAM key, bool down)
{
    sample_utilities::dxr::setKeyState(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, key, down);
}

void DxrRenderer::beginMouseLook(int x, int y)
{
    sample_utilities::dxr::beginMouseLook(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, x, y);
}

void DxrRenderer::endMouseLook()
{
    sample_utilities::dxr::endMouseLook(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight});
}

void DxrRenderer::mouseMove(int x, int y)
{
    sample_utilities::dxr::mouseMove(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, x, y);
}

void DxrRenderer::updateFreeCamera(float dt)
{
    sample_utilities::dxr::updateFreeCamera(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, dt);
}

void DxrRenderer::updateCameraConstants()
{
    const DirectX::XMVECTOR eye = DirectX::XMVectorSet(
        m_cameraPosition.x, m_cameraPosition.y, m_cameraPosition.z, 1.0f);
    const DirectX::XMVECTOR w = cameraForwardVector();
    const DirectX::XMVECTOR up = DirectX::XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f);
    const DirectX::XMVECTOR u = DirectX::XMVector3Normalize(DirectX::XMVector3Cross(w, up));
    const DirectX::XMVECTOR v = DirectX::XMVector3Normalize(DirectX::XMVector3Cross(u, w));

    const float aspect = static_cast<float>(m_config.width) / static_cast<float>(m_config.height);
    const float tanY = std::tan(55.0f * 3.1415926535f / 180.0f * 0.5f);
    const float tanX = tanY * aspect;

    CameraConstants cb = {};
    DirectX::XMStoreFloat4(&cb.current.cameraPosition, eye);
    DirectX::XMStoreFloat4(&cb.current.cameraU, DirectX::XMVectorScale(u, tanX));
    DirectX::XMStoreFloat4(&cb.current.cameraV, DirectX::XMVectorScale(v, tanY));
    DirectX::XMStoreFloat4(&cb.current.cameraW, w);

    // The first rendered frame uses one camera for both projections. Later
    // frames project previousWorld through the camera that produced the history
    // image, yielding normalized-UV motion previousUv - currentUv.
    cb.previous = m_cameraHistoryInitialized
        ? m_previousCameraProjection
        : cb.current;
    cb.imageSizeAndFrame = DirectX::XMUINT4(
        m_config.width, m_config.height, m_frameCounter, m_gpuBoneCount);
    cb.visualizationAndFlags = DirectX::XMUINT4(
        m_tetColorMode ? 1u : 0u,
        0u, // reserved; all static fragment geometry uses the rest-space basis
        0u,
        0u);

    GpuBuffer& staging = m_cameraUpload[m_frameIndex];
    writeUploadBuffer(
        staging,
        &cb,
        sizeof(cb),
        "Map camera constant staging");
    recordUploadToDefault(
        m_cameraBuffer,
        m_cameraBufferState,
        staging,
        sizeof(cb),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);

    m_previousCameraProjection = cb.current;
    m_cameraHistoryInitialized = true;
}

void DxrRenderer::updateAndRender(
    const StartupProgressCallback& startupProgress)
{
    reportStartupProgress(
        startupProgress,
        0.0f,
        "Building the first TLAS and rendering the first interactive frame");
    const auto now = std::chrono::steady_clock::now();
    const float dt = std::chrono::duration<float>(now - m_lastFrameTime).count();
    m_lastFrameTime = now;
    const float previousPlaybackTime = m_playbackTime;
    if (!m_paused) m_playbackTime += dt * m_config.playbackSpeed;
    const float motionPreviousPlaybackTime = (m_frameCounter == 0) ? m_playbackTime : previousPlaybackTime;
    updateFreeCamera(dt);

    throwIfFailed(m_commandAllocators[m_frameIndex]->Reset(), "Reset frame allocator");
    throwIfFailed(m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr), "Reset frame command list");

    if (m_scene.hasSkeletalPlayback())
    {
        uploadBoneMatricesForCurrentFrame(m_playbackTime, motionPreviousPlaybackTime);
        dispatchGpuCageUpdate();
        buildOrUpdateTlasFromGpuInstances();
    }
    else
    {
        const std::vector<Vec3> animated = sampleCageVertices(m_scene, m_playbackTime);
        buildOrUpdateTlasCpuFallback(animated);
    }
    if (!m_gpuLocalAuditCompleted)
    {
        validateGpuLocalResourcePolicy();
        m_gpuLocalAuditCompleted = true;
    }
    updateCameraConstants();
    populateCommandList();

    throwIfFailed(m_commandList->Close(), "Close frame command list");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1, lists);
    throwIfFailed(m_swapChain->Present(m_config.vsync ? 1 : 0, 0), "Present");
    ++m_frameCounter;
    moveToNextFrame(mapStartupProgress(startupProgress, 0.72f, 0.99f));
    reportStartupProgress(
        startupProgress,
        1.0f,
        "First interactive frame rendered");
}

void DxrRenderer::populateCommandList()
{
    m_commandList->SetPipelineState1(m_rtStateObject.Get());
    m_commandList->SetComputeRootSignature(m_globalRootSignature.Get());
    ID3D12DescriptorHeap* heaps[] = { m_uavHeap.Get() };
    m_commandList->SetDescriptorHeaps(1, heaps);
    m_commandList->SetComputeRootShaderResourceView(0, m_tlasResult.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootDescriptorTable(1, m_uavHeap->GetGPUDescriptorHandleForHeapStart());
    m_commandList->SetComputeRootConstantBufferView(2, m_cameraBuffer.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(3, m_gpuMicroMeshRanges.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(4, m_gpuMicroMeshIndices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(5, m_gpuMicroMeshNormals.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(6, m_gpuMicroMeshInfluenceRanges.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(7, m_gpuMicroMeshInfluences.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(8, m_gpuBoneMatrices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(9, m_gpuTetRenderModes.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(10, m_gpuMicroSkinnedNormals.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(11, m_gpuPrevMicroSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(12, m_gpuTets.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(13, m_gpuSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(14, m_gpuPrevSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(15, m_gpuMicroMeshColors.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(16, m_gpuMaterials.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(17, m_gpuMicroMeshTexcoords.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(18, m_gpuMicroMeshTangents.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(19, m_gpuMicroReferenceLocalVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        20,
        m_gpuMicroSkinnedVertices.resource
            ? m_gpuMicroSkinnedVertices.resource->GetGPUVirtualAddress()
            : m_gpuMicroBindWorldVertices.resource->GetGPUVirtualAddress());
    D3D12_GPU_DESCRIPTOR_HANDLE normalTextureTable =
        m_uavHeap->GetGPUDescriptorHandleForHeapStart();
    normalTextureTable.ptr += static_cast<UINT64>(2u) * m_uavDescriptorSize;
    m_commandList->SetComputeRootDescriptorTable(21, normalTextureTable);
    m_commandList->SetComputeRootShaderResourceView(
        22,
        m_gpuMicroSkinnedTangents.resource->GetGPUVirtualAddress());

    // Match createShaderTable(): each sub-table start, not only each shader
    // record, must be 64-byte shader-table aligned.
    const uint64_t stride = alignTo(
        D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES,
        D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT);
    const D3D12_GPU_VIRTUAL_ADDRESS sbt = m_shaderTable.resource->GetGPUVirtualAddress();

    D3D12_DISPATCH_RAYS_DESC dispatch = {};
    dispatch.RayGenerationShaderRecord.StartAddress = sbt;
    dispatch.RayGenerationShaderRecord.SizeInBytes = stride;
    dispatch.MissShaderTable.StartAddress = sbt + stride;
    dispatch.MissShaderTable.SizeInBytes = 2 * stride;
    dispatch.MissShaderTable.StrideInBytes = stride;
    dispatch.HitGroupTable.StartAddress = sbt + 3 * stride;
    dispatch.HitGroupTable.SizeInBytes = stride;
    dispatch.HitGroupTable.StrideInBytes = stride;
    dispatch.Width = m_config.width;
    dispatch.Height = m_config.height;
    dispatch.Depth = 1;
    m_commandList->DispatchRays(&dispatch);

    D3D12_RESOURCE_BARRIER barriers[4] = {};
    barriers[0] = uavBarrier(m_outputTexture.Get());
    barriers[1] = uavBarrier(m_motionVectorTexture.Get());
    barriers[2] = transitionBarrier(m_outputTexture.Get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_COPY_SOURCE);
    barriers[3] = transitionBarrier(m_renderTargets[m_frameIndex].Get(), D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST);
    m_commandList->ResourceBarrier(4, barriers);
    m_commandList->CopyResource(m_renderTargets[m_frameIndex].Get(), m_outputTexture.Get());
    D3D12_RESOURCE_BARRIER after[2] = {};
    after[0] = transitionBarrier(m_renderTargets[m_frameIndex].Get(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT);
    after[1] = transitionBarrier(m_outputTexture.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    m_commandList->ResourceBarrier(2, after);
}

void DxrRenderer::moveToNextFrame(
    const StartupProgressCallback& startupProgress)
{
    const uint64_t currentFence = m_fenceValues[m_frameIndex] + 1;
    throwIfFailed(m_commandQueue->Signal(m_fence.Get(), currentFence), "Signal fence");
    m_fenceValues[m_frameIndex] = currentFence;

    // This sample keeps resource lifetime rules simple by waiting for the frame
    // to finish before reusing per-frame staging buffers. A production
    // renderer would use independently fenced upload rings.
    if (m_fence->GetCompletedValue() < currentFence)
    {
        throwIfFailed(m_fence->SetEventOnCompletion(currentFence, m_fenceEvent), "SetEventOnCompletion");
        if (startupProgress)
        {
            waitForStartupFenceEvent(
                currentFence,
                startupProgress,
                0.50f,
                "Waiting for GPU completion of the first interactive frame");
        }
        else
        {
            WaitForSingleObject(m_fenceEvent, INFINITE);
        }
    }

    if (m_device)
        throwIfFailed(m_device->GetDeviceRemovedReason(), "D3D12 device removed after frame fence");

    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void DxrRenderer::waitForStartupFenceEvent(
    uint64_t fenceValue,
    const StartupProgressCallback& startupProgress,
    float progressValue,
    const char* status)
{
    // Keep the UI thread responsive during initialization without
    // changing steady-state frame synchronization. Each short timeout invokes
    // the existing callback, whose Win32 implementation pumps pending messages.
    constexpr DWORD StartupFenceHeartbeatMilliseconds = 16u;
    const auto drainByFencePolling = [&]()
    {
        // If the Win32 event wait itself fails, the submitted command list may
        // still reference renderer resources. Poll the D3D12 fence directly so
        // constructor/frame unwinding remains lifetime-safe. A removed device
        // cannot continue using those resources and must break the poll.
        for (;;)
        {
            const uint64_t completedValue = m_fence->GetCompletedValue();
            if (completedValue == std::numeric_limits<uint64_t>::max())
            {
                if (m_device)
                {
                    throwIfFailed(
                        m_device->GetDeviceRemovedReason(),
                        "D3D12 device removed while draining startup GPU work");
                }
                throw std::runtime_error(
                    "D3D12 startup fence became invalid while draining GPU work.");
            }
            if (completedValue >= fenceValue) return;
            if (m_device)
            {
                throwIfFailed(
                    m_device->GetDeviceRemovedReason(),
                    "D3D12 device removed while draining startup GPU work");
            }
            Sleep(1u);
        }
    };
    for (;;)
    {
        const DWORD result = WaitForSingleObject(
            m_fenceEvent,
            StartupFenceHeartbeatMilliseconds);
        if (result == WAIT_OBJECT_0) break;
        if (result == WAIT_FAILED)
        {
            const DWORD waitError = GetLastError();
            drainByFencePolling();
            throw std::runtime_error(
                "WaitForSingleObject failed during startup GPU synchronization "
                "(Win32 error " + std::to_string(waitError) + ").");
        }
        if (result != WAIT_TIMEOUT)
        {
            drainByFencePolling();
            throw std::runtime_error("Unexpected startup GPU fence wait result.");
        }

        if (m_device)
        {
            throwIfFailed(
                m_device->GetDeviceRemovedReason(),
                "D3D12 device removed during startup GPU synchronization");
        }
        try
        {
            reportStartupProgress(startupProgress, progressValue, status);
        }
        catch (...)
        {
            // A Close/Escape heartbeat intentionally throws out of startup.
            // Drain the already-submitted GPU work before any constructor or
            // frame-local resources can unwind, then preserve the original
            // cancellation/error for the application.
            drainByFencePolling();
            throw;
        }
    }
}

void DxrRenderer::waitForGpuDuringStartup(
    const StartupProgressCallback& startupProgress,
    float progressValue,
    const char* status)
{
    if (!m_commandQueue || !m_fence) return;
    if (!startupProgress)
    {
        // Non-UI callers retain the original blocking synchronization path.
        waitForGpu();
        return;
    }
    const uint64_t fenceToWait = m_fenceValues[m_frameIndex] + 1u;
    throwIfFailed(
        m_commandQueue->Signal(m_fence.Get(), fenceToWait),
        "Signal startup fence wait");
    m_fenceValues[m_frameIndex] = fenceToWait;
    throwIfFailed(
        m_fence->SetEventOnCompletion(fenceToWait, m_fenceEvent),
        "SetEventOnCompletion startup wait");
    waitForStartupFenceEvent(
        fenceToWait,
        startupProgress,
        progressValue,
        status);
    if (m_device)
    {
        throwIfFailed(
            m_device->GetDeviceRemovedReason(),
            "D3D12 device removed while waiting for startup GPU work");
    }
}

void DxrRenderer::waitForGpu()
{
    if (!m_commandQueue || !m_fence) return;
    const uint64_t fenceToWait = m_fenceValues[m_frameIndex] + 1;
    throwIfFailed(m_commandQueue->Signal(m_fence.Get(), fenceToWait), "Signal fence wait");
    m_fenceValues[m_frameIndex] = fenceToWait;
    throwIfFailed(m_fence->SetEventOnCompletion(fenceToWait, m_fenceEvent), "SetEventOnCompletion wait");
    WaitForSingleObject(m_fenceEvent, INFINITE);
    if (m_device)
        throwIfFailed(m_device->GetDeviceRemovedReason(), "D3D12 device removed while waiting for GPU");
}
