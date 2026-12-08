// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Contains the DirectX Raytracing implementation. It builds one static BLAS per
// TetCageBuilder mini-mesh, keeps cage keyframes on the GPU, runs compute shaders
// to tween cage vertices and emit DXR instance descriptors, rebuilds the TLAS,
// dispatches DXR 1.0 shaders, and presents the color target. The closest-hit
// shader also writes TAA-style normalized-UV motion as previousUv - currentUv.
// -----------------------------------------------------------------------------
#include "DxrRenderer.h"
#include "GltfNormalMap.h"

#include <d3d12.h>
#include <dxcapi.h>
#include <objbase.h>
#include <wincodec.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace tetdxr
{
namespace
{
    constexpr uint32_t DescriptorOutputUav = 0;
    constexpr uint32_t DescriptorMotionVectorUav = 1;
    constexpr uint32_t DescriptorColorSrv = 2;
    constexpr uint32_t DescriptorTlasSrv = 3;
    constexpr uint32_t DescriptorShadingMeshInfoSrv = 4;
    constexpr uint32_t DescriptorShadingIndexSrv = 5;
    constexpr uint32_t DescriptorNormalSrv = 6;
    constexpr uint32_t DescriptorTetIndexSrv = 7;
    constexpr uint32_t DescriptorCurrentCageSrv = 8;
    constexpr uint32_t DescriptorPreviousCageSrv = 9;
    constexpr uint32_t DescriptorShadingPositionSrv = 10;
    constexpr uint32_t DescriptorTangentSrv = 11;
    constexpr uint32_t DescriptorTexcoordSrv = 12;
    constexpr uint32_t DescriptorVertexColorSrv = 13;
    constexpr uint32_t DescriptorTriangleShadingSrv = 14;
    constexpr uint32_t DescriptorMaterialSrv = 15;
    constexpr uint32_t DescriptorNormalTextureBegin = 16;
    constexpr uint32_t DescriptorCount = DescriptorNormalTextureBegin + 64u;

    struct DecodedNormalMap
    {
        std::vector<NormalMapMipLevel> mips;
    };

    class ScopedComApartment
    {
    public:
        ScopedComApartment()
        {
            const HRESULT hr = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
            if (SUCCEEDED(hr))
                m_mustUninitialize = true;
            else if (hr != RPC_E_CHANGED_MODE)
                throwIfFailed(hr, "CoInitializeEx for WIC normal-map decode");
        }
        ~ScopedComApartment()
        {
            if (m_mustUninitialize) CoUninitialize();
        }
    private:
        bool m_mustUninitialize = false;
    };

    DecodedNormalMap decodeNormalMapPng(
        const std::wstring& path,
        const std::function<void()>& heartbeat)
    {
        ScopedComApartment apartment;
        ComPtr<IWICImagingFactory> factory;
        throwIfFailed(CoCreateInstance(
            CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
            IID_PPV_ARGS(&factory)), "Create WIC imaging factory");

        ComPtr<IWICBitmapDecoder> decoder;
        throwIfFailed(factory->CreateDecoderFromFilename(
            path.c_str(), nullptr, GENERIC_READ,
            WICDecodeMetadataCacheOnLoad, &decoder),
            "Decode external normal-map PNG");
        ComPtr<IWICBitmapFrameDecode> frame;
        throwIfFailed(decoder->GetFrame(0, &frame), "Read normal-map PNG frame");

        UINT width = 0;
        UINT height = 0;
        throwIfFailed(frame->GetSize(&width, &height), "Read normal-map PNG dimensions");
        if (width == 0u || height == 0u || width > 16384u || height > 16384u)
            throw std::runtime_error("External normal-map PNG has unsupported dimensions.");
        const uint64_t byteCount = static_cast<uint64_t>(width) * height * 4u;
        if (byteCount > std::numeric_limits<UINT>::max())
            throw std::runtime_error("External normal-map PNG is too large for WIC CopyPixels.");

        ComPtr<IWICFormatConverter> converter;
        throwIfFailed(factory->CreateFormatConverter(&converter), "Create WIC normal-map converter");
        throwIfFailed(converter->Initialize(
            frame.Get(), GUID_WICPixelFormat32bppRGBA,
            WICBitmapDitherTypeNone, nullptr, 0.0,
            WICBitmapPaletteTypeCustom),
            "Convert normal-map PNG to raw linear RGBA8");

        DecodedNormalMap decoded;
        NormalMapMipLevel mip0;
        mip0.width = width;
        mip0.height = height;
        mip0.rgba.resize(static_cast<size_t>(byteCount));
        throwIfFailed(converter->CopyPixels(
            nullptr, width * 4u, static_cast<UINT>(byteCount), mip0.rgba.data()),
            "Read raw normal-map PNG pixels");
        decoded.mips.push_back(std::move(mip0));
        if (heartbeat) heartbeat();

        // Build a complete normal-aware mip chain. The portable helper performs
        // coverage-weighted reduction so NPOT final rows/columns are retained.
        while (decoded.mips.back().width > 1u || decoded.mips.back().height > 1u)
        {
            decoded.mips.push_back(buildNormalAwareMipLevel(decoded.mips.back(), heartbeat));
        }
        return decoded;
    }

    std::wstring shaderPath(const wchar_t* fileName)
    {
        // The sample's default working directory can be either the project root
        // or the executable directory. Try the project-local shader location first.
        const std::filesystem::path local = std::filesystem::path(L"TetCageDxrSample") / L"shaders" / fileName;
        if (std::filesystem::exists(local))
        {
            return local.wstring();
        }
        const std::filesystem::path sibling = std::filesystem::path(L"shaders") / fileName;
        return sibling.wstring();
    }

    D3D12_CPU_DESCRIPTOR_HANDLE offsetCpu(D3D12_CPU_DESCRIPTOR_HANDLE h, uint32_t index, uint32_t size)
    {
        h.ptr += static_cast<SIZE_T>(index) * size;
        return h;
    }

    D3D12_GPU_DESCRIPTOR_HANDLE offsetGpu(D3D12_GPU_DESCRIPTOR_HANDLE h, uint32_t index, uint32_t size)
    {
        h.ptr += static_cast<UINT64>(index) * size;
        return h;
    }

    D3D12_RESOURCE_DESC outputTextureDesc(int width, int height, DXGI_FORMAT format)
    {
        D3D12_RESOURCE_DESC desc = {};
        desc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        desc.Alignment = 0;
        desc.Width = static_cast<UINT64>(width);
        desc.Height = static_cast<UINT>(height);
        desc.DepthOrArraySize = 1;
        desc.MipLevels = 1;
        desc.Format = format;
        desc.SampleDesc.Count = 1;
        desc.SampleDesc.Quality = 0;
        desc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
        desc.Flags = D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;
        return desc;
    }

    Matrix3x4 makeGeometryTranslationForRestV0(const TetScene& scene, int tetIndex)
    {
        if (tetIndex < 0 || static_cast<size_t>(tetIndex) >= scene.restTransformsByTet.size())
        {
            return translationMatrix({ 0, 0, 0 });
        }
        const Float3 v0 = scene.restTransformsByTet[static_cast<size_t>(tetIndex)].restV0;
        // This is one of the key details requested by the user and described by
        // the paper's instance-transform variant: the BLAS is built in a local
        // coordinate system with rest_v0 removed. Rather than permanently modifying
        // the CPU vertex data, the sample uses the DXR geometry transform on the
        // triangle geometry description.
        return translationMatrix({ -v0.x, -v0.y, -v0.z });
    }

    bool samePose(const CagePlaybackPose& a, const CagePlaybackPose& b)
    {
        return a.frame0 == b.frame0 &&
               a.frame1 == b.frame1 &&
               std::fabs(a.alpha - b.alpha) < 1.0e-7f;
    }
}


void DxrRenderer::initialize(
    D3D12Context* context,
    TetScene scene,
    int width,
    int height,
    const StartupProgressCallback& progress)
{
    m_context = context;
    m_scene = std::move(scene);
    m_width = width;
    m_height = height;
    m_cameraHistoryInitialized = false;

    if (progress) progress(59, L"Building static DXR bottom-level acceleration structures...");
    buildStaticBlases(progress);
    if (progress) progress(72, L"Uploading normal maps and building normal-aware mip chains...");
    createNormalMapResources(progress);
    if (progress) progress(78, L"Allocating top-level acceleration-structure resources...");
    createTlasResources();

    // Record every remaining immutable CPU-to-GPU upload into one startup
    // command list. The UPLOAD resources are kept alive only until the fence
    // completes; all shader-visible destinations remain in DEFAULT heaps.
    m_context->beginCommands();
    std::vector<ComPtr<ID3D12Resource>> initializationUploadStagingBuffers;
    if (progress) progress(80, L"Uploading cage keyframes and instance-build buffers...");
    createInstanceBuildBuffers(initializationUploadStagingBuffers);
    if (progress) progress(83, L"Compiling GPU cage and instance compute shaders...");
    createInstanceBuildPipeline();
    if (progress) progress(87, L"Creating the DXR global root signature...");
    createGlobalRootSignature();
    if (progress) progress(89, L"Compiling raytracing shaders and creating the DXR pipeline...");
    createRaytracingPipeline();
    if (progress) progress(93, L"Creating ray-generation, miss, and hit-group shader tables...");
    createShaderTable(initializationUploadStagingBuffers);
    if (progress) progress(95, L"Creating render and motion-vector output buffers...");
    createOutputResources();
    if (progress) progress(96, L"Uploading geometry, material, and shading buffers...");
    createSceneBuffers(progress, initializationUploadStagingBuffers);
    m_context->executeAndWait();
    initializationUploadStagingBuffers.clear();
    if (progress) progress(98, L"Creating GPU resource descriptors...");
    updateDescriptors();
    validateGpuLocalResourcePolicy();
    if (progress) progress(99, L"DXR renderer resources are ready.");
}

void DxrRenderer::resize(int width, int height)
{
    if (width <= 0 || height <= 0)
    {
        return;
    }
    m_width = width;
    m_height = height;
    m_cameraHistoryInitialized = false;
    createOutputResources();
    updateDescriptors();
}

ComPtr<ID3D12Resource> DxrRenderer::createDefaultBufferWithDataRecorded(
    const void* data,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState,
    std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers,
    D3D12_RESOURCE_FLAGS flags,
    const wchar_t* name)
{
    const uint64_t byteCount = std::max<uint64_t>(size, 1u);
    ComPtr<ID3D12Resource> destination = createBuffer(
        m_context->device(),
        byteCount,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST,
        flags,
        name);
    ComPtr<ID3D12Resource> staging = createBuffer(
        m_context->device(),
        byteCount,
        D3D12_HEAP_TYPE_UPLOAD,
        D3D12_RESOURCE_STATE_GENERIC_READ,
        D3D12_RESOURCE_FLAG_NONE,
        L"Transient upload staging");
    if (size != 0u)
    {
        writeUploadBuffer(staging.Get(), data, size, "Map startup upload staging buffer");
    }
    else
    {
        const uint8_t zero = 0u;
        writeUploadBuffer(staging.Get(), &zero, sizeof(zero), "Map dummy startup upload staging buffer");
    }
    m_context->commandList()->CopyBufferRegion(
        destination.Get(), 0u, staging.Get(), 0u, byteCount);
    if (finalState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        const D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            destination.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            finalState);
        m_context->commandList()->ResourceBarrier(1u, &barrier);
    }
    uploadStagingBuffers.push_back(std::move(staging));
    return destination;
}

void DxrRenderer::writeUploadBuffer(
    ID3D12Resource* uploadBuffer,
    const void* data,
    uint64_t size,
    const char* context)
{
    if (!uploadBuffer)
        throw std::runtime_error(std::string(context) + ": upload buffer is null.");
    if (size != 0u && data == nullptr)
        throw std::runtime_error(std::string(context) + ": non-empty upload has null source data.");
    if (size > uploadBuffer->GetDesc().Width)
        throw std::runtime_error(std::string(context) + ": upload exceeds the buffer size.");

    D3D12_HEAP_PROPERTIES properties = {};
    D3D12_HEAP_FLAGS heapFlags = D3D12_HEAP_FLAG_NONE;
    throwIfFailed(
        uploadBuffer->GetHeapProperties(&properties, &heapFlags),
        "GetHeapProperties(upload buffer)");
    if (properties.Type != D3D12_HEAP_TYPE_UPLOAD)
        throw std::runtime_error(std::string(context) + ": destination is not an UPLOAD heap.");

    void* destination = nullptr;
    const D3D12_RANGE noRead = { 0u, 0u };
    throwIfFailed(uploadBuffer->Map(0u, &noRead, &destination), context);
    if (size != 0u)
        std::memcpy(destination, data, static_cast<size_t>(size));
    const D3D12_RANGE written = { 0u, static_cast<SIZE_T>(size) };
    uploadBuffer->Unmap(0u, &written);
}

void DxrRenderer::recordUploadToDefault(
    ID3D12Resource* destination,
    D3D12_RESOURCE_STATES& destinationState,
    ID3D12Resource* uploadBuffer,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState)
{
    if (!destination || !uploadBuffer)
        throw std::runtime_error("Per-frame upload source or destination is null.");
    if (size > destination->GetDesc().Width || size > uploadBuffer->GetDesc().Width)
        throw std::runtime_error("Per-frame upload exceeds its source or destination buffer.");

    D3D12_HEAP_PROPERTIES destinationProperties = {};
    D3D12_HEAP_PROPERTIES uploadProperties = {};
    D3D12_HEAP_FLAGS heapFlags = D3D12_HEAP_FLAG_NONE;
    throwIfFailed(destination->GetHeapProperties(&destinationProperties, &heapFlags),
        "GetHeapProperties(per-frame DEFAULT destination)");
    throwIfFailed(uploadBuffer->GetHeapProperties(&uploadProperties, &heapFlags),
        "GetHeapProperties(per-frame UPLOAD staging)");
    if (destinationProperties.Type != D3D12_HEAP_TYPE_DEFAULT ||
        uploadProperties.Type != D3D12_HEAP_TYPE_UPLOAD)
    {
        throw std::runtime_error("Per-frame upload must copy from UPLOAD staging into a DEFAULT buffer.");
    }

    ID3D12GraphicsCommandList4* commandList = m_context->commandList();
    if (destinationState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        const D3D12_RESOURCE_BARRIER toCopy = transitionBarrier(
            destination, destinationState, D3D12_RESOURCE_STATE_COPY_DEST);
        commandList->ResourceBarrier(1u, &toCopy);
    }
    commandList->CopyBufferRegion(destination, 0u, uploadBuffer, 0u, size);
    if (finalState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        const D3D12_RESOURCE_BARRIER toFinal = transitionBarrier(
            destination, D3D12_RESOURCE_STATE_COPY_DEST, finalState);
        commandList->ResourceBarrier(1u, &toFinal);
    }
    destinationState = finalState;
}

void DxrRenderer::buildStaticBlases(const StartupProgressCallback& progress)
{
    ID3D12Device5* device = m_context->device();
    ID3D12GraphicsCommandList4* cmd = m_context->commandList();
    m_context->beginCommands();

    m_blases.clear();
    m_blases.reserve(m_scene.miniMeshes.size());
    std::vector<ComPtr<ID3D12Resource>> uploadStagingBuffers;

    int lastReportedPercent = -1;
    std::wstring lastReportedStatus;
    for (size_t i = 0; i < m_scene.miniMeshes.size(); ++i)
    {
        const int percent = 59 + static_cast<int>(
            (12u * i) / std::max<size_t>(m_scene.miniMeshes.size(), 1u));
        if (progress &&
            (percent != lastReportedPercent || i == 0u || i + 1u == m_scene.miniMeshes.size()))
        {
            std::wostringstream status;
            status << L"Building static DXR BLAS " << (i + 1u)
                   << L" of " << m_scene.miniMeshes.size() << L"...";
            lastReportedStatus = status.str();
            progress(percent, lastReportedStatus);
            lastReportedPercent = percent;
        }
        else if (progress && (i % 256u) == 0u)
        {
            // Keep the already-painted startup window responsive without
            // forcing another progress-bar repaint for every mini-mesh.
            progress(lastReportedPercent, lastReportedStatus);
        }
        const MiniMesh& mesh = m_scene.miniMeshes[i];
        if (mesh.positions.empty() || mesh.indices.empty())
        {
            continue;
        }

        BlasRecord blas;
        blas.tetIndex = mesh.tetIndex;
        blas.miniMeshIndex = static_cast<uint32_t>(i);
        blas.vertexCount = static_cast<uint32_t>(mesh.positions.size());
        blas.indexCount = static_cast<uint32_t>(mesh.indices.size());
        blas.vertexBuffer = createDefaultBufferWithDataRecorded(
            mesh.positions.data(),
            sizeof(Float3) * mesh.positions.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            uploadStagingBuffers,
            D3D12_RESOURCE_FLAG_NONE,
            L"MiniMesh vertices");
        blas.indexBuffer = createDefaultBufferWithDataRecorded(
            mesh.indices.data(),
            sizeof(uint32_t) * mesh.indices.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            uploadStagingBuffers,
            D3D12_RESOURCE_FLAG_NONE,
            L"MiniMesh indices");

        const Matrix3x4 geomTransform = makeGeometryTranslationForRestV0(m_scene, mesh.tetIndex);
        blas.geometryTransformBuffer = createDefaultBufferWithDataRecorded(
            &geomTransform.m[0][0],
            sizeof(float) * 12u,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            uploadStagingBuffers,
            D3D12_RESOURCE_FLAG_NONE,
            L"BLAS geometry transform (-rest_v0)");

        D3D12_RAYTRACING_GEOMETRY_DESC geom = {};
        geom.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
        // Keep any-hit enabled so source glTF doubleSided can control primary
        // visibility per material. The any-hit shader only performs a cheap
        // back-face rejection; normal textures remain fully opaque.
        geom.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_NONE;
        geom.Triangles.Transform3x4 = blas.geometryTransformBuffer->GetGPUVirtualAddress();
        geom.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;
        geom.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
        geom.Triangles.IndexCount = blas.indexCount;
        geom.Triangles.VertexCount = blas.vertexCount;
        geom.Triangles.IndexBuffer = blas.indexBuffer->GetGPUVirtualAddress();
        geom.Triangles.VertexBuffer.StartAddress = blas.vertexBuffer->GetGPUVirtualAddress();
        geom.Triangles.VertexBuffer.StrideInBytes = sizeof(Float3);

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
        inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
        inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
        inputs.NumDescs = 1;
        inputs.pGeometryDescs = &geom;
        inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO prebuild = {};
        device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &prebuild);
        if (prebuild.ResultDataMaxSizeInBytes == 0)
        {
            throw std::runtime_error("DXR returned an empty static BLAS prebuild result.");
        }

        blas.scratch = createBuffer(
            device,
            alignTo(prebuild.ScratchDataSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT),
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
            L"BLAS scratch");
        blas.result = createBuffer(
            device,
            alignTo(prebuild.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT),
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
            L"BLAS result");

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
        build.Inputs = inputs;
        build.ScratchAccelerationStructureData = blas.scratch->GetGPUVirtualAddress();
        build.DestAccelerationStructureData = blas.result->GetGPUVirtualAddress();

        cmd->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
        D3D12_RESOURCE_BARRIER barrier = uavBarrier(blas.result.Get());
        cmd->ResourceBarrier(1, &barrier);

        m_blases.push_back(std::move(blas));
    }

    std::function<void()> waitHeartbeat;
    if (progress)
    {
        waitHeartbeat = [&progress]()
        {
            progress(70, L"Waiting for GPU BLAS construction to complete...");
        };
    }
    m_context->executeAndWait(waitHeartbeat);
    uploadStagingBuffers.clear();
    // Static BLAS build inputs and scratch are no longer referenced after the
    // startup fence. Release them instead of retaining redundant GPU memory.
    for (BlasRecord& blas : m_blases)
    {
        blas.vertexBuffer.Reset();
        blas.indexBuffer.Reset();
        blas.geometryTransformBuffer.Reset();
        blas.scratch.Reset();
    }
    if (progress) progress(71, L"Static DXR BLAS builds complete.");
    if (m_blases.empty())
    {
        throw std::runtime_error("No BLAS records were built from the mini-mesh OBJ.");
    }
}

void DxrRenderer::createNormalMapResources(const StartupProgressCallback& progress)
{
    m_normalMapTextures.clear();
    const auto& images = m_scene.gltfMaterials.images;
    if (images.empty())
        return;
    if (images.size() > MaxNormalMapTextures)
        throw std::runtime_error("The source GLB references more normal maps than this sample supports.");

    ID3D12Device5* device = m_context->device();
    ID3D12GraphicsCommandList4* commandList = m_context->commandList();
    std::vector<ComPtr<ID3D12Resource>> uploads;
    uploads.reserve(images.size());
    m_normalMapTextures.reserve(images.size());
    m_context->beginCommands();

    for (size_t imageIndex = 0; imageIndex < images.size(); ++imageIndex)
    {
        if (progress)
        {
            const int percent = 72 + static_cast<int>((5u * imageIndex) / images.size());
            std::wostringstream status;
            status << L"Decoding and uploading normal map " << (imageIndex + 1u)
                   << L" of " << images.size() << L"...";
            progress(percent, status.str());
        }
        const GltfNormalMapImage& image = images[imageIndex];
        const int imageProgress = 72 + static_cast<int>((5u * imageIndex) / images.size());
        const std::wstring heartbeatStatus =
            L"Decoding and filtering normal map " + std::to_wstring(imageIndex + 1u) +
            L" of " + std::to_wstring(images.size()) + L"...";
        const DecodedNormalMap decoded = decodeNormalMapPng(
            image.canonicalPath,
            [&progress, imageProgress, &heartbeatStatus]()
            {
                if (progress) progress(imageProgress, heartbeatStatus);
            });
        if (decoded.mips.empty())
            throw std::runtime_error("External normal-map PNG produced no mip levels.");

        D3D12_RESOURCE_DESC textureDesc = {};
        textureDesc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        textureDesc.Width = decoded.mips.front().width;
        textureDesc.Height = decoded.mips.front().height;
        textureDesc.DepthOrArraySize = 1;
        textureDesc.MipLevels = static_cast<UINT16>(decoded.mips.size());
        textureDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM; // Deliberately linear, never _SRGB.
        textureDesc.SampleDesc.Count = 1;
        textureDesc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;

        ComPtr<ID3D12Resource> texture;
        const D3D12_HEAP_PROPERTIES defaultHeap = heapProperties(D3D12_HEAP_TYPE_DEFAULT);
        throwIfFailed(device->CreateCommittedResource(
            &defaultHeap, D3D12_HEAP_FLAG_NONE, &textureDesc,
            D3D12_RESOURCE_STATE_COPY_DEST, nullptr,
            IID_PPV_ARGS(&texture)), "Create linear normal-map texture");
        const std::wstring resourceName =
            L"Linear normal map: " + std::filesystem::path(image.canonicalPath).filename().wstring();
        setObjectName(texture.Get(), resourceName.c_str());

        const UINT subresourceCount = static_cast<UINT>(decoded.mips.size());
        std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> layouts(subresourceCount);
        std::vector<UINT> rowCounts(subresourceCount);
        std::vector<UINT64> rowSizes(subresourceCount);
        UINT64 totalUploadBytes = 0;
        device->GetCopyableFootprints(
            &textureDesc, 0u, subresourceCount, 0u,
            layouts.data(), rowCounts.data(), rowSizes.data(), &totalUploadBytes);
        ComPtr<ID3D12Resource> upload = createBuffer(
            device, std::max<UINT64>(totalUploadBytes, 1u),
            D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ,
            D3D12_RESOURCE_FLAG_NONE, L"Normal-map mip upload");

        uint8_t* mapped = nullptr;
        throwIfFailed(upload->Map(0, nullptr, reinterpret_cast<void**>(&mapped)),
            "Map normal-map mip upload");
        for (UINT mip = 0; mip < subresourceCount; ++mip)
        {
            const NormalMapMipLevel& source = decoded.mips[mip];
            if (rowSizes[mip] != static_cast<UINT64>(source.width) * 4u ||
                rowCounts[mip] != source.height)
            {
                upload->Unmap(0, nullptr);
                throw std::runtime_error("Unexpected D3D12 footprint for RGBA8 normal-map mip.");
            }
            uint8_t* destination = mapped + layouts[mip].Offset;
            const size_t sourceRowBytes = static_cast<size_t>(source.width) * 4u;
            for (uint32_t row = 0; row < source.height; ++row)
            {
                std::memcpy(
                    destination + static_cast<size_t>(row) * layouts[mip].Footprint.RowPitch,
                    source.rgba.data() + static_cast<size_t>(row) * sourceRowBytes,
                    sourceRowBytes);
            }
        }
        upload->Unmap(0, nullptr);

        for (UINT mip = 0; mip < subresourceCount; ++mip)
        {
            D3D12_TEXTURE_COPY_LOCATION destination = {};
            destination.pResource = texture.Get();
            destination.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
            destination.SubresourceIndex = mip;
            D3D12_TEXTURE_COPY_LOCATION source = {};
            source.pResource = upload.Get();
            source.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
            source.PlacedFootprint = layouts[mip];
            commandList->CopyTextureRegion(&destination, 0u, 0u, 0u, &source, nullptr);
        }
        D3D12_RESOURCE_BARRIER readable = transitionBarrier(
            texture.Get(), D3D12_RESOURCE_STATE_COPY_DEST,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        commandList->ResourceBarrier(1u, &readable);

        NormalMapTexture gpuTexture;
        gpuTexture.resource = texture;
        gpuTexture.width = decoded.mips.front().width;
        gpuTexture.height = decoded.mips.front().height;
        gpuTexture.mipCount = static_cast<uint32_t>(decoded.mips.size());
        m_normalMapTextures.push_back(std::move(gpuTexture));
        uploads.push_back(std::move(upload));
    }

    std::function<void()> waitHeartbeat;
    if (progress)
    {
        waitHeartbeat = [&progress]()
        {
            progress(76, L"Waiting for GPU normal-map uploads to complete...");
        };
    }
    m_context->executeAndWait(waitHeartbeat);
    if (progress) progress(77, L"Normal-map resources and mip chains ready.");
}

void DxrRenderer::createTlasResources()
{
    ID3D12Device5* device = m_context->device();
    const uint64_t instanceDescBytes = sizeof(D3D12_RAYTRACING_INSTANCE_DESC) * m_blases.size();

    // The TLAS build consumes an array of D3D12_RAYTRACING_INSTANCE_DESC values.
    // A compute shader writes the D3D12-defined layout into this default-heap UAV,
    // after which the resource is transitioned for BuildRaytracingAccelerationStructure.
    m_instanceDescBuffer = createBuffer(
        device,
        instanceDescBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
        L"GPU-built TLAS instance descriptors");
    m_instanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.NumDescs = static_cast<UINT>(m_blases.size());
    inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO prebuild = {};
    device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &prebuild);

    m_tlasScratch = createBuffer(
        device,
        alignTo(prebuild.ScratchDataSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
        L"TLAS scratch");
    m_tlasResult = createBuffer(
        device,
        alignTo(prebuild.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
        L"TLAS result");
}

void DxrRenderer::createInstanceBuildBuffers(
    std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers)
{
    ID3D12Device5* device = m_context->device();

    m_cageFrameVertexBuffers.clear();
    m_cageFrameVertexBuffers.reserve(m_scene.cageFrames.size());
    for (const TetCage& frame : m_scene.cageFrames)
    {
        m_cageFrameVertexBuffers.push_back(createDefaultBufferWithDataRecorded(
            frame.vertices.data(),
            sizeof(Float3) * frame.vertices.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            uploadStagingBuffers,
            D3D12_RESOURCE_FLAG_NONE,
            L"Tet cage keyframe vertices"));
    }

    // Two default-heap buffers store the fully tweened world-space cage poses.
    // Closest hit solves one tet coordinate in the current cage, recombines it
    // in both poses, then projects the two positions through the current and
    // previous cameras to produce TAA-style screen motion.
    const uint64_t animatedCageBytes = std::max<uint64_t>(
        1,
        static_cast<uint64_t>(m_scene.restCage.vertices.size() * sizeof(Float3)));
    for (uint32_t i = 0; i < 2; ++i)
    {
        m_animatedCageVertexBuffers[i] = createBuffer(
            device,
            animatedCageBytes,
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS,
            i == 0 ? L"Animated cage vertices A" : L"Animated cage vertices B");
        m_animatedCageStates[i] = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    }
    m_currentAnimatedCageBufferIndex = 0;
    m_previousAnimatedCageBufferIndex = 1;
    m_animatedCageInitialized = false;

    struct Uint4 { uint32_t x, y, z, w; };
    std::vector<Uint4> tetIndices;
    tetIndices.reserve(m_scene.restCage.tetrahedra.size() / 4);
    for (size_t i = 0; i + 3 < m_scene.restCage.tetrahedra.size(); i += 4)
    {
        tetIndices.push_back({
            m_scene.restCage.tetrahedra[i + 0],
            m_scene.restCage.tetrahedra[i + 1],
            m_scene.restCage.tetrahedra[i + 2],
            m_scene.restCage.tetrahedra[i + 3]
        });
    }
    m_tetIndexBuffer = createDefaultBufferWithDataRecorded(
        tetIndices.data(),
        sizeof(Uint4) * tetIndices.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_NONE,
        L"Tet index buffer for instance build CS");

    std::vector<GpuRestTransform> restTransforms(m_scene.restTransformsByTet.size());
    for (size_t i = 0; i < m_scene.restTransformsByTet.size(); ++i)
    {
        const TetPrecomputedTransform& src = m_scene.restTransformsByTet[i];
        GpuRestTransform& dst = restTransforms[i];
        dst.restV0[0] = src.restV0.x;
        dst.restV0[1] = src.restV0.y;
        dst.restV0[2] = src.restV0.z;
        dst.valid = src.valid ? 1u : 0u;
        for (int c = 0; c < 3; ++c)
        {
            dst.invRow0[c] = src.restBasisInverse.m[0][c];
            dst.invRow1[c] = src.restBasisInverse.m[1][c];
            dst.invRow2[c] = src.restBasisInverse.m[2][c];
        }
    }
    m_restTransformBuffer = createDefaultBufferWithDataRecorded(
        restTransforms.data(),
        sizeof(GpuRestTransform) * restTransforms.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_NONE,
        L"Rest tet inverse bases for instance build CS");

    std::vector<GpuInstanceInfo> instanceInfo(m_blases.size());
    for (size_t i = 0; i < m_blases.size(); ++i)
    {
        const uint64_t address = m_blases[i].result->GetGPUVirtualAddress();
        instanceInfo[i].tetIndex = static_cast<uint32_t>(std::max(m_blases[i].tetIndex, 0));
        instanceInfo[i].accelerationStructureLo = static_cast<uint32_t>(address & 0xFFFFFFFFull);
        instanceInfo[i].accelerationStructureHi = static_cast<uint32_t>(address >> 32);
        instanceInfo[i].instanceId = static_cast<uint32_t>(i);
    }
    m_instanceInfoBuffer = createDefaultBufferWithDataRecorded(
        instanceInfo.data(),
        sizeof(GpuInstanceInfo) * instanceInfo.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_NONE,
        L"BLAS address and tet index table");

    m_instanceBuildConstantsBuffer = createBuffer(
        device,
        alignTo(sizeof(InstanceBuildConstants), 256),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST,
        D3D12_RESOURCE_FLAG_NONE,
        L"Instance build constants");
    m_instanceBuildConstantsState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (ComPtr<ID3D12Resource>& staging : m_instanceBuildConstantsUpload)
    {
        staging = createBuffer(
            device,
            alignTo(sizeof(InstanceBuildConstants), 256),
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ,
            D3D12_RESOURCE_FLAG_NONE,
            L"Instance build constants staging");
    }
}

void DxrRenderer::createInstanceBuildPipeline()
{
    // One compute root signature is shared by two small compute passes:
    //   BuildAnimatedCageCS    : frame0/frame1 cage vertices -> current tweened cage UAV.
    //   BuildInstanceDescsCS   : current tweened cage -> D3D12_RAYTRACING_INSTANCE_DESC UAV.
    // The two-pass layout is intentional. A single compute dispatch has no global
    // synchronization point between thread groups, so the instance-desc pass must
    // not read cage vertices that are being written by other groups in the same
    // dispatch.
    D3D12_ROOT_PARAMETER params[9] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
    params[0].Descriptor.ShaderRegister = 0;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    for (UINT i = 1; i <= 6; ++i)
    {
        params[i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        params[i].Descriptor.ShaderRegister = i - 1;
        params[i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }

    params[7].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
    params[7].Descriptor.ShaderRegister = 0;
    params[7].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[8].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
    params[8].Descriptor.ShaderRegister = 1;
    params[8].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    D3D12_ROOT_SIGNATURE_DESC desc = {};
    desc.NumParameters = static_cast<UINT>(std::size(params));
    desc.pParameters = params;
    desc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> blob;
    ComPtr<ID3DBlob> error;
    HRESULT hr = D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &blob, &error);
    if (FAILED(hr))
    {
        std::string msg = "D3D12SerializeRootSignature failed for instance-build compute shader.";
        if (error)
        {
            msg += " ";
            msg += static_cast<const char*>(error->GetBufferPointer());
        }
        throw std::runtime_error(msg);
    }

    throwIfFailed(m_context->device()->CreateRootSignature(
        0,
        blob->GetBufferPointer(),
        blob->GetBufferSize(),
        IID_PPV_ARGS(&m_instanceBuildRootSignature)),
        "CreateRootSignature(instance build)");

    ShaderCompiler compiler;
    ComPtr<IDxcBlob> tweenCs = compiler.compileShader(
        shaderPath(L"BuildInstanceDescs.hlsl"),
        L"BuildAnimatedCageCS",
        L"cs_6_0");
    ComPtr<IDxcBlob> instanceCs = compiler.compileShader(
        shaderPath(L"BuildInstanceDescs.hlsl"),
        L"BuildInstanceDescsCS",
        L"cs_6_0");

    D3D12_COMPUTE_PIPELINE_STATE_DESC pso = {};
    pso.pRootSignature = m_instanceBuildRootSignature.Get();
    pso.CS.pShaderBytecode = tweenCs->GetBufferPointer();
    pso.CS.BytecodeLength = tweenCs->GetBufferSize();
    throwIfFailed(m_context->device()->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_tweenCagePso)),
        "CreateComputePipelineState(animated cage tween)");

    pso.CS.pShaderBytecode = instanceCs->GetBufferPointer();
    pso.CS.BytecodeLength = instanceCs->GetBufferSize();
    throwIfFailed(m_context->device()->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_instanceBuildPso)),
        "CreateComputePipelineState(instance build)");
}

void DxrRenderer::updateInstanceBuildConstants(const CagePlaybackPose& pose)
{
    InstanceBuildConstants constants;
    constants.instanceCount = static_cast<uint32_t>(m_blases.size());
    constants.vertexCount = static_cast<uint32_t>(m_scene.restCage.vertices.size());
    constants.alpha = std::clamp(pose.alpha, 0.0f, 1.0f);
    constants.pad0 = 0u;

    ID3D12Resource* staging =
        m_instanceBuildConstantsUpload[m_context->frameIndex()].Get();
    writeUploadBuffer(
        staging,
        &constants,
        sizeof(constants),
        "Map instance-build constant staging buffer");
    recordUploadToDefault(
        m_instanceBuildConstantsBuffer.Get(),
        m_instanceBuildConstantsState,
        staging,
        sizeof(constants),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
}

void DxrRenderer::buildAnimatedCageIntoBuffer(const CagePlaybackPose& pose, uint32_t bufferIndex)
{
    if (pose.frame0 >= m_cageFrameVertexBuffers.size() || pose.frame1 >= m_cageFrameVertexBuffers.size())
    {
        throw std::runtime_error("Playback pose references an out-of-range cage keyframe.");
    }
    if (bufferIndex >= 2 || !m_animatedCageVertexBuffers[bufferIndex])
    {
        throw std::runtime_error("Invalid animated cage buffer index.");
    }

    ID3D12GraphicsCommandList4* cmd = m_context->commandList();
    if (m_animatedCageStates[bufferIndex] != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
    {
        D3D12_RESOURCE_BARRIER toUav = transitionBarrier(
            m_animatedCageVertexBuffers[bufferIndex].Get(),
            m_animatedCageStates[bufferIndex],
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        cmd->ResourceBarrier(1, &toUav);
        m_animatedCageStates[bufferIndex] = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    }

    cmd->SetComputeRootSignature(m_instanceBuildRootSignature.Get());
    cmd->SetPipelineState(m_tweenCagePso.Get());
    cmd->SetComputeRootConstantBufferView(0, m_instanceBuildConstantsBuffer->GetGPUVirtualAddress());
    cmd->SetComputeRootShaderResourceView(1, m_cageFrameVertexBuffers[pose.frame0]->GetGPUVirtualAddress());
    cmd->SetComputeRootShaderResourceView(2, m_cageFrameVertexBuffers[pose.frame1]->GetGPUVirtualAddress());
    cmd->SetComputeRootUnorderedAccessView(8, m_animatedCageVertexBuffers[bufferIndex]->GetGPUVirtualAddress());

    const UINT groups = static_cast<UINT>((m_scene.restCage.vertices.size() + 63u) / 64u);
    if (groups > 0)
    {
        cmd->Dispatch(groups, 1, 1);
    }

    D3D12_RESOURCE_BARRIER written = uavBarrier(m_animatedCageVertexBuffers[bufferIndex].Get());
    cmd->ResourceBarrier(1, &written);
    D3D12_RESOURCE_BARRIER toSrv = transitionBarrier(
        m_animatedCageVertexBuffers[bufferIndex].Get(),
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    cmd->ResourceBarrier(1, &toSrv);
    m_animatedCageStates[bufferIndex] = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
}

void DxrRenderer::updateAnimatedCageForPose(const CagePlaybackPose& pose)
{
    if (!m_animatedCageInitialized)
    {
        // First frame: initialize both buffers to the same pose so the initial
        // motion-vector output is exactly zero rather than undefined.
        m_currentAnimatedCageBufferIndex = 0;
        m_previousAnimatedCageBufferIndex = 1;
        buildAnimatedCageIntoBuffer(pose, m_currentAnimatedCageBufferIndex);
        buildAnimatedCageIntoBuffer(pose, m_previousAnimatedCageBufferIndex);
        m_animatedCageInitialized = true;
        return;
    }

    // Subsequent frames: preserve the prior-frame buffer, write the new tweened
    // pose into the other buffer, and expose both to the raytracing shaders through SRVs.
    m_previousAnimatedCageBufferIndex = m_currentAnimatedCageBufferIndex;
    m_currentAnimatedCageBufferIndex = 1u - m_currentAnimatedCageBufferIndex;
    buildAnimatedCageIntoBuffer(pose, m_currentAnimatedCageBufferIndex);
}

void DxrRenderer::buildTlasForPose(const CagePlaybackPose& pose)
{
    if (samePose(pose, m_lastBuiltPose))
    {
        return;
    }

    if (pose.frame0 >= m_cageFrameVertexBuffers.size() || pose.frame1 >= m_cageFrameVertexBuffers.size())
    {
        throw std::runtime_error("Playback pose references an out-of-range cage keyframe.");
    }

    ID3D12GraphicsCommandList4* cmd = m_context->commandList();

    if (m_instanceDescState != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
    {
        D3D12_RESOURCE_BARRIER toUav = transitionBarrier(m_instanceDescBuffer.Get(), m_instanceDescState, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        cmd->ResourceBarrier(1, &toUav);
        m_instanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    }

    // Instance build stage. The current animated cage has already been written by
    // BuildAnimatedCageCS and transitioned to NON_PIXEL_SHADER_RESOURCE.
    cmd->SetComputeRootSignature(m_instanceBuildRootSignature.Get());
    cmd->SetPipelineState(m_instanceBuildPso.Get());
    cmd->SetComputeRootConstantBufferView(0, m_instanceBuildConstantsBuffer->GetGPUVirtualAddress());
    cmd->SetComputeRootShaderResourceView(3, m_tetIndexBuffer->GetGPUVirtualAddress());
    cmd->SetComputeRootShaderResourceView(4, m_restTransformBuffer->GetGPUVirtualAddress());
    cmd->SetComputeRootShaderResourceView(5, m_instanceInfoBuffer->GetGPUVirtualAddress());
    cmd->SetComputeRootShaderResourceView(6, m_animatedCageVertexBuffers[m_currentAnimatedCageBufferIndex]->GetGPUVirtualAddress());
    cmd->SetComputeRootUnorderedAccessView(7, m_instanceDescBuffer->GetGPUVirtualAddress());

    const UINT groups = static_cast<UINT>((m_blases.size() + 63u) / 64u);
    if (groups > 0)
    {
        cmd->Dispatch(groups, 1, 1);
    }

    D3D12_RESOURCE_BARRIER instanceUavBarrier = uavBarrier(m_instanceDescBuffer.Get());
    cmd->ResourceBarrier(1, &instanceUavBarrier);
    D3D12_RESOURCE_BARRIER instanceToBuildInput = transitionBarrier(
        m_instanceDescBuffer.Get(),
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    cmd->ResourceBarrier(1, &instanceToBuildInput);
    m_instanceDescState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.NumDescs = static_cast<UINT>(m_blases.size());
    inputs.InstanceDescs = m_instanceDescBuffer->GetGPUVirtualAddress();
    inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
    build.Inputs = inputs;
    build.ScratchAccelerationStructureData = m_tlasScratch->GetGPUVirtualAddress();
    build.DestAccelerationStructureData = m_tlasResult->GetGPUVirtualAddress();

    cmd->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
    D3D12_RESOURCE_BARRIER barrier = uavBarrier(m_tlasResult.Get());
    cmd->ResourceBarrier(1, &barrier);
    m_lastBuiltPose = pose;
}

void DxrRenderer::createGlobalRootSignature()
{
    D3D12_DESCRIPTOR_RANGE ranges[3] = {};
    ranges[0].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
    ranges[0].NumDescriptors = 2;
    ranges[0].BaseShaderRegister = 0;
    ranges[0].RegisterSpace = 0;
    ranges[0].OffsetInDescriptorsFromTableStart = 0;

    ranges[1].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    ranges[1].NumDescriptors = 14;
    ranges[1].BaseShaderRegister = 0;
    ranges[1].RegisterSpace = 0;
    ranges[1].OffsetInDescriptorsFromTableStart = 2;

    ranges[2].RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    ranges[2].NumDescriptors = MaxNormalMapTextures;
    ranges[2].BaseShaderRegister = 0;
    ranges[2].RegisterSpace = 1;
    ranges[2].OffsetInDescriptorsFromTableStart = DescriptorNormalTextureBegin;

    D3D12_ROOT_PARAMETER params[2] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    params[0].DescriptorTable.NumDescriptorRanges = 3;
    params[0].DescriptorTable.pDescriptorRanges = ranges;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
    params[1].Descriptor.ShaderRegister = 0;
    params[1].Descriptor.RegisterSpace = 0;
    params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    D3D12_ROOT_SIGNATURE_DESC desc = {};
    desc.NumParameters = 2;
    desc.pParameters = params;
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
    normalSampler.RegisterSpace = 1u;
    normalSampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    desc.NumStaticSamplers = 1;
    desc.pStaticSamplers = &normalSampler;
    desc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> blob;
    ComPtr<ID3DBlob> error;
    HRESULT hr = D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, &blob, &error);
    if (FAILED(hr))
    {
        std::string msg = "D3D12SerializeRootSignature failed.";
        if (error)
        {
            msg += " ";
            msg += static_cast<const char*>(error->GetBufferPointer());
        }
        throw std::runtime_error(msg);
    }
    throwIfFailed(m_context->device()->CreateRootSignature(
        0,
        blob->GetBufferPointer(),
        blob->GetBufferSize(),
        IID_PPV_ARGS(&m_globalRootSignature)),
        "CreateRootSignature(global)");
}

void DxrRenderer::createRaytracingPipeline()
{
    ShaderCompiler compiler;
    ComPtr<IDxcBlob> library = compiler.compileLibrary(shaderPath(L"Raytracing.hlsl"));

    const wchar_t* rayGenName = L"RayGen";
    const wchar_t* missName = L"Miss";
    const wchar_t* anyHitName = L"AnyHit";
    const wchar_t* closestHitName = L"ClosestHit";
    const wchar_t* hitGroupName = L"TriangleHitGroup";

    D3D12_EXPORT_DESC exports[4] = {};
    exports[0].Name = rayGenName;
    exports[1].Name = missName;
    exports[2].Name = closestHitName;
    exports[3].Name = anyHitName;

    D3D12_DXIL_LIBRARY_DESC dxilLib = {};
    dxilLib.DXILLibrary.pShaderBytecode = library->GetBufferPointer();
    dxilLib.DXILLibrary.BytecodeLength = library->GetBufferSize();
    dxilLib.NumExports = 4;
    dxilLib.pExports = exports;

    D3D12_HIT_GROUP_DESC hitGroup = {};
    hitGroup.Type = D3D12_HIT_GROUP_TYPE_TRIANGLES;
    hitGroup.HitGroupExport = hitGroupName;
    hitGroup.AnyHitShaderImport = anyHitName;
    hitGroup.ClosestHitShaderImport = closestHitName;

    D3D12_RAYTRACING_SHADER_CONFIG shaderConfig = {};
    shaderConfig.MaxPayloadSizeInBytes = sizeof(Float4);
    shaderConfig.MaxAttributeSizeInBytes = 2 * sizeof(float);

    const wchar_t* shaderConfigExports[] = { rayGenName, missName, hitGroupName };

    D3D12_RAYTRACING_PIPELINE_CONFIG pipelineConfig = {};
    pipelineConfig.MaxTraceRecursionDepth = 1;

    D3D12_GLOBAL_ROOT_SIGNATURE globalRootSig = {};
    globalRootSig.pGlobalRootSignature = m_globalRootSignature.Get();

    D3D12_STATE_SUBOBJECT subobjects[6] = {};
    subobjects[0].Type = D3D12_STATE_SUBOBJECT_TYPE_DXIL_LIBRARY;
    subobjects[0].pDesc = &dxilLib;
    subobjects[1].Type = D3D12_STATE_SUBOBJECT_TYPE_HIT_GROUP;
    subobjects[1].pDesc = &hitGroup;
    subobjects[2].Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_SHADER_CONFIG;
    subobjects[2].pDesc = &shaderConfig;

    D3D12_SUBOBJECT_TO_EXPORTS_ASSOCIATION association = {};
    association.pSubobjectToAssociate = &subobjects[2];
    association.NumExports = 3;
    association.pExports = shaderConfigExports;
    subobjects[3].Type = D3D12_STATE_SUBOBJECT_TYPE_SUBOBJECT_TO_EXPORTS_ASSOCIATION;
    subobjects[3].pDesc = &association;

    subobjects[4].Type = D3D12_STATE_SUBOBJECT_TYPE_GLOBAL_ROOT_SIGNATURE;
    subobjects[4].pDesc = &globalRootSig;
    subobjects[5].Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_PIPELINE_CONFIG;
    subobjects[5].pDesc = &pipelineConfig;

    D3D12_STATE_OBJECT_DESC stateObjectDesc = {};
    stateObjectDesc.Type = D3D12_STATE_OBJECT_TYPE_RAYTRACING_PIPELINE;
    stateObjectDesc.NumSubobjects = static_cast<UINT>(std::size(subobjects));
    stateObjectDesc.pSubobjects = subobjects;

    throwIfFailed(m_context->device()->CreateStateObject(&stateObjectDesc, IID_PPV_ARGS(&m_rtStateObject)),
        "CreateStateObject(DXR pipeline)");
    throwIfFailed(m_rtStateObject.As(&m_rtStateProperties), "Query ID3D12StateObjectProperties");
}

void DxrRenderer::createShaderTable(
    std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers)
{
    m_shaderRecordSize = static_cast<uint32_t>(alignTo(
        D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES,
        D3D12_RAYTRACING_SHADER_RECORD_BYTE_ALIGNMENT));

    // DXR requires each shader table section start address to be aligned to
    // D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT. The individual records are
    // only 32-byte aligned, so the sections are deliberately separated.
    m_missTableOffset = alignTo(m_shaderRecordSize, D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT);
    m_hitGroupTableOffset = alignTo(m_missTableOffset + m_shaderRecordSize, D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT);
    const uint64_t tableSize = alignTo(m_hitGroupTableOffset + m_shaderRecordSize,
        D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT);
    std::vector<uint8_t> data(static_cast<size_t>(tableSize), 0u);
    const wchar_t* names[3] = { L"RayGen", L"Miss", L"TriangleHitGroup" };
    const uint64_t offsets[3] = { 0, m_missTableOffset, m_hitGroupTableOffset };
    for (uint32_t i = 0; i < 3; ++i)
    {
        void* id = m_rtStateProperties->GetShaderIdentifier(names[i]);
        if (!id)
        {
            throw std::runtime_error("GetShaderIdentifier failed.");
        }
        std::memcpy(
            data.data() + offsets[i],
            id,
            D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES);
    }
    m_shaderTable = createDefaultBufferWithDataRecorded(
        data.data(),
        tableSize,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_NONE,
        L"DXR shader table");
}

void DxrRenderer::createOutputResources()
{
    ID3D12Device5* device = m_context->device();
    const D3D12_HEAP_PROPERTIES heap = heapProperties(D3D12_HEAP_TYPE_DEFAULT);
    const D3D12_RESOURCE_DESC desc = outputTextureDesc(m_width, m_height, m_context->backBufferFormat());
    m_outputTexture.Reset();
    throwIfFailed(device->CreateCommittedResource(
        &heap,
        D3D12_HEAP_FLAG_NONE,
        &desc,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        nullptr,
        IID_PPV_ARGS(&m_outputTexture)),
        "Create output UAV texture");
    setObjectName(m_outputTexture.Get(), L"Raytracing output texture");

    const D3D12_RESOURCE_DESC motionDesc = outputTextureDesc(m_width, m_height, DXGI_FORMAT_R32G32_FLOAT);
    m_motionVectorTexture.Reset();
    throwIfFailed(device->CreateCommittedResource(
        &heap,
        D3D12_HEAP_FLAG_NONE,
        &motionDesc,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        nullptr,
        IID_PPV_ARGS(&m_motionVectorTexture)),
        "Create motion-vector UAV texture");
    setObjectName(m_motionVectorTexture.Get(), L"TAA UV motion-vector texture");
}

void DxrRenderer::createSceneBuffers(
    const StartupProgressCallback& progress,
    std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers)
{
    std::vector<Float4> colors;
    std::vector<ShadingMeshInfo> shadingInfos;
    std::vector<uint32_t> shadingIndices;
    std::vector<Float4> shadingPositions;
    std::vector<Float4> shadingNormals;
    std::vector<Float4> shadingTangents;
    std::vector<std::array<float, 2>> shadingTexcoords;
    std::vector<Float4> shadingVertexColors;
    std::vector<GpuTriangleShading> triangleShading;

    colors.reserve(m_blases.size());
    shadingInfos.reserve(m_blases.size());

    // The closest-hit shader sees InstanceID() and PrimitiveIndex(), but it does
    // not automatically receive the vertex attributes from the BLAS build input.
    // Build compact global shading buffers so that instance i + primitive p can
    // recover current-pose TBN inputs, UVs, vertex colors, and material identity.
    size_t blasIndex = 0;
    for (const BlasRecord& blas : m_blases)
    {
        if (progress && (blasIndex % 1024u) == 0u)
        {
            progress(96, L"Uploading geometry, material, and shading buffers...");
        }
        ++blasIndex;
        if (blas.miniMeshIndex >= m_scene.miniMeshes.size())
        {
            continue;
        }
        const MiniMesh& mesh = m_scene.miniMeshes[blas.miniMeshIndex];

        Float4 c = mesh.color;
        if (c.x == 0.0f && c.y == 0.0f && c.z == 0.0f)
        {
            c = colorFromIndex(static_cast<uint32_t>(colors.size()));
        }
        colors.push_back(c);

        ShadingMeshInfo info;
        info.firstIndex = static_cast<uint32_t>(shadingIndices.size());
        info.tetIndex = static_cast<uint32_t>(std::max(mesh.tetIndex, 0));
        info.firstTriangle = static_cast<uint32_t>(triangleShading.size());
        shadingInfos.push_back(info);

        const uint32_t vertexOffset = static_cast<uint32_t>(shadingNormals.size());
        Float3 restV0{};
        if (mesh.tetIndex >= 0 &&
            static_cast<size_t>(mesh.tetIndex) < m_scene.restTransformsByTet.size())
        {
            restV0 = m_scene.restTransformsByTet[static_cast<size_t>(mesh.tetIndex)].restV0;
        }
        for (size_t vertex = 0; vertex < mesh.positions.size(); ++vertex)
        {
            // The BLAS geometry transform subtracts rest_v0. Store that same
            // object-space position so current ObjectToWorld maps fallback TBN
            // reconstruction through the current deformed tet transform.
            const Float3 localPosition = mesh.positions[vertex] - restV0;
            shadingPositions.push_back({
                localPosition.x, localPosition.y, localPosition.z, 1.0f });

            const Float3& n = mesh.normals[vertex];
            const Float3 nn = normalizeOr(n, { 0, 1, 0 });
            shadingNormals.push_back({ nn.x, nn.y, nn.z, 0.0f });
            shadingTangents.push_back(mesh.tangents[vertex]);
            shadingTexcoords.push_back(mesh.texcoords[vertex]);
            shadingVertexColors.push_back(mesh.vertexColors[vertex]);
        }
        for (const uint32_t localIndex : mesh.indices)
        {
            shadingIndices.push_back(vertexOffset + localIndex);
        }

        const size_t triangleCount = mesh.indices.size() / 3u;
        for (size_t triangle = 0; triangle < triangleCount; ++triangle)
        {
            GpuTriangleShading record;
            const int sourceMaterial = mesh.triangleMaterialIndices[triangle];
            if (sourceMaterial >= 0 &&
                static_cast<size_t>(sourceMaterial) < m_scene.gltfMaterials.materials.size())
            {
                record.materialIndex = static_cast<uint32_t>(sourceMaterial);
                const GltfNormalMapMaterial& material =
                    m_scene.gltfMaterials.materials[static_cast<size_t>(sourceMaterial)];
                if (material.normalImageIndex >= 0)
                {
                    record.tangentMode = static_cast<uint32_t>(
                        classifyNormalMapTangentMode(mesh, triangle));
                }
            }
            triangleShading.push_back(record);
        }
    }

    if (colors.empty())
    {
        colors.push_back({ 1, 1, 1, 1 });
    }
    if (shadingInfos.empty())
    {
        shadingInfos.push_back({});
    }
    if (shadingIndices.empty())
    {
        shadingIndices.push_back(0);
    }
    if (shadingNormals.empty())
    {
        shadingNormals.push_back({ 0, 1, 0, 0 });
    }
    if (shadingPositions.empty()) shadingPositions.push_back({ 0, 0, 0, 1 });
    if (shadingTangents.empty()) shadingTangents.push_back({ 1, 0, 0, 1 });
    if (shadingTexcoords.empty()) shadingTexcoords.push_back({ { 0, 0 } });
    if (shadingVertexColors.empty()) shadingVertexColors.push_back({ 1, 1, 1, 1 });
    if (triangleShading.empty()) triangleShading.push_back({});

    std::vector<GpuMaterial> materials;
    materials.reserve(m_scene.gltfMaterials.materials.size());
    for (const GltfNormalMapMaterial& source : m_scene.gltfMaterials.materials)
    {
        GpuMaterial material;
        material.baseColorFactor = source.baseColorFactor;
        material.normalScale = source.normalScale;
        if (source.doubleSided) material.flags |= 1u;
        if (source.normalImageIndex >= 0)
        {
            const size_t textureIndex = static_cast<size_t>(source.normalImageIndex);
            if (textureIndex >= m_normalMapTextures.size())
                throw std::runtime_error("Resolved glTF normal map was not uploaded to the GPU.");
            const NormalMapTexture& texture = m_normalMapTextures[textureIndex];
            material.normalTextureIndex = static_cast<uint32_t>(textureIndex);
            material.normalMipCount = texture.mipCount;
            material.normalWidth = static_cast<float>(texture.width);
            material.normalHeight = static_cast<float>(texture.height);
        }
        materials.push_back(material);
    }
    if (materials.empty()) materials.push_back({});

    const auto createStaticBuffer = [this, &uploadStagingBuffers](
        const void* data,
        uint64_t size,
        const wchar_t* name)
    {
        return createDefaultBufferWithDataRecorded(
            data,
            size,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            uploadStagingBuffers,
            D3D12_RESOURCE_FLAG_NONE,
            name);
    };
    m_colorBuffer = createStaticBuffer(colors.data(), sizeof(Float4) * colors.size(), L"Tet instance colors");
    m_shadingMeshInfoBuffer = createStaticBuffer(shadingInfos.data(), sizeof(ShadingMeshInfo) * shadingInfos.size(), L"Per-instance shading mesh info");
    m_shadingIndexBuffer = createStaticBuffer(shadingIndices.data(), sizeof(uint32_t) * shadingIndices.size(), L"Global shading vertex index buffer");
    m_shadingPositionBuffer = createStaticBuffer(shadingPositions.data(), sizeof(Float4) * shadingPositions.size(), L"Global BLAS-local shading positions");
    m_normalBuffer = createStaticBuffer(shadingNormals.data(), sizeof(Float4) * shadingNormals.size(), L"Global mini-mesh normal buffer");
    m_tangentBuffer = createStaticBuffer(shadingTangents.data(), sizeof(Float4) * shadingTangents.size(), L"Global glTF tangent buffer");
    m_texcoordBuffer = createStaticBuffer(shadingTexcoords.data(), sizeof(std::array<float, 2>) * shadingTexcoords.size(), L"Global TEXCOORD_0 buffer");
    m_vertexColorBuffer = createStaticBuffer(shadingVertexColors.data(), sizeof(Float4) * shadingVertexColors.size(), L"Global COLOR_0 buffer");
    m_triangleShadingBuffer = createStaticBuffer(triangleShading.data(), sizeof(GpuTriangleShading) * triangleShading.size(), L"Per-triangle material and tangent mode");
    m_materialBuffer = createStaticBuffer(materials.data(), sizeof(GpuMaterial) * materials.size(), L"glTF normal-map material table");

    m_cameraBuffer = createBuffer(
        m_context->device(),
        alignTo(sizeof(CameraConstants), 256),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST,
        D3D12_RESOURCE_FLAG_NONE,
        L"Camera constants");
    m_cameraBufferState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (ComPtr<ID3D12Resource>& staging : m_cameraUpload)
    {
        staging = createBuffer(
            m_context->device(),
            alignTo(sizeof(CameraConstants), 256),
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ,
            D3D12_RESOURCE_FLAG_NONE,
            L"Camera constants staging");
    }
}

void DxrRenderer::updateDescriptors()
{
    ID3D12Device5* device = m_context->device();
    if (!m_descriptorHeap)
    {
        D3D12_DESCRIPTOR_HEAP_DESC heapDesc = {};
        heapDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
        heapDesc.NumDescriptors = DescriptorCount;
        heapDesc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
        throwIfFailed(device->CreateDescriptorHeap(&heapDesc, IID_PPV_ARGS(&m_descriptorHeap)), "Create descriptor heap");
        m_srvUavDescriptorSize = device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
    }

    D3D12_CPU_DESCRIPTOR_HANDLE start = m_descriptorHeap->GetCPUDescriptorHandleForHeapStart();

    D3D12_UNORDERED_ACCESS_VIEW_DESC uav = {};
    uav.Format = m_context->backBufferFormat();
    uav.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    device->CreateUnorderedAccessView(m_outputTexture.Get(), nullptr, &uav,
        offsetCpu(start, DescriptorOutputUav, m_srvUavDescriptorSize));

    D3D12_UNORDERED_ACCESS_VIEW_DESC motionUav = {};
    motionUav.Format = DXGI_FORMAT_R32G32_FLOAT;
    motionUav.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    device->CreateUnorderedAccessView(m_motionVectorTexture.Get(), nullptr, &motionUav,
        offsetCpu(start, DescriptorMotionVectorUav, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC colorSrv = {};
    colorSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    colorSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    colorSrv.Format = DXGI_FORMAT_UNKNOWN;
    colorSrv.Buffer.FirstElement = 0;
    colorSrv.Buffer.NumElements = static_cast<UINT>(m_blases.size());
    colorSrv.Buffer.StructureByteStride = sizeof(Float4);
    device->CreateShaderResourceView(m_colorBuffer.Get(), &colorSrv,
        offsetCpu(start, DescriptorColorSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC tlasSrv = {};
    tlasSrv.ViewDimension = D3D12_SRV_DIMENSION_RAYTRACING_ACCELERATION_STRUCTURE;
    tlasSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    tlasSrv.RaytracingAccelerationStructure.Location = m_tlasResult->GetGPUVirtualAddress();
    device->CreateShaderResourceView(nullptr, &tlasSrv,
        offsetCpu(start, DescriptorTlasSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC meshInfoSrv = {};
    meshInfoSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    meshInfoSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    meshInfoSrv.Format = DXGI_FORMAT_UNKNOWN;
    meshInfoSrv.Buffer.FirstElement = 0;
    meshInfoSrv.Buffer.NumElements = static_cast<UINT>(m_blases.size());
    meshInfoSrv.Buffer.StructureByteStride = sizeof(ShadingMeshInfo);
    device->CreateShaderResourceView(m_shadingMeshInfoBuffer.Get(), &meshInfoSrv,
        offsetCpu(start, DescriptorShadingMeshInfoSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC indexSrv = {};
    indexSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    indexSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    indexSrv.Format = DXGI_FORMAT_UNKNOWN;
    indexSrv.Buffer.FirstElement = 0;
    indexSrv.Buffer.NumElements = static_cast<UINT>(m_shadingIndexBuffer->GetDesc().Width / sizeof(uint32_t));
    indexSrv.Buffer.StructureByteStride = sizeof(uint32_t);
    device->CreateShaderResourceView(m_shadingIndexBuffer.Get(), &indexSrv,
        offsetCpu(start, DescriptorShadingIndexSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC normalSrv = {};
    normalSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    normalSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    normalSrv.Format = DXGI_FORMAT_UNKNOWN;
    normalSrv.Buffer.FirstElement = 0;
    normalSrv.Buffer.NumElements = static_cast<UINT>(m_normalBuffer->GetDesc().Width / sizeof(Float4));
    normalSrv.Buffer.StructureByteStride = sizeof(Float4);
    device->CreateShaderResourceView(m_normalBuffer.Get(), &normalSrv,
        offsetCpu(start, DescriptorNormalSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC tetSrv = {};
    tetSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    tetSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    tetSrv.Format = DXGI_FORMAT_UNKNOWN;
    tetSrv.Buffer.FirstElement = 0;
    tetSrv.Buffer.NumElements = static_cast<UINT>(m_scene.restCage.tetrahedra.size() / 4);
    tetSrv.Buffer.StructureByteStride = sizeof(uint32_t) * 4u;
    device->CreateShaderResourceView(m_tetIndexBuffer.Get(), &tetSrv,
        offsetCpu(start, DescriptorTetIndexSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC cageSrv = {};
    cageSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    cageSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    cageSrv.Format = DXGI_FORMAT_UNKNOWN;
    cageSrv.Buffer.FirstElement = 0;
    cageSrv.Buffer.NumElements = static_cast<UINT>(m_scene.restCage.vertices.size());
    cageSrv.Buffer.StructureByteStride = sizeof(Float3);
    device->CreateShaderResourceView(m_animatedCageVertexBuffers[m_currentAnimatedCageBufferIndex].Get(), &cageSrv,
        offsetCpu(start, DescriptorCurrentCageSrv, m_srvUavDescriptorSize));
    device->CreateShaderResourceView(m_animatedCageVertexBuffers[m_previousAnimatedCageBufferIndex].Get(), &cageSrv,
        offsetCpu(start, DescriptorPreviousCageSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC positionSrv = normalSrv;
    positionSrv.Buffer.NumElements = static_cast<UINT>(
        m_shadingPositionBuffer->GetDesc().Width / sizeof(Float4));
    device->CreateShaderResourceView(m_shadingPositionBuffer.Get(), &positionSrv,
        offsetCpu(start, DescriptorShadingPositionSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC tangentSrv = normalSrv;
    tangentSrv.Buffer.NumElements = static_cast<UINT>(
        m_tangentBuffer->GetDesc().Width / sizeof(Float4));
    device->CreateShaderResourceView(m_tangentBuffer.Get(), &tangentSrv,
        offsetCpu(start, DescriptorTangentSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC texcoordSrv = {};
    texcoordSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    texcoordSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    texcoordSrv.Format = DXGI_FORMAT_UNKNOWN;
    texcoordSrv.Buffer.NumElements = static_cast<UINT>(
        m_texcoordBuffer->GetDesc().Width / sizeof(std::array<float, 2>));
    texcoordSrv.Buffer.StructureByteStride = sizeof(std::array<float, 2>);
    device->CreateShaderResourceView(m_texcoordBuffer.Get(), &texcoordSrv,
        offsetCpu(start, DescriptorTexcoordSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC vertexColorSrv = normalSrv;
    vertexColorSrv.Buffer.NumElements = static_cast<UINT>(
        m_vertexColorBuffer->GetDesc().Width / sizeof(Float4));
    device->CreateShaderResourceView(m_vertexColorBuffer.Get(), &vertexColorSrv,
        offsetCpu(start, DescriptorVertexColorSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC triangleSrv = {};
    triangleSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    triangleSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    triangleSrv.Format = DXGI_FORMAT_UNKNOWN;
    triangleSrv.Buffer.NumElements = static_cast<UINT>(
        m_triangleShadingBuffer->GetDesc().Width / sizeof(GpuTriangleShading));
    triangleSrv.Buffer.StructureByteStride = sizeof(GpuTriangleShading);
    device->CreateShaderResourceView(m_triangleShadingBuffer.Get(), &triangleSrv,
        offsetCpu(start, DescriptorTriangleShadingSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC materialSrv = {};
    materialSrv.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
    materialSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    materialSrv.Format = DXGI_FORMAT_UNKNOWN;
    materialSrv.Buffer.NumElements = static_cast<UINT>(
        m_materialBuffer->GetDesc().Width / sizeof(GpuMaterial));
    materialSrv.Buffer.StructureByteStride = sizeof(GpuMaterial);
    device->CreateShaderResourceView(m_materialBuffer.Get(), &materialSrv,
        offsetCpu(start, DescriptorMaterialSrv, m_srvUavDescriptorSize));

    D3D12_SHADER_RESOURCE_VIEW_DESC textureSrv = {};
    textureSrv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
    textureSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    textureSrv.Format = DXGI_FORMAT_R8G8B8A8_UNORM; // linear tangent-space vectors
    textureSrv.Texture2D.MipLevels = 1u;
    for (uint32_t slot = 0; slot < MaxNormalMapTextures; ++slot)
    {
        ID3D12Resource* resource = nullptr;
        if (slot < m_normalMapTextures.size())
        {
            resource = m_normalMapTextures[slot].resource.Get();
            textureSrv.Texture2D.MipLevels = m_normalMapTextures[slot].mipCount;
        }
        else
        {
            textureSrv.Texture2D.MipLevels = 1u;
        }
        device->CreateShaderResourceView(resource, &textureSrv,
            offsetCpu(start, DescriptorNormalTextureBegin + slot, m_srvUavDescriptorSize));
    }
}

void DxrRenderer::validateGpuLocalResourcePolicy() const
{
    size_t defaultResourceCount = 0u;
    size_t uploadStagingCount = 0u;

    const auto requireHeap = [&defaultResourceCount, &uploadStagingCount](
        const char* name,
        ID3D12Resource* resource,
        D3D12_HEAP_TYPE expected)
    {
        if (!resource)
            throw std::runtime_error(std::string("GPU-local resource audit: missing ") + name + ".");
        D3D12_HEAP_PROPERTIES properties = {};
        D3D12_HEAP_FLAGS flags = D3D12_HEAP_FLAG_NONE;
        throwIfFailed(resource->GetHeapProperties(&properties, &flags), name);
        if (properties.Type != expected)
        {
            throw std::runtime_error(
                std::string("GPU-local resource policy violation: ") + name +
                (expected == D3D12_HEAP_TYPE_DEFAULT
                    ? " is renderer-visible but is not in a DEFAULT heap."
                    : " is staging data but is not in an UPLOAD heap."));
        }
        if (expected == D3D12_HEAP_TYPE_DEFAULT)
            ++defaultResourceCount;
        else if (expected == D3D12_HEAP_TYPE_UPLOAD)
            ++uploadStagingCount;
    };
    const auto requireDefault = [&requireHeap](const char* name, ID3D12Resource* resource)
    {
        requireHeap(name, resource, D3D12_HEAP_TYPE_DEFAULT);
    };
    const auto requireUpload = [&requireHeap](const char* name, ID3D12Resource* resource)
    {
        requireHeap(name, resource, D3D12_HEAP_TYPE_UPLOAD);
    };

    requireDefault("TLAS scratch", m_tlasScratch.Get());
    requireDefault("TLAS result", m_tlasResult.Get());
    requireDefault("GPU-built TLAS instance descriptors", m_instanceDescBuffer.Get());
    requireDefault("instance-build constants", m_instanceBuildConstantsBuffer.Get());
    requireDefault("tet topology", m_tetIndexBuffer.Get());
    requireDefault("rest-tet transforms", m_restTransformBuffer.Get());
    requireDefault("BLAS address metadata", m_instanceInfoBuffer.Get());
    requireDefault("current animated cage", m_animatedCageVertexBuffers[0].Get());
    requireDefault("previous animated cage", m_animatedCageVertexBuffers[1].Get());
    for (const ComPtr<ID3D12Resource>& buffer : m_cageFrameVertexBuffers)
        requireDefault("cage keyframe", buffer.Get());
    for (const BlasRecord& blas : m_blases)
        requireDefault("static mini-mesh BLAS", blas.result.Get());

    requireDefault("shader table", m_shaderTable.Get());
    requireDefault("camera constants", m_cameraBuffer.Get());
    requireDefault("raytracing output", m_outputTexture.Get());
    requireDefault("motion-vector output", m_motionVectorTexture.Get());
    requireDefault("tet colors", m_colorBuffer.Get());
    requireDefault("shading mesh metadata", m_shadingMeshInfoBuffer.Get());
    requireDefault("shading indices", m_shadingIndexBuffer.Get());
    requireDefault("shading positions", m_shadingPositionBuffer.Get());
    requireDefault("shading normals", m_normalBuffer.Get());
    requireDefault("shading tangents", m_tangentBuffer.Get());
    requireDefault("shading texcoords", m_texcoordBuffer.Get());
    requireDefault("shading vertex colors", m_vertexColorBuffer.Get());
    requireDefault("triangle shading metadata", m_triangleShadingBuffer.Get());
    requireDefault("material table", m_materialBuffer.Get());
    for (const NormalMapTexture& texture : m_normalMapTextures)
        requireDefault("normal-map texture", texture.resource.Get());

    for (const ComPtr<ID3D12Resource>& staging : m_instanceBuildConstantsUpload)
        requireUpload("instance-build constant staging", staging.Get());
    for (const ComPtr<ID3D12Resource>& staging : m_cameraUpload)
        requireUpload("camera constant staging", staging.Get());

    std::cout
        << "GPU-local resource audit: DEFAULT renderer resources="
        << defaultResourceCount
        << ", persistent UPLOAD staging=" << uploadStagingCount
        << ". No renderer-visible buffer remains in an UPLOAD heap.\n";
}

void DxrRenderer::updateCameraConstants(const CagePlaybackPose& pose, const CameraView& camera)
{
    // Ray generation uses the current camera. Closest hit also receives the
    // previous rendered camera so it can write normalized texture-coordinate
    // motion: previousUv - currentUv. The first frame uses the current camera
    // for both projections and therefore produces zero camera motion.
    const CameraView& previous = m_cameraHistoryInitialized ? m_previousCamera : camera;

    CameraConstants constants;
    constants.eye = camera.eye;
    constants.right = camera.right;
    constants.up = camera.up;
    constants.forward = camera.forward;
    constants.aspect = camera.aspect;
    constants.tanHalfFovY = camera.tanHalfFovY;
    constants.frameIndex = static_cast<uint32_t>(pose.frame0);
    constants.instanceCount = static_cast<uint32_t>(m_blases.size());

    constants.previousEye = previous.eye;
    constants.previousRight = previous.right;
    constants.previousUp = previous.up;
    constants.previousForward = previous.forward;
    constants.previousAspect = previous.aspect;
    constants.previousTanHalfFovY = previous.tanHalfFovY;

    ID3D12Resource* staging = m_cameraUpload[m_context->frameIndex()].Get();
    writeUploadBuffer(
        staging,
        &constants,
        sizeof(constants),
        "Map camera constant staging buffer");
    recordUploadToDefault(
        m_cameraBuffer.Get(),
        m_cameraBufferState,
        staging,
        sizeof(constants),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);

    m_previousCamera = camera;
    m_cameraHistoryInitialized = true;
}

void DxrRenderer::render(
    const CagePlaybackPose& pose,
    const CameraView& camera,
    const std::function<void()>& startupWaitHeartbeat)
{
    if (!m_context || !m_rtStateObject)
    {
        return;
    }

    m_context->beginCommands();
    updateInstanceBuildConstants(pose);
    updateAnimatedCageForPose(pose);
    buildTlasForPose(pose);
    updateCameraConstants(pose, camera);
    updateDescriptors();

    ID3D12GraphicsCommandList4* cmd = m_context->commandList();
    ID3D12DescriptorHeap* heaps[] = { m_descriptorHeap.Get() };
    cmd->SetDescriptorHeaps(1, heaps);
    cmd->SetComputeRootSignature(m_globalRootSignature.Get());
    cmd->SetComputeRootDescriptorTable(0, m_descriptorHeap->GetGPUDescriptorHandleForHeapStart());
    cmd->SetComputeRootConstantBufferView(1, m_cameraBuffer->GetGPUVirtualAddress());
    cmd->SetPipelineState1(m_rtStateObject.Get());

    D3D12_DISPATCH_RAYS_DESC dispatch = {};
    const D3D12_GPU_VIRTUAL_ADDRESS sbt = m_shaderTable->GetGPUVirtualAddress();
    dispatch.RayGenerationShaderRecord.StartAddress = sbt;
    dispatch.RayGenerationShaderRecord.SizeInBytes = m_shaderRecordSize;
    dispatch.MissShaderTable.StartAddress = sbt + m_missTableOffset;
    dispatch.MissShaderTable.SizeInBytes = m_shaderRecordSize;
    dispatch.MissShaderTable.StrideInBytes = m_shaderRecordSize;
    dispatch.HitGroupTable.StartAddress = sbt + m_hitGroupTableOffset;
    dispatch.HitGroupTable.SizeInBytes = m_shaderRecordSize;
    dispatch.HitGroupTable.StrideInBytes = m_shaderRecordSize;
    dispatch.Width = static_cast<UINT>(m_width);
    dispatch.Height = static_cast<UINT>(m_height);
    dispatch.Depth = 1;
    cmd->DispatchRays(&dispatch);

    D3D12_RESOURCE_BARRIER toCopy[] = {
        transitionBarrier(m_outputTexture.Get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_STATE_COPY_SOURCE),
        transitionBarrier(m_context->currentBackBuffer(), D3D12_RESOURCE_STATE_PRESENT, D3D12_RESOURCE_STATE_COPY_DEST)
    };
    cmd->ResourceBarrier(2, toCopy);
    cmd->CopyResource(m_context->currentBackBuffer(), m_outputTexture.Get());
    D3D12_RESOURCE_BARRIER toPresent[] = {
        transitionBarrier(m_outputTexture.Get(), D3D12_RESOURCE_STATE_COPY_SOURCE, D3D12_RESOURCE_STATE_UNORDERED_ACCESS),
        transitionBarrier(m_context->currentBackBuffer(), D3D12_RESOURCE_STATE_COPY_DEST, D3D12_RESOURCE_STATE_PRESENT)
    };
    cmd->ResourceBarrier(2, toPresent);

    m_context->executeAndWait(startupWaitHeartbeat);
    m_context->present();
}
}
