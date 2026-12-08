// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Owns the skinned sample's D3D12 device-facing render state: GPU-local scene
// buffers, static and updateable mini-BLASes, TLAS instances, compute/DXR
// pipelines, frame history, and render targets. The class consumes the portable
// SceneLoader records; it does not parse glTF/OBJ or build tet cages. UPLOAD and
// READBACK resources are explicitly limited to staging and CPU result transfer.

#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#include "MathUtil.h"
#include "SampleConfig.h"
#include "SceneLoader.h"
#include "StartupProgress.h"

#include <windows.h>
#include <wrl.h>
#include <d3d12.h>
#include <dxgi1_6.h>
#include <DirectXMath.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

class DxrRenderer
{
public:
    DxrRenderer(
        HWND hwnd,
        const SampleConfig& config,
        TetCageScene scene,
        const StartupProgressCallback& progress = {});
    ~DxrRenderer();

    DxrRenderer(const DxrRenderer&) = delete;
    DxrRenderer& operator=(const DxrRenderer&) = delete;

    void resize(
        uint32_t width,
        uint32_t height,
        const StartupProgressCallback& startupProgress = {});
    void updateAndRender(const StartupProgressCallback& startupProgress = {});
    void togglePause() { m_paused = !m_paused; }
    void toggleTetColorMode() { m_tetColorMode = !m_tetColorMode; }
    bool tetColorModeEnabled() const { return m_tetColorMode; }
    void setDynamicReconstructionErrorThreshold(float threshold);
    float dynamicReconstructionErrorThreshold() const { return m_dynamicReconstructionErrorThreshold; }
    // UI-space control: zero disables optional dynamic mini-BLAS updates.
    // Mandatory adaptive direct requirements remain active at zero. Above zero, the strict `te` rule is active and
    // copied-surface/quality safety selectors may additionally choose direct
    // rendering. One selects every positive-`te` tet.
    void setDirectSkinSliderFraction(float fraction);
    float directSkinSliderFraction() const;
    bool pureTetOnlyAnimationEnabled() const
    {
        return m_directSkinSliderFraction <= 0.0f && m_scene.adaptiveDirectRequiredTetCount == 0u;
    }
    std::size_t adaptiveDirectRequiredTetCount() const { return m_scene.adaptiveDirectRequiredTetCount; }

    // The latest builder exports one direct per-tet metric: `te`, the maximum
    // per-frame area-weighted RMS reconstruction distance. Tets with te values
    // above the runtime threshold use directly skinned dynamic mini-mesh BLASes;
    // the remaining tets use the cheaper affine static-BLAS instance path.
    float maxTetReconstructionError() const { return m_maxTetReconstructionError; }
    bool loadedTetReconstructionErrors() const { return m_scene.hasTetReconstructionErrors; }

    // True when skeletal playback is available and at least one direct-animation
    // selector can use a dynamic BLAS: positive te records, the optional
    // animated-tet quality fallback, copied-surface seam defense, or explicit
    // cage-LOD detail metadata, or mandatory adaptive metadata. Slider zero
    // suspends optional selectors; adaptive requirements remain active.
    bool hybridDynamicBlasAvailable() const { return m_hybridDynamicBlasAvailable; }
    bool errorDrivenDynamicBlasAvailable() const { return m_errorDrivenDynamicBlasAvailable; }
    bool tetQualityFallbackEnabled() const { return m_tetQualityFallbackEnabled; }
    std::size_t currentTetQualityFallbackCandidateCount() const { return m_currentTetQualityFallbackCandidateCount; }
    bool hasPositiveTetReconstructionErrors() const { return m_maxTetReconstructionError > 0.0f; }
    bool hasSkeletalPlayback() const { return m_scene.hasSkeletalPlayback(); }
    uint32_t completedFrameCount() const { return m_frameCounter; }
    float playbackTimeSeconds() const { return m_playbackTime; }
    bool gpuLocalResourceAuditCompleted() const { return m_gpuLocalAuditCompleted; }
    std::size_t surfaceSeamSafetyForcedTetCount() const
    {
        return m_scene.seamStats.forcedDirectTetCount;
    }
    std::size_t cageLodDirectRequiredTetCount() const
    {
        return m_scene.cageLodDirectRequiredTetCount;
    }
    std::size_t combinedForcedDirectTetCount() const
    {
        return m_scene.combinedForcedDirectTetCount;
    }
    std::size_t surfaceSeamSafetyWeightMismatchPairCount() const
    {
        return m_scene.seamStats.unsafeCoincidentCageVertexPairMismatchCount;
    }
    float surfaceSeamSafetyMaximumWeightMismatch() const
    {
        return m_scene.seamStats.maximumBoneWeightTotalVariationMismatch;
    }

    // Show the control for either te authoring or a safety-capable skeletal
    // path. The exact zero endpoint suspends optional selectors; a positive amount
    // re-enables eligible safety selectors even when no positive te exists.
    bool dynamicThresholdSliderVisible() const
    {
        return loadedTetReconstructionErrors() || m_hybridDynamicBlasAvailable;
    }
    bool dynamicThresholdSliderEnabled() const { return m_hybridDynamicBlasAvailable; }
    void setKeyState(WPARAM key, bool down);
    void beginMouseLook(int x, int y);
    void endMouseLook();
    void mouseMove(int x, int y);
    void waitForGpu();

private:
    struct GpuBuffer
    {
        Microsoft::WRL::ComPtr<ID3D12Resource> resource;
        uint64_t size = 0;
        D3D12_HEAP_TYPE heapType = D3D12_HEAP_TYPE_CUSTOM;
    };

    struct Blas
    {
        GpuBuffer vertexBuffer;
        GpuBuffer indexBuffer;
        GpuBuffer result;
        uint32_t vertexCount = 0;
        uint32_t indexCount = 0;
    };

    struct CameraProjectionState
    {
        DirectX::XMFLOAT4 cameraPosition;
        DirectX::XMFLOAT4 cameraU;
        DirectX::XMFLOAT4 cameraV;
        DirectX::XMFLOAT4 cameraW;
    };

    struct CameraConstants
    {
        CameraProjectionState current;
        CameraProjectionState previous;
        DirectX::XMUINT4 imageSizeAndFrame;
        // x = 0 for lit GLB materials, 1 for the hybrid tet diagnostic.
        // y = 1 selects a normal/tangent frame derived from static BLAS
        // geometry rather than authored direction attributes.
        // The remaining lanes are reserved and must stay zero.
        DirectX::XMUINT4 visualizationAndFlags;
    };

    static_assert(sizeof(CameraProjectionState) == 64,
        "CameraProjectionState must contain four packed float4 values.");
    static_assert(sizeof(CameraConstants) == 160,
        "CameraConstants must match the b0 layout in Raytracing.hlsl.");


    struct GpuAnimationConstants
    {
        uint32_t vertexCount = 0;
        uint32_t instanceCount = 0;
        uint32_t boneCount = 0;
        uint32_t microVertexCount = 0;
        float reconstructionErrorThreshold = 0.0f;

        // 1 only when dynamic world-space mini-mesh BLASes were allocated and
        // may be referenced by the TLAS instance builder.
        uint32_t dynamicFallbackEnabled = 0;
        uint32_t tetQualityFallbackEnabled = 0;
        std::uint32_t skinningModel = 0u;

        float minimumTetVolumeRatio = 0.0f;
        float minimumTetShapeRatio = 0.0f;
        float minimumDqRealNorm = 0.0f;
        uint32_t pad2 = 0;
    };

    static_assert(sizeof(GpuAnimationConstants) == 48,
        "GpuAnimationConstants must match Constants in TetCageUpdate.hlsl.");

    struct GpuInfluenceRange
    {
        uint32_t offset = 0;
        uint32_t count = 0;
        uint32_t referenceBone = 0;
        uint32_t pad0 = 0;
    };

    static_assert(sizeof(GpuInfluenceRange) == 16,
        "GpuInfluenceRange must match InfluenceRange in TetCageUpdate.hlsl.");

    struct GpuInfluenceItem
    {
        uint32_t boneID = 0;
        float weight = 0.0f;
        uint32_t pad0 = 0;
        uint32_t pad1 = 0;
    };

    struct GpuBoneMatrix
    {
        DirectX::XMFLOAT4 c0;
        DirectX::XMFLOAT4 c1;
        DirectX::XMFLOAT4 c2;
        DirectX::XMFLOAT4 c3;
    };

    struct GpuTetData
    {
        DirectX::XMUINT4 vertexIndex;
        // xyz are rows of inverse(referenceBasis). The compute shader uses them
        // for mixed-mode border snapping and reconstructs columns from those
        // rows when forming A * inverse(M) for the DXR instance transform.
        // Closest-hit motion instead solves the current world-space hit against
        // the current skinned cage tet. invReferenceRow0.w stores the signed
        // determinant of the reference basis for runtime quality checks.
        DirectX::XMFLOAT4 invReferenceRow0;
        DirectX::XMFLOAT4 invReferenceRow1;
        DirectX::XMFLOAT4 invReferenceRow2;
    };

    static_assert(sizeof(GpuTetData) == 64,
        "GpuTetData must match TetData in both HLSL shaders.");

    struct GpuInstanceInfo
    {
        // One entry exists for each non-empty mini-mesh BLAS.  tetIndex maps
        // from this compact BLAS list back to the full cage tet index, which is
        // also used as InstanceID so the closest-hit shader can index
        // per-tet/per-mini-mesh metadata.  The two BLAS addresses let the HLSL
        // instance-builder choose between the static reference-local BLAS and the
        // dynamic world-space BLAS without CPU-side descriptor rewriting.
        uint32_t tetIndex = 0;
        uint32_t blasAddressLow = 0;
        uint32_t blasAddressHigh = 0;
        uint32_t dynamicBlasAddressLow = 0;
        uint32_t dynamicBlasAddressHigh = 0;
        uint32_t pad0 = 0;
        uint32_t pad1 = 0;
        uint32_t pad2 = 0;
    };

    struct GpuMicroMeshRange
    {
        uint32_t vertexOffset = 0;
        uint32_t triangleOffset = 0;
        uint32_t vertexCount = 0;
        uint32_t triangleCount = 0;
    };

    struct GpuMicroTriangle
    {
        uint32_t i0 = 0;
        uint32_t i1 = 0;
        uint32_t i2 = 0;
        uint32_t materialIndex = 0;
    };

    struct GpuMaterial
    {
        DirectX::XMFLOAT4 baseColorFactor;
        // xyz = KHR_materials_specular.specularColorFactor,
        // w = KHR_materials_specular.specularFactor.
        DirectX::XMFLOAT4 specularColorAndFactor;
        // x = metallicFactor, y = roughnessFactor, z = IOR,
        // w = active doubleSided traversal/shading policy.
        DirectX::XMFLOAT4 pbrAndFlags;
        // x = alphaCutoff, y = AlphaMode enum, z/w reserved. Alpha metadata is
        // retained, while traversal and shading intentionally remain opaque.
        DirectX::XMFLOAT4 alphaMetadata;
        // x = descriptor-table index (-1 means no normal map), y = glTF
        // normalTexture.scale, z = maximum texture dimension, w = mip count.
        DirectX::XMFLOAT4 normalTextureData;
    };

    static_assert(sizeof(GpuMaterial) == 80,
        "GpuMaterial must match MaterialData in Raytracing.hlsl.");

    struct DynamicBlas
    {
        // Updateable BLAS used by either direct-animation selector: high `te`
        // reconstruction error or the optional animated-tet quality fallback. It
        // keeps the same index buffer/topology as the static mini-mesh BLAS but
        // reads vertices from m_gpuMicroSkinnedVertices, where SkinMicroMeshesCS
        // writes directly skinned world-space positions.  vertexOffset selects
        // this mini-mesh's slice in that global skinned-vertex buffer.
        GpuBuffer result;
        // Persistent scratch buffer sized for the larger of the initial-build
        // scratch requirement and the runtime-update scratch requirement.
        // A common D3D12 mistake is to allocate only UpdateScratchDataSizeInBytes
        // for an ALLOW_UPDATE BLAS and then use it for the first build; the
        // initial build still requires ScratchDataSizeInBytes, which can be much
        // larger and will make BuildRaytracingAccelerationStructure invalid.
        GpuBuffer scratch;
        uint64_t initialBuildScratchSize = 0;
        uint64_t updateScratchSize = 0;
        uint32_t vertexOffset = 0;
        uint32_t vertexCount = 0;
        uint32_t indexCount = 0;
    };

    static constexpr uint32_t FrameCount = 2;

    void createDeviceObjects(HWND hwnd);
    void createSwapChain(HWND hwnd);
    void createCommandObjects();
    void createDescriptorHeaps();
    void createOutputTexture();
    void prepareNormalMapTextureBindings();
    void recordNormalMapTextureUploads(
        std::vector<GpuBuffer>& uploadBuffers,
        const StartupProgressCallback& progress);
    void createTetDataBufferRecorded(std::vector<GpuBuffer>& uploadStagingBuffers);
    void createDefaultCageMotionResources();
    void createRaytracingPipeline(const StartupProgressCallback& progress);
    void createGpuCageUpdatePipeline(const StartupProgressCallback& progress);
    void createShaderTable();
    void buildStaticBlases(const StartupProgressCallback& progress);
    void createDefaultRaytracingBoneBuffer();
    void createGpuCageUpdateResources(const StartupProgressCallback& progress);
    void uploadBoneMatricesForCurrentFrame(float playbackTime, float previousPlaybackTime);
    void updateCpuTetQualityCandidates(
        const std::vector<GltfSkinning::SkinningAsset::Mat4>& currentBones,
        const std::vector<GltfSkinning::SkinningAsset::Mat4>& previousBones);
    void dispatchGpuCageUpdate();
    void buildOrUpdateTlasFromGpuInstances();
    void updateDynamicMicroMeshBlases();
    bool usesDynamicMicroMesh(uint32_t tetIndex) const;
    void buildOrUpdateTlasCpuFallback(const std::vector<SampleMath::Vec3>& animatedVertices);
    void createCameraBuffer();
    void populateCommandList();
    void moveToNextFrame(const StartupProgressCallback& startupProgress);
    void waitForStartupFenceEvent(
        uint64_t fenceValue,
        const StartupProgressCallback& startupProgress,
        float progressValue,
        const char* status);
    void waitForGpuDuringStartup(
        const StartupProgressCallback& startupProgress,
        float progressValue,
        const char* status);
    void createBackBufferRtvs();

    GpuBuffer createBuffer(uint64_t size, D3D12_HEAP_TYPE heapType, D3D12_RESOURCE_STATES initialState, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE);
    GpuBuffer createUploadStagingBufferWithData(const void* data, uint64_t size);
    GpuBuffer createDefaultBufferWithDataRecorded(
        const void* data,
        uint64_t size,
        D3D12_RESOURCE_STATES finalState,
        std::vector<GpuBuffer>& uploadStagingBuffers,
        D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE);
    GpuBuffer createDefaultBufferWithDataImmediate(
        const void* data,
        uint64_t size,
        D3D12_RESOURCE_STATES finalState,
        D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE);
    void writeUploadBuffer(
        GpuBuffer& uploadBuffer,
        const void* data,
        uint64_t size,
        const char* context);
    void recordUploadToDefault(
        GpuBuffer& destination,
        D3D12_RESOURCE_STATES& destinationState,
        const GpuBuffer& uploadBuffer,
        uint64_t size,
        D3D12_RESOURCE_STATES finalState);
    void validateGpuLocalResourcePolicy() const;
    void transitionInstanceDescBuffer(D3D12_RESOURCE_STATES newState);
    void transitionCageMotionBuffers(D3D12_RESOURCE_STATES newState);
    void transitionDynamicMicroVertexBuffer(D3D12_RESOURCE_STATES newState);
    void transitionDynamicMicroReadBuffers(D3D12_RESOURCE_STATES newState);
    void initializeCameraFit(const StartupProgressCallback& progress);
    void initializeFreeCameraFromFit();
    void updateFreeCamera(float dt);
    void updateCameraConstants();
    DirectX::XMVECTOR cameraForwardVector() const;
    DirectX::XMVECTOR cameraRightVector() const;
    std::wstring findShaderPath() const;
    std::wstring findTetUpdateShaderPath() const;

    SampleConfig m_config;
    TetCageScene m_scene;
    HWND m_hwnd = nullptr;

    Microsoft::WRL::ComPtr<IDXGIFactory6> m_factory;
    Microsoft::WRL::ComPtr<ID3D12Device5> m_device;
    Microsoft::WRL::ComPtr<ID3D12CommandQueue> m_commandQueue;
    Microsoft::WRL::ComPtr<ID3D12CommandAllocator> m_commandAllocators[FrameCount];
    Microsoft::WRL::ComPtr<ID3D12GraphicsCommandList4> m_commandList;
    Microsoft::WRL::ComPtr<IDXGISwapChain3> m_swapChain;
    Microsoft::WRL::ComPtr<ID3D12Fence> m_fence;
    HANDLE m_fenceEvent = nullptr;
    uint64_t m_fenceValues[FrameCount] = {};
    uint32_t m_frameIndex = 0;

    Microsoft::WRL::ComPtr<ID3D12DescriptorHeap> m_rtvHeap;
    Microsoft::WRL::ComPtr<ID3D12DescriptorHeap> m_uavHeap;
    uint32_t m_rtvDescriptorSize = 0;
    Microsoft::WRL::ComPtr<ID3D12Resource> m_renderTargets[FrameCount];
    Microsoft::WRL::ComPtr<ID3D12Resource> m_outputTexture;
    Microsoft::WRL::ComPtr<ID3D12Resource> m_motionVectorTexture;
    uint32_t m_uavDescriptorSize = 0;
    uint32_t m_normalTextureDescriptorCount = 1;
    std::vector<int32_t> m_normalTextureDescriptorForImage;
    std::vector<std::string> m_normalTexturePaths;
    std::vector<Microsoft::WRL::ComPtr<ID3D12Resource>> m_normalMapTextures;

    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_globalRootSignature;
    Microsoft::WRL::ComPtr<ID3D12StateObject> m_rtStateObject;
    Microsoft::WRL::ComPtr<ID3D12StateObjectProperties> m_rtStateProperties;
    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_tetUpdateRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_skinCagePso;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_skinMicroMeshesPso;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_buildInstancesPso;
    GpuBuffer m_shaderTable;
    GpuBuffer m_cameraBuffer;
    GpuBuffer m_cameraUpload[FrameCount];
    D3D12_RESOURCE_STATES m_cameraBufferState = D3D12_RESOURCE_STATE_COPY_DEST;

    std::vector<Blas> m_blases;
    std::vector<DynamicBlas> m_dynamicBlases;
    std::vector<uint32_t> m_blasTetIndices;
    GpuBuffer m_tlasResult;
    GpuBuffer m_tlasScratch;

    // CPU-authored cage-keyframe instance descriptors are staged per frame and
    // copied into this DEFAULT-heap TLAS input before the build.
    GpuBuffer m_cpuInstanceDescs;
    GpuBuffer m_cpuInstanceDescUpload[FrameCount];
    D3D12_RESOURCE_STATES m_cpuInstanceDescState = D3D12_RESOURCE_STATE_COPY_DEST;

    // glTF/GLB animation path. The CPU stages current and previous bone
    // matrices and, when requested, mirrors animated-tet quality classification
    // with a multi-threaded pass. Per-frame copies place that data in DEFAULT
    // heaps before compute shaders skin the cage, choose the final static-vs-
    // dynamic mode, selectively skin direct mini-mesh vertices, and write the
    // GPU TLAS instance descriptor buffer.
    GpuBuffer m_gpuAnimationConstants;
    GpuBuffer m_gpuAnimationConstantsUpload[FrameCount];
    D3D12_RESOURCE_STATES m_gpuAnimationConstantsState = D3D12_RESOURCE_STATE_COPY_DEST;
    GpuBuffer m_gpuBoneMatrices;
    GpuBuffer m_gpuBoneMatricesUpload[FrameCount];
    D3D12_RESOURCE_STATES m_gpuBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    GpuBuffer m_gpuPrevBoneMatrices;
    GpuBuffer m_gpuPrevBoneMatricesUpload[FrameCount];
    D3D12_RESOURCE_STATES m_gpuPrevBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    GpuBuffer m_gpuRestVertices;
    GpuBuffer m_gpuInfluenceRanges;
    GpuBuffer m_gpuInfluences;
    GpuBuffer m_gpuTets;
    GpuBuffer m_gpuInstanceInfos;
    GpuBuffer m_gpuSkinnedVertices;
    GpuBuffer m_gpuPrevSkinnedVertices;
    GpuBuffer m_gpuInstanceDescs;

    // Data used by the closest-hit shader to find the hit triangle inside the
    // owning mini-mesh, fetch rest or dynamically skinned normals, and compute
    // TAA-style projected motion vectors. The first set of buffers is static OBJ data; the skinned buffers below are
    // rewritten by the compute path whenever a glTF/GLB skeleton drives the cage.
    GpuBuffer m_gpuMicroMeshRanges;
    GpuBuffer m_gpuMicroMeshIndices;
    GpuBuffer m_gpuMicroMeshNormals;
    GpuBuffer m_gpuMicroMeshColors;
    GpuBuffer m_gpuMicroMeshTexcoords;
    GpuBuffer m_gpuMicroMeshTangents;
    GpuBuffer m_gpuMicroReferenceLocalVertices;
    GpuBuffer m_gpuMaterials;
    GpuBuffer m_gpuMicroMeshInfluenceRanges;
    GpuBuffer m_gpuMicroMeshInfluences;
    GpuBuffer m_gpuMicroBindWorldVertices;

    // Low 28 bits: owning tet index. High four bits: tet-face mask for actual
    // shared mini-mesh border edges. The compute shader first rejects vertices
    // belonging to affine/static-BLAS tets, then consults the neighbor table and
    // snaps a selected dynamic vertex only when a marked face currently borders
    // an affine/static-BLAS tet.
    GpuBuffer m_gpuMicroVertexTetAndFaceMask;
    GpuBuffer m_gpuTetFaceNeighbors;
    GpuBuffer m_gpuMicroSkinnedVertices;
    GpuBuffer m_gpuPrevMicroSkinnedVertices;
    GpuBuffer m_gpuMicroSkinnedNormals;
    // Current-pose tangent.xyz produced alongside each dynamic BLAS vertex;
    // w marks a vertex whose position/frame was snapped to tet-affine motion.
    // Snapped mixed-mode border vertices receive the same tet-affine transform
    // as their position/normal; other dynamic vertices use the asset LBS/DQS model.
    GpuBuffer m_gpuMicroSkinnedTangents;
    // GPU-local per-tet `te` reconstruction-error vector consumed by the
    // compute shader's strict error > threshold dynamic-BLAS predicate. Its
    // startup data is staged through an UPLOAD resource. This private GPU copy
    // uses a negative mandatory marker for adaptive-required tets and +INF
    // for optional copied-surface safety tets; the finite scene vector
    // remains unchanged for reports and the threshold UI.
    GpuBuffer m_gpuTetReconstructionErrors;

    // CPU-computed conservative candidate mask for the optional animated-tet
    // quality fallback. BuildInstanceDescsCS repeats the quality test and uses
    // this mask as a safety gate, guaranteeing that every GPU-selected quality
    // fallback BLAS was included in the CPU's selective update set.
    GpuBuffer m_gpuTetQualityCandidates;
    GpuBuffer m_gpuTetQualityCandidatesUpload[FrameCount];
    D3D12_RESOURCE_STATES m_gpuTetQualityCandidateState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    GpuBuffer m_gpuTetRenderModes;
    D3D12_RESOURCE_STATES m_gpuSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuPrevSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuMicroSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuMicroSkinnedNormalState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuMicroSkinnedTangentState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuPrevMicroSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    D3D12_RESOURCE_STATES m_gpuInstanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    uint32_t m_gpuBoneCount = 0;
    uint32_t m_totalMicroVertexCount = 0;
    float m_maxTetReconstructionError = 0.0f;
    float m_dynamicReconstructionErrorThreshold = 0.0f;
    float m_directSkinSliderFraction = 0.0f;
    bool m_hybridDynamicBlasAvailable = false;
    bool m_errorDrivenDynamicBlasAvailable = false;
    bool m_tetQualityFallbackEnabled = false;
    bool m_forcedDirectFallbackEnabled = false;
    bool m_gpuLocalAuditCompleted = false;

    // Per-frame CPU mirror of the quality selector. The current and previous
    // cage poses plus the candidate mask are reused to avoid allocations. The
    // mask is a conservative superset of the GPU quality decision, so selective
    // BLAS updates remain safe across small CPU/GPU floating-point differences.
    std::vector<SampleMath::Vec3> m_cpuQualityCurrentCageVertices;
    std::vector<SampleMath::Vec3> m_cpuQualityPreviousCageVertices;
    std::vector<uint32_t> m_cpuTetQualityCandidates;
    std::vector<float> m_referenceTetSignedDeterminants;
    std::size_t m_currentTetQualityFallbackCandidateCount = 0;

    // The CPU cage-keyframe fallback keeps the same current/previous cage
    // correspondence used by the skeletal GPU path. These arrays feed the
    // closest-hit tet-barycentric motion reconstruction.
    std::vector<SampleMath::Vec3> m_cpuPreviousCageVertices;
    GpuBuffer m_cpuSkinnedVerticesUpload[FrameCount];
    GpuBuffer m_cpuPrevSkinnedVerticesUpload[FrameCount];
    bool m_cpuCageHistoryInitialized = false;

    CameraProjectionState m_previousCameraProjection = {};
    bool m_cameraHistoryInitialized = false;

    std::chrono::steady_clock::time_point m_startTime;
    std::chrono::steady_clock::time_point m_lastFrameTime;
    SampleMath::Vec3 m_cameraTarget = {};
    SampleMath::Vec3 m_cameraPosition = {};
    float m_cameraOrbitDistance = 5.0f;
    float m_cameraYaw = 0.0f;
    float m_cameraPitch = 0.0f;
    float m_cameraMoveSpeed = 1.0f;
    bool m_moveForward = false;
    bool m_moveBackward = false;
    bool m_moveLeft = false;
    bool m_moveRight = false;
    bool m_mouseLook = false;
    POINT m_lastMouse = { 0, 0 };

    float m_playbackTime = 0.0f;
    bool m_paused = false;
    // False is the normal GGX/material view. In tet-color mode, the hit shader
    // reads the final GPU render-mode buffer: directly skinned/updateable
    // mini-BLASes are red and affine static-BLAS instances use stable colors.
    bool m_tetColorMode = false;
    uint32_t m_frameCounter = 0;
};
