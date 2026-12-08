// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Owns both benchmark GPU representations and their common presentation path:
// shared static tet mini-BLASes plus affine instances, and per-copy fully skinned
// source meshes plus updateable object BLASes. It also owns timing queries, the
// raster receivers, shadow TLASes, HUD data, and GPU-local buffer enforcement;
// portable asset parsing and animation sampling remain separate modules.

#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif

#include "MathUtil.h"
#include "PerInstanceWorkerPool.h"
#include "SampleConfig.h"
#include "SceneLoader.h"

#include <windows.h>
#include <wrl.h>
#include <d3d12.h>
#include <dxgi1_6.h>
#include <DirectXMath.h>

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

class DxrRenderer
{
public:
    enum class RenderRepresentation
    {
        TetAnimated,
        FullSkinnedMesh
    };

    DxrRenderer(
        HWND hwnd,
        const SampleConfig& config,
        TetCageScene scene,
        StartupProgressCallback startupProgress = StartupProgressCallback{});
    ~DxrRenderer();

    DxrRenderer(const DxrRenderer&) = delete;
    DxrRenderer& operator=(const DxrRenderer&) = delete;

    void resize(uint32_t width, uint32_t height);
    void updateAndRender();
    void finishStartupProgress();
    void togglePause() { m_paused = !m_paused; }
    void toggleGpuTimingHud() { m_gpuTimingHudVisible = !m_gpuTimingHudVisible; }
    void toggleRenderRepresentation();
    void toggleTetNormalMode();
    bool skinnedTetNormalsEnabled() const;
    bool canSwitchTetNormals() const;
    const char* activeTetNormalModeName() const;
    void resetGpuTimingHistory();
    bool gpuTimingHudVisible() const { return m_gpuTimingHudVisible; }
    bool fullMeshModeAvailable() const;
    bool fullMeshModeActive() const
    {
        return m_renderRepresentation == RenderRepresentation::FullSkinnedMesh;
    }
    const char* activeRenderRepresentationName() const;
    uint32_t instanceCount() const { return m_copyCount; }
    uint32_t instanceGridColumns() const { return m_gridColumns; }
    uint32_t instanceGridRows() const { return m_gridRows; }
    bool independentAnimationPhases() const { return m_config.independentAnimationPhases; }

    void setKeyState(WPARAM key, bool down);
    void beginMouseLook(int x, int y);
    void endMouseLook();
    void mouseMove(int x, int y);
    void waitForGpu();

private:
    struct UniqueWin32Handle
    {
        UniqueWin32Handle() = default;
        ~UniqueWin32Handle() { reset(); }

        UniqueWin32Handle(const UniqueWin32Handle&) = delete;
        UniqueWin32Handle& operator=(const UniqueWin32Handle&) = delete;

        void reset(HANDLE replacement = nullptr) noexcept
        {
            if (value) CloseHandle(value);
            value = replacement;
        }
        HANDLE get() const noexcept { return value; }
        explicit operator bool() const noexcept { return value != nullptr; }

    private:
        HANDLE value = nullptr;
    };

    struct GpuBuffer
    {
        Microsoft::WRL::ComPtr<ID3D12Resource> resource;
        uint64_t size = 0;
        D3D12_HEAP_TYPE heapType = D3D12_HEAP_TYPE_DEFAULT;
    };

    struct Blas
    {
        GpuBuffer result;
        uint64_t vertexOffsetBytes = 0;
        uint64_t indexOffsetBytes = 0;
        uint32_t vertexCount = 0;
        uint32_t indexCount = 0;
    };

    struct RasterConstants
    {
        DirectX::XMFLOAT4X4 viewProjection;
        DirectX::XMFLOAT4 directionToLightAndAmbient;
        DirectX::XMFLOAT4 baseColorAndExposure;
        DirectX::XMFLOAT4 shadowParameters; // x=bias, y=strength, z=max distance, w=enabled
        DirectX::XMUINT4 instanceLayout;
    };

    static_assert(sizeof(RasterConstants) == 128,
        "RasterConstants must match CameraAndLight in raster and shadow HLSL.");

    struct TetRasterVertex
    {
        SampleMath::Vec3 restLocalPosition;
        SampleMath::Vec3 restNormal;
        SampleMath::Vec3 restTangent;
        DirectX::XMFLOAT2 texcoord;
        uint32_t colorRgba8 = 0xffffffffu;
        uint32_t instanceIndex = 0;
    };

    static_assert(sizeof(TetRasterVertex) == 52,
        "TetRasterVertex must match the raster input layout.");
    static_assert(offsetof(TetRasterVertex, restLocalPosition) == 0,
        "TetRasterVertex POSITION offset must match the input layout.");
    static_assert(offsetof(TetRasterVertex, restNormal) == 12,
        "TetRasterVertex NORMAL offset must match the input layout.");
    static_assert(offsetof(TetRasterVertex, restTangent) == 24,
        "TetRasterVertex TANGENT offset must match the input layout.");
    static_assert(offsetof(TetRasterVertex, texcoord) == 36,
        "TetRasterVertex TEXCOORD offset must match the input layout.");
    static_assert(offsetof(TetRasterVertex, colorRgba8) == 44,
        "TetRasterVertex COLOR offset must match the input layout.");
    static_assert(offsetof(TetRasterVertex, instanceIndex) == 48,
        "TetRasterVertex INSTANCEINDEX offset must match the input layout.");
    static_assert(sizeof(D3D12_RAYTRACING_INSTANCE_DESC) == 64,
        "TetRaster.hlsl assumes a 64-byte DXR instance descriptor.");

    // Original source-corner interpolation, shared by all animated copies.
    struct TetSourceNormalBinding
    {
        uint32_t sourceVertices[3] = {};
        float barycentric[3] = {};
        uint32_t skinTangent = 0;
    };
    static_assert(sizeof(TetSourceNormalBinding) == 28,
        "TetSourceNormalBinding must match the optional raster shader SRV.");

    struct FullRasterVertex
    {
        uint32_t colorRgba8 = 0xffffffffu;
        DirectX::XMFLOAT2 texcoord;
        uint32_t skinTangent = 0;
    };

    static_assert(sizeof(FullRasterVertex) == 16,
        "FullRasterVertex must match FullMesh.hlsl COLOR0/TEXCOORD input.");

    struct GpuNormalTriangle
    {
        uint32_t textureDescriptorIndex = 0;
        float normalScale = 1.0f;
        float tangentHandedness = 0.0f;
        uint32_t flags = 0;
    };

    static_assert(sizeof(GpuNormalTriangle) == 16,
        "GpuNormalTriangle must match both primary-raster HLSL paths.");

    struct NormalMapGpuTexture
    {
        Microsoft::WRL::ComPtr<ID3D12Resource> resource;
        std::string canonicalPath;
        uint32_t mipCount = 1;
    };

    struct FullMeshBlas
    {
        GpuBuffer result;
        uint64_t initialBuildScratchSize = 0;
        uint64_t updateScratchSize = 0;
    };

    // Dense root indices; the register map follows reflected SkinCageCS and
    // BuildInstanceDescsCS inputs. Source-normal work has its own signature.
    enum CageRootIndex : uint32_t
    {
        CageRootConstants, CageRootRestVertices, CageRootInfluenceRanges,
        CageRootInfluences, CageRootBones, CageRootTets, CageRootInstances,
        CageRootPreviousBones, CageRootErrors, CageRootQuality,
        CageRootCurrentVertices, CageRootDescriptors, CageRootPreviousVertices,
        CageRootModes, CageRootInverseTranspose, CageRootCount
    };

    struct GpuAnimationConstants
    {
        // Per-copy counts. Static cage, tet, influence, and compact BLAS metadata
        // are shared; animated outputs are stored copy-major.
        uint32_t vertexCount = 0;
        uint32_t tetCount = 0;
        uint32_t compactInstanceCount = 0;
        uint32_t boneCount = 0;

        uint32_t microVertexCount = 0;
        uint32_t copyCount = 0;
        uint32_t totalCageVertexCount = 0;
        uint32_t totalInstanceCount = 0;

        uint32_t totalMicroVertexCount = 0;

        // 1 only when per-copy dynamic world-space mini-mesh BLASes were
        // allocated and may be referenced by the TLAS instance builder.
        uint32_t dynamicFallbackEnabled = 0;
        uint32_t tetQualityFallbackEnabled = 0;
        uint32_t pad0 = 0;

        float reconstructionErrorThreshold = 0.0f;
        float minimumTetVolumeRatio = 0.0f;
        float minimumTetShapeRatio = 0.0f;
        float pad1 = 0.0f;
    };

    static_assert(sizeof(GpuAnimationConstants) == 64,
        "GpuAnimationConstants must match Constants in TetCageUpdate.hlsl.");

    struct GpuInfluenceRange
    {
        uint32_t offset = 0;
        uint32_t count = 0;
    };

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

    struct GpuInverseTranspose3x3
    {
        // Column-major 3x3 inverse-transpose stored as float4 columns so the
        // C++ and HLSL StructuredBuffer stride is explicitly 48 bytes.
        DirectX::XMFLOAT4 column0;
        DirectX::XMFLOAT4 column1;
        DirectX::XMFLOAT4 column2;
    };

    static_assert(sizeof(GpuInverseTranspose3x3) == 48,
        "GpuInverseTranspose3x3 must match InverseTranspose3x3 in HLSL.");

    struct GpuTimingHudInstance
    {
        DirectX::XMFLOAT2 positionPixels;
        DirectX::XMFLOAT2 sizePixels;
        uint32_t glyphBitsLow = 0;
        uint32_t glyphBitsHigh = 0;
        uint32_t colorRgba8 = 0;
        uint32_t reserved = 0;
    };

    static_assert(sizeof(GpuTimingHudInstance) == 32,
        "GpuTimingHudInstance must match HudGlyphInstance in GpuTimingHud.hlsl.");

    struct GpuTetData
    {
        DirectX::XMUINT4 vertexIndex;
        // xyz are rows of inverse(restBasis). The compute shader uses them
        // for mixed-mode border snapping and reconstructs columns from those
        // rows when forming A * inverse(M) for the DXR instance transform.
        // Closest-hit motion instead solves the current world-space hit against
        // the current skinned cage tet. invRestRow0.w stores det(restBasis),
        // including its sign, for relative-volume and orientation checks.
        DirectX::XMFLOAT4 invRestRow0;
        DirectX::XMFLOAT4 invRestRow1;
        DirectX::XMFLOAT4 invRestRow2;
    };

    static_assert(sizeof(GpuTetData) == 64,
        "GpuTetData must match TetData in both HLSL shaders.");

    struct GpuInstanceInfo
    {
        // One entry exists for each non-empty mini-mesh BLAS.  tetIndex maps
        // from this compact BLAS list back to the full cage tet index, which is
        // also used as InstanceID so the closest-hit shader can index
        // per-tet/per-mini-mesh metadata.  The two BLAS addresses let the HLSL
        // instance-builder choose between the static rest-local BLAS and the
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

    static constexpr uint32_t FrameCount = 2;
    static constexpr uint32_t MaxGpuTimingHudInstances = 4096;
    static constexpr uint32_t GpuTimingHistoryLength = 120;

    enum class GpuTimestampPoint : uint32_t
    {
        FrameBegin = 0,
        AnimationUploadsEnd,
        CageSkinEnd,
        AffineDescriptorsEnd,
        DynamicTetEnd,
        AsInputsReadyEnd,
        TlasEnd,
        FrameDataUploadsEnd,
        GroundRasterEnd,
        TetRasterEnd,
        ShadowRaysEnd,
        HudEnd,
        FrameEnd,
        Count
    };

    enum class GpuTimingStage : uint32_t
    {
        GpuFrame = 0,
        AnimationUploads,
        CageSkin,
        AffineDescriptors,
        DynamicTet,
        AsInputTransitions,
        TlasBuild,
        FrameDataUploads,
        GroundRaster,
        TetRaster,
        ShadowRays,
        Hud,
        PresentCopyTransition,
        Count
    };

    static constexpr uint32_t GpuTimestampPointCount =
        static_cast<uint32_t>(GpuTimestampPoint::Count);
    static constexpr uint32_t GpuTimingStageCount =
        static_cast<uint32_t>(GpuTimingStage::Count);

    void createDeviceObjects(HWND hwnd);
    void createSwapChain(HWND hwnd);
    void createCommandObjects();
    void createDescriptorHeaps();
    void createOffscreenTargets();
    void createDepthTexture();
    void createTetRasterPipeline();
    void createFullMeshPipeline();
    void createGpuTimingHudPipeline();
    void createGpuTimingResources();
    void createGpuTimingHudResources();
    void createTetRasterGeometry();
    void createNormalMapResources();
    void createGroundGeometry();
    void createTetDataBuffer(std::vector<GpuBuffer>& uploadStagingBuffers);
    void createDefaultCageMotionResources();
    void createRaytracingPipeline();
    void createGpuCageUpdatePipeline();
    void createShaderTable();
    void buildStaticBlases();
    void createDefaultRaytracingBoneBuffer();
    void createGpuCageUpdateResources();
    void createFullMeshResourcesAndBlases();
    void uploadBoneMatricesForCurrentFrame(float playbackTime, float previousPlaybackTime);
    void sampleBoneMatricesForCopy(
        uint32_t copyIndex,
        float playbackTime,
        float previousPlaybackTime);

    void dispatchGpuCageUpdate();
    void dispatchFullMeshSkinning(bool attributesOnly = false);
    GpuInfluenceRange appendSourceSkinInfluences(
        std::vector<GpuInfluenceItem>& items,
        const std::vector<GltfSkinning::Influence>& influences,
        bool skinTangent) const;
    bool hasSkinnedNormalSource() const;
    void buildOrUpdateTlasFromGpuInstances();
    void updateFullMeshBlases();
    void buildFullMeshTlas();
    void buildOrUpdateTlasCpuFallback(float playbackTime, float previousPlaybackTime);
    void createCameraBuffer();
    void populateCommandList();
    void dispatchGroundShadows();
    void waitForFenceCompletion(
        uint64_t fenceValue,
        const char* deviceRemovedContext);
    void moveToNextFrame();
    void createBackBufferRtvs();
    void reportStartupProgress(float fraction, const std::string& status);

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
    void executeInitializationCommandsAndWait(const char* closeContext);
    void validateGpuLocalResourcePolicy() const;
    static GpuInverseTranspose3x3 makeGpuInverseTransposeMatrix(
        const SampleMath::Affine3x4& transform,
        bool usable);
    void transitionInstanceDescBuffer(D3D12_RESOURCE_STATES newState);
    void transitionGpuInverseTransposeBuffer(D3D12_RESOURCE_STATES newState);
    void transitionCageMotionBuffers(D3D12_RESOURCE_STATES newState);
    void transitionFullMeshSkinnedBuffers(D3D12_RESOURCE_STATES newState);
    void initializeCameraFit();
    void initializeCopyLayout(const SampleMath::Vec3& objectBoundsMin,
                              const SampleMath::Vec3& objectBoundsMax);
    float animationDurationSeconds() const;
    float copyPlaybackTime(uint32_t copyIndex, float basePlaybackTime) const;
    void initializeFreeCameraFromFit();
    void updateFreeCamera(float dt);
    void updateCameraConstants();
    void updateGpuTimingHudInstances();
    void drawGpuTimingHud();
    void recordGpuTimestamp(GpuTimestampPoint point);
    void resolveGpuTimestampsForCurrentFrame();
    void collectGpuTimingResults(uint32_t completedFrameIndex);
    void recomputeGpuTimingStatistics();
    DirectX::XMVECTOR cameraForwardVector() const;
    DirectX::XMVECTOR cameraRightVector() const;
    std::wstring findShaderPath() const;
    std::wstring findRasterShaderPath() const;
    std::wstring findTetUpdateShaderPath() const;
    std::wstring findGpuTimingHudShaderPath() const;
    std::wstring findFullMeshShaderPath() const;
    ID3D12Resource* activeShadowTlasResource() const;

    SampleConfig m_config;
    TetCageScene m_scene;
    HWND m_hwnd = nullptr;
    StartupProgressCallback m_startupProgress;
    float m_lastStartupProgress = 0.0f;

    uint32_t m_copyCount = 1;
    uint32_t m_gridColumns = 1;
    uint32_t m_gridRows = 1;
    float m_resolvedInstanceSpacing = 0.0f;
    std::vector<SampleMath::Vec3> m_copyTranslations;
    std::vector<float> m_copyPhaseOffsetsSeconds;

    // Skeletal playback submits one independent task per animated object. The
    // persistent pool caps concurrent CPU work at the logical hardware-thread
    // count reported by std::thread::hardware_concurrency(); the calling thread
    // participates, so no parallel phase creates more runnable task workers than
    // the reported machine limit.
    std::unique_ptr<PerInstanceWorkerPool> m_poseSamplingWorkers;
    RenderRepresentation m_renderRepresentation = RenderRepresentation::TetAnimated;

    Microsoft::WRL::ComPtr<IDXGIFactory6> m_factory;
    Microsoft::WRL::ComPtr<ID3D12Device5> m_device;
    Microsoft::WRL::ComPtr<ID3D12CommandQueue> m_commandQueue;
    Microsoft::WRL::ComPtr<ID3D12CommandAllocator> m_commandAllocators[FrameCount];
    Microsoft::WRL::ComPtr<ID3D12GraphicsCommandList4> m_commandList;
    Microsoft::WRL::ComPtr<IDXGISwapChain3> m_swapChain;
    Microsoft::WRL::ComPtr<ID3D12Fence> m_fence;
    UniqueWin32Handle m_fenceEvent;
    uint64_t m_fenceValues[FrameCount] = {};
    uint32_t m_frameIndex = 0;

    Microsoft::WRL::ComPtr<ID3D12DescriptorHeap> m_rtvHeap;
    Microsoft::WRL::ComPtr<ID3D12DescriptorHeap> m_dsvHeap;
    Microsoft::WRL::ComPtr<ID3D12DescriptorHeap> m_uavHeap;
    Microsoft::WRL::ComPtr<ID3D12DescriptorHeap> m_normalMapSrvHeap;
    uint32_t m_rtvDescriptorSize = 0;
    uint32_t m_dsvDescriptorSize = 0;
    Microsoft::WRL::ComPtr<ID3D12Resource> m_renderTargets[FrameCount];
    Microsoft::WRL::ComPtr<ID3D12Resource> m_depthTexture;
    Microsoft::WRL::ComPtr<ID3D12Resource> m_outputTexture;
    Microsoft::WRL::ComPtr<ID3D12Resource> m_receiverTexture;
    D3D12_RESOURCE_STATES m_outputTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    D3D12_RESOURCE_STATES m_receiverTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    uint32_t m_uavDescriptorSize = 0;
    uint32_t m_normalMapSrvDescriptorSize = 0;
    std::vector<NormalMapGpuTexture> m_normalMapTextures;

    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_globalRootSignature;
    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_tetRasterRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_tetRasterPso;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_tetRasterSkinnedNormalsPso;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_groundRasterPso;
    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_fullMeshSkinRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_fullMeshSkinPso;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_fullMeshNormalsSkinPso;
    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_fullMeshRasterRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_fullMeshRasterPso;
    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_gpuTimingHudRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_gpuTimingHudPso;
    Microsoft::WRL::ComPtr<ID3D12StateObject> m_rtStateObject;
    Microsoft::WRL::ComPtr<ID3D12StateObjectProperties> m_rtStateProperties;
    Microsoft::WRL::ComPtr<ID3D12RootSignature> m_tetUpdateRootSignature;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_skinCagePso;
    Microsoft::WRL::ComPtr<ID3D12PipelineState> m_buildInstancesPso;
    GpuBuffer m_shaderTable;
    uint32_t m_shaderTableRecordStride = 0;
    GpuBuffer m_cameraBuffer;
    GpuBuffer m_cameraUpload[FrameCount];
    D3D12_RESOURCE_STATES m_cameraBufferState = D3D12_RESOURCE_STATE_COPY_DEST;

    Microsoft::WRL::ComPtr<ID3D12QueryHeap> m_gpuTimestampQueryHeap;
    GpuBuffer m_gpuTimestampReadback;
    uint64_t m_gpuTimestampFrequency = 0;
    std::array<bool, FrameCount> m_gpuTimestampFrameValid = {};
    std::array<double, GpuTimingStageCount> m_gpuTimingLatestMs = {};
    std::array<double, GpuTimingStageCount> m_gpuTimingAverageMs = {};
    std::array<double, GpuTimingStageCount> m_gpuTimingP95Ms = {};
    std::array<std::array<double, GpuTimingHistoryLength>, GpuTimingStageCount>
        m_gpuTimingHistoryMs = {};
    uint32_t m_gpuTimingHistoryCount = 0;
    uint32_t m_gpuTimingHistoryCursor = 0;
    uint64_t m_gpuTimingValidFrameCount = 0;

    GpuBuffer m_gpuTimingHudInstanceBuffer;
    GpuBuffer m_gpuTimingHudInstanceUpload[FrameCount];
    D3D12_RESOURCE_STATES m_gpuTimingHudInstanceState =
        D3D12_RESOURCE_STATE_COPY_DEST;
    std::vector<GpuTimingHudInstance> m_cpuGpuTimingHudInstances;
    uint32_t m_gpuTimingHudInstanceCount = 0;
    bool m_gpuTimingHudVisible = true;

    GpuBuffer m_tetRasterVertexBuffer;
    GpuBuffer m_tetRasterIndexBuffer;
    GpuBuffer m_tetNormalTriangles;
    GpuBuffer m_tetSourceNormalBindings; // allocated when the normal hotkey is supported
    D3D12_VERTEX_BUFFER_VIEW m_tetRasterVertexBufferView = {};
    D3D12_INDEX_BUFFER_VIEW m_tetRasterIndexBufferView = {};
    uint32_t m_tetRasterVertexCount = 0;
    uint32_t m_tetRasterIndexCount = 0;
    uint64_t m_tetRasterGeometryBytes = 0;

    GpuBuffer m_fullRasterVertexBuffer;
    GpuBuffer m_fullMeshIndexBuffer;
    GpuBuffer m_fullNormalTriangles;
    D3D12_VERTEX_BUFFER_VIEW m_fullRasterVertexBufferView = {};
    D3D12_INDEX_BUFFER_VIEW m_fullMeshIndexBufferView = {};
    uint32_t m_fullMeshVertexCount = 0;
    uint32_t m_fullMeshIndexCount = 0;
    uint64_t m_fullMeshStaticGeometryBytes = 0;

    GpuBuffer m_fullRestPositions;
    GpuBuffer m_fullRestNormals;
    GpuBuffer m_fullRestTangents;
    GpuBuffer m_fullInfluenceRanges;
    GpuBuffer m_fullInfluences;
    GpuBuffer m_fullSkinnedPositions;
    GpuBuffer m_fullSkinnedNormals;
    GpuBuffer m_fullSkinnedTangents;
    D3D12_RESOURCE_STATES m_fullSkinnedPositionState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    D3D12_RESOURCE_STATES m_fullSkinnedNormalState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    D3D12_RESOURCE_STATES m_fullSkinnedTangentState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    std::vector<FullMeshBlas> m_fullMeshBlases;
    // Full-object BLAS builds/updates are recorded sequentially, so one
    // persistent GPU-local scratch allocation can be safely reused across all
    // object copies. This avoids charging one large scratch buffer per BLAS in
    // the memory comparison.
    GpuBuffer m_fullMeshBlasScratch;
    GpuBuffer m_fullMeshInstanceDescs;
    GpuBuffer m_fullTlasResult;
    GpuBuffer m_fullTlasScratch;

    GpuBuffer m_groundVertexBuffer;
    GpuBuffer m_groundIndexBuffer;
    D3D12_VERTEX_BUFFER_VIEW m_groundVertexBufferView = {};
    D3D12_INDEX_BUFFER_VIEW m_groundIndexBufferView = {};
    uint32_t m_groundIndexCount = 0;
    uint64_t m_groundGeometryBytes = 0;

    std::vector<Blas> m_blases;
    std::vector<uint32_t> m_blasTetIndices;
    GpuBuffer m_staticMiniMeshVertexArena;
    GpuBuffer m_staticMiniMeshIndexArena;
    uint64_t m_staticMiniMeshGeometryBytes = 0;
    GpuBuffer m_tlasResult;
    GpuBuffer m_tlasScratch;

    // GPU-local CPU-authored instance descriptors used by cage-keyframe
    // playback. CPU writes go through the per-frame upload staging buffers.
    GpuBuffer m_cpuInstanceDescs;
    GpuBuffer m_cpuInstanceDescUpload[FrameCount];
    D3D12_RESOURCE_STATES m_cpuInstanceDescState = D3D12_RESOURCE_STATE_COPY_DEST;
    GpuBuffer m_cpuInverseTransposeMatrices;
    GpuBuffer m_cpuInverseTransposeUpload[FrameCount];
    D3D12_RESOURCE_STATES m_cpuInverseTransposeState = D3D12_RESOURCE_STATE_COPY_DEST;

    // glTF/GLB animation path. The CPU stages current and previous bone
    // matrices for DEFAULT-heap copies and, when requested, mirrors animated-tet quality classification
    // with a multi-threaded pass. Compute shaders then skin the cage, choose the
    // final static-vs-dynamic mode, selectively skin direct mini-mesh vertices,
    // and write the GPU TLAS instance descriptor buffer.
    GpuBuffer m_gpuAnimationConstants;
    GpuBuffer m_gpuAnimationConstantsUpload[FrameCount];
    GpuBuffer m_gpuBoneMatrices;
    GpuBuffer m_gpuBoneMatricesUpload[FrameCount];
    GpuBuffer m_gpuPrevBoneMatrices;
    GpuBuffer m_gpuPrevBoneMatricesUpload[FrameCount];
    D3D12_RESOURCE_STATES m_gpuAnimationConstantsState = D3D12_RESOURCE_STATE_COPY_DEST;
    D3D12_RESOURCE_STATES m_gpuBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    D3D12_RESOURCE_STATES m_gpuPrevBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    std::vector<GpuBoneMatrix> m_cpuCurrentBoneMatrices;
    std::vector<GpuBoneMatrix> m_cpuPreviousBoneMatrices;
    GpuBuffer m_gpuRestVertices;
    GpuBuffer m_gpuInfluenceRanges;
    GpuBuffer m_gpuInfluences;
    GpuBuffer m_gpuTets;
    GpuBuffer m_gpuInstanceInfos;
    GpuBuffer m_gpuSkinnedVertices;
    GpuBuffer m_gpuPrevSkinnedVertices;
    GpuBuffer m_cpuSkinnedVerticesUpload[FrameCount];
    GpuBuffer m_cpuPrevSkinnedVerticesUpload[FrameCount];
    GpuBuffer m_gpuInstanceDescs;
    // BuildInstanceDescsCS writes one copy/tet inverse-transpose matrix here.
    // Raster shaders reuse it for all vertices owned by that descriptor.
    GpuBuffer m_gpuInverseTransposeMatrices;

    // Data used by the closest-hit shader to find the hit triangle inside the
    // owning mini-mesh, fetch rest or dynamically skinned normals, and compute
    // TAA-style projected motion vectors. The first set of buffers is static OBJ data; the skinned buffers below are
    // rewritten by the compute path whenever a glTF/GLB skeleton drives the cage.

    // Low 28 bits: owning tet index. High four bits: tet-face mask for actual
    // shared mini-mesh border edges. The compute shader first rejects vertices
    // belonging to affine/static-BLAS tets, then consults the neighbor table and
    // snaps a selected dynamic vertex only when a marked face currently borders
    // an affine/static-BLAS tet.
    // GPU-local per-tet `te` reconstruction-error vector, populated through
    // transient staging and consumed by the compute shader's strict
    // error > threshold dynamic-BLAS predicate.
    GpuBuffer m_gpuTetReconstructionErrors;

    // CPU-computed conservative candidate mask for the optional animated-tet
    // quality fallback. BuildInstanceDescsCS repeats the quality test and uses
    // this mask as a safety gate, guaranteeing that every GPU-selected quality
    // fallback BLAS was included in the CPU's selective update set.
    GpuBuffer m_gpuTetQualityCandidates;
    GpuBuffer m_gpuTetRenderModes;
    D3D12_RESOURCE_STATES m_gpuSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuPrevSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    D3D12_RESOURCE_STATES m_gpuInstanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    D3D12_RESOURCE_STATES m_gpuInverseTransposeState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    uint32_t m_gpuBoneCount = 0;
    uint32_t m_totalMicroVertexCount = 0;
    uint32_t m_totalAnimatedCageVertexCount = 0;
    uint32_t m_totalTetInstanceCount = 0;
    uint32_t m_totalTetStateCount = 0;

    // Per-frame CPU mirror of the quality selector. The current and previous
    // cage poses plus the candidate mask are reused to avoid allocations. The
    // mask is a conservative superset of the GPU quality decision, so selective
    // BLAS updates remain safe across small CPU/GPU floating-point differences.

    // The CPU cage-keyframe fallback keeps copy-major current/previous cage
    // correspondence using the same deterministic phase and grid schedule as
    // skeletal playback. These arrays are also ready for the later shadow pass.
    std::vector<SampleMath::Vec3> m_cpuPreviousCageVertices;

    SampleMath::Vec3 m_sceneBoundsMin = {};
    SampleMath::Vec3 m_sceneBoundsMax = {};
    SampleMath::Vec3 m_groundCenter = {};
    float m_groundY = 0.0f;
    float m_groundHalfExtent = 1.0f;
    float m_shadowBias = 1.0e-4f;
    float m_shadowRayMaxDistance = 1000.0f;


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
    bool m_tetGpuLocalAuditCompleted = false;
    bool m_fullMeshGpuLocalAuditCompleted = false;
    uint32_t m_frameCounter = 0;
};
