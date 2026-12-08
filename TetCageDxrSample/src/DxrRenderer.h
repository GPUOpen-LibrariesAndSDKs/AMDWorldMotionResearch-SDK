// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// DxrRenderer owns GPU scene resources: BLAS/TLAS buffers, cage-keyframe buffers,
// shader tables, descriptor heaps, raytracing pipeline state, output textures,
// and the compute pipelines that build animated instance descriptors. The public
// surface is intentionally small: initialize(), resize(), and render().
// -----------------------------------------------------------------------------

#include "CameraController.h"
#include "D3D12Context.h"
#include "SceneData.h"
#include "ShaderCompiler.h"

#include <chrono>
#include <functional>
#include <string>
#include <vector>

namespace tetdxr
{
    using StartupProgressCallback = std::function<void(int, const std::wstring&)>;

    class DxrRenderer
    {
    public:
        void initialize(
            D3D12Context* context,
            TetScene scene,
            int width,
            int height,
            const StartupProgressCallback& progress = {});
        void resize(int width, int height);
        void render(
            const CagePlaybackPose& pose,
            const CameraView& camera,
            const std::function<void()>& startupWaitHeartbeat = {});
        const TetScene& scene() const { return m_scene; }

    private:
        struct BlasRecord
        {
            int tetIndex = -1;
            uint32_t miniMeshIndex = 0;
            ComPtr<ID3D12Resource> vertexBuffer;
            ComPtr<ID3D12Resource> indexBuffer;
            ComPtr<ID3D12Resource> geometryTransformBuffer;
            ComPtr<ID3D12Resource> scratch;
            ComPtr<ID3D12Resource> result;
            uint32_t indexCount = 0;
            uint32_t vertexCount = 0;
        };

        struct CameraConstants
        {
            // Current camera used by ray generation and current-world projection.
            Float3 eye; float pad0 = 0.0f;
            Float3 right; float pad1 = 0.0f;
            Float3 up; float pad2 = 0.0f;
            Float3 forward; float pad3 = 0.0f;
            float tanHalfFovY = 0.0f;
            float aspect = 1.0f;
            uint32_t frameIndex = 0;
            uint32_t instanceCount = 0;

            // Previous rendered camera used to project the previous-world point.
            // Motion is written in normalized texture coordinates as
            // previousUv - currentUv, so currentUv + motion samples history.
            Float3 previousEye; float previousTanHalfFovY = 0.0f;
            Float3 previousRight; float previousAspect = 1.0f;
            Float3 previousUp; float pad4 = 0.0f;
            Float3 previousForward; float pad5 = 0.0f;
        };

        static_assert(sizeof(CameraConstants) == 144,
            "CameraConstants must match the b0 layout in Raytracing.hlsl.");


        struct InstanceBuildConstants
        {
            uint32_t instanceCount = 0;
            uint32_t vertexCount = 0;
            float alpha = 0.0f;
            uint32_t pad0 = 0;
        };

        struct GpuRestTransform
        {
            float restV0[3] = {};
            uint32_t valid = 0;
            float invRow0[4] = {};
            float invRow1[4] = {};
            float invRow2[4] = {};
        };

        struct GpuInstanceInfo
        {
            uint32_t tetIndex = 0;
            uint32_t accelerationStructureLo = 0;
            uint32_t accelerationStructureHi = 0;
            uint32_t instanceId = 0;
        };

        struct ShadingMeshInfo
        {
            uint32_t firstIndex = 0;
            uint32_t tetIndex = 0;
            uint32_t firstTriangle = 0;
            uint32_t pad1 = 0;
        };

        struct GpuTriangleShading
        {
            uint32_t materialIndex = 0xffffffffu;
            uint32_t tangentMode = 0;
            uint32_t pad0 = 0;
            uint32_t pad1 = 0;
        };

        struct GpuMaterial
        {
            Float4 baseColorFactor{ 1.0f, 1.0f, 1.0f, 1.0f };
            uint32_t normalTextureIndex = 0xffffffffu;
            float normalScale = 1.0f;
            uint32_t flags = 0; // bit 0 = doubleSided
            uint32_t normalMipCount = 0;
            float normalWidth = 0.0f;
            float normalHeight = 0.0f;
            float pad0 = 0.0f;
            float pad1 = 0.0f;
        };

        struct NormalMapTexture
        {
            ComPtr<ID3D12Resource> resource;
            uint32_t width = 0;
            uint32_t height = 0;
            uint32_t mipCount = 0;
        };

        static constexpr uint32_t MaxNormalMapTextures = 64u;
        static_assert(sizeof(ShadingMeshInfo) == 16, "ShadingMeshInfo must match HLSL.");
        static_assert(sizeof(GpuTriangleShading) == 16, "GpuTriangleShading must match HLSL.");
        static_assert(sizeof(GpuMaterial) == 48, "GpuMaterial must match HLSL.");

        void buildStaticBlases(const StartupProgressCallback& progress);
        void createTlasResources();
        void createInstanceBuildBuffers(
            std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers);
        void createInstanceBuildPipeline();
        void updateAnimatedCageForPose(const CagePlaybackPose& pose);
        void buildAnimatedCageIntoBuffer(const CagePlaybackPose& pose, uint32_t bufferIndex);
        void buildTlasForPose(const CagePlaybackPose& pose);
        void createNormalMapResources(const StartupProgressCallback& progress);
        void createRaytracingPipeline();
        void createGlobalRootSignature();
        void createShaderTable(
            std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers);
        void createOutputResources();
        void createSceneBuffers(
            const StartupProgressCallback& progress,
            std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers);
        void updateDescriptors();
        void updateCameraConstants(const CagePlaybackPose& pose, const CameraView& camera);
        void updateInstanceBuildConstants(const CagePlaybackPose& pose);
        ComPtr<ID3D12Resource> createDefaultBufferWithDataRecorded(
            const void* data,
            uint64_t size,
            D3D12_RESOURCE_STATES finalState,
            std::vector<ComPtr<ID3D12Resource>>& uploadStagingBuffers,
            D3D12_RESOURCE_FLAGS flags,
            const wchar_t* name);
        void writeUploadBuffer(
            ID3D12Resource* uploadBuffer,
            const void* data,
            uint64_t size,
            const char* context);
        void recordUploadToDefault(
            ID3D12Resource* destination,
            D3D12_RESOURCE_STATES& destinationState,
            ID3D12Resource* uploadBuffer,
            uint64_t size,
            D3D12_RESOURCE_STATES finalState);
        void validateGpuLocalResourcePolicy() const;

        D3D12Context* m_context = nullptr;
        TetScene m_scene;
        int m_width = 0;
        int m_height = 0;
        CagePlaybackPose m_lastBuiltPose = { static_cast<size_t>(-1), static_cast<size_t>(-1), -1.0f };

        std::vector<BlasRecord> m_blases;
        ComPtr<ID3D12Resource> m_tlasScratch;
        ComPtr<ID3D12Resource> m_tlasResult;
        ComPtr<ID3D12Resource> m_instanceDescBuffer;
        D3D12_RESOURCE_STATES m_instanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

        std::vector<ComPtr<ID3D12Resource>> m_cageFrameVertexBuffers;
        ComPtr<ID3D12Resource> m_animatedCageVertexBuffers[2];
        D3D12_RESOURCE_STATES m_animatedCageStates[2] = {
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS
        };
        uint32_t m_currentAnimatedCageBufferIndex = 0;
        uint32_t m_previousAnimatedCageBufferIndex = 1;
        bool m_animatedCageInitialized = false;
        ComPtr<ID3D12Resource> m_tetIndexBuffer;
        ComPtr<ID3D12Resource> m_restTransformBuffer;
        ComPtr<ID3D12Resource> m_instanceInfoBuffer;
        ComPtr<ID3D12Resource> m_instanceBuildConstantsBuffer;
        ComPtr<ID3D12Resource> m_instanceBuildConstantsUpload[D3D12Context::FrameCount];
        D3D12_RESOURCE_STATES m_instanceBuildConstantsState = D3D12_RESOURCE_STATE_COPY_DEST;
        ComPtr<ID3D12RootSignature> m_instanceBuildRootSignature;
        ComPtr<ID3D12PipelineState> m_tweenCagePso;
        ComPtr<ID3D12PipelineState> m_instanceBuildPso;

        ComPtr<ID3D12RootSignature> m_globalRootSignature;
        ComPtr<ID3D12StateObject> m_rtStateObject;
        ComPtr<ID3D12StateObjectProperties> m_rtStateProperties;
        ComPtr<ID3D12Resource> m_shaderTable;
        uint32_t m_shaderRecordSize = 0;
        uint64_t m_missTableOffset = 0;
        uint64_t m_hitGroupTableOffset = 0;

        ComPtr<ID3D12Resource> m_outputTexture;
        ComPtr<ID3D12Resource> m_motionVectorTexture;
        ComPtr<ID3D12DescriptorHeap> m_descriptorHeap;
        uint32_t m_srvUavDescriptorSize = 0;
        ComPtr<ID3D12Resource> m_colorBuffer;
        ComPtr<ID3D12Resource> m_shadingMeshInfoBuffer;
        ComPtr<ID3D12Resource> m_shadingIndexBuffer;
        ComPtr<ID3D12Resource> m_shadingPositionBuffer;
        ComPtr<ID3D12Resource> m_normalBuffer;
        ComPtr<ID3D12Resource> m_tangentBuffer;
        ComPtr<ID3D12Resource> m_texcoordBuffer;
        ComPtr<ID3D12Resource> m_vertexColorBuffer;
        ComPtr<ID3D12Resource> m_triangleShadingBuffer;
        ComPtr<ID3D12Resource> m_materialBuffer;
        std::vector<NormalMapTexture> m_normalMapTextures;
        ComPtr<ID3D12Resource> m_cameraBuffer;
        ComPtr<ID3D12Resource> m_cameraUpload[D3D12Context::FrameCount];
        D3D12_RESOURCE_STATES m_cameraBufferState = D3D12_RESOURCE_STATE_COPY_DEST;
        CameraView m_previousCamera;
        bool m_cameraHistoryInitialized = false;
    };
}
