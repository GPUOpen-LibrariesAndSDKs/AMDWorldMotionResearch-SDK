// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Device-local Vulkan scene/material/UV buffers and current/previous cage
// deformation. Base-color image ownership remains in the ray-tracing owner.

#pragma once

#include "StartupProgress.h"
#include "VulkanNormalMapContract.h"

#ifndef VK_USE_PLATFORM_WIN32_KHR
#define VK_USE_PLATFORM_WIN32_KHR
#endif
#include <vulkan/vulkan.h>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

struct TetCageScene;

// Static cage/fragment data, hit attributes/materials, and animated outputs
// live in device-local memory. Host-visible memory is restricted to bounded
// upload and diagnostic-readback staging buffers.
class VulkanTetDeformation
{
public:
    // Slot zero is white; normal slot zero disables perturbation. The same
    // 64-entry table holds at most 63 authored color/normal views combined.
    static constexpr std::uint32_t MaxBaseColorTextureDescriptors = 64u;

    struct Context
    {
        VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
        VkDevice device = VK_NULL_HANDLE;
        VkQueue computeQueue = VK_NULL_HANDLE;
        std::uint32_t computeQueueFamily = 0;
        std::uint32_t graphicsQueueFamily = 0;
    };

    VulkanTetDeformation() = default;
    ~VulkanTetDeformation();

    VulkanTetDeformation(const VulkanTetDeformation&) = delete;
    VulkanTetDeformation& operator=(const VulkanTetDeformation&) = delete;

    void initialize(
        const Context& context,
        const TetCageScene& scene,
        const StartupProgressCallback& progress = {});

    // currentTimeSeconds is the pose requested for this frame;
    // previousPresentedTimeSeconds is the pose from the last presented frame.
    // This distinction preserves motion-history semantics when acquire or
    // presentation is interrupted by swapchain recreation.
    void update(
        const TetCageScene& scene,
        float currentTimeSeconds,
        float previousPresentedTimeSeconds,
        VkSemaphore signalSemaphore = VK_NULL_HANDLE);
    void waitIdle();

    VkBuffer currentCageBuffer() const noexcept
    {
        return m_currentCage.buffer;
    }
    VkBuffer previousCageBuffer() const noexcept
    {
        return m_previousCage.buffer;
    }
    VkBuffer referenceCageBuffer() const noexcept
    {
        return m_restVertices.buffer;
    }
    VkBuffer tetBuffer() const noexcept { return m_tets.buffer; }
    VkBuffer fragmentReferenceVertexBuffer() const noexcept
    {
        return m_fragmentBindVertices.buffer;
    }
    VkBuffer fragmentIndexBuffer() const noexcept
    {
        return m_fragmentIndices.buffer;
    }
    VkBuffer fragmentRangeBuffer() const noexcept
    {
        return m_fragmentRanges.buffer;
    }
    VkBuffer fragmentShadingAttributeBuffer() const noexcept
    {
        return m_fragmentShadingAttributes.buffer;
    }
    VkBuffer fragmentTriangleMaterialBuffer() const noexcept
    {
        return m_fragmentTriangleMaterials.buffer;
    }
    VkBuffer fragmentMaterialBuffer() const noexcept
    {
        return m_fragmentMaterials.buffer;
    }

    std::uint32_t cageVertexCount() const noexcept { return m_vertexCount; }
    std::uint32_t tetCount() const noexcept { return m_tetCount; }
    std::uint32_t fragmentVertexCount() const noexcept
    {
        return m_fragmentVertexCount;
    }
    std::uint32_t fragmentIndexCount() const noexcept
    {
        return m_fragmentIndexCount;
    }
    std::uint32_t fragmentMaterialCount() const noexcept
    {
        return m_fragmentMaterialCount;
    }
    const std::vector<VulkanNormalMaps::TextureRequest>& textureRequests() const noexcept
    {
        return m_textureRequests;
    }
    bool usesGpuSkinning() const noexcept { return m_usesGpuSkinning; }
    const std::string& summary() const noexcept { return m_summary; }

private:
    struct Buffer
    {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkDeviceSize size = 0;
        void* mapped = nullptr;
        bool hostCoherent = false;
    };

    void createCommandResources();
    void createSceneBuffers(
        const TetCageScene& scene,
        const StartupProgressCallback& progress);
    void createComputePipeline();
    void createDescriptors();
    void createKeyframePipeline();
    void createKeyframeDescriptors();
    void validateGpuResults(
        const TetCageScene& scene,
        float currentTimeSeconds,
        float previousTimeSeconds);

    void createBuffer(
        VkDeviceSize size,
        VkBufferUsageFlags usage,
        VkMemoryPropertyFlags requiredMemory,
        VkMemoryPropertyFlags preferredMemory,
        Buffer& destination);
    std::uint32_t findMemoryType(
        std::uint32_t typeBits,
        VkMemoryPropertyFlags required,
        VkMemoryPropertyFlags preferred,
        bool& hostCoherent) const;
    void destroyBuffer(Buffer& buffer) noexcept;
    void flushMappedBuffer(const Buffer& buffer, VkDeviceSize offset, VkDeviceSize size);
    void invalidateMappedBuffer(const Buffer& buffer, VkDeviceSize offset, VkDeviceSize size);
    void beginCommands();
    void submitCommands(
        bool waitForCompletion,
        VkSemaphore signalSemaphore = VK_NULL_HANDLE);
    void waitForFence();
    void destroy() noexcept;

    VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
    VkPhysicalDeviceProperties m_physicalDeviceProperties{};
    VkPhysicalDeviceMemoryProperties m_memoryProperties{};
    VkDevice m_device = VK_NULL_HANDLE;
    VkQueue m_computeQueue = VK_NULL_HANDLE;
    std::uint32_t m_computeQueueFamily = 0;
    std::uint32_t m_graphicsQueueFamily = 0;

    VkCommandPool m_commandPool = VK_NULL_HANDLE;
    VkCommandBuffer m_commandBuffer = VK_NULL_HANDLE;
    VkFence m_computeFence = VK_NULL_HANDLE;
    bool m_computeInFlight = false;

    VkDescriptorSetLayout m_descriptorSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool m_descriptorPool = VK_NULL_HANDLE;
    VkDescriptorSet m_descriptorSet = VK_NULL_HANDLE;
    VkPipelineLayout m_pipelineLayout = VK_NULL_HANDLE;
    VkPipeline m_pipeline = VK_NULL_HANDLE;

    VkDescriptorSetLayout m_keyframeDescriptorSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool m_keyframeDescriptorPool = VK_NULL_HANDLE;
    VkDescriptorSet m_keyframeDescriptorSet = VK_NULL_HANDLE;
    VkPipelineLayout m_keyframePipelineLayout = VK_NULL_HANDLE;
    VkPipeline m_keyframePipeline = VK_NULL_HANDLE;

    Buffer m_restVertices;
    Buffer m_tets;
    Buffer m_influenceRanges;
    Buffer m_influences;
    Buffer m_currentBones;
    Buffer m_previousBones;
    // All matching-topology cage frames are immutable after startup. The
    // keyframe compute shader indexes this device-local array directly.
    Buffer m_keyframeVertices;
    Buffer m_currentCage;
    Buffer m_previousCage;

    Buffer m_fragmentBindVertices;
    Buffer m_fragmentVertexTetIndices;
    Buffer m_fragmentIndices;
    Buffer m_fragmentRanges;
    Buffer m_fragmentShadingAttributes;
    Buffer m_fragmentTriangleMaterials;
    Buffer m_fragmentMaterials;

    Buffer m_boneUpload;
    Buffer m_cpuCageUpload;
    Buffer m_readback;

    std::uint32_t m_vertexCount = 0;
    std::uint32_t m_tetCount = 0;
    std::uint32_t m_boneCount = 0;
    std::uint32_t m_keyframeCount = 0;
    std::uint32_t m_fragmentVertexCount = 0;
    std::uint32_t m_fragmentIndexCount = 0;
    std::uint32_t m_fragmentMaterialCount = 0;
    // Source glTF texture indices in descriptor-slot order, excluding the
    // white fallback at slot zero.
    std::vector<VulkanNormalMaps::TextureRequest> m_textureRequests;
    bool m_usesGpuSkinning = false;
    bool m_usesGpuKeyframes = false;
    bool m_initialized = false;
    std::string m_summary;
};
