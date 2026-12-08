// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Static per-tet BLASes, animated affine instances, TLAS update, and the
// affine hit-attribute plus bounded, mipmapped glTF base-color texture path
// used by the Vulkan sample.

#pragma once

#include "StartupProgress.h"
#include "VulkanSampleCamera.h"

#ifndef VK_USE_PLATFORM_WIN32_KHR
#define VK_USE_PLATFORM_WIN32_KHR
#endif
#include <vulkan/vulkan.h>

#include <cstdint>
#include <string>
#include <vector>

struct TetCageScene;
class VulkanTetDeformation;

class VulkanTetRayTracing
{
public:
    struct Context
    {
        VkPhysicalDevice physicalDevice = VK_NULL_HANDLE;
        VkDevice device = VK_NULL_HANDLE;
        VkQueue graphicsQueue = VK_NULL_HANDLE;
        std::uint32_t graphicsQueueFamily = 0;
        bool enableShadows = true;
    };

    VulkanTetRayTracing() = default;
    ~VulkanTetRayTracing();

    VulkanTetRayTracing(const VulkanTetRayTracing&) = delete;
    VulkanTetRayTracing& operator=(const VulkanTetRayTracing&) = delete;

    void initialize(
        const Context& context,
        const TetCageScene& scene,
        const VulkanTetDeformation& deformation,
        const StartupProgressCallback& progress = {});

    // Swapchain-dependent storage is deliberately separate from the BLAS,
    // TLAS, pipeline, and SBT so resize never rebuilds static geometry.
    void createSwapchainResources(
        VkExtent2D extent,
        VkFormat swapchainFormat);
    void destroySwapchainResources() noexcept;

    // Records one serialized affine-instance/TLAS update followed by a primary
    // ray dispatch with directional shadows and transfer into the acquired present image.
    void recordFrame(
        VkCommandBuffer commandBuffer,
        VkImage swapchainImage) const;

    const VulkanSampleCamera& camera() const noexcept { return m_view; }
    void setCamera(const VulkanSampleCamera& camera) noexcept;

    const std::string& summary() const noexcept { return m_summary; }
    std::uint32_t blasCount() const noexcept
    {
        return static_cast<std::uint32_t>(m_blases.size());
    }

private:
    struct Buffer
    {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkDeviceSize size = 0;
        void* mapped = nullptr;
        bool hostCoherent = false;
    };

    struct AccelerationStructure
    {
        Buffer storage;
        VkAccelerationStructureKHR handle = VK_NULL_HANDLE;
        VkDeviceAddress address = 0;
        std::uint32_t tetIndex = 0;
    };

    struct TextureResource
    {
        VkImage image = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkImageView view = VK_NULL_HANDLE;
        VkSampler sampler = VK_NULL_HANDLE;
        std::uint32_t width = 0;
        std::uint32_t height = 0;
        std::uint32_t mipLevels = 0;
    };

    struct Dispatch
    {
        PFN_vkCreateAccelerationStructureKHR createAccelerationStructure = nullptr;
        PFN_vkDestroyAccelerationStructureKHR destroyAccelerationStructure = nullptr;
        PFN_vkGetAccelerationStructureBuildSizesKHR getBuildSizes = nullptr;
        PFN_vkCmdBuildAccelerationStructuresKHR cmdBuild = nullptr;
        PFN_vkGetAccelerationStructureDeviceAddressKHR getAddress = nullptr;
        PFN_vkCreateRayTracingPipelinesKHR createRayTracingPipelines = nullptr;
        PFN_vkGetRayTracingShaderGroupHandlesKHR getShaderGroupHandles = nullptr;
        PFN_vkCmdTraceRaysKHR cmdTraceRays = nullptr;
    };

    void loadDispatch();
    void createCommandResources();
    void createStaticGeometryAndBlases(
        const TetCageScene& scene,
        const StartupProgressCallback& progress);
    void createInstanceResources(const TetCageScene& scene);
    void createTopLevelAccelerationStructure();
    void createBaseColorTextures(
        const TetCageScene& scene,
        const VulkanTetDeformation& deformation,
        const StartupProgressCallback& progress);
    void createInstancePipeline(const VulkanTetDeformation& deformation);
    void createRayPipeline();
    void createShaderBindingTable();
    void createRayDescriptors(const VulkanTetDeformation& deformation);
    void updateRayOutputDescriptor();
    void buildCamera(const TetCageScene& scene);
    void updateCameraPushConstants() noexcept;

    void createBuffer(
        VkDeviceSize size,
        VkBufferUsageFlags usage,
        VkMemoryPropertyFlags requiredMemory,
        VkMemoryPropertyFlags preferredMemory,
        Buffer& destination);
    void uploadDeviceBuffer(
        const void* data,
        VkDeviceSize size,
        VkBufferUsageFlags usage,
        Buffer& destination);
    std::uint32_t findMemoryType(
        std::uint32_t typeBits,
        VkMemoryPropertyFlags required,
        VkMemoryPropertyFlags preferred,
        bool& hostCoherent) const;
    VkDeviceAddress bufferAddress(VkBuffer buffer) const;
    void destroyBuffer(Buffer& buffer) noexcept;
    void flushMappedBuffer(
        const Buffer& buffer,
        VkDeviceSize offset,
        VkDeviceSize size);

    void beginCommands();
    void submitCommands();
    void destroyAccelerationStructure(
        AccelerationStructure& accelerationStructure) noexcept;
    void destroyTexture(TextureResource& texture) noexcept;
    void destroy() noexcept;

    VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
    VkPhysicalDeviceProperties m_physicalDeviceProperties{};
    VkPhysicalDeviceMemoryProperties m_memoryProperties{};
    VkPhysicalDeviceRayTracingPipelinePropertiesKHR m_rayProperties{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_PROPERTIES_KHR};
    VkPhysicalDeviceAccelerationStructurePropertiesKHR m_accelerationProperties{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_PROPERTIES_KHR};
    VkDevice m_device = VK_NULL_HANDLE;
    VkQueue m_graphicsQueue = VK_NULL_HANDLE;
    std::uint32_t m_graphicsQueueFamily = 0;
    Dispatch m_dispatch;

    VkCommandPool m_commandPool = VK_NULL_HANDLE;
    VkCommandBuffer m_commandBuffer = VK_NULL_HANDLE;
    VkFence m_fence = VK_NULL_HANDLE;

    Buffer m_blasVertices;
    Buffer m_blasIndices;
    Buffer m_blasScratch;
    std::vector<AccelerationStructure> m_blases;

    Buffer m_instanceSources;
    Buffer m_instances;
    AccelerationStructure m_tlas;
    Buffer m_tlasScratch;
    std::uint32_t m_instanceCount = 0;

    // Descriptor slot zero is always a 1x1 white sRGB fallback. Remaining
    // slots correspond to VulkanTetDeformation::textureRequests(), with separate
    // sRGB color and linear normal images. Slot zero disables normal sampling.
    std::vector<TextureResource> m_baseColorTextures;

    VkDescriptorSetLayout m_instanceDescriptorSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool m_instanceDescriptorPool = VK_NULL_HANDLE;
    VkDescriptorSet m_instanceDescriptorSet = VK_NULL_HANDLE;
    VkPipelineLayout m_instancePipelineLayout = VK_NULL_HANDLE;
    VkPipeline m_instancePipeline = VK_NULL_HANDLE;

    VkDescriptorSetLayout m_rayDescriptorSetLayout = VK_NULL_HANDLE;
    VkDescriptorPool m_rayDescriptorPool = VK_NULL_HANDLE;
    VkDescriptorSet m_rayDescriptorSet = VK_NULL_HANDLE;
    VkPipelineLayout m_rayPipelineLayout = VK_NULL_HANDLE;
    VkPipeline m_rayPipeline = VK_NULL_HANDLE;
    Buffer m_shaderBindingTable;
    VkStridedDeviceAddressRegionKHR m_raygenRegion{};
    VkStridedDeviceAddressRegionKHR m_missRegion{};
    VkStridedDeviceAddressRegionKHR m_hitRegion{};
    VkStridedDeviceAddressRegionKHR m_callableRegion{};

    VkImage m_outputImage = VK_NULL_HANDLE;
    VkDeviceMemory m_outputMemory = VK_NULL_HANDLE;
    VkImageView m_outputView = VK_NULL_HANDLE;
    VkExtent2D m_extent{};
    VkFormat m_outputFormat = VK_FORMAT_R8G8B8A8_UNORM;

    // Four vec4 rows: camera origin, forward, horizontal, and vertical.
    float m_camera[16]{};
    // Immutable shadow constants: enabled, scene bias, two reserved values.
    float m_shadowParameters[4]{};
    std::uint32_t m_recursionDepth = 1u;
    VulkanSampleCamera m_view;
    std::string m_summary;
};
