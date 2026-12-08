// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include "StartupProgress.h"
#include "VulkanTetDeformation.h"
#include "VulkanTetRayTracing.h"

#include <windows.h>

#ifndef VK_USE_PLATFORM_WIN32_KHR
#define VK_USE_PLATFORM_WIN32_KHR
#endif
#include <vulkan/vulkan.h>

#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

struct TetCageScene;

// Backend-only options shared by the independent skinned and keyframe sample
// command lines. Keeping this type here prevents either executable from
// compiling the platform against the other sample's CLI structure.
struct VulkanPlatformOptions
{
    std::optional<std::uint32_t> gpuIndex;
    bool enableValidation = false;
    bool enableVsync = true;
    bool enableShadows = true;
};

// Owns the Windows-facing Vulkan objects, deformation producer, and the
// static-BLAS/animated-TLAS primary-ray presentation path.
class VulkanPlatform
{
public:
    // The owned backend types are complete above, so constructor cleanup and
    // unique_ptr destruction are valid in every translation unit. Keeping the
    // trivial constructor inline also removes it from the linker boundary.
    VulkanPlatform() = default;
    ~VulkanPlatform();

    VulkanPlatform(const VulkanPlatform&) = delete;
    VulkanPlatform& operator=(const VulkanPlatform&) = delete;

    void initialize(
        HWND window,
        const VulkanPlatformOptions& options,
        const TetCageScene& scene,
        const StartupProgressCallback& progress = {});
    bool drawFrame(
        const TetCageScene& scene,
        float currentTimeSeconds,
        float previousPresentedTimeSeconds);
    void requestResize();
    void waitIdle();

    const VulkanSampleCamera& camera() const noexcept { return m_tetRayTracing->camera(); }
    void setCamera(const VulkanSampleCamera& camera) noexcept { m_tetRayTracing->setCamera(camera); }

    const std::string& summary() const noexcept { return m_summary; }
    std::uint64_t presentedFrameCount() const noexcept
    {
        return m_presentedFrameCount;
    }

private:
    // The sample intentionally serializes one shared instance buffer and TLAS.
    // A future performance pass can duplicate those resources per frame.
    static constexpr std::uint32_t FramesInFlight = 1;

    struct QueueFamilies
    {
        std::optional<std::uint32_t> graphics;
        std::optional<std::uint32_t> compute;
        std::optional<std::uint32_t> present;

        bool complete() const noexcept
        {
            return graphics.has_value() &&
                   compute.has_value() &&
                   present.has_value();
        }
    };

    struct SwapchainSupport
    {
        VkSurfaceCapabilitiesKHR capabilities{};
        std::vector<VkSurfaceFormatKHR> formats;
        std::vector<VkPresentModeKHR> presentModes;
    };

    struct DeviceCandidate
    {
        VkPhysicalDevice device = VK_NULL_HANDLE;
        VkPhysicalDeviceProperties properties{};
        QueueFamilies queues;
        int score = -1;
    };

    struct FrameSync
    {
        VkSemaphore imageAvailable = VK_NULL_HANDLE;
        VkSemaphore deformationReady = VK_NULL_HANDLE;
        VkFence fence = VK_NULL_HANDLE;
    };

    void createInstance(bool enableValidation);
    void createDebugMessenger();
    void createSurface();
    void selectPhysicalDevice(const VulkanPlatformOptions& options);
    void createDevice();
    void createCommandPool();
    void createSwapchain();
    void createCommandBuffers();
    void recordCommandBuffer(std::size_t imageIndex);
    void createFrameSynchronization();
    void recreateSwapchain();

    QueueFamilies findQueueFamilies(VkPhysicalDevice device) const;
    SwapchainSupport querySwapchainSupport(VkPhysicalDevice device) const;
    DeviceCandidate evaluateDevice(
        VkPhysicalDevice device,
        std::uint32_t enumerationIndex,
        std::string& rejectionReason) const;

    void destroySwapchainResources() noexcept;
    void destroy() noexcept;
    void buildSummary();

    HWND m_window = nullptr;
    bool m_validationEnabled = false;
    bool m_vsyncEnabled = true;
    bool m_resizeRequested = false;

    VkInstance m_instance = VK_NULL_HANDLE;
    VkDebugUtilsMessengerEXT m_debugMessenger = VK_NULL_HANDLE;
    VkSurfaceKHR m_surface = VK_NULL_HANDLE;
    VkPhysicalDevice m_physicalDevice = VK_NULL_HANDLE;
    VkPhysicalDeviceProperties m_physicalDeviceProperties{};
    VkDevice m_device = VK_NULL_HANDLE;

    QueueFamilies m_queueFamilies;
    VkQueue m_graphicsQueue = VK_NULL_HANDLE;
    VkQueue m_computeQueue = VK_NULL_HANDLE;
    VkQueue m_presentQueue = VK_NULL_HANDLE;

    VkSwapchainKHR m_swapchain = VK_NULL_HANDLE;
    VkFormat m_swapchainFormat = VK_FORMAT_UNDEFINED;
    VkExtent2D m_swapchainExtent{};
    VkPresentModeKHR m_presentMode = VK_PRESENT_MODE_FIFO_KHR;
    std::vector<VkImage> m_swapchainImages;

    VkCommandPool m_commandPool = VK_NULL_HANDLE;
    std::vector<VkCommandBuffer> m_commandBuffers;
    std::vector<std::uint64_t> m_commandCameraRevisions;
    std::array<FrameSync, FramesInFlight> m_frames{};
    std::vector<VkSemaphore> m_renderFinishedSemaphores;
    std::vector<VkFence> m_imageFences;
    std::uint32_t m_currentFrame = 0;
    std::uint64_t m_presentedFrameCount = 0;

    std::unique_ptr<VulkanTetDeformation> m_tetDeformation;
    std::unique_ptr<VulkanTetRayTracing> m_tetRayTracing;

    std::string m_summary;
};
