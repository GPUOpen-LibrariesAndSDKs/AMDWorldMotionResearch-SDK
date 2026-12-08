// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "VulkanPlatform.h"
#include "VulkanSampleDiagnostics.h"

#include "SceneLoader.h"
#include "VulkanTetDeformation.h"
#include "VulkanTetRayTracing.h"

#include <algorithm>
#include <cstring>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace
{
constexpr std::array<const char*, 4> RequiredDeviceExtensions = {
    VK_KHR_SWAPCHAIN_EXTENSION_NAME,
    VK_KHR_DEFERRED_HOST_OPERATIONS_EXTENSION_NAME,
    VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME,
    VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME
};

void checkVk(VkResult result, const char* operation)
{
    if (result == VK_SUCCESS) return;
    std::ostringstream message;
    message << operation << " failed with VkResult " << static_cast<int>(result) << '.';
    throw std::runtime_error(message.str());
}

bool hasName(
    const std::vector<VkExtensionProperties>& properties,
    const char* requiredName)
{
    return std::any_of(
        properties.begin(),
        properties.end(),
        [requiredName](const VkExtensionProperties& property)
        {
            return std::strcmp(property.extensionName, requiredName) == 0;
        });
}

bool hasLayer(
    const std::vector<VkLayerProperties>& properties,
    const char* requiredName)
{
    return std::any_of(
        properties.begin(),
        properties.end(),
        [requiredName](const VkLayerProperties& property)
        {
            return std::strcmp(property.layerName, requiredName) == 0;
        });
}

VKAPI_ATTR VkBool32 VKAPI_CALL debugCallback(
    VkDebugUtilsMessageSeverityFlagBitsEXT severity,
    VkDebugUtilsMessageTypeFlagsEXT,
    const VkDebugUtilsMessengerCallbackDataEXT* callbackData,
    void*)
{
    if (severity >= VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT)
    {
        try
        {
            vulkanSampleDiagnostics().log(std::string("[Vulkan validation] ") +
                (callbackData && callbackData->pMessage
                    ? callbackData->pMessage : "No message"));
        }
        catch (...) {} // No C++ exception may cross Vulkan's C callback boundary.
    }
    return VK_FALSE;
}

VkDebugUtilsMessengerCreateInfoEXT debugMessengerCreateInfo()
{
    VkDebugUtilsMessengerCreateInfoEXT info{
        VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
    info.messageSeverity =
        VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT |
        VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    info.messageType =
        VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
        VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
        VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    info.pfnUserCallback = debugCallback;
    return info;
}

std::string versionText(std::uint32_t version)
{
    std::ostringstream output;
    output << VK_API_VERSION_MAJOR(version) << '.'
           << VK_API_VERSION_MINOR(version) << '.'
           << VK_API_VERSION_PATCH(version);
    return output.str();
}

const char* presentModeName(VkPresentModeKHR mode)
{
    switch (mode)
    {
    case VK_PRESENT_MODE_IMMEDIATE_KHR: return "immediate";
    case VK_PRESENT_MODE_MAILBOX_KHR: return "mailbox";
    case VK_PRESENT_MODE_FIFO_RELAXED_KHR: return "fifo-relaxed";
    case VK_PRESENT_MODE_FIFO_KHR: return "fifo";
    default: return "implementation-defined";
    }
}
} // namespace

VulkanPlatform::~VulkanPlatform()
{
    destroy();
}

void VulkanPlatform::initialize(
    HWND window,
    const VulkanPlatformOptions& options,
    const TetCageScene& scene,
    const StartupProgressCallback& progress)
{
    if (!window) throw std::runtime_error("VulkanPlatform requires a valid Win32 window.");
    m_window = window;
    m_validationEnabled = options.enableValidation;
    m_vsyncEnabled = options.enableVsync;

    try
    {
        reportStartupProgress(progress, 0.00f, "Checking Vulkan loader and instance capabilities");
        createInstance(options.enableValidation);
        createDebugMessenger();
        reportStartupProgress(progress, 0.16f, "Creating the Win32 Vulkan surface");
        createSurface();
        reportStartupProgress(progress, 0.25f, "Selecting a ray-tracing-capable Vulkan device");
        selectPhysicalDevice(options);
        reportStartupProgress(progress, 0.42f, "Creating Vulkan graphics, compute, and presentation queues");
        createDevice();
        createCommandPool();
        reportStartupProgress(progress, 0.49f, "Creating device-local scene and tet-deformation buffers");
        m_tetDeformation = std::make_unique<VulkanTetDeformation>();
        VulkanTetDeformation::Context deformationContext{};
        deformationContext.physicalDevice = m_physicalDevice;
        deformationContext.device = m_device;
        deformationContext.computeQueue = m_computeQueue;
        deformationContext.computeQueueFamily = *m_queueFamilies.compute;
        deformationContext.graphicsQueueFamily = *m_queueFamilies.graphics;
        m_tetDeformation->initialize(
            deformationContext,
            scene,
            mapStartupProgress(progress, 0.49f, 0.68f));

        reportStartupProgress(progress, 0.69f, "Creating static tet BLASes, animated TLAS, and ray pipeline");
        m_tetRayTracing = std::make_unique<VulkanTetRayTracing>();
        VulkanTetRayTracing::Context rayContext{};
        rayContext.physicalDevice = m_physicalDevice;
        rayContext.device = m_device;
        rayContext.graphicsQueue = m_graphicsQueue;
        rayContext.graphicsQueueFamily = *m_queueFamilies.graphics;
        rayContext.enableShadows = options.enableShadows;
        m_tetRayTracing->initialize(
            rayContext,
            scene,
            *m_tetDeformation,
            mapStartupProgress(progress, 0.69f, 0.90f));

        reportStartupProgress(progress, 0.91f, "Creating the ray-traced presentation swapchain");
        createSwapchain();
        m_tetRayTracing->createSwapchainResources(
            m_swapchainExtent, m_swapchainFormat);
        createCommandBuffers();
        reportStartupProgress(progress, 0.96f, "Creating per-frame Vulkan synchronization");
        createFrameSynchronization();
        buildSummary();
        reportStartupProgress(progress, 1.00f, "Vulkan platform layer ready");
    }
    catch (...)
    {
        destroy();
        throw;
    }
}

void VulkanPlatform::createInstance(bool enableValidation)
{
    std::uint32_t loaderVersion = VK_API_VERSION_1_0;
    const auto enumerateInstanceVersion =
        reinterpret_cast<PFN_vkEnumerateInstanceVersion>(
            vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkEnumerateInstanceVersion"));
    if (enumerateInstanceVersion)
        checkVk(enumerateInstanceVersion(&loaderVersion), "vkEnumerateInstanceVersion");
    if (loaderVersion < VK_API_VERSION_1_2)
    {
        throw std::runtime_error(
            "SkinnedTetCageVulkanRTSample requires a Vulkan 1.2 loader; found " +
            versionText(loaderVersion) + ".");
    }

    std::uint32_t extensionCount = 0;
    checkVk(
        vkEnumerateInstanceExtensionProperties(nullptr, &extensionCount, nullptr),
        "vkEnumerateInstanceExtensionProperties");
    std::vector<VkExtensionProperties> extensions(extensionCount);
    checkVk(
        vkEnumerateInstanceExtensionProperties(
            nullptr, &extensionCount, extensions.data()),
        "vkEnumerateInstanceExtensionProperties");

    std::vector<const char*> requestedExtensions = {
        VK_KHR_SURFACE_EXTENSION_NAME,
        VK_KHR_WIN32_SURFACE_EXTENSION_NAME
    };
    if (enableValidation)
        requestedExtensions.push_back(VK_EXT_DEBUG_UTILS_EXTENSION_NAME);
    for (const char* extension : requestedExtensions)
    {
        if (!hasName(extensions, extension))
            throw std::runtime_error(
                std::string("Required Vulkan instance extension is unavailable: ") +
                extension);
    }

    std::vector<const char*> requestedLayers;
    if (enableValidation)
    {
        std::uint32_t layerCount = 0;
        checkVk(
            vkEnumerateInstanceLayerProperties(&layerCount, nullptr),
            "vkEnumerateInstanceLayerProperties");
        std::vector<VkLayerProperties> layers(layerCount);
        checkVk(
            vkEnumerateInstanceLayerProperties(&layerCount, layers.data()),
            "vkEnumerateInstanceLayerProperties");
        constexpr const char* ValidationLayer = "VK_LAYER_KHRONOS_validation";
        if (!hasLayer(layers, ValidationLayer))
        {
            throw std::runtime_error(
                "Validation was requested, but VK_LAYER_KHRONOS_validation is unavailable. "
                "Install the Vulkan SDK runtime layers or pass --no-validation.");
        }
        requestedLayers.push_back(ValidationLayer);
    }

    VkApplicationInfo applicationInfo{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    applicationInfo.pApplicationName = "SkinnedTetCageVulkanRTSample";
    applicationInfo.applicationVersion = VK_MAKE_API_VERSION(0, 3, 0, 0);
    applicationInfo.pEngineName = "TetCageAPI sample";
    applicationInfo.engineVersion = VK_MAKE_API_VERSION(0, 3, 0, 0);
    applicationInfo.apiVersion = VK_API_VERSION_1_2;

    VkDebugUtilsMessengerCreateInfoEXT debugInfo = debugMessengerCreateInfo();
    VkInstanceCreateInfo createInfo{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    createInfo.pApplicationInfo = &applicationInfo;
    createInfo.enabledExtensionCount =
        static_cast<std::uint32_t>(requestedExtensions.size());
    createInfo.ppEnabledExtensionNames = requestedExtensions.data();
    createInfo.enabledLayerCount =
        static_cast<std::uint32_t>(requestedLayers.size());
    createInfo.ppEnabledLayerNames =
        requestedLayers.empty() ? nullptr : requestedLayers.data();
    createInfo.pNext = enableValidation ? &debugInfo : nullptr;
    checkVk(vkCreateInstance(&createInfo, nullptr, &m_instance), "vkCreateInstance");
}

void VulkanPlatform::createDebugMessenger()
{
    if (!m_validationEnabled) return;
    const auto create =
        reinterpret_cast<PFN_vkCreateDebugUtilsMessengerEXT>(
            vkGetInstanceProcAddr(m_instance, "vkCreateDebugUtilsMessengerEXT"));
    if (!create)
        throw std::runtime_error("vkCreateDebugUtilsMessengerEXT is unavailable.");
    VkDebugUtilsMessengerCreateInfoEXT createInfo = debugMessengerCreateInfo();
    checkVk(
        create(m_instance, &createInfo, nullptr, &m_debugMessenger),
        "vkCreateDebugUtilsMessengerEXT");
}

void VulkanPlatform::createSurface()
{
    VkWin32SurfaceCreateInfoKHR createInfo{
        VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
    createInfo.hinstance = GetModuleHandleW(nullptr);
    createInfo.hwnd = m_window;
    checkVk(
        vkCreateWin32SurfaceKHR(m_instance, &createInfo, nullptr, &m_surface),
        "vkCreateWin32SurfaceKHR");
}

VulkanPlatform::QueueFamilies VulkanPlatform::findQueueFamilies(
    VkPhysicalDevice device) const
{
    std::uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(device, &count, nullptr);
    std::vector<VkQueueFamilyProperties> properties(count);
    vkGetPhysicalDeviceQueueFamilyProperties(device, &count, properties.data());

    QueueFamilies families;
    for (std::uint32_t index = 0; index < count; ++index)
    {
        if (properties[index].queueCount == 0) continue;
        if (!families.graphics &&
            (properties[index].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0)
        {
            families.graphics = index;
        }
        if (!families.compute &&
            (properties[index].queueFlags & VK_QUEUE_COMPUTE_BIT) != 0)
        {
            families.compute = index;
        }

        VkBool32 presentSupported = VK_FALSE;
        checkVk(
            vkGetPhysicalDeviceSurfaceSupportKHR(
                device, index, m_surface, &presentSupported),
            "vkGetPhysicalDeviceSurfaceSupportKHR");
        if (!families.present && presentSupported == VK_TRUE)
            families.present = index;
    }

    // Prefer a dedicated compute queue when one is available. Cage deformation
    // then signals the graphics/RT consumer explicitly without changing the
    // logical-device contract.
    for (std::uint32_t index = 0; index < count; ++index)
    {
        const VkQueueFlags flags = properties[index].queueFlags;
        if (properties[index].queueCount != 0 &&
            (flags & VK_QUEUE_COMPUTE_BIT) != 0 &&
            (flags & VK_QUEUE_GRAPHICS_BIT) == 0)
        {
            families.compute = index;
            break;
        }
    }
    return families;
}

VulkanPlatform::SwapchainSupport VulkanPlatform::querySwapchainSupport(
    VkPhysicalDevice device) const
{
    SwapchainSupport support;
    checkVk(
        vkGetPhysicalDeviceSurfaceCapabilitiesKHR(
            device, m_surface, &support.capabilities),
        "vkGetPhysicalDeviceSurfaceCapabilitiesKHR");

    std::uint32_t count = 0;
    checkVk(
        vkGetPhysicalDeviceSurfaceFormatsKHR(
            device, m_surface, &count, nullptr),
        "vkGetPhysicalDeviceSurfaceFormatsKHR");
    support.formats.resize(count);
    if (count != 0)
    {
        checkVk(
            vkGetPhysicalDeviceSurfaceFormatsKHR(
                device, m_surface, &count, support.formats.data()),
            "vkGetPhysicalDeviceSurfaceFormatsKHR");
    }

    count = 0;
    checkVk(
        vkGetPhysicalDeviceSurfacePresentModesKHR(
            device, m_surface, &count, nullptr),
        "vkGetPhysicalDeviceSurfacePresentModesKHR");
    support.presentModes.resize(count);
    if (count != 0)
    {
        checkVk(
            vkGetPhysicalDeviceSurfacePresentModesKHR(
                device, m_surface, &count, support.presentModes.data()),
            "vkGetPhysicalDeviceSurfacePresentModesKHR");
    }
    return support;
}

VulkanPlatform::DeviceCandidate VulkanPlatform::evaluateDevice(
    VkPhysicalDevice device,
    std::uint32_t enumerationIndex,
    std::string& rejectionReason) const
{
    DeviceCandidate candidate;
    candidate.device = device;
    vkGetPhysicalDeviceProperties(device, &candidate.properties);
    if (candidate.properties.apiVersion < VK_API_VERSION_1_2)
    {
        rejectionReason = "Vulkan 1.2 is required";
        return candidate;
    }

    std::uint32_t extensionCount = 0;
    checkVk(
        vkEnumerateDeviceExtensionProperties(
            device, nullptr, &extensionCount, nullptr),
        "vkEnumerateDeviceExtensionProperties");
    std::vector<VkExtensionProperties> extensions(extensionCount);
    checkVk(
        vkEnumerateDeviceExtensionProperties(
            device, nullptr, &extensionCount, extensions.data()),
        "vkEnumerateDeviceExtensionProperties");
    for (const char* extension : RequiredDeviceExtensions)
    {
        if (!hasName(extensions, extension))
        {
            rejectionReason =
                std::string("missing device extension ") + extension;
            return candidate;
        }
    }

    candidate.queues = findQueueFamilies(device);
    if (!candidate.queues.complete())
    {
        rejectionReason = "graphics, compute, and present queues are required";
        return candidate;
    }
    const SwapchainSupport swapchain = querySwapchainSupport(device);
    if (swapchain.formats.empty() || swapchain.presentModes.empty())
    {
        rejectionReason = "surface has no usable swapchain format or present mode";
        return candidate;
    }

    VkPhysicalDeviceRayTracingPipelineFeaturesKHR rayTracing{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_FEATURES_KHR};
    VkPhysicalDeviceAccelerationStructureFeaturesKHR accelerationStructure{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    VkPhysicalDeviceVulkan12Features vulkan12{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    vulkan12.pNext = &accelerationStructure;
    accelerationStructure.pNext = &rayTracing;
    VkPhysicalDeviceFeatures2 features{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};
    features.pNext = &vulkan12;
    vkGetPhysicalDeviceFeatures2(device, &features);

    if (accelerationStructure.accelerationStructure != VK_TRUE ||
        rayTracing.rayTracingPipeline != VK_TRUE)
    {
        rejectionReason =
            "KHR acceleration-structure and ray-tracing-pipeline features are required";
        return candidate;
    }
    if (vulkan12.bufferDeviceAddress != VK_TRUE ||
        vulkan12.descriptorIndexing != VK_TRUE ||
        vulkan12.runtimeDescriptorArray != VK_TRUE ||
        vulkan12.descriptorBindingPartiallyBound != VK_TRUE ||
        vulkan12.shaderSampledImageArrayNonUniformIndexing != VK_TRUE)
    {
        rejectionReason =
            "buffer device address and bindless descriptor-indexing features are required";
        return candidate;
    }
    if (features.features.shaderInt64 != VK_TRUE)
    {
        rejectionReason =
            "64-bit shader integers are required for GPU-authored BLAS addresses";
        return candidate;
    }

    switch (candidate.properties.deviceType)
    {
    case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU: candidate.score = 10000; break;
    case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU: candidate.score = 5000; break;
    case VK_PHYSICAL_DEVICE_TYPE_VIRTUAL_GPU: candidate.score = 1000; break;
    default: candidate.score = 100; break;
    }
    candidate.score += static_cast<int>(
        std::min(candidate.properties.limits.maxImageDimension2D, 8192u));
    candidate.score -= static_cast<int>(std::min(enumerationIndex, 99u));
    return candidate;
}

void VulkanPlatform::selectPhysicalDevice(const VulkanPlatformOptions& options)
{
    std::uint32_t deviceCount = 0;
    checkVk(
        vkEnumeratePhysicalDevices(m_instance, &deviceCount, nullptr),
        "vkEnumeratePhysicalDevices");
    if (deviceCount == 0)
        throw std::runtime_error("The Vulkan loader reported no physical devices.");
    std::vector<VkPhysicalDevice> devices(deviceCount);
    checkVk(
        vkEnumeratePhysicalDevices(m_instance, &deviceCount, devices.data()),
        "vkEnumeratePhysicalDevices");

    if (options.gpuIndex && *options.gpuIndex >= deviceCount)
    {
        std::ostringstream message;
        message << "--gpu-index " << *options.gpuIndex
                << " is out of range; Vulkan enumerated " << deviceCount
                << " physical device(s).";
        throw std::runtime_error(message.str());
    }

    DeviceCandidate best;
    std::ostringstream rejected;
    for (std::uint32_t index = 0; index < deviceCount; ++index)
    {
        if (options.gpuIndex && index != *options.gpuIndex) continue;
        std::string reason;
        DeviceCandidate candidate = evaluateDevice(devices[index], index, reason);
        if (candidate.score >= 0 && candidate.score > best.score)
        {
            best = candidate;
        }
        else if (candidate.score < 0)
        {
            rejected << "\n  [" << index << "] "
                     << candidate.properties.deviceName << ": " << reason;
        }
    }
    if (best.device == VK_NULL_HANDLE)
    {
        throw std::runtime_error(
            "No Vulkan physical device satisfies the sample's ray-tracing contract." +
            rejected.str());
    }

    m_physicalDevice = best.device;
    m_physicalDeviceProperties = best.properties;
    m_queueFamilies = best.queues;
}

void VulkanPlatform::createDevice()
{
    std::set<std::uint32_t> uniqueFamilies = {
        *m_queueFamilies.graphics,
        *m_queueFamilies.compute,
        *m_queueFamilies.present
    };
    const float priority = 1.0f;
    std::vector<VkDeviceQueueCreateInfo> queueCreateInfos;
    queueCreateInfos.reserve(uniqueFamilies.size());
    for (std::uint32_t family : uniqueFamilies)
    {
        VkDeviceQueueCreateInfo queueInfo{
            VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        queueInfo.queueFamilyIndex = family;
        queueInfo.queueCount = 1;
        queueInfo.pQueuePriorities = &priority;
        queueCreateInfos.push_back(queueInfo);
    }

    VkPhysicalDeviceRayTracingPipelineFeaturesKHR rayTracing{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_RAY_TRACING_PIPELINE_FEATURES_KHR};
    rayTracing.rayTracingPipeline = VK_TRUE;
    VkPhysicalDeviceAccelerationStructureFeaturesKHR accelerationStructure{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ACCELERATION_STRUCTURE_FEATURES_KHR};
    accelerationStructure.accelerationStructure = VK_TRUE;
    accelerationStructure.pNext = &rayTracing;
    VkPhysicalDeviceVulkan12Features vulkan12{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    vulkan12.pNext = &accelerationStructure;
    vulkan12.bufferDeviceAddress = VK_TRUE;
    vulkan12.descriptorIndexing = VK_TRUE;
    vulkan12.runtimeDescriptorArray = VK_TRUE;
    vulkan12.descriptorBindingPartiallyBound = VK_TRUE;
    vulkan12.shaderSampledImageArrayNonUniformIndexing = VK_TRUE;

    VkDeviceCreateInfo createInfo{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    createInfo.pNext = &vulkan12;
    createInfo.queueCreateInfoCount =
        static_cast<std::uint32_t>(queueCreateInfos.size());
    createInfo.pQueueCreateInfos = queueCreateInfos.data();
    createInfo.enabledExtensionCount =
        static_cast<std::uint32_t>(RequiredDeviceExtensions.size());
    createInfo.ppEnabledExtensionNames = RequiredDeviceExtensions.data();
    VkPhysicalDeviceFeatures coreFeatures{};
    coreFeatures.shaderInt64 = VK_TRUE;
    createInfo.pEnabledFeatures = &coreFeatures;
    checkVk(
        vkCreateDevice(m_physicalDevice, &createInfo, nullptr, &m_device),
        "vkCreateDevice");

    vkGetDeviceQueue(m_device, *m_queueFamilies.graphics, 0, &m_graphicsQueue);
    vkGetDeviceQueue(m_device, *m_queueFamilies.compute, 0, &m_computeQueue);
    vkGetDeviceQueue(m_device, *m_queueFamilies.present, 0, &m_presentQueue);
}

void VulkanPlatform::createCommandPool()
{
    VkCommandPoolCreateInfo createInfo{
        VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    createInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    createInfo.queueFamilyIndex = *m_queueFamilies.graphics;
    checkVk(
        vkCreateCommandPool(m_device, &createInfo, nullptr, &m_commandPool),
        "vkCreateCommandPool");
}

void VulkanPlatform::createSwapchain()
{
    const SwapchainSupport support = querySwapchainSupport(m_physicalDevice);
    VkSurfaceFormatKHR surfaceFormat = support.formats.front();
    for (const VkSurfaceFormatKHR& candidate : support.formats)
    {
        if (candidate.format == VK_FORMAT_B8G8R8A8_SRGB &&
            candidate.colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR)
        {
            surfaceFormat = candidate;
            break;
        }
    }

    m_presentMode = VK_PRESENT_MODE_FIFO_KHR;
    if (!m_vsyncEnabled)
    {
        for (VkPresentModeKHR candidate : support.presentModes)
        {
            if (candidate == VK_PRESENT_MODE_MAILBOX_KHR)
            {
                m_presentMode = candidate;
                break;
            }
            if (candidate == VK_PRESENT_MODE_IMMEDIATE_KHR)
                m_presentMode = candidate;
        }
    }

    if (support.capabilities.currentExtent.width !=
        std::numeric_limits<std::uint32_t>::max())
    {
        m_swapchainExtent = support.capabilities.currentExtent;
    }
    else
    {
        RECT client{};
        if (!GetClientRect(m_window, &client))
            throw std::runtime_error("GetClientRect failed while sizing the swapchain.");
        const std::uint32_t width = static_cast<std::uint32_t>(
            std::max(1L, client.right - client.left));
        const std::uint32_t height = static_cast<std::uint32_t>(
            std::max(1L, client.bottom - client.top));
        m_swapchainExtent.width = std::clamp(
            width,
            support.capabilities.minImageExtent.width,
            support.capabilities.maxImageExtent.width);
        m_swapchainExtent.height = std::clamp(
            height,
            support.capabilities.minImageExtent.height,
            support.capabilities.maxImageExtent.height);
    }

    std::uint32_t imageCount = support.capabilities.minImageCount + 1;
    if (support.capabilities.maxImageCount != 0)
        imageCount = std::min(imageCount, support.capabilities.maxImageCount);

    if ((support.capabilities.supportedUsageFlags &
         VK_IMAGE_USAGE_TRANSFER_DST_BIT) == 0)
    {
        throw std::runtime_error(
            "The selected Vulkan surface does not support transfer-destination swapchain images required by the ray presentation path.");
    }

    VkCompositeAlphaFlagBitsKHR compositeAlpha =
        VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    if ((support.capabilities.supportedCompositeAlpha & compositeAlpha) == 0)
    {
        constexpr std::array<VkCompositeAlphaFlagBitsKHR, 4> choices = {
            VK_COMPOSITE_ALPHA_PRE_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_POST_MULTIPLIED_BIT_KHR,
            VK_COMPOSITE_ALPHA_INHERIT_BIT_KHR,
            VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR
        };
        for (VkCompositeAlphaFlagBitsKHR choice : choices)
        {
            if ((support.capabilities.supportedCompositeAlpha & choice) != 0)
            {
                compositeAlpha = choice;
                break;
            }
        }
    }

    VkSwapchainCreateInfoKHR createInfo{
        VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    createInfo.surface = m_surface;
    createInfo.minImageCount = imageCount;
    createInfo.imageFormat = surfaceFormat.format;
    createInfo.imageColorSpace = surfaceFormat.colorSpace;
    createInfo.imageExtent = m_swapchainExtent;
    createInfo.imageArrayLayers = 1;
    createInfo.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    const std::uint32_t queueIndices[] = {
        *m_queueFamilies.graphics,
        *m_queueFamilies.present
    };
    if (queueIndices[0] != queueIndices[1])
    {
        createInfo.imageSharingMode = VK_SHARING_MODE_CONCURRENT;
        createInfo.queueFamilyIndexCount = 2;
        createInfo.pQueueFamilyIndices = queueIndices;
    }
    else
    {
        createInfo.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }
    createInfo.preTransform = support.capabilities.currentTransform;
    createInfo.compositeAlpha = compositeAlpha;
    createInfo.presentMode = m_presentMode;
    createInfo.clipped = VK_TRUE;
    checkVk(
        vkCreateSwapchainKHR(m_device, &createInfo, nullptr, &m_swapchain),
        "vkCreateSwapchainKHR");

    checkVk(
        vkGetSwapchainImagesKHR(m_device, m_swapchain, &imageCount, nullptr),
        "vkGetSwapchainImagesKHR");
    m_swapchainImages.resize(imageCount);
    checkVk(
        vkGetSwapchainImagesKHR(
            m_device, m_swapchain, &imageCount, m_swapchainImages.data()),
        "vkGetSwapchainImagesKHR");
    m_swapchainFormat = surfaceFormat.format;
}

void VulkanPlatform::createCommandBuffers()
{
    if (!m_tetRayTracing)
        throw std::runtime_error(
            "Ray-tracing resources must exist before recording presentation commands.");
    m_commandBuffers.resize(m_swapchainImages.size());
    VkCommandBufferAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocateInfo.commandPool = m_commandPool;
    allocateInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocateInfo.commandBufferCount =
        static_cast<std::uint32_t>(m_commandBuffers.size());
    checkVk(
        vkAllocateCommandBuffers(
            m_device, &allocateInfo, m_commandBuffers.data()),
        "vkAllocateCommandBuffers");

    m_commandCameraRevisions.assign(m_commandBuffers.size(), 0);
    for (std::size_t index = 0; index < m_commandBuffers.size(); ++index)
        recordCommandBuffer(index);
}

void VulkanPlatform::recordCommandBuffer(std::size_t imageIndex)
{
    checkVk(vkResetCommandBuffer(m_commandBuffers[imageIndex], 0), "vkResetCommandBuffer");
    VkCommandBufferBeginInfo beginInfo{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    checkVk(vkBeginCommandBuffer(m_commandBuffers[imageIndex], &beginInfo), "vkBeginCommandBuffer");
    m_tetRayTracing->recordFrame(m_commandBuffers[imageIndex], m_swapchainImages[imageIndex]);
    checkVk(vkEndCommandBuffer(m_commandBuffers[imageIndex]), "vkEndCommandBuffer");
    m_commandCameraRevisions[imageIndex] = camera().revision();
}

void VulkanPlatform::createFrameSynchronization()
{
    VkSemaphoreCreateInfo semaphoreInfo{
        VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    fenceInfo.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    for (FrameSync& frame : m_frames)
    {
        if (frame.imageAvailable == VK_NULL_HANDLE)
        {
            checkVk(
                vkCreateSemaphore(
                    m_device, &semaphoreInfo, nullptr, &frame.imageAvailable),
                "vkCreateSemaphore");
        }
        if (frame.deformationReady == VK_NULL_HANDLE)
        {
            checkVk(
                vkCreateSemaphore(
                    m_device, &semaphoreInfo, nullptr,
                    &frame.deformationReady),
                "vkCreateSemaphore");
        }
        if (frame.fence == VK_NULL_HANDLE)
        {
            checkVk(
                vkCreateFence(m_device, &fenceInfo, nullptr, &frame.fence),
                "vkCreateFence");
        }
    }

    m_renderFinishedSemaphores.resize(m_swapchainImages.size());
    for (VkSemaphore& semaphore : m_renderFinishedSemaphores)
    {
        checkVk(
            vkCreateSemaphore(m_device, &semaphoreInfo, nullptr, &semaphore),
            "vkCreateSemaphore");
    }
    m_imageFences.assign(m_swapchainImages.size(), VK_NULL_HANDLE);
}

bool VulkanPlatform::drawFrame(
    const TetCageScene& scene,
    float currentTimeSeconds,
    float previousPresentedTimeSeconds)
{
    if (m_resizeRequested)
    {
        recreateSwapchain();
        if (m_resizeRequested) return false;
    }

    FrameSync& frame = m_frames[m_currentFrame];
    checkVk(
        vkWaitForFences(
            m_device, 1, &frame.fence, VK_TRUE,
            std::numeric_limits<std::uint64_t>::max()),
        "vkWaitForFences");

    std::uint32_t imageIndex = 0;
    const VkResult acquire = vkAcquireNextImageKHR(
        m_device,
        m_swapchain,
        std::numeric_limits<std::uint64_t>::max(),
        frame.imageAvailable,
        VK_NULL_HANDLE,
        &imageIndex);
    if (acquire == VK_ERROR_OUT_OF_DATE_KHR)
    {
        recreateSwapchain();
        return false;
    }
    if (acquire != VK_SUCCESS && acquire != VK_SUBOPTIMAL_KHR)
        checkVk(acquire, "vkAcquireNextImageKHR");

    if (m_imageFences[imageIndex] != VK_NULL_HANDLE)
    {
        checkVk(
            vkWaitForFences(
                m_device, 1, &m_imageFences[imageIndex], VK_TRUE,
                std::numeric_limits<std::uint64_t>::max()),
            "vkWaitForFences");
    }
    // Push constants are recorded values. Refresh only a stale acquired image,
    // after its previous submission has finished, reusing its allocated buffer.
    if (m_commandCameraRevisions[imageIndex] != camera().revision())
        recordCommandBuffer(imageIndex);
    m_imageFences[imageIndex] = frame.fence;

    // The previous pose is tied to the last successfully presented frame, not
    // to the last attempted acquire. The application advances that history
    // only when this function returns true.
    m_tetDeformation->update(
        scene,
        currentTimeSeconds,
        previousPresentedTimeSeconds,
        frame.deformationReady);
    checkVk(vkResetFences(m_device, 1, &frame.fence), "vkResetFences");

    const std::array<VkSemaphore, 2> waitSemaphores = {
        frame.imageAvailable,
        frame.deformationReady
    };
    const std::array<VkPipelineStageFlags, 2> waitStages = {
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT
    };
    VkSubmitInfo submitInfo{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submitInfo.waitSemaphoreCount =
        static_cast<std::uint32_t>(waitSemaphores.size());
    submitInfo.pWaitSemaphores = waitSemaphores.data();
    submitInfo.pWaitDstStageMask = waitStages.data();
    submitInfo.commandBufferCount = 1;
    submitInfo.pCommandBuffers = &m_commandBuffers[imageIndex];
    submitInfo.signalSemaphoreCount = 1;
    submitInfo.pSignalSemaphores = &m_renderFinishedSemaphores[imageIndex];
    checkVk(
        vkQueueSubmit(m_graphicsQueue, 1, &submitInfo, frame.fence),
        "vkQueueSubmit");

    VkPresentInfoKHR presentInfo{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
    presentInfo.waitSemaphoreCount = 1;
    presentInfo.pWaitSemaphores = &m_renderFinishedSemaphores[imageIndex];
    presentInfo.swapchainCount = 1;
    presentInfo.pSwapchains = &m_swapchain;
    presentInfo.pImageIndices = &imageIndex;
    const VkResult present = vkQueuePresentKHR(m_presentQueue, &presentInfo);
    if (present != VK_SUCCESS &&
        present != VK_SUBOPTIMAL_KHR &&
        present != VK_ERROR_OUT_OF_DATE_KHR)
    {
        checkVk(present, "vkQueuePresentKHR");
    }

    m_currentFrame = (m_currentFrame + 1) % FramesInFlight;
    const bool imagePresented = present == VK_SUCCESS ||
                                present == VK_SUBOPTIMAL_KHR;
    if (imagePresented) ++m_presentedFrameCount;
    if (present == VK_ERROR_OUT_OF_DATE_KHR ||
        present == VK_SUBOPTIMAL_KHR ||
        acquire == VK_SUBOPTIMAL_KHR ||
        m_resizeRequested)
    {
        recreateSwapchain();
    }
    return imagePresented;
}

void VulkanPlatform::requestResize()
{
    m_resizeRequested = true;
}

void VulkanPlatform::recreateSwapchain()
{
    RECT client{};
    if (!GetClientRect(m_window, &client))
        throw std::runtime_error("GetClientRect failed during swapchain recreation.");
    if (client.right <= client.left || client.bottom <= client.top)
    {
        m_resizeRequested = true;
        return;
    }

    waitIdle();
    destroySwapchainResources();
    createSwapchain();
    m_tetRayTracing->createSwapchainResources(
        m_swapchainExtent, m_swapchainFormat);
    createCommandBuffers();
    createFrameSynchronization();
    m_resizeRequested = false;
    buildSummary();
}

void VulkanPlatform::waitIdle()
{
    if (m_device != VK_NULL_HANDLE)
        checkVk(vkDeviceWaitIdle(m_device), "vkDeviceWaitIdle");
}

void VulkanPlatform::buildSummary()
{
    std::ostringstream text;
    text << m_physicalDeviceProperties.deviceName
         << " | Vulkan " << versionText(m_physicalDeviceProperties.apiVersion)
         << " | queues G/C/P "
         << *m_queueFamilies.graphics << '/'
         << *m_queueFamilies.compute << '/'
         << *m_queueFamilies.present
         << " | " << m_swapchainExtent.width << 'x' << m_swapchainExtent.height
         << " | " << m_swapchainImages.size() << " images"
         << " | present " << presentModeName(m_presentMode)
         << " | validation " << (m_validationEnabled ? "on" : "off");
    if (m_tetDeformation)
        text << " | " << m_tetDeformation->summary();
    if (m_tetRayTracing)
        text << " | " << m_tetRayTracing->summary();
    m_summary = text.str();
}

void VulkanPlatform::destroySwapchainResources() noexcept
{
    if (m_device == VK_NULL_HANDLE) return;
    if (!m_commandBuffers.empty() && m_commandPool != VK_NULL_HANDLE)
    {
        vkFreeCommandBuffers(
            m_device,
            m_commandPool,
            static_cast<std::uint32_t>(m_commandBuffers.size()),
            m_commandBuffers.data());
    }
    m_commandBuffers.clear();
    m_commandCameraRevisions.clear();
    for (VkSemaphore semaphore : m_renderFinishedSemaphores)
        if (semaphore != VK_NULL_HANDLE)
            vkDestroySemaphore(m_device, semaphore, nullptr);
    m_renderFinishedSemaphores.clear();
    m_imageFences.clear();
    if (m_tetRayTracing)
        m_tetRayTracing->destroySwapchainResources();
    m_swapchainImages.clear();
    if (m_swapchain != VK_NULL_HANDLE)
        vkDestroySwapchainKHR(m_device, m_swapchain, nullptr);
    m_swapchain = VK_NULL_HANDLE;
}

void VulkanPlatform::destroy() noexcept
{
    if (m_device != VK_NULL_HANDLE)
        vkDeviceWaitIdle(m_device);
    destroySwapchainResources();
    m_tetRayTracing.reset();
    m_tetDeformation.reset();
    if (m_device != VK_NULL_HANDLE)
    {
        for (FrameSync& frame : m_frames)
        {
            if (frame.imageAvailable != VK_NULL_HANDLE)
                vkDestroySemaphore(m_device, frame.imageAvailable, nullptr);
            if (frame.deformationReady != VK_NULL_HANDLE)
                vkDestroySemaphore(
                    m_device, frame.deformationReady, nullptr);
            if (frame.fence != VK_NULL_HANDLE)
                vkDestroyFence(m_device, frame.fence, nullptr);
            frame = {};
        }
        if (m_commandPool != VK_NULL_HANDLE)
            vkDestroyCommandPool(m_device, m_commandPool, nullptr);
        m_commandPool = VK_NULL_HANDLE;
        vkDestroyDevice(m_device, nullptr);
        m_device = VK_NULL_HANDLE;
    }
    if (m_surface != VK_NULL_HANDLE && m_instance != VK_NULL_HANDLE)
        vkDestroySurfaceKHR(m_instance, m_surface, nullptr);
    m_surface = VK_NULL_HANDLE;
    if (m_debugMessenger != VK_NULL_HANDLE && m_instance != VK_NULL_HANDLE)
    {
        const auto destroyMessenger =
            reinterpret_cast<PFN_vkDestroyDebugUtilsMessengerEXT>(
                vkGetInstanceProcAddr(
                    m_instance, "vkDestroyDebugUtilsMessengerEXT"));
        if (destroyMessenger)
            destroyMessenger(m_instance, m_debugMessenger, nullptr);
    }
    m_debugMessenger = VK_NULL_HANDLE;
    if (m_instance != VK_NULL_HANDLE)
        vkDestroyInstance(m_instance, nullptr);
    m_instance = VK_NULL_HANDLE;
    m_physicalDevice = VK_NULL_HANDLE;
    m_window = nullptr;
}
