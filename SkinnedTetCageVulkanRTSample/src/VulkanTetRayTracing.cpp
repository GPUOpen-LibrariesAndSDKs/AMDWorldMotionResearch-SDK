// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "VulkanTetRayTracing.h"
#include "VulkanShadowContract.h"

#include "MathUtil.h"
#include "SceneLoader.h"
#include "VulkanTetDeformation.h"
#include "Win32Util.h"

#include <windows.h>
#include <wincodec.h>
#include <wrl/client.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace
{
using Microsoft::WRL::ComPtr;

struct CpuColorImage
{
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::vector<std::uint8_t> rgba;
};

class ScopedComInitialization
{
public:
    ScopedComInitialization()
    {
        m_result = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
        if (FAILED(m_result) && m_result != RPC_E_CHANGED_MODE)
            throwIfFailed(m_result, "CoInitializeEx for WIC texture decoding");
    }

    ~ScopedComInitialization()
    {
        if (SUCCEEDED(m_result)) CoUninitialize();
    }

private:
    HRESULT m_result = E_FAIL;
};

CpuColorImage decodeRgbaTextureImage(GltfSkinning::ImageSource& source)
{
    ScopedComInitialization com;
    ComPtr<IWICImagingFactory> factory;
    throwIfFailed(
        CoCreateInstance(
            CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
            IID_PPV_ARGS(&factory)),
        "Create WIC texture imaging factory");

    ComPtr<IWICStream> stream;
    ComPtr<IWICBitmapDecoder> decoder;
    if (!source.externalPath.empty())
    {
        const std::wstring path = widen(source.externalPath);
        throwIfFailed(factory->CreateDecoderFromFilename(
            path.c_str(), nullptr, GENERIC_READ, WICDecodeMetadataCacheOnDemand, &decoder),
            "Open external texture image");
    }
    else
    {
        if (source.encodedBytes.empty() || source.encodedBytes.size() > std::numeric_limits<DWORD>::max())
            throw std::runtime_error("Embedded image exceeds WIC memory-stream limits: " + source.label);
        throwIfFailed(factory->CreateStream(&stream), "Create embedded image stream");
        throwIfFailed(stream->InitializeFromMemory(source.encodedBytes.data(),
            static_cast<DWORD>(source.encodedBytes.size())), "Initialize embedded image stream");
        throwIfFailed(factory->CreateDecoderFromStream(stream.Get(), nullptr,
            WICDecodeMetadataCacheOnDemand, &decoder), "Decode embedded texture image");
    }
    GUID containerFormat{};
    throwIfFailed(
        decoder->GetContainerFormat(&containerFormat),
        "Query base-color image container format");
    if (!IsEqualGUID(containerFormat, GUID_ContainerFormatPng) &&
        !IsEqualGUID(containerFormat, GUID_ContainerFormatJpeg))
    {
        throw std::runtime_error(
            "The Vulkan texture path supports PNG and JPEG images only: " + source.label);
    }

    ComPtr<IWICBitmapFrameDecode> frame;
    throwIfFailed(
        decoder->GetFrame(0u, &frame),
        "Decode base-color image frame");
    UINT width = 0;
    UINT height = 0;
    throwIfFailed(
        frame->GetSize(&width, &height),
        "Query base-color image dimensions");
    if (width == 0u || height == 0u)
        throw std::runtime_error(
            "Base-color image has zero width or height: " + source.label);

    ComPtr<IWICFormatConverter> converter;
    throwIfFailed(
        factory->CreateFormatConverter(&converter),
        "Create WIC texture converter");
    throwIfFailed(
        converter->Initialize(
            frame.Get(), GUID_WICPixelFormat32bppRGBA,
            WICBitmapDitherTypeNone, nullptr, 0.0,
            WICBitmapPaletteTypeCustom),
        "Convert base-color image to RGBA8 bytes");

    const std::uint64_t rowBytes = static_cast<std::uint64_t>(width) * 4u;
    if (rowBytes > std::numeric_limits<UINT>::max())
    {
        throw std::runtime_error(
            "Base-color image is too large for WIC CopyPixels.");
    }
    const std::uint64_t maxRows =
        std::numeric_limits<UINT>::max() / rowBytes;
    if (height > maxRows)
    {
        throw std::runtime_error(
            "Base-color image is too large for WIC CopyPixels.");
    }
    const std::uint64_t totalBytes = rowBytes * height;
    if (totalBytes > std::numeric_limits<std::size_t>::max())
        throw std::runtime_error(
            "Base-color image does not fit host address space.");

    CpuColorImage image;
    image.width = width;
    image.height = height;
    image.rgba.resize(static_cast<std::size_t>(totalBytes));
    throwIfFailed(
        converter->CopyPixels(
            nullptr, static_cast<UINT>(rowBytes),
            static_cast<UINT>(totalBytes), image.rgba.data()),
        "Read base-color RGBA8 pixels");
    return image;
}

VkFilter gltfMagFilter(int value)
{
    if (value == -1 || value == 9729) return VK_FILTER_LINEAR;
    if (value == 9728) return VK_FILTER_NEAREST;
    throw std::runtime_error("Unsupported glTF base-color magFilter.");
}

VkFilter gltfMinFilter(int value)
{
    switch (value)
    {
    case -1:
    case 9729:
    case 9985:
    case 9987:
        return VK_FILTER_LINEAR;
    case 9728:
    case 9984:
    case 9986:
        return VK_FILTER_NEAREST;
    default:
        throw std::runtime_error("Unsupported glTF base-color minFilter.");
    }
}

VkSamplerMipmapMode gltfMipmapMode(int value)
{
    return value == -1 || value == 9986 || value == 9987
        ? VK_SAMPLER_MIPMAP_MODE_LINEAR
        : VK_SAMPLER_MIPMAP_MODE_NEAREST;
}

bool gltfUsesMipmaps(int value)
{
    return value == -1 || (value >= 9984 && value <= 9987);
}

std::uint32_t fullMipLevelCount(
    std::uint32_t width, std::uint32_t height) noexcept
{
    std::uint32_t dimension = std::max(width, height);
    std::uint32_t levels = 1u;
    while (dimension > 1u)
    {
        dimension >>= 1u;
        ++levels;
    }
    return levels;
}

VkSamplerAddressMode gltfAddressMode(int value)
{
    switch (value)
    {
    case 33071: return VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    case 33648: return VK_SAMPLER_ADDRESS_MODE_MIRRORED_REPEAT;
    case 10497: return VK_SAMPLER_ADDRESS_MODE_REPEAT;
    default:
        throw std::runtime_error("Unsupported glTF base-color wrap mode.");
    }
}

struct alignas(16) GpuVertex
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float pad = 0.0f;
};

struct alignas(16) GpuInstanceSource
{
    std::uint32_t metadata[4]{}; // tet index, BLAS address low/high, reserved
    float inverseReferenceRow0[4]{}; // xyz inverse row, w signed determinant
    float inverseReferenceRow1[4]{};
    float inverseReferenceRow2[4]{};
    float referenceOrigin[4]{};
};

struct InstancePushConstants
{
    std::uint32_t instanceCount = 0;
};

struct GeometryRange
{
    std::uint32_t tetIndex = 0;
    std::uint32_t firstVertex = 0;
    std::uint32_t vertexCount = 0;
    std::uint32_t firstIndex = 0;
    std::uint32_t indexCount = 0;
};

static_assert(sizeof(GpuVertex) == 16);
static_assert(sizeof(GpuInstanceSource) == 80);
static_assert(sizeof(VkAccelerationStructureInstanceKHR) == 64);

void checkVk(VkResult result, const char* operation)
{
    if (result == VK_SUCCESS) return;
    std::ostringstream message;
    message << operation << " failed with VkResult "
            << static_cast<int>(result) << '.';
    throw std::runtime_error(message.str());
}

std::uint32_t checkedCount(std::size_t value, const char* description)
{
    if (value > std::numeric_limits<std::uint32_t>::max())
        throw std::runtime_error(
            std::string(description) + " exceeds the Vulkan sample's 32-bit count contract.");
    return static_cast<std::uint32_t>(value);
}

template <typename T>
VkDeviceSize byteSize(const std::vector<T>& values, const char* description)
{
    if (values.size() >
        std::numeric_limits<VkDeviceSize>::max() / sizeof(T))
    {
        throw std::runtime_error(
            std::string(description) + " byte size overflows VkDeviceSize.");
    }
    return static_cast<VkDeviceSize>(values.size()) * sizeof(T);
}

VkDeviceSize alignUp(VkDeviceSize value, VkDeviceSize alignment)
{
    if (alignment == 0) return value;
    return (value + alignment - 1) / alignment * alignment;
}

std::filesystem::path executableDirectory()
{
    std::wstring path(260, L'\0');
    for (;;)
    {
        const DWORD count = GetModuleFileNameW(
            nullptr, path.data(), static_cast<DWORD>(path.size()));
        if (count == 0)
            throw std::runtime_error(
                "GetModuleFileNameW failed while locating Vulkan ray-tracing shaders.");
        if (count + 1 < path.size())
        {
            path.resize(count);
            return std::filesystem::path(path).parent_path();
        }
        path.resize(path.size() * 2);
    }
}

std::filesystem::path locateShader(const char* filename)
{
    const std::array<std::filesystem::path, 3> candidates = {
        executableDirectory() / "shaders" / filename,
        std::filesystem::current_path() / "shaders" / filename,
        std::filesystem::current_path() /
            "SkinnedTetCageVulkanRTSample" / "shaders" / filename
    };
    for (const std::filesystem::path& candidate : candidates)
    {
        if (std::filesystem::is_regular_file(candidate))
            return candidate;
    }

    std::ostringstream message;
    message << "Cannot find " << filename << ". Checked:";
    for (const std::filesystem::path& candidate : candidates)
        message << "\n  " << candidate.string();
    message << "\nBuild the Vulkan shader target with the SDK glslc executable.";
    throw std::runtime_error(message.str());
}

std::vector<std::uint32_t> readSpirv(const char* filename)
{
    const std::filesystem::path path = locateShader(filename);
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input)
        throw std::runtime_error("Cannot open Vulkan shader: " + path.string());
    const std::streamoff length = input.tellg();
    if (length <= 0 || (length % 4) != 0)
        throw std::runtime_error(
            "Vulkan shader is empty or not 32-bit aligned: " + path.string());
    input.seekg(0, std::ios::beg);
    std::vector<std::uint32_t> words(
        static_cast<std::size_t>(length) / sizeof(std::uint32_t));
    input.read(
        reinterpret_cast<char*>(words.data()),
        static_cast<std::streamsize>(length));
    if (!input || words.front() != 0x07230203u)
        throw std::runtime_error(
            "Vulkan shader is not valid SPIR-V: " + path.string());
    return words;
}

VkShaderModule createShaderModule(
    VkDevice device,
    const std::vector<std::uint32_t>& code)
{
    VkShaderModuleCreateInfo createInfo{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    createInfo.codeSize = code.size() * sizeof(std::uint32_t);
    createInfo.pCode = code.data();
    VkShaderModule module = VK_NULL_HANDLE;
    checkVk(
        vkCreateShaderModule(device, &createInfo, nullptr, &module),
        "vkCreateShaderModule");
    return module;
}

template <typename T>
T loadDeviceFunction(VkDevice device, const char* name)
{
    const auto function = reinterpret_cast<T>(
        vkGetDeviceProcAddr(device, name));
    if (!function)
        throw std::runtime_error(
            std::string("Required Vulkan device function is unavailable: ") + name);
    return function;
}

} // namespace

VulkanTetRayTracing::~VulkanTetRayTracing()
{
    destroy();
}

void VulkanTetRayTracing::initialize(
    const Context& context,
    const TetCageScene& scene,
    const VulkanTetDeformation& deformation,
    const StartupProgressCallback& progress)
{
    if (context.physicalDevice == VK_NULL_HANDLE ||
        context.device == VK_NULL_HANDLE ||
        context.graphicsQueue == VK_NULL_HANDLE)
    {
        throw std::runtime_error(
            "VulkanTetRayTracing requires a physical device, logical device, and graphics queue.");
    }
    m_physicalDevice = context.physicalDevice;
    m_device = context.device;
    m_graphicsQueue = context.graphicsQueue;
    m_graphicsQueueFamily = context.graphicsQueueFamily;
    vkGetPhysicalDeviceProperties(
        m_physicalDevice, &m_physicalDeviceProperties);
    vkGetPhysicalDeviceMemoryProperties(
        m_physicalDevice, &m_memoryProperties);

    VkPhysicalDeviceProperties2 properties2{
        VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
    m_rayProperties.pNext = &m_accelerationProperties;
    properties2.pNext = &m_rayProperties;
    vkGetPhysicalDeviceProperties2(m_physicalDevice, &properties2);
    m_recursionDepth = VulkanShadows::recursionDepth(
        context.enableShadows, m_rayProperties.maxRayRecursionDepth);
    m_shadowParameters[0] = context.enableShadows ? 1.0f : 0.0f;

    try
    {
        reportStartupProgress(
            progress, 0.00f,
            "Loading Vulkan KHR ray-tracing entry points");
        loadDispatch();
        createCommandResources();
        buildCamera(scene);

        reportStartupProgress(
            progress, 0.08f,
            "Building immutable reference-local per-tet BLASes");
        createStaticGeometryAndBlases(
            scene, mapStartupProgress(progress, 0.08f, 0.49f));

        reportStartupProgress(
            progress, 0.52f,
            "Creating device-local affine instance records and TLAS");
        createInstanceResources(scene);
        createTopLevelAccelerationStructure();

        reportStartupProgress(
            progress, 0.66f,
            "Decoding and uploading immutable color/normal textures");
        createBaseColorTextures(
            scene, deformation,
            mapStartupProgress(progress, 0.66f, 0.74f));

        reportStartupProgress(
            progress, 0.75f,
            "Creating affine-instance compute and primary/shadow ray pipelines");
        createInstancePipeline(deformation);
        createRayDescriptors(deformation);
        createRayPipeline();
        createShaderBindingTable();

        std::uint64_t deviceBytes =
            static_cast<std::uint64_t>(m_blasVertices.size) +
            static_cast<std::uint64_t>(m_blasIndices.size) +
            static_cast<std::uint64_t>(m_instanceSources.size) +
            static_cast<std::uint64_t>(m_instances.size) +
            static_cast<std::uint64_t>(m_tlas.storage.size) +
            static_cast<std::uint64_t>(m_tlasScratch.size) +
            static_cast<std::uint64_t>(m_blasScratch.size) +
            static_cast<std::uint64_t>(m_shaderBindingTable.size);
        for (const AccelerationStructure& blas : m_blases)
            deviceBytes += static_cast<std::uint64_t>(blas.storage.size);
        for (const TextureResource& texture : m_baseColorTextures)
        {
            deviceBytes += static_cast<std::uint64_t>(texture.width) *
                texture.height * 4u;
        }

        std::ostringstream text;
        text << m_blases.size() << " static per-tet BLASes"
             << " | one updateable TLAS"
             << " | primary/shadow SBT"
             << " | directional shadows " << (m_shadowParameters[0] >= 0.5f ? "on" : "off")
             << " | color/normal texture views "
             << (m_baseColorTextures.empty()
                    ? 0u : m_baseColorTextures.size() - 1u)
             << " | device-local " << deviceBytes << " bytes";
        m_summary = text.str();
        reportStartupProgress(
            progress, 1.00f,
            "Vulkan BLAS, TLAS, and ray-tracing pipeline ready");
    }
    catch (...)
    {
        destroy();
        throw;
    }
}

void VulkanTetRayTracing::loadDispatch()
{
    m_dispatch.createAccelerationStructure =
        loadDeviceFunction<PFN_vkCreateAccelerationStructureKHR>(
            m_device, "vkCreateAccelerationStructureKHR");
    m_dispatch.destroyAccelerationStructure =
        loadDeviceFunction<PFN_vkDestroyAccelerationStructureKHR>(
            m_device, "vkDestroyAccelerationStructureKHR");
    m_dispatch.getBuildSizes =
        loadDeviceFunction<PFN_vkGetAccelerationStructureBuildSizesKHR>(
            m_device, "vkGetAccelerationStructureBuildSizesKHR");
    m_dispatch.cmdBuild =
        loadDeviceFunction<PFN_vkCmdBuildAccelerationStructuresKHR>(
            m_device, "vkCmdBuildAccelerationStructuresKHR");
    m_dispatch.getAddress =
        loadDeviceFunction<PFN_vkGetAccelerationStructureDeviceAddressKHR>(
            m_device, "vkGetAccelerationStructureDeviceAddressKHR");
    m_dispatch.createRayTracingPipelines =
        loadDeviceFunction<PFN_vkCreateRayTracingPipelinesKHR>(
            m_device, "vkCreateRayTracingPipelinesKHR");
    m_dispatch.getShaderGroupHandles =
        loadDeviceFunction<PFN_vkGetRayTracingShaderGroupHandlesKHR>(
            m_device, "vkGetRayTracingShaderGroupHandlesKHR");
    m_dispatch.cmdTraceRays =
        loadDeviceFunction<PFN_vkCmdTraceRaysKHR>(
            m_device, "vkCmdTraceRaysKHR");
}

void VulkanTetRayTracing::createCommandResources()
{
    VkCommandPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = m_graphicsQueueFamily;
    checkVk(
        vkCreateCommandPool(m_device, &poolInfo, nullptr, &m_commandPool),
        "vkCreateCommandPool(ray tracing)");

    VkCommandBufferAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocateInfo.commandPool = m_commandPool;
    allocateInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocateInfo.commandBufferCount = 1;
    checkVk(
        vkAllocateCommandBuffers(
            m_device, &allocateInfo, &m_commandBuffer),
        "vkAllocateCommandBuffers(ray tracing)");

    VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    checkVk(
        vkCreateFence(m_device, &fenceInfo, nullptr, &m_fence),
        "vkCreateFence(ray tracing)");
}

void VulkanTetRayTracing::createBaseColorTextures(
    const TetCageScene& scene,
    const VulkanTetDeformation& deformation,
    const StartupProgressCallback& progress)
{
    constexpr std::uint32_t DescriptorCount =
        VulkanTetDeformation::MaxBaseColorTextureDescriptors;
    const VkPhysicalDeviceLimits& limits = m_physicalDeviceProperties.limits;
    if (limits.maxPerStageDescriptorSampledImages < DescriptorCount ||
        limits.maxDescriptorSetSampledImages < DescriptorCount ||
        limits.maxPerStageDescriptorSamplers < DescriptorCount ||
        limits.maxDescriptorSetSamplers < DescriptorCount)
    {
        throw std::runtime_error(
            "The Vulkan sample requires at least 64 sampled images and samplers per hit stage and descriptor set.");
    }
    const auto& sourceTextureIndices = deformation.textureRequests();
    if (sourceTextureIndices.size() + 1u > DescriptorCount)
        throw std::runtime_error("The Vulkan color/normal descriptor table exceeds its bounded size.");
    const bool needsLinear = std::any_of(sourceTextureIndices.begin(), sourceTextureIndices.end(),
        [](const VulkanNormalMaps::TextureRequest& request) { return request.linearNormal; });
    for (const VkFormat format : {VK_FORMAT_R8G8B8A8_SRGB, VK_FORMAT_R8G8B8A8_UNORM})
    {
        if (format == VK_FORMAT_R8G8B8A8_UNORM && !needsLinear) continue;
        VkFormatProperties formatProperties{};
        vkGetPhysicalDeviceFormatProperties(m_physicalDevice, format, &formatProperties);
        const VkFormatFeatureFlags requiredFormatFeatures =
            VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
            VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT |
            VK_FORMAT_FEATURE_BLIT_SRC_BIT | VK_FORMAT_FEATURE_BLIT_DST_BIT |
            VK_FORMAT_FEATURE_TRANSFER_SRC_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT;
        if ((formatProperties.optimalTilingFeatures & requiredFormatFeatures) != requiredFormatFeatures)
            throw std::runtime_error(format == VK_FORMAT_R8G8B8A8_UNORM
                ? "VK_FORMAT_R8G8B8A8_UNORM lacks sampled/linear-blit/transfer support for normal-map mip generation."
                : "VK_FORMAT_R8G8B8A8_SRGB lacks sampled/linear-blit/transfer support for base-color mip generation.");
    }

    auto uploadTexture = [this](
        const CpuColorImage& image,
        const GltfSkinning::Sampler& sourceSampler,
        VkFormat format,
        TextureResource& destination)
    {
        if (image.width == 0u || image.height == 0u ||
            image.rgba.size() !=
                static_cast<std::size_t>(image.width) * image.height * 4u)
        {
            throw std::runtime_error(
                "Decoded base-color image has invalid dimensions or byte count.");
        }
        if (image.width > m_physicalDeviceProperties.limits.maxImageDimension2D ||
            image.height > m_physicalDeviceProperties.limits.maxImageDimension2D)
        {
            throw std::runtime_error(
                "A base-color image exceeds Vulkan maxImageDimension2D.");
        }

        destination.mipLevels = fullMipLevelCount(image.width, image.height);
        VkImageCreateInfo imageInfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        imageInfo.imageType = VK_IMAGE_TYPE_2D;
        imageInfo.format = format;
        imageInfo.extent = {image.width, image.height, 1u};
        imageInfo.mipLevels = destination.mipLevels;
        imageInfo.arrayLayers = 1u;
        imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
        imageInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
        imageInfo.usage =
            VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
            VK_IMAGE_USAGE_TRANSFER_DST_BIT |
            VK_IMAGE_USAGE_SAMPLED_BIT;
        imageInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        checkVk(
            vkCreateImage(
                m_device, &imageInfo, nullptr, &destination.image),
            "vkCreateImage(base color)");

        VkMemoryRequirements requirements{};
        vkGetImageMemoryRequirements(
            m_device, destination.image, &requirements);
        bool hostCoherent = false;
        const std::uint32_t memoryType = findMemoryType(
            requirements.memoryTypeBits,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            hostCoherent);
        VkMemoryAllocateInfo allocateInfo{
            VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocateInfo.allocationSize = requirements.size;
        allocateInfo.memoryTypeIndex = memoryType;
        checkVk(
            vkAllocateMemory(
                m_device, &allocateInfo, nullptr, &destination.memory),
            "vkAllocateMemory(base color)");
        checkVk(
            vkBindImageMemory(
                m_device, destination.image, destination.memory, 0),
            "vkBindImageMemory(base color)");

        VkImageViewCreateInfo viewInfo{
            VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        viewInfo.image = destination.image;
        viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
        viewInfo.format = format;
        viewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
        viewInfo.subresourceRange.levelCount = destination.mipLevels;
        viewInfo.subresourceRange.layerCount = 1u;
        checkVk(
            vkCreateImageView(
                m_device, &viewInfo, nullptr, &destination.view),
            "vkCreateImageView(base color)");

        VkSamplerCreateInfo samplerInfo{
            VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        samplerInfo.magFilter = gltfMagFilter(sourceSampler.magFilter);
        samplerInfo.minFilter = gltfMinFilter(sourceSampler.minFilter);
        samplerInfo.mipmapMode = gltfMipmapMode(sourceSampler.minFilter);
        samplerInfo.addressModeU = gltfAddressMode(sourceSampler.wrapS);
        samplerInfo.addressModeV = gltfAddressMode(sourceSampler.wrapT);
        samplerInfo.addressModeW = VK_SAMPLER_ADDRESS_MODE_REPEAT;
        samplerInfo.minLod = 0.0f;
        samplerInfo.maxLod = gltfUsesMipmaps(sourceSampler.minFilter)
            ? static_cast<float>(destination.mipLevels - 1u)
            : 0.0f;
        checkVk(
            vkCreateSampler(
                m_device, &samplerInfo, nullptr, &destination.sampler),
            "vkCreateSampler(base color)");

        destination.width = image.width;
        destination.height = image.height;
        Buffer staging;
        try
        {
            createBuffer(
                static_cast<VkDeviceSize>(image.rgba.size()),
                VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
                VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
                staging);
            std::memcpy(
                staging.mapped, image.rgba.data(), image.rgba.size());
            flushMappedBuffer(
                staging, 0,
                static_cast<VkDeviceSize>(image.rgba.size()));

            beginCommands();
            VkImageMemoryBarrier toTransfer{
                VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
            toTransfer.dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            toTransfer.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
            toTransfer.newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            toTransfer.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toTransfer.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            toTransfer.image = destination.image;
            toTransfer.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
            toTransfer.subresourceRange.levelCount = destination.mipLevels;
            toTransfer.subresourceRange.layerCount = 1u;
            vkCmdPipelineBarrier(
                m_commandBuffer,
                VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                VK_PIPELINE_STAGE_TRANSFER_BIT,
                0, 0, nullptr, 0, nullptr, 1, &toTransfer);

            VkBufferImageCopy copy{};
            copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
            copy.imageSubresource.layerCount = 1u;
            copy.imageExtent = {image.width, image.height, 1u};
            vkCmdCopyBufferToImage(
                m_commandBuffer, staging.buffer, destination.image,
                VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &copy);

            std::int32_t sourceWidth = static_cast<std::int32_t>(image.width);
            std::int32_t sourceHeight = static_cast<std::int32_t>(image.height);
            for (std::uint32_t level = 1u;
                 level < destination.mipLevels; ++level)
            {
                VkImageMemoryBarrier previousLevel{
                    VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
                previousLevel.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
                previousLevel.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
                previousLevel.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
                previousLevel.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                previousLevel.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                previousLevel.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                previousLevel.image = destination.image;
                previousLevel.subresourceRange.aspectMask =
                    VK_IMAGE_ASPECT_COLOR_BIT;
                previousLevel.subresourceRange.baseMipLevel = level - 1u;
                previousLevel.subresourceRange.levelCount = 1u;
                previousLevel.subresourceRange.layerCount = 1u;
                vkCmdPipelineBarrier(
                    m_commandBuffer,
                    VK_PIPELINE_STAGE_TRANSFER_BIT,
                    VK_PIPELINE_STAGE_TRANSFER_BIT,
                    0, 0, nullptr, 0, nullptr, 1, &previousLevel);

                const std::int32_t destinationWidth =
                    std::max(sourceWidth / 2, 1);
                const std::int32_t destinationHeight =
                    std::max(sourceHeight / 2, 1);
                VkImageBlit blit{};
                blit.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
                blit.srcSubresource.mipLevel = level - 1u;
                blit.srcSubresource.layerCount = 1u;
                blit.srcOffsets[1] = {sourceWidth, sourceHeight, 1};
                blit.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
                blit.dstSubresource.mipLevel = level;
                blit.dstSubresource.layerCount = 1u;
                blit.dstOffsets[1] = {
                    destinationWidth, destinationHeight, 1};
                vkCmdBlitImage(
                    m_commandBuffer,
                    destination.image,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    destination.image,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                    1u, &blit, VK_FILTER_LINEAR);
                sourceWidth = destinationWidth;
                sourceHeight = destinationHeight;
            }

            std::array<VkImageMemoryBarrier, 2> toShader{};
            std::uint32_t barrierCount = 0u;
            if (destination.mipLevels > 1u)
            {
                VkImageMemoryBarrier& generated = toShader[barrierCount++];
                generated.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
                generated.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
                generated.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
                generated.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
                generated.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
                generated.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                generated.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
                generated.image = destination.image;
                generated.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
                generated.subresourceRange.levelCount =
                    destination.mipLevels - 1u;
                generated.subresourceRange.layerCount = 1u;
            }
            VkImageMemoryBarrier& last = toShader[barrierCount++];
            last.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
            last.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            last.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            last.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
            last.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
            last.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            last.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            last.image = destination.image;
            last.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
            last.subresourceRange.baseMipLevel = destination.mipLevels - 1u;
            last.subresourceRange.levelCount = 1u;
            last.subresourceRange.layerCount = 1u;
            vkCmdPipelineBarrier(
                m_commandBuffer,
                VK_PIPELINE_STAGE_TRANSFER_BIT,
                VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
                0, 0, nullptr, 0, nullptr,
                barrierCount, toShader.data());
            submitCommands();
        }
        catch (...)
        {
            destroyBuffer(staging);
            throw;
        }
        destroyBuffer(staging);
    };

    m_baseColorTextures.clear();
    m_baseColorTextures.reserve(sourceTextureIndices.size() + 1u);
    m_baseColorTextures.emplace_back();
    CpuColorImage fallback;
    fallback.width = 1u;
    fallback.height = 1u;
    fallback.rgba = {255u, 255u, 255u, 255u};
    uploadTexture(fallback, GltfSkinning::Sampler{}, VK_FORMAT_R8G8B8A8_SRGB, m_baseColorTextures.back());

    const std::vector<GltfSkinning::Texture>& textures =
        scene.materialAsset().textures();
    const std::vector<GltfSkinning::Image>& images =
        scene.materialAsset().images();
    const std::vector<GltfSkinning::Sampler>& samplers =
        scene.materialAsset().samplers();
    for (std::size_t slot = 0; slot < sourceTextureIndices.size(); ++slot)
    {
        const std::string progressMessage =
            (sourceTextureIndices[slot].linearNormal
                ? "Uploading linear normal texture " : "Uploading sRGB color texture ") +
            std::to_string(slot + 1u) + "/" +
            std::to_string(sourceTextureIndices.size());
        reportStartupProgress(
            progress,
            sourceTextureIndices.empty()
                ? 1.0f
                : static_cast<float>(slot) /
                    static_cast<float>(sourceTextureIndices.size()),
            progressMessage.c_str());
        const auto& request = sourceTextureIndices[slot];
        const std::uint32_t textureIndex = request.sourceTextureIndex;
        if (textureIndex >= textures.size())
            throw std::runtime_error(
                "A Vulkan texture index is outside textures[].");
        const GltfSkinning::Texture& texture = textures[textureIndex];
        if (texture.source < 0 ||
            static_cast<std::size_t>(texture.source) >= images.size())
        {
            throw std::runtime_error(
                "A Vulkan texture source is outside images[].");
        }
        GltfSkinning::Sampler sampler;
        if (texture.sampler >= 0)
        {
            if (static_cast<std::size_t>(texture.sampler) >= samplers.size())
                throw std::runtime_error(
                    "A Vulkan texture sampler index is outside samplers[].");
            sampler = samplers[static_cast<std::size_t>(texture.sampler)];
        }
        GltfSkinning::ImageSource sourceImage = GltfSkinning::resolveBaseColorImageSource(
            scene.materialAsset(), static_cast<std::size_t>(texture.source));
        CpuColorImage image;
        try { image = decodeRgbaTextureImage(sourceImage); }
        catch (const std::exception& error)
        {
            throw std::runtime_error("Cannot decode texture image " + sourceImage.label + ": " + error.what());
        }
        m_baseColorTextures.emplace_back();
        uploadTexture(image, sampler, request.linearNormal
            ? VK_FORMAT_R8G8B8A8_UNORM : VK_FORMAT_R8G8B8A8_SRGB,
            m_baseColorTextures.back());
    }
    reportStartupProgress(progress, 1.0f, "Color and normal textures ready");
}

void VulkanTetRayTracing::createStaticGeometryAndBlases(
    const TetCageScene& scene,
    const StartupProgressCallback& progress)
{
    std::vector<GpuVertex> vertices;
    std::vector<std::uint32_t> indices;
    std::vector<GeometryRange> ranges;
    ranges.reserve(scene.tets.size());

    for (std::size_t tetIndex = 0; tetIndex < scene.tets.size(); ++tetIndex)
    {
        if (tetIndex >= scene.microMeshes.size()) continue;
        const MicroMesh& mesh = scene.microMeshes[tetIndex];
        if (mesh.vertices.empty() || mesh.triangles.empty()) continue;
        const Tet& tet = scene.tets[tetIndex];
        if (tet.v[0] < 0 ||
            static_cast<std::size_t>(tet.v[0]) >= cageReferenceVertices(scene).size())
        {
            throw std::runtime_error(
                "Tet reference origin is outside the cage vertex array during Vulkan BLAS construction.");
        }

        GeometryRange range{};
        range.tetIndex = checkedCount(tetIndex, "BLAS tet index");
        range.firstVertex = checkedCount(vertices.size(), "BLAS first vertex");
        range.firstIndex = checkedCount(indices.size(), "BLAS first index");
        const SampleMath::Vec3 origin =
            cageReferenceVertices(scene)[static_cast<std::size_t>(tet.v[0])];
        for (const SampleMath::Vec3& point : mesh.vertices)
        {
            const SampleMath::Vec3 local = point - origin;
            vertices.push_back({local.x, local.y, local.z, 0.0f});
        }
        for (const Triangle& triangle : mesh.triangles)
        {
            for (std::uint32_t localIndex : triangle.i)
            {
                if (localIndex >= mesh.vertices.size())
                    throw std::runtime_error(
                        "Fragment triangle index is outside its local vertex range during Vulkan BLAS construction.");
                indices.push_back(localIndex);
            }
        }
        range.vertexCount = checkedCount(
            mesh.vertices.size(), "BLAS vertex count");
        range.indexCount = checkedCount(
            indices.size() - range.firstIndex, "BLAS index count");
        if ((range.indexCount % 3u) != 0u)
            throw std::runtime_error(
                "Vulkan BLAS fragment index count is not divisible by three.");
        ranges.push_back(range);
    }
    if (ranges.empty())
        throw std::runtime_error(
            "The Vulkan ray-tracing path requires at least one non-empty clipped tet fragment.");

    reportStartupProgress(progress, 0.08f, "Uploading reference-local BLAS geometry");
    uploadDeviceBuffer(
        vertices.data(), byteSize(vertices, "BLAS vertices"),
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        m_blasVertices);
    uploadDeviceBuffer(
        indices.data(), byteSize(indices, "BLAS indices"),
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
            VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
        m_blasIndices);

    const VkDeviceAddress vertexAddress = bufferAddress(m_blasVertices.buffer);
    const VkDeviceAddress indexAddress = bufferAddress(m_blasIndices.buffer);
    VkDeviceSize maximumScratch = 0;
    m_blases.reserve(ranges.size());

    for (const GeometryRange& range : ranges)
    {
        VkAccelerationStructureGeometryKHR geometry{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
        geometry.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
        // Material alpha and per-triangle sidedness are resolved in any-hit.
        geometry.flags = 0;
        geometry.geometry.triangles.sType =
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
        geometry.geometry.triangles.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
        geometry.geometry.triangles.vertexData.deviceAddress =
            vertexAddress +
            static_cast<VkDeviceSize>(range.firstVertex) * sizeof(GpuVertex);
        geometry.geometry.triangles.vertexStride = sizeof(GpuVertex);
        geometry.geometry.triangles.maxVertex = range.vertexCount - 1u;
        geometry.geometry.triangles.indexType = VK_INDEX_TYPE_UINT32;
        geometry.geometry.triangles.indexData.deviceAddress =
            indexAddress +
            static_cast<VkDeviceSize>(range.firstIndex) * sizeof(std::uint32_t);

        const std::uint32_t primitiveCount = range.indexCount / 3u;
        if (primitiveCount > m_accelerationProperties.maxPrimitiveCount)
            throw std::runtime_error(
                "A clipped tet fragment exceeds Vulkan maxPrimitiveCount.");
        VkAccelerationStructureBuildGeometryInfoKHR buildInfo{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
        buildInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        buildInfo.flags =
            VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
        buildInfo.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
        buildInfo.geometryCount = 1;
        buildInfo.pGeometries = &geometry;

        VkAccelerationStructureBuildSizesInfoKHR sizes{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
        m_dispatch.getBuildSizes(
            m_device,
            VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,
            &buildInfo,
            &primitiveCount,
            &sizes);

        m_blases.emplace_back();
        AccelerationStructure& blas = m_blases.back();
        blas.tetIndex = range.tetIndex;
        createBuffer(
            sizes.accelerationStructureSize,
            VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR |
                VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            blas.storage);
        VkAccelerationStructureCreateInfoKHR createInfo{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
        createInfo.buffer = blas.storage.buffer;
        createInfo.size = sizes.accelerationStructureSize;
        createInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        checkVk(
            m_dispatch.createAccelerationStructure(
                m_device, &createInfo, nullptr, &blas.handle),
            "vkCreateAccelerationStructureKHR(BLAS)");
        maximumScratch = std::max(maximumScratch, sizes.buildScratchSize);
    }

    createBuffer(
        maximumScratch,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_blasScratch);
    const VkDeviceAddress scratchAddress = bufferAddress(m_blasScratch.buffer);
    if ((scratchAddress %
         m_accelerationProperties.minAccelerationStructureScratchOffsetAlignment) != 0)
    {
        throw std::runtime_error(
            "Vulkan BLAS scratch address does not satisfy the device alignment requirement.");
    }

    reportStartupProgress(progress, 0.35f, "Recording static per-tet BLAS builds");
    beginCommands();
    for (std::size_t blasIndex = 0; blasIndex < ranges.size(); ++blasIndex)
    {
        const GeometryRange& range = ranges[blasIndex];
        VkAccelerationStructureGeometryKHR geometry{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
        geometry.geometryType = VK_GEOMETRY_TYPE_TRIANGLES_KHR;
        geometry.flags = 0;
        geometry.geometry.triangles.sType =
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_TRIANGLES_DATA_KHR;
        geometry.geometry.triangles.vertexFormat = VK_FORMAT_R32G32B32_SFLOAT;
        geometry.geometry.triangles.vertexData.deviceAddress =
            vertexAddress +
            static_cast<VkDeviceSize>(range.firstVertex) * sizeof(GpuVertex);
        geometry.geometry.triangles.vertexStride = sizeof(GpuVertex);
        geometry.geometry.triangles.maxVertex = range.vertexCount - 1u;
        geometry.geometry.triangles.indexType = VK_INDEX_TYPE_UINT32;
        geometry.geometry.triangles.indexData.deviceAddress =
            indexAddress +
            static_cast<VkDeviceSize>(range.firstIndex) * sizeof(std::uint32_t);

        VkAccelerationStructureBuildGeometryInfoKHR buildInfo{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
        buildInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL_KHR;
        buildInfo.flags =
            VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR;
        buildInfo.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
        buildInfo.dstAccelerationStructure = m_blases[blasIndex].handle;
        buildInfo.geometryCount = 1;
        buildInfo.pGeometries = &geometry;
        buildInfo.scratchData.deviceAddress = scratchAddress;
        VkAccelerationStructureBuildRangeInfoKHR buildRange{};
        buildRange.primitiveCount = range.indexCount / 3u;
        const VkAccelerationStructureBuildRangeInfoKHR* rangePointer =
            &buildRange;
        m_dispatch.cmdBuild(
            m_commandBuffer, 1, &buildInfo, &rangePointer);

        VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
        barrier.srcAccessMask =
            VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
        barrier.dstAccessMask =
            VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR |
            VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
        vkCmdPipelineBarrier(
            m_commandBuffer,
            VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            0, 1, &barrier, 0, nullptr, 0, nullptr);
    }
    submitCommands();

    for (AccelerationStructure& blas : m_blases)
    {
        VkAccelerationStructureDeviceAddressInfoKHR addressInfo{
            VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR};
        addressInfo.accelerationStructure = blas.handle;
        blas.address = m_dispatch.getAddress(m_device, &addressInfo);
        if (blas.address == 0)
            throw std::runtime_error(
                "Vulkan returned a zero device address for a tet BLAS.");
    }
    // Static BLASes are immutable; their build scratch is not a frame resource.
    destroyBuffer(m_blasScratch);
    reportStartupProgress(progress, 1.00f, "Static per-tet BLASes built");
}

void VulkanTetRayTracing::createInstanceResources(
    const TetCageScene& scene)
{
    const std::vector<SampleMath::Vec3> initialVertices =
        sampleCageVertices(scene, 0.0f);
    if (initialVertices.size() != cageReferenceVertices(scene).size())
        throw std::runtime_error(
            "Initial cage pose does not match the affine-reference vertex count.");

    std::vector<GpuInstanceSource> sources;
    std::vector<VkAccelerationStructureInstanceKHR> instances;
    sources.reserve(m_blases.size());
    instances.reserve(m_blases.size());
    for (const AccelerationStructure& blas : m_blases)
    {
        const std::size_t tetIndex = blas.tetIndex;
        if (tetIndex >= scene.tets.size())
            throw std::runtime_error(
                "BLAS-to-tet mapping is outside the scene topology.");
        const Tet& tet = scene.tets[tetIndex];
        std::array<SampleMath::Vec3, 4> referenceTet;
        std::array<SampleMath::Vec3, 4> animatedTet;
        for (std::size_t corner = 0; corner < 4; ++corner)
        {
            if (tet.v[corner] < 0 ||
                static_cast<std::size_t>(tet.v[corner]) >=
                    cageReferenceVertices(scene).size())
            {
                throw std::runtime_error(
                    "Tet index is outside the reference cage during Vulkan instance creation.");
            }
            const std::size_t vertex = static_cast<std::size_t>(tet.v[corner]);
            referenceTet[corner] = cageReferenceVertices(scene)[vertex];
            animatedTet[corner] = initialVertices[vertex];
        }

        const SampleMath::Mat3 referenceBasis = SampleMath::makeBasisColumns(
            referenceTet[1] - referenceTet[0],
            referenceTet[2] - referenceTet[0],
            referenceTet[3] - referenceTet[0]);
        const float referenceDeterminant =
            SampleMath::determinant(referenceBasis);
        const SampleMath::Mat3 inverseReference =
            SampleMath::inverse(referenceBasis);

        GpuInstanceSource source{};
        source.metadata[0] = blas.tetIndex;
        source.metadata[1] = static_cast<std::uint32_t>(blas.address);
        source.metadata[2] = static_cast<std::uint32_t>(blas.address >> 32u);
        for (std::size_t column = 0; column < 3; ++column)
        {
            source.inverseReferenceRow0[column] = inverseReference.m[0][column];
            source.inverseReferenceRow1[column] = inverseReference.m[1][column];
            source.inverseReferenceRow2[column] = inverseReference.m[2][column];
        }
        source.inverseReferenceRow0[3] = referenceDeterminant;
        source.referenceOrigin[0] = referenceTet[0].x;
        source.referenceOrigin[1] = referenceTet[0].y;
        source.referenceOrigin[2] = referenceTet[0].z;
        source.referenceOrigin[3] = 1.0f;
        sources.push_back(source);

        const SampleMath::Mat3 animatedBasis = SampleMath::makeBasisColumns(
            animatedTet[1] - animatedTet[0],
            animatedTet[2] - animatedTet[0],
            animatedTet[3] - animatedTet[0]);
        const float relativeThreshold = std::max(
            std::fabs(referenceDeterminant) * 1.0e-10f,
            1.0e-30f);
        const bool usable =
            std::fabs(SampleMath::determinant(animatedBasis)) >
            relativeThreshold;
        const SampleMath::Affine3x4 transform =
            SampleMath::makeTetInstanceTransform(
                referenceTet, usable ? animatedTet : referenceTet);

        VkAccelerationStructureInstanceKHR instance{};
        for (std::size_t row = 0; row < 3; ++row)
            for (std::size_t column = 0; column < 4; ++column)
                instance.transform.matrix[row][column] =
                    transform.m[row][column];
        instance.instanceCustomIndex = blas.tetIndex;
        instance.mask = usable ? 0xffu : 0u;
        instance.instanceShaderBindingTableRecordOffset = 0u;
        instance.flags =
            VK_GEOMETRY_INSTANCE_TRIANGLE_FACING_CULL_DISABLE_BIT_KHR |
            VK_GEOMETRY_INSTANCE_TRIANGLE_FRONT_COUNTERCLOCKWISE_BIT_KHR;
        instance.accelerationStructureReference = blas.address;
        instances.push_back(instance);
    }

    m_instanceCount = checkedCount(instances.size(), "TLAS instance count");
    if (m_instanceCount > m_accelerationProperties.maxInstanceCount)
        throw std::runtime_error(
            "The Vulkan tet instance count exceeds maxInstanceCount.");
    uploadDeviceBuffer(
        sources.data(), byteSize(sources, "Instance sources"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        m_instanceSources);
    uploadDeviceBuffer(
        instances.data(), byteSize(instances, "TLAS instances"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
            VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        m_instances);
}

void VulkanTetRayTracing::createTopLevelAccelerationStructure()
{
    VkAccelerationStructureGeometryKHR geometry{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    geometry.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    geometry.geometry.instances.sType =
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    geometry.geometry.instances.arrayOfPointers = VK_FALSE;
    geometry.geometry.instances.data.deviceAddress =
        bufferAddress(m_instances.buffer);

    VkAccelerationStructureBuildGeometryInfoKHR buildInfo{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    buildInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    buildInfo.flags =
        VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR |
        VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_UPDATE_BIT_KHR;
    buildInfo.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_BUILD_KHR;
    buildInfo.geometryCount = 1;
    buildInfo.pGeometries = &geometry;

    VkAccelerationStructureBuildSizesInfoKHR sizes{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_SIZES_INFO_KHR};
    m_dispatch.getBuildSizes(
        m_device,
        VK_ACCELERATION_STRUCTURE_BUILD_TYPE_DEVICE_KHR,
        &buildInfo,
        &m_instanceCount,
        &sizes);
    createBuffer(
        sizes.accelerationStructureSize,
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_STORAGE_BIT_KHR |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_tlas.storage);
    VkAccelerationStructureCreateInfoKHR createInfo{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_CREATE_INFO_KHR};
    createInfo.buffer = m_tlas.storage.buffer;
    createInfo.size = sizes.accelerationStructureSize;
    createInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    checkVk(
        m_dispatch.createAccelerationStructure(
            m_device, &createInfo, nullptr, &m_tlas.handle),
        "vkCreateAccelerationStructureKHR(TLAS)");

    createBuffer(
        std::max(sizes.buildScratchSize, sizes.updateScratchSize),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_tlasScratch);
    const VkDeviceAddress tlasScratchAddress =
        bufferAddress(m_tlasScratch.buffer);
    if ((tlasScratchAddress %
         m_accelerationProperties.minAccelerationStructureScratchOffsetAlignment) != 0)
    {
        throw std::runtime_error(
            "Vulkan TLAS scratch address does not satisfy the device alignment requirement.");
    }

    buildInfo.dstAccelerationStructure = m_tlas.handle;
    buildInfo.scratchData.deviceAddress = tlasScratchAddress;
    VkAccelerationStructureBuildRangeInfoKHR range{};
    range.primitiveCount = m_instanceCount;
    const VkAccelerationStructureBuildRangeInfoKHR* rangePointer = &range;
    beginCommands();
    m_dispatch.cmdBuild(
        m_commandBuffer, 1, &buildInfo, &rangePointer);
    VkMemoryBarrier barrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    barrier.srcAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
    barrier.dstAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    vkCmdPipelineBarrier(
        m_commandBuffer,
        VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
        VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
        0, 1, &barrier, 0, nullptr, 0, nullptr);
    submitCommands();

    VkAccelerationStructureDeviceAddressInfoKHR addressInfo{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_DEVICE_ADDRESS_INFO_KHR};
    addressInfo.accelerationStructure = m_tlas.handle;
    m_tlas.address = m_dispatch.getAddress(m_device, &addressInfo);
    if (m_tlas.address == 0)
        throw std::runtime_error("Vulkan returned a zero TLAS device address.");
}

void VulkanTetRayTracing::createInstancePipeline(
    const VulkanTetDeformation& deformation)
{
    std::array<VkDescriptorSetLayoutBinding, 4> bindings{};
    for (std::uint32_t index = 0; index < bindings.size(); ++index)
    {
        bindings[index].binding = index;
        bindings[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[index].descriptorCount = 1;
        bindings[index].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo layoutInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layoutInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
    layoutInfo.pBindings = bindings.data();
    checkVk(
        vkCreateDescriptorSetLayout(
            m_device, &layoutInfo, nullptr, &m_instanceDescriptorSetLayout),
        "vkCreateDescriptorSetLayout(instance compute)");

    VkDescriptorPoolSize poolSize{};
    poolSize.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    poolSize.descriptorCount = static_cast<std::uint32_t>(bindings.size());
    VkDescriptorPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = 1;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    checkVk(
        vkCreateDescriptorPool(
            m_device, &poolInfo, nullptr, &m_instanceDescriptorPool),
        "vkCreateDescriptorPool(instance compute)");
    VkDescriptorSetAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocateInfo.descriptorPool = m_instanceDescriptorPool;
    allocateInfo.descriptorSetCount = 1;
    allocateInfo.pSetLayouts = &m_instanceDescriptorSetLayout;
    checkVk(
        vkAllocateDescriptorSets(
            m_device, &allocateInfo, &m_instanceDescriptorSet),
        "vkAllocateDescriptorSets(instance compute)");

    const std::array<VkBuffer, 4> buffers = {
        deformation.currentCageBuffer(),
        deformation.tetBuffer(),
        m_instanceSources.buffer,
        m_instances.buffer
    };
    std::array<VkDescriptorBufferInfo, 4> bufferInfos{};
    std::array<VkWriteDescriptorSet, 4> writes{};
    for (std::uint32_t index = 0; index < buffers.size(); ++index)
    {
        bufferInfos[index].buffer = buffers[index];
        bufferInfos[index].range = VK_WHOLE_SIZE;
        writes[index].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[index].dstSet = m_instanceDescriptorSet;
        writes[index].dstBinding = index;
        writes[index].descriptorCount = 1;
        writes[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[index].pBufferInfo = &bufferInfos[index];
    }
    vkUpdateDescriptorSets(
        m_device,
        static_cast<std::uint32_t>(writes.size()), writes.data(),
        0, nullptr);

    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    pushRange.size = sizeof(InstancePushConstants);
    VkPipelineLayoutCreateInfo pipelineLayoutInfo{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayoutInfo.setLayoutCount = 1;
    pipelineLayoutInfo.pSetLayouts = &m_instanceDescriptorSetLayout;
    pipelineLayoutInfo.pushConstantRangeCount = 1;
    pipelineLayoutInfo.pPushConstantRanges = &pushRange;
    checkVk(
        vkCreatePipelineLayout(
            m_device, &pipelineLayoutInfo, nullptr, &m_instancePipelineLayout),
        "vkCreatePipelineLayout(instance compute)");

    const std::vector<std::uint32_t> code =
        readSpirv("TetCageInstances.comp.spv");
    const VkShaderModule module = createShaderModule(m_device, code);
    VkPipelineShaderStageCreateInfo stage{
        VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = module;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipelineInfo{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipelineInfo.stage = stage;
    pipelineInfo.layout = m_instancePipelineLayout;
    const VkResult result = vkCreateComputePipelines(
        m_device, VK_NULL_HANDLE, 1, &pipelineInfo,
        nullptr, &m_instancePipeline);
    vkDestroyShaderModule(m_device, module, nullptr);
    checkVk(result, "vkCreateComputePipelines(instance compute)");
}

void VulkanTetRayTracing::createRayDescriptors(
    const VulkanTetDeformation& deformation)
{
    std::array<VkDescriptorSetLayoutBinding, 9> bindings{};
    bindings[0].binding = 0;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_RAYGEN_BIT_KHR |
        VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR;
    bindings[1].binding = 1;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_RAYGEN_BIT_KHR;
    for (std::uint32_t index = 2; index < 8u; ++index)
    {
        bindings[index].binding = index;
        bindings[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[index].descriptorCount = 1;
        bindings[index].stageFlags =
            VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR |
            VK_SHADER_STAGE_ANY_HIT_BIT_KHR;
    }
    bindings[8].binding = 8;
    bindings[8].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[8].descriptorCount =
        VulkanTetDeformation::MaxBaseColorTextureDescriptors;
    bindings[8].stageFlags =
        VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR |
        VK_SHADER_STAGE_ANY_HIT_BIT_KHR;
    VkDescriptorSetLayoutCreateInfo layoutInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    layoutInfo.bindingCount = static_cast<std::uint32_t>(bindings.size());
    layoutInfo.pBindings = bindings.data();
    checkVk(
        vkCreateDescriptorSetLayout(
            m_device, &layoutInfo, nullptr, &m_rayDescriptorSetLayout),
        "vkCreateDescriptorSetLayout(ray tracing)");

    std::array<VkDescriptorPoolSize, 4> poolSizes{};
    poolSizes[0].type = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;
    poolSizes[0].descriptorCount = 1;
    poolSizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    poolSizes[1].descriptorCount = 1;
    poolSizes[2].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    poolSizes[2].descriptorCount = 6;
    poolSizes[3].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    poolSizes[3].descriptorCount =
        VulkanTetDeformation::MaxBaseColorTextureDescriptors;
    VkDescriptorPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = 1;
    poolInfo.poolSizeCount = static_cast<std::uint32_t>(poolSizes.size());
    poolInfo.pPoolSizes = poolSizes.data();
    checkVk(
        vkCreateDescriptorPool(
            m_device, &poolInfo, nullptr, &m_rayDescriptorPool),
        "vkCreateDescriptorPool(ray tracing)");
    VkDescriptorSetAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocateInfo.descriptorPool = m_rayDescriptorPool;
    allocateInfo.descriptorSetCount = 1;
    allocateInfo.pSetLayouts = &m_rayDescriptorSetLayout;
    checkVk(
        vkAllocateDescriptorSets(
            m_device, &allocateInfo, &m_rayDescriptorSet),
        "vkAllocateDescriptorSets(ray tracing)");

    VkWriteDescriptorSetAccelerationStructureKHR accelerationWrite{
        VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET_ACCELERATION_STRUCTURE_KHR};
    accelerationWrite.accelerationStructureCount = 1;
    accelerationWrite.pAccelerationStructures = &m_tlas.handle;
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.pNext = &accelerationWrite;
    write.dstSet = m_rayDescriptorSet;
    write.dstBinding = 0;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR;

    const std::array<VkBuffer, 6> buffers = {
        deformation.fragmentReferenceVertexBuffer(),
        deformation.fragmentIndexBuffer(),
        deformation.fragmentRangeBuffer(),
        deformation.fragmentShadingAttributeBuffer(),
        deformation.fragmentTriangleMaterialBuffer(),
        deformation.fragmentMaterialBuffer()
    };
    std::array<VkDescriptorBufferInfo, 6> bufferInfos{};
    std::array<VkWriteDescriptorSet, 7> writes{};
    writes[0] = write;
    for (std::uint32_t index = 0; index < buffers.size(); ++index)
    {
        if (buffers[index] == VK_NULL_HANDLE)
            throw std::runtime_error(
                "Vulkan hit shaders require initialized fragment buffers.");
        bufferInfos[index].buffer = buffers[index];
        bufferInfos[index].range = VK_WHOLE_SIZE;
        writes[index + 1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[index + 1].dstSet = m_rayDescriptorSet;
        writes[index + 1].dstBinding = index + 2;
        writes[index + 1].descriptorCount = 1;
        writes[index + 1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[index + 1].pBufferInfo = &bufferInfos[index];
    }
    vkUpdateDescriptorSets(
        m_device,
        static_cast<std::uint32_t>(writes.size()), writes.data(),
        0, nullptr);

    if (m_baseColorTextures.empty())
        throw std::runtime_error(
            "Vulkan base-color fallback texture was not initialized.");
    std::array<
        VkDescriptorImageInfo,
        VulkanTetDeformation::MaxBaseColorTextureDescriptors> imageInfos{};
    for (VkDescriptorImageInfo& imageInfo : imageInfos)
    {
        imageInfo.sampler = m_baseColorTextures.front().sampler;
        imageInfo.imageView = m_baseColorTextures.front().view;
        imageInfo.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    }
    for (std::size_t slot = 0;
         slot < m_baseColorTextures.size(); ++slot)
    {
        imageInfos[slot].sampler = m_baseColorTextures[slot].sampler;
        imageInfos[slot].imageView = m_baseColorTextures[slot].view;
    }
    VkWriteDescriptorSet imageWrite{
        VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    imageWrite.dstSet = m_rayDescriptorSet;
    imageWrite.dstBinding = 8;
    imageWrite.descriptorCount =
        static_cast<std::uint32_t>(imageInfos.size());
    imageWrite.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    imageWrite.pImageInfo = imageInfos.data();
    vkUpdateDescriptorSets(m_device, 1, &imageWrite, 0, nullptr);
}

void VulkanTetRayTracing::createRayPipeline()
{
    const std::array<std::vector<std::uint32_t>, 6> code = {
        readSpirv("TetCageRaygen.rgen.spv"),
        readSpirv("TetCageMiss.rmiss.spv"),
        readSpirv("TetCageClosestHit.rchit.spv"),
        readSpirv("TetCageAnyHit.rahit.spv"),
        readSpirv("TetCageShadowMiss.rmiss.spv"),
        readSpirv("TetCageShadowAnyHit.rahit.spv")
    };
    std::array<VkShaderModule, 6> modules{};
    for (std::size_t index = 0; index < modules.size(); ++index)
        modules[index] = createShaderModule(m_device, code[index]);

    std::array<VkPipelineShaderStageCreateInfo, 6> stages{};
    const std::array<VkShaderStageFlagBits, 6> stageTypes = {
        VK_SHADER_STAGE_RAYGEN_BIT_KHR,
        VK_SHADER_STAGE_MISS_BIT_KHR,
        VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR,
        VK_SHADER_STAGE_ANY_HIT_BIT_KHR,
        VK_SHADER_STAGE_MISS_BIT_KHR,
        VK_SHADER_STAGE_ANY_HIT_BIT_KHR
    };
    for (std::size_t index = 0; index < stages.size(); ++index)
    {
        stages[index].sType =
            VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        stages[index].stage = stageTypes[index];
        stages[index].module = modules[index];
        stages[index].pName = "main";
    }

    std::array<VkRayTracingShaderGroupCreateInfoKHR, 5> groups{};
    for (VkRayTracingShaderGroupCreateInfoKHR& group : groups)
    {
        group.sType =
            VK_STRUCTURE_TYPE_RAY_TRACING_SHADER_GROUP_CREATE_INFO_KHR;
        group.generalShader = VK_SHADER_UNUSED_KHR;
        group.closestHitShader = VK_SHADER_UNUSED_KHR;
        group.anyHitShader = VK_SHADER_UNUSED_KHR;
        group.intersectionShader = VK_SHADER_UNUSED_KHR;
    }
    groups[0].type = VK_RAY_TRACING_SHADER_GROUP_TYPE_GENERAL_KHR;
    groups[0].generalShader = 0;
    groups[1].type = VK_RAY_TRACING_SHADER_GROUP_TYPE_GENERAL_KHR;
    groups[1].generalShader = 1;
    groups[2].type = VK_RAY_TRACING_SHADER_GROUP_TYPE_TRIANGLES_HIT_GROUP_KHR;
    groups[2].closestHitShader = 2;
    groups[2].anyHitShader = 3;
    groups[3].type = VK_RAY_TRACING_SHADER_GROUP_TYPE_GENERAL_KHR;
    groups[3].generalShader = 4;
    groups[4].type = VK_RAY_TRACING_SHADER_GROUP_TYPE_TRIANGLES_HIT_GROUP_KHR;
    groups[4].anyHitShader = 5; // Separate shadow payload; no closest hit.

    VkPushConstantRange pushRange{};
    pushRange.stageFlags =
        VK_SHADER_STAGE_RAYGEN_BIT_KHR |
        VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR |
        VK_SHADER_STAGE_ANY_HIT_BIT_KHR;
    pushRange.size = sizeof(m_camera) + sizeof(m_shadowParameters);
    VkPipelineLayoutCreateInfo layoutInfo{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layoutInfo.setLayoutCount = 1;
    layoutInfo.pSetLayouts = &m_rayDescriptorSetLayout;
    layoutInfo.pushConstantRangeCount = 1;
    layoutInfo.pPushConstantRanges = &pushRange;
    checkVk(
        vkCreatePipelineLayout(
            m_device, &layoutInfo, nullptr, &m_rayPipelineLayout),
        "vkCreatePipelineLayout(ray tracing)");

    VkRayTracingPipelineCreateInfoKHR pipelineInfo{
        VK_STRUCTURE_TYPE_RAY_TRACING_PIPELINE_CREATE_INFO_KHR};
    pipelineInfo.stageCount = static_cast<std::uint32_t>(stages.size());
    pipelineInfo.pStages = stages.data();
    pipelineInfo.groupCount = static_cast<std::uint32_t>(groups.size());
    pipelineInfo.pGroups = groups.data();
    pipelineInfo.maxPipelineRayRecursionDepth = m_recursionDepth;
    pipelineInfo.layout = m_rayPipelineLayout;
    const VkResult result = m_dispatch.createRayTracingPipelines(
        m_device,
        VK_NULL_HANDLE,
        VK_NULL_HANDLE,
        1,
        &pipelineInfo,
        nullptr,
        &m_rayPipeline);
    for (VkShaderModule module : modules)
        vkDestroyShaderModule(m_device, module, nullptr);
    checkVk(result, "vkCreateRayTracingPipelinesKHR");
}

void VulkanTetRayTracing::createShaderBindingTable()
{
    constexpr std::uint32_t GroupCount = 5;
    const VkDeviceSize handleSize = m_rayProperties.shaderGroupHandleSize;
    const VulkanShadows::SbtLayout layout = VulkanShadows::sbtLayout(
        m_rayProperties.shaderGroupHandleSize,
        m_rayProperties.shaderGroupHandleAlignment,
        m_rayProperties.shaderGroupBaseAlignment,
        m_rayProperties.maxShaderGroupStride);
    const VkDeviceSize handleStride = layout.stride;
    const VkDeviceSize totalSize = layout.size;
    std::vector<std::byte> handles(
        static_cast<std::size_t>(handleSize * GroupCount));
    checkVk(
        m_dispatch.getShaderGroupHandles(
            m_device,
            m_rayPipeline,
            0,
            GroupCount,
            handles.size(),
            handles.data()),
        "vkGetRayTracingShaderGroupHandlesKHR");
    std::vector<std::byte> records(static_cast<std::size_t>(totalSize));
    for (std::uint32_t group = 0; group < GroupCount; ++group)
    {
        std::memcpy(
            records.data() + static_cast<std::size_t>(layout.groupOffsets[group]),
            handles.data() + static_cast<std::size_t>(handleSize * group),
            static_cast<std::size_t>(handleSize));
    }
    uploadDeviceBuffer(
        records.data(), totalSize,
        VK_BUFFER_USAGE_SHADER_BINDING_TABLE_BIT_KHR |
            VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT,
        m_shaderBindingTable);
    const VkDeviceAddress address = bufferAddress(m_shaderBindingTable.buffer);
    if ((address % m_rayProperties.shaderGroupBaseAlignment) != 0)
        throw std::runtime_error(
            "Vulkan SBT buffer device address does not satisfy shaderGroupBaseAlignment.");
    m_raygenRegion = {address, handleStride, handleStride};
    m_missRegion = {address + layout.missOffset, handleStride, 2u * handleStride};
    m_hitRegion = {address + layout.hitOffset, handleStride, 2u * handleStride};
    m_callableRegion = {};
}

void VulkanTetRayTracing::buildCamera(const TetCageScene& scene)
{
    m_view.frame(cageReferenceVertices(scene));
    SampleMath::Vec3 minimum = cageReferenceVertices(scene).front(), maximum = minimum;
    for (const auto& p : cageReferenceVertices(scene))
    {
        minimum = {std::min(minimum.x, p.x), std::min(minimum.y, p.y), std::min(minimum.z, p.z)};
        maximum = {std::max(maximum.x, p.x), std::max(maximum.y, p.y), std::max(maximum.z, p.z)};
    }
    m_shadowParameters[1] = VulkanShadows::sceneBias(
        std::max(0.5f * SampleMath::length(maximum - minimum), 1.0e-3f));
    updateCameraPushConstants();
}

void VulkanTetRayTracing::setCamera(const VulkanSampleCamera& camera) noexcept
{
    m_view = camera;
    updateCameraPushConstants();
}

void VulkanTetRayTracing::updateCameraPushConstants() noexcept
{
    const float aspect = m_extent.height == 0 ? 1.0f :
        static_cast<float>(m_extent.width) / static_cast<float>(m_extent.height);
    m_view.writePushConstants(aspect, m_camera);
}

void VulkanTetRayTracing::createSwapchainResources(
    VkExtent2D extent,
    VkFormat swapchainFormat)
{
    if (extent.width == 0 || extent.height == 0)
        throw std::runtime_error(
            "Vulkan ray output requires a nonzero swapchain extent.");
    destroySwapchainResources();
    m_extent = extent;

    VkFormatProperties outputProperties{};
    vkGetPhysicalDeviceFormatProperties(
        m_physicalDevice, m_outputFormat, &outputProperties);
    const VkFormatFeatureFlags requiredOutput =
        VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT |
        VK_FORMAT_FEATURE_BLIT_SRC_BIT;
    if ((outputProperties.optimalTilingFeatures & requiredOutput) !=
        requiredOutput)
    {
        throw std::runtime_error(
            "VK_FORMAT_R8G8B8A8_UNORM lacks storage-image or blit-source support.");
    }
    VkFormatProperties swapchainProperties{};
    vkGetPhysicalDeviceFormatProperties(
        m_physicalDevice, swapchainFormat, &swapchainProperties);
    if ((swapchainProperties.optimalTilingFeatures &
         VK_FORMAT_FEATURE_BLIT_DST_BIT) == 0)
    {
        throw std::runtime_error(
            "The selected swapchain format cannot receive the ray output through vkCmdBlitImage.");
    }

    VkImageCreateInfo imageInfo{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    imageInfo.imageType = VK_IMAGE_TYPE_2D;
    imageInfo.format = m_outputFormat;
    imageInfo.extent = {extent.width, extent.height, 1};
    imageInfo.mipLevels = 1;
    imageInfo.arrayLayers = 1;
    imageInfo.samples = VK_SAMPLE_COUNT_1_BIT;
    imageInfo.tiling = VK_IMAGE_TILING_OPTIMAL;
    imageInfo.usage =
        VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    imageInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    imageInfo.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    checkVk(
        vkCreateImage(m_device, &imageInfo, nullptr, &m_outputImage),
        "vkCreateImage(ray output)");

    VkMemoryRequirements requirements{};
    vkGetImageMemoryRequirements(m_device, m_outputImage, &requirements);
    bool hostCoherent = false;
    VkMemoryAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocateInfo.allocationSize = requirements.size;
    allocateInfo.memoryTypeIndex = findMemoryType(
        requirements.memoryTypeBits,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        hostCoherent);
    checkVk(
        vkAllocateMemory(
            m_device, &allocateInfo, nullptr, &m_outputMemory),
        "vkAllocateMemory(ray output)");
    checkVk(
        vkBindImageMemory(
            m_device, m_outputImage, m_outputMemory, 0),
        "vkBindImageMemory(ray output)");

    VkImageViewCreateInfo viewInfo{
        VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    viewInfo.image = m_outputImage;
    viewInfo.viewType = VK_IMAGE_VIEW_TYPE_2D;
    viewInfo.format = m_outputFormat;
    viewInfo.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    viewInfo.subresourceRange.levelCount = 1;
    viewInfo.subresourceRange.layerCount = 1;
    checkVk(
        vkCreateImageView(
            m_device, &viewInfo, nullptr, &m_outputView),
        "vkCreateImageView(ray output)");

    beginCommands();
    VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    barrier.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = m_outputImage;
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    barrier.subresourceRange.levelCount = 1;
    barrier.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(
        m_commandBuffer,
        VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
        VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
        0, 0, nullptr, 0, nullptr, 1, &barrier);
    submitCommands();
    updateRayOutputDescriptor();

    updateCameraPushConstants();
}

void VulkanTetRayTracing::updateRayOutputDescriptor()
{
    VkDescriptorImageInfo imageInfo{};
    imageInfo.imageView = m_outputView;
    imageInfo.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = m_rayDescriptorSet;
    write.dstBinding = 1;
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    write.pImageInfo = &imageInfo;
    vkUpdateDescriptorSets(m_device, 1, &write, 0, nullptr);
}

void VulkanTetRayTracing::recordFrame(
    VkCommandBuffer commandBuffer,
    VkImage swapchainImage) const
{
    // One serialized TLAS is shared across frames. Make last frame's instance
    // consumption visible before compute overwrites the exact same records.
    VkBufferMemoryBarrier instanceWritable{
        VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
    instanceWritable.srcAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    instanceWritable.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    instanceWritable.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    instanceWritable.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    instanceWritable.buffer = m_instances.buffer;
    instanceWritable.size = VK_WHOLE_SIZE;
    vkCmdPipelineBarrier(
        commandBuffer,
        VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
        0, 0, nullptr, 1, &instanceWritable, 0, nullptr);

    const InstancePushConstants constants{m_instanceCount};
    vkCmdBindPipeline(
        commandBuffer,
        VK_PIPELINE_BIND_POINT_COMPUTE,
        m_instancePipeline);
    vkCmdBindDescriptorSets(
        commandBuffer,
        VK_PIPELINE_BIND_POINT_COMPUTE,
        m_instancePipelineLayout,
        0, 1, &m_instanceDescriptorSet,
        0, nullptr);
    vkCmdPushConstants(
        commandBuffer,
        m_instancePipelineLayout,
        VK_SHADER_STAGE_COMPUTE_BIT,
        0, sizeof(constants), &constants);
    vkCmdDispatch(commandBuffer, (m_instanceCount + 63u) / 64u, 1, 1);

    VkBufferMemoryBarrier instanceBarrier{
        VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
    instanceBarrier.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    instanceBarrier.dstAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    instanceBarrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    instanceBarrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    instanceBarrier.buffer = m_instances.buffer;
    instanceBarrier.size = VK_WHOLE_SIZE;
    VkMemoryBarrier tlasWritable{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    tlasWritable.srcAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    tlasWritable.dstAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
    vkCmdPipelineBarrier(
        commandBuffer,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
            VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
        VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
        0, 1, &tlasWritable, 1, &instanceBarrier, 0, nullptr);

    VkAccelerationStructureGeometryKHR geometry{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_KHR};
    geometry.geometryType = VK_GEOMETRY_TYPE_INSTANCES_KHR;
    geometry.geometry.instances.sType =
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_GEOMETRY_INSTANCES_DATA_KHR;
    geometry.geometry.instances.arrayOfPointers = VK_FALSE;
    geometry.geometry.instances.data.deviceAddress =
        bufferAddress(m_instances.buffer);
    VkAccelerationStructureBuildGeometryInfoKHR buildInfo{
        VK_STRUCTURE_TYPE_ACCELERATION_STRUCTURE_BUILD_GEOMETRY_INFO_KHR};
    buildInfo.type = VK_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL_KHR;
    buildInfo.flags =
        VK_BUILD_ACCELERATION_STRUCTURE_PREFER_FAST_TRACE_BIT_KHR |
        VK_BUILD_ACCELERATION_STRUCTURE_ALLOW_UPDATE_BIT_KHR;
    buildInfo.mode = VK_BUILD_ACCELERATION_STRUCTURE_MODE_UPDATE_KHR;
    buildInfo.srcAccelerationStructure = m_tlas.handle;
    buildInfo.dstAccelerationStructure = m_tlas.handle;
    buildInfo.geometryCount = 1;
    buildInfo.pGeometries = &geometry;
    buildInfo.scratchData.deviceAddress =
        bufferAddress(m_tlasScratch.buffer);
    VkAccelerationStructureBuildRangeInfoKHR range{};
    range.primitiveCount = m_instanceCount;
    const VkAccelerationStructureBuildRangeInfoKHR* rangePointer = &range;
    m_dispatch.cmdBuild(commandBuffer, 1, &buildInfo, &rangePointer);

    VkMemoryBarrier accelerationBarrier{VK_STRUCTURE_TYPE_MEMORY_BARRIER};
    accelerationBarrier.srcAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_WRITE_BIT_KHR;
    accelerationBarrier.dstAccessMask =
        VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    vkCmdPipelineBarrier(
        commandBuffer,
        VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
        VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
        0, 1, &accelerationBarrier, 0, nullptr, 0, nullptr);

    VkImageMemoryBarrier outputReady{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
    outputReady.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    outputReady.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    outputReady.oldLayout = VK_IMAGE_LAYOUT_GENERAL;
    outputReady.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    outputReady.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    outputReady.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    outputReady.image = m_outputImage;
    outputReady.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    outputReady.subresourceRange.levelCount = 1;
    outputReady.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(
        commandBuffer,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
        0, 0, nullptr, 0, nullptr, 1, &outputReady);

    vkCmdBindPipeline(
        commandBuffer,
        VK_PIPELINE_BIND_POINT_RAY_TRACING_KHR,
        m_rayPipeline);
    vkCmdBindDescriptorSets(
        commandBuffer,
        VK_PIPELINE_BIND_POINT_RAY_TRACING_KHR,
        m_rayPipelineLayout,
        0, 1, &m_rayDescriptorSet,
        0, nullptr);
    vkCmdPushConstants(
        commandBuffer,
        m_rayPipelineLayout,
        VK_SHADER_STAGE_RAYGEN_BIT_KHR |
            VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR |
            VK_SHADER_STAGE_ANY_HIT_BIT_KHR,
        0, sizeof(m_camera), m_camera);
    vkCmdPushConstants(
        commandBuffer, m_rayPipelineLayout,
        VK_SHADER_STAGE_RAYGEN_BIT_KHR | VK_SHADER_STAGE_CLOSEST_HIT_BIT_KHR |
            VK_SHADER_STAGE_ANY_HIT_BIT_KHR,
        sizeof(m_camera), sizeof(m_shadowParameters), m_shadowParameters);
    m_dispatch.cmdTraceRays(
        commandBuffer,
        &m_raygenRegion,
        &m_missRegion,
        &m_hitRegion,
        &m_callableRegion,
        m_extent.width,
        m_extent.height,
        1);

    std::array<VkImageMemoryBarrier, 2> toTransfer{};
    toTransfer[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    toTransfer[0].srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    toTransfer[0].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    toTransfer[0].oldLayout = VK_IMAGE_LAYOUT_GENERAL;
    toTransfer[0].newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    toTransfer[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toTransfer[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toTransfer[0].image = m_outputImage;
    toTransfer[0].subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    toTransfer[0].subresourceRange.levelCount = 1;
    toTransfer[0].subresourceRange.layerCount = 1;
    toTransfer[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    toTransfer[1].dstAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    toTransfer[1].oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    toTransfer[1].newLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    toTransfer[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toTransfer[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    toTransfer[1].image = swapchainImage;
    toTransfer[1].subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    toTransfer[1].subresourceRange.levelCount = 1;
    toTransfer[1].subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(
        commandBuffer,
        VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR |
            VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr, 0, nullptr,
        static_cast<std::uint32_t>(toTransfer.size()), toTransfer.data());

    VkImageBlit blit{};
    blit.srcSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    blit.srcSubresource.layerCount = 1;
    blit.srcOffsets[1] = {
        static_cast<std::int32_t>(m_extent.width),
        static_cast<std::int32_t>(m_extent.height), 1};
    blit.dstSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    blit.dstSubresource.layerCount = 1;
    blit.dstOffsets[1] = blit.srcOffsets[1];
    vkCmdBlitImage(
        commandBuffer,
        m_outputImage,
        VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
        swapchainImage,
        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
        1,
        &blit,
        VK_FILTER_NEAREST);

    std::array<VkImageMemoryBarrier, 2> afterTransfer{};
    afterTransfer[0].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    afterTransfer[0].srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
    afterTransfer[0].dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    afterTransfer[0].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
    afterTransfer[0].newLayout = VK_IMAGE_LAYOUT_GENERAL;
    afterTransfer[0].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    afterTransfer[0].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    afterTransfer[0].image = m_outputImage;
    afterTransfer[0].subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    afterTransfer[0].subresourceRange.levelCount = 1;
    afterTransfer[0].subresourceRange.layerCount = 1;
    afterTransfer[1].sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    afterTransfer[1].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    afterTransfer[1].oldLayout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
    afterTransfer[1].newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
    afterTransfer[1].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    afterTransfer[1].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    afterTransfer[1].image = swapchainImage;
    afterTransfer[1].subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    afterTransfer[1].subresourceRange.levelCount = 1;
    afterTransfer[1].subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(
        commandBuffer,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR |
            VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
        0, 0, nullptr, 0, nullptr,
        static_cast<std::uint32_t>(afterTransfer.size()),
        afterTransfer.data());
}

void VulkanTetRayTracing::createBuffer(
    VkDeviceSize size,
    VkBufferUsageFlags usage,
    VkMemoryPropertyFlags requiredMemory,
    VkMemoryPropertyFlags preferredMemory,
    Buffer& destination)
{
    if (size == 0)
        throw std::runtime_error("Vulkan ray-tracing buffers cannot have zero size.");
    VkBufferCreateInfo bufferInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bufferInfo.size = size;
    bufferInfo.usage = usage;
    bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    checkVk(
        vkCreateBuffer(m_device, &bufferInfo, nullptr, &destination.buffer),
        "vkCreateBuffer(ray tracing)");

    VkMemoryRequirements requirements{};
    vkGetBufferMemoryRequirements(
        m_device, destination.buffer, &requirements);
    bool hostCoherent = false;
    const std::uint32_t memoryType = findMemoryType(
        requirements.memoryTypeBits,
        requiredMemory,
        preferredMemory,
        hostCoherent);
    VkMemoryAllocateFlagsInfo flagsInfo{
        VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_FLAGS_INFO};
    if ((usage & VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT) != 0)
        flagsInfo.flags = VK_MEMORY_ALLOCATE_DEVICE_ADDRESS_BIT;
    VkMemoryAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocateInfo.pNext = flagsInfo.flags != 0 ? &flagsInfo : nullptr;
    allocateInfo.allocationSize = requirements.size;
    allocateInfo.memoryTypeIndex = memoryType;
    checkVk(
        vkAllocateMemory(
            m_device, &allocateInfo, nullptr, &destination.memory),
        "vkAllocateMemory(ray tracing)");
    checkVk(
        vkBindBufferMemory(
            m_device, destination.buffer, destination.memory, 0),
        "vkBindBufferMemory(ray tracing)");
    destination.size = size;
    destination.hostCoherent = hostCoherent;
    if ((requiredMemory & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0)
    {
        checkVk(
            vkMapMemory(
                m_device, destination.memory, 0, VK_WHOLE_SIZE,
                0, &destination.mapped),
            "vkMapMemory(ray tracing)");
    }
}

void VulkanTetRayTracing::uploadDeviceBuffer(
    const void* data,
    VkDeviceSize size,
    VkBufferUsageFlags usage,
    Buffer& destination)
{
    if (!data || size == 0)
        throw std::runtime_error(
            "Device-local Vulkan upload requires non-empty source data.");
    createBuffer(
        size,
        usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        destination);
    Buffer staging;
    createBuffer(
        size,
        VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
        VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
        staging);
    std::memcpy(staging.mapped, data, static_cast<std::size_t>(size));
    flushMappedBuffer(staging, 0, size);
    beginCommands();
    VkBufferCopy copy{};
    copy.size = size;
    vkCmdCopyBuffer(
        m_commandBuffer, staging.buffer, destination.buffer, 1, &copy);
    VkBufferMemoryBarrier barrier{
        VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
    barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    barrier.dstAccessMask =
        VK_ACCESS_SHADER_READ_BIT |
        VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
    barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.buffer = destination.buffer;
    barrier.size = VK_WHOLE_SIZE;
    vkCmdPipelineBarrier(
        m_commandBuffer,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
            VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR |
            VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
        0, 0, nullptr, 1, &barrier, 0, nullptr);
    submitCommands();
    destroyBuffer(staging);
}

std::uint32_t VulkanTetRayTracing::findMemoryType(
    std::uint32_t typeBits,
    VkMemoryPropertyFlags required,
    VkMemoryPropertyFlags preferred,
    bool& hostCoherent) const
{
    auto find = [this, typeBits, required](
        VkMemoryPropertyFlags additional) -> std::optional<std::uint32_t>
    {
        for (std::uint32_t index = 0;
             index < m_memoryProperties.memoryTypeCount;
             ++index)
        {
            if ((typeBits & (1u << index)) == 0) continue;
            const VkMemoryPropertyFlags properties =
                m_memoryProperties.memoryTypes[index].propertyFlags;
            if ((properties & required) == required &&
                (properties & additional) == additional)
            {
                return index;
            }
        }
        return std::nullopt;
    };
    std::optional<std::uint32_t> result = find(preferred);
    if (!result) result = find(0);
    if (!result)
        throw std::runtime_error(
            "No Vulkan memory type satisfies the ray-tracing resource contract.");
    hostCoherent =
        (m_memoryProperties.memoryTypes[*result].propertyFlags &
         VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != 0;
    return *result;
}

VkDeviceAddress VulkanTetRayTracing::bufferAddress(VkBuffer buffer) const
{
    VkBufferDeviceAddressInfo addressInfo{
        VK_STRUCTURE_TYPE_BUFFER_DEVICE_ADDRESS_INFO};
    addressInfo.buffer = buffer;
    const VkDeviceAddress address =
        vkGetBufferDeviceAddress(m_device, &addressInfo);
    if (address == 0)
        throw std::runtime_error(
            "Vulkan returned a zero buffer device address.");
    return address;
}

void VulkanTetRayTracing::flushMappedBuffer(
    const Buffer& buffer,
    VkDeviceSize,
    VkDeviceSize)
{
    if (buffer.hostCoherent) return;
    VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
    range.memory = buffer.memory;
    range.offset = 0;
    range.size = VK_WHOLE_SIZE;
    checkVk(
        vkFlushMappedMemoryRanges(m_device, 1, &range),
        "vkFlushMappedMemoryRanges(ray tracing)");
}

void VulkanTetRayTracing::beginCommands()
{
    checkVk(
        vkResetCommandPool(m_device, m_commandPool, 0),
        "vkResetCommandPool(ray tracing)");
    VkCommandBufferBeginInfo beginInfo{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    checkVk(
        vkBeginCommandBuffer(m_commandBuffer, &beginInfo),
        "vkBeginCommandBuffer(ray tracing)");
}

void VulkanTetRayTracing::submitCommands()
{
    checkVk(
        vkEndCommandBuffer(m_commandBuffer),
        "vkEndCommandBuffer(ray tracing)");
    checkVk(vkResetFences(m_device, 1, &m_fence), "vkResetFences(ray tracing)");
    VkSubmitInfo submitInfo{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submitInfo.commandBufferCount = 1;
    submitInfo.pCommandBuffers = &m_commandBuffer;
    checkVk(
        vkQueueSubmit(m_graphicsQueue, 1, &submitInfo, m_fence),
        "vkQueueSubmit(ray tracing)");
    checkVk(
        vkWaitForFences(
            m_device, 1, &m_fence, VK_TRUE,
            std::numeric_limits<std::uint64_t>::max()),
        "vkWaitForFences(ray tracing)");
}

void VulkanTetRayTracing::destroySwapchainResources() noexcept
{
    if (m_device == VK_NULL_HANDLE) return;
    if (m_outputView != VK_NULL_HANDLE)
        vkDestroyImageView(m_device, m_outputView, nullptr);
    if (m_outputImage != VK_NULL_HANDLE)
        vkDestroyImage(m_device, m_outputImage, nullptr);
    if (m_outputMemory != VK_NULL_HANDLE)
        vkFreeMemory(m_device, m_outputMemory, nullptr);
    m_outputView = VK_NULL_HANDLE;
    m_outputImage = VK_NULL_HANDLE;
    m_outputMemory = VK_NULL_HANDLE;
    m_extent = {};
}

void VulkanTetRayTracing::destroyBuffer(Buffer& buffer) noexcept
{
    if (m_device == VK_NULL_HANDLE)
    {
        buffer = {};
        return;
    }
    if (buffer.mapped)
        vkUnmapMemory(m_device, buffer.memory);
    if (buffer.buffer != VK_NULL_HANDLE)
        vkDestroyBuffer(m_device, buffer.buffer, nullptr);
    if (buffer.memory != VK_NULL_HANDLE)
        vkFreeMemory(m_device, buffer.memory, nullptr);
    buffer = {};
}

void VulkanTetRayTracing::destroyAccelerationStructure(
    AccelerationStructure& accelerationStructure) noexcept
{
    if (m_device != VK_NULL_HANDLE &&
        accelerationStructure.handle != VK_NULL_HANDLE &&
        m_dispatch.destroyAccelerationStructure)
    {
        m_dispatch.destroyAccelerationStructure(
            m_device, accelerationStructure.handle, nullptr);
    }
    accelerationStructure.handle = VK_NULL_HANDLE;
    accelerationStructure.address = 0;
    destroyBuffer(accelerationStructure.storage);
}

void VulkanTetRayTracing::destroyTexture(TextureResource& texture) noexcept
{
    if (m_device != VK_NULL_HANDLE)
    {
        if (texture.sampler != VK_NULL_HANDLE)
            vkDestroySampler(m_device, texture.sampler, nullptr);
        if (texture.view != VK_NULL_HANDLE)
            vkDestroyImageView(m_device, texture.view, nullptr);
        if (texture.image != VK_NULL_HANDLE)
            vkDestroyImage(m_device, texture.image, nullptr);
        if (texture.memory != VK_NULL_HANDLE)
            vkFreeMemory(m_device, texture.memory, nullptr);
    }
    texture = {};
}

void VulkanTetRayTracing::destroy() noexcept
{
    destroySwapchainResources();
    if (m_device != VK_NULL_HANDLE)
    {
        if (m_rayPipeline != VK_NULL_HANDLE)
            vkDestroyPipeline(m_device, m_rayPipeline, nullptr);
        if (m_rayPipelineLayout != VK_NULL_HANDLE)
            vkDestroyPipelineLayout(m_device, m_rayPipelineLayout, nullptr);
        if (m_rayDescriptorPool != VK_NULL_HANDLE)
            vkDestroyDescriptorPool(m_device, m_rayDescriptorPool, nullptr);
        if (m_rayDescriptorSetLayout != VK_NULL_HANDLE)
            vkDestroyDescriptorSetLayout(
                m_device, m_rayDescriptorSetLayout, nullptr);
        if (m_instancePipeline != VK_NULL_HANDLE)
            vkDestroyPipeline(m_device, m_instancePipeline, nullptr);
        if (m_instancePipelineLayout != VK_NULL_HANDLE)
            vkDestroyPipelineLayout(
                m_device, m_instancePipelineLayout, nullptr);
        if (m_instanceDescriptorPool != VK_NULL_HANDLE)
            vkDestroyDescriptorPool(
                m_device, m_instanceDescriptorPool, nullptr);
        if (m_instanceDescriptorSetLayout != VK_NULL_HANDLE)
            vkDestroyDescriptorSetLayout(
                m_device, m_instanceDescriptorSetLayout, nullptr);
    }
    m_rayPipeline = VK_NULL_HANDLE;
    m_rayPipelineLayout = VK_NULL_HANDLE;
    m_rayDescriptorPool = VK_NULL_HANDLE;
    m_rayDescriptorSetLayout = VK_NULL_HANDLE;
    m_rayDescriptorSet = VK_NULL_HANDLE;
    m_instancePipeline = VK_NULL_HANDLE;
    m_instancePipelineLayout = VK_NULL_HANDLE;
    m_instanceDescriptorPool = VK_NULL_HANDLE;
    m_instanceDescriptorSetLayout = VK_NULL_HANDLE;
    m_instanceDescriptorSet = VK_NULL_HANDLE;

    for (TextureResource& texture : m_baseColorTextures)
        destroyTexture(texture);
    m_baseColorTextures.clear();

    destroyBuffer(m_shaderBindingTable);
    destroyAccelerationStructure(m_tlas);
    for (AccelerationStructure& blas : m_blases)
        destroyAccelerationStructure(blas);
    m_blases.clear();
    destroyBuffer(m_tlasScratch);
    destroyBuffer(m_blasScratch);
    destroyBuffer(m_instances);
    destroyBuffer(m_instanceSources);
    destroyBuffer(m_blasIndices);
    destroyBuffer(m_blasVertices);

    if (m_device != VK_NULL_HANDLE)
    {
        if (m_fence != VK_NULL_HANDLE)
            vkDestroyFence(m_device, m_fence, nullptr);
        if (m_commandPool != VK_NULL_HANDLE)
            vkDestroyCommandPool(m_device, m_commandPool, nullptr);
    }
    m_fence = VK_NULL_HANDLE;
    m_commandBuffer = VK_NULL_HANDLE;
    m_commandPool = VK_NULL_HANDLE;
    m_device = VK_NULL_HANDLE;
    m_physicalDevice = VK_NULL_HANDLE;
    m_graphicsQueue = VK_NULL_HANDLE;
    m_instanceCount = 0;
    m_summary.clear();
}
