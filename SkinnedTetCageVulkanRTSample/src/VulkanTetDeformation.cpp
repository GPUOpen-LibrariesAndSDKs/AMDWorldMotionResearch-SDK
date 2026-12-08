// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "VulkanTetDeformation.h"
#include "VulkanSampleDiagnostics.h"

#include "SceneLoader.h"

#include <windows.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace
{
struct alignas(16) GpuVec4
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;
};

struct alignas(16) GpuUVec4
{
    std::uint32_t x = 0;
    std::uint32_t y = 0;
    std::uint32_t z = 0;
    std::uint32_t w = 0;
};

struct alignas(16) GpuTet
{
    std::uint32_t vertex[4]{};
};

struct alignas(16) GpuInfluenceRange
{
    std::uint32_t offset = 0;
    std::uint32_t count = 0;
    std::uint32_t referenceBone = 0;
    std::uint32_t pad0 = 0;
};

struct alignas(16) GpuInfluenceItem
{
    std::uint32_t boneID = 0;
    float weight = 0.0f;
    std::uint32_t pad0 = 0;
    std::uint32_t pad1 = 0;
};

struct alignas(16) GpuBoneMatrix
{
    float elements[16]{};
};

struct alignas(16) GpuFragmentRange
{
    std::uint32_t firstVertex = 0;
    std::uint32_t vertexCount = 0;
    std::uint32_t firstIndex = 0;
    std::uint32_t indexCount = 0;
};

struct alignas(16) GpuFragmentShadingVertex
{
    GpuVec4 referenceNormal;
    GpuVec4 baseColor;
    // xy = clipped TEXCOORD_0. zw are reserved.
    GpuVec4 texcoord;
    GpuVec4 referenceTangent;
};

struct alignas(16) GpuFragmentMaterial
{
    GpuVec4 baseColorFactor;
    // xyz = emissiveFactor, w = metallicFactor.
    GpuVec4 emissiveAndMetallic;
    // x = roughnessFactor, y = alphaCutoff, z = AlphaMode enum,
    // w = doubleSided (zero or one).
    GpuVec4 surface;
    // x = color slot, y = linear normal slot; zero disables normal sampling.
    // Slot zero is white fallback for base color.
    GpuUVec4 textureSlots;
    // x = normalTexture.scale, applied to decoded tangent-space X/Y.
    GpuVec4 normalParameters;
};

struct alignas(8) GpuFragmentTriangleMaterial
{
    std::uint32_t materialIndex = 0;
    std::int32_t tangentFrameStatus = 0;
};

struct PushConstants
{
    std::uint32_t vertexCount = 0;
    std::uint32_t boneCount = 0;
    std::uint32_t skinningModel = 0;
    float minimumDqRealNorm = 0.0f;
};

struct KeyframePushConstants
{
    std::uint32_t vertexCount = 0;
    std::uint32_t currentFrame0 = 0;
    std::uint32_t currentFrame1 = 0;
    float currentAlpha = 0.0f;
    std::uint32_t previousFrame0 = 0;
    std::uint32_t previousFrame1 = 0;
    float previousAlpha = 0.0f;
    std::uint32_t pad0 = 0;
};

static_assert(sizeof(GpuVec4) == 16);
static_assert(sizeof(GpuUVec4) == 16);
static_assert(sizeof(GpuTet) == 16);
static_assert(sizeof(GpuInfluenceRange) == 16);
static_assert(sizeof(GpuInfluenceItem) == 16);
static_assert(sizeof(GpuBoneMatrix) == 64);
static_assert(sizeof(GpuFragmentRange) == 16);
static_assert(sizeof(GpuFragmentShadingVertex) == 64);
static_assert(sizeof(GpuFragmentMaterial) == 80);
static_assert(sizeof(GpuFragmentTriangleMaterial) == 8);
static_assert(offsetof(GpuFragmentShadingVertex, referenceTangent) == 48);
static_assert(offsetof(GpuFragmentMaterial, normalParameters) == 64);
static_assert(sizeof(PushConstants) == 16);
static_assert(sizeof(KeyframePushConstants) == 32);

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

GpuVec4 gpuPoint(const SampleMath::Vec3& point)
{
    return {point.x, point.y, point.z, 1.0f};
}

std::vector<GpuVec4> gpuPoints(
    const std::vector<SampleMath::Vec3>& points)
{
    std::vector<GpuVec4> result;
    result.reserve(points.size());
    for (const SampleMath::Vec3& point : points)
        result.push_back(gpuPoint(point));
    return result;
}

bool finiteVector(const SampleMath::Vec3& value)
{
    return std::isfinite(value.x) &&
        std::isfinite(value.y) &&
        std::isfinite(value.z);
}

float unitFactor(float value, const char* description)
{
    if (!std::isfinite(value))
        throw std::runtime_error(
            std::string(description) + " contains a non-finite value.");
    return std::clamp(value, 0.0f, 1.0f);
}

std::vector<SampleMath::Vec3> geometricReferenceNormals(
    const MicroMesh& mesh)
{
    std::vector<SampleMath::Vec3> result(mesh.vertices.size());
    for (const Triangle& triangle : mesh.triangles)
    {
        for (std::uint32_t index : triangle.i)
        {
            if (index >= mesh.vertices.size())
                throw std::runtime_error(
                    "Fragment triangle index is outside its local vertex range while building Vulkan shading attributes.");
        }
        const SampleMath::Vec3 weightedNormal = SampleMath::cross(
            mesh.vertices[triangle.i[1]] - mesh.vertices[triangle.i[0]],
            mesh.vertices[triangle.i[2]] - mesh.vertices[triangle.i[0]]);
        if (!finiteVector(weightedNormal))
            throw std::runtime_error(
                "Fragment geometry produced a non-finite Vulkan reference normal.");
        for (std::uint32_t index : triangle.i)
            result[index] = result[index] + weightedNormal;
    }

    for (SampleMath::Vec3& normal : result)
    {
        const float magnitude = SampleMath::length(normal);
        normal = std::isfinite(magnitude) && magnitude > 1.0e-20f
            ? normal / magnitude
            : SampleMath::Vec3{0.0f, 1.0f, 0.0f};
    }
    return result;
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
                "GetModuleFileNameW failed while locating the Vulkan compute shader.");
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
            "SkinnedTetCageVulkanRTSample" / "shaders" /
            filename
    };
    for (const std::filesystem::path& candidate : candidates)
    {
        if (std::filesystem::is_regular_file(candidate))
            return candidate;
    }

    std::ostringstream message;
    message << "Cannot find Vulkan compute shader " << filename
            << ". Checked:";
    for (const std::filesystem::path& candidate : candidates)
        message << "\n  " << candidate.string();
    message << "\nBuild the shader with the Vulkan SDK glslc target.";
    throw std::runtime_error(message.str());
}

std::vector<std::uint32_t> readSpirv(const std::filesystem::path& path)
{
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input)
        throw std::runtime_error("Cannot open Vulkan compute shader: " + path.string());
    const std::streamoff length = input.tellg();
    if (length <= 0 || (length % 4) != 0)
        throw std::runtime_error(
            "Vulkan compute shader is empty or not 32-bit aligned: " + path.string());
    input.seekg(0, std::ios::beg);
    std::vector<std::uint32_t> words(
        static_cast<std::size_t>(length) / sizeof(std::uint32_t));
    input.read(
        reinterpret_cast<char*>(words.data()),
        static_cast<std::streamsize>(length));
    if (!input || words.front() != 0x07230203u)
        throw std::runtime_error(
            "Vulkan compute shader is not valid SPIR-V: " + path.string());
    return words;
}

float pointDistance(const GpuVec4& gpu, const SampleMath::Vec3& cpu)
{
    const float dx = gpu.x - cpu.x;
    const float dy = gpu.y - cpu.y;
    const float dz = gpu.z - cpu.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
} // namespace

VulkanTetDeformation::~VulkanTetDeformation()
{
    destroy();
}

void VulkanTetDeformation::initialize(
    const Context& context,
    const TetCageScene& scene,
    const StartupProgressCallback& progress)
{
    if (context.physicalDevice == VK_NULL_HANDLE ||
        context.device == VK_NULL_HANDLE ||
        context.computeQueue == VK_NULL_HANDLE)
    {
        throw std::runtime_error(
            "VulkanTetDeformation requires a physical device, logical device, and compute queue.");
    }
    if (scene.restVertices.empty())
        throw std::runtime_error("The Vulkan deformation path requires cage vertices.");
    if (scene.tets.empty())
        throw std::runtime_error("The Vulkan deformation path requires tetrahedra.");

    m_physicalDevice = context.physicalDevice;
    m_device = context.device;
    m_computeQueue = context.computeQueue;
    m_computeQueueFamily = context.computeQueueFamily;
    m_graphicsQueueFamily = context.graphicsQueueFamily;
    vkGetPhysicalDeviceProperties(
        m_physicalDevice, &m_physicalDeviceProperties);
    vkGetPhysicalDeviceMemoryProperties(
        m_physicalDevice, &m_memoryProperties);

    try
    {
        reportStartupProgress(
            progress, 0.00f,
            "Creating Vulkan tet-deformation command resources");
        createCommandResources();
        reportStartupProgress(
            progress, 0.10f,
            "Flattening cage, influence, and fragment GPU records");
        createSceneBuffers(
            scene, mapStartupProgress(progress, 0.10f, 0.58f));

        if (m_usesGpuSkinning)
        {
            reportStartupProgress(
                progress, 0.62f,
                "Loading the Vulkan cage-skinning compute shader");
            createComputePipeline();
            createDescriptors();
        }
        else if (m_usesGpuKeyframes)
        {
            reportStartupProgress(
                progress, 0.62f,
                "Loading the Vulkan cage-keyframe interpolation shader");
            createKeyframePipeline();
            createKeyframeDescriptors();
        }

        float diagnosticCurrentTime = 0.0f;
        if (scene.hasSkeletalPlayback() &&
            scene.skinningAsset.durationSeconds() > 0.0f)
        {
            diagnosticCurrentTime =
                scene.skinningAsset.durationSeconds() * 0.37f;
        }
        else if (scene.cageAnimation.frames.size() > 1 &&
                 scene.cageAnimation.framesPerSecond > 0.0f)
        {
            diagnosticCurrentTime = 0.37f *
                static_cast<float>(scene.cageAnimation.frames.size() - 1) /
                scene.cageAnimation.framesPerSecond;
        }
        const float diagnosticPreviousTime = diagnosticCurrentTime * 0.41f;
        reportStartupProgress(
            progress, 0.78f,
            "Validating current and previous cage data through GPU readback");
        update(scene, diagnosticCurrentTime, diagnosticPreviousTime);
        validateGpuResults(
            scene, diagnosticCurrentTime, diagnosticPreviousTime);

        std::uint64_t deviceBytes = 0;
        for (const Buffer* buffer : {
                 &m_restVertices,
                 &m_tets,
                 &m_influenceRanges,
                 &m_influences,
                 &m_currentBones,
                 &m_previousBones,
                 &m_keyframeVertices,
                 &m_currentCage,
                 &m_previousCage,
                 &m_fragmentBindVertices,
                 &m_fragmentVertexTetIndices,
                 &m_fragmentIndices,
                 &m_fragmentRanges,
                 &m_fragmentShadingAttributes,
                 &m_fragmentTriangleMaterials,
                 &m_fragmentMaterials})
        {
            deviceBytes += static_cast<std::uint64_t>(buffer->size);
        }

        std::ostringstream text;
        const char* producer = m_usesGpuSkinning
            ? "GPU LBS/DQS"
            : (m_usesGpuKeyframes
                ? "GPU cage-keyframe interpolation"
                : "CPU-authored static pose upload");
        text << producer
             << " | cage " << m_vertexCount << " vertices, "
             << m_tetCount << " tets"
             << " | fragments " << m_fragmentVertexCount << " vertices, "
             << m_fragmentIndexCount << " indices"
             << " | materials " << m_fragmentMaterialCount
             << " | color/normal texture views " << m_textureRequests.size()
             << " | device-local " << deviceBytes << " bytes";
        m_summary = text.str();
        m_initialized = true;
        reportStartupProgress(
            progress, 1.00f,
            "Vulkan tet-deformation buffers and diagnostics ready");
    }
    catch (...)
    {
        destroy();
        throw;
    }
}

void VulkanTetDeformation::createCommandResources()
{
    VkCommandPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    poolInfo.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    poolInfo.queueFamilyIndex = m_computeQueueFamily;
    checkVk(
        vkCreateCommandPool(
            m_device, &poolInfo, nullptr, &m_commandPool),
        "vkCreateCommandPool(tet deformation)");

    VkCommandBufferAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    allocateInfo.commandPool = m_commandPool;
    allocateInfo.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    allocateInfo.commandBufferCount = 1;
    checkVk(
        vkAllocateCommandBuffers(
            m_device, &allocateInfo, &m_commandBuffer),
        "vkAllocateCommandBuffers(tet deformation)");

    VkFenceCreateInfo fenceInfo{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
    checkVk(
        vkCreateFence(m_device, &fenceInfo, nullptr, &m_computeFence),
        "vkCreateFence(tet deformation)");
}

void VulkanTetDeformation::createSceneBuffers(
    const TetCageScene& scene,
    const StartupProgressCallback& progress)
{
    m_vertexCount = checkedCount(scene.restVertices.size(), "Cage vertex count");
    m_tetCount = checkedCount(scene.tets.size(), "Tet count");
    m_boneCount = checkedCount(
        std::max<std::size_t>(1, scene.skinningAsset.boneCount()),
        "Bone count");
    m_usesGpuSkinning = scene.hasSkeletalPlayback();
    m_keyframeCount = checkedCount(
        scene.cageAnimation.frames.size(), "Cage keyframe count");
    m_usesGpuKeyframes = !m_usesGpuSkinning && m_keyframeCount != 0u;

    if (m_usesGpuSkinning &&
        scene.cageVertexInfluences.size() != scene.restVertices.size())
    {
        throw std::runtime_error(
            "Cage influence count does not match the Vulkan cage vertex count.");
    }

    const std::vector<GpuVec4> restVertices = gpuPoints(scene.restVertices);
    std::vector<GpuVec4> keyframeVertices;
    if (m_usesGpuKeyframes)
    {
        if (!scene.restVertices.empty() &&
            scene.cageAnimation.frames.size() >
                std::numeric_limits<std::size_t>::max() /
                    scene.restVertices.size())
        {
            throw std::runtime_error(
                "Cage keyframe vertex count overflows host address space.");
        }
        keyframeVertices.reserve(
            scene.cageAnimation.frames.size() * scene.restVertices.size());
        for (const std::vector<SampleMath::Vec3>& frame :
             scene.cageAnimation.frames)
        {
            if (frame.size() != scene.restVertices.size())
                throw std::runtime_error(
                    "Cage keyframe vertex count changed during Vulkan upload.");
            const std::vector<GpuVec4> gpuFrame = gpuPoints(frame);
            keyframeVertices.insert(
                keyframeVertices.end(), gpuFrame.begin(), gpuFrame.end());
        }
    }
    std::vector<GpuTet> tets;
    tets.reserve(scene.tets.size());
    for (const Tet& source : scene.tets)
    {
        GpuTet destination{};
        for (std::size_t corner = 0; corner < 4; ++corner)
        {
            if (source.v[corner] < 0 ||
                static_cast<std::size_t>(source.v[corner]) >=
                    scene.restVertices.size())
            {
                throw std::runtime_error(
                    "Tet index is outside the cage vertex buffer during Vulkan upload.");
            }
            destination.vertex[corner] =
                static_cast<std::uint32_t>(source.v[corner]);
        }
        tets.push_back(destination);
    }

    const bool useDqs = tet_cage_sample::usesDualQuaternion(scene.skinningModel);
    if (m_usesGpuSkinning && useDqs &&
        scene.cageVertexDqReferenceBones.size() !=
            scene.restVertices.size())
    {
        throw std::runtime_error(
            "DQS reference-bone count does not match the Vulkan cage vertex count.");
    }

    std::vector<GpuInfluenceRange> ranges(scene.restVertices.size());
    std::vector<GpuInfluenceItem> items;
    for (std::size_t vertex = 0; vertex < scene.restVertices.size(); ++vertex)
    {
        GpuInfluenceRange& range = ranges[vertex];
        range.offset = checkedCount(items.size(), "Influence offset");
        float dominantWeight = -1.0f;
        std::uint32_t dominantBone = 0;
        if (m_usesGpuSkinning)
        {
            for (const GltfSkinning::Influence& influence :
                 scene.cageVertexInfluences[vertex])
            {
                if (influence.weight <= 0.0f || influence.boneID < 0 ||
                    influence.boneID >= static_cast<int>(m_boneCount))
                {
                    continue;
                }
                GpuInfluenceItem item{};
                item.boneID = static_cast<std::uint32_t>(influence.boneID);
                item.weight = influence.weight;
                items.push_back(item);
                if (influence.weight > dominantWeight ||
                    (influence.weight == dominantWeight &&
                     item.boneID < dominantBone))
                {
                    dominantWeight = influence.weight;
                    dominantBone = item.boneID;
                }
            }
        }
        if (items.size() == range.offset)
        {
            GpuInfluenceItem fallback{};
            fallback.boneID = 0;
            fallback.weight = 1.0f;
            items.push_back(fallback);
        }
        range.count = checkedCount(
            items.size() - range.offset, "Influences per cage vertex");
        range.referenceBone = useDqs && m_usesGpuSkinning
            ? scene.cageVertexDqReferenceBones[vertex]
            : dominantBone;
        if (range.referenceBone >= m_boneCount)
            throw std::runtime_error(
                "Cage DQS reference bone is outside the Vulkan bone buffer.");
    }

    std::vector<GpuVec4> fragmentBindVertices;
    std::vector<std::uint32_t> fragmentTetIndices;
    std::vector<std::uint32_t> fragmentIndices;
    std::vector<GpuFragmentRange> fragmentRanges(scene.tets.size());
    std::vector<GpuFragmentShadingVertex> fragmentShadingAttributes;
    std::vector<GpuFragmentMaterial> fragmentMaterials;
    const std::vector<GltfSkinning::Material>& sourceMaterials =
        scene.materialAsset().materials();
    const std::vector<GltfSkinning::Texture>& sourceTextures =
        scene.materialAsset().textures();
    // Preserve material-table indices, but only referenced triangles consume
    // texture descriptors. Unused glTF materials cannot exhaust the table.
    std::vector<bool> usedMaterials(sourceMaterials.size(), false);
    for (const MicroMesh& mesh : scene.microMeshes)
        for (std::size_t triangle = 0; triangle < std::min(mesh.triangles.size(), mesh.triangleProvenance.size()); ++triangle)
        {
            const auto& provenance = mesh.triangleProvenance[triangle];
            if (provenance.sourceMaterialIndex >= 0 &&
                static_cast<std::size_t>(provenance.sourceMaterialIndex) < usedMaterials.size())
                usedMaterials[static_cast<std::size_t>(provenance.sourceMaterialIndex)] = true;
        }
    m_textureRequests.clear();
    fragmentMaterials.reserve(sourceMaterials.size() + 1u);
    for (std::size_t sourceIndex = 0; sourceIndex < sourceMaterials.size(); ++sourceIndex)
    {
        const GltfSkinning::Material& source = sourceMaterials[sourceIndex];
        GpuFragmentMaterial material{};
        material.baseColorFactor = {
            unitFactor(source.baseColorFactor.r, "glTF baseColorFactor"),
            unitFactor(source.baseColorFactor.g, "glTF baseColorFactor"),
            unitFactor(source.baseColorFactor.b, "glTF baseColorFactor"),
            unitFactor(source.baseColorFactor.a, "glTF baseColorFactor")};
        material.emissiveAndMetallic = {
            unitFactor(source.emissiveFactor.r, "glTF emissiveFactor"),
            unitFactor(source.emissiveFactor.g, "glTF emissiveFactor"),
            unitFactor(source.emissiveFactor.b, "glTF emissiveFactor"),
            unitFactor(source.metallicFactor, "glTF metallicFactor")};
        material.surface = {
            unitFactor(source.roughnessFactor, "glTF roughnessFactor"),
            unitFactor(source.alphaCutoff, "glTF alphaCutoff"),
            static_cast<float>(static_cast<std::uint32_t>(source.alphaMode)),
            source.doubleSided ? 1.0f : 0.0f};
        if (usedMaterials[sourceIndex] && source.baseColorTexture >= 0)
        {
            if (source.baseColorTexCoord != 0)
                throw std::runtime_error(
                    "The Vulkan base-color path supports baseColorTexture.texCoord 0 only.");
            if (static_cast<std::size_t>(source.baseColorTexture) >=
                sourceTextures.size())
            {
                throw std::runtime_error(
                    "A glTF baseColorTexture index is outside textures[].");
            }
            material.textureSlots.x = VulkanNormalMaps::textureSlot(
                m_textureRequests, source.baseColorTexture, sourceTextures.size(), false);
        }
        if (usedMaterials[sourceIndex] && source.normalTexture >= 0)
        {
            VulkanNormalMaps::validateMaterial(source);
            material.textureSlots.y = VulkanNormalMaps::textureSlot(
                m_textureRequests, source.normalTexture, sourceTextures.size(), true);
            material.normalParameters.x = source.normalScale;
        }
        fragmentMaterials.push_back(material);
    }

    // A clipped triangle without valid `fm` material provenance remains
    // visible and intentionally maps to a white, nonmetallic, fully rough,
    // opaque, double-sided fallback instead of silently selecting material 0.
    const std::uint32_t fallbackMaterialIndex = checkedCount(
        fragmentMaterials.size(), "Fallback fragment material index");
    GpuFragmentMaterial fallbackMaterial{};
    fallbackMaterial.baseColorFactor = {1.0f, 1.0f, 1.0f, 1.0f};
    fallbackMaterial.emissiveAndMetallic = {0.0f, 0.0f, 0.0f, 0.0f};
    fallbackMaterial.surface = {1.0f, 0.5f, 0.0f, 1.0f};
    fallbackMaterial.textureSlots = {};
    fragmentMaterials.push_back(fallbackMaterial);
    m_fragmentMaterialCount = checkedCount(
        fragmentMaterials.size(), "Fragment material count");

    std::vector<GpuFragmentTriangleMaterial> fragmentTriangleMaterials;
    for (std::size_t tetIndex = 0; tetIndex < scene.tets.size(); ++tetIndex)
    {
        const MicroMesh* mesh = tetIndex < scene.microMeshes.size()
            ? &scene.microMeshes[tetIndex] : nullptr;
        GpuFragmentRange& range = fragmentRanges[tetIndex];
        range.firstVertex = checkedCount(
            fragmentBindVertices.size(), "Fragment first vertex");
        range.firstIndex = checkedCount(
            fragmentIndices.size(), "Fragment first index");
        if (!mesh) continue;
        // Direct skinning and affine geometry share the original rest positions.
        const auto& skinningVertices = microMeshSkinningVertices(*mesh);

        range.vertexCount = checkedCount(
            mesh->vertices.size(), "Fragment vertex count");
        const std::vector<SampleMath::Vec3> geometricNormals =
            geometricReferenceNormals(*mesh);
        for (std::size_t vertex = 0; vertex < mesh->vertices.size(); ++vertex)
        {
            fragmentBindVertices.push_back(gpuPoint(skinningVertices[vertex]));
            fragmentTetIndices.push_back(
                static_cast<std::uint32_t>(tetIndex));

            // Use authored normals when skinning and affine geometry share a basis;
            // otherwise derive normals from the actual BLAS triangles.
            SampleMath::Vec3 normal = geometricNormals[vertex];
            if (mesh->normals.size() == mesh->vertices.size() &&
                finiteVector(mesh->normals[vertex]))
            {
                const float magnitude = SampleMath::length(mesh->normals[vertex]);
                if (std::isfinite(magnitude) && magnitude > 1.0e-20f)
                    normal = mesh->normals[vertex] / magnitude;
            }
            const SampleMath::Vec3 color =
                mesh->colors.size() == mesh->vertices.size()
                ? mesh->colors[vertex]
                : SampleMath::Vec3{1.0f, 1.0f, 1.0f};
            if (!finiteVector(color))
                throw std::runtime_error(
                    "Fragment COLOR_0 contains a non-finite Vulkan shading value.");
            const std::array<float, 2> texcoord =
                mesh->texcoords.size() == mesh->vertices.size()
                ? mesh->texcoords[vertex]
                : std::array<float, 2>{0.0f, 0.0f};
            if (!std::isfinite(texcoord[0]) || !std::isfinite(texcoord[1]))
                throw std::runtime_error(
                    "Fragment TEXCOORD_0 contains a non-finite Vulkan shading value.");
            const std::array<float, 4> tangent =
                mesh->tangents.size() == mesh->vertices.size()
                ? mesh->tangents[vertex] : std::array<float, 4>{};
            fragmentShadingAttributes.push_back({
                {normal.x, normal.y, normal.z, 0.0f},
                {color.x, color.y, color.z, 1.0f},
                {texcoord[0], texcoord[1], 0.0f, 0.0f},
                {tangent[0], tangent[1], tangent[2], tangent[3]}});
        }
        for (std::size_t triangleIndex = 0;
             triangleIndex < mesh->triangles.size();
             ++triangleIndex)
        {
            const Triangle& triangle = mesh->triangles[triangleIndex];
            for (std::uint32_t localIndex : triangle.i)
            {
                if (localIndex >= mesh->vertices.size())
                    throw std::runtime_error(
                        "Fragment triangle index is outside its local Vulkan vertex range.");
                fragmentIndices.push_back(range.firstVertex + localIndex);
            }
            std::uint32_t materialIndex = fallbackMaterialIndex;
            if (triangleIndex < mesh->triangleProvenance.size())
            {
                const int sourceMaterial =
                    mesh->triangleProvenance[triangleIndex].sourceMaterialIndex;
                if (sourceMaterial >= 0 &&
                    static_cast<std::size_t>(sourceMaterial) <
                        sourceMaterials.size())
                {
                    materialIndex = static_cast<std::uint32_t>(sourceMaterial);
                }
            }
            if (fragmentMaterials[materialIndex].textureSlots.x != 0u)
            {
                for (std::uint32_t localIndex : triangle.i)
                {
                    if (mesh->hasExplicitTexcoord.size() != mesh->vertices.size() ||
                        mesh->hasExplicitTexcoord[localIndex] == 0u)
                    {
                        throw std::runtime_error(
                            "A textured Vulkan fragment triangle is missing clipped TEXCOORD_0 data.");
                    }
                }
            }
            std::int32_t tangentFrameStatus = 0;
            if (fragmentMaterials[materialIndex].textureSlots.y != 0u)
            {
                try
                {
                    tangentFrameStatus = VulkanNormalMaps::qualifyTangentFrame(
                        *mesh, triangleIndex);
                }
                catch (const std::exception& error)
                {
                    throw std::runtime_error("Vulkan normal-map tet " +
                        std::to_string(tetIndex) + ", triangle " +
                        std::to_string(triangleIndex) + ": " + error.what());
                }
            }
            fragmentTriangleMaterials.push_back({materialIndex, tangentFrameStatus});
        }
        range.indexCount = checkedCount(
            fragmentIndices.size() - range.firstIndex,
            "Fragment index count");
    }
    m_fragmentVertexCount = checkedCount(
        fragmentBindVertices.size(), "Total fragment vertex count");
    m_fragmentIndexCount = checkedCount(
        fragmentIndices.size(), "Total fragment index count");
    if ((fragmentIndices.size() % 3u) != 0u ||
        fragmentTriangleMaterials.size() != fragmentIndices.size() / 3u)
        throw std::runtime_error(
            "Fragment triangle-material count does not match the Vulkan index stream.");

    constexpr VkBufferUsageFlags StaticSceneUsage =
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
        VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR;
    constexpr VkBufferUsageFlags AnimatedCageUsage =
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
        VK_BUFFER_USAGE_SHADER_DEVICE_ADDRESS_BIT |
        VK_BUFFER_USAGE_ACCELERATION_STRUCTURE_BUILD_INPUT_READ_ONLY_BIT_KHR |
        VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
        VK_BUFFER_USAGE_TRANSFER_DST_BIT;

    std::vector<Buffer> stagingBuffers;
    beginCommands();
    auto upload = [this, &stagingBuffers](
        const void* data,
        VkDeviceSize size,
        VkBufferUsageFlags usage,
        Buffer& destination)
    {
        const VkDeviceSize allocationSize = std::max<VkDeviceSize>(size, 16);
        createBuffer(
            allocationSize,
            usage | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
            destination);
        Buffer staging;
        createBuffer(
            allocationSize,
            VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            staging);
        std::memset(staging.mapped, 0, static_cast<std::size_t>(allocationSize));
        if (size != 0 && data)
            std::memcpy(staging.mapped, data, static_cast<std::size_t>(size));
        flushMappedBuffer(staging, 0, allocationSize);
        VkBufferCopy copy{};
        copy.size = allocationSize;
        vkCmdCopyBuffer(
            m_commandBuffer, staging.buffer, destination.buffer, 1, &copy);
        stagingBuffers.push_back(staging);
    };

    reportStartupProgress(progress, 0.10f, "Uploading cage topology and reference data");
    upload(
        restVertices.data(), byteSize(restVertices, "Rest cage"),
        StaticSceneUsage, m_restVertices);
    upload(tets.data(), byteSize(tets, "Tet topology"), StaticSceneUsage, m_tets);
    if (m_usesGpuKeyframes)
    {
        upload(
            keyframeVertices.data(),
            byteSize(keyframeVertices, "Cage keyframes"),
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
            m_keyframeVertices);
    }
    upload(
        ranges.data(), byteSize(ranges, "Influence ranges"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, m_influenceRanges);
    upload(
        items.data(), byteSize(items, "Influence items"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, m_influences);

    reportStartupProgress(progress, 0.45f, "Uploading flattened fragment metadata");
    upload(
        fragmentBindVertices.data(),
        byteSize(fragmentBindVertices, "Fragment bind vertices"),
        StaticSceneUsage, m_fragmentBindVertices);
    upload(
        fragmentTetIndices.data(),
        byteSize(fragmentTetIndices, "Fragment tet indices"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        m_fragmentVertexTetIndices);
    upload(
        fragmentIndices.data(),
        byteSize(fragmentIndices, "Fragment triangle indices"),
        StaticSceneUsage | VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
        m_fragmentIndices);
    upload(
        fragmentRanges.data(),
        byteSize(fragmentRanges, "Fragment ranges"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        m_fragmentRanges);
    upload(
        fragmentShadingAttributes.data(),
        byteSize(fragmentShadingAttributes, "Fragment shading attributes"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        m_fragmentShadingAttributes);
    upload(
        fragmentTriangleMaterials.data(),
        byteSize(fragmentTriangleMaterials, "Fragment triangle materials"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        m_fragmentTriangleMaterials);
    upload(
        fragmentMaterials.data(),
        byteSize(fragmentMaterials, "Fragment materials"),
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,
        m_fragmentMaterials);

    const VkDeviceSize vertexBytes =
        static_cast<VkDeviceSize>(m_vertexCount) * sizeof(GpuVec4);
    const VkDeviceSize boneBytes =
        static_cast<VkDeviceSize>(m_boneCount) * sizeof(GpuBoneMatrix);
    createBuffer(
        boneBytes,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_currentBones);
    createBuffer(
        boneBytes,
        VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_previousBones);
    createBuffer(
        vertexBytes, AnimatedCageUsage,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_currentCage);
    createBuffer(
        vertexBytes, AnimatedCageUsage,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT,
        m_previousCage);

    std::vector<VkBufferMemoryBarrier> barriers;
    for (const Buffer* buffer : {
             &m_restVertices,
             &m_tets,
             &m_influenceRanges,
             &m_influences,
             &m_fragmentBindVertices,
             &m_fragmentVertexTetIndices,
             &m_fragmentIndices,
             &m_fragmentRanges,
             &m_fragmentShadingAttributes,
             &m_fragmentTriangleMaterials,
             &m_fragmentMaterials})
    {
        VkBufferMemoryBarrier barrier{
            VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask =
            VK_ACCESS_SHADER_READ_BIT |
            VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.buffer = buffer->buffer;
        barrier.size = VK_WHOLE_SIZE;
        barriers.push_back(barrier);
    }
    if (m_usesGpuKeyframes)
    {
        VkBufferMemoryBarrier barrier{
            VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
        barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
        barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.buffer = m_keyframeVertices.buffer;
        barrier.size = VK_WHOLE_SIZE;
        barriers.push_back(barrier);
    }
    vkCmdPipelineBarrier(
        m_commandBuffer,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
            VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR |
            VK_PIPELINE_STAGE_RAY_TRACING_SHADER_BIT_KHR,
        0, 0, nullptr,
        static_cast<std::uint32_t>(barriers.size()), barriers.data(),
        0, nullptr);
    submitCommands(true);
    for (Buffer& buffer : stagingBuffers)
        destroyBuffer(buffer);

    if (m_usesGpuSkinning)
    {
        createBuffer(
            boneBytes * 2,
            VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            m_boneUpload);
    }
    else if (!m_usesGpuKeyframes)
    {
        createBuffer(
            vertexBytes * 2,
            VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
            VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
            m_cpuCageUpload);
    }
    createBuffer(
        vertexBytes * 2,
        VK_BUFFER_USAGE_TRANSFER_DST_BIT,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
        VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
        m_readback);
    reportStartupProgress(progress, 1.00f, "Device-local Vulkan scene buffers uploaded");
}

void VulkanTetDeformation::createComputePipeline()
{
    constexpr std::uint32_t BindingCount = 7;
    std::array<VkDescriptorSetLayoutBinding, BindingCount> bindings{};
    for (std::uint32_t index = 0; index < BindingCount; ++index)
    {
        bindings[index].binding = index;
        bindings[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[index].descriptorCount = 1;
        bindings[index].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo descriptorLayoutInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    descriptorLayoutInfo.bindingCount = BindingCount;
    descriptorLayoutInfo.pBindings = bindings.data();
    checkVk(
        vkCreateDescriptorSetLayout(
            m_device, &descriptorLayoutInfo, nullptr,
            &m_descriptorSetLayout),
        "vkCreateDescriptorSetLayout(tet deformation)");

    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    pushRange.size = sizeof(PushConstants);
    VkPipelineLayoutCreateInfo pipelineLayoutInfo{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayoutInfo.setLayoutCount = 1;
    pipelineLayoutInfo.pSetLayouts = &m_descriptorSetLayout;
    pipelineLayoutInfo.pushConstantRangeCount = 1;
    pipelineLayoutInfo.pPushConstantRanges = &pushRange;
    checkVk(
        vkCreatePipelineLayout(
            m_device, &pipelineLayoutInfo, nullptr, &m_pipelineLayout),
        "vkCreatePipelineLayout(tet deformation)");

    const std::filesystem::path shaderPath = locateShader("TetCageSkin.comp.spv");
    const std::vector<std::uint32_t> shaderCode = readSpirv(shaderPath);
    VkShaderModuleCreateInfo shaderInfo{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shaderInfo.codeSize = shaderCode.size() * sizeof(std::uint32_t);
    shaderInfo.pCode = shaderCode.data();
    VkShaderModule shaderModule = VK_NULL_HANDLE;
    checkVk(
        vkCreateShaderModule(
            m_device, &shaderInfo, nullptr, &shaderModule),
        "vkCreateShaderModule(TetCageSkin.comp)");

    VkPipelineShaderStageCreateInfo stageInfo{
        VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    stageInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stageInfo.module = shaderModule;
    stageInfo.pName = "main";
    VkComputePipelineCreateInfo pipelineInfo{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipelineInfo.stage = stageInfo;
    pipelineInfo.layout = m_pipelineLayout;
    const VkResult result = vkCreateComputePipelines(
        m_device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr, &m_pipeline);
    vkDestroyShaderModule(m_device, shaderModule, nullptr);
    checkVk(result, "vkCreateComputePipelines(tet deformation)");
}

void VulkanTetDeformation::createDescriptors()
{
    VkDescriptorPoolSize poolSize{};
    poolSize.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    poolSize.descriptorCount = 7;
    VkDescriptorPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = 1;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    checkVk(
        vkCreateDescriptorPool(
            m_device, &poolInfo, nullptr, &m_descriptorPool),
        "vkCreateDescriptorPool(tet deformation)");

    VkDescriptorSetAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocateInfo.descriptorPool = m_descriptorPool;
    allocateInfo.descriptorSetCount = 1;
    allocateInfo.pSetLayouts = &m_descriptorSetLayout;
    checkVk(
        vkAllocateDescriptorSets(
            m_device, &allocateInfo, &m_descriptorSet),
        "vkAllocateDescriptorSets(tet deformation)");

    const std::array<const Buffer*, 7> buffers = {
        &m_restVertices,
        &m_influenceRanges,
        &m_influences,
        &m_currentBones,
        &m_previousBones,
        &m_currentCage,
        &m_previousCage
    };
    std::array<VkDescriptorBufferInfo, 7> bufferInfos{};
    std::array<VkWriteDescriptorSet, 7> writes{};
    for (std::uint32_t index = 0; index < buffers.size(); ++index)
    {
        bufferInfos[index].buffer = buffers[index]->buffer;
        bufferInfos[index].range = buffers[index]->size;
        writes[index].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[index].dstSet = m_descriptorSet;
        writes[index].dstBinding = index;
        writes[index].descriptorCount = 1;
        writes[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[index].pBufferInfo = &bufferInfos[index];
    }
    vkUpdateDescriptorSets(
        m_device,
        static_cast<std::uint32_t>(writes.size()), writes.data(),
        0, nullptr);
}

void VulkanTetDeformation::createKeyframePipeline()
{
    std::array<VkDescriptorSetLayoutBinding, 3> bindings{};
    for (std::uint32_t index = 0; index < bindings.size(); ++index)
    {
        bindings[index].binding = index;
        bindings[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[index].descriptorCount = 1;
        bindings[index].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo descriptorLayoutInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    descriptorLayoutInfo.bindingCount =
        static_cast<std::uint32_t>(bindings.size());
    descriptorLayoutInfo.pBindings = bindings.data();
    checkVk(
        vkCreateDescriptorSetLayout(
            m_device, &descriptorLayoutInfo, nullptr,
            &m_keyframeDescriptorSetLayout),
        "vkCreateDescriptorSetLayout(keyframe interpolation)");

    VkPushConstantRange pushRange{};
    pushRange.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    pushRange.size = sizeof(KeyframePushConstants);
    VkPipelineLayoutCreateInfo pipelineLayoutInfo{
        VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    pipelineLayoutInfo.setLayoutCount = 1;
    pipelineLayoutInfo.pSetLayouts = &m_keyframeDescriptorSetLayout;
    pipelineLayoutInfo.pushConstantRangeCount = 1;
    pipelineLayoutInfo.pPushConstantRanges = &pushRange;
    checkVk(
        vkCreatePipelineLayout(
            m_device, &pipelineLayoutInfo, nullptr,
            &m_keyframePipelineLayout),
        "vkCreatePipelineLayout(keyframe interpolation)");

    const std::vector<std::uint32_t> shaderCode = readSpirv(
        locateShader("TetCageKeyframes.comp.spv"));
    VkShaderModuleCreateInfo shaderInfo{
        VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    shaderInfo.codeSize = shaderCode.size() * sizeof(std::uint32_t);
    shaderInfo.pCode = shaderCode.data();
    VkShaderModule shaderModule = VK_NULL_HANDLE;
    checkVk(
        vkCreateShaderModule(
            m_device, &shaderInfo, nullptr, &shaderModule),
        "vkCreateShaderModule(TetCageKeyframes.comp)");
    VkPipelineShaderStageCreateInfo stageInfo{
        VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO};
    stageInfo.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stageInfo.module = shaderModule;
    stageInfo.pName = "main";
    VkComputePipelineCreateInfo pipelineInfo{
        VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO};
    pipelineInfo.stage = stageInfo;
    pipelineInfo.layout = m_keyframePipelineLayout;
    const VkResult result = vkCreateComputePipelines(
        m_device, VK_NULL_HANDLE, 1, &pipelineInfo, nullptr,
        &m_keyframePipeline);
    vkDestroyShaderModule(m_device, shaderModule, nullptr);
    checkVk(result, "vkCreateComputePipelines(keyframe interpolation)");
}

void VulkanTetDeformation::createKeyframeDescriptors()
{
    VkDescriptorPoolSize poolSize{};
    poolSize.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    poolSize.descriptorCount = 3;
    VkDescriptorPoolCreateInfo poolInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    poolInfo.maxSets = 1;
    poolInfo.poolSizeCount = 1;
    poolInfo.pPoolSizes = &poolSize;
    checkVk(
        vkCreateDescriptorPool(
            m_device, &poolInfo, nullptr, &m_keyframeDescriptorPool),
        "vkCreateDescriptorPool(keyframe interpolation)");
    VkDescriptorSetAllocateInfo allocateInfo{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    allocateInfo.descriptorPool = m_keyframeDescriptorPool;
    allocateInfo.descriptorSetCount = 1;
    allocateInfo.pSetLayouts = &m_keyframeDescriptorSetLayout;
    checkVk(
        vkAllocateDescriptorSets(
            m_device, &allocateInfo, &m_keyframeDescriptorSet),
        "vkAllocateDescriptorSets(keyframe interpolation)");

    const std::array<const Buffer*, 3> buffers = {
        &m_keyframeVertices, &m_currentCage, &m_previousCage};
    std::array<VkDescriptorBufferInfo, 3> infos{};
    std::array<VkWriteDescriptorSet, 3> writes{};
    for (std::uint32_t index = 0; index < buffers.size(); ++index)
    {
        infos[index].buffer = buffers[index]->buffer;
        infos[index].range = buffers[index]->size;
        writes[index].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[index].dstSet = m_keyframeDescriptorSet;
        writes[index].dstBinding = index;
        writes[index].descriptorCount = 1;
        writes[index].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[index].pBufferInfo = &infos[index];
    }
    vkUpdateDescriptorSets(
        m_device,
        static_cast<std::uint32_t>(writes.size()), writes.data(),
        0, nullptr);
}

void VulkanTetDeformation::update(
    const TetCageScene& scene,
    float currentTimeSeconds,
    float previousPresentedTimeSeconds,
    VkSemaphore signalSemaphore)
{
    if (m_device == VK_NULL_HANDLE || m_vertexCount == 0)
        throw std::runtime_error(
            "Vulkan tet deformation was not initialized.");
    if (scene.restVertices.size() != m_vertexCount)
        throw std::runtime_error(
            "The runtime cage vertex count changed after Vulkan upload.");

    waitForFence();
    beginCommands();
    const VkDeviceSize vertexBytes =
        static_cast<VkDeviceSize>(m_vertexCount) * sizeof(GpuVec4);

    if (m_usesGpuSkinning)
    {
        const auto currentCpuBones =
            scene.skinningAsset.sampleBoneMatrices(currentTimeSeconds);
        const auto previousCpuBones =
            scene.skinningAsset.sampleBoneMatrices(previousPresentedTimeSeconds);
        std::vector<GpuBoneMatrix> currentBones(m_boneCount);
        std::vector<GpuBoneMatrix> previousBones(m_boneCount);
        auto convert = [this](
            const std::vector<GltfSkinning::SkinningAsset::Mat4>& source,
            std::vector<GpuBoneMatrix>& destination)
        {
            for (std::uint32_t bone = 0; bone < m_boneCount; ++bone)
            {
                GltfSkinning::SkinningAsset::Mat4 matrix{};
                if (bone < source.size())
                    matrix = source[bone];
                else
                    matrix.m[0] = matrix.m[5] =
                        matrix.m[10] = matrix.m[15] = 1.0f;
                std::copy(
                    std::begin(matrix.m), std::end(matrix.m),
                    destination[bone].elements);
            }
        };
        convert(currentCpuBones, currentBones);
        convert(previousCpuBones, previousBones);

        const VkDeviceSize boneBytes =
            static_cast<VkDeviceSize>(m_boneCount) * sizeof(GpuBoneMatrix);
        std::memcpy(
            m_boneUpload.mapped,
            currentBones.data(), static_cast<std::size_t>(boneBytes));
        std::memcpy(
            static_cast<std::byte*>(m_boneUpload.mapped) + boneBytes,
            previousBones.data(), static_cast<std::size_t>(boneBytes));
        flushMappedBuffer(m_boneUpload, 0, boneBytes * 2);

        VkBufferCopy currentCopy{};
        currentCopy.size = boneBytes;
        vkCmdCopyBuffer(
            m_commandBuffer,
            m_boneUpload.buffer, m_currentBones.buffer,
            1, &currentCopy);
        VkBufferCopy previousCopy{};
        previousCopy.srcOffset = boneBytes;
        previousCopy.size = boneBytes;
        vkCmdCopyBuffer(
            m_commandBuffer,
            m_boneUpload.buffer, m_previousBones.buffer,
            1, &previousCopy);

        std::array<VkBufferMemoryBarrier, 2> boneBarriers{};
        const std::array<VkBuffer, 2> boneBuffers = {
            m_currentBones.buffer, m_previousBones.buffer};
        for (std::size_t index = 0; index < boneBarriers.size(); ++index)
        {
            boneBarriers[index].sType =
                VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
            boneBarriers[index].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            boneBarriers[index].dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
            boneBarriers[index].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            boneBarriers[index].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            boneBarriers[index].buffer = boneBuffers[index];
            boneBarriers[index].size = VK_WHOLE_SIZE;
        }
        vkCmdPipelineBarrier(
            m_commandBuffer,
            VK_PIPELINE_STAGE_TRANSFER_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            0, 0, nullptr,
            static_cast<std::uint32_t>(boneBarriers.size()),
            boneBarriers.data(),
            0, nullptr);

        const PushConstants constants{
            m_vertexCount,
            m_boneCount,
            static_cast<std::uint32_t>(scene.skinningModel),
            tet_cage_sample::usesDualQuaternion(scene.skinningModel)
                ? scene.minimumDqRealNorm : 0.0f
        };
        vkCmdBindPipeline(
            m_commandBuffer,
            VK_PIPELINE_BIND_POINT_COMPUTE,
            m_pipeline);
        vkCmdBindDescriptorSets(
            m_commandBuffer,
            VK_PIPELINE_BIND_POINT_COMPUTE,
            m_pipelineLayout,
            0, 1, &m_descriptorSet,
            0, nullptr);
        vkCmdPushConstants(
            m_commandBuffer,
            m_pipelineLayout,
            VK_SHADER_STAGE_COMPUTE_BIT,
            0, sizeof(constants), &constants);
        vkCmdDispatch(m_commandBuffer, (m_vertexCount + 63u) / 64u, 1, 1);

        std::array<VkBufferMemoryBarrier, 2> outputBarriers{};
        const std::array<VkBuffer, 2> outputBuffers = {
            m_currentCage.buffer, m_previousCage.buffer};
        for (std::size_t index = 0; index < outputBarriers.size(); ++index)
        {
            outputBarriers[index].sType =
                VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
            outputBarriers[index].srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
            outputBarriers[index].dstAccessMask =
                VK_ACCESS_TRANSFER_READ_BIT |
                VK_ACCESS_SHADER_READ_BIT |
                VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
            outputBarriers[index].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            outputBarriers[index].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            outputBarriers[index].buffer = outputBuffers[index];
            outputBarriers[index].size = VK_WHOLE_SIZE;
        }
        vkCmdPipelineBarrier(
            m_commandBuffer,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            VK_PIPELINE_STAGE_TRANSFER_BIT |
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            0, 0, nullptr,
            static_cast<std::uint32_t>(outputBarriers.size()),
            outputBarriers.data(),
            0, nullptr);
    }
    else if (m_usesGpuKeyframes)
    {
        if (scene.cageAnimation.frames.size() != m_keyframeCount ||
            !(scene.cageAnimation.framesPerSecond > 0.0f))
        {
            throw std::runtime_error(
                "The Vulkan cage-keyframe stream changed after startup.");
        }
        auto pose = [this, &scene](float timeSeconds)
        {
            struct Pose
            {
                std::uint32_t frame0;
                std::uint32_t frame1;
                float alpha;
            };
            const double framePosition = static_cast<double>(timeSeconds) *
                static_cast<double>(scene.cageAnimation.framesPerSecond);
            const double base = std::floor(framePosition);
            const double count = static_cast<double>(m_keyframeCount);
            double wrapped = std::fmod(base, count);
            if (wrapped < 0.0) wrapped += count;
            const std::uint32_t frame0 =
                static_cast<std::uint32_t>(wrapped);
            return Pose{
                frame0,
                (frame0 + 1u) % m_keyframeCount,
                static_cast<float>(framePosition - base)};
        };
        const auto currentPose = pose(currentTimeSeconds);
        const auto previousPose = pose(previousPresentedTimeSeconds);
        const KeyframePushConstants constants{
            m_vertexCount,
            currentPose.frame0,
            currentPose.frame1,
            currentPose.alpha,
            previousPose.frame0,
            previousPose.frame1,
            previousPose.alpha,
            0u};
        vkCmdBindPipeline(
            m_commandBuffer,
            VK_PIPELINE_BIND_POINT_COMPUTE,
            m_keyframePipeline);
        vkCmdBindDescriptorSets(
            m_commandBuffer,
            VK_PIPELINE_BIND_POINT_COMPUTE,
            m_keyframePipelineLayout,
            0, 1, &m_keyframeDescriptorSet,
            0, nullptr);
        vkCmdPushConstants(
            m_commandBuffer,
            m_keyframePipelineLayout,
            VK_SHADER_STAGE_COMPUTE_BIT,
            0, sizeof(constants), &constants);
        vkCmdDispatch(m_commandBuffer, (m_vertexCount + 63u) / 64u, 1, 1);

        std::array<VkBufferMemoryBarrier, 2> outputBarriers{};
        const std::array<VkBuffer, 2> outputBuffers = {
            m_currentCage.buffer, m_previousCage.buffer};
        for (std::size_t index = 0; index < outputBarriers.size(); ++index)
        {
            outputBarriers[index].sType =
                VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
            outputBarriers[index].srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
            outputBarriers[index].dstAccessMask =
                VK_ACCESS_TRANSFER_READ_BIT |
                VK_ACCESS_SHADER_READ_BIT |
                VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
            outputBarriers[index].srcQueueFamilyIndex =
                VK_QUEUE_FAMILY_IGNORED;
            outputBarriers[index].dstQueueFamilyIndex =
                VK_QUEUE_FAMILY_IGNORED;
            outputBarriers[index].buffer = outputBuffers[index];
            outputBarriers[index].size = VK_WHOLE_SIZE;
        }
        vkCmdPipelineBarrier(
            m_commandBuffer,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            VK_PIPELINE_STAGE_TRANSFER_BIT |
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            0, 0, nullptr,
            static_cast<std::uint32_t>(outputBarriers.size()),
            outputBarriers.data(),
            0, nullptr);
    }
    else
    {
        const std::vector<GpuVec4> current = gpuPoints(
            sampleCageVertices(scene, currentTimeSeconds));
        const std::vector<GpuVec4> previous = gpuPoints(
            sampleCageVertices(scene, previousPresentedTimeSeconds));
        std::memcpy(
            m_cpuCageUpload.mapped,
            current.data(), static_cast<std::size_t>(vertexBytes));
        std::memcpy(
            static_cast<std::byte*>(m_cpuCageUpload.mapped) + vertexBytes,
            previous.data(), static_cast<std::size_t>(vertexBytes));
        flushMappedBuffer(m_cpuCageUpload, 0, vertexBytes * 2);

        VkBufferCopy currentCopy{};
        currentCopy.size = vertexBytes;
        vkCmdCopyBuffer(
            m_commandBuffer,
            m_cpuCageUpload.buffer, m_currentCage.buffer,
            1, &currentCopy);
        VkBufferCopy previousCopy{};
        previousCopy.srcOffset = vertexBytes;
        previousCopy.size = vertexBytes;
        vkCmdCopyBuffer(
            m_commandBuffer,
            m_cpuCageUpload.buffer, m_previousCage.buffer,
            1, &previousCopy);

        std::array<VkBufferMemoryBarrier, 2> outputBarriers{};
        const std::array<VkBuffer, 2> outputBuffers = {
            m_currentCage.buffer, m_previousCage.buffer};
        for (std::size_t index = 0; index < outputBarriers.size(); ++index)
        {
            outputBarriers[index].sType =
                VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
            outputBarriers[index].srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
            outputBarriers[index].dstAccessMask =
                VK_ACCESS_TRANSFER_READ_BIT |
                VK_ACCESS_SHADER_READ_BIT |
                VK_ACCESS_ACCELERATION_STRUCTURE_READ_BIT_KHR;
            outputBarriers[index].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            outputBarriers[index].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            outputBarriers[index].buffer = outputBuffers[index];
            outputBarriers[index].size = VK_WHOLE_SIZE;
        }
        vkCmdPipelineBarrier(
            m_commandBuffer,
            VK_PIPELINE_STAGE_TRANSFER_BIT,
            VK_PIPELINE_STAGE_TRANSFER_BIT |
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
                VK_PIPELINE_STAGE_ACCELERATION_STRUCTURE_BUILD_BIT_KHR,
            0, 0, nullptr,
            static_cast<std::uint32_t>(outputBarriers.size()),
            outputBarriers.data(),
            0, nullptr);
    }
    submitCommands(false, signalSemaphore);
}

void VulkanTetDeformation::validateGpuResults(
    const TetCageScene& scene,
    float currentTimeSeconds,
    float previousTimeSeconds)
{
    waitForFence();
    beginCommands();
    const VkDeviceSize vertexBytes =
        static_cast<VkDeviceSize>(m_vertexCount) * sizeof(GpuVec4);
    std::array<VkBufferMemoryBarrier, 2> sourceBarriers{};
    const std::array<VkBuffer, 2> sourceBuffers = {
        m_currentCage.buffer, m_previousCage.buffer};
    for (std::size_t index = 0; index < sourceBarriers.size(); ++index)
    {
        sourceBarriers[index].sType =
            VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER;
        sourceBarriers[index].srcAccessMask =
            VK_ACCESS_SHADER_WRITE_BIT | VK_ACCESS_TRANSFER_WRITE_BIT;
        sourceBarriers[index].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
        sourceBarriers[index].srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        sourceBarriers[index].dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        sourceBarriers[index].buffer = sourceBuffers[index];
        sourceBarriers[index].size = VK_WHOLE_SIZE;
    }
    vkCmdPipelineBarrier(
        m_commandBuffer,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT |
            VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        0, 0, nullptr,
        static_cast<std::uint32_t>(sourceBarriers.size()),
        sourceBarriers.data(),
        0, nullptr);
    VkBufferCopy currentCopy{};
    currentCopy.size = vertexBytes;
    vkCmdCopyBuffer(
        m_commandBuffer,
        m_currentCage.buffer, m_readback.buffer,
        1, &currentCopy);
    VkBufferCopy previousCopy{};
    previousCopy.dstOffset = vertexBytes;
    previousCopy.size = vertexBytes;
    vkCmdCopyBuffer(
        m_commandBuffer,
        m_previousCage.buffer, m_readback.buffer,
        1, &previousCopy);
    VkBufferMemoryBarrier hostBarrier{
        VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER};
    hostBarrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
    hostBarrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
    hostBarrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    hostBarrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    hostBarrier.buffer = m_readback.buffer;
    hostBarrier.size = VK_WHOLE_SIZE;
    vkCmdPipelineBarrier(
        m_commandBuffer,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_HOST_BIT,
        0, 0, nullptr, 1, &hostBarrier, 0, nullptr);
    submitCommands(true);
    invalidateMappedBuffer(m_readback, 0, vertexBytes * 2);

    const std::vector<SampleMath::Vec3> expectedCurrent =
        sampleCageVertices(scene, currentTimeSeconds);
    const std::vector<SampleMath::Vec3> expectedPrevious =
        sampleCageVertices(scene, previousTimeSeconds);
    const auto* gpuCurrent = static_cast<const GpuVec4*>(m_readback.mapped);
    const auto* gpuPrevious = reinterpret_cast<const GpuVec4*>(
        static_cast<const std::byte*>(m_readback.mapped) + vertexBytes);

    float maximumCurrentError = 0.0f;
    float maximumPreviousError = 0.0f;
    SampleMath::Vec3 minimum = expectedCurrent.front();
    SampleMath::Vec3 maximum = expectedCurrent.front();
    float maximumCoordinateMagnitude = 0.0f;
    for (std::size_t vertex = 0; vertex < expectedCurrent.size(); ++vertex)
    {
        if (!std::isfinite(gpuCurrent[vertex].x) ||
            !std::isfinite(gpuCurrent[vertex].y) ||
            !std::isfinite(gpuCurrent[vertex].z) ||
            !std::isfinite(gpuPrevious[vertex].x) ||
            !std::isfinite(gpuPrevious[vertex].y) ||
            !std::isfinite(gpuPrevious[vertex].z))
        {
            throw std::runtime_error(
                "Vulkan tet-deformation readback contains a non-finite cage vertex.");
        }
        maximumCurrentError = std::max(
            maximumCurrentError,
            pointDistance(gpuCurrent[vertex], expectedCurrent[vertex]));
        maximumPreviousError = std::max(
            maximumPreviousError,
            pointDistance(gpuPrevious[vertex], expectedPrevious[vertex]));
        minimum.x = std::min(minimum.x, expectedCurrent[vertex].x);
        minimum.y = std::min(minimum.y, expectedCurrent[vertex].y);
        minimum.z = std::min(minimum.z, expectedCurrent[vertex].z);
        maximum.x = std::max(maximum.x, expectedCurrent[vertex].x);
        maximum.y = std::max(maximum.y, expectedCurrent[vertex].y);
        maximum.z = std::max(maximum.z, expectedCurrent[vertex].z);
        minimum.x = std::min(minimum.x, expectedPrevious[vertex].x);
        minimum.y = std::min(minimum.y, expectedPrevious[vertex].y);
        minimum.z = std::min(minimum.z, expectedPrevious[vertex].z);
        maximum.x = std::max(maximum.x, expectedPrevious[vertex].x);
        maximum.y = std::max(maximum.y, expectedPrevious[vertex].y);
        maximum.z = std::max(maximum.z, expectedPrevious[vertex].z);
        maximumCoordinateMagnitude = std::max({
            maximumCoordinateMagnitude,
            std::abs(expectedCurrent[vertex].x),
            std::abs(expectedCurrent[vertex].y),
            std::abs(expectedCurrent[vertex].z),
            std::abs(expectedPrevious[vertex].x),
            std::abs(expectedPrevious[vertex].y),
            std::abs(expectedPrevious[vertex].z)});
    }
    const float dx = maximum.x - minimum.x;
    const float dy = maximum.y - minimum.y;
    const float dz = maximum.z - minimum.z;
    const float scale = std::max({
        1.0f,
        std::sqrt(dx * dx + dy * dy + dz * dz),
        maximumCoordinateMagnitude});
    const float tolerance = 2.0e-4f * scale;
    if (maximumCurrentError > tolerance ||
        maximumPreviousError > tolerance)
    {
        std::ostringstream message;
        message << "Vulkan cage-deformation readback differs from the CPU reference: "
                << "current max error=" << maximumCurrentError
                << ", previous max error=" << maximumPreviousError
                << ", tolerance=" << tolerance << '.';
        throw std::runtime_error(message.str());
    }
    std::ostringstream diagnostic;
    diagnostic << "Vulkan cage compute readback: current max error="
               << maximumCurrentError
               << ", previous max error=" << maximumPreviousError
               << ", tolerance=" << tolerance;
    vulkanSampleDiagnostics().log(diagnostic.str());
}

void VulkanTetDeformation::createBuffer(
    VkDeviceSize size,
    VkBufferUsageFlags usage,
    VkMemoryPropertyFlags requiredMemory,
    VkMemoryPropertyFlags preferredMemory,
    Buffer& destination)
{
    if (size == 0)
        throw std::runtime_error("Vulkan buffers cannot have zero size.");
    VkBufferCreateInfo bufferInfo{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    bufferInfo.size = size;
    bufferInfo.usage = usage;
    const std::array<std::uint32_t, 2> queueFamilies = {
        m_computeQueueFamily, m_graphicsQueueFamily};
    if (queueFamilies[0] != queueFamilies[1])
    {
        // The graphics/RT queue consumes the animated and fragment buffers.
        // Concurrent ownership avoids an implicit family-transfer requirement
        // at that scene-buffer boundary.
        bufferInfo.sharingMode = VK_SHARING_MODE_CONCURRENT;
        bufferInfo.queueFamilyIndexCount = 2;
        bufferInfo.pQueueFamilyIndices = queueFamilies.data();
    }
    else
    {
        bufferInfo.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    }
    checkVk(
        vkCreateBuffer(
            m_device, &bufferInfo, nullptr, &destination.buffer),
        "vkCreateBuffer(tet deformation)");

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
        "vkAllocateMemory(tet deformation)");
    checkVk(
        vkBindBufferMemory(
            m_device, destination.buffer, destination.memory, 0),
        "vkBindBufferMemory(tet deformation)");
    destination.size = size;
    destination.hostCoherent = hostCoherent;
    if ((requiredMemory & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0)
    {
        checkVk(
            vkMapMemory(
                m_device, destination.memory, 0, VK_WHOLE_SIZE,
                0, &destination.mapped),
            "vkMapMemory(tet deformation)");
    }
}

std::uint32_t VulkanTetDeformation::findMemoryType(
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
    const std::optional<std::uint32_t> preferredType = find(preferred);
    const std::optional<std::uint32_t> selected =
        preferredType ? preferredType : find(0);
    if (!selected)
        throw std::runtime_error(
            "No Vulkan memory type satisfies the tet-deformation buffer requirements.");
    hostCoherent =
        (m_memoryProperties.memoryTypes[*selected].propertyFlags &
         VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != 0;
    return *selected;
}

void VulkanTetDeformation::flushMappedBuffer(
    const Buffer& buffer,
    VkDeviceSize,
    VkDeviceSize)
{
    if (buffer.hostCoherent) return;
    VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
    range.memory = buffer.memory;
    range.size = VK_WHOLE_SIZE;
    checkVk(
        vkFlushMappedMemoryRanges(m_device, 1, &range),
        "vkFlushMappedMemoryRanges(tet deformation)");
}

void VulkanTetDeformation::invalidateMappedBuffer(
    const Buffer& buffer,
    VkDeviceSize,
    VkDeviceSize)
{
    if (buffer.hostCoherent) return;
    VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
    range.memory = buffer.memory;
    range.size = VK_WHOLE_SIZE;
    checkVk(
        vkInvalidateMappedMemoryRanges(m_device, 1, &range),
        "vkInvalidateMappedMemoryRanges(tet deformation)");
}

void VulkanTetDeformation::beginCommands()
{
    waitForFence();
    checkVk(
        vkResetCommandPool(m_device, m_commandPool, 0),
        "vkResetCommandPool(tet deformation)");
    VkCommandBufferBeginInfo beginInfo{
        VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    beginInfo.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    checkVk(
        vkBeginCommandBuffer(m_commandBuffer, &beginInfo),
        "vkBeginCommandBuffer(tet deformation)");
}

void VulkanTetDeformation::submitCommands(
    bool waitForCompletion,
    VkSemaphore signalSemaphore)
{
    checkVk(
        vkEndCommandBuffer(m_commandBuffer),
        "vkEndCommandBuffer(tet deformation)");
    checkVk(
        vkResetFences(m_device, 1, &m_computeFence),
        "vkResetFences(tet deformation)");
    VkSubmitInfo submitInfo{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submitInfo.commandBufferCount = 1;
    submitInfo.pCommandBuffers = &m_commandBuffer;
    if (signalSemaphore != VK_NULL_HANDLE)
    {
        submitInfo.signalSemaphoreCount = 1;
        submitInfo.pSignalSemaphores = &signalSemaphore;
    }
    checkVk(
        vkQueueSubmit(m_computeQueue, 1, &submitInfo, m_computeFence),
        "vkQueueSubmit(tet deformation)");
    m_computeInFlight = true;
    if (waitForCompletion) waitForFence();
}

void VulkanTetDeformation::waitForFence()
{
    if (!m_computeInFlight) return;
    checkVk(
        vkWaitForFences(
            m_device, 1, &m_computeFence, VK_TRUE,
            std::numeric_limits<std::uint64_t>::max()),
        "vkWaitForFences(tet deformation)");
    m_computeInFlight = false;
}

void VulkanTetDeformation::waitIdle()
{
    if (m_device != VK_NULL_HANDLE)
        waitForFence();
}

void VulkanTetDeformation::destroyBuffer(Buffer& buffer) noexcept
{
    if (m_device == VK_NULL_HANDLE)
    {
        buffer = {};
        return;
    }
    if (buffer.mapped && buffer.memory != VK_NULL_HANDLE)
        vkUnmapMemory(m_device, buffer.memory);
    if (buffer.buffer != VK_NULL_HANDLE)
        vkDestroyBuffer(m_device, buffer.buffer, nullptr);
    if (buffer.memory != VK_NULL_HANDLE)
        vkFreeMemory(m_device, buffer.memory, nullptr);
    buffer = {};
}

void VulkanTetDeformation::destroy() noexcept
{
    if (m_device != VK_NULL_HANDLE && m_computeInFlight)
    {
        vkWaitForFences(
            m_device, 1, &m_computeFence, VK_TRUE,
            std::numeric_limits<std::uint64_t>::max());
        m_computeInFlight = false;
    }
    if (m_device != VK_NULL_HANDLE)
    {
        if (m_keyframePipeline != VK_NULL_HANDLE)
            vkDestroyPipeline(m_device, m_keyframePipeline, nullptr);
        if (m_keyframePipelineLayout != VK_NULL_HANDLE)
            vkDestroyPipelineLayout(
                m_device, m_keyframePipelineLayout, nullptr);
        if (m_keyframeDescriptorPool != VK_NULL_HANDLE)
            vkDestroyDescriptorPool(
                m_device, m_keyframeDescriptorPool, nullptr);
        if (m_keyframeDescriptorSetLayout != VK_NULL_HANDLE)
            vkDestroyDescriptorSetLayout(
                m_device, m_keyframeDescriptorSetLayout, nullptr);
        if (m_pipeline != VK_NULL_HANDLE)
            vkDestroyPipeline(m_device, m_pipeline, nullptr);
        if (m_pipelineLayout != VK_NULL_HANDLE)
            vkDestroyPipelineLayout(m_device, m_pipelineLayout, nullptr);
        if (m_descriptorPool != VK_NULL_HANDLE)
            vkDestroyDescriptorPool(m_device, m_descriptorPool, nullptr);
        if (m_descriptorSetLayout != VK_NULL_HANDLE)
            vkDestroyDescriptorSetLayout(
                m_device, m_descriptorSetLayout, nullptr);

        for (Buffer* buffer : {
                 &m_readback,
                 &m_cpuCageUpload,
                 &m_boneUpload,
                 &m_fragmentMaterials,
                 &m_fragmentTriangleMaterials,
                 &m_fragmentShadingAttributes,
                 &m_fragmentRanges,
                 &m_fragmentIndices,
                 &m_fragmentVertexTetIndices,
                 &m_fragmentBindVertices,
                 &m_previousCage,
                 &m_currentCage,
                 &m_keyframeVertices,
                 &m_previousBones,
                 &m_currentBones,
                 &m_influences,
                 &m_influenceRanges,
                 &m_tets,
                 &m_restVertices})
        {
            destroyBuffer(*buffer);
        }
        if (m_computeFence != VK_NULL_HANDLE)
            vkDestroyFence(m_device, m_computeFence, nullptr);
        if (m_commandPool != VK_NULL_HANDLE)
            vkDestroyCommandPool(m_device, m_commandPool, nullptr);
    }

    m_pipeline = VK_NULL_HANDLE;
    m_pipelineLayout = VK_NULL_HANDLE;
    m_descriptorPool = VK_NULL_HANDLE;
    m_descriptorSetLayout = VK_NULL_HANDLE;
    m_descriptorSet = VK_NULL_HANDLE;
    m_keyframePipeline = VK_NULL_HANDLE;
    m_keyframePipelineLayout = VK_NULL_HANDLE;
    m_keyframeDescriptorPool = VK_NULL_HANDLE;
    m_keyframeDescriptorSetLayout = VK_NULL_HANDLE;
    m_keyframeDescriptorSet = VK_NULL_HANDLE;
    m_computeFence = VK_NULL_HANDLE;
    m_commandBuffer = VK_NULL_HANDLE;
    m_commandPool = VK_NULL_HANDLE;
    m_physicalDevice = VK_NULL_HANDLE;
    m_device = VK_NULL_HANDLE;
    m_computeQueue = VK_NULL_HANDLE;
    m_computeQueueFamily = 0;
    m_graphicsQueueFamily = 0;
    m_textureRequests.clear();
    m_keyframeCount = 0;
    m_usesGpuSkinning = false;
    m_usesGpuKeyframes = false;
    m_initialized = false;
}
