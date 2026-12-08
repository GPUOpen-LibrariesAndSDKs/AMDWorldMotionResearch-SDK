// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Public, platform-neutral data boundary of the sample glTF loader. These
// records preserve source geometry, influences, animation, materials, and
// normal-map metadata until SceneLoader and DxrRenderer convert them into the
// sample's per-tet rendering layout.

#pragma once
#include "../../utilities/SkinningBinding.h"

#include "MathUtil.h"
#include "../../utilities/GltfData.h"
#include "StartupProgress.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace GltfSkinning
{
using Influence = sample_utilities::gltf::Influence;
using SourceVertex = sample_utilities::gltf::SourceVertex;


struct LinearColor
{
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
};

enum class AlphaMode : std::uint32_t
{
    Opaque = 0,
    Mask = 1,
    Blend = 2
};

// glTF sampler/image/texture records retained by the shared sample material
// paths. External images qualified by a renderer carry a canonical path
// relative to the GLB/glTF parent directory. Embedded images retain a URI or
// buffer-view index; MaterialAsset owns the backing container bytes.
struct Sampler
{
    // glTF leaves omitted filters implementation-defined. Retain that
    // distinction as -1: the DXR normal-map path requires its documented
    // authored values, while the Vulkan base-color path maps omission to its
    // documented linear default.
    int magFilter = -1;
    int minFilter = -1;
    int wrapS = 10497;     // REPEAT
    int wrapT = 10497;     // REPEAT
};

struct Image
{
    std::string name;
    std::string uri;
    std::string resolvedPath;
    std::string mimeType;
    int bufferView = -1;
    bool hasBufferView = false;
};

struct Texture
{
    std::string name;
    int sampler = -1;
    int source = -1;
};

// Constant glTF material fields retained for the samples' clipped-fragment
// shading paths, plus the core tangent-space normal-texture contract.
struct Material
{
    std::string name;
    LinearColor baseColorFactor{};
    // Core glTF emissiveFactor is RGB. The alpha component stays one so the
    // shared LinearColor helper can also carry this three-component field.
    LinearColor emissiveFactor{0.0f, 0.0f, 0.0f, 1.0f};
    float metallicFactor = 1.0f;
    float roughnessFactor = 1.0f;
    float specularFactor = 1.0f;
    LinearColor specularColorFactor{};
    float ior = 1.5f;
    bool doubleSided = false;
    AlphaMode alphaMode = AlphaMode::Opaque;
    float alphaCutoff = 0.5f;

    int baseColorTexture = -1;
    int baseColorTexCoord = 0;
    int metallicRoughnessTexture = -1;
    int specularTexture = -1;
    int specularColorTexture = -1;
    int normalTexture = -1;
    int normalTexCoord = 0;
    float normalScale = 1.0f;
};

// Material metadata and backing container, independent of skeleton/playback.
class MaterialAsset
{
public:
    const std::vector<Material>& materials() const { return m_materials; }
    const std::vector<Sampler>& samplers() const { return m_samplers; }
    const std::vector<Image>& images() const { return m_images; }
    const std::vector<Texture>& textures() const { return m_textures; }
    const std::string& sourcePath() const { return m_sourcePath; }

    std::vector<Material> m_materials;
    std::vector<Sampler> m_samplers;
    std::vector<Image> m_images;
    std::vector<Texture> m_textures;
    std::string m_sourcePath;
    std::shared_ptr<const void> m_modelStorage;
};

enum class AssetLoadPolicy
{
    Dxr,    // Preserve the existing external normal-map qualification.
    Vulkan  // Retain image/normal metadata; the Vulkan backend qualifies use.
};

// A compact CPU-side representation of the skeleton and animation data needed
// by this sample. Bone IDs are local indices in one selected glTF skin. This is
// the same numbering used by JOINTS_n in the GLB/glTF mesh primitives.
class SkinningAsset : public MaterialAsset
{
public:
    using Vec4 = sample_utilities::gltf::SkinningAsset::Vec4;
    using Quat = sample_utilities::gltf::SkinningAsset::Quat;
    using Mat4 = sample_utilities::gltf::SkinningAsset::Mat4;
    using Node = sample_utilities::gltf::SkinningAsset::Node;
    using Skin = sample_utilities::gltf::SkinningAsset::Skin;
    using AnimationSampler = sample_utilities::gltf::SkinningAsset::AnimationSampler;
    using AnimationChannel = sample_utilities::gltf::SkinningAsset::AnimationChannel;
    using Animation = sample_utilities::gltf::SkinningAsset::Animation;

    SkinningAsset();

    bool valid() const { return m_valid; }
    bool animated() const { return m_valid && m_durationSeconds > 0.0f; }
    float durationSeconds() const { return m_durationSeconds; }
    std::size_t boneCount() const { return m_binding.enabled() ? m_binding.sourceBoneIndices.size() : m_boneCount; }
    void configureBinding(const sample_utilities::SkinningBinding& binding)
    {
        sample_utilities::validateSkinningBinding(binding);
        if (binding.enabled() && binding.sourceBoneCount != m_boneCount)
            throw std::runtime_error("Cage binding does not match the original glTF skin");
        m_binding = binding;
    }
    sample_utilities::SkinningBinding m_binding;
    const std::vector<SourceVertex>& sourceVertices() const { return m_sourceVertices; }
    std::size_t normalMappedPrimitiveCount() const { return m_normalMappedPrimitiveCount; }
    std::size_t mixedTangentTriangleCount() const { return m_mixedTangentTriangleCount; }

    std::vector<SampleMath::Vec3> skinVertices(
        const std::vector<SampleMath::Vec3>& restVertices,
        const std::vector<std::vector<Influence>>& vertexInfluences,
        float timeSeconds) const;

    // Public to keep the sample compact. Production code would normally hide
    // these in an engine asset object or pimpl.
    bool m_valid = false;
    int m_selectedSkin = -1;
    int m_selectedAnimation = 0;
    float m_durationSeconds = 0.0f;
    std::size_t m_boneCount = 1;
    std::vector<SourceVertex> m_sourceVertices;
    std::size_t m_normalMappedPrimitiveCount = 0;
    std::size_t m_mixedTangentTriangleCount = 0;

    std::vector<Node> m_nodes;
    std::vector<int> m_parent;
    std::vector<Skin> m_skins;
    std::vector<Animation> m_animations;

    std::vector<Mat4> sampleBoneMatrices(float timeSeconds) const;

    // Sorted unique sampler times from the selected animation, with 0 and the
    // animation duration included. Renderer front ends can use this to fit a
    // camera to the whole cage animation rather than a sparse fixed time grid.
    std::vector<float> selectedAnimationSampleTimes() const;
};

SkinningAsset loadSkinningAsset(
    const std::string& path,
    int animationIndex = 0,
    const StartupProgressCallback& progress = {},
    AssetLoadPolicy policy = AssetLoadPolicy::Dxr,
    bool allowMissingTextures = false);

// Reads the material table without interpreting meshes, skins, or animations.
MaterialAsset loadMaterialAsset(
    const std::string& path,
    const StartupProgressCallback& progress = {});

// External files stay file-backed; embedded PNG/JPEG data is decoded in memory.
struct ImageSource
{
    std::string label;
    std::string externalPath;
    std::string mimeType;
    std::vector<std::uint8_t> encodedBytes;
};
ImageSource resolveBaseColorImageSource(const MaterialAsset& asset, std::size_t imageIndex);

// Resolves one external relative image URI against the source GLB/glTF. The
// Vulkan base-color path uses this without imposing its image restrictions on
// D3D12 samples that do not consume base-color textures.
std::string resolveExternalBaseColorImagePath(
    const std::string& sourcePath,
    const std::string& uri);

std::vector<std::vector<Influence>> transferNearestSkinningToCage(
    const SkinningAsset& asset,
    const std::vector<SampleMath::Vec3>& cageVertices,
    const StartupProgressCallback& progress = {});

std::string skinningStats(const SkinningAsset& asset);
} // namespace GltfSkinning
