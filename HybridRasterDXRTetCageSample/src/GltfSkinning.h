// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Platform-neutral records and entry points for loading the benchmark's source
// glTF/GLB and sampling animation. The same immutable data feeds the full-mesh
// control and the per-tet representation to keep comparisons attributable.

#pragma once

#include "MathUtil.h"
#include "../../utilities/GltfData.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace GltfSkinning
{
using Influence = sample_utilities::gltf::Influence;
using SourceVertex = sample_utilities::gltf::SourceVertex;
using TexCoord2 = sample_utilities::gltf::TexCoord2;

using LoadProgressCallback =
    std::function<void(float fraction, const std::string& status)>;


// Linear glTF material/vertex color data used to reconstruct the appearance of
// clipped tet-surface vertices. Values remain linear until the raster shader
// performs lighting and converts the final result to sRGB.
struct LinearColor
{
    float r = 1.0f;
    float g = 1.0f;
    float b = 1.0f;
    float a = 1.0f;
};


struct Tangent4
{
    SampleMath::Vec3 xyz{ 1.0f, 0.0f, 0.0f };
    float w = 1.0f;
};

// One compact glTF texture record used by a material normalTexture.  The URI
// is retained for diagnostics while resolvedImagePath is absolute/normalized
// and is the path consumed by the Windows image loader.  These procedural-tree
// textures are external linear PNGs; no sRGB conversion is permitted.
struct NormalTexture
{
    std::string imageUri;
    std::string resolvedImagePath;
    int magFilter = 9729;  // LINEAR
    int minFilter = 9987;  // LINEAR_MIPMAP_LINEAR
    int wrapS = 10497;     // REPEAT
    int wrapT = 10497;     // REPEAT
};

// Deterministic flattened source-triangle record. The ordering matches
// SkinnedTetCageBuilder's mesh-node / primitive / triangle traversal, so the
// fragment OBJ's `st` source-triangle IDs can address this table directly.
struct SourceTriangle
{
    std::array<SampleMath::Vec3, 3> positions{};
    std::array<LinearColor, 3> colors{};
    std::array<TexCoord2, 3> texcoords{};
    std::array<Tangent4, 3> tangents{};
    LinearColor baseColorFactor{};
    int materialIndex = -1;
    int normalTextureIndex = -1; // Compact index into SkinningAsset::normalTextures().
    float normalTextureScale = 1.0f;
    int normalTextureTexCoord = 0;
    // +1/-1 means all three authored corner signs agree.  Zero deliberately
    // denotes the mixed-sign geometric path; never vote or interpolate w.
    int tangentHandedness = 0;
    bool doubleSided = false;
    bool hasBaseColorTexture = false;
    bool hasNormalMapVertexAttributes = false;
};

// Renderable source-mesh data retained from the selected skinned glTF/GLB
// mesh.  The benchmark keeps vertices primitive-local while loading and then
// concatenates them into one immutable source stream.  This deliberately
// preserves material/color seams and gives the full-mesh comparison path a
// stable topology that can be shared by rasterization and all per-copy BLASes.
struct RenderVertex
{
    SampleMath::Vec3 position;
    SampleMath::Vec3 normal{ 0.0f, 1.0f, 0.0f };
    TexCoord2 texcoord{};
    Tangent4 tangent{};
    LinearColor baseColor{};
    std::vector<Influence> influences;
};

struct RenderPrimitive
{
    uint32_t firstIndex = 0;
    uint32_t indexCount = 0;
    int materialIndex = -1;
    int normalTextureIndex = -1;
    float normalTextureScale = 1.0f;
    int normalTextureTexCoord = 0;
    uint32_t mixedTangentTriangleCount = 0;
    bool doubleSided = false;
    bool hasNormalMapVertexAttributes = false;
};

// A compact CPU-side representation of the skeleton and animation data needed
// by this sample. Bone IDs are local indices in one selected glTF skin. This is
// the same numbering used by JOINTS_n in the GLB/glTF mesh primitives.
class SkinningAsset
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
    std::size_t boneCount() const { return m_boneCount; }
    const std::vector<SourceVertex>& sourceVertices() const { return m_sourceVertices; }
    const std::vector<SourceTriangle>& sourceTriangles() const { return m_sourceTriangles; }
    const std::vector<RenderVertex>& renderVertices() const { return m_renderVertices; }
    const std::vector<uint32_t>& renderIndices() const { return m_renderIndices; }
    const std::vector<RenderPrimitive>& renderPrimitives() const { return m_renderPrimitives; }
    const std::vector<NormalTexture>& normalTextures() const { return m_normalTextures; }
    bool hasRenderableMesh() const
    {
        return !m_renderVertices.empty() && !m_renderIndices.empty();
    }
    bool sourceUsesBaseColorTextures() const { return m_sourceUsesBaseColorTextures; }
    bool sourceUsesNormalTextures() const { return !m_normalTextures.empty(); }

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
    std::vector<SourceTriangle> m_sourceTriangles;
    std::vector<RenderVertex> m_renderVertices;
    std::vector<uint32_t> m_renderIndices;
    std::vector<RenderPrimitive> m_renderPrimitives;
    std::vector<NormalTexture> m_normalTextures;
    bool m_sourceUsesBaseColorTextures = false;
    std::shared_ptr<const void> m_modelStorage;

    std::vector<Node> m_nodes;
    std::vector<int> m_parent;
    std::vector<Skin> m_skins;
    std::vector<Animation> m_animations;

    // Safe for concurrent calls after loading: sampling reads immutable asset
    // data and keeps all traversal/interpolation scratch storage per call.
    std::vector<Mat4> sampleBoneMatrices(float timeSeconds) const;

    // Sorted unique sampler times from the selected animation, with 0 and the
    // animation duration included. The DXR sample uses this to fit the camera to
    // the whole cage animation rather than only to a sparse fixed time grid.
    std::vector<float> selectedAnimationSampleTimes() const;
};

SkinningAsset loadSkinningAsset(
    const std::string& path,
    int animationIndex = 0,
    const LoadProgressCallback& loadProgress = LoadProgressCallback{});

std::vector<std::vector<Influence>> transferNearestSkinningToCage(
    const SkinningAsset& asset,
    const std::vector<SampleMath::Vec3>& cageVertices,
    const LoadProgressCallback& loadProgress = LoadProgressCallback{});

std::string skinningStats(const SkinningAsset& asset);
} // namespace GltfSkinning
