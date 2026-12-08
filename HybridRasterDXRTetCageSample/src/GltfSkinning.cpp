// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable glTF/GLB geometry, material, skin, and animation loader used by both
// benchmark modes. It preserves source triangle/material identity and tangent
// frames so tet fragments and the full-mesh control render the same asset; it
// performs no D3D12 allocation and does not choose the active benchmark mode.
//
// Shared parsing, accessor, influence and animation algorithms live in the
// utilities directory; this file retains asset/material policy and adapters.
//
// Reading map: validate the container and accessors; flatten one stable indexed
// render mesh with source primitive/material ranges; merge arbitrary JOINTS_n /
// WEIGHTS_n sets; validate normal-texture and tangent-sign policy; build skins
// and animation samplers; expose deterministic per-copy pose sampling. The tet
// fragment association is completed later by SceneLoader.

#include "GltfSkinning.h"
#include "../../utilities/GltfAnimation.h"
#include "../../utilities/Json.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace fs = std::filesystem;
using SampleMath::Vec3;

namespace GltfSkinning
{
namespace
{
using sample_utilities::gltf::Buffer;
using sample_utilities::gltf::BufferView;
using sample_utilities::gltf::Accessor;
using sample_utilities::gltf::Primitive;
using sample_utilities::gltf::Mesh;
using sample_utilities::gltf::AccessorReader;
using sample_utilities::gltf::componentSizeBytes;
using sample_utilities::gltf::componentCountForType;
using sample_utilities::gltf::normalize;
using sample_utilities::gltf::slerp;
using sample_utilities::gltf::identity4;
using sample_utilities::gltf::translation4;
using sample_utilities::gltf::scale4;
using sample_utilities::gltf::rotation4;
using sample_utilities::gltf::mul4;
using sample_utilities::gltf::transformPoint4;
using sample_utilities::gltf::vec3FromJson;
using sample_utilities::gltf::quatFromVec4;
using sample_utilities::gltf::quatFromJson;
using sample_utilities::gltf::mat4FromJson;
using sample_utilities::gltf::parseNodesSkinsAnimations;
using sample_utilities::gltf::parseAttributeSetIndex;
using sample_utilities::gltf::collectJointWeightSetIndices;
using sample_utilities::gltf::readInfluences;
using sample_utilities::gltf::chooseSelectedSkin;
using sample_utilities::gltf::cubicHermiteVec3;
using sample_utilities::gltf::cubicHermiteVec4;
using sample_utilities::gltf::sampleAnimationSampler;
using sample_utilities::gltf::computeGlobalNodeMatrices;
using sample_utilities::gltf::SourceVertexKdTree;
using sample_utilities::Json;
using sample_utilities::JsonParser;
using sample_utilities::numberArray;
using sample_utilities::decodeBase64;
using sample_utilities::readLE32;


static LoadProgressCallback mapLoadProgress(
    const LoadProgressCallback& progress,
    float begin,
    float end)
{
    if (!progress) return LoadProgressCallback{};
    return [progress, begin, end](float fraction, const std::string& status)
    {
        const float clamped = std::max(0.0f, std::min(1.0f, fraction));
        progress(begin + (end - begin) * clamped, status);
    };
}

static std::vector<std::uint8_t> readBinaryFile(
    const fs::path& path,
    const LoadProgressCallback& progress = LoadProgressCallback{})
{
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("Cannot open file: " + path.string());
    f.seekg(0, std::ios::end);
    const std::streamoff n = f.tellg();
    if (n < 0) throw std::runtime_error("Cannot determine file size: " + path.string());
    f.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> data(static_cast<std::size_t>(n));
    constexpr std::size_t ReadChunkBytes = 4u * 1024u * 1024u;
    std::size_t offset = 0u;
    if (progress) progress(0.0f, "Reading GLB/GLTF binary data");
    while (offset < data.size())
    {
        const std::size_t chunkBytes = std::min(
            ReadChunkBytes,
            data.size() - offset);
        f.read(
            reinterpret_cast<char*>(data.data() + offset),
            static_cast<std::streamsize>(chunkBytes));
        if (!f)
            throw std::runtime_error("Cannot read complete file: " + path.string());
        offset += chunkBytes;
        if (progress)
        {
            const float fraction = data.empty()
                ? 1.0f
                : static_cast<float>(offset) /
                    static_cast<float>(data.size());
            progress(fraction, "Reading GLB/GLTF binary data");
        }
    }
    if (progress) progress(1.0f, "GLB/GLTF binary data read");
    return data;
}


struct Image { std::string uri; };
struct Sampler
{
    int magFilter = 9729;
    int minFilter = 9987;
    int wrapS = 10497;
    int wrapT = 10497;
    bool hasMagFilter = false;
    bool hasMinFilter = false;
    bool hasWrapS = false;
    bool hasWrapT = false;
};
struct Texture { int sampler = -1; int source = -1; };
struct Material
{
    LinearColor baseColorFactor{};
    bool hasNormalTextureRecord = false;
    int normalTextureIndex = -1;
    int normalTextureTexCoord = 0;
    float normalTextureScale = 1.0f;
    bool doubleSided = false;
    bool hasBaseColorTexture = false;
};

struct GltfModel : sample_utilities::gltf::GltfModel
{
    std::vector<Image> images;
    std::vector<Sampler> samplers;
    std::vector<Texture> textures;
    std::vector<Material> materials;
};


static GltfModel parseGltfOrGlb(
    const fs::path& path,
    const LoadProgressCallback& loadProgress = LoadProgressCallback{})
{
    if (loadProgress)
        loadProgress(0.0f, "Opening GLB/GLTF container");
    GltfModel model;
    model.sourcePath = path;
    std::string jsonText;
    std::vector<std::uint8_t> glbBin;
    const std::vector<std::uint8_t> fileData = readBinaryFile(
        path,
        mapLoadProgress(loadProgress, 0.0f, 0.10f));
    if (loadProgress)
        loadProgress(0.11f, "Decoding GLB/GLTF container chunks");
    if (fileData.size() >= 12 && readLE32(fileData, 0) == 0x46546c67u)
    {
        const std::uint32_t version = readLE32(fileData, 4);
        if (version != 2) throw std::runtime_error("Only GLB version 2 is supported");
        std::size_t off = 12;
        while (off + 8 <= fileData.size())
        {
            const std::uint32_t chunkLen = readLE32(fileData, off);
            const std::uint32_t chunkType = readLE32(fileData, off + 4);
            off += 8;
            if (off + chunkLen > fileData.size()) throw std::runtime_error("GLB chunk exceeds file size");
            if (chunkType == 0x4e4f534au)
                jsonText.assign(reinterpret_cast<const char*>(fileData.data() + off), reinterpret_cast<const char*>(fileData.data() + off + chunkLen));
            else if (chunkType == 0x004e4942u)
                glbBin.assign(fileData.begin() + static_cast<std::ptrdiff_t>(off), fileData.begin() + static_cast<std::ptrdiff_t>(off + chunkLen));
            off += chunkLen;
        }
        if (jsonText.empty()) throw std::runtime_error("GLB missing JSON chunk");
    }
    else
    {
        jsonText.assign(reinterpret_cast<const char*>(fileData.data()), reinterpret_cast<const char*>(fileData.data() + fileData.size()));
    }

    if (loadProgress)
        loadProgress(0.18f, "Parsing GLB/GLTF JSON metadata");
    model.root = JsonParser(
        std::move(jsonText),
        mapLoadProgress(loadProgress, 0.18f, 0.38f), sample_utilities::JsonDialect::HybridViewer).parse();
    if (loadProgress)
        loadProgress(0.40f, "Loading GLB/GLTF buffers");
    const fs::path baseDir = path.parent_path();

    if (const Json* buffers = model.root.get("buffers"))
    {
        for (std::size_t i = 0; i < buffers->arrayValue.size(); ++i)
        {
            const Json& jb = buffers->arrayValue[i];
            Buffer b;
            b.uri = jb.stringOr("uri", "");
            if (b.uri.empty())
            {
                if (glbBin.empty()) throw std::runtime_error("Buffer without uri requires GLB BIN chunk");
                b.data = glbBin;
            }
            else if (b.uri.rfind("data:", 0) == 0)
            {
                const std::size_t comma = b.uri.find(',');
                if (comma == std::string::npos) throw std::runtime_error("Malformed data URI");
                b.data = decodeBase64(b.uri.substr(comma + 1));
            }
            else
            {
                const float bufferBegin = 0.40f + 0.12f *
                    static_cast<float>(i) /
                    static_cast<float>(buffers->arrayValue.size());
                const float bufferEnd = 0.40f + 0.12f *
                    static_cast<float>(i + 1u) /
                    static_cast<float>(buffers->arrayValue.size());
                b.data = readBinaryFile(
                    baseDir / fs::path(b.uri),
                    mapLoadProgress(loadProgress, bufferBegin, bufferEnd));
            }
            model.buffers.push_back(std::move(b));
            if (loadProgress)
            {
                const float fraction = buffers->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(i + 1u) /
                        static_cast<float>(buffers->arrayValue.size());
                loadProgress(
                    0.40f + 0.12f * fraction,
                    "Loading GLB/GLTF buffers");
            }
        }
    }
    if (loadProgress)
        loadProgress(0.53f, "Indexing GLB/GLTF buffer views");
    if (const Json* bvs = model.root.get("bufferViews"))
    {
        const std::size_t progressStride = std::max<std::size_t>(
            1u, bvs->arrayValue.size() / 64u);
        for (std::size_t index = 0; index < bvs->arrayValue.size(); ++index)
        {
            if (loadProgress && (index % progressStride) == 0u)
            {
                const float fraction = bvs->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(index) /
                        static_cast<float>(bvs->arrayValue.size());
                loadProgress(
                    0.53f + 0.05f * fraction,
                    "Indexing GLB/GLTF buffer views");
            }
            const Json& jv = bvs->arrayValue[index];
            BufferView bv;
            bv.buffer = jv.intOr("buffer", -1);
            bv.byteOffset = static_cast<std::size_t>(jv.u64Or("byteOffset", 0));
            bv.byteLength = static_cast<std::size_t>(jv.u64Or("byteLength", 0));
            bv.byteStride = static_cast<std::size_t>(jv.u64Or("byteStride", 0));
            model.bufferViews.push_back(bv);
        }
    }
    if (loadProgress)
        loadProgress(0.58f, "Indexing GLB/GLTF accessors");
    if (const Json* accs = model.root.get("accessors"))
    {
        const std::size_t progressStride = std::max<std::size_t>(
            1u, accs->arrayValue.size() / 64u);
        for (std::size_t index = 0; index < accs->arrayValue.size(); ++index)
        {
            if (loadProgress && (index % progressStride) == 0u)
            {
                const float fraction = accs->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(index) /
                        static_cast<float>(accs->arrayValue.size());
                loadProgress(
                    0.58f + 0.07f * fraction,
                    "Indexing GLB/GLTF accessors");
            }
            const Json& ja = accs->arrayValue[index];
            Accessor a;
            a.bufferView = ja.intOr("bufferView", -1);
            a.byteOffset = static_cast<std::size_t>(ja.u64Or("byteOffset", 0));
            a.componentType = ja.intOr("componentType", 0);
            a.count = static_cast<std::size_t>(ja.u64Or("count", 0));
            a.type = ja.stringOr("type", "");
            a.normalized = ja.boolOr("normalized", false);
            model.accessors.push_back(a);
        }
    }
    if (loadProgress)
        loadProgress(0.66f, "Reading GLB/GLTF image metadata");
    if (const Json* images = model.root.get("images"))
    {
        const std::size_t progressStride = std::max<std::size_t>(
            1u, images->arrayValue.size() / 32u);
        for (std::size_t index = 0; index < images->arrayValue.size(); ++index)
        {
            if (loadProgress && (index % progressStride) == 0u)
            {
                const float fraction = images->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(index) /
                        static_cast<float>(images->arrayValue.size());
                loadProgress(
                    0.66f + 0.03f * fraction,
                    "Reading GLB/GLTF image metadata");
            }
            const Json& ji = images->arrayValue[index];
            Image image;
            image.uri = ji.stringOr("uri", "");
            model.images.push_back(std::move(image));
        }
    }
    if (loadProgress)
        loadProgress(0.69f, "Reading GLB/GLTF sampler metadata");
    if (const Json* samplers = model.root.get("samplers"))
    {
        const std::size_t progressStride = std::max<std::size_t>(
            1u, samplers->arrayValue.size() / 32u);
        for (std::size_t index = 0; index < samplers->arrayValue.size(); ++index)
        {
            if (loadProgress && (index % progressStride) == 0u)
            {
                const float fraction = samplers->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(index) /
                        static_cast<float>(samplers->arrayValue.size());
                loadProgress(
                    0.69f + 0.03f * fraction,
                    "Reading GLB/GLTF sampler metadata");
            }
            const Json& js = samplers->arrayValue[index];
            Sampler sampler;
            const Json* magFilter = js.get("magFilter");
            const Json* minFilter = js.get("minFilter");
            const Json* wrapS = js.get("wrapS");
            const Json* wrapT = js.get("wrapT");
            sampler.hasMagFilter = magFilter && magFilter->isNumber();
            sampler.hasMinFilter = minFilter && minFilter->isNumber();
            sampler.hasWrapS = wrapS && wrapS->isNumber();
            sampler.hasWrapT = wrapT && wrapT->isNumber();
            sampler.magFilter = js.intOr("magFilter", 9729);
            sampler.minFilter = js.intOr("minFilter", 9987);
            sampler.wrapS = js.intOr("wrapS", 10497);
            sampler.wrapT = js.intOr("wrapT", 10497);
            model.samplers.push_back(sampler);
        }
    }
    if (loadProgress)
        loadProgress(0.72f, "Reading GLB/GLTF texture metadata");
    if (const Json* textures = model.root.get("textures"))
    {
        const std::size_t progressStride = std::max<std::size_t>(
            1u, textures->arrayValue.size() / 32u);
        for (std::size_t index = 0; index < textures->arrayValue.size(); ++index)
        {
            if (loadProgress && (index % progressStride) == 0u)
            {
                const float fraction = textures->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(index) /
                        static_cast<float>(textures->arrayValue.size());
                loadProgress(
                    0.72f + 0.03f * fraction,
                    "Reading GLB/GLTF texture metadata");
            }
            const Json& jt = textures->arrayValue[index];
            Texture texture;
            texture.sampler = jt.intOr("sampler", -1);
            texture.source = jt.intOr("source", -1);
            model.textures.push_back(texture);
        }
    }
    if (loadProgress)
        loadProgress(0.75f, "Reading GLB/GLTF material metadata");
    if (const Json* materials = model.root.get("materials"))
    {
        const std::size_t progressStride = std::max<std::size_t>(
            1u, materials->arrayValue.size() / 32u);
        for (std::size_t index = 0; index < materials->arrayValue.size(); ++index)
        {
            if (loadProgress && (index % progressStride) == 0u)
            {
                const float fraction = materials->arrayValue.empty()
                    ? 1.0f
                    : static_cast<float>(index) /
                        static_cast<float>(materials->arrayValue.size());
                loadProgress(
                    0.75f + 0.09f * fraction,
                    "Reading GLB/GLTF material metadata");
            }
            const Json& jm = materials->arrayValue[index];
            Material material;
            material.doubleSided = jm.boolOr("doubleSided", false);
            if (const Json* pbr = jm.get("pbrMetallicRoughness"))
            {
                const std::vector<double> factor = numberArray(pbr->get("baseColorFactor"));
                if (!factor.empty())
                {
                    if (factor.size() != 4u)
                        throw std::runtime_error("glTF material baseColorFactor must contain four values.");
                    material.baseColorFactor = {
                        static_cast<float>(factor[0]),
                        static_cast<float>(factor[1]),
                        static_cast<float>(factor[2]),
                        static_cast<float>(factor[3]) };
                }
                material.hasBaseColorTexture = pbr->get("baseColorTexture") != nullptr;
            }
            if (const Json* normalTexture = jm.get("normalTexture"))
            {
                if (const Json* extensions = normalTexture->get("extensions"))
                {
                    if (extensions->get("KHR_texture_transform") != nullptr)
                    {
                        throw std::runtime_error(
                            "KHR_texture_transform is not supported for normalTexture; "
                            "the benchmark consumes authored TEXCOORD_0 directly.");
                    }
                }
                material.hasNormalTextureRecord = true;
                material.normalTextureIndex = normalTexture->intOr("index", -1);
                material.normalTextureTexCoord = normalTexture->intOr("texCoord", 0);
                material.normalTextureScale = static_cast<float>(
                    normalTexture->numberOr("scale", 1.0));
            }
            model.materials.push_back(material);
        }
    }

    if (loadProgress)
        loadProgress(0.84f, "Reading GLB/GLTF mesh primitives");
    if (const Json* meshes = model.root.get("meshes"))
    {
        std::size_t totalPrimitiveCount = 0u;
        for (const Json& meshJson : meshes->arrayValue)
        {
            if (const Json* primitives = meshJson.get("primitives"))
                totalPrimitiveCount += primitives->arrayValue.size();
        }
        const std::size_t primitiveProgressStride = std::max<std::size_t>(
            1u, totalPrimitiveCount / 64u);
        std::size_t processedPrimitiveCount = 0u;
        for (const Json& jm : meshes->arrayValue)
        {
            Mesh mesh;
            if (const Json* prims = jm.get("primitives"))
            {
                for (const Json& jp : prims->arrayValue)
                {
                    if (loadProgress &&
                        (processedPrimitiveCount % primitiveProgressStride) == 0u)
                    {
                        const float fraction = totalPrimitiveCount == 0u
                            ? 1.0f
                            : static_cast<float>(processedPrimitiveCount) /
                                static_cast<float>(totalPrimitiveCount);
                        loadProgress(
                            0.84f + 0.15f * fraction,
                            "Reading GLB/GLTF mesh primitives");
                    }
                    ++processedPrimitiveCount;
                    Primitive p;
                    p.indices = jp.intOr("indices", -1);
                    p.material = jp.intOr("material", -1);
                    p.mode = jp.intOr("mode", 4);
                    if (const Json* attrs = jp.get("attributes"))
                    {
                        for (const auto& kv : attrs->objectValue)
                            if (kv.second.isNumber()) p.attributes[kv.first] = static_cast<int>(std::llround(kv.second.numberValue));
                    }
                    mesh.primitives.push_back(std::move(p));
                }
            }
            model.meshes.push_back(std::move(mesh));
        }
    }
    if (loadProgress)
        loadProgress(1.0f, "GLB/GLTF container parsed");
    return model;
}

static void resolveNormalTextures(GltfModel& model, SkinningAsset& asset)
{
    asset.m_normalTextures.clear();
    std::map<std::string, int> compactIndexForImage;
    const fs::path sourceDirectory = fs::absolute(model.sourcePath).parent_path();

    for (Material& material : model.materials)
    {
        if (!material.hasNormalTextureRecord)
            continue;
        const int gltfTextureIndex = material.normalTextureIndex;
        if (gltfTextureIndex < 0)
            throw std::runtime_error("glTF material.normalTexture is missing a valid index.");
        if (!std::isfinite(material.normalTextureScale))
            throw std::runtime_error("glTF normalTexture.scale is not finite.");
        if (material.normalTextureTexCoord != 0)
        {
            throw std::runtime_error(
                "This benchmark supports normalTexture.texCoord 0 (TEXCOORD_0) only.");
        }
        if (gltfTextureIndex >= static_cast<int>(model.textures.size()))
            throw std::runtime_error("glTF normalTexture index is out of range.");

        const Texture& texture = model.textures[static_cast<std::size_t>(gltfTextureIndex)];
        if (texture.source < 0 || texture.source >= static_cast<int>(model.images.size()))
            throw std::runtime_error("glTF normal texture has an invalid image source.");
        if (texture.sampler < 0 || texture.sampler >= static_cast<int>(model.samplers.size()))
            throw std::runtime_error("glTF normal texture has an invalid sampler index.");

        const Image& image = model.images[static_cast<std::size_t>(texture.source)];
        if (image.uri.empty())
        {
            throw std::runtime_error(
                "Embedded/bufferView normal images are not supported; expected an external relative PNG URI.");
        }
        if (image.uri.rfind("data:", 0) == 0 || image.uri.find("://") != std::string::npos)
        {
            throw std::runtime_error(
                "Normal images must use external relative PNG URIs, not data or network URIs.");
        }
        const fs::path relativeImagePath = fs::u8path(image.uri);
        if (relativeImagePath.is_absolute())
            throw std::runtime_error("Normal image URI must be relative to the glTF/GLB file.");
        std::string extension = relativeImagePath.extension().string();
        std::transform(
            extension.begin(),
            extension.end(),
            extension.begin(),
            [](unsigned char character)
            {
                return static_cast<char>(std::tolower(character));
            });
        if (extension != ".png")
        {
            throw std::runtime_error(
                "Normal images must be external PNG files for this benchmark contract.");
        }

        fs::path resolvedPath = (sourceDirectory / relativeImagePath).lexically_normal();
        std::error_code pathError;
        if (!fs::is_regular_file(resolvedPath, pathError) || pathError)
        {
            throw std::runtime_error(
                "Cannot open external normal-map image resolved relative to the GLB: " +
                resolvedPath.u8string());
        }
        resolvedPath = fs::weakly_canonical(resolvedPath, pathError);
        if (pathError)
            throw std::runtime_error("Cannot canonicalize external normal-map image path.");

        const Sampler& sampler =
            model.samplers[static_cast<std::size_t>(texture.sampler)];
        if (!sampler.hasMagFilter || !sampler.hasMinFilter ||
            !sampler.hasWrapS || !sampler.hasWrapT)
        {
            throw std::runtime_error(
                "Procedural-tree normal textures require explicit sampler values "
                "for magFilter, minFilter, wrapS, and wrapT.");
        }

        // The renderer creates the sampler from these authored values.  Keep
        // the supported contract deliberately narrow so clamp/nearest assets
        // cannot silently render as the procedural-tree repeat/trilinear path.
        if (sampler.magFilter != 9729 || sampler.minFilter != 9987 ||
            sampler.wrapS != 10497 || sampler.wrapT != 10497)
        {
            throw std::runtime_error(
                "Procedural-tree normal textures require LINEAR magnification, "
                "LINEAR_MIPMAP_LINEAR minification, and REPEAT U/V.");
        }

        std::string canonicalPathKey = resolvedPath.generic_u8string();
#if defined(_WIN32)
        // Canonical Windows paths still preserve spelling case even though the
        // normal filesystem lookup is case-insensitive. Fold ASCII here so two
        // material URIs that differ only by case share one GPU image/SRV.
        std::transform(
            canonicalPathKey.begin(),
            canonicalPathKey.end(),
            canonicalPathKey.begin(),
            [](unsigned char character)
            {
                return static_cast<char>(std::tolower(character));
            });
#endif
        const auto found = compactIndexForImage.find(canonicalPathKey);
        if (found != compactIndexForImage.end())
        {
            material.normalTextureIndex = found->second;
            continue;
        }

        NormalTexture normalTexture;
        normalTexture.imageUri = image.uri;
        normalTexture.resolvedImagePath = resolvedPath.u8string();
        normalTexture.magFilter = sampler.magFilter;
        normalTexture.minFilter = sampler.minFilter;
        normalTexture.wrapS = sampler.wrapS;
        normalTexture.wrapT = sampler.wrapT;
        const int compactIndex = static_cast<int>(asset.m_normalTextures.size());
        asset.m_normalTextures.push_back(std::move(normalTexture));
        compactIndexForImage.emplace(canonicalPathKey, compactIndex);
        material.normalTextureIndex = compactIndex;
    }
}


static void collectSourceVerticesForSelectedSkin(
    const GltfModel& model,
    SkinningAsset& asset,
    const LoadProgressCallback& loadProgress)
{
    AccessorReader reader(model);
    asset.m_sourceVertices.clear();
    if (loadProgress)
        loadProgress(0.0f, "Preparing source skinning vertices");
    for (std::size_t nodeIndex = 0; nodeIndex < asset.m_nodes.size(); ++nodeIndex)
    {
        const SkinningAsset::Node& node = asset.m_nodes[nodeIndex];
        if (node.mesh < 0 || node.mesh >= static_cast<int>(model.meshes.size())) continue;
        if (asset.m_selectedSkin >= 0 && node.skin != asset.m_selectedSkin) continue;
        const Mesh& mesh = model.meshes[static_cast<std::size_t>(node.mesh)];
        for (std::size_t primitiveIndex = 0u;
             primitiveIndex < mesh.primitives.size();
             ++primitiveIndex)
        {
            const Primitive& prim = mesh.primitives[primitiveIndex];
            if (prim.mode != 4) continue;
            const auto posIt = prim.attributes.find("POSITION");
            if (posIt == prim.attributes.end()) continue;
            const std::size_t count = reader.accessorCount(posIt->second);
            const std::size_t progressStride = std::max<std::size_t>(
                1u,
                count / 64u);
            for (std::size_t vi = 0; vi < count; ++vi)
            {
                if (loadProgress && (vi % progressStride) == 0u)
                {
                    const float nodeFraction = asset.m_nodes.empty()
                        ? 0.0f
                        : static_cast<float>(nodeIndex) /
                            static_cast<float>(asset.m_nodes.size());
                    const float nodeSpan = asset.m_nodes.empty()
                        ? 1.0f
                        : 1.0f / static_cast<float>(asset.m_nodes.size());
                    const float primitiveFraction = mesh.primitives.empty()
                        ? 0.0f
                        : (static_cast<float>(primitiveIndex) +
                           static_cast<float>(vi) /
                               static_cast<float>(std::max<std::size_t>(1u, count))) /
                            static_cast<float>(mesh.primitives.size());
                    std::ostringstream status;
                    status << "Reading source skinning vertices " << vi
                           << "/" << count << " in primitive "
                           << (primitiveIndex + 1u) << "/"
                           << mesh.primitives.size();
                    loadProgress(
                        std::min(1.0f, nodeFraction + nodeSpan * primitiveFraction),
                        status.str());
                }
                SourceVertex v;
                v.position = reader.readVec3(posIt->second, vi);
                v.influences = readInfluences(reader, prim, static_cast<std::uint32_t>(vi));
                asset.m_sourceVertices.push_back(std::move(v));
            }
        }
    }
    if (asset.m_sourceVertices.empty())
    {
        throw std::runtime_error("No source vertices found for selected glTF skin. The cage and GLB may not use the same skin/mesh.");
    }
    if (loadProgress)
        loadProgress(1.0f, "Source skinning vertices ready");
}

static LinearColor readVertexColor(
    const AccessorReader& reader,
    int accessorIndex,
    std::size_t vertexIndex)
{
    const std::string& type = reader.accessorType(accessorIndex);
    if (type != "VEC3" && type != "VEC4")
        throw std::runtime_error("glTF COLOR_0 must be VEC3 or VEC4.");

    const int componentType = reader.accessorComponentType(accessorIndex);
    const bool normalized = reader.accessorNormalized(accessorIndex);
    if (componentType == 5121 || componentType == 5123)
    {
        if (!normalized)
        {
            throw std::runtime_error(
                "Integer glTF COLOR_0 accessors must be normalized UNSIGNED_BYTE "
                "or normalized UNSIGNED_SHORT.");
        }
    }
    else if (componentType != 5126)
    {
        throw std::runtime_error(
            "glTF COLOR_0 supports FLOAT, normalized UNSIGNED_BYTE, or "
            "normalized UNSIGNED_SHORT in this benchmark.");
    }

    if (type == "VEC3")
    {
        const Vec3 value = reader.readVec3(accessorIndex, vertexIndex);
        return { value.x, value.y, value.z, 1.0f };
    }
    const SkinningAsset::Vec4 value =
        reader.readVec4(accessorIndex, vertexIndex);
    return { value.x, value.y, value.z, value.w };
}

static void validateLinearColor(const LinearColor& color, const char* context)
{
    if (!std::isfinite(color.r) || !std::isfinite(color.g) ||
        !std::isfinite(color.b) || !std::isfinite(color.a))
    {
        throw std::runtime_error(std::string(context) + " contains a non-finite component.");
    }
}

static Tangent4 readTangent(
    const AccessorReader& reader,
    int accessorIndex,
    std::size_t vertexIndex,
    const Vec3& normal)
{
    if (reader.accessorType(accessorIndex) != "VEC4" ||
        reader.accessorComponentType(accessorIndex) != 5126 ||
        reader.accessorNormalized(accessorIndex))
    {
        throw std::runtime_error("glTF TANGENT must be FLOAT/VEC4.");
    }
    const SkinningAsset::Vec4 value = reader.readVec4(accessorIndex, vertexIndex);
    if (!std::isfinite(value.x) || !std::isfinite(value.y) ||
        !std::isfinite(value.z) || !std::isfinite(value.w))
    {
        throw std::runtime_error("glTF TANGENT contains a non-finite component.");
    }
    if (std::fabs(std::fabs(value.w) - 1.0f) > 1.0e-4f)
        throw std::runtime_error("glTF TANGENT.w must be +1 or -1.");

    Vec3 tangent = { value.x, value.y, value.z };
    tangent = tangent - normal * SampleMath::dot(normal, tangent);
    const float tangentLengthSquared = SampleMath::dot(tangent, tangent);
    if (!std::isfinite(tangentLengthSquared) || tangentLengthSquared <= 1.0e-20f)
        throw std::runtime_error("glTF TANGENT.xyz is degenerate after orthogonalization.");
    tangent = tangent / std::sqrt(tangentLengthSquared);
    return { tangent, value.w < 0.0f ? -1.0f : 1.0f };
}

static TexCoord2 readTexCoord0(
    const AccessorReader& reader,
    int accessorIndex,
    std::size_t vertexIndex)
{
    if (reader.accessorType(accessorIndex) != "VEC2" ||
        reader.accessorComponentType(accessorIndex) != 5126 ||
        reader.accessorNormalized(accessorIndex))
    {
        throw std::runtime_error("glTF TEXCOORD_0 must be FLOAT/VEC2 for procedural normal textures.");
    }
    const TexCoord2 uv = reader.readVec2(accessorIndex, vertexIndex);
    if (!std::isfinite(uv.u) || !std::isfinite(uv.v))
        throw std::runtime_error("glTF TEXCOORD_0 contains a non-finite component.");
    return uv;
}

static Vec3 readNormalForNormalMapping(
    const AccessorReader& reader,
    int accessorIndex,
    std::size_t vertexIndex)
{
    if (reader.accessorType(accessorIndex) != "VEC3" ||
        reader.accessorComponentType(accessorIndex) != 5126 ||
        reader.accessorNormalized(accessorIndex))
    {
        throw std::runtime_error("glTF NORMAL must be FLOAT/VEC3 for procedural normal textures.");
    }
    Vec3 normal = reader.readVec3(accessorIndex, vertexIndex);
    if (!std::isfinite(normal.x) || !std::isfinite(normal.y) ||
        !std::isfinite(normal.z))
    {
        throw std::runtime_error("glTF NORMAL contains a non-finite component.");
    }
    const float lengthSquared = SampleMath::dot(normal, normal);
    if (!std::isfinite(lengthSquared) || lengthSquared <= 1.0e-20f)
        throw std::runtime_error("glTF NORMAL is degenerate on a normal-mapped primitive.");
    return normal / std::sqrt(lengthSquared);
}

static int triangleTangentHandedness(
    const Tangent4& tangent0,
    const Tangent4& tangent1,
    const Tangent4& tangent2)
{
    const int sign0 = tangent0.w < 0.0f ? -1 : 1;
    const int sign1 = tangent1.w < 0.0f ? -1 : 1;
    const int sign2 = tangent2.w < 0.0f ? -1 : 1;
    return sign0 == sign1 && sign0 == sign2 ? sign0 : 0;
}

static void collectSourceTriangles(
    const GltfModel& model,
    SkinningAsset& asset,
    const LoadProgressCallback& loadProgress)
{
    AccessorReader reader(model);
    asset.m_sourceTriangles.clear();
    asset.m_sourceUsesBaseColorTextures = false;
    if (loadProgress)
        loadProgress(0.0f, "Preparing deterministic source triangles");

    // This loop intentionally matches SkinnedTetCageBuilder::collectGltfRawMesh:
    // node index order, primitive order, then triangle order within each
    // TRIANGLES primitive. Positions remain in primitive object space; the
    // builder uses the same coordinate system for clipping and `st` IDs.
    for (std::size_t nodeIndex = 0; nodeIndex < asset.m_nodes.size(); ++nodeIndex)
    {
        const SkinningAsset::Node& node = asset.m_nodes[nodeIndex];
        if (node.mesh < 0 || node.mesh >= static_cast<int>(model.meshes.size()))
            continue;

        const Mesh& mesh = model.meshes[static_cast<std::size_t>(node.mesh)];
        for (std::size_t primitiveIndex = 0u;
             primitiveIndex < mesh.primitives.size();
             ++primitiveIndex)
        {
            const Primitive& prim = mesh.primitives[primitiveIndex];
            const auto positionIt = prim.attributes.find("POSITION");
            if (positionIt == prim.attributes.end() || prim.mode != 4)
                continue;

            const std::size_t vertexCount = reader.accessorCount(positionIt->second);
            const auto colorIt = prim.attributes.find("COLOR_0");
            if (colorIt != prim.attributes.end() &&
                reader.accessorCount(colorIt->second) != vertexCount)
            {
                throw std::runtime_error(
                    "glTF COLOR_0 count does not match POSITION count in a source primitive.");
            }
            const auto normalIt = prim.attributes.find("NORMAL");
            const auto texcoordIt = prim.attributes.find("TEXCOORD_0");
            const auto tangentIt = prim.attributes.find("TANGENT");

            Material material;
            if (prim.material >= 0)
            {
                if (prim.material >= static_cast<int>(model.materials.size()))
                    throw std::runtime_error("glTF primitive material index is out of range.");
                material = model.materials[static_cast<std::size_t>(prim.material)];
            }
            validateLinearColor(material.baseColorFactor, "glTF baseColorFactor");
            const bool normalMapped = material.normalTextureIndex >= 0;
            if (normalMapped &&
                (normalIt == prim.attributes.end() ||
                 texcoordIt == prim.attributes.end() ||
                 tangentIt == prim.attributes.end()))
            {
                throw std::runtime_error(
                    "A normal-mapped glTF primitive must provide NORMAL, TEXCOORD_0, and TANGENT.");
            }
            if (normalMapped &&
                (reader.accessorCount(normalIt->second) != vertexCount ||
                 reader.accessorCount(texcoordIt->second) != vertexCount ||
                 reader.accessorCount(tangentIt->second) != vertexCount))
            {
                throw std::runtime_error(
                    "A normal-mapped glTF primitive attribute count does not match POSITION.");
            }
            asset.m_sourceUsesBaseColorTextures =
                asset.m_sourceUsesBaseColorTextures || material.hasBaseColorTexture;

            const std::size_t indexCount = prim.indices >= 0
                ? reader.accessorCount(prim.indices)
                : vertexCount;
            if ((indexCount % 3u) != 0u)
            {
                throw std::runtime_error(
                    "glTF TRIANGLES primitive index count is not divisible by three.");
            }

            const std::size_t triangleCount = indexCount / 3u;
            const std::size_t progressStride = std::max<std::size_t>(
                1u,
                triangleCount / 64u);
            for (std::size_t triangleIndex = 0; triangleIndex < triangleCount; ++triangleIndex)
            {
                if (loadProgress && (triangleIndex % progressStride) == 0u)
                {
                    const float nodeFraction = asset.m_nodes.empty()
                        ? 0.0f
                        : static_cast<float>(nodeIndex) /
                            static_cast<float>(asset.m_nodes.size());
                    const float nodeSpan = asset.m_nodes.empty()
                        ? 1.0f
                        : 1.0f / static_cast<float>(asset.m_nodes.size());
                    const float primitiveFraction = mesh.primitives.empty()
                        ? 0.0f
                        : (static_cast<float>(primitiveIndex) +
                           static_cast<float>(triangleIndex) /
                               static_cast<float>(std::max<std::size_t>(
                                   1u, triangleCount))) /
                            static_cast<float>(mesh.primitives.size());
                    std::ostringstream status;
                    status << "Reading source triangles " << triangleIndex
                           << "/" << triangleCount << " in primitive "
                           << (primitiveIndex + 1u) << "/"
                           << mesh.primitives.size();
                    loadProgress(
                        std::min(1.0f, nodeFraction + nodeSpan * primitiveFraction),
                        status.str());
                }
                std::array<std::uint32_t, 3> localIndices{};
                bool valid = true;
                for (std::size_t corner = 0; corner < 3u; ++corner)
                {
                    const std::size_t element = triangleIndex * 3u + corner;
                    const std::uint32_t localIndex = prim.indices >= 0
                        ? reader.readIndex(prim.indices, element)
                        : static_cast<std::uint32_t>(element);
                    if (localIndex >= vertexCount)
                    {
                        valid = false;
                        break;
                    }
                    localIndices[corner] = localIndex;
                }

                // The builder drops invalid and repeated-index triangles before
                // assigning source-triangle IDs; mirror that filtering exactly.
                if (!valid || localIndices[0] == localIndices[1] ||
                    localIndices[1] == localIndices[2] ||
                    localIndices[2] == localIndices[0])
                {
                    continue;
                }

                SourceTriangle triangle;
                triangle.materialIndex = prim.material;
                triangle.baseColorFactor = material.baseColorFactor;
                triangle.normalTextureIndex = material.normalTextureIndex;
                triangle.normalTextureScale = material.normalTextureScale;
                triangle.normalTextureTexCoord = material.normalTextureTexCoord;
                triangle.doubleSided = material.doubleSided;
                triangle.hasBaseColorTexture = material.hasBaseColorTexture;
                triangle.hasNormalMapVertexAttributes = normalMapped;
                for (std::size_t corner = 0; corner < 3u; ++corner)
                {
                    triangle.positions[corner] =
                        reader.readVec3(positionIt->second, localIndices[corner]);
                    triangle.colors[corner] = colorIt != prim.attributes.end()
                        ? readVertexColor(reader, colorIt->second, localIndices[corner])
                        : LinearColor{};
                    validateLinearColor(triangle.colors[corner], "glTF COLOR_0");
                    if (normalMapped)
                    {
                        const Vec3 cornerNormal = readNormalForNormalMapping(
                            reader, normalIt->second, localIndices[corner]);
                        triangle.texcoords[corner] = readTexCoord0(
                            reader, texcoordIt->second, localIndices[corner]);
                        triangle.tangents[corner] = readTangent(
                            reader, tangentIt->second, localIndices[corner], cornerNormal);
                    }
                }
                if (normalMapped)
                {
                    triangle.tangentHandedness = triangleTangentHandedness(
                        triangle.tangents[0],
                        triangle.tangents[1],
                        triangle.tangents[2]);
                }
                asset.m_sourceTriangles.push_back(triangle);
            }
        }
    }

    if (asset.m_sourceTriangles.empty())
        throw std::runtime_error("No deterministic source triangles were found in the glTF/GLB file.");
    if (loadProgress)
        loadProgress(1.0f, "Deterministic source triangles ready");
}

static LinearColor multiplyLinearColor(
    const LinearColor& a,
    const LinearColor& b)
{
    return {
        a.r * b.r,
        a.g * b.g,
        a.b * b.b,
        a.a * b.a
    };
}

static Vec3 normalizeOrFallback(const Vec3& value, const Vec3& fallback)
{
    const float lengthSquared = SampleMath::dot(value, value);
    if (std::isfinite(lengthSquared) && lengthSquared > 1.0e-20f)
        return value / std::sqrt(lengthSquared);
    return fallback;
}

static void collectRenderableMeshForSelectedSkin(
    const GltfModel& model,
    SkinningAsset& asset,
    const LoadProgressCallback& loadProgress)
{
    AccessorReader reader(model);
    asset.m_renderVertices.clear();
    asset.m_renderIndices.clear();
    asset.m_renderPrimitives.clear();
    if (loadProgress)
        loadProgress(0.0f, "Preparing the indexed source render mesh");

    for (std::size_t nodeIndex = 0; nodeIndex < asset.m_nodes.size(); ++nodeIndex)
    {
        const SkinningAsset::Node& node = asset.m_nodes[nodeIndex];
        if (node.mesh < 0 || node.mesh >= static_cast<int>(model.meshes.size()))
            continue;
        if (asset.m_selectedSkin >= 0 && node.skin != asset.m_selectedSkin)
            continue;

        const Mesh& mesh = model.meshes[static_cast<std::size_t>(node.mesh)];
        for (std::size_t primitiveIndex = 0u;
             primitiveIndex < mesh.primitives.size();
             ++primitiveIndex)
        {
            const Primitive& prim = mesh.primitives[primitiveIndex];
            const auto positionIt = prim.attributes.find("POSITION");
            if (positionIt == prim.attributes.end() || prim.mode != 4)
                continue;

            const std::size_t primitiveVertexCount =
                reader.accessorCount(positionIt->second);
            if (primitiveVertexCount == 0u)
                continue;
            if (primitiveVertexCount >
                static_cast<std::size_t>(std::numeric_limits<uint32_t>::max()))
            {
                throw std::runtime_error(
                    "A glTF primitive has too many vertices for the benchmark's uint32 index stream.");
            }

            const auto normalIt = prim.attributes.find("NORMAL");
            if (normalIt != prim.attributes.end() &&
                reader.accessorCount(normalIt->second) != primitiveVertexCount)
            {
                throw std::runtime_error(
                    "glTF NORMAL count does not match POSITION count in a render primitive.");
            }
            const auto colorIt = prim.attributes.find("COLOR_0");
            if (colorIt != prim.attributes.end() &&
                reader.accessorCount(colorIt->second) != primitiveVertexCount)
            {
                throw std::runtime_error(
                    "glTF COLOR_0 count does not match POSITION count in a render primitive.");
            }
            const auto texcoordIt = prim.attributes.find("TEXCOORD_0");
            const auto tangentIt = prim.attributes.find("TANGENT");

            Material material;
            if (prim.material >= 0)
            {
                if (prim.material >= static_cast<int>(model.materials.size()))
                    throw std::runtime_error("glTF primitive material index is out of range.");
                material = model.materials[static_cast<std::size_t>(prim.material)];
            }
            validateLinearColor(material.baseColorFactor, "glTF baseColorFactor");
            const bool normalMapped = material.normalTextureIndex >= 0;
            if (normalMapped &&
                (normalIt == prim.attributes.end() ||
                 texcoordIt == prim.attributes.end() ||
                 tangentIt == prim.attributes.end()))
            {
                throw std::runtime_error(
                    "A normal-mapped render primitive must provide NORMAL, TEXCOORD_0, and TANGENT.");
            }
            if (normalMapped &&
                (reader.accessorCount(texcoordIt->second) != primitiveVertexCount ||
                 reader.accessorCount(tangentIt->second) != primitiveVertexCount))
            {
                throw std::runtime_error(
                    "Normal-mapped render primitive UV/tangent counts do not match POSITION.");
            }

            const std::size_t indexCount = prim.indices >= 0
                ? reader.accessorCount(prim.indices)
                : primitiveVertexCount;
            if ((indexCount % 3u) != 0u)
            {
                throw std::runtime_error(
                    "glTF TRIANGLES primitive index count is not divisible by three.");
            }

            const uint64_t vertexBase64 = asset.m_renderVertices.size();
            if (vertexBase64 + primitiveVertexCount >
                static_cast<uint64_t>(std::numeric_limits<uint32_t>::max()))
            {
                throw std::runtime_error(
                    "The concatenated full-mesh vertex stream exceeds uint32 indexing.");
            }
            const uint32_t vertexBase = static_cast<uint32_t>(vertexBase64);

            const std::size_t firstVertex = asset.m_renderVertices.size();
            asset.m_renderVertices.resize(firstVertex + primitiveVertexCount);
            std::vector<Vec3> generatedNormalSums(primitiveVertexCount, Vec3{});
            const std::size_t vertexProgressStride = std::max<std::size_t>(
                1u,
                primitiveVertexCount / 64u);
            for (std::size_t vertexIndex = 0;
                 vertexIndex < primitiveVertexCount;
                 ++vertexIndex)
            {
                if (loadProgress &&
                    (vertexIndex % vertexProgressStride) == 0u)
                {
                    const float nodeFraction = asset.m_nodes.empty()
                        ? 0.0f
                        : static_cast<float>(nodeIndex) /
                            static_cast<float>(asset.m_nodes.size());
                    const float nodeSpan = asset.m_nodes.empty()
                        ? 1.0f
                        : 1.0f / static_cast<float>(asset.m_nodes.size());
                    const float innerFraction = 0.5f *
                        static_cast<float>(vertexIndex) /
                        static_cast<float>(primitiveVertexCount);
                    const float primitiveFraction =
                        (static_cast<float>(primitiveIndex) + innerFraction) /
                        static_cast<float>(mesh.primitives.size());
                    std::ostringstream status;
                    status << "Retaining full-mesh vertices " << vertexIndex
                           << "/" << primitiveVertexCount << " in primitive "
                           << (primitiveIndex + 1u) << "/"
                           << mesh.primitives.size();
                    loadProgress(
                        std::min(1.0f, nodeFraction + nodeSpan * primitiveFraction),
                        status.str());
                }
                RenderVertex& vertex =
                    asset.m_renderVertices[firstVertex + vertexIndex];
                vertex.position = reader.readVec3(positionIt->second, vertexIndex);
                vertex.normal = normalMapped
                    ? readNormalForNormalMapping(reader, normalIt->second, vertexIndex)
                    : normalIt != prim.attributes.end()
                    ? normalizeOrFallback(
                        reader.readVec3(normalIt->second, vertexIndex),
                        Vec3{ 0.0f, 1.0f, 0.0f })
                    : Vec3{};
                const LinearColor vertexColor = colorIt != prim.attributes.end()
                    ? readVertexColor(reader, colorIt->second, vertexIndex)
                    : LinearColor{};
                validateLinearColor(vertexColor, "glTF COLOR_0");
                vertex.baseColor = multiplyLinearColor(
                    vertexColor,
                    material.baseColorFactor);
                validateLinearColor(vertex.baseColor, "glTF render base color");
                if (normalMapped)
                {
                    vertex.texcoord = readTexCoord0(
                        reader, texcoordIt->second, vertexIndex);
                    vertex.tangent = readTangent(
                        reader, tangentIt->second, vertexIndex, vertex.normal);
                }
                vertex.influences = readInfluences(
                    reader,
                    prim,
                    static_cast<uint32_t>(vertexIndex));
            }

            RenderPrimitive renderPrimitive;
            renderPrimitive.firstIndex =
                static_cast<uint32_t>(asset.m_renderIndices.size());
            renderPrimitive.materialIndex = prim.material;
            renderPrimitive.normalTextureIndex = material.normalTextureIndex;
            renderPrimitive.normalTextureScale = material.normalTextureScale;
            renderPrimitive.normalTextureTexCoord = material.normalTextureTexCoord;
            renderPrimitive.doubleSided = material.doubleSided;
            renderPrimitive.hasNormalMapVertexAttributes = normalMapped;

            const std::size_t triangleCount = indexCount / 3u;
            const std::size_t triangleProgressStride = std::max<std::size_t>(
                1u,
                triangleCount / 64u);
            for (std::size_t triangleIndex = 0;
                 triangleIndex < triangleCount;
                 ++triangleIndex)
            {
                if (loadProgress &&
                    (triangleIndex % triangleProgressStride) == 0u)
                {
                    const float nodeFraction = asset.m_nodes.empty()
                        ? 0.0f
                        : static_cast<float>(nodeIndex) /
                            static_cast<float>(asset.m_nodes.size());
                    const float nodeSpan = asset.m_nodes.empty()
                        ? 1.0f
                        : 1.0f / static_cast<float>(asset.m_nodes.size());
                    const float innerFraction = 0.5f + 0.5f *
                        static_cast<float>(triangleIndex) /
                        static_cast<float>(std::max<std::size_t>(
                            1u, triangleCount));
                    const float primitiveFraction =
                        (static_cast<float>(primitiveIndex) + innerFraction) /
                        static_cast<float>(mesh.primitives.size());
                    std::ostringstream status;
                    status << "Retaining full-mesh triangles " << triangleIndex
                           << "/" << triangleCount << " in primitive "
                           << (primitiveIndex + 1u) << "/"
                           << mesh.primitives.size();
                    loadProgress(
                        std::min(1.0f, nodeFraction + nodeSpan * primitiveFraction),
                        status.str());
                }
                std::array<uint32_t, 3> localIndices{};
                bool valid = true;
                for (std::size_t corner = 0; corner < 3u; ++corner)
                {
                    const std::size_t element = triangleIndex * 3u + corner;
                    const uint32_t localIndex = prim.indices >= 0
                        ? reader.readIndex(prim.indices, element)
                        : static_cast<uint32_t>(element);
                    if (localIndex >= primitiveVertexCount)
                    {
                        valid = false;
                        break;
                    }
                    localIndices[corner] = localIndex;
                }
                if (!valid || localIndices[0] == localIndices[1] ||
                    localIndices[1] == localIndices[2] ||
                    localIndices[2] == localIndices[0])
                {
                    continue;
                }

                const Vec3& p0 = asset.m_renderVertices[
                    firstVertex + localIndices[0]].position;
                const Vec3& p1 = asset.m_renderVertices[
                    firstVertex + localIndices[1]].position;
                const Vec3& p2 = asset.m_renderVertices[
                    firstVertex + localIndices[2]].position;
                const Vec3 geometricNormal = SampleMath::cross(p1 - p0, p2 - p0);
                if (normalIt == prim.attributes.end())
                {
                    generatedNormalSums[localIndices[0]] =
                        generatedNormalSums[localIndices[0]] + geometricNormal;
                    generatedNormalSums[localIndices[1]] =
                        generatedNormalSums[localIndices[1]] + geometricNormal;
                    generatedNormalSums[localIndices[2]] =
                        generatedNormalSums[localIndices[2]] + geometricNormal;
                }

                asset.m_renderIndices.push_back(vertexBase + localIndices[0]);
                asset.m_renderIndices.push_back(vertexBase + localIndices[1]);
                asset.m_renderIndices.push_back(vertexBase + localIndices[2]);
                if (normalMapped)
                {
                    const RenderVertex& tangentVertex0 =
                        asset.m_renderVertices[firstVertex + localIndices[0]];
                    const RenderVertex& tangentVertex1 =
                        asset.m_renderVertices[firstVertex + localIndices[1]];
                    const RenderVertex& tangentVertex2 =
                        asset.m_renderVertices[firstVertex + localIndices[2]];
                    if (triangleTangentHandedness(
                            tangentVertex0.tangent,
                            tangentVertex1.tangent,
                            tangentVertex2.tangent) == 0)
                    {
                        ++renderPrimitive.mixedTangentTriangleCount;
                    }
                }
            }

            if (normalIt == prim.attributes.end())
            {
                for (std::size_t vertexIndex = 0;
                     vertexIndex < primitiveVertexCount;
                     ++vertexIndex)
                {
                    asset.m_renderVertices[firstVertex + vertexIndex].normal =
                        normalizeOrFallback(
                            generatedNormalSums[vertexIndex],
                            Vec3{ 0.0f, 1.0f, 0.0f });
                }
            }

            const std::size_t primitiveIndexCount =
                asset.m_renderIndices.size() - renderPrimitive.firstIndex;
            if (primitiveIndexCount >
                static_cast<std::size_t>(std::numeric_limits<uint32_t>::max()))
            {
                throw std::runtime_error(
                    "A full-mesh render primitive exceeds uint32 index-count limits.");
            }
            renderPrimitive.indexCount =
                static_cast<uint32_t>(primitiveIndexCount);
            if (renderPrimitive.indexCount != 0u)
                asset.m_renderPrimitives.push_back(renderPrimitive);
        }
    }

    if (asset.m_renderVertices.empty() || asset.m_renderIndices.empty())
    {
        throw std::runtime_error(
            "No renderable skinned TRIANGLES mesh was found for the selected glTF skin.");
    }
    if (loadProgress)
        loadProgress(1.0f, "Indexed source render mesh ready");
}


} // namespace

SkinningAsset::SkinningAsset() = default;

SkinningAsset loadSkinningAsset(
    const std::string& path,
    int animationIndex,
    const LoadProgressCallback& loadProgress)
{
    if (path.empty()) return SkinningAsset();
    GltfModel model = parseGltfOrGlb(
        fs::u8path(path),
        mapLoadProgress(loadProgress, 0.00f, 0.12f));
    SkinningAsset asset;
    if (loadProgress)
        loadProgress(0.12f, "Reading nodes, skins, and animation channels");
    parseNodesSkinsAnimations(model, asset);
    asset.m_selectedSkin = chooseSelectedSkin(asset);
    asset.m_selectedAnimation = animationIndex;
    if (asset.m_selectedSkin >= 0)
    {
        const SkinningAsset::Skin& s = asset.m_skins[static_cast<std::size_t>(asset.m_selectedSkin)];
        asset.m_boneCount = std::max<std::size_t>(1, s.joints.size());
    }
    else asset.m_boneCount = 1;

    if (!asset.m_animations.empty())
    {
        if (animationIndex < 0 || animationIndex >= static_cast<int>(asset.m_animations.size()))
            throw std::runtime_error("--animation-index is out of range for the glTF/GLB file.");
        asset.m_durationSeconds = asset.m_animations[static_cast<std::size_t>(animationIndex)].duration;
    }

    if (loadProgress)
        loadProgress(0.24f, "Resolving material and normal-texture metadata");
    resolveNormalTextures(model, asset);

    const LoadProgressCallback sourceVertexProgress = loadProgress
        ? LoadProgressCallback(
            [&](float fraction, const std::string& status)
            {
                loadProgress(0.30f + 0.18f * fraction, status);
            })
        : LoadProgressCallback{};
    collectSourceVerticesForSelectedSkin(
        model,
        asset,
        sourceVertexProgress);

    const LoadProgressCallback sourceTriangleProgress = loadProgress
        ? LoadProgressCallback(
            [&](float fraction, const std::string& status)
            {
                loadProgress(0.48f + 0.22f * fraction, status);
            })
        : LoadProgressCallback{};
    collectSourceTriangles(model, asset, sourceTriangleProgress);

    const LoadProgressCallback renderMeshProgress = loadProgress
        ? LoadProgressCallback(
            [&](float fraction, const std::string& status)
            {
                loadProgress(0.70f + 0.28f * fraction, status);
            })
        : LoadProgressCallback{};
    collectRenderableMeshForSelectedSkin(model, asset, renderMeshProgress);
    if (loadProgress)
        loadProgress(0.99f, "Finalizing immutable GLB/GLTF asset storage");
    asset.m_modelStorage = std::make_shared<GltfModel>(std::move(model));
    asset.m_valid = true;
    if (loadProgress)
        loadProgress(1.00f, "Animated GLB/GLTF ready");
    return asset;
}


std::vector<float> SkinningAsset::selectedAnimationSampleTimes() const
{
    return sample_utilities::gltf::selectedAnimationSampleTimes(*this);
}

std::vector<SkinningAsset::Mat4> SkinningAsset::sampleBoneMatrices(float timeSeconds) const
{
    if (!m_valid || !m_modelStorage)
        return std::vector<Mat4>(m_boneCount, identity4());
    const auto& model = *std::static_pointer_cast<const GltfModel>(m_modelStorage);
    return sample_utilities::gltf::sampleBoneMatrices(model, *this, timeSeconds);
}

std::vector<Vec3> SkinningAsset::skinVertices(
    const std::vector<Vec3>& restVertices,
    const std::vector<std::vector<Influence>>& vertexInfluences,
    float timeSeconds) const
{
    return sample_utilities::gltf::skinVertices(*this, restVertices, vertexInfluences, timeSeconds);
}

std::vector<std::vector<Influence>> transferNearestSkinningToCage(
    const SkinningAsset& asset,
    const std::vector<Vec3>& cageVertices,
    const LoadProgressCallback& loadProgress)
{
    std::vector<std::vector<Influence>> result(cageVertices.size());
    if (!asset.valid() || asset.sourceVertices().empty())
    {
        for (auto& r : result) r.push_back({0, 1.0f});
        return result;
    }
    if (loadProgress)
        loadProgress(0.0f, "Building the source-skinning search structure");
    SourceVertexKdTree tree(asset.sourceVertices());
    const std::size_t progressStride = std::max<std::size_t>(
        1u,
        cageVertices.size() / 64u);
    for (std::size_t i = 0; i < cageVertices.size(); ++i)
    {
        if (loadProgress && (i % progressStride) == 0u)
        {
            std::ostringstream status;
            status << "Transferring source skinning to cage vertex " << i
                   << "/" << cageVertices.size();
            const float fraction = cageVertices.empty()
                ? 1.0f
                : static_cast<float>(i) /
                    static_cast<float>(cageVertices.size());
            loadProgress(0.05f + 0.94f * fraction, status.str());
        }
        float d2 = 0.0f;
        const int source = tree.nearest(cageVertices[i], d2);
        if (source >= 0) result[i] = asset.sourceVertices()[static_cast<std::size_t>(source)].influences;
        if (result[i].empty()) result[i].push_back({0, 1.0f});
    }
    if (loadProgress)
        loadProgress(1.0f, "Cage skinning assignments ready");
    return result;
}

std::string skinningStats(const SkinningAsset& asset)
{
    std::ostringstream os;
    if (!asset.valid())
    {
        os << "no glTF skinning asset";
    }
    else
    {
        os << "source vertices=" << asset.sourceVertices().size()
           << ", source triangles=" << asset.sourceTriangles().size()
           << ", render vertices=" << asset.renderVertices().size()
           << ", render triangles=" << (asset.renderIndices().size() / 3u)
           << ", render primitives=" << asset.renderPrimitives().size()
           << ", normal textures=" << asset.normalTextures().size()
           << ", bones=" << asset.boneCount()
           << ", duration=" << asset.durationSeconds() << "s"
           << ", base-color textures="
           << (asset.sourceUsesBaseColorTextures() ? "present (not sampled by tet color reconstruction)" : "none");
        std::size_t mixedTangentTriangles = 0u;
        for (const RenderPrimitive& primitive : asset.renderPrimitives())
            mixedTangentTriangles += primitive.mixedTangentTriangleCount;
        os << ", mixed-sign normal-map triangles=" << mixedTangentTriangles;
    }
    return os.str();
}

} // namespace GltfSkinning
