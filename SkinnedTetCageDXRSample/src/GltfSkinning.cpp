// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable glTF/GLB reader and skeletal-animation sampler shared by the
// skinned DXR sample and the separate Vulkan port.
// It validates accessors, skins, animation channels, material constants, normal
// texture references, and the shared rest-space convention, then exposes CPU
// records and sampled bone matrices. It intentionally creates no D3D12 resource
// and knows nothing about tet adjacency or hybrid BLAS selection.
//
// Shared parsing, accessor, influence and animation algorithms live in the
// utilities directory; this file retains asset/material policy and adapters.
//
// Reading map: container/buffer/accessor validation comes first; selected mesh
// primitives are then flattened while retaining source identity and materials;
// skin/joint/inverse-bind data establishes the shared rest-space convention;
// animation channels are sampled last into the current/previous bone tables used
// by either renderer. Normal-texture validation follows the actual material ->
// texture -> image -> sampler chain and never substitutes material zero.

#include "GltfSkinning.h"
#include "../../utilities/GltfAnimation.h"
#include "../../utilities/Json.h"

#include <algorithm>
#include <iostream>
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


static std::vector<std::uint8_t> readBinaryFile(
    const fs::path& path,
    const StartupProgressCallback& progress = {})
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
    reportStartupProgress(progress, 0.0f, "Reading GLB/GLTF binary data");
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
        const float fraction = data.empty()
            ? 1.0f
            : static_cast<float>(offset) /
                static_cast<float>(data.size());
        reportStartupProgress(
            progress,
            fraction,
            "Reading GLB/GLTF binary data");
    }
    reportStartupProgress(progress, 1.0f, "GLB/GLTF binary data read");
    return data;
}


static float finiteFloat(double value, const char* what)
{
    if (!std::isfinite(value))
        throw std::runtime_error(std::string(what) + " must be finite");
    if (value < -static_cast<double>(std::numeric_limits<float>::max()) ||
        value > static_cast<double>(std::numeric_limits<float>::max()))
    {
        throw std::runtime_error(std::string(what) + " exceeds float range");
    }
    return static_cast<float>(value);
}

static int checkedIndex(const Json& object, const char* key, int fallback)
{
    const Json* value = object.get(key);
    if (!value) return fallback;
    if (!value->isNumber() || !std::isfinite(value->numberValue) ||
        std::floor(value->numberValue) != value->numberValue ||
        value->numberValue < 0.0 || value->numberValue > std::numeric_limits<int>::max())
        throw std::runtime_error(std::string("Invalid glTF index: ") + key);
    return static_cast<int>(value->numberValue);
}

static std::size_t checkedSize(const Json& object, const char* key, std::size_t fallback)
{
    const Json* value = object.get(key);
    if (!value) return fallback;
    if (!value->isNumber() || !std::isfinite(value->numberValue) ||
        std::floor(value->numberValue) != value->numberValue || value->numberValue < 0.0 ||
        value->numberValue >= static_cast<double>(std::numeric_limits<std::size_t>::max()))
        throw std::runtime_error(std::string("Invalid glTF byte range: ") + key);
    return static_cast<std::size_t>(value->numberValue);
}

static LinearColor parseColorFactor(
    const Json* value,
    const LinearColor& fallback,
    std::size_t requiredComponents,
    const char* what,
    bool clampNegative)
{
    const std::vector<double> values = numberArray(value);
    if (values.empty()) return fallback;
    if (values.size() != requiredComponents)
        throw std::runtime_error(
            std::string(what) + " must contain " +
            std::to_string(requiredComponents) + " values");

    LinearColor result = fallback;
    float* components[4] = { &result.r, &result.g, &result.b, &result.a };
    for (std::size_t i = 0; i < requiredComponents; ++i)
    {
        float component = finiteFloat(values[i], what);
        if (clampNegative) component = std::max(0.0f, component);
        *components[i] = component;
    }
    return result;
}

static int textureIndex(const Json* textureInfo)
{
    return textureInfo && textureInfo->isObject()
        ? textureInfo->intOr("index", -1)
        : -1;
}

static int hexadecimalDigit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + c - 'a';
    if (c >= 'A' && c <= 'F') return 10 + c - 'A';
    return -1;
}

static std::string decodeUriPath(const std::string& uri)
{
    std::string decoded;
    decoded.reserve(uri.size());
    for (std::size_t i = 0; i < uri.size(); ++i)
    {
        if (uri[i] != '%')
        {
            decoded.push_back(uri[i]);
            continue;
        }
        if (i + 2 >= uri.size())
            throw std::runtime_error("Malformed percent escape in glTF image URI");
        const int high = hexadecimalDigit(uri[i + 1]);
        const int low = hexadecimalDigit(uri[i + 2]);
        if (high < 0 || low < 0)
            throw std::runtime_error("Malformed percent escape in glTF image URI");
        const char value = static_cast<char>((high << 4) | low);
        if (value == '\0')
            throw std::runtime_error("glTF image URI contains an encoded NUL");
        decoded.push_back(value);
        i += 2;
    }
    return decoded;
}

static std::string resolveExternalImageUri(
    const fs::path& sourcePath,
    const std::string& uri,
    const char* imageKind)
{
    if (uri.empty())
        throw std::runtime_error(
            std::string("A ") + imageKind +
            " texture references an image without an external URI");
    if (uri.rfind("data:", 0) == 0 || uri.find("://") != std::string::npos)
        throw std::runtime_error(
            "The sample supports external relative image URIs only: " + uri);
    if (uri.find('?') != std::string::npos || uri.find('#') != std::string::npos)
        throw std::runtime_error("Query strings and fragments are not supported in glTF image URIs: " + uri);

    const fs::path relative = fs::u8path(decodeUriPath(uri));
    if (relative.is_absolute() || relative.has_root_name() || relative.has_root_directory())
        throw std::runtime_error(
            std::string("A ") + imageKind +
            " image URI must be relative to its GLB/glTF: " + uri);

    std::error_code ec;
    const fs::path candidate = sourcePath.parent_path() / relative;
    if (!fs::is_regular_file(candidate, ec) || ec)
        throw std::runtime_error(
            std::string("Cannot resolve external ") + imageKind +
            " image relative to GLB/glTF: " + candidate.u8string());
    const fs::path canonical = fs::weakly_canonical(candidate, ec);
    if (ec)
        throw std::runtime_error(
            std::string("Cannot canonicalize external ") + imageKind +
            " image: " + candidate.u8string());
    return canonical.u8string();
}


struct GltfModel : sample_utilities::gltf::GltfModel
{
    std::vector<Material> materials;
    std::vector<Sampler> samplers;
    std::vector<Image> images;
    std::vector<Texture> textures;
    std::size_t normalMappedPrimitiveCount = 0;
    std::size_t mixedTangentTriangleCount = 0;
};


// Embedded image payloads use strict base64: malformed padding and truncated
// quartets must not silently produce a different image from the authored URI.
static std::vector<std::uint8_t> decodeImageBase64(const std::string& text)
{
    if (text.empty() || text.size() % 4u != 0u)
        throw std::runtime_error("Embedded image base64 has an invalid length");
    const auto digit = [](unsigned char c) -> int
    {
        if (c >= 'A' && c <= 'Z') return c - 'A';
        if (c >= 'a' && c <= 'z') return c - 'a' + 26;
        if (c >= '0' && c <= '9') return c - '0' + 52;
        if (c == '+') return 62;
        if (c == '/') return 63;
        return -1;
    };
    std::vector<std::uint8_t> result;
    result.reserve(text.size() / 4u * 3u);
    for (std::size_t i = 0; i < text.size(); i += 4u)
    {
        const int a = digit(text[i]), b = digit(text[i + 1]);
        const int c = text[i + 2] == '=' ? 0 : digit(text[i + 2]);
        const int d = text[i + 3] == '=' ? 0 : digit(text[i + 3]);
        const bool padC = text[i + 2] == '=', padD = text[i + 3] == '=';
        if (a < 0 || b < 0 || c < 0 || d < 0 || (padC && !padD) ||
            ((padC || padD) && i + 4u != text.size()) ||
            (padC && (b & 15) != 0) || (padD && !padC && (c & 3) != 0))
            throw std::runtime_error("Embedded image base64 contains invalid data or padding");
        result.push_back(static_cast<std::uint8_t>((a << 2) | (b >> 4)));
        if (!padC) result.push_back(static_cast<std::uint8_t>((b << 4) | (c >> 2)));
        if (!padD) result.push_back(static_cast<std::uint8_t>((c << 6) | d));
    }
    return result;
}

static GltfModel parseGltfOrGlb(
    const fs::path& path,
    const StartupProgressCallback& progress,
    AssetLoadPolicy policy,
    bool materialsOnly = false,
    bool allowMissingTextures = false)
{
    reportStartupProgress(progress, 0.0f, "Loading GLB: reading container");
    GltfModel model;
    model.sourcePath = path;
    const bool qualifyNormalMaps = policy == AssetLoadPolicy::Dxr;
    std::string jsonText;
    std::vector<std::uint8_t> glbBin;
    const std::vector<std::uint8_t> fileData = readBinaryFile(
        path,
        mapStartupProgress(progress, 0.0f, 0.08f));
    reportStartupProgress(progress, 0.08f, "Loading GLB: decoding container chunks");
    if (fileData.size() >= 12 && readLE32(fileData, 0) == 0x46546c67u)
    {
        const std::uint32_t version = readLE32(fileData, 4);
        if (version != 2) throw std::runtime_error("Only GLB version 2 is supported");
        if (readLE32(fileData, 8) != fileData.size())
            throw std::runtime_error("GLB declared length does not match file size");
        bool sawJson = false, sawBin = false;
        std::size_t off = 12;
        while (off < fileData.size())
        {
            if (fileData.size() - off < 8)
                throw std::runtime_error("Truncated GLB chunk header");
            const std::uint32_t chunkLen = readLE32(fileData, off);
            const std::uint32_t chunkType = readLE32(fileData, off + 4);
            off += 8;
            if (chunkLen > fileData.size() - off || (chunkLen & 3u) != 0u)
                throw std::runtime_error("GLB chunk exceeds file size or is not four-byte aligned");
            if (!sawJson && chunkType != 0x4e4f534au)
                throw std::runtime_error("GLB JSON chunk must come first");
            if (chunkType == 0x4e4f534au)
            {
                if (sawJson) throw std::runtime_error("Duplicate GLB JSON chunk");
                sawJson = true;
                jsonText.assign(reinterpret_cast<const char*>(fileData.data() + off), reinterpret_cast<const char*>(fileData.data() + off + chunkLen));
            }
            else if (chunkType == 0x004e4942u)
            {
                if (sawBin) throw std::runtime_error("Duplicate GLB BIN chunk");
                sawBin = true;
                glbBin.assign(fileData.begin() + static_cast<std::ptrdiff_t>(off), fileData.begin() + static_cast<std::ptrdiff_t>(off + chunkLen));
            }
            off += chunkLen;
        }
        if (jsonText.empty()) throw std::runtime_error("GLB missing JSON chunk");
    }
    else
    {
        jsonText.assign(reinterpret_cast<const char*>(fileData.data()), reinterpret_cast<const char*>(fileData.data() + fileData.size()));
    }

    reportStartupProgress(progress, 0.14f, "Loading GLB: parsing JSON metadata");
    model.root = JsonParser(
        std::move(jsonText),
        mapStartupProgress(progress, 0.14f, 0.24f)).parse();
    reportStartupProgress(progress, 0.24f, "Loading GLB: reading buffers and accessors");
    const fs::path baseDir = path.parent_path();

    if (const Json* buffers = model.root.get("buffers"))
    {
        if (!buffers->isArray())
            throw std::runtime_error("glTF buffers must be an array");
        // A materials-only source must not depend on unrelated geometry files.
        // Keep buffer numbering, but load only buffers reached by image views.
        std::vector<bool> imageBuffers(buffers->arrayValue.size(), false);
        if (materialsOnly)
        {
            const Json* views = model.root.get("bufferViews");
            const Json* images = model.root.get("images");
            if (views && views->isArray() && images && images->isArray())
                for (const Json& image : images->arrayValue)
                {
                    const int view = checkedIndex(image, "bufferView", -1);
                    if (view < 0 || static_cast<std::size_t>(view) >= views->arrayValue.size()) continue;
                    const int buffer = checkedIndex(views->arrayValue[static_cast<std::size_t>(view)], "buffer", -1);
                    if (buffer >= 0 && static_cast<std::size_t>(buffer) < imageBuffers.size())
                        imageBuffers[static_cast<std::size_t>(buffer)] = true;
                }
        }
        for (std::size_t i = 0; i < buffers->arrayValue.size(); ++i)
        {
            const Json& jb = buffers->arrayValue[i];
            if (!jb.isObject()) throw std::runtime_error("glTF buffer entry must be an object");
            Buffer b;
            b.uri = jb.stringOr("uri", "");
            if (materialsOnly && !imageBuffers[i])
            {
                b.declaredLength = checkedSize(jb, "byteLength", 0);
                model.buffers.push_back(std::move(b));
                continue;
            }
            if (b.uri.empty())
            {
                if (glbBin.empty()) throw std::runtime_error("Buffer without uri requires GLB BIN chunk");
                b.data = glbBin;
            }
            else if (b.uri.rfind("data:", 0) == 0)
            {
                const std::size_t comma = b.uri.find(',');
                if (comma == std::string::npos) throw std::runtime_error("Malformed data URI");
                if (policy == AssetLoadPolicy::Vulkan)
                {
                    const std::string header = b.uri.substr(0, comma);
                    if (header.size() < 7u || header.compare(header.size() - 7u, 7u, ";base64") != 0)
                        throw std::runtime_error("glTF buffer data URI must use base64 encoding");
                    b.data = decodeImageBase64(decodeUriPath(b.uri.substr(comma + 1u)));
                }
                else b.data = decodeBase64(b.uri.substr(comma + 1));
            }
            else
            {
                const float bufferBegin = 0.24f + 0.12f *
                    static_cast<float>(i) /
                    static_cast<float>(buffers->arrayValue.size());
                const float bufferEnd = 0.24f + 0.12f *
                    static_cast<float>(i + 1u) /
                    static_cast<float>(buffers->arrayValue.size());
                b.data = readBinaryFile(
                    baseDir / fs::u8path(decodeUriPath(b.uri)),
                    mapStartupProgress(progress, bufferBegin, bufferEnd));
            }
            b.declaredLength = checkedSize(jb, "byteLength", b.data.size());
            if (b.declaredLength > b.data.size())
                throw std::runtime_error("glTF buffer byteLength exceeds available bytes");
            model.buffers.push_back(std::move(b));
        }
    }
    if (const Json* bvs = model.root.get("bufferViews"))
    {
        if (!bvs->isArray()) throw std::runtime_error("glTF bufferViews must be an array");
        for (const Json& jv : bvs->arrayValue)
        {
            if (!jv.isObject()) throw std::runtime_error("glTF bufferView entry must be an object");
            BufferView bv;
            bv.buffer = checkedIndex(jv, "buffer", -1);
            bv.byteOffset = checkedSize(jv, "byteOffset", 0);
            bv.byteLength = checkedSize(jv, "byteLength", 0);
            bv.byteStride = checkedSize(jv, "byteStride", 0);
            model.bufferViews.push_back(bv);
        }
    }
    if (const Json* accs = materialsOnly ? nullptr : model.root.get("accessors"))
    {
        for (const Json& ja : accs->arrayValue)
        {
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

    reportStartupProgress(progress, 0.38f, "Loading GLB: reading materials and texture bindings");

    if (const Json* samplers = model.root.get("samplers"))
    {
        if (!samplers->isArray())
            throw std::runtime_error("glTF samplers must be an array");
        model.samplers.reserve(samplers->arrayValue.size());
        for (const Json& js : samplers->arrayValue)
        {
            if (!js.isObject())
                throw std::runtime_error("glTF sampler entry must be an object");
            Sampler sampler;
            sampler.magFilter = policy == AssetLoadPolicy::Vulkan
                ? checkedIndex(js, "magFilter", -1) : js.intOr("magFilter", -1);
            sampler.minFilter = policy == AssetLoadPolicy::Vulkan
                ? checkedIndex(js, "minFilter", -1) : js.intOr("minFilter", -1);
            sampler.wrapS = policy == AssetLoadPolicy::Vulkan
                ? checkedIndex(js, "wrapS", 10497) : js.intOr("wrapS", 10497);
            sampler.wrapT = policy == AssetLoadPolicy::Vulkan
                ? checkedIndex(js, "wrapT", 10497) : js.intOr("wrapT", 10497);
            model.samplers.push_back(sampler);
        }
    }

    if (const Json* images = model.root.get("images"))
    {
        if (!images->isArray())
            throw std::runtime_error("glTF images must be an array");
        model.images.reserve(images->arrayValue.size());
        for (const Json& ji : images->arrayValue)
        {
            if (!ji.isObject())
                throw std::runtime_error("glTF image entry must be an object");
            Image image;
            image.name = ji.stringOr("name", "");
            image.uri = ji.stringOr("uri", "");
            image.mimeType = ji.stringOr("mimeType", "");
            image.hasBufferView = ji.get("bufferView") != nullptr;
            image.bufferView = checkedIndex(ji, "bufferView", -1);
            model.images.push_back(std::move(image));
        }
    }

    if (const Json* textures = model.root.get("textures"))
    {
        if (!textures->isArray())
            throw std::runtime_error("glTF textures must be an array");
        model.textures.reserve(textures->arrayValue.size());
        for (const Json& jt : textures->arrayValue)
        {
            if (!jt.isObject())
                throw std::runtime_error("glTF texture entry must be an object");
            Texture texture;
            texture.name = jt.stringOr("name", "");
            texture.sampler = policy == AssetLoadPolicy::Vulkan
                ? checkedIndex(jt, "sampler", -1) : jt.intOr("sampler", -1);
            texture.source = policy == AssetLoadPolicy::Vulkan
                ? checkedIndex(jt, "source", -1) : jt.intOr("source", -1);
            model.textures.push_back(std::move(texture));
        }
    }

    if (const Json* materials = model.root.get("materials"))
    {
        if (!materials->isArray())
            throw std::runtime_error("glTF materials must be an array");
        model.materials.reserve(materials->arrayValue.size());
        for (const Json& jm : materials->arrayValue)
        {
            if (!jm.isObject())
                throw std::runtime_error("glTF material entry must be an object");

            Material material;
            material.name = jm.stringOr("name", "");
            material.doubleSided = jm.boolOr("doubleSided", false);
            material.emissiveFactor = parseColorFactor(
                jm.get("emissiveFactor"), material.emissiveFactor,
                3u, "glTF emissiveFactor", true);
            material.alphaCutoff = finiteFloat(
                jm.numberOr("alphaCutoff", 0.5), "glTF material alphaCutoff");

            if (const Json* normalTexture = jm.get("normalTexture"))
            {
                if (!normalTexture->isObject())
                    throw std::runtime_error("glTF material normalTexture must be an object");
                material.normalTexture = policy == AssetLoadPolicy::Vulkan
                    ? checkedIndex(*normalTexture, "index", -1) : normalTexture->intOr("index", -1);
                material.normalTexCoord = policy == AssetLoadPolicy::Vulkan
                    ? checkedIndex(*normalTexture, "texCoord", 0) : normalTexture->intOr("texCoord", 0);
                material.normalScale = finiteFloat(
                    normalTexture->numberOr("scale", 1.0),
                    "glTF normalTexture.scale");
                if (material.normalTexture < 0 ||
                    static_cast<std::size_t>(material.normalTexture) >= model.textures.size())
                {
                    throw std::runtime_error(
                        "glTF material normalTexture.index is outside textures[]");
                }
                if (qualifyNormalMaps && material.normalTexCoord != 0)
                {
                    throw std::runtime_error(
                        "The skinned tet-cage sample loader currently supports normalTexture.texCoord 0 only");
                }
            }

            const std::string alphaMode = jm.stringOr("alphaMode", "OPAQUE");
            if (alphaMode == "OPAQUE") material.alphaMode = AlphaMode::Opaque;
            else if (alphaMode == "MASK") material.alphaMode = AlphaMode::Mask;
            else if (alphaMode == "BLEND") material.alphaMode = AlphaMode::Blend;
            else throw std::runtime_error("Unsupported glTF material alphaMode: " + alphaMode);

            if (const Json* pbr = jm.get("pbrMetallicRoughness"))
            {
                if (!pbr->isObject())
                    throw std::runtime_error("glTF pbrMetallicRoughness must be an object");
                material.baseColorFactor = parseColorFactor(
                    pbr->get("baseColorFactor"), material.baseColorFactor,
                    4u, "glTF baseColorFactor", false);
                material.metallicFactor = std::clamp(
                    finiteFloat(pbr->numberOr("metallicFactor", 1.0),
                                "glTF metallicFactor"),
                    0.0f, 1.0f);
                material.roughnessFactor = std::clamp(
                    finiteFloat(pbr->numberOr("roughnessFactor", 1.0),
                                "glTF roughnessFactor"),
                    0.0f, 1.0f);
                if (const Json* baseColorTexture = pbr->get("baseColorTexture"))
                {
                    if (!baseColorTexture->isObject())
                        throw std::runtime_error(
                            "glTF material baseColorTexture must be an object");
                    material.baseColorTexture = policy == AssetLoadPolicy::Vulkan
                        ? checkedIndex(*baseColorTexture, "index", -1)
                        : baseColorTexture->intOr("index", -1);
                    material.baseColorTexCoord = policy == AssetLoadPolicy::Vulkan
                        ? checkedIndex(*baseColorTexture, "texCoord", 0)
                        : baseColorTexture->intOr("texCoord", 0);
                    if (policy == AssetLoadPolicy::Vulkan && material.baseColorTexture < 0)
                        throw std::runtime_error("glTF baseColorTexture requires an index");
                }
                material.metallicRoughnessTexture = textureIndex(
                    pbr->get("metallicRoughnessTexture"));
            }

            if (const Json* extensions = jm.get("extensions"))
            {
                if (!extensions->isObject())
                    throw std::runtime_error("glTF material extensions must be an object");
                if (const Json* specular = extensions->get("KHR_materials_specular"))
                {
                    if (!specular->isObject())
                        throw std::runtime_error("KHR_materials_specular must be an object");
                    material.specularFactor = std::clamp(
                        finiteFloat(specular->numberOr("specularFactor", 1.0),
                                    "KHR_materials_specular.specularFactor"),
                        0.0f, 1.0f);
                    material.specularColorFactor = parseColorFactor(
                        specular->get("specularColorFactor"),
                        material.specularColorFactor,
                        3u,
                        "KHR_materials_specular.specularColorFactor",
                        true);
                    material.specularTexture = textureIndex(
                        specular->get("specularTexture"));
                    material.specularColorTexture = textureIndex(
                        specular->get("specularColorTexture"));
                }
                if (const Json* ior = extensions->get("KHR_materials_ior"))
                {
                    if (!ior->isObject())
                        throw std::runtime_error("KHR_materials_ior must be an object");
                    material.ior = finiteFloat(
                        ior->numberOr("ior", 1.5), "KHR_materials_ior.ior");
                    if (material.ior < 0.0f ||
                        (material.ior > 0.0f && material.ior < 1.0f))
                    {
                        throw std::runtime_error(
                            "KHR_materials_ior.ior must be 0 or at least 1");
                    }
                }
            }

            model.materials.push_back(std::move(material));
        }
    }

    if (materialsOnly)
    {
        reportStartupProgress(progress, 1.0f, "GLB material metadata loaded without skeletal playback");
        return model;
    }

    // Explicit geometry/animation smoke policy: omit only absent external
    // images. Malformed indices, unsupported URI schemes and existing images
    // keep their normal validation paths. Never alter the source glTF.
    if (allowMissingTextures)
    {
        const auto absent = [&](int index)
        {
            if (index < 0 || static_cast<std::size_t>(index) >= model.textures.size()) return false;
            const int source = model.textures[static_cast<std::size_t>(index)].source;
            if (source < 0 || static_cast<std::size_t>(source) >= model.images.size()) return false;
            const auto& uri = model.images[static_cast<std::size_t>(source)].uri;
            if (uri.empty() || uri.find(':') != std::string::npos || uri.find('?') != std::string::npos || uri.find('#') != std::string::npos) return false;
            const auto imagePath = fs::u8path(decodeUriPath(uri));
            if (imagePath.is_absolute()) return false;
            if (fs::exists(path.parent_path() / imagePath)) return false;
            std::clog << "Missing external texture omitted by explicit policy: " << uri << '\n';
            return true;
        };
        for (auto& material : model.materials)
        {
            if (absent(material.normalTexture)) material.normalTexture = -1;
            if (absent(material.baseColorTexture)) material.baseColorTexture = -1;
        }
    }

    // Resolve and qualify only images reached through a material normalTexture.
    // Unrelated texture slots remain metadata and do not make the current
    // normal-map-only image path reject otherwise renderable assets.
    for (const Material& material : model.materials)
    {
        if (!qualifyNormalMaps || material.normalTexture < 0) continue;
        const Texture& texture = model.textures[
            static_cast<std::size_t>(material.normalTexture)];
        if (texture.sampler < 0 ||
            static_cast<std::size_t>(texture.sampler) >= model.samplers.size())
        {
            throw std::runtime_error(
                "Normal textures require an explicit glTF sampler with LINEAR "
                "magnification, LINEAR_MIPMAP_LINEAR minification, and REPEAT S/T");
        }
        const Sampler sampler =
            model.samplers[static_cast<std::size_t>(texture.sampler)];
        if (sampler.magFilter != 9729 || sampler.minFilter != 9987 ||
            sampler.wrapS != 10497 || sampler.wrapT != 10497)
        {
            throw std::runtime_error(
                "Normal textures require glTF LINEAR magnification, "
                "LINEAR_MIPMAP_LINEAR minification, and REPEAT S/T");
        }
        if (texture.source < 0 ||
            static_cast<std::size_t>(texture.source) >= model.images.size())
        {
            throw std::runtime_error(
                "A normal texture's source index is outside glTF images[]");
        }
        Image& image = model.images[static_cast<std::size_t>(texture.source)];
        if (image.resolvedPath.empty())
            image.resolvedPath = resolveExternalImageUri(
                path, image.uri, "normal-map");
    }

    reportStartupProgress(progress, 0.56f, "Loading GLB: reading mesh primitives");

    if (const Json* meshes = model.root.get("meshes"))
    {
        for (const Json& jm : meshes->arrayValue)
        {
            Mesh mesh;
            if (const Json* prims = jm.get("primitives"))
            {
                for (const Json& jp : prims->arrayValue)
                {
                    Primitive p;
                    p.indices = jp.intOr("indices", -1);
                    p.material = jp.intOr("material", -1);
                    p.mode = jp.intOr("mode", 4);
                    if (const Json* attrs = jp.get("attributes"))
                    {
                        for (const auto& kv : attrs->objectValue)
                            if (kv.second.isNumber()) p.attributes[kv.first] = static_cast<int>(std::llround(kv.second.numberValue));
                    }
                    if (p.material < -1 ||
                        (p.material >= 0 &&
                         static_cast<std::size_t>(p.material) >= model.materials.size()))
                    {
                        throw std::runtime_error(
                            "glTF primitive material index is outside materials[]");
                    }
                    mesh.primitives.push_back(std::move(p));
                }
            }
            model.meshes.push_back(std::move(mesh));
        }
    }

    // Qualify only primitives that actually reference a normal-mapped
    // material. Materials without normalTexture do not require UV/tangent streams.
    std::size_t primitiveCount = 0u;
    for (const Mesh& mesh : model.meshes)
        primitiveCount += mesh.primitives.size();
    std::size_t processedPrimitiveCount = 0u;
    AccessorReader normalReader(model);
    reportStartupProgress(
        progress,
        0.66f,
        "Loading GLB: validating normal-map UVs and tangents");
    for (const Mesh& mesh : model.meshes)
    {
        if (!qualifyNormalMaps) break;
        for (const Primitive& primitive : mesh.primitives)
        {
            if ((processedPrimitiveCount & 15u) == 0u)
            {
                const float fraction = primitiveCount == 0u
                    ? 1.0f
                    : static_cast<float>(processedPrimitiveCount) /
                        static_cast<float>(primitiveCount);
                reportStartupProgress(
                    progress,
                    0.66f + 0.32f * fraction,
                    "Loading GLB: validating normal-map UVs and tangents");
            }
            ++processedPrimitiveCount;
            if (primitive.material < 0 ||
                static_cast<std::size_t>(primitive.material) >= model.materials.size() ||
                model.materials[static_cast<std::size_t>(primitive.material)].normalTexture < 0)
            {
                continue;
            }
            ++model.normalMappedPrimitiveCount;
            if (primitive.mode != 4)
                throw std::runtime_error("A normal-mapped glTF primitive is not TRIANGLES mode");

            const auto position = primitive.attributes.find("POSITION");
            const auto normal = primitive.attributes.find("NORMAL");
            const auto uv = primitive.attributes.find("TEXCOORD_0");
            const auto tangent = primitive.attributes.find("TANGENT");
            if (position == primitive.attributes.end() ||
                normal == primitive.attributes.end() ||
                uv == primitive.attributes.end() ||
                tangent == primitive.attributes.end())
            {
                throw std::runtime_error(
                    "A normal-mapped glTF primitive must provide POSITION, NORMAL, TEXCOORD_0, and TANGENT");
            }

            auto requireFloatAccessor = [&](int accessorIndex,
                                            const char* type,
                                            const char* semantic) -> const Accessor&
            {
                if (accessorIndex < 0 ||
                    static_cast<std::size_t>(accessorIndex) >= model.accessors.size())
                {
                    throw std::runtime_error(
                        std::string("Normal-mapped primitive has an invalid ") + semantic + " accessor");
                }
                const Accessor& accessor = model.accessors[static_cast<std::size_t>(accessorIndex)];
                if (accessor.componentType != 5126 || accessor.type != type)
                {
                    throw std::runtime_error(
                        std::string("Normal-mapped primitive ") + semantic +
                        " must use FLOAT/" + type);
                }
                return accessor;
            };

            const Accessor& positionAccessor =
                requireFloatAccessor(position->second, "VEC3", "POSITION");
            const Accessor& normalAccessor =
                requireFloatAccessor(normal->second, "VEC3", "NORMAL");
            const Accessor& uvAccessor =
                requireFloatAccessor(uv->second, "VEC2", "TEXCOORD_0");
            const Accessor& tangentAccessor =
                requireFloatAccessor(tangent->second, "VEC4", "TANGENT");
            if (normalAccessor.count != positionAccessor.count ||
                uvAccessor.count != positionAccessor.count ||
                tangentAccessor.count != positionAccessor.count)
            {
                throw std::runtime_error(
                    "Normal-mapped primitive attribute counts do not match POSITION");
            }

            std::vector<int> tangentSigns(positionAccessor.count, 1);
            for (std::size_t vertex = 0u; vertex < positionAccessor.count; ++vertex)
            {
                const Vec3 n = normalReader.readVec3(normal->second, vertex);
                const SkinningAsset::Vec4 t =
                    normalReader.readVec4(tangent->second, vertex);
                const double u = normalReader.readComponent(uv->second, vertex, 0);
                const double v = normalReader.readComponent(uv->second, vertex, 1);
                if (!std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z) ||
                    !std::isfinite(t.x) || !std::isfinite(t.y) ||
                    !std::isfinite(t.z) || !std::isfinite(t.w) ||
                    !std::isfinite(u) || !std::isfinite(v))
                {
                    throw std::runtime_error(
                        "Normal-mapped primitive contains a non-finite NORMAL, TEXCOORD_0, or TANGENT");
                }
                if (std::fabs(std::fabs(t.w) - 1.0f) > 1.0e-4f)
                    throw std::runtime_error(
                        "Normal-mapped primitive TANGENT.w must be approximately +1 or -1");
                tangentSigns[vertex] = t.w < 0.0f ? -1 : 1;
            }

            const std::size_t cornerCount = primitive.indices >= 0
                ? normalReader.accessorCount(primitive.indices)
                : positionAccessor.count;
            if (cornerCount % 3u != 0u)
                throw std::runtime_error("Normal-mapped TRIANGLES primitive index count is not divisible by three");
            for (std::size_t triangle = 0u; triangle < cornerCount / 3u; ++triangle)
            {
                int signs[3] = {};
                for (int corner = 0; corner < 3; ++corner)
                {
                    const std::size_t cornerIndex = triangle * 3u +
                        static_cast<std::size_t>(corner);
                    const std::uint32_t vertex = primitive.indices >= 0
                        ? normalReader.readIndex(primitive.indices, cornerIndex)
                        : static_cast<std::uint32_t>(cornerIndex);
                    if (static_cast<std::size_t>(vertex) >= positionAccessor.count)
                        throw std::runtime_error("Normal-mapped primitive index is outside its vertex streams");
                    signs[corner] = tangentSigns[static_cast<std::size_t>(vertex)];
                }
                if (signs[0] != signs[1] || signs[0] != signs[2])
                    ++model.mixedTangentTriangleCount;
            }
        }
    }
    reportStartupProgress(progress, 1.0f, "GLB mesh and material data loaded");
    return model;
}


static void collectSourceVerticesForSelectedSkin(
    const GltfModel& model,
    SkinningAsset& asset,
    const StartupProgressCallback& progress)
{
    AccessorReader reader(model);
    asset.m_sourceVertices.clear();
    std::size_t sourceVertexCount = 0u;
    for (const SkinningAsset::Node& node : asset.m_nodes)
    {
        if (node.mesh < 0 || node.mesh >= static_cast<int>(model.meshes.size())) continue;
        if (asset.m_selectedSkin >= 0 && node.skin != asset.m_selectedSkin) continue;
        for (const Primitive& primitive : model.meshes[static_cast<std::size_t>(node.mesh)].primitives)
        {
            if (primitive.mode != 4) continue;
            const auto position = primitive.attributes.find("POSITION");
            if (position != primitive.attributes.end())
                sourceVertexCount += reader.accessorCount(position->second);
        }
    }
    std::size_t processedSourceVertices = 0u;
    reportStartupProgress(progress, 0.0f, "Loading GLB: collecting skinned source vertices");
    for (std::size_t nodeIndex = 0; nodeIndex < asset.m_nodes.size(); ++nodeIndex)
    {
        const SkinningAsset::Node& node = asset.m_nodes[nodeIndex];
        if (node.mesh < 0 || node.mesh >= static_cast<int>(model.meshes.size())) continue;
        if (asset.m_selectedSkin >= 0 && node.skin != asset.m_selectedSkin) continue;
        const Mesh& mesh = model.meshes[static_cast<std::size_t>(node.mesh)];
        for (const Primitive& prim : mesh.primitives)
        {
            if (prim.mode != 4) continue;
            const auto posIt = prim.attributes.find("POSITION");
            if (posIt == prim.attributes.end()) continue;
            const std::size_t count = reader.accessorCount(posIt->second);
            for (std::size_t vi = 0; vi < count; ++vi)
            {
                if ((processedSourceVertices & 4095u) == 0u)
                {
                    const float fraction = sourceVertexCount == 0u
                        ? 1.0f
                        : static_cast<float>(processedSourceVertices) /
                            static_cast<float>(sourceVertexCount);
                    reportStartupProgress(
                        progress,
                        fraction,
                        "Loading GLB: collecting skinned source vertices");
                }
                SourceVertex v;
                v.position = reader.readVec3(posIt->second, vi);
                v.influences = readInfluences(reader, prim, static_cast<std::uint32_t>(vi));
                asset.m_sourceVertices.push_back(std::move(v));
                ++processedSourceVertices;
            }
        }
    }
    if (asset.m_sourceVertices.empty())
    {
        throw std::runtime_error("No source vertices found for selected glTF skin. The cage and GLB may not use the same skin/mesh.");
    }
    reportStartupProgress(progress, 1.0f, "GLB skinned source vertices loaded");
}


} // namespace

SkinningAsset::SkinningAsset() = default;

std::string resolveExternalBaseColorImagePath(
    const std::string& sourcePath,
    const std::string& uri)
{
    return resolveExternalImageUri(
        fs::u8path(sourcePath), uri, "base-color");
}

static void copyMaterialMetadata(
    const GltfModel& model, const std::string& path, MaterialAsset& asset)
{
    std::error_code error;
    const fs::path canonical = fs::weakly_canonical(fs::u8path(path), error);
    asset.m_sourcePath = error ? fs::absolute(fs::u8path(path)).lexically_normal().u8string()
                              : canonical.u8string();
    asset.m_materials = model.materials;
    asset.m_samplers = model.samplers;
    asset.m_images = model.images;
    asset.m_textures = model.textures;
}

MaterialAsset loadMaterialAsset(const std::string& path, const StartupProgressCallback& progress)
{
    if (path.empty()) return {};
    GltfModel model = parseGltfOrGlb(fs::u8path(path), progress, AssetLoadPolicy::Vulkan, true);
    MaterialAsset asset;
    copyMaterialMetadata(model, path, asset);
    asset.m_modelStorage = std::make_shared<GltfModel>(std::move(model));
    return asset;
}

ImageSource resolveBaseColorImageSource(const MaterialAsset& asset, std::size_t imageIndex)
{
    if (imageIndex >= asset.images().size())
        throw std::runtime_error("Base-color image index is outside glTF images[]");
    const Image& image = asset.images()[imageIndex];
    ImageSource result;
    result.label = asset.sourcePath() + " images[" + std::to_string(imageIndex) + "]";
    result.mimeType = image.mimeType;
    if (!image.uri.empty() && image.hasBufferView)
        throw std::runtime_error("Image must not specify both uri and bufferView: " + result.label);
    if (!image.uri.empty() && image.uri.rfind("data:", 0) != 0)
    {
        result.externalPath = image.resolvedPath.empty()
            ? resolveExternalBaseColorImagePath(asset.sourcePath(), image.uri) : image.resolvedPath;
        result.label = result.externalPath;
        return result;
    }
    if (!image.uri.empty())
    {
        const auto comma = image.uri.find(',');
        const auto header = image.uri.substr(0, comma);
        std::string uriMime;
        if (header == "data:image/png;base64") uriMime = "image/png";
        else if (header == "data:image/jpeg;base64") uriMime = "image/jpeg";
        else throw std::runtime_error("Embedded images require PNG/JPEG base64 data URIs: " + result.label);
        if (comma == std::string::npos || (!result.mimeType.empty() && result.mimeType != uriMime))
            throw std::runtime_error("Embedded image URI/MIME mismatch: " + result.label);
        result.mimeType = uriMime;
        try { result.encodedBytes = decodeImageBase64(decodeUriPath(image.uri.substr(comma + 1u))); }
        catch (const std::exception& error)
        {
            throw std::runtime_error(result.label + ": " + error.what());
        }
    }
    else
    {
        if (!image.hasBufferView || image.bufferView < 0 || !asset.m_modelStorage)
            throw std::runtime_error("Image has no supported uri or bufferView: " + result.label);
        const auto& model = *std::static_pointer_cast<const GltfModel>(asset.m_modelStorage);
        if (static_cast<std::size_t>(image.bufferView) >= model.bufferViews.size())
            throw std::runtime_error("Image bufferView index is outside bufferViews[]: " + result.label);
        const auto& view = model.bufferViews[static_cast<std::size_t>(image.bufferView)];
        if (view.buffer < 0 || static_cast<std::size_t>(view.buffer) >= model.buffers.size())
            throw std::runtime_error("Image bufferView references an invalid buffer: " + result.label);
        const auto& buffer = model.buffers[static_cast<std::size_t>(view.buffer)];
        if (buffer.declaredLength > buffer.data.size() ||
            view.byteStride != 0 || view.byteLength == 0 || view.byteOffset > buffer.declaredLength ||
            view.byteLength > buffer.declaredLength - view.byteOffset)
            throw std::runtime_error("Image bufferView byte range is invalid: " + result.label);
        if (result.mimeType != "image/png" && result.mimeType != "image/jpeg")
            throw std::runtime_error("Embedded bufferView images require PNG/JPEG mimeType: " + result.label);
        result.encodedBytes.assign(buffer.data.begin() + static_cast<std::ptrdiff_t>(view.byteOffset),
            buffer.data.begin() + static_cast<std::ptrdiff_t>(view.byteOffset + view.byteLength));
    }
    if (result.encodedBytes.empty() || result.encodedBytes.size() > std::numeric_limits<std::uint32_t>::max())
        throw std::runtime_error("Embedded image size is empty or exceeds the WIC stream limit: " + result.label);
    const auto& bytes = result.encodedBytes;
    const std::uint8_t png[] = {137,80,78,71,13,10,26,10};
    const bool isPng = bytes.size() >= sizeof(png) && std::equal(std::begin(png), std::end(png), bytes.begin());
    const bool isJpeg = bytes.size() >= 3 && bytes[0] == 0xff && bytes[1] == 0xd8 && bytes[2] == 0xff;
    if ((result.mimeType == "image/png" && !isPng) || (result.mimeType == "image/jpeg" && !isJpeg))
        throw std::runtime_error("Embedded image bytes do not match their PNG/JPEG MIME type: " + result.label);
    return result;
}

SkinningAsset loadSkinningAsset(
    const std::string& path,
    int animationIndex,
    const StartupProgressCallback& progress,
    AssetLoadPolicy policy,
    bool allowMissingTextures)
{
    if (path.empty()) return SkinningAsset();
    GltfModel model = parseGltfOrGlb(
        fs::u8path(path),
        mapStartupProgress(progress, 0.0f, 0.66f), policy, false, allowMissingTextures);
    SkinningAsset asset;
    copyMaterialMetadata(model, path, asset);
    asset.m_normalMappedPrimitiveCount = model.normalMappedPrimitiveCount;
    asset.m_mixedTangentTriangleCount = model.mixedTangentTriangleCount;
    reportStartupProgress(progress, 0.67f, "Loading GLB: skeleton and animation tracks");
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

    collectSourceVerticesForSelectedSkin(
        model,
        asset,
        mapStartupProgress(progress, 0.78f, 0.98f));
    asset.m_modelStorage = std::make_shared<GltfModel>(std::move(model));
    asset.m_valid = true;
    reportStartupProgress(progress, 1.0f, "GLB skeletal asset loaded");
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
    auto frame = sample_utilities::gltf::sampleBoneMatrices(model, *this, timeSeconds);
    sample_utilities::applySkinningBinding(m_binding, frame);
    return frame;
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
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Assigning source bone weights to cage vertices");
    std::vector<std::vector<Influence>> result(cageVertices.size());
    if (!asset.valid() || asset.sourceVertices().empty())
    {
        for (auto& r : result) r.push_back({0, 1.0f});
        reportStartupProgress(progress, 1.0f, "Cage bone assignments ready");
        return result;
    }
    SourceVertexKdTree tree(asset.sourceVertices());
    for (std::size_t i = 0; i < cageVertices.size(); ++i)
    {
        if ((i & 255u) == 0u)
        {
            const float fraction = cageVertices.empty()
                ? 1.0f
                : static_cast<float>(i) /
                    static_cast<float>(cageVertices.size());
            reportStartupProgress(
                progress,
                fraction,
                "Assigning source bone weights to cage vertices");
        }
        float d2 = 0.0f;
        const int source = tree.nearest(cageVertices[i], d2);
        if (source >= 0) result[i] = asset.sourceVertices()[static_cast<std::size_t>(source)].influences;
        if (result[i].empty()) result[i].push_back({0, 1.0f});
    }
    reportStartupProgress(progress, 1.0f, "Cage bone assignments ready");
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
           << ", bones=" << asset.boneCount()
           << ", materials=" << asset.materials().size()
           << ", normal-map images=" << static_cast<std::size_t>(std::count_if(
                  asset.images().begin(), asset.images().end(),
                  [](const Image& image) { return !image.resolvedPath.empty(); }))
           << ", normal-mapped primitives=" << asset.normalMappedPrimitiveCount()
           << ", mixed-sign source triangles=" << asset.mixedTangentTriangleCount()
           << ", duration=" << asset.durationSeconds() << "s";
    }
    return os.str();
}

} // namespace GltfSkinning
