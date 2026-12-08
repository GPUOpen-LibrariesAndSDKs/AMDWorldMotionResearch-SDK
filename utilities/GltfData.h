// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared portable glTF buffer, accessor and skeleton records. Sample-specific material metadata and asset validation remain in the respective loaders.

#pragma once
#include "Json.h"
#include "SampleMath.h"
#include <array>
#include <cstring>
#include <filesystem>
#include <limits>
#include <stdexcept>

namespace sample_utilities
{
namespace gltf
{
namespace SampleMath = sample_utilities::math;
using SampleMath::Vec3;
struct TexCoord2 { float u = 0.0f; float v = 0.0f; };

struct Influence
{
    int boneID = 0;
    float weight = 1.0f;
};
struct SourceVertex
{
    SampleMath::Vec3 position;
    std::vector<Influence> influences;
};
struct SkinningAsset
{
    struct Vec4 { float x = 0, y = 0, z = 0, w = 0; };
    struct Quat { float x = 0, y = 0, z = 0, w = 1; };
    struct Mat4 { float m[16] = {}; };
    struct Node
    {
        int mesh = -1;
        int skin = -1;
        std::vector<int> children;
        bool hasMatrix = false;
        Mat4 matrix{};
        SampleMath::Vec3 translation{};
        Quat rotation{};
        SampleMath::Vec3 scale{ 1.0f, 1.0f, 1.0f };
    };
    struct Skin
    {
        int inverseBindMatrices = -1;
        std::vector<int> joints;
        std::vector<Mat4> inverseBind;
    };
    struct AnimationSampler
    {
        int input = -1;
        int output = -1;
        std::string interpolation = "LINEAR";
        std::vector<float> times;
    };
    struct AnimationChannel
    {
        int sampler = -1;
        int targetNode = -1;
        std::string path;
    };
    struct Animation
    {
        std::vector<AnimationSampler> samplers;
        std::vector<AnimationChannel> channels;
        float duration = 0.0f;
    };

};
struct Buffer { std::string uri; std::vector<std::uint8_t> data; std::size_t declaredLength = 0; };
struct BufferView { int buffer = -1; std::size_t byteOffset = 0; std::size_t byteLength = 0; std::size_t byteStride = 0; };
struct Accessor { int bufferView = -1; std::size_t byteOffset = 0; int componentType = 0; std::size_t count = 0; std::string type; bool normalized = false; };
struct Primitive
{
    std::map<std::string, int> attributes;
    int indices = -1;
    int material = -1;
    int mode = 4;
};
struct Mesh { std::vector<Primitive> primitives; };

struct GltfModel
{
    std::filesystem::path sourcePath;
    Json root;
    std::vector<Buffer> buffers;
    std::vector<BufferView> bufferViews;
    std::vector<Accessor> accessors;
    std::vector<Mesh> meshes;
};
inline int componentSizeBytes(int componentType)
{
    switch (componentType)
    {
    case 5120: case 5121: return 1;
    case 5122: case 5123: return 2;
    case 5125: case 5126: return 4;
    default: throw std::runtime_error("Unsupported accessor componentType: " + std::to_string(componentType));
    }
}
inline int componentCountForType(const std::string& type)
{
    if (type == "SCALAR") return 1;
    if (type == "VEC2") return 2;
    if (type == "VEC3") return 3;
    if (type == "VEC4") return 4;
    if (type == "MAT4") return 16;
    throw std::runtime_error("Unsupported accessor type: " + type);
}
class AccessorReader
{
public:
    explicit AccessorReader(const GltfModel& model) : m_model(model) {}

    double readComponent(int accessorIndex, std::size_t index, int component) const
    {
        const Accessor& a = checkedAccessor(accessorIndex);
        const std::uint8_t* p = componentPtr(a, index, component);
        double raw = 0.0;
        switch (a.componentType)
        {
        case 5120: { std::int8_t v; std::memcpy(&v, p, 1); raw = v; break; }
        case 5121: raw = *p; break;
        case 5122: { std::int16_t v; std::memcpy(&v, p, 2); raw = v; break; }
        case 5123: { std::uint16_t v; std::memcpy(&v, p, 2); raw = v; break; }
        case 5125: { std::uint32_t v; std::memcpy(&v, p, 4); raw = v; break; }
        case 5126: { float v; std::memcpy(&v, p, 4); raw = v; break; }
        default: throw std::runtime_error("Unsupported accessor component type");
        }
        if (!a.normalized) return raw;
        switch (a.componentType)
        {
        case 5120: return std::max(raw / 127.0, -1.0);
        case 5121: return raw / 255.0;
        case 5122: return std::max(raw / 32767.0, -1.0);
        case 5123: return raw / 65535.0;
        default: return raw;
        }
    }
    std::uint32_t readUnsignedComponent(int accessorIndex, std::size_t index, int component = 0) const
    {
        const Accessor& a = checkedAccessor(accessorIndex);
        const std::uint8_t* p = componentPtr(a, index, component);
        switch (a.componentType)
        {
        case 5121: return *p;
        case 5123: { std::uint16_t v; std::memcpy(&v, p, 2); return v; }
        case 5125: { std::uint32_t v; std::memcpy(&v, p, 4); return v; }
        case 5120: { std::int8_t v; std::memcpy(&v, p, 1); return static_cast<std::uint32_t>(std::max<int>(0, v)); }
        case 5122: { std::int16_t v; std::memcpy(&v, p, 2); return static_cast<std::uint32_t>(std::max<int>(0, v)); }
        default: throw std::runtime_error("Accessor cannot be read as unsigned integer");
        }
    }
    std::uint32_t readIndex(int accessorIndex, std::size_t index) const { return readUnsignedComponent(accessorIndex, index, 0); }
    TexCoord2 readVec2(int accessorIndex, std::size_t index) const
    {
        return { static_cast<float>(readComponent(accessorIndex, index, 0)),
                 static_cast<float>(readComponent(accessorIndex, index, 1)) };
    }
    Vec3 readVec3(int accessorIndex, std::size_t index) const
    {
        return { static_cast<float>(readComponent(accessorIndex, index, 0)),
                 static_cast<float>(readComponent(accessorIndex, index, 1)),
                 static_cast<float>(readComponent(accessorIndex, index, 2)) };
    }
    SkinningAsset::Vec4 readVec4(int accessorIndex, std::size_t index) const
    {
        return { static_cast<float>(readComponent(accessorIndex, index, 0)),
                 static_cast<float>(readComponent(accessorIndex, index, 1)),
                 static_cast<float>(readComponent(accessorIndex, index, 2)),
                 static_cast<float>(readComponent(accessorIndex, index, 3)) };
    }
    std::array<std::uint32_t, 4> readUVec4(int accessorIndex, std::size_t index) const
    {
        return { readUnsignedComponent(accessorIndex, index, 0), readUnsignedComponent(accessorIndex, index, 1), readUnsignedComponent(accessorIndex, index, 2), readUnsignedComponent(accessorIndex, index, 3) };
    }
    SkinningAsset::Mat4 readMat4(int accessorIndex, std::size_t index) const
    {
        SkinningAsset::Mat4 m;
        for (int i = 0; i < 16; ++i) m.m[i] = static_cast<float>(readComponent(accessorIndex, index, i));
        return m;
    }
    std::size_t accessorCount(int accessorIndex) const { return checkedAccessor(accessorIndex).count; }
    const std::string& accessorType(int accessorIndex) const { return checkedAccessor(accessorIndex).type; }
    int accessorComponentType(int accessorIndex) const { return checkedAccessor(accessorIndex).componentType; }
    bool accessorNormalized(int accessorIndex) const { return checkedAccessor(accessorIndex).normalized; }

private:
    const GltfModel& m_model;
    const Accessor& checkedAccessor(int accessorIndex) const
    {
        if (accessorIndex < 0 || accessorIndex >= static_cast<int>(m_model.accessors.size())) throw std::runtime_error("Accessor index out of range");
        return m_model.accessors[accessorIndex];
    }
    const std::uint8_t* componentPtr(const Accessor& a, std::size_t index, int component) const
    {
        if (index >= a.count) throw std::runtime_error("Accessor read past end");
        if (a.bufferView < 0 || a.bufferView >= static_cast<int>(m_model.bufferViews.size())) throw std::runtime_error("Accessor without supported bufferView");
        const BufferView& bv = m_model.bufferViews[a.bufferView];
        if (bv.buffer < 0 || bv.buffer >= static_cast<int>(m_model.buffers.size())) throw std::runtime_error("BufferView buffer out of range");
        const Buffer& b = m_model.buffers[bv.buffer];
        const int compSize = componentSizeBytes(a.componentType);
        const int compCount = componentCountForType(a.type);
        if (component < 0 || component >= compCount) throw std::runtime_error("Accessor component index out of range");
        const std::size_t stride = bv.byteStride ? bv.byteStride : static_cast<std::size_t>(compSize * compCount);
        const std::size_t off = bv.byteOffset + a.byteOffset + index * stride + static_cast<std::size_t>(component * compSize);
        if (off + static_cast<std::size_t>(compSize) > b.data.size()) throw std::runtime_error("Accessor byte range out of buffer");
        return b.data.data() + off;
    }
};
}
}
