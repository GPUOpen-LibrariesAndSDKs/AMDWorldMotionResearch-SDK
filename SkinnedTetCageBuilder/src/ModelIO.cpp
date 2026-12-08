// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

/*
Sample app IO implementation.

This file demonstrates how an application can prepare SkinnedTetCageAPI inputs:
  - read GLB/glTF buffers, accessors, skins, and animations,
  - collect the authoritative source surface and fixed-stride bone influences,
  - sample bone skinning matrices for adaptive refinement and diagnostics, and
  - write cage, clipped-surface, seam-binding, and direct-error debug outputs.

Production integrations can replace this entire file with their engine-specific
asset pipeline and still use the same header-only API.
*/

#include "pch.h"
#include "../../utilities/OutputDirectories.h"
#include "../../utilities/SkeletonAdaptiveQuality.h"

#include "ModelIO.h"
#include "../../utilities/Json.h"
#include "../../utilities/SkinningBinding.h"

#include <algorithm>
#include <atomic>
#include <array>
#include <cassert>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <map>
#include <memory>
#include <mutex>
#include <numeric>
#include <optional>
#include <queue>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fs = std::filesystem;
using SkinnedTetCageAPI::vec3f;

namespace
{
using sample_utilities::Json;
using sample_utilities::JsonParser;
using sample_utilities::numberArray;
using sample_utilities::decodeBase64;

// Run independent sample-side import work without depending on API internals.
// Each index owns a pre-sized output slot, so scheduling does not affect results.
template <class Fn>
static void sampleParallelFor(
    std::size_t begin,
    std::size_t end,
    int threadCount,
    const Fn& fn,
    std::size_t minItemsPerThread = 128u)
{
    if (threadCount < 0)
    {
        throw std::runtime_error("Thread count must be non-negative. Use 0 for automatic thread count.");
    }
    if (begin >= end)
    {
        return;
    }

    const std::size_t itemCount = end - begin;
    const std::size_t minimumWork = std::max<std::size_t>(1u, minItemsPerThread);
    unsigned int requested = threadCount == 0
        ? std::thread::hardware_concurrency()
        : static_cast<unsigned int>(threadCount);
    if (requested == 0u)
    {
        requested = 1u;
    }

    const std::size_t usefulWorkers = (itemCount + minimumWork - 1u) / minimumWork;
    const unsigned int workerCount = static_cast<unsigned int>(std::max<std::size_t>(
        1u,
        std::min<std::size_t>(requested, std::min(itemCount, usefulWorkers))));
    if (workerCount == 1u)
    {
        for (std::size_t i = begin; i < end; ++i)
        {
            fn(i);
        }
        return;
    }

    const std::size_t targetChunks = static_cast<std::size_t>(workerCount) * 8u;
    const std::size_t chunkSize = std::max<std::size_t>(
        1u,
        (itemCount + targetChunks - 1u) / targetChunks);
    std::atomic<std::size_t> next(begin);
    std::exception_ptr firstException;
    std::mutex exceptionMutex;

    auto worker = [&]()
    {
        for (;;)
        {
            const std::size_t chunkBegin = next.fetch_add(chunkSize, std::memory_order_relaxed);
            if (chunkBegin >= end)
            {
                return;
            }
            const std::size_t chunkEnd = std::min(end, chunkBegin + chunkSize);
            try
            {
                for (std::size_t i = chunkBegin; i < chunkEnd; ++i)
                {
                    fn(i);
                }
            }
            catch (...)
            {
                {
                    std::lock_guard<std::mutex> lock(exceptionMutex);
                    if (!firstException)
                    {
                        firstException = std::current_exception();
                    }
                }
                next.store(end, std::memory_order_relaxed);
                return;
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(workerCount - 1u));
    for (unsigned int i = 1u; i < workerCount; ++i)
    {
        workers.emplace_back(worker);
    }
    worker();
    for (std::thread& thread : workers)
    {
        thread.join();
    }
    if (firstException)
    {
        std::rethrow_exception(firstException);
    }
}

// ------------------------------------------------------------
// Basic math
// ------------------------------------------------------------

// Local double-precision math type used while parsing and evaluating assets.
// The public API uses float storage, but import and skinning computations benefit
// from extra precision before conversion.
struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}

    Vec3 operator+(const Vec3& b) const { return Vec3(x + b.x, y + b.y, z + b.z); }
    Vec3 operator-(const Vec3& b) const { return Vec3(x - b.x, y - b.y, z - b.z); }
    Vec3 operator*(double s) const { return Vec3(x * s, y * s, z * s); }
    Vec3 operator/(double s) const { return Vec3(x / s, y / s, z / s); }
    Vec3& operator+=(const Vec3& b) { x += b.x; y += b.y; z += b.z; return *this; }
    Vec3& operator-=(const Vec3& b) { x -= b.x; y -= b.y; z -= b.z; return *this; }
};

static double dot(const Vec3& a, const Vec3& b) { return a.x*b.x + a.y*b.y + a.z*b.z; }
static Vec3 cross(const Vec3& a, const Vec3& b)
{
    return Vec3(
        a.y*b.z - a.z*b.y,
        a.z*b.x - a.x*b.z,
        a.x*b.y - a.y*b.x);
}
static double lengthSquared(const Vec3& v) { return dot(v, v); }
static double length(const Vec3& v) { return std::sqrt(lengthSquared(v)); }
static Vec3 normalize(const Vec3& v)
{
    const double l = length(v);
    return l > 0.0 ? v / l : Vec3(0.0, 0.0, 0.0);
}
static double clampd(double v, double lo, double hi)
{
    return std::max(lo, std::min(hi, v));
}
struct Vec4
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 0.0;

    Vec4() = default;
    Vec4(double xx, double yy, double zz, double ww) : x(xx), y(yy), z(zz), w(ww) {}
};

// Quaternion utility for sampling glTF node rotations.  LINEAR quaternion
// channels are evaluated by spherical interpolation to avoid rotational speed
// artifacts between animation keys.
struct Quat
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double w = 1.0;
};

static Quat normalize(const Quat& q)
{
    const double l = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (l <= 0.0) return Quat{};
    return Quat{ q.x/l, q.y/l, q.z/l, q.w/l };
}

static Quat slerp(Quat a, Quat b, double t)
{
    a = normalize(a);
    b = normalize(b);
    double cosTheta = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
    if (cosTheta < 0.0)
    {
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
        cosTheta = -cosTheta;
    }
    if (cosTheta > 0.9995)
    {
        Quat r{ a.x + t*(b.x-a.x), a.y + t*(b.y-a.y), a.z + t*(b.z-a.z), a.w + t*(b.w-a.w) };
        return normalize(r);
    }
    const double theta = std::acos(clampd(cosTheta, -1.0, 1.0));
    const double sinTheta = std::sin(theta);
    const double s0 = std::sin((1.0 - t) * theta) / sinTheta;
    const double s1 = std::sin(t * theta) / sinTheta;
    return normalize(Quat{ s0*a.x + s1*b.x, s0*a.y + s1*b.y, s0*a.z + s1*b.z, s0*a.w + s1*b.w });
}

struct Mat4
{
    // Column-major, glTF/OpenGL style. Element = m[column*4 + row].
    double m[16]{};

    static Mat4 identity()
    {
        Mat4 r;
        r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0;
        return r;
    }

    static Mat4 translation(const Vec3& t)
    {
        Mat4 r = identity();
        r.m[12] = t.x;
        r.m[13] = t.y;
        r.m[14] = t.z;
        return r;
    }

    static Mat4 scale(const Vec3& s)
    {
        Mat4 r = identity();
        r.m[0] = s.x;
        r.m[5] = s.y;
        r.m[10] = s.z;
        return r;
    }

    static Mat4 rotation(Quat q)
    {
        q = normalize(q);
        const double x = q.x, y = q.y, z = q.z, w = q.w;
        const double xx = x*x, yy = y*y, zz = z*z;
        const double xy = x*y, xz = x*z, yz = y*z;
        const double wx = w*x, wy = w*y, wz = w*z;

        Mat4 r = identity();
        r.m[0]  = 1.0 - 2.0*(yy + zz);
        r.m[1]  = 2.0*(xy + wz);
        r.m[2]  = 2.0*(xz - wy);

        r.m[4]  = 2.0*(xy - wz);
        r.m[5]  = 1.0 - 2.0*(xx + zz);
        r.m[6]  = 2.0*(yz + wx);

        r.m[8]  = 2.0*(xz + wy);
        r.m[9]  = 2.0*(yz - wx);
        r.m[10] = 1.0 - 2.0*(xx + yy);
        return r;
    }
};

static Mat4 operator*(const Mat4& a, const Mat4& b)
{
    Mat4 r;
    for (int c = 0; c < 4; ++c)
    {
        for (int row = 0; row < 4; ++row)
        {
            double s = 0.0;
            for (int k = 0; k < 4; ++k)
            {
                s += a.m[k*4 + row] * b.m[c*4 + k];
            }
            r.m[c*4 + row] = s;
        }
    }
    return r;
}

static vec3f toApi(const Vec3& p);
static SkinnedTetCageAPI::mat4f toApi(const Mat4& m);

static Mat4 inverseAffine(const Mat4& m)
{
    for (double value : m.m)
        if (!std::isfinite(value)) throw std::runtime_error("glTF binding transform is non-finite");
    if (std::abs(m.m[3]) > 1e-10 || std::abs(m.m[7]) > 1e-10 ||
        std::abs(m.m[11]) > 1e-10 || std::abs(m.m[15] - 1.0) > 1e-10)
        throw std::runtime_error("glTF binding transform must be affine");
    const Vec3 a(m.m[0], m.m[1], m.m[2]);
    const Vec3 b(m.m[4], m.m[5], m.m[6]);
    const Vec3 c(m.m[8], m.m[9], m.m[10]);
    const double determinant = dot(a, cross(b, c));
    const double scale = length(a) * length(b) * length(c);
    if (!(scale > 0.0) || std::abs(determinant) <= scale * 1e-12)
        throw std::runtime_error("glTF binding transform is singular");
    const Vec3 rows[] = { cross(b, c) / determinant, cross(c, a) / determinant,
                         cross(a, b) / determinant };
    Mat4 result = Mat4::identity();
    const Vec3 translation(m.m[12], m.m[13], m.m[14]);
    for (int row = 0; row < 3; ++row)
    {
        result.m[row] = rows[row].x;
        result.m[4 + row] = rows[row].y;
        result.m[8 + row] = rows[row].z;
        result.m[12 + row] = -dot(rows[row], translation);
    }
    return result;
}

static Vec3 transformPoint(const Mat4& m, const Vec3& p)
{
    return Vec3(m.m[0]*p.x + m.m[4]*p.y + m.m[8]*p.z + m.m[12],
                m.m[1]*p.x + m.m[5]*p.y + m.m[9]*p.z + m.m[13],
                m.m[2]*p.x + m.m[6]*p.y + m.m[10]*p.z + m.m[14]);
}

// JSON parsing delegates to utilities/Json.cpp. The following routines handle
// sample-specific file and model loading; the public API has no JSON dependency.

static std::vector<std::uint8_t> readBinaryFile(const fs::path& path)
{
    std::ifstream f(path, std::ios::binary);
    if (!f) throw std::runtime_error("Cannot open file: " + path.string());
    f.seekg(0, std::ios::end);
    const std::streamoff n = f.tellg();
    f.seekg(0, std::ios::beg);
    std::vector<std::uint8_t> data(static_cast<std::size_t>(n));
    if (!data.empty()) f.read(reinterpret_cast<char*>(data.data()), n);
    return data;
}

// ------------------------------------------------------------
// Minimal glTF loader
// ------------------------------------------------------------

static std::uint32_t readLE32(const std::vector<std::uint8_t>& data, std::size_t off)
{
    if (off + 4 > data.size()) throw std::runtime_error("Unexpected end of binary data");
    return static_cast<std::uint32_t>(data[off]) |
        (static_cast<std::uint32_t>(data[off + 1]) << 8) |
        (static_cast<std::uint32_t>(data[off + 2]) << 16) |
        (static_cast<std::uint32_t>(data[off + 3]) << 24);
}


static std::vector<int> intArray(const Json* j)
{
    std::vector<int> r;
    if (!j || !j->isArray()) return r;
    r.reserve(j->arrayValue.size());
    for (const Json& x : j->arrayValue)
    {
        if (!x.isNumber()) throw std::runtime_error("Expected integer array");
        r.push_back(static_cast<int>(std::llround(x.numberValue)));
    }
    return r;
}

static Vec3 vec3FromArray(const Json* j, const Vec3& fallback)
{
    std::vector<double> a = numberArray(j);
    if (a.size() < 3) return fallback;
    return Vec3(a[0], a[1], a[2]);
}

static Quat quatFromArray(const Json* j, const Quat& fallback)
{
    std::vector<double> a = numberArray(j);
    if (a.size() < 4) return fallback;
    return normalize(Quat{ a[0], a[1], a[2], a[3] });
}

static Mat4 mat4FromArray(const Json* j, const Mat4& fallback)
{
    std::vector<double> a = numberArray(j);
    if (a.size() < 16) return fallback;
    Mat4 m;
    for (int i = 0; i < 16; ++i) m.m[i] = a[i];
    return m;
}

struct Buffer
{
    std::string uri;
    std::vector<std::uint8_t> data;
};

struct BufferView
{
    int buffer = -1;
    std::size_t byteOffset = 0;
    std::size_t byteLength = 0;
    std::size_t byteStride = 0;
};

struct Accessor
{
    int bufferView = -1;
    std::size_t byteOffset = 0;
    int componentType = 0;
    std::size_t count = 0;
    std::string type;
    bool normalized = false;
};

struct Primitive
{
    std::map<std::string, int> attributes;
    int indices = -1;
    int material = -1;
    int mode = 4; // TRIANGLES

    // One entry per source triangle when mode == TRIANGLES. Values are +1/-1
    // only when the three original TANGENT.w corners agree, and zero when the
    // tangent frame is missing, mixed, or undefined. This is computed before
    // clipping so no interpolated handedness can influence qualification.
    std::vector<int> sourceTriangleTangentFrameSigns;
};

struct Mesh
{
    std::string name;
    std::vector<Primitive> primitives;
};

struct Node
{
    std::string name;
    int mesh = -1;
    int skin = -1;
    std::vector<int> children;
    bool hasMatrix = false;
    Mat4 matrix = Mat4::identity();
    Vec3 translation = Vec3(0.0, 0.0, 0.0);
    Quat rotation{};
    Vec3 scale = Vec3(1.0, 1.0, 1.0);
};

struct Skin
{
    std::string name;
    int inverseBindMatrices = -1;
    std::vector<int> joints;
    std::vector<Mat4> inverseBind;
};

struct AnimationSampler
{
    int input = -1;
    int output = -1;
    std::string interpolation = "LINEAR";
    std::vector<double> times;
};

struct AnimationChannel
{
    int sampler = -1;
    int targetNode = -1;
    std::string path;
};

struct Animation
{
    std::string name;
    std::vector<AnimationSampler> samplers;
    std::vector<AnimationChannel> channels;
};

// Morph-only clips cannot change this skeletal adapter's pose. Exclude them
// from construction and feedback rather than validating repeated default poses.
static bool hasNodeAnimation(const Animation& animation)
{
    return std::any_of(animation.channels.begin(), animation.channels.end(),
        [](const AnimationChannel& channel) { return channel.path == "translation" ||
            channel.path == "rotation" || channel.path == "scale"; });
}

struct Scene
{
    std::vector<int> nodes;
};

// In-memory subset of a glTF 2.0 file used by the sample app.  It captures
// buffers, accessors, meshes, nodes, skins, and animations needed to construct
// SkinnedTetCageAPI::BuildInput.
struct GltfModel
{
    fs::path sourcePath;
    Json root;
    std::vector<Buffer> buffers;
    std::vector<BufferView> bufferViews;
    std::vector<Accessor> accessors;
    std::vector<Mesh> meshes;
    std::vector<Node> nodes;
    std::vector<Skin> skins;
    std::vector<Animation> animations;
    std::vector<Scene> scenes;
    SampleIO::GltfNormalTextureAssetMetadata normalTextureAssets;
    std::size_t materialCount = 0;
    int defaultScene = -1;
    std::vector<int> parent;
};

static int componentSizeBytes(int componentType)
{
    switch (componentType)
    {
    case 5120: return 1; // BYTE
    case 5121: return 1; // UNSIGNED_BYTE
    case 5122: return 2; // SHORT
    case 5123: return 2; // UNSIGNED_SHORT
    case 5125: return 4; // UNSIGNED_INT
    case 5126: return 4; // FLOAT
    default: throw std::runtime_error("Unsupported accessor componentType: " + std::to_string(componentType));
    }
}

static int componentCountForType(const std::string& type)
{
    if (type == "SCALAR") return 1;
    if (type == "VEC2") return 2;
    if (type == "VEC3") return 3;
    if (type == "VEC4") return 4;
    if (type == "MAT2") return 4;
    if (type == "MAT3") return 9;
    if (type == "MAT4") return 16;
    throw std::runtime_error("Unsupported accessor type: " + type);
}

// Reads typed glTF accessor data.  It handles stride, component types, normalized
// integer attributes, and both .gltf external buffers and .glb BIN chunks.
class AccessorReader
{
public:
    explicit AccessorReader(const GltfModel& model) : model_(model) {}

    double readComponent(int accessorIndex, std::size_t index, int component) const
    {
        const Accessor& a = checkedAccessor(accessorIndex);
        const std::uint8_t* p = componentPtr(a, index, component);
        const double raw = readRawComponent(a.componentType, p);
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
        case 5123:
        {
            std::uint16_t v;
            std::memcpy(&v, p, sizeof(v));
            return v;
        }
        case 5125:
        {
            std::uint32_t v;
            std::memcpy(&v, p, sizeof(v));
            return v;
        }
        case 5120:
        {
            std::int8_t v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<std::uint32_t>(std::max<int>(0, v));
        }
        case 5122:
        {
            std::int16_t v;
            std::memcpy(&v, p, sizeof(v));
            return static_cast<std::uint32_t>(std::max<int>(0, v));
        }
        default:
            throw std::runtime_error("Accessor component cannot be read as unsigned integer");
        }
    }

    std::uint32_t readIndex(int accessorIndex, std::size_t index) const
    {
        return readUnsignedComponent(accessorIndex, index, 0);
    }

    Vec3 readVec3(int accessorIndex, std::size_t index) const
    {
        return Vec3(readComponent(accessorIndex, index, 0),
                    readComponent(accessorIndex, index, 1),
                    readComponent(accessorIndex, index, 2));
    }

    Vec4 readVec4(int accessorIndex, std::size_t index) const
    {
        return Vec4(readComponent(accessorIndex, index, 0),
                    readComponent(accessorIndex, index, 1),
                    readComponent(accessorIndex, index, 2),
                    readComponent(accessorIndex, index, 3));
    }

    std::array<std::uint32_t, 4> readUVec4(int accessorIndex, std::size_t index) const
    {
        return { readUnsignedComponent(accessorIndex, index, 0),
                 readUnsignedComponent(accessorIndex, index, 1),
                 readUnsignedComponent(accessorIndex, index, 2),
                 readUnsignedComponent(accessorIndex, index, 3) };
    }

    Mat4 readMat4(int accessorIndex, std::size_t index) const
    {
        Mat4 m;
        for (int i = 0; i < 16; ++i) m.m[i] = readComponent(accessorIndex, index, i);
        return m;
    }

    std::size_t accessorCount(int accessorIndex) const
    {
        return checkedAccessor(accessorIndex).count;
    }

    int accessorComponentCount(int accessorIndex) const
    {
        return componentCountForType(checkedAccessor(accessorIndex).type);
    }

private:
    const GltfModel& model_;

    const Accessor& checkedAccessor(int accessorIndex) const
    {
        if (accessorIndex < 0 || accessorIndex >= static_cast<int>(model_.accessors.size()))
            throw std::runtime_error("Accessor index out of range");
        return model_.accessors[accessorIndex];
    }

    const std::uint8_t* componentPtr(const Accessor& a, std::size_t index, int component) const
    {
        if (index >= a.count) throw std::runtime_error("Accessor read past end");
        if (a.bufferView < 0 || a.bufferView >= static_cast<int>(model_.bufferViews.size()))
            throw std::runtime_error("Accessor without supported bufferView");
        const BufferView& bv = model_.bufferViews[a.bufferView];
        if (bv.buffer < 0 || bv.buffer >= static_cast<int>(model_.buffers.size()))
            throw std::runtime_error("BufferView buffer index out of range");
        const Buffer& b = model_.buffers[bv.buffer];
        const int compSize = componentSizeBytes(a.componentType);
        const int compCount = componentCountForType(a.type);
        if (component < 0 || component >= compCount) throw std::runtime_error("Accessor component index out of range");
        const std::size_t stride = bv.byteStride ? bv.byteStride : static_cast<std::size_t>(compSize * compCount);
        const std::size_t off = bv.byteOffset + a.byteOffset + index * stride + static_cast<std::size_t>(component * compSize);
        if (off + static_cast<std::size_t>(compSize) > b.data.size()) throw std::runtime_error("Accessor byte range out of buffer");
        return b.data.data() + off;
    }

    static double readRawComponent(int componentType, const std::uint8_t* p)
    {
        switch (componentType)
        {
        case 5120: { std::int8_t v; std::memcpy(&v, p, sizeof(v)); return static_cast<double>(v); }
        case 5121: { std::uint8_t v; std::memcpy(&v, p, sizeof(v)); return static_cast<double>(v); }
        case 5122: { std::int16_t v; std::memcpy(&v, p, sizeof(v)); return static_cast<double>(v); }
        case 5123: { std::uint16_t v; std::memcpy(&v, p, sizeof(v)); return static_cast<double>(v); }
        case 5125: { std::uint32_t v; std::memcpy(&v, p, sizeof(v)); return static_cast<double>(v); }
        case 5126: { float v; std::memcpy(&v, p, sizeof(v)); return static_cast<double>(v); }
        default: throw std::runtime_error("Unsupported accessor component type");
        }
    }
};

static std::string trimTrailingNullsAndSpaces(std::string s)
{
    while (!s.empty() && (s.back() == '\0' || std::isspace(static_cast<unsigned char>(s.back())))) s.pop_back();
    return s;
}

static int strictOptionalJsonInt(
    const Json& object,
    const char* key,
    int fallback,
    const std::string& context)
{
    const Json* value = object.get(key);
    if (!value) return fallback;
    if (!value->isNumber() || !std::isfinite(value->numberValue) ||
        value->numberValue < static_cast<double>(std::numeric_limits<int>::min()) ||
        value->numberValue > static_cast<double>(std::numeric_limits<int>::max()) ||
        std::floor(value->numberValue) != value->numberValue)
    {
        throw std::runtime_error(context + "." + key + " must be an integer");
    }
    return static_cast<int>(value->numberValue);
}

static double strictOptionalJsonNumber(
    const Json& object,
    const char* key,
    double fallback,
    const std::string& context)
{
    const Json* value = object.get(key);
    if (!value) return fallback;
    if (!value->isNumber() || !std::isfinite(value->numberValue))
    {
        throw std::runtime_error(context + "." + key + " must be a finite number");
    }
    return value->numberValue;
}

static bool startsWithAsciiCaseInsensitive(const std::string& value, const char* prefix)
{
    const std::size_t prefixLength = std::char_traits<char>::length(prefix);
    if (value.size() < prefixLength) return false;
    for (std::size_t i = 0; i < prefixLength; ++i)
    {
        const unsigned char a = static_cast<unsigned char>(value[i]);
        const unsigned char b = static_cast<unsigned char>(prefix[i]);
        if (std::tolower(a) != std::tolower(b)) return false;
    }
    return true;
}

static bool uriHasScheme(const std::string& uri)
{
    if (uri.empty() || !std::isalpha(static_cast<unsigned char>(uri[0]))) return false;
    for (std::size_t i = 1; i < uri.size(); ++i)
    {
        const unsigned char c = static_cast<unsigned char>(uri[i]);
        if (c == ':') return true;
        if (c == '/' || c == '\\' || c == '?' || c == '#') return false;
        if (!(std::isalnum(c) || c == '+' || c == '-' || c == '.')) return false;
    }
    return false;
}

static int hexadecimalDigit(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + c - 'a';
    if (c >= 'A' && c <= 'F') return 10 + c - 'A';
    return -1;
}

// Convert the path portion of a relative URI into the filesystem spelling
// used to resolve a glTF external image. A URI is not copied or rewritten; the
// returned path is used only for package validation and diagnostics.
static fs::path decodeExternalImageUriPath(const std::string& uri)
{
    if (uri.empty()) throw std::runtime_error("Referenced external normal texture image has an empty URI");
    if (uriHasScheme(uri))
        throw std::runtime_error("Normal texture image URI uses an unsupported scheme: " + uri);
    if (uri.find('?') != std::string::npos || uri.find('#') != std::string::npos)
        throw std::runtime_error("Normal texture image URI query/fragment components are unsupported: " + uri);
    if (uri.find('\\') != std::string::npos)
        throw std::runtime_error("Normal texture image URI must use forward slashes: " + uri);

    std::string decoded;
    decoded.reserve(uri.size());
    for (std::size_t i = 0; i < uri.size(); ++i)
    {
        if (uri[i] != '%')
        {
            decoded.push_back(uri[i]);
            continue;
        }
        if (i + 2u >= uri.size())
            throw std::runtime_error("Normal texture image URI has an incomplete percent escape: " + uri);
        const int hi = hexadecimalDigit(uri[i + 1u]);
        const int lo = hexadecimalDigit(uri[i + 2u]);
        if (hi < 0 || lo < 0)
            throw std::runtime_error("Normal texture image URI has an invalid percent escape: " + uri);
        const char decodedCharacter = static_cast<char>((hi << 4) | lo);
        if (decodedCharacter == '\0')
            throw std::runtime_error("Normal texture image URI decodes to a NUL byte: " + uri);
        decoded.push_back(decodedCharacter);
        i += 2u;
    }

    if (decoded.find('\\') != std::string::npos)
        throw std::runtime_error("Normal texture image URI decodes to an unsupported backslash path: " + uri);
    const fs::path path(decoded);
    const bool windowsDrivePath = decoded.size() >= 2u &&
        std::isalpha(static_cast<unsigned char>(decoded[0])) &&
        decoded[1] == ':';
    if (path.empty() || windowsDrivePath || path.is_absolute() ||
        path.has_root_name() || path.has_root_directory())
        throw std::runtime_error("Normal texture image URI must identify a relative file: " + uri);
    return path;
}

static fs::path resolveExternalNormalTextureImage(
    const fs::path& sourceAssetPath,
    const std::string& uri)
{
    const fs::path decodedPath = decodeExternalImageUriPath(uri);
    const fs::path candidate = (sourceAssetPath.parent_path() / decodedPath).lexically_normal();
    // Image bytes are not used by cage construction, fitting or clipping.
    // Preserve the material's path even when a geometry-only asset omits images.
    std::error_code error;
    fs::path canonical = fs::weakly_canonical(candidate, error);
    return error ? candidate : canonical;
}

static fs::path resolveExternalQualificationResource(
    const fs::path& sourceAssetPath,
    const std::string& uri,
    const char* label)
{
    if (uri.empty())
        throw std::runtime_error(std::string(label) + " has an empty URI");
    if (uriHasScheme(uri))
        throw std::runtime_error(
            std::string(label) + " URI uses an unsupported scheme: " + uri);
    if (uri.find('?') != std::string::npos ||
        uri.find('#') != std::string::npos)
    {
        throw std::runtime_error(
            std::string(label) +
            " URI query/fragment components are unsupported: " + uri);
    }
    if (uri.find('\\') != std::string::npos)
    {
        throw std::runtime_error(
            std::string(label) + " URI must use forward slashes: " + uri);
    }

    std::string decoded;
    decoded.reserve(uri.size());
    for (std::size_t i = 0; i < uri.size(); ++i)
    {
        if (uri[i] != '%')
        {
            decoded.push_back(uri[i]);
            continue;
        }
        if (i + 2u >= uri.size())
        {
            throw std::runtime_error(
                std::string(label) +
                " URI has an incomplete percent escape: " + uri);
        }
        const int hi = hexadecimalDigit(uri[i + 1u]);
        const int lo = hexadecimalDigit(uri[i + 2u]);
        if (hi < 0 || lo < 0)
        {
            throw std::runtime_error(
                std::string(label) +
                " URI has an invalid percent escape: " + uri);
        }
        const char decodedCharacter = static_cast<char>((hi << 4) | lo);
        if (decodedCharacter == '\0')
        {
            throw std::runtime_error(
                std::string(label) + " URI decodes to a NUL byte: " + uri);
        }
        decoded.push_back(decodedCharacter);
        i += 2u;
    }

    if (decoded.find('\\') != std::string::npos)
    {
        throw std::runtime_error(
            std::string(label) +
            " URI decodes to an unsupported backslash path: " + uri);
    }
    const fs::path decodedPath(decoded);
    const bool windowsDrivePath = decoded.size() >= 2u &&
        std::isalpha(static_cast<unsigned char>(decoded[0])) &&
        decoded[1] == ':';
    if (decodedPath.empty() || windowsDrivePath || decodedPath.is_absolute() ||
        decodedPath.has_root_name() || decodedPath.has_root_directory())
    {
        throw std::runtime_error(
            std::string(label) +
            " URI must identify a relative file: " + uri);
    }

    const fs::path candidate =
        (sourceAssetPath.parent_path() / decodedPath).lexically_normal();
    std::error_code error;
    if (!fs::exists(candidate, error) || error)
    {
        throw std::runtime_error(
            "Cannot resolve referenced " + std::string(label) + ": " + uri +
            " (resolved to " + candidate.string() + ")");
    }
    if (!fs::is_regular_file(candidate, error) || error)
    {
        throw std::runtime_error(
            "Referenced " + std::string(label) +
            " is not a regular file: " + candidate.string());
    }
    fs::path canonical = fs::weakly_canonical(candidate, error);
    return error ? candidate : canonical;
}

static bool validGltfMagFilter(int value)
{
    return value == 9728 || value == 9729;
}

static bool validGltfMinFilter(int value)
{
    return value == 9728 || value == 9729 ||
           (value >= 9984 && value <= 9987);
}

static bool validGltfWrapMode(int value)
{
    return value == 33071 || value == 33648 || value == 10497;
}

static bool approximatelyUnitTangentSign(double value)
{
    return std::isfinite(value) && std::abs(std::abs(value) - 1.0) <= 1.0e-4;
}

// Parse and qualify the core glTF normal-texture path without changing the
// reusable TetCageAPI. The original GLB remains authoritative; this sample-side
// pass ensures that any normal-mapped primitive can survive flattening and
// clipping with all material/resource references still resolvable through fm.
static void parseAndValidateNormalTextureAssets(GltfModel& model)
{
    SampleIO::GltfNormalTextureAssetMetadata metadata;
    metadata.sourceAssetPath = model.sourcePath;

    const Json* extras = model.root.get("extras");
    if (extras && extras->isObject())
    {
        metadata.proceduralNormalTexturesDeclared =
            extras->boolOr("procedural_normal_textures", false);
    }

    const Json* samplers = model.root.get("samplers");
    if (samplers && !samplers->isArray())
        throw std::runtime_error("glTF samplers must be an array");
    if (samplers)
    {
        metadata.samplers.reserve(samplers->arrayValue.size());
        for (std::size_t index = 0; index < samplers->arrayValue.size(); ++index)
        {
            const Json& source = samplers->arrayValue[index];
            if (!source.isObject()) throw std::runtime_error("glTF sampler must be an object");
            SampleIO::GltfSamplerMetadata sampler;
            sampler.samplerIndex = static_cast<int>(index);
            const std::string context = "glTF samplers[" + std::to_string(index) + "]";
            sampler.magFilter = strictOptionalJsonInt(source, "magFilter", 9729, context);
            sampler.minFilter = strictOptionalJsonInt(source, "minFilter", 9729, context);
            sampler.wrapS = strictOptionalJsonInt(source, "wrapS", 10497, context);
            sampler.wrapT = strictOptionalJsonInt(source, "wrapT", 10497, context);
            metadata.samplers.push_back(sampler);
        }
    }

    const Json* images = model.root.get("images");
    if (images && !images->isArray())
        throw std::runtime_error("glTF images must be an array");
    if (images)
    {
        metadata.images.reserve(images->arrayValue.size());
        for (std::size_t index = 0; index < images->arrayValue.size(); ++index)
        {
            const Json& source = images->arrayValue[index];
            if (!source.isObject()) throw std::runtime_error("glTF image must be an object");
            SampleIO::GltfImageMetadata image;
            image.imageIndex = static_cast<int>(index);
            image.name = source.stringOr("name", "");
            image.uri = source.stringOr("uri", "");
            image.mimeType = source.stringOr("mimeType", "");
            image.bufferView = strictOptionalJsonInt(
                source,
                "bufferView",
                -1,
                "glTF images[" + std::to_string(index) + "]");
            image.dataUri = startsWithAsciiCaseInsensitive(image.uri, "data:");
            metadata.images.push_back(std::move(image));
        }
    }

    const Json* textures = model.root.get("textures");
    if (textures && !textures->isArray())
        throw std::runtime_error("glTF textures must be an array");
    if (textures)
    {
        metadata.textures.reserve(textures->arrayValue.size());
        for (std::size_t index = 0; index < textures->arrayValue.size(); ++index)
        {
            const Json& source = textures->arrayValue[index];
            if (!source.isObject()) throw std::runtime_error("glTF texture must be an object");
            SampleIO::GltfTextureMetadata texture;
            texture.textureIndex = static_cast<int>(index);
            texture.name = source.stringOr("name", "");
            const std::string context = "glTF textures[" + std::to_string(index) + "]";
            texture.samplerIndex = strictOptionalJsonInt(source, "sampler", -1, context);
            texture.sourceImageIndex = strictOptionalJsonInt(source, "source", -1, context);
            metadata.textures.push_back(std::move(texture));
        }
    }

    const Json* materials = model.root.get("materials");
    if (materials && !materials->isArray())
        throw std::runtime_error("glTF materials must be an array");
    metadata.materials.resize(model.materialCount);
    if (materials)
    {
        for (std::size_t index = 0; index < materials->arrayValue.size(); ++index)
        {
            const Json& source = materials->arrayValue[index];
            if (!source.isObject()) throw std::runtime_error("glTF material must be an object");
            SampleIO::GltfMaterialNormalTextureMetadata material;
            material.materialIndex = static_cast<int>(index);
            material.name = source.stringOr("name", "");
            material.doubleSided = source.boolOr("doubleSided", false);
            const Json* normalTexture = source.get("normalTexture");
            if (normalTexture)
            {
                if (!normalTexture->isObject())
                    throw std::runtime_error(
                        "glTF materials[" + std::to_string(index) + "].normalTexture must be an object");
                material.hasNormalTexture = true;
                const std::string context =
                    "glTF materials[" + std::to_string(index) + "].normalTexture";
                material.textureIndex = strictOptionalJsonInt(
                    *normalTexture, "index", -1, context);
                material.texCoord = strictOptionalJsonInt(
                    *normalTexture, "texCoord", 0, context);
                material.scale = strictOptionalJsonNumber(
                    *normalTexture, "scale", 1.0, context);
                if (material.textureIndex < 0)
                    throw std::runtime_error(context + ".index is required and must be non-negative");
                if (material.texCoord < 0)
                    throw std::runtime_error(context + ".texCoord must be non-negative");
                if (material.texCoord != 0)
                {
                    throw std::runtime_error(
                        context + ".texCoord selects TEXCOORD_" +
                        std::to_string(material.texCoord) +
                        ", but the clipped-fragment OBJ contract currently maps only TEXCOORD_0 to vt");
                }
                ++metadata.normalMappedMaterialCount;
            }
            metadata.materials[index] = std::move(material);
        }
    }

    // Resolve only resources that are reachable from a material normalTexture.
    // Unused image entries cannot affect the generated cage package and remain
    // outside this contract check.
    std::set<int> referencedImages;
    std::set<int> referencedSamplers;
    for (const SampleIO::GltfMaterialNormalTextureMetadata& material : metadata.materials)
    {
        if (!material.hasNormalTexture) continue;
        if (material.textureIndex < 0 ||
            static_cast<std::size_t>(material.textureIndex) >= metadata.textures.size())
        {
            throw std::runtime_error(
                "glTF material normalTexture.index is outside textures[] for material " +
                std::to_string(material.materialIndex));
        }
        const SampleIO::GltfTextureMetadata& texture =
            metadata.textures[static_cast<std::size_t>(material.textureIndex)];
        if (texture.sourceImageIndex < 0 ||
            static_cast<std::size_t>(texture.sourceImageIndex) >= metadata.images.size())
        {
            throw std::runtime_error(
                "glTF normal texture source is outside images[] for texture " +
                std::to_string(texture.textureIndex));
        }
        referencedImages.insert(texture.sourceImageIndex);
        if (texture.samplerIndex >= 0)
        {
            if (static_cast<std::size_t>(texture.samplerIndex) >= metadata.samplers.size())
            {
                throw std::runtime_error(
                    "glTF normal texture sampler is outside samplers[] for texture " +
                    std::to_string(texture.textureIndex));
            }
            referencedSamplers.insert(texture.samplerIndex);
        }
    }

    for (int samplerIndex : referencedSamplers)
    {
        const SampleIO::GltfSamplerMetadata& sampler =
            metadata.samplers[static_cast<std::size_t>(samplerIndex)];
        if (!validGltfMagFilter(sampler.magFilter) ||
            !validGltfMinFilter(sampler.minFilter) ||
            !validGltfWrapMode(sampler.wrapS) ||
            !validGltfWrapMode(sampler.wrapT))
        {
            throw std::runtime_error(
                "glTF normal texture references a sampler with invalid filter/wrap enums: sampler " +
                std::to_string(samplerIndex));
        }
    }

    for (int imageIndex : referencedImages)
    {
        SampleIO::GltfImageMetadata& image =
            metadata.images[static_cast<std::size_t>(imageIndex)];
        if (image.dataUri)
        {
            if (image.bufferView >= 0)
                throw std::runtime_error("glTF normal texture image cannot specify both a data URI and bufferView");
            if (image.uri.find(',') == std::string::npos)
                throw std::runtime_error("glTF normal texture image has a malformed data URI");
            ++metadata.referencedEmbeddedImageCount;
        }
        else if (!image.uri.empty())
        {
            if (image.bufferView >= 0)
                throw std::runtime_error("glTF normal texture image cannot specify both uri and bufferView");
            image.externalFile = true;
            image.resolvedExternalPath = resolveExternalNormalTextureImage(
                model.sourcePath, image.uri);
            ++metadata.referencedExternalImageCount;
        }
        else
        {
            if (image.bufferView < 0 ||
                static_cast<std::size_t>(image.bufferView) >= model.bufferViews.size())
            {
                throw std::runtime_error(
                    "glTF normal texture image must provide a resolvable uri or valid bufferView");
            }
            if (image.mimeType.empty())
                throw std::runtime_error("glTF bufferView normal texture image is missing mimeType");
            const BufferView& view =
                model.bufferViews[static_cast<std::size_t>(image.bufferView)];
            if (view.buffer < 0 ||
                static_cast<std::size_t>(view.buffer) >= model.buffers.size())
                throw std::runtime_error("glTF normal texture image bufferView references an invalid buffer");
            const std::size_t bufferSize =
                model.buffers[static_cast<std::size_t>(view.buffer)].data.size();
            if (view.byteOffset > bufferSize ||
                view.byteLength > bufferSize - view.byteOffset)
                throw std::runtime_error("glTF normal texture image bufferView exceeds its buffer");
            ++metadata.referencedEmbeddedImageCount;
        }
    }

    AccessorReader reader(model);
    for (std::size_t meshIndex = 0; meshIndex < model.meshes.size(); ++meshIndex)
    {
        Mesh& mesh = model.meshes[meshIndex];
        for (std::size_t primitiveIndex = 0;
             primitiveIndex < mesh.primitives.size();
             ++primitiveIndex)
        {
            Primitive& primitive = mesh.primitives[primitiveIndex];
            const bool normalMapped = primitive.material >= 0 &&
                static_cast<std::size_t>(primitive.material) < metadata.materials.size() &&
                metadata.materials[static_cast<std::size_t>(primitive.material)].hasNormalTexture;
            if (normalMapped && primitive.mode != 4)
                throw std::runtime_error("Normal-mapped glTF primitive is not TRIANGLES mode");
            if (primitive.mode != 4) continue;

            const auto position = primitive.attributes.find("POSITION");
            if (position == primitive.attributes.end())
            {
                if (normalMapped)
                    throw std::runtime_error("Normal-mapped glTF primitive is missing POSITION");
                continue;
            }
            const std::size_t vertexCount = reader.accessorCount(position->second);
            const std::size_t indexCount = primitive.indices >= 0
                ? reader.accessorCount(primitive.indices)
                : vertexCount;
            if ((indexCount % 3u) != 0u)
                throw std::runtime_error("glTF TRIANGLES primitive index count is not divisible by three");
            const std::size_t triangleCount = indexCount / 3u;
            primitive.sourceTriangleTangentFrameSigns.assign(triangleCount, 0);

            const auto tangent = primitive.attributes.find("TANGENT");
            const bool usableTangentAccessor = tangent != primitive.attributes.end() &&
                reader.accessorCount(tangent->second) == vertexCount &&
                model.accessors[static_cast<std::size_t>(tangent->second)].componentType == 5126 &&
                model.accessors[static_cast<std::size_t>(tangent->second)].type == "VEC4" &&
                !model.accessors[static_cast<std::size_t>(tangent->second)].normalized;
            if (normalMapped && !usableTangentAccessor)
            {
                throw std::runtime_error(
                    "Normal-mapped glTF primitive requires TANGENT as FLOAT/VEC4 with POSITION-matching count");
            }

            if (normalMapped)
            {
                const SampleIO::GltfMaterialNormalTextureMetadata& material =
                    metadata.materials[static_cast<std::size_t>(primitive.material)];
                const std::string uvName = "TEXCOORD_" + std::to_string(material.texCoord);
                const auto uv = primitive.attributes.find(uvName);
                if (uv == primitive.attributes.end() ||
                    reader.accessorCount(uv->second) != vertexCount)
                {
                    throw std::runtime_error(
                        "Normal-mapped glTF primitive requires " + uvName +
                        " with POSITION-matching count");
                }
                const Accessor& uvAccessor = model.accessors[static_cast<std::size_t>(uv->second)];
                if (uvAccessor.componentType != 5126 || uvAccessor.type != "VEC2" || uvAccessor.normalized)
                {
                    throw std::runtime_error(
                        "Normal-mapped procedural-tree glTF primitive requires " + uvName +
                        " as FLOAT/VEC2");
                }
                for (std::size_t vertex = 0; vertex < vertexCount; ++vertex)
                {
                    for (int component = 0; component < 2; ++component)
                    {
                        if (!std::isfinite(reader.readComponent(uv->second, vertex, component)))
                            throw std::runtime_error("Normal-mapped glTF primitive contains a non-finite UV");
                    }
                    for (int component = 0; component < 4; ++component)
                    {
                        const double value = reader.readComponent(tangent->second, vertex, component);
                        if (!std::isfinite(value))
                            throw std::runtime_error("Normal-mapped glTF primitive contains a non-finite tangent");
                    }
                    if (!approximatelyUnitTangentSign(
                            reader.readComponent(tangent->second, vertex, 3)))
                    {
                        throw std::runtime_error(
                            "Normal-mapped glTF primitive has TANGENT.w that is not approximately +1 or -1");
                    }
                }
            }

            if (!usableTangentAccessor) continue;
            for (std::size_t triangle = 0; triangle < triangleCount; ++triangle)
            {
                int sign[3] = { 0, 0, 0 };
                bool valid = true;
                for (int corner = 0; corner < 3; ++corner)
                {
                    const std::uint32_t vertex = primitive.indices >= 0
                        ? reader.readIndex(
                            primitive.indices,
                            triangle * 3u + static_cast<std::size_t>(corner))
                        : static_cast<std::uint32_t>(
                            triangle * 3u + static_cast<std::size_t>(corner));
                    if (vertex >= vertexCount)
                    {
                        if (normalMapped)
                            throw std::runtime_error("Normal-mapped glTF primitive index is outside POSITION");
                        valid = false;
                        break;
                    }
                    const double handedness =
                        reader.readComponent(tangent->second, vertex, 3);
                    if (!approximatelyUnitTangentSign(handedness))
                    {
                        if (normalMapped)
                            throw std::runtime_error(
                                "Normal-mapped glTF primitive has TANGENT.w that is not approximately +1 or -1");
                        valid = false;
                        break;
                    }
                    sign[corner] = handedness < 0.0 ? -1 : 1;
                }
                if (!valid) continue;
                const int status = sign[0] == sign[1] && sign[0] == sign[2]
                    ? sign[0]
                    : 0;
                primitive.sourceTriangleTangentFrameSigns[triangle] = status;
                if (!normalMapped) continue;
                if (status > 0) ++metadata.consistentPositiveTriangleCount;
                else if (status < 0) ++metadata.consistentNegativeTriangleCount;
                else ++metadata.mixedSignTriangleCount;
            }
        }
    }

    model.normalTextureAssets = std::move(metadata);
}

// Load either text .gltf or binary .glb, parse the JSON description, and attach
// the corresponding binary buffers.  The code follows glTF 2.0 buffer/view/accessor
// conventions [KhronosGLTF2].
static GltfModel loadGltf(const fs::path& inputPath)
{
    GltfModel model;
    model.sourcePath = inputPath;

    std::vector<std::uint8_t> glbBinChunk;
    std::string jsonText;

    const std::vector<std::uint8_t> fileData = readBinaryFile(inputPath);
    if (fileData.size() >= 12 && fileData[0] == 'g' && fileData[1] == 'l' && fileData[2] == 'T' && fileData[3] == 'F')
    {
        const std::uint32_t version = readLE32(fileData, 4);
        if (version != 2) throw std::runtime_error("Only GLB version 2 is supported");
        const std::uint32_t totalLength = readLE32(fileData, 8);
        if (totalLength > fileData.size()) throw std::runtime_error("GLB length field exceeds file size");

        std::size_t off = 12;
        while (off + 8 <= totalLength)
        {
            const std::uint32_t chunkLength = readLE32(fileData, off);
            const std::uint32_t chunkType = readLE32(fileData, off + 4);
            off += 8;
            if (off + chunkLength > fileData.size()) throw std::runtime_error("GLB chunk exceeds file size");
            const auto begin = fileData.begin() + static_cast<std::ptrdiff_t>(off);
            const auto end = begin + static_cast<std::ptrdiff_t>(chunkLength);
            if (chunkType == 0x4E4F534Au) // JSON
            {
                jsonText.assign(reinterpret_cast<const char*>(&(*begin)), chunkLength);
                jsonText = trimTrailingNullsAndSpaces(jsonText);
            }
            else if (chunkType == 0x004E4942u) // BIN
            {
                glbBinChunk.assign(begin, end);
            }
            off += chunkLength;
            off = (off + 3) & ~static_cast<std::size_t>(3);
        }
    }
    else
    {
        jsonText.assign(reinterpret_cast<const char*>(fileData.data()), fileData.size());
    }

    if (jsonText.empty()) throw std::runtime_error("No JSON content found in glTF/GLB");
    model.root = JsonParser(jsonText, {}, sample_utilities::JsonDialect::Builder).parse();
    const fs::path baseDir = inputPath.parent_path();

    const Json* buffersJson = model.root.get("buffers");
    if (buffersJson && buffersJson->isArray())
    {
        for (const Json& jb : buffersJson->arrayValue)
        {
            Buffer b;
            b.uri = jb.stringOr("uri", "");
            const std::size_t declaredLength = static_cast<std::size_t>(jb.u64Or("byteLength", 0));
            if (b.uri.empty())
            {
                b.data = glbBinChunk;
            }
            else if (b.uri.rfind("data:", 0) == 0)
            {
                const std::size_t comma = b.uri.find(',');
                if (comma == std::string::npos) throw std::runtime_error("Malformed data URI");
                b.data = decodeBase64(b.uri.substr(comma + 1));
            }
            else
            {
                b.data = readBinaryFile(baseDir / fs::path(b.uri));
            }
            if (declaredLength != 0 && b.data.size() < declaredLength)
                throw std::runtime_error("Buffer shorter than declared byteLength");
            model.buffers.push_back(std::move(b));
        }
    }

    const Json* bufferViewsJson = model.root.get("bufferViews");
    if (bufferViewsJson && bufferViewsJson->isArray())
    {
        for (const Json& jv : bufferViewsJson->arrayValue)
        {
            BufferView bv;
            bv.buffer = jv.intOr("buffer", -1);
            bv.byteOffset = static_cast<std::size_t>(jv.u64Or("byteOffset", 0));
            bv.byteLength = static_cast<std::size_t>(jv.u64Or("byteLength", 0));
            bv.byteStride = static_cast<std::size_t>(jv.u64Or("byteStride", 0));
            model.bufferViews.push_back(bv);
        }
    }

    const Json* accessorsJson = model.root.get("accessors");
    if (accessorsJson && accessorsJson->isArray())
    {
        for (const Json& ja : accessorsJson->arrayValue)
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

    const Json* meshesJson = model.root.get("meshes");
    const Json* materialsJson = model.root.get("materials");
    if (materialsJson && materialsJson->isArray())
        model.materialCount = materialsJson->arrayValue.size();

    if (meshesJson && meshesJson->isArray())
    {
        for (const Json& jm : meshesJson->arrayValue)
        {
            Mesh mesh;
            mesh.name = jm.stringOr("name", "");
            const Json* prims = jm.get("primitives");
            if (prims && prims->isArray())
            {
                for (const Json& jp : prims->arrayValue)
                {
                    Primitive p;
                    p.indices = jp.intOr("indices", -1);
                    p.material = jp.intOr("material", -1);
                    p.mode = jp.intOr("mode", 4);
                    const Json* attrs = jp.get("attributes");
                    if (attrs && attrs->isObject())
                    {
                        for (const auto& kv : attrs->objectValue)
                        {
                            if (kv.second.isNumber()) p.attributes[kv.first] = static_cast<int>(std::llround(kv.second.numberValue));
                        }
                    }
                    mesh.primitives.push_back(std::move(p));
                }
            }
            model.meshes.push_back(std::move(mesh));
        }
    }

    const Json* nodesJson = model.root.get("nodes");
    if (nodesJson && nodesJson->isArray())
    {
        for (const Json& jn : nodesJson->arrayValue)
        {
            Node n;
            n.name = jn.stringOr("name", "");
            n.mesh = jn.intOr("mesh", -1);
            n.skin = jn.intOr("skin", -1);
            n.children = intArray(jn.get("children"));
            if (jn.get("matrix"))
            {
                n.hasMatrix = true;
                n.matrix = mat4FromArray(jn.get("matrix"), Mat4::identity());
            }
            n.translation = vec3FromArray(jn.get("translation"), Vec3(0.0, 0.0, 0.0));
            n.rotation = quatFromArray(jn.get("rotation"), Quat{});
            n.scale = vec3FromArray(jn.get("scale"), Vec3(1.0, 1.0, 1.0));
            model.nodes.push_back(std::move(n));
        }
    }

    const Json* scenesJson = model.root.get("scenes");
    if (scenesJson && scenesJson->isArray())
    {
        for (const Json& js : scenesJson->arrayValue)
        {
            Scene s;
            s.nodes = intArray(js.get("nodes"));
            model.scenes.push_back(std::move(s));
        }
    }
    model.defaultScene = model.root.intOr("scene", model.scenes.empty() ? -1 : 0);

    model.parent.assign(model.nodes.size(), -1);
    for (int i = 0; i < static_cast<int>(model.nodes.size()); ++i)
    {
        for (int c : model.nodes[i].children)
        {
            if (c >= 0 && c < static_cast<int>(model.nodes.size())) model.parent[c] = i;
        }
    }

    const Json* skinsJson = model.root.get("skins");
    if (skinsJson && skinsJson->isArray())
    {
        for (const Json& js : skinsJson->arrayValue)
        {
            Skin s;
            s.name = js.stringOr("name", "");
            s.inverseBindMatrices = js.intOr("inverseBindMatrices", -1);
            s.joints = intArray(js.get("joints"));
            model.skins.push_back(std::move(s));
        }
    }

    const Json* animsJson = model.root.get("animations");
    if (animsJson && animsJson->isArray())
    {
        for (const Json& ja : animsJson->arrayValue)
        {
            Animation a;
            a.name = ja.stringOr("name", "");
            const Json* samplers = ja.get("samplers");
            if (samplers && samplers->isArray())
            {
                for (const Json& js : samplers->arrayValue)
                {
                    AnimationSampler s;
                    s.input = js.intOr("input", -1);
                    s.output = js.intOr("output", -1);
                    s.interpolation = js.stringOr("interpolation", "LINEAR");
                    a.samplers.push_back(std::move(s));
                }
            }
            const Json* channels = ja.get("channels");
            if (channels && channels->isArray())
            {
                for (const Json& jc : channels->arrayValue)
                {
                    AnimationChannel ch;
                    ch.sampler = jc.intOr("sampler", -1);
                    const Json* target = jc.get("target");
                    if (target && target->isObject())
                    {
                        ch.targetNode = target->intOr("node", -1);
                        ch.path = target->stringOr("path", "");
                    }
                    a.channels.push_back(std::move(ch));
                }
            }
            model.animations.push_back(std::move(a));
        }
    }

    parseAndValidateNormalTextureAssets(model);

    AccessorReader reader(model);
    for (Skin& s : model.skins)
    {
        s.inverseBind.clear();
        if (s.inverseBindMatrices >= 0)
        {
            const std::size_t n = reader.accessorCount(s.inverseBindMatrices);
            for (std::size_t i = 0; i < n; ++i) s.inverseBind.push_back(reader.readMat4(s.inverseBindMatrices, i));
        }
        while (s.inverseBind.size() < s.joints.size()) s.inverseBind.push_back(Mat4::identity());
    }

    for (Animation& a : model.animations)
    {
        for (AnimationSampler& s : a.samplers)
        {
            if (s.input >= 0)
            {
                const std::size_t n = reader.accessorCount(s.input);
                s.times.resize(n);
                for (std::size_t i = 0; i < n; ++i) s.times[i] = reader.readComponent(s.input, i, 0);
            }
        }
    }

    return model;
}


// ------------------------------------------------------------
// Pose evaluation and skinned surface extraction
// ------------------------------------------------------------

struct PoseSample
{
    int animation = -1;
    double time = 0.0;
};

static Vec3 lerpVec3(const Vec3& a, const Vec3& b, double t)
{
    return a * (1.0 - t) + b * t;
}

struct SampledTransformValue
{
    Vec3 v3;
    Quat q;
};

static std::size_t cubicValueIndex(std::size_t keyIndex)
{
    return keyIndex * 3 + 1;
}

static SampledTransformValue sampleAnimationValue(
    const AccessorReader& reader,
    const AnimationSampler& sampler,
    const std::string& path,
    double time)
{
    SampledTransformValue out;
    const std::vector<double>& times = sampler.times;
    if (times.empty()) return out;

    if (sampler.interpolation != "STEP" &&
        sampler.interpolation != "LINEAR" &&
        sampler.interpolation != "CUBICSPLINE")
    {
        throw std::runtime_error(
            "Unsupported glTF animation interpolation: " + sampler.interpolation);
    }

    auto readV3At = [&](std::size_t i) -> Vec3
    {
        return reader.readVec3(sampler.output, i);
    };
    auto readV4At = [&](std::size_t i) -> Vec4
    {
        return reader.readVec4(sampler.output, i);
    };
    auto readQAt = [&](std::size_t i) -> Quat
    {
        const Vec4 v = readV4At(i);
        return normalize(Quat{ v.x, v.y, v.z, v.w });
    };

    const bool cubic = sampler.interpolation == "CUBICSPLINE";
    const std::size_t expectedOutputCount = times.size() * (cubic ? 3u : 1u);
    if (sampler.output < 0 ||
        reader.accessorCount(sampler.output) < expectedOutputCount)
    {
        throw std::runtime_error(
            "glTF animation sampler output does not contain the values required by its input keys/interpolation");
    }
    auto valueIndex = [&](std::size_t k) -> std::size_t { return cubic ? cubicValueIndex(k) : k; };

    if (time <= times.front())
    {
        const std::size_t vi = valueIndex(0);
        if (path == "rotation") out.q = readQAt(vi); else out.v3 = readV3At(vi);
        return out;
    }
    if (time >= times.back())
    {
        const std::size_t vi = valueIndex(times.size() - 1);
        if (path == "rotation") out.q = readQAt(vi); else out.v3 = readV3At(vi);
        return out;
    }

    const auto hiIt = std::upper_bound(times.begin(), times.end(), time);
    const std::size_t hi = static_cast<std::size_t>(hiIt - times.begin());
    const std::size_t lo = hi - 1;
    const double span = std::max(1e-30, times[hi] - times[lo]);
    const double u = clampd((time - times[lo]) / span, 0.0, 1.0);

    const std::size_t ilo = valueIndex(lo);
    const std::size_t ihi = valueIndex(hi);

    if (sampler.interpolation == "STEP")
    {
        if (path == "rotation") out.q = readQAt(ilo); else out.v3 = readV3At(ilo);
        return out;
    }

    if (cubic)
    {
        // glTF CUBICSPLINE stores [in tangent, value, out tangent] for every
        // key. Tangents are derivatives with respect to seconds, so the
        // Hermite basis multiplies them by the key interval. Quaternion
        // components use the same cubic polynomial and are normalized after
        // evaluation as required by the glTF animation contract.
        const double u2 = u * u;
        const double u3 = u2 * u;
        const double h00 = 2.0 * u3 - 3.0 * u2 + 1.0;
        const double h10 = u3 - 2.0 * u2 + u;
        const double h01 = -2.0 * u3 + 3.0 * u2;
        const double h11 = u3 - u2;
        if (path == "rotation")
        {
            const Vec4 p0 = readV4At(cubicValueIndex(lo));
            const Vec4 m0 = readV4At(lo * 3u + 2u);
            const Vec4 p1 = readV4At(cubicValueIndex(hi));
            const Vec4 m1 = readV4At(hi * 3u + 0u);
            out.q = normalize(Quat{
                h00 * p0.x + h10 * span * m0.x + h01 * p1.x + h11 * span * m1.x,
                h00 * p0.y + h10 * span * m0.y + h01 * p1.y + h11 * span * m1.y,
                h00 * p0.z + h10 * span * m0.z + h01 * p1.z + h11 * span * m1.z,
                h00 * p0.w + h10 * span * m0.w + h01 * p1.w + h11 * span * m1.w });
        }
        else
        {
            const Vec3 p0 = readV3At(cubicValueIndex(lo));
            const Vec3 m0 = readV3At(lo * 3u + 2u);
            const Vec3 p1 = readV3At(cubicValueIndex(hi));
            const Vec3 m1 = readV3At(hi * 3u + 0u);
            out.v3 = p0 * h00 + m0 * (h10 * span) +
                     p1 * h01 + m1 * (h11 * span);
        }
        return out;
    }

    if (path == "rotation")
    {
        out.q = slerp(readQAt(ilo), readQAt(ihi), u);
    }
    else
    {
        out.v3 = lerpVec3(readV3At(ilo), readV3At(ihi), u);
    }
    return out;
}

// Evaluate the node hierarchy for one pose sample.  These global matrices are
// later combined with inverse bind matrices to form linear blend skinning matrices
// for each joint.
static std::vector<Mat4> computeGlobalMatrices(const GltfModel& model, const PoseSample& sample)
{
    const int n = static_cast<int>(model.nodes.size());
    std::vector<Vec3> translation(n);
    std::vector<Quat> rotation(n);
    std::vector<Vec3> scale(n);
    std::vector<bool> animatedTRS(n, false);
    for (int i = 0; i < n; ++i)
    {
        translation[i] = model.nodes[i].translation;
        rotation[i] = model.nodes[i].rotation;
        scale[i] = model.nodes[i].scale;
    }

    AccessorReader reader(model);
    if (sample.animation >= 0 && sample.animation < static_cast<int>(model.animations.size()))
    {
        const Animation& a = model.animations[sample.animation];
        for (const AnimationChannel& ch : a.channels)
        {
            if (ch.targetNode < 0 || ch.targetNode >= n) continue;
            if (ch.sampler < 0 || ch.sampler >= static_cast<int>(a.samplers.size())) continue;
            if (ch.path != "translation" && ch.path != "rotation" && ch.path != "scale") continue;
            const AnimationSampler& sampler = a.samplers[ch.sampler];
            if (sampler.output < 0) continue;
            const SampledTransformValue sv = sampleAnimationValue(reader, sampler, ch.path, sample.time);
            if (ch.path == "translation") translation[ch.targetNode] = sv.v3;
            else if (ch.path == "rotation") rotation[ch.targetNode] = sv.q;
            else if (ch.path == "scale") scale[ch.targetNode] = sv.v3;
            animatedTRS[ch.targetNode] = true;
        }
    }

    std::vector<Mat4> local(n, Mat4::identity());
    for (int i = 0; i < n; ++i)
    {
        if (model.nodes[i].hasMatrix && !animatedTRS[i]) local[i] = model.nodes[i].matrix;
        else local[i] = Mat4::translation(translation[i]) * Mat4::rotation(rotation[i]) * Mat4::scale(scale[i]);
    }

    std::vector<Mat4> global(n, Mat4::identity());
    std::vector<int> state(n, 0);

    std::function<void(int)> visit = [&](int i)
    {
        if (i < 0 || i >= n) return;
        if (state[i] == 2) return;
        if (state[i] == 1) throw std::runtime_error("Cycle in glTF node graph");
        state[i] = 1;
        const int p = model.parent[i];
        if (p >= 0)
        {
            visit(p);
            global[i] = global[p] * local[i];
        }
        else
        {
            global[i] = local[i];
        }
        state[i] = 2;
    };

    for (int i = 0; i < n; ++i) visit(i);
    return global;
}

struct VertexRef
{
    int node = -1;
    int mesh = -1;
    int primitive = -1;
    std::uint32_t vertex = 0;

    bool operator==(const VertexRef& b) const
    {
        return node == b.node && mesh == b.mesh && primitive == b.primitive && vertex == b.vertex;
    }
    bool operator<(const VertexRef& b) const
    {
        if (node != b.node) return node < b.node;
        if (mesh != b.mesh) return mesh < b.mesh;
        if (primitive != b.primitive) return primitive < b.primitive;
        return vertex < b.vertex;
    }
};

// Collect deterministic validation samples from every supported node animation. Each authored
// aggregate key interval contributes its endpoints plus evenly spaced interior
// samples. This catches sampled LBS/DQS collapse/inversion that key-only
// validation can miss, without tying the builder to an arbitrary frame rate.
static std::vector<PoseSample> buildPoseSamples(
    const GltfModel& model,
    int keyIntervalSubdivisions)
{
    if (keyIntervalSubdivisions < 1)
        throw std::runtime_error(
            "Runtime key-interval subdivisions must be at least one");
    std::vector<PoseSample> samples;
    if (model.animations.empty())
    {
        samples.push_back(PoseSample{ -1, 0.0 });
        return samples;
    }

    for (int ai = 0; ai < static_cast<int>(model.animations.size()); ++ai)
    {
        if (!hasNodeAnimation(model.animations[ai])) continue;
        std::vector<double> times;
        for (const AnimationSampler& s : model.animations[ai].samplers)
        {
            times.insert(times.end(), s.times.begin(), s.times.end());
        }
        if (times.empty()) times.push_back(0.0);
        std::sort(times.begin(), times.end());
        times.erase(std::unique(times.begin(), times.end(), [](double a, double b) { return std::abs(a - b) < 1e-8; }), times.end());
        for (std::size_t key = 0; key < times.size(); ++key)
        {
            samples.push_back(PoseSample{ ai, times[key] });
            if (key + 1u >= times.size()) continue;
            const double begin = times[key];
            const double end = times[key + 1u];
            for (int subdivision = 1;
                 subdivision < keyIntervalSubdivisions;
                 ++subdivision)
            {
                const double alpha = static_cast<double>(subdivision) /
                    static_cast<double>(keyIntervalSubdivisions);
                samples.push_back(PoseSample{
                    ai, begin + (end - begin) * alpha });
            }
        }
    }

    if (samples.empty()) samples.push_back(PoseSample{ -1, 0.0 });
    std::stable_sort(samples.begin(), samples.end(), [](const PoseSample& a, const PoseSample& b) {
        if (a.animation != b.animation) return a.animation < b.animation;
        return a.time < b.time;
    });
    return samples;
}



// Resolves the sample application's name/index/time syntax without exposing
// glTF concepts through TetCageAPI.h. The selected time must lie within the
// animation's authored aggregate key range; individual channels still follow
// normal glTF endpoint clamping when their ranges are shorter.





static std::set<int> usedMeshSkins(const GltfModel& model)
{
    std::set<int> used;
    for (const Node& node : model.nodes)
    {
        if (node.mesh >= 0 && node.skin >= 0 && node.skin < static_cast<int>(model.skins.size()))
        {
            used.insert(node.skin);
        }
    }
    return used;
}

static int choosePrimarySkinForBoneMatrices(const GltfModel& model)
{
    const std::set<int> used = usedMeshSkins(model);
    if (!used.empty()) return *used.begin();
    return model.skins.empty() ? -1 : 0;
}

// This adapter uses one shared bind-coordinate system and bone-ID namespace.
// Engine integrations may flatten multiple skins into their own BuildInput.
static void enforceSampleSingleSkin(const GltfModel& model)
{
    const std::set<int> used = usedMeshSkins(model);
    if (used.size() > 1)
    {
        std::ostringstream oss;
        oss << "The sample app GLB loader supports only one skin namespace. "
            << "This GLB uses multiple skins on mesh nodes (";
        bool first = true;
        for (int skin : used)
        {
            if (!first) oss << ", ";
            first = false;
            oss << skin;
        }
        oss << "). Use a single-skin GLB or provide BuildInput::boneSkinningMatrices "
            << "and globally consistent source bone IDs from application code.";
        throw std::runtime_error(oss.str());
    }
}

static void forEachMeshNode(const GltfModel& model, const std::function<void(int)>& fn)
{
    for (int i = 0; i < static_cast<int>(model.nodes.size()); ++i)
    {
        if (model.nodes[i].mesh >= 0 && model.nodes[i].mesh < static_cast<int>(model.meshes.size())) fn(i);
    }
}

struct RigidAttachmentBinding
{
    int bone = -1;
    Mat4 restFromLocal = Mat4::identity();
};

// One shared bind-coordinate system. Original skin IDs are unchanged; helper
// bones for independently moving rigid nodes are appended deterministically.
struct GltfImportBinding
{
    std::vector<int> nodes;
    std::vector<Mat4> inverseBind;
    std::vector<Mat4> bindGlobals;
    std::vector<int> parents;
    std::vector<std::string> names;
    std::map<int, RigidAttachmentBinding> rigidAttachments;
};

// glTF's jointGlobal * inverseBind maps source bind positions into posed scene
// coordinates. Default node transforms need not be the skin's bind pose.
static std::vector<SkinnedTetCageAPI::mat4f> computeApiBoneSkinningMatricesFromGlobals(
    const std::vector<Mat4>& globals,
    const GltfImportBinding& binding)
{
    std::vector<SkinnedTetCageAPI::mat4f> out(binding.nodes.size());
    for (std::size_t bone = 0; bone < binding.nodes.size(); ++bone)
    {
        out[bone] = toApi(globals[static_cast<std::size_t>(binding.nodes[bone])] * binding.inverseBind[bone]);
    }
    return out;
}

// Converts the glTF node hierarchy into the API bone-ID hierarchy. glTF joint
// nodes may have ordinary transform nodes between them, so each joint walks to
// its nearest ancestor that is also in skin.joints. Extra identity API bones
// (used only to make sparse IDs addressable) remain roots.
static std::vector<int> buildApiBoneParentIndices(
    const GltfModel& model,
    int skinIndex,
    std::size_t apiBoneMatrixCount)
{
    std::vector<int> parents(
        std::max<std::size_t>(1u, apiBoneMatrixCount), -1);
    if (skinIndex < 0 || skinIndex >= static_cast<int>(model.skins.size()))
        return parents;

    const Skin& skin = model.skins[static_cast<std::size_t>(skinIndex)];
    std::unordered_map<int, int> boneForNode;
    for (std::size_t bone = 0; bone < skin.joints.size(); ++bone)
        boneForNode[skin.joints[bone]] = static_cast<int>(bone);

    for (std::size_t bone = 0;
         bone < skin.joints.size() && bone < parents.size();
         ++bone)
    {
        int node = skin.joints[bone];
        if (node < 0 || static_cast<std::size_t>(node) >= model.parent.size())
            continue;
        node = model.parent[static_cast<std::size_t>(node)];
        while (node >= 0)
        {
            const auto found = boneForNode.find(node);
            if (found != boneForNode.end())
            {
                parents[bone] = found->second;
                break;
            }
            if (static_cast<std::size_t>(node) >= model.parent.size()) break;
            node = model.parent[static_cast<std::size_t>(node)];
        }
    }
    return parents;
}

// Preserve the flattened API-bone names beside the hierarchy. Names are a
// sample-side convenience for cage-LOD presets and diagnostics; the reusable
// API intentionally remains independent of glTF naming conventions.
static std::vector<std::string> buildApiBoneNames(
    const GltfModel& model,
    int skinIndex,
    std::size_t apiBoneMatrixCount)
{
    std::vector<std::string> names(
        std::max<std::size_t>(1u, apiBoneMatrixCount));
    if (skinIndex < 0 || skinIndex >= static_cast<int>(model.skins.size()))
        return names;
    const Skin& skin = model.skins[static_cast<std::size_t>(skinIndex)];
    for (std::size_t bone = 0;
         bone < skin.joints.size() && bone < names.size(); ++bone)
    {
        const int node = skin.joints[bone];
        if (node >= 0 && static_cast<std::size_t>(node) < model.nodes.size())
            names[bone] = model.nodes[static_cast<std::size_t>(node)].name;
    }
    return names;
}

static GltfImportBinding buildGltfImportBinding(
    const GltfModel& model,
    const std::vector<Mat4>& defaultGlobals,
    int skinIndex)
{
    GltfImportBinding binding;
    std::unordered_map<int, int> boneForNode;
    if (skinIndex >= 0)
    {
        const Skin& skin = model.skins[static_cast<std::size_t>(skinIndex)];
        binding.nodes = skin.joints;
        binding.inverseBind = skin.inverseBind;
        binding.inverseBind.resize(binding.nodes.size());
        binding.parents = buildApiBoneParentIndices(model, skinIndex, binding.nodes.size());
        binding.names = buildApiBoneNames(model, skinIndex, binding.nodes.size());
        for (std::size_t bone = 0; bone < binding.nodes.size(); ++bone)
        {
            const int node = binding.nodes[bone];
            if (node < 0 || static_cast<std::size_t>(node) >= model.nodes.size())
                throw std::runtime_error("glTF skin references an invalid joint node");
            if (!boneForNode.emplace(node, static_cast<int>(bone)).second)
                throw std::runtime_error("glTF skin contains duplicate joint nodes");
            binding.bindGlobals.push_back(inverseAffine(binding.inverseBind[bone]));
        }
    }
    std::vector<bool> animated(model.nodes.size(), false);
    for (const Animation& animation : model.animations)
        for (const AnimationChannel& channel : animation.channels)
            if (channel.targetNode >= 0 && static_cast<std::size_t>(channel.targetNode) < animated.size() &&
                (channel.path == "translation" || channel.path == "rotation" || channel.path == "scale"))
                animated[static_cast<std::size_t>(channel.targetNode)] = true;

    forEachMeshNode(model, [&](int nodeIndex)
    {
        const Node& node = model.nodes[static_cast<std::size_t>(nodeIndex)];
        if (node.skin >= static_cast<int>(model.skins.size()))
            throw std::runtime_error("glTF mesh references an invalid skin");
        bool hasRigid = false;
        for (const Primitive& primitive : model.meshes[static_cast<std::size_t>(node.mesh)].primitives)
            if (node.skin < 0 || primitive.attributes.find("JOINTS_0") == primitive.attributes.end() ||
                primitive.attributes.find("WEIGHTS_0") == primitive.attributes.end()) hasRigid = true;
        if (!hasRigid) return;

        int parentBone = -1;
        bool independentMotion = false;
        for (int ancestor = nodeIndex; ancestor >= 0; ancestor = model.parent[static_cast<std::size_t>(ancestor)])
        {
            const auto joint = boneForNode.find(ancestor);
            if (joint != boneForNode.end()) { parentBone = joint->second; break; }
            independentMotion = independentMotion || animated[static_cast<std::size_t>(ancestor)];
        }
        // For an independent root attachment, the skin root provides a bind
        // coordinate reference only, not an artificial animation parent.
        const int anchorBone = parentBone >= 0 ? parentBone : (binding.bindGlobals.empty() ? -1 : 0);
        Mat4 restFromLocal = defaultGlobals[static_cast<std::size_t>(nodeIndex)];
        if (anchorBone >= 0)
            restFromLocal = binding.bindGlobals[static_cast<std::size_t>(anchorBone)] *
                inverseAffine(defaultGlobals[static_cast<std::size_t>(binding.nodes[static_cast<std::size_t>(anchorBone)])]) * restFromLocal;
        int bone = parentBone;
        if (bone < 0 || independentMotion)
        {
            bone = static_cast<int>(binding.nodes.size());
            binding.nodes.push_back(nodeIndex);
            binding.inverseBind.push_back(inverseAffine(restFromLocal));
            binding.bindGlobals.push_back(restFromLocal);
            binding.parents.push_back(parentBone);
            binding.names.push_back(node.name + " [rigid attachment]");
        }
        binding.rigidAttachments.emplace(nodeIndex, RigidAttachmentBinding{ bone, restFromLocal });
    });
    return binding;
}

static Vec3 evaluatePrimitiveObjectVertex(
    const AccessorReader& reader,
    const Primitive& prim,
    std::uint32_t vertexIndex)
{
    const auto posIt = prim.attributes.find("POSITION");
    if (posIt == prim.attributes.end()) throw std::runtime_error("Primitive missing POSITION attribute");

    // Skinned POSITION values stay in their authored bind coordinates. The
    // collector separately bakes rigid node offsets into that coordinate system.
    return reader.readVec3(posIt->second, vertexIndex);
}

struct BoneInfluence
{
    int boneID = 0;
    float weight = 1.0f;
};

struct GltfRawVertex
{
    VertexRef ref;
    Vec3 p;
    bool hasNormal = false;
    Vec3 normal;
    std::map<std::string, std::vector<float>> attributes;
    std::vector<BoneInfluence> influences;
};

struct GltfRawMesh
{
    std::vector<GltfRawVertex> vertices;
    std::vector<int> triangleIndices;
    std::vector<SampleIO::SourceTriangleProvenance> triangleProvenance;
    std::vector<int> triangleTangentFrameSigns;
    std::map<std::string, int> attributeComponentCounts;
};

static bool parseAttributeSetIndex(const std::string& name, const char* prefix, int& setIndex)
{
    const std::string p(prefix);
    if (name.size() <= p.size() || name.compare(0, p.size(), p) != 0) return false;

    int value = 0;
    for (std::size_t i = p.size(); i < name.size(); ++i)
    {
        const unsigned char ch = static_cast<unsigned char>(name[i]);
        if (!std::isdigit(ch)) return false;
        value = value * 10 + static_cast<int>(ch - '0');
    }
    setIndex = value;
    return true;
}

static std::vector<int> collectJointWeightSetIndices(const Primitive& prim)
{
    std::set<int> sets;
    for (const auto& kv : prim.attributes)
    {
        int setIndex = -1;
        if (!parseAttributeSetIndex(kv.first, "JOINTS_", setIndex)) continue;
        const std::string weightsName = std::string("WEIGHTS_") + std::to_string(setIndex);
        if (prim.attributes.find(weightsName) != prim.attributes.end()) sets.insert(setIndex);
    }
    return std::vector<int>(sets.begin(), sets.end());
}

static bool isJointOrWeightAttribute(const std::string& name)
{
    int ignored = -1;
    return parseAttributeSetIndex(name, "JOINTS_", ignored) ||
           parseAttributeSetIndex(name, "WEIGHTS_", ignored);
}

static int mergedAttributeComponentCount(
    const std::string& name,
    int previousCount,
    int newCount)
{
    if (newCount <= 0 || newCount > 64)
        throw std::runtime_error(
            "GLB source attribute '" + name + "' has an unsupported component count");
    if (previousCount <= 0 || previousCount == newCount) return newCount;

    // glTF permits COLOR_0 to be either VEC3 or VEC4.  Promote a mixed set to
    // RGBA and synthesize alpha = 1 for VEC3 primitives.
    if (name == "COLOR_0" &&
        ((previousCount == 3 && newCount == 4) ||
         (previousCount == 4 && newCount == 3)))
    {
        return 4;
    }

    throw std::runtime_error(
        "GLB source attribute '" + name +
        "' uses inconsistent component counts across primitives");
}

// Read all numbered JOINTS_n/WEIGHTS_n sets on a primitive, merge duplicate
// bone IDs, drop zero weights, and normalize.  The sample app later packs the
// result into a fixed stride specified by sourceBoneInfluenceCount.
static std::vector<BoneInfluence> readPrimitiveBoneInfluences(
    const AccessorReader& reader,
    const Primitive& prim,
    std::uint32_t vertexIndex,
    bool* outFoundSkinAttributes = nullptr)
{
    if (outFoundSkinAttributes) *outFoundSkinAttributes = false;

    const std::vector<int> sets = collectJointWeightSetIndices(prim);
    if (sets.empty())
    {
        return std::vector<BoneInfluence>{ BoneInfluence{ 0, 1.0f } };
    }

    if (outFoundSkinAttributes) *outFoundSkinAttributes = true;

    std::map<int, double> mergedWeights;
    for (int setIndex : sets)
    {
        const std::string jointsName = std::string("JOINTS_") + std::to_string(setIndex);
        const std::string weightsName = std::string("WEIGHTS_") + std::to_string(setIndex);
        const auto jointsIt = prim.attributes.find(jointsName);
        const auto weightsIt = prim.attributes.find(weightsName);
        if (jointsIt == prim.attributes.end() || weightsIt == prim.attributes.end()) continue;

        const std::array<std::uint32_t, 4> joints = reader.readUVec4(jointsIt->second, vertexIndex);
        const Vec4 wv = reader.readVec4(weightsIt->second, vertexIndex);
        const double w[4] = { wv.x, wv.y, wv.z, wv.w };
        for (int k = 0; k < 4; ++k)
        {
            if (!std::isfinite(w[k]) || w[k] <= 0.0) continue;
            mergedWeights[static_cast<int>(joints[k])] += w[k];
        }
    }

    double sum = 0.0;
    for (const auto& kv : mergedWeights) sum += kv.second;
    if (sum <= 1e-30)
    {
        return std::vector<BoneInfluence>{ BoneInfluence{ 0, 1.0f } };
    }

    std::vector<BoneInfluence> result;
    result.reserve(mergedWeights.size());
    for (const auto& kv : mergedWeights)
    {
        result.push_back(BoneInfluence{ kv.first, static_cast<float>(kv.second / sum) });
    }

    std::sort(result.begin(), result.end(), [](const BoneInfluence& a, const BoneInfluence& b)
    {
        if (a.weight != b.weight) return a.weight > b.weight;
        return a.boneID < b.boneID;
    });

    return result;
}

static vec3f toApi(const Vec3& p)
{
    return vec3f(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
}

static SkinnedTetCageAPI::mat4f toApi(const Mat4& m)
{
    SkinnedTetCageAPI::mat4f out;
    for (int i = 0; i < 16; ++i) out.m[i] = static_cast<float>(m.m[i]);
    return out;
}

static Vec3 fromApi(const vec3f& p)
{
    return Vec3(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
}

// Flatten all supported GLB/glTF triangle primitives into raw rest vertices,
// source triangles, skinning influences, and attributes.  This gives the API a
// simple mesh representation independent of glTF primitive boundaries.
static GltfRawMesh collectGltfRawMesh(
    const GltfModel& model, const AccessorReader& reader, const GltfImportBinding& binding)
{
    GltfRawMesh out;
    forEachMeshNode(model, [&](int nodeIndex)
    {
        const Node& node = model.nodes[nodeIndex];
        const Mesh& mesh = model.meshes[node.mesh];
        for (int pi = 0; pi < static_cast<int>(mesh.primitives.size()); ++pi)
        {
            const Primitive& prim = mesh.primitives[pi];
            const auto posIt = prim.attributes.find("POSITION");
            if (posIt == prim.attributes.end()) continue;

            const std::size_t vertexBase = out.vertices.size();
            const std::size_t vertexCount = reader.accessorCount(posIt->second);
            const auto normalIt = prim.attributes.find("NORMAL");
            const bool hasNormal = normalIt != prim.attributes.end() && reader.accessorCount(normalIt->second) == vertexCount;
            const bool skinned = node.skin >= 0 && !collectJointWeightSetIndices(prim).empty();
            const RigidAttachmentBinding* rigid = skinned ? nullptr : &binding.rigidAttachments.at(nodeIndex);
            const Mat4 inverseRest = rigid ? inverseAffine(rigid->restFromLocal) : Mat4::identity();

            struct PrimitiveAttribute
            {
                std::string name;
                int accessor = -1;
                int componentCount = 0;
            };
            std::vector<PrimitiveAttribute> primitiveAttributes;
            for (const auto& attribute : prim.attributes)
            {
                const std::string& name = attribute.first;
                if (name == "POSITION" || name == "NORMAL" ||
                    isJointOrWeightAttribute(name))
                {
                    continue;
                }

                if (reader.accessorCount(attribute.second) != vertexCount)
                {
                    throw std::runtime_error(
                        "GLB source attribute '" + name +
                        "' count does not match POSITION count");
                }
                const int componentCount = reader.accessorComponentCount(attribute.second);
                const auto previous = out.attributeComponentCounts.find(name);
                const int previousCount = previous == out.attributeComponentCounts.end()
                    ? 0
                    : previous->second;
                out.attributeComponentCounts[name] = mergedAttributeComponentCount(
                    name, previousCount, componentCount);
                primitiveAttributes.push_back(
                    PrimitiveAttribute{ name, attribute.second, componentCount });
            }

            for (std::size_t vi = 0; vi < vertexCount; ++vi)
            {
                GltfRawVertex rv;
                rv.ref = VertexRef{ nodeIndex, node.mesh, pi, static_cast<std::uint32_t>(vi) };
                rv.p = evaluatePrimitiveObjectVertex(reader, prim, static_cast<std::uint32_t>(vi));
                if (rigid) rv.p = transformPoint(rigid->restFromLocal, rv.p);
                if (hasNormal)
                {
                    rv.hasNormal = true;
                    rv.normal = reader.readVec3(normalIt->second, vi);
                    if (rigid)
                    {
                        const Vec3 n = rv.normal;
                        rv.normal = normalize(Vec3(
                            inverseRest.m[0]*n.x + inverseRest.m[1]*n.y + inverseRest.m[2]*n.z,
                            inverseRest.m[4]*n.x + inverseRest.m[5]*n.y + inverseRest.m[6]*n.z,
                            inverseRest.m[8]*n.x + inverseRest.m[9]*n.y + inverseRest.m[10]*n.z));
                    }
                }
                for (const PrimitiveAttribute& attribute : primitiveAttributes)
                {
                    std::vector<float>& values = rv.attributes[attribute.name];
                    values.resize(static_cast<std::size_t>(attribute.componentCount));
                    for (int component = 0; component < attribute.componentCount; ++component)
                    {
                        values[static_cast<std::size_t>(component)] = static_cast<float>(
                            reader.readComponent(attribute.accessor, vi, component));
                    }
                }
                if (rigid)
                {
                    rv.influences = { BoneInfluence{ rigid->bone, 1.0f } };
                    const auto tangent = rv.attributes.find("TANGENT");
                    if (tangent != rv.attributes.end() && tangent->second.size() == 4u)
                    {
                        auto& t = tangent->second;
                        const Mat4& m = rigid->restFromLocal;
                        const Vec3 direction = normalize(Vec3(m.m[0]*t[0] + m.m[4]*t[1] + m.m[8]*t[2],
                            m.m[1]*t[0] + m.m[5]*t[1] + m.m[9]*t[2],
                            m.m[2]*t[0] + m.m[6]*t[1] + m.m[10]*t[2]));
                        const double determinant = dot(Vec3(m.m[0], m.m[1], m.m[2]),
                            cross(Vec3(m.m[4], m.m[5], m.m[6]), Vec3(m.m[8], m.m[9], m.m[10])));
                        t[0] = static_cast<float>(direction.x); t[1] = static_cast<float>(direction.y);
                        t[2] = static_cast<float>(direction.z); if (determinant < 0.0) t[3] = -t[3];
                    }
                }
                else
                {
                    rv.influences = readPrimitiveBoneInfluences(reader, prim, static_cast<std::uint32_t>(vi));
                    for (const BoneInfluence& influence : rv.influences)
                        if (influence.weight > 0.0f && (influence.boneID < 0 ||
                            static_cast<std::size_t>(influence.boneID) >= model.skins[static_cast<std::size_t>(node.skin)].joints.size()))
                            throw std::runtime_error("glTF source vertex references a joint outside its skin");
                }
                out.vertices.push_back(rv);
            }

            if (prim.mode == 4)
            {
                const std::size_t indexCount = prim.indices >= 0 ? reader.accessorCount(prim.indices) : vertexCount;
                if ((indexCount % 3u) != 0u)
                    throw std::runtime_error("GLB TRIANGLES primitive index count is not divisible by three");
                const std::size_t triCount = indexCount / 3;
                for (std::size_t ti = 0; ti < triCount; ++ti)
                {
                    int tri[3];
                    bool valid = true;
                    for (int c = 0; c < 3; ++c)
                    {
                        const std::uint32_t local = prim.indices >= 0
                            ? reader.readIndex(prim.indices, ti * 3 + static_cast<std::size_t>(c))
                            : static_cast<std::uint32_t>(ti * 3 + static_cast<std::size_t>(c));
                        if (local >= vertexCount)
                        {
                            valid = false;
                            break;
                        }
                        tri[c] = static_cast<int>(vertexBase + static_cast<std::size_t>(local));
                    }
                    if (valid && tri[0] != tri[1] && tri[1] != tri[2] && tri[2] != tri[0])
                    {
                        out.triangleIndices.push_back(tri[0]);
                        out.triangleIndices.push_back(tri[1]);
                        out.triangleIndices.push_back(tri[2]);

                        SampleIO::SourceTriangleProvenance provenance;
                        provenance.sourceMaterialIndex = prim.material;
                        provenance.sourceNodeIndex = nodeIndex;
                        provenance.sourceMeshIndex = node.mesh;
                        provenance.sourcePrimitiveIndex = pi;
                        provenance.sourcePrimitiveTriangleIndex = static_cast<int>(ti);
                        out.triangleProvenance.push_back(provenance);
                        const int tangentFrameSign =
                            ti < prim.sourceTriangleTangentFrameSigns.size()
                                ? prim.sourceTriangleTangentFrameSigns[ti]
                                : 0;
                        out.triangleTangentFrameSigns.push_back(tangentFrameSign);
                    }
                }
            }
        }
    });
    if (out.vertices.empty()) throw std::runtime_error("No raw POSITION vertices found in the glTF/GLB file");
    if (out.triangleIndices.empty()) throw std::runtime_error("No raw TRIANGLES primitive indices found in the glTF/GLB file");
    if (out.triangleProvenance.size() != out.triangleIndices.size() / 3u)
        throw std::runtime_error("Internal GLB source triangle provenance is inconsistent");
    if (out.triangleTangentFrameSigns.size() != out.triangleProvenance.size())
        throw std::runtime_error("Internal GLB source triangle tangent-frame metadata is inconsistent");
    for (const SampleIO::SourceTriangleProvenance& provenance : out.triangleProvenance)
    {
        if (provenance.sourceMaterialIndex < -1 ||
            (provenance.sourceMaterialIndex >= 0 &&
             static_cast<std::size_t>(provenance.sourceMaterialIndex) >= model.materialCount))
        {
            throw std::runtime_error(
                "GLB primitive references a material outside the materials[] table");
        }
    }
    return out;
}

// Pack variable input influences from the GLB into fixed-stride arrays required
// by BuildInput.  The stride is at least four but grows to preserve models that
// contain JOINTS_1/WEIGHTS_1 or more sets.
static void fillSkinningSourceArrays(SampleIO::AnimationInput& out, const std::vector<GltfRawVertex>& gltfRaw)
{
    out.sourceBindVertices.clear();
    out.sourceBoneIDs.clear();
    out.sourceBoneWeights.clear();

    out.sourceBindVertices.reserve(gltfRaw.size());

    std::size_t totalInfluences = 0;
    std::size_t minInfluences = std::numeric_limits<std::size_t>::max();
    std::size_t maxInfluences = 0;

    std::vector<std::vector<BoneInfluence>> normalizedPerVertex;
    normalizedPerVertex.reserve(gltfRaw.size());

    for (const GltfRawVertex& rv : gltfRaw)
    {
        out.sourceBindVertices.push_back(toApi(rv.p));

        std::map<int, double> merged;
        for (const BoneInfluence& inf : rv.influences)
        {
            if (inf.boneID < 0) throw std::runtime_error("GLB source vertex contains a negative bone ID");
            if (!std::isfinite(inf.weight) || inf.weight < 0.0f) throw std::runtime_error("GLB source vertex contains an invalid bone weight");
            if (inf.weight > 0.0f) merged[inf.boneID] += static_cast<double>(inf.weight);
        }
        if (merged.empty()) merged[0] = 1.0;

        double sum = 0.0;
        for (const auto& kv : merged) sum += kv.second;
        if (sum <= 1e-30)
        {
            merged.clear();
            merged[0] = 1.0;
            sum = 1.0;
        }

        std::vector<BoneInfluence> influences;
        influences.reserve(merged.size());
        for (const auto& kv : merged)
        {
            influences.push_back(BoneInfluence{ kv.first, static_cast<float>(kv.second / sum) });
        }

        // Keep a stable canonical order for the fixed-stride source arrays.
        std::sort(influences.begin(), influences.end(), [](const BoneInfluence& a, const BoneInfluence& b)
        {
            return a.boneID < b.boneID;
        });

        minInfluences = std::min(minInfluences, influences.size());
        maxInfluences = std::max(maxInfluences, influences.size());
        totalInfluences += influences.size();
        normalizedPerVertex.push_back(std::move(influences));
    }

    if (gltfRaw.empty())
    {
        minInfluences = 0;
        maxInfluences = 0;
        out.sourceBoneInfluenceCount = 4;
    }
    else
    {
        out.sourceBoneInfluenceCount = static_cast<int>(std::max<std::size_t>(4, maxInfluences));
    }

    const std::size_t stride = static_cast<std::size_t>(out.sourceBoneInfluenceCount);
    if (gltfRaw.size() > static_cast<std::size_t>(std::numeric_limits<std::size_t>::max() / std::max<std::size_t>(1, stride)))
    {
        throw std::runtime_error("Too many source vertices for fixed-stride source bone arrays");
    }
    out.sourceBoneIDs.assign(gltfRaw.size() * stride, 0);
    out.sourceBoneWeights.assign(gltfRaw.size() * stride, 0.0f);

    for (std::size_t vi = 0; vi < normalizedPerVertex.size(); ++vi)
    {
        const std::vector<BoneInfluence>& influences = normalizedPerVertex[vi];
        const std::size_t base = vi * stride;
        for (std::size_t k = 0; k < influences.size(); ++k)
        {
            out.sourceBoneIDs[base + k] = influences[k].boneID;
            out.sourceBoneWeights[base + k] = influences[k].weight;
        }
    }

    const double avgInfluences = gltfRaw.empty() ? 0.0 : static_cast<double>(totalInfluences) / static_cast<double>(gltfRaw.size());
    std::cout << "GLB/source skinning vertices for tet transfer: " << out.sourceBindVertices.size() << "\n";
    std::cout << "GLB/source fixed-stride influences per vertex: stride = " << out.sourceBoneInfluenceCount
              << ", actual min = " << minInfluences
              << ", actual avg = " << avgInfluences
              << ", actual max = " << maxInfluences
              << ", flat slots = " << out.sourceBoneIDs.size() << "\n";
}

static std::vector<float> defaultSourceAttributeTuple(
    const std::string& name,
    int componentCount)
{
    std::vector<float> tuple(static_cast<std::size_t>(componentCount), 0.0f);
    if (name == "COLOR_0")
    {
        for (int component = 0; component < std::min(componentCount, 4); ++component)
            tuple[static_cast<std::size_t>(component)] = 1.0f;
    }
    else if (name == "TANGENT")
    {
        if (componentCount > 0) tuple[0] = 1.0f;
        if (componentCount > 3) tuple[3] = 1.0f;
    }
    return tuple;
}

// Forward raw source triangles, provenance, and attributes to the API.
// NORMAL is repaired after clipping; COLOR_0, TEXCOORD_n, TANGENT, and custom
// semantics are linearly interpolated.  Missing attributes on a primitive use
// the contract defaults (white color, zero UV/custom data, canonical tangent).
static void fillSourceRestTrianglesAndAttributes(SampleIO::AnimationInput& out, const GltfRawMesh& raw)
{
    out.sourceTriangleIndices = raw.triangleIndices;
    out.sourceTriangleProvenance = raw.triangleProvenance;
    out.sourceTriangleTangentFrameSigns = raw.triangleTangentFrameSigns;
    out.sourceAttributes.clear();

    if (out.sourceTriangleProvenance.size() != out.sourceTriangleIndices.size() / 3u)
        throw std::runtime_error("GLB source triangle provenance count is inconsistent");
    if (out.sourceTriangleTangentFrameSigns.size() != out.sourceTriangleProvenance.size())
        throw std::runtime_error("GLB source triangle tangent-frame count is inconsistent");

    bool anyNormal = false;
    for (const GltfRawVertex& rv : raw.vertices)
    {
        if (rv.hasNormal)
        {
            anyNormal = true;
            break;
        }
    }

    if (anyNormal)
    {
        std::vector<Vec3> generatedNormals(raw.vertices.size(), Vec3(0.0, 0.0, 0.0));
        for (std::size_t triangle = 0; triangle < raw.triangleIndices.size(); triangle += 3u)
        {
            const int ia = raw.triangleIndices[triangle + 0u];
            const int ib = raw.triangleIndices[triangle + 1u];
            const int ic = raw.triangleIndices[triangle + 2u];
            const Vec3 face = cross(
                raw.vertices[static_cast<std::size_t>(ib)].p - raw.vertices[static_cast<std::size_t>(ia)].p,
                raw.vertices[static_cast<std::size_t>(ic)].p - raw.vertices[static_cast<std::size_t>(ia)].p);
            generatedNormals[static_cast<std::size_t>(ia)] = generatedNormals[static_cast<std::size_t>(ia)] + face;
            generatedNormals[static_cast<std::size_t>(ib)] = generatedNormals[static_cast<std::size_t>(ib)] + face;
            generatedNormals[static_cast<std::size_t>(ic)] = generatedNormals[static_cast<std::size_t>(ic)] + face;
        }

        SkinnedTetCageAPI::VertexAttribute normal;
        normal.name = "NORMAL";
        normal.componentCount = 3;
        normal.renormalizeAfterClipping = true;
        normal.values.resize(raw.vertices.size() * 3, 0.0f);
        for (std::size_t i = 0; i < raw.vertices.size(); ++i)
        {
            Vec3 n = raw.vertices[i].hasNormal
                ? normalize(raw.vertices[i].normal)
                : normalize(generatedNormals[i]);
            if (!(dot(n, n) > 1.0e-20)) n = Vec3(0.0, 1.0, 0.0);
            normal.values[i * 3 + 0] = static_cast<float>(n.x);
            normal.values[i * 3 + 1] = static_cast<float>(n.y);
            normal.values[i * 3 + 2] = static_cast<float>(n.z);
        }
        out.sourceAttributes.push_back(std::move(normal));
    }

    for (const auto& channel : raw.attributeComponentCounts)
    {
        SkinnedTetCageAPI::VertexAttribute attribute;
        attribute.name = channel.first;
        attribute.componentCount = channel.second;
        attribute.renormalizeAfterClipping = false;
        attribute.values.reserve(
            raw.vertices.size() * static_cast<std::size_t>(attribute.componentCount));

        const std::vector<float> defaults = defaultSourceAttributeTuple(
            attribute.name, attribute.componentCount);
        for (const GltfRawVertex& vertex : raw.vertices)
        {
            std::vector<float> tuple = defaults;
            const auto found = vertex.attributes.find(attribute.name);
            if (found != vertex.attributes.end())
            {
                const std::vector<float>& source = found->second;
                if (source.size() > tuple.size())
                    throw std::runtime_error(
                        "Internal GLB source attribute tuple is wider than its merged channel");
                std::copy(source.begin(), source.end(), tuple.begin());
                if (attribute.name == "COLOR_0" &&
                    source.size() == 3u && tuple.size() == 4u)
                {
                    tuple[3] = 1.0f;
                }
            }
            attribute.values.insert(
                attribute.values.end(), tuple.begin(), tuple.end());
        }
        out.sourceAttributes.push_back(std::move(attribute));
    }

    std::cout << "Raw GLB/source triangles for cage construction and clipped per-tet surface meshes: "
              << (out.sourceTriangleIndices.size() / 3) << "\n";
    std::cout << "GLB/source clipped vertex attributes passed to API: "
              << out.sourceAttributes.size();
    if (!out.sourceAttributes.empty())
    {
        std::cout << " (";
        for (std::size_t i = 0; i < out.sourceAttributes.size(); ++i)
        {
            if (i != 0u) std::cout << ", ";
            std::cout << out.sourceAttributes[i].name;
        }
        std::cout << ")";
    }
    std::cout << "\n";
    std::cout << "GLB/source triangle material provenance records: "
              << out.sourceTriangleProvenance.size() << "\n";
}


static Vec3 transformApiPoint(
    const SkinnedTetCageAPI::mat4f& matrix,
    const Vec3& point)
{
    const double x = static_cast<double>(matrix.m[0]) * point.x +
        static_cast<double>(matrix.m[4]) * point.y +
        static_cast<double>(matrix.m[8]) * point.z +
        static_cast<double>(matrix.m[12]);
    const double y = static_cast<double>(matrix.m[1]) * point.x +
        static_cast<double>(matrix.m[5]) * point.y +
        static_cast<double>(matrix.m[9]) * point.z +
        static_cast<double>(matrix.m[13]);
    const double z = static_cast<double>(matrix.m[2]) * point.x +
        static_cast<double>(matrix.m[6]) * point.y +
        static_cast<double>(matrix.m[10]) * point.z +
        static_cast<double>(matrix.m[14]);
    const double w = static_cast<double>(matrix.m[3]) * point.x +
        static_cast<double>(matrix.m[7]) * point.y +
        static_cast<double>(matrix.m[11]) * point.z +
        static_cast<double>(matrix.m[15]);
    if (!std::isfinite(w) || std::abs(w) <= 1.0e-30)
        return Vec3(
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN(),
            std::numeric_limits<double>::quiet_NaN());
    return Vec3(x / w, y / w, z / w);
}

// Validate the actual bind transforms obtained from inverse bind matrices.
// The default (unanimated) node hierarchy is a pose, not an identity guarantee.
// Rigid attachments use their baked bind basis and exactly one positive weight.
static void validateSampleBindPoseRestSpace(
    const SampleIO::AnimationInput& input,
    const GltfRawMesh& raw,
    const std::vector<SkinnedTetCageAPI::mat4f>& bindMatrices)
{
    if (input.sourceBindVertices.empty() || bindMatrices.empty()) return;
    if (raw.vertices.size() != input.sourceBindVertices.size())
        throw std::runtime_error(
            "Internal GLB rest-space validation vertex count is inconsistent");

    Vec3 minimum = fromApi(input.sourceBindVertices.front());
    Vec3 maximum = minimum;
    double coordinateScale = std::max({
        1.0,
        std::abs(minimum.x),
        std::abs(minimum.y),
        std::abs(minimum.z) });
    for (const vec3f& stored : input.sourceBindVertices)
    {
        const Vec3 point = fromApi(stored);
        minimum.x = std::min(minimum.x, point.x);
        minimum.y = std::min(minimum.y, point.y);
        minimum.z = std::min(minimum.z, point.z);
        maximum.x = std::max(maximum.x, point.x);
        maximum.y = std::max(maximum.y, point.y);
        maximum.z = std::max(maximum.z, point.z);
        coordinateScale = std::max({
            coordinateScale,
            std::abs(point.x),
            std::abs(point.y),
            std::abs(point.z) });
    }
    coordinateScale = std::max(coordinateScale, length(maximum - minimum));
    const double tolerance = coordinateScale * 2.0e-5;

    double maximumResidual = 0.0;
    std::size_t maximumResidualVertex = 0;
    for (std::size_t vertex = 0;
         vertex < input.sourceBindVertices.size();
         ++vertex)
    {
        const Vec3 rest = fromApi(input.sourceBindVertices[vertex]);
        Vec3 reconstructed;
        double usedWeight = 0.0;
        const std::size_t base = vertex *
            static_cast<std::size_t>(input.sourceBoneInfluenceCount);
        for (int influence = 0;
             influence < input.sourceBoneInfluenceCount;
             ++influence)
        {
            const std::size_t slot = base + static_cast<std::size_t>(influence);
            const double weight = static_cast<double>(input.sourceBoneWeights[slot]);
            if (!(weight > 0.0)) continue;
            const int bone = input.sourceBoneIDs[slot];
            if (bone < 0 || static_cast<std::size_t>(bone) >= bindMatrices.size())
                throw std::runtime_error(
                    "GLB rest-space validation found a source bone outside the bind-matrix table");
            reconstructed += transformApiPoint(
                bindMatrices[static_cast<std::size_t>(bone)], rest) * weight;
            usedWeight += weight;
        }
        if (!(usedWeight > 1.0e-30))
            throw std::runtime_error(
                "GLB rest-space validation found a source vertex with no positive skinning weight");
        reconstructed = reconstructed / usedWeight;
        const double residual = length(reconstructed - rest);
        if (!std::isfinite(residual))
            throw std::runtime_error(
                "GLB bind-pose skinning produced a non-finite rest-space position");
        if (residual > maximumResidual)
        {
            maximumResidual = residual;
            maximumResidualVertex = vertex;
        }
    }

    if (maximumResidual > tolerance)
    {
        std::ostringstream message;
        message << "glTF imported bind-coordinate validation failed: bind-pose residual "
                << maximumResidual << " exceeds tolerance " << tolerance
                << " at source vertex " << maximumResidualVertex
                << " (mesh node " << raw.vertices[maximumResidualVertex].ref.node << ").";
        throw std::runtime_error(message.str());
    }
    std::cout << "GLB bind-pose rest-space validation: maximum residual = "
              << maximumResidual << ", tolerance = " << tolerance << "\n";
}

// The simplified builder uses the raw glTF surface directly. Adaptive topology,
// skin-weight fitting, diagnostics, and optional optimization all consume the
// same source positions, triangles, influences, and sampled bone matrices.
static SampleIO::AnimationInput buildRawSourceInput(
    const GltfModel& model,
    bool buildBoneSkinningMatrices,
    int threadCount,
    const SampleIO::RuntimeSamplingRequest& runtimeSampling)
{
    SampleIO::AnimationInput out;
    out.normalTextureAssets = model.normalTextureAssets;
    AccessorReader reader(model);
    const bool needAnyBoneMatrices = buildBoneSkinningMatrices;
    enforceSampleSingleSkin(model);
    const int primarySkin = choosePrimarySkinForBoneMatrices(model);
    const std::vector<Mat4> defaultGlobals = computeGlobalMatrices(model, PoseSample{ -1, 0.0 });
    const GltfImportBinding binding = buildGltfImportBinding(model, defaultGlobals, primarySkin);
    GltfRawMesh raw = collectGltfRawMesh(model, reader, binding);
    bool animatedMorphs = false;
    for (const Animation& animation : model.animations)
        for (const AnimationChannel& channel : animation.channels)
            animatedMorphs = animatedMorphs || channel.path == "weights";
    if (animatedMorphs)
        std::cout << "WARNING: morph-weight animation is not imported; cage quality covers skeletal/node motion only.\n";
    fillSkinningSourceArrays(out, raw.vertices);
    fillSourceRestTrianglesAndAttributes(out, raw);

    const SampleIO::GltfNormalTextureAssetMetadata& normalAssets =
        out.normalTextureAssets;
    if (normalAssets.normalMappedMaterialCount > 0u)
    {
        std::cout << "glTF normal-texture metadata validation:\n";
        std::cout << "  normal-mapped materials = "
                  << normalAssets.normalMappedMaterialCount
                  << ", referenced external images = "
                  << normalAssets.referencedExternalImageCount
                  << ", referenced embedded images = "
                  << normalAssets.referencedEmbeddedImageCount << "\n";
        std::cout << "  original source-triangle tangent frames: +1 = "
                  << normalAssets.consistentPositiveTriangleCount
                  << ", -1 = "
                  << normalAssets.consistentNegativeTriangleCount
                  << ", mixed/undefined = "
                  << normalAssets.mixedSignTriangleCount << "\n";
        for (const SampleIO::GltfImageMetadata& image : normalAssets.images)
        {
            if (!image.externalFile) continue;
            std::cout << "  resolved image[" << image.imageIndex << "]: "
                      << image.uri << " -> "
                      << image.resolvedExternalPath.string() << "\n";
            std::error_code imageError;
            if (!fs::is_regular_file(image.resolvedExternalPath, imageError) || imageError)
                std::cout << "  WARNING: normal texture image unavailable; cage construction "
                             "does not require image bytes. Material reference retained.\n";
        }
        if (normalAssets.mixedSignTriangleCount > 0u)
        {
            std::cout << "  WARNING: mixed-sign source triangles require the "
                         "per-triangle tangent reconstruction fallback; emitted "
                         "fragment tf records will report status 0.\n";
        }
    }
    else if (normalAssets.proceduralNormalTexturesDeclared)
    {
        std::cout << "glTF root extras declare procedural normal textures, but no "
                     "material has normalTexture; normal mapping remains disabled.\n";
    }

    std::cout << "Cage construction and direct-error sampling surface = glTF bind-coordinate source triangles\n";
    out.boneParentIndices = binding.parents;
    out.boneNames = binding.names;
    for (const Mat4& bind : binding.bindGlobals)
        out.boneBindJointPositions.push_back(toApi(Vec3(bind.m[12], bind.m[13], bind.m[14])));
    std::vector<SkinnedTetCageAPI::mat4f> bindMatrices;
    for (std::size_t bone = 0; bone < binding.nodes.size(); ++bone)
        bindMatrices.push_back(toApi(binding.bindGlobals[bone] * binding.inverseBind[bone]));
    validateSampleBindPoseRestSpace(out, raw, bindMatrices);
    const std::size_t originalBones = primarySkin >= 0 ? model.skins[static_cast<std::size_t>(primarySkin)].joints.size() : 0u;
    std::cout << "glTF binding: original skin bones = " << originalBones
              << ", rigid mesh nodes = " << binding.rigidAttachments.size()
              << ", helper bones = " << binding.nodes.size() - originalBones
              << ", API bones = " << binding.nodes.size() << "\n";
    if (!needAnyBoneMatrices)
    {
        std::cout << "Animation sampling skipped because this invocation needs no animated error/optimization work\n";
        return out;
    }

    if (buildBoneSkinningMatrices)
    {
        std::vector<PoseSample> samples;
        if (runtimeSampling.uniformSampleCount > 0 && !model.animations.empty())
        {
            for (int ai = 0; ai < static_cast<int>(model.animations.size()); ++ai)
            {
                if (!hasNodeAnimation(model.animations[ai])) continue;
                double t0 = std::numeric_limits<double>::infinity();
                double t1 = -std::numeric_limits<double>::infinity();
                for (const AnimationSampler& sampler : model.animations[static_cast<std::size_t>(ai)].samplers)
                    for (double time : sampler.times) { t0 = std::min(t0, time); t1 = std::max(t1, time); }
                if (!std::isfinite(t0) || !std::isfinite(t1)) { t0 = 0.0; t1 = 0.0; }
                for (int sample = 0; sample < runtimeSampling.uniformSampleCount; ++sample)
                {
                    const double u = runtimeSampling.uniformSampleCount > 1
                        ? static_cast<double>(sample) / static_cast<double>(runtimeSampling.uniformSampleCount - 1)
                        : 0.0;
                    samples.push_back(PoseSample{ai, t0 + (t1 - t0) * u});
                }
            }
        }
        else
            samples = buildPoseSamples(model, runtimeSampling.runtimeKeyIntervalSubdivisions);
        if (samples.empty()) samples.push_back(PoseSample{ -1, 0.0 });
        std::cout << "Pose samples: " << samples.size();
        std::cout << "\n";

        out.boneSkinningMatrices.resize(samples.size());
        out.runtimePoseInfo.resize(samples.size());
        for (std::size_t sampleIndex = 0;
             sampleIndex < samples.size();
             ++sampleIndex)
        {
            const PoseSample& sample = samples[sampleIndex];
            SkinnedTetCageAPI::RuntimePoseInfo& info =
                out.runtimePoseInfo[sampleIndex];
            info.animationIndex = sample.animation;
            info.timeSeconds = sample.time;
            if (sample.animation >= 0 &&
                sample.animation < static_cast<int>(model.animations.size()))
            {
                info.animationName =
                    model.animations[static_cast<std::size_t>(sample.animation)].name;
            }
        }
        sampleParallelFor(0, samples.size(), threadCount, [&](std::size_t sampleIndex)
        {
            const std::vector<Mat4> globals =
                computeGlobalMatrices(model, samples[sampleIndex]);
            out.boneSkinningMatrices[sampleIndex] =
                computeApiBoneSkinningMatricesFromGlobals(
                    globals,
                    binding);
        }, 1);
    }



    return out;
}

struct FaceKey
{
    int a = 0, b = 0, c = 0;
    FaceKey() = default;
    FaceKey(int aa, int bb, int cc)
    {
        int v[3] = { aa, bb, cc };
        std::sort(v, v + 3);
        a = v[0]; b = v[1]; c = v[2];
    }
    bool operator==(const FaceKey& o) const { return a == o.a && b == o.b && c == o.c; }
};

struct FaceKeyHash
{
    std::size_t operator()(const FaceKey& f) const
    {
        std::size_t h = 1469598103934665603ull;
        h ^= static_cast<std::size_t>(f.a); h *= 1099511628211ull;
        h ^= static_cast<std::size_t>(f.b); h *= 1099511628211ull;
        h ^= static_cast<std::size_t>(f.c); h *= 1099511628211ull;
        return h;
    }
};

struct BoundaryFace
{
    int a = 0, b = 0, c = 0;
};

// Compute the external triangular faces of the tet cage for OBJ preview.  The
// actual tet connectivity is still written as non-standard t records.
static std::vector<BoundaryFace> computeBoundaryFaces(const std::vector<vec3f>& vertices, const std::vector<int>& tetIndices)
{
    if (tetIndices.size() % 4 != 0) throw std::runtime_error("Tet index array size must be divisible by 4");
    struct FaceRecord
    {
        int count = 0;
        BoundaryFace oriented;
    };
    std::unordered_map<FaceKey, FaceRecord, FaceKeyHash> faces;
    faces.reserve(tetIndices.size());

    auto addFace = [&](int a, int b, int c, int opp)
    {
        if (a < 0 || b < 0 || c < 0 || opp < 0 ||
            a >= static_cast<int>(vertices.size()) || b >= static_cast<int>(vertices.size()) ||
            c >= static_cast<int>(vertices.size()) || opp >= static_cast<int>(vertices.size()))
        {
            throw std::runtime_error("Tet index out of range while computing boundary faces");
        }
        BoundaryFace f{ a, b, c };
        const Vec3 pa = fromApi(vertices[a]);
        const Vec3 pb = fromApi(vertices[b]);
        const Vec3 pc = fromApi(vertices[c]);
        const Vec3 po = fromApi(vertices[opp]);
        Vec3 n = cross(pb - pa, pc - pa);
        if (dot(n, po - pa) > 0.0) std::swap(f.b, f.c);

        FaceKey key(a, b, c);
        auto& rec = faces[key];
        rec.count += 1;
        rec.oriented = f;
    };

    for (std::size_t i = 0; i < tetIndices.size(); i += 4)
    {
        const int v0 = tetIndices[i + 0];
        const int v1 = tetIndices[i + 1];
        const int v2 = tetIndices[i + 2];
        const int v3 = tetIndices[i + 3];
        addFace(v1, v2, v3, v0);
        addFace(v0, v3, v2, v1);
        addFace(v0, v1, v3, v2);
        addFace(v0, v2, v1, v3);
    }

    std::vector<BoundaryFace> out;
    for (const auto& kv : faces)
    {
        if (kv.second.count == 1) out.push_back(kv.second.oriented);
    }
    return out;
}

// Simple blue-to-red debug ramp used by direct reconstruction-error OBJ output.
static Vec3 errorHeatColor(double t)
{
    t = clampd(t, 0.0, 1.0);
    if (t < 0.25)
    {
        const double u = t / 0.25;
        return Vec3(0.0, u, 1.0);
    }
    if (t < 0.50)
    {
        const double u = (t - 0.25) / 0.25;
        return Vec3(0.0, 1.0, 1.0 - u);
    }
    if (t < 0.75)
    {
        const double u = (t - 0.50) / 0.25;
        return Vec3(u, 1.0, 0.0);
    }

    const double u = (t - 0.75) / 0.25;
    return Vec3(1.0, 1.0 - u, 0.0);
}


// Deterministic per-tetrahedron material color.  We use a small integer hash
// instead of OBJ vertex colors so every clipped mini-mesh group can have one
// distinct color while keeping the OBJ vertex records compact: v x y z.
static Vec3 tetGroupDebugColor(std::size_t tetIndex)
{
    std::uint32_t h = static_cast<std::uint32_t>(tetIndex + 1u);
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    h ^= h >> 16;

    const double r = 0.28 + 0.67 * static_cast<double>((h >>  0) & 255u) / 255.0;
    const double g = 0.28 + 0.67 * static_cast<double>((h >>  8) & 255u) / 255.0;
    const double b = 0.28 + 0.67 * static_cast<double>((h >> 16) & 255u) / 255.0;
    return Vec3(r, g, b);
}

static void writeTetGroupMaterialLibrary(
    const fs::path& mtlPath,
    const std::vector<SkinnedTetCageAPI::ClippedTetSurfaceMesh>& meshes)
{
    sample_utilities::io::ensureOutputParentDirectory(mtlPath);
    std::ofstream mtl(mtlPath, std::ios::binary);
    if (!mtl) throw std::runtime_error("Cannot write clipped per-tet material library: " + mtlPath.string());

    mtl << std::setprecision(17);
    mtl << "# One material per non-empty clipped tetrahedron group.\n";
    mtl << "# Materials color each tet mini-mesh uniformly without per-vertex RGB data.\n\n";

    for (const SkinnedTetCageAPI::ClippedTetSurfaceMesh& mesh : meshes)
    {
        const std::size_t faceCount = mesh.triangleIndices.size() / 3;
        if (mesh.vertices.empty() || faceCount == 0) continue;

        const Vec3 c = tetGroupDebugColor(static_cast<std::size_t>(std::max(mesh.tetIndex, 0)));
        mtl << "newmtl clipped_tet_" << mesh.tetIndex << "\n";
        mtl << "Ka " << (0.15 * c.x) << " " << (0.15 * c.y) << " " << (0.15 * c.z) << "\n";
        mtl << "Kd " << c.x << " " << c.y << " " << c.z << "\n";
        mtl << "Ks 0.04 0.04 0.04\n";
        mtl << "Ns 8\n";
        mtl << "d 1\n";
        mtl << "illum 2\n\n";
    }
}

static bool tetContainsVertex(
    const std::vector<int>& tetIndices,
    std::size_t tetIndex,
    int vertex)
{
    const std::size_t begin = tetIndex * 4u;
    return std::find(
        tetIndices.begin() + static_cast<std::ptrdiff_t>(begin),
        tetIndices.begin() + static_cast<std::ptrdiff_t>(begin + 4u),
        vertex) != tetIndices.begin() + static_cast<std::ptrdiff_t>(begin + 4u);
}

static void validateDeformationRegionObjMetadata(
    const SkinnedTetCageAPI::BuildResult& metadata,
    std::size_t vertexCount,
    const std::vector<int>& tetIndices)
{
    const std::size_t tetCount = tetIndices.size() / 4u;
    if (metadata.tetVertices.size() != vertexCount ||
        metadata.tetIndices != tetIndices ||
        metadata.tetDeformationRegion.size() != tetCount ||
        metadata.vertexDeformationRegion.size() != vertexCount ||
        metadata.vertexDeformationSplitRoot.size() != vertexCount)
    {
        throw std::runtime_error(
            "Deformation-region OBJ metadata does not match the final cage topology");
    }
    if (metadata.deformationRegionCutFaces.size() !=
        metadata.deformationRegionSeparationStats.cutInterfaceCount)
    {
        throw std::runtime_error(
            "Deformation-region OBJ cut-face count disagrees with the separation statistics");
    }
    for (int root : metadata.vertexDeformationSplitRoot)
    {
        if (root < 0)
        {
            throw std::runtime_error(
                "Deformation-region OBJ metadata contains a negative split-root ID");
        }
    }

    for (const TetCageAPI::DeformationRegionCutFace& cut :
         metadata.deformationRegionCutFaces)
    {
        if (cut.tetA < 0 || cut.tetB < 0 || cut.tetA == cut.tetB ||
            static_cast<std::size_t>(cut.tetA) >= tetCount ||
            static_cast<std::size_t>(cut.tetB) >= tetCount)
        {
            throw std::runtime_error(
                "Deformation-region cut-face OBJ metadata contains an invalid tet pair");
        }
        bool hasCopiedSideVertex = false;
        for (std::size_t corner = 0; corner < 3u; ++corner)
        {
            const int root = cut.splitRootVertices[corner];
            const int sideA = cut.tetAVertices[corner];
            const int sideB = cut.tetBVertices[corner];
            if (root < 0 ||
                (corner > 0u && root == cut.splitRootVertices[corner - 1u]) ||
                (corner == 2u && root == cut.splitRootVertices[0]))
            {
                throw std::runtime_error(
                    "Deformation-region cut-face OBJ metadata contains invalid split-root IDs");
            }
            if (sideA < 0 || sideB < 0 ||
                static_cast<std::size_t>(sideA) >= vertexCount ||
                static_cast<std::size_t>(sideB) >= vertexCount ||
                !tetContainsVertex(tetIndices, static_cast<std::size_t>(cut.tetA), sideA) ||
                !tetContainsVertex(tetIndices, static_cast<std::size_t>(cut.tetB), sideB))
            {
                throw std::runtime_error(
                    "Deformation-region cut-face OBJ metadata contains a side vertex outside its owning tet");
            }
            if (metadata.vertexDeformationSplitRoot[static_cast<std::size_t>(sideA)] != root ||
                metadata.vertexDeformationSplitRoot[static_cast<std::size_t>(sideB)] != root)
            {
                throw std::runtime_error(
                    "Deformation-region cut-face OBJ side vertices disagree with split-root lineage");
            }
            hasCopiedSideVertex = hasCopiedSideVertex || sideA != sideB;
            for (std::size_t previous = 0; previous < corner; ++previous)
            {
                if (sideA == cut.tetAVertices[previous] ||
                    sideB == cut.tetBVertices[previous])
                {
                    throw std::runtime_error(
                        "Deformation-region cut-face OBJ metadata contains a degenerate side face");
                }
            }
        }
        if (!hasCopiedSideVertex)
        {
            throw std::runtime_error(
                "Deformation-region cut-face OBJ metadata describes an interface with no copied vertex");
        }
    }
}


} // anonymous namespace

namespace SampleIO
{

namespace
{
void writePoseFeedbackRecord(std::ostream& out,const SkinnedTetCageAPI::PoseFeedbackStats& feedback)
{
    const auto number=[&](double value){if(std::isfinite(value))out<<value;else out<<"null";};
    out<<"{\"executed\":"<<(feedback.executed?"true":"false")<<",\"converged\":"<<(feedback.converged?"true":"false")
        <<",\"validationPoseCount\":"<<feedback.validationPoseCount<<",\"addedPoses\":[";
    for(std::size_t i=0;i<feedback.addedPoses.size();++i)
    {if(i)out<<',';out<<"{\"animation\":"<<feedback.addedPoses[i].animationIndex<<",\"time\":"<<feedback.addedPoses[i].timeSeconds<<'}';}
    out<<"],\"rounds\":[";
    for(std::size_t i=0;i<feedback.rounds.size();++i)
    {
        if(i)out<<',';const auto& round=feedback.rounds[i];
        out<<"{\"constructionPoseCount\":"<<round.constructionPoseCount<<",\"checkedPoseCount\":"<<round.checkedPoseCount
            <<",\"foldedTetCount\":"<<round.foldedTetCount<<",\"invalidTetCount\":"<<round.invalidTetCount
            <<",\"uncoveredFallbackTetCount\":"<<round.uncoveredFallbackTetCount<<",\"addedPoseCount\":"<<round.addedPoseCount
            <<",\"minimumSignedVolumeRatio\":";number(round.minimumSignedVolumeRatio);
        out<<",\"minimumShape\":";number(round.minimumShape);out<<",\"minimumSingularValue\":";number(round.minimumSingularValue);out<<'}';
    }
    out<<"]}";
}
}

SkinnedTetCageAPI::PoseFeedbackStats validateOriginalPoseHoldout(const fs::path& path,
    SkinnedTetCageAPI::BuildInput& input,SkinnedTetCageAPI::BuildResult& result,
    const SkinnedTetCageAPI::BuildOptions& options,std::size_t feedbackSamples,std::size_t holdoutSamples)
{
    auto poses=makePoseFeedbackInput(path,holdoutSamples);
    std::vector<SkinnedTetCageAPI::RuntimePoseInfo> excluded;
    if(feedbackSamples){auto feedback=makePoseFeedbackInput(path,feedbackSamples);excluded=std::move(feedback.validationPoses);}
    const auto same=[](const auto& a,const auto& b){return a.animationIndex==b.animationIndex&&std::abs(a.timeSeconds-b.timeSeconds)<1e-12;};
    poses.validationPoses.erase(std::remove_if(poses.validationPoses.begin(),poses.validationPoses.end(),[&](const auto& p)
    {
        return std::any_of(input.runtimePoseInfo.begin(),input.runtimePoseInfo.end(),[&](const auto& q){return same(p,q);}) ||
            std::any_of(excluded.begin(),excluded.end(),[&](const auto& q){return same(p,q);});
    }),poses.validationPoses.end());
    if(poses.validationPoses.empty())throw std::runtime_error("Independent pose holdout contains no new original times");
    SkinnedTetCageAPI::PoseFeedbackOptions limits;limits.maximumRebuilds=0;limits.maximumAddedPoses=0;limits.maximumAddedPosesPerRound=0;
    auto feedback=std::move(result.poseFeedback);
    // The existing API validator receives the already-final field once. With
    // zero work budgets a failed holdout is rejected before any pose is added.
    auto checked=SkinnedTetCageAPI::buildTetCageWithPoseFeedback(input,options,poses,limits,
        [&](const auto&,const auto&,double){return std::move(result);});
    auto holdout=std::move(checked.poseFeedback);checked.poseFeedback=std::move(feedback);result=std::move(checked);
    std::cout<<"Independent original-pose holdout: "<<holdout.validationPoseCount<<" disjoint times, no fitting or feedback updates\n";
    return holdout;
}

void writePoseQualityJson(const fs::path& path,const SkinnedTetCageAPI::PoseFeedbackStats& feedback,
    const SkinnedTetCageAPI::PoseFeedbackStats& holdout)
{
    sample_utilities::io::ensureOutputParentDirectory(path);std::ofstream out(path);out.imbue(std::locale::classic());out<<std::setprecision(17);
    if(!out)throw std::runtime_error("Cannot open pose-quality output: "+path.string());
    out<<"{\"schema\":\"TetCageAPI.PoseQuality\",\"version\":1,\"poseFeedback\":";writePoseFeedbackRecord(out,feedback);
    out<<",\"independentHoldout\":";writePoseFeedbackRecord(out,holdout);out<<"}\n";out.flush();
    if(!out)throw std::runtime_error("Cannot write pose-quality output: "+path.string());
}

void writeBuildConfigurationSearchJson(const fs::path& path,const SkinnedTetCageAPI::BuildConfigurationSearchResult& search,
    const AutomaticSearchReportInfo* reportInfo)
{
    sample_utilities::io::ensureOutputParentDirectory(path);std::ofstream out(path);out.imbue(std::locale::classic());out<<std::setprecision(17);
    if(!out)throw std::runtime_error("Cannot open automatic-search output: "+path.string());
    const auto quoted=[&](const std::string& value)
    {
        out<<'"';for(unsigned char c:value)
        {if(c=='"' || c=='\\')out<<'\\'<<static_cast<char>(c);else if(c=='\n')out<<"\\n";else if(c=='\r')out<<"\\r";else if(c=='\t')out<<"\\t";
            else if(c<32)out<<'?';else out<<static_cast<char>(c);}out<<'"';
    };
    out<<"{\"schema\":\"TetCageAPI.AutomaticBuild\",\"version\":1,\"accepted\":"<<(search.accepted?"true":"false")
        <<",\"searchComplete\":"<<(search.searchComplete?"true":"false")<<",\"budgetExhausted\":"<<(search.budgetExhausted?"true":"false")
        <<",\"staticInput\":"<<(search.staticInput?"true":"false")<<",\"seconds\":"<<search.seconds<<",\"selectedAttempt\":";
    if(search.selectedAttempt<search.attempts.size())out<<search.selectedAttempt;else out<<"null";
    if(reportInfo)
    {
        using Objective=SkinnedTetCageAPI::BuildConfigurationObjective;
        out<<",\"objective\":";quoted(reportInfo->objective==Objective::MeanError?"error":
            reportInfo->objective==Objective::InfluenceCount?"influences":"first-valid");
        out<<",\"errorMetric\":";if(reportInfo->errorMetric.empty())out<<"null";else quoted(reportInfo->errorMetric);
        out<<",\"errorSamplesPerClip\":"<<reportInfo->errorSamplesPerClip<<",\"errorPoses\":[";
        for(std::size_t i=0;i<reportInfo->errorPoses.size();++i)
        {if(i)out<<',';const auto& pose=reportInfo->errorPoses[i];out<<"{\"animation\":"<<pose.animationIndex<<",\"time\":"<<pose.timeSeconds<<'}';}
        out<<']';
    }
    out<<",\"preferredInfluences\":"<<search.resolvedPreferredInfluences<<",\"selectionPoseCount\":"<<search.selectionPoseCount
        <<",\"maximumInfluences\":"<<search.maximumInfluences<<",\"maximumAttempts\":"<<search.maximumAttempts
        <<",\"maximumExportedTets\":"<<search.maximumExportedTets
        <<",\"holdoutGridSamples\":"<<search.holdoutGridSamples
        <<",\"holdoutPoseCount\":"<<search.holdoutPoseCount<<",\"holdoutRejectedEpochs\":"<<search.holdoutRejectedEpochs<<",\"failure\":";quoted(search.failure);
    out<<",\"requiredPoseCounts\":[";
    for(std::size_t i=0;i<search.requiredPoseCounts.size();++i){if(i)out<<',';out<<search.requiredPoseCounts[i];}out<<']';
    out<<",\"minimumVolumeRatio\":"<<search.selectedValidationOptions.skeletonAdaptive.minimumRuntimeSignedVolumeRatio
        <<",\"minimumShape\":"<<search.selectedValidationOptions.skeletonAdaptive.minimumRuntimeShape
        <<",\"minimumSingularValue\":"<<search.selectedValidationOptions.skeletonAdaptive.normalPoseMinimumSingularValue;
    out<<",\"skinningModel\":";quoted(SkinnedTetCageAPI::skinningModelName(search.selectedOptions.optimization.skinningModel));
    const auto& binding=search.cage.skinningBindTransform;
    out<<",\"bindNormalized\":"<<(binding.enabled()?"true":"false")<<",\"bindScale\":"<<binding.uniformScale<<",\"attempts\":[";
    for(std::size_t i=0;i<search.attempts.size();++i)
    {
        if(i)out<<',';const auto& attempt=search.attempts[i];
        out<<"{\"initialPoseCount\":"<<attempt.initialPoseCount<<",\"controlCells\":"<<attempt.controlCells
            <<",\"paddingFraction\":"<<attempt.paddingFraction<<",\"influenceCount\":"<<attempt.influenceCount<<",\"validationEpoch\":"<<attempt.validationEpoch
            <<",\"rootCells\":"<<attempt.rootCells<<",\"meanErrorPercentOfDiagonal\":"<<attempt.meanErrorPercentOfDiagonal
            <<",\"maximumSampleDistance\":"<<attempt.maximumSampleDistance<<",\"starOptimizationSweeps\":"<<attempt.starOptimizationSweeps
            <<",\"starOptimizationIterations\":"<<attempt.starOptimizationIterations<<",\"optimizationIterations\":"<<attempt.optimizationIterations
            <<",\"budgetRefinement\":"<<(attempt.budgetRefinement?"true":"false")
            <<",\"errorMeasured\":"<<(attempt.errorMeasured?"true":"false")<<",\"errorScore\":";
        if(attempt.errorMeasured)out<<attempt.meanError;else out<<"null";
        out<<",\"acceptedSelection\":"<<(attempt.acceptedSelection?"true":"false")<<",\"acceptedHoldout\":"<<(attempt.acceptedHoldout?"true":"false")
            <<",\"fatal\":"<<(attempt.fatal?"true":"false")<<",\"failureKind\":"<<static_cast<int>(attempt.failure)<<",\"reason\":";quoted(attempt.reason);
        out<<",\"seconds\":"<<attempt.seconds<<",\"tetCount\":"<<attempt.tetCount<<",\"maximumPositiveInfluences\":"<<attempt.maximumPositiveInfluences
            <<",\"totalPositiveInfluences\":"<<attempt.totalPositiveInfluences<<",\"startedTransactions\":"<<attempt.startedTransactions
            <<",\"completedTransactions\":"<<attempt.completedTransactions<<",\"fittingPoses\":[";
        for(std::size_t p=0;p<attempt.fittingPoses.size();++p)
        {if(p)out<<',';out<<"{\"animation\":"<<attempt.fittingPoses[p].animationIndex<<",\"time\":"<<attempt.fittingPoses[p].timeSeconds<<'}';}
        out<<"],\"feedback\":";writePoseFeedbackRecord(out,attempt.feedback);out<<'}';
    }
    out<<"],\"independentHoldout\":";writePoseFeedbackRecord(out,search.independentHoldout);out<<"}\n";out.flush();
    if(!out)throw std::runtime_error("Cannot write automatic-search output: "+path.string());
}

void writeSkeletonAdaptiveQualityJson(const fs::path& path,
                                     const SkinnedTetCageAPI::BuildResult& result,
                                     const std::vector<SourceTriangleProvenance>& sourceTriangleProvenance)
{
    const auto& quality = result.skeletonAdaptiveQuality;
    if (!quality.computed || quality.tetFallbackReasons.size() != result.tetIndices.size()/4 ||
        result.skeletonAdaptiveRepair.tets.size() != quality.tetFallbackReasons.size() ||
        quality.clippedTriangleFallbackReasons.size() != result.clippedTetSurfaceMeshes.size())
        throw std::runtime_error("SkeletonAdaptive quality JSON requires a completed SkeletonAdaptive result");
    if (!sourceTriangleProvenance.empty() &&
        sourceTriangleProvenance.size() != quality.sourceTriangleFallbackReasons.size())
        throw std::runtime_error("SkeletonAdaptive quality JSON source provenance count is inconsistent");
    const char* policy = "report";
    if (quality.appliedPolicy == SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequirePositiveVolume) policy = "positive";
    if (quality.appliedPolicy == SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequireNormalTransport) policy = "normal";
    if (quality.appliedPolicy == SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequireVolumeRatioAndShape) policy = "volume-shape";
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream out(path);
    if (!out) throw std::runtime_error("Cannot open SkeletonAdaptive quality output: " + path.string());
    out.imbue(std::locale::classic());
    out << std::setprecision(17);
    const auto array = [&](const auto& values)
    {
        out << '[';
        for (std::size_t i = 0; i < values.size(); ++i)
        { if (i) out << ','; out << +values[i]; }
        out << ']';
    };
    const auto number = [&](double value)
    { if (std::isfinite(value)) out << value; else out << "null"; };
    out << "{\n  \"schema\":\"TetCageAPI.SkeletonAdaptiveQuality\",\n  \"version\":1,\n"
        << "  \"policy\":\"" << policy << "\",\n  \"sampledPoseCount\":" << quality.sampledPoseCount
        << ",\n  \"minimumSingularValueThreshold\":" << quality.minimumSingularValueThreshold
        << ",\n  \"minimumRuntimeSignedVolumeRatio\":" << quality.minimumRuntimeSignedVolumeRatio
        << ",\n  \"minimumRuntimeShape\":" << quality.minimumRuntimeShape
        << ",\n  \"reasonBits\":{\"nonPositiveVolume\":1,\"insufficientNormalTransport\":2,\"insufficientVolumeRatio\":4,\"insufficientShape\":8},\n"
        << "  \"directRequiredTetCount\":" << quality.directRequiredTetCount
        << ",\n  \"directRequiredSourceTriangleCount\":" << quality.directRequiredSourceTriangleCount
        << ",\n  \"directRequiredClippedTriangleCount\":" << quality.directRequiredClippedTriangleCount
        << ",\n  \"tetFallbackReasons\":"; array(quality.tetFallbackReasons);
    // Aggregate policy counters make matched-tet ablations reproducible
    // without parsing human-oriented console output.
    const auto& construction = result.skeletonAdaptiveStats;
    out << ",\n  \"constructionStats\":{";
    out << "\n    \"controlTetCount\":" << construction.controlSampledTetCount
        << ",\n    \"rootTetCount\":" << construction.rootTetCount
        << ",\n    \"activeTetCount\":" << construction.activeTetCount
        << ",\n    \"criterionSplitCount\":" << construction.criterionSplitCount
        << ",\n    \"closureSplitCount\":" << construction.closureSplitCount
        << ",\n    \"refinementPassCount\":" << construction.refinementPassCount
        << ",\n    \"sampleBudgetsReached\":" << (construction.sampleBudgetsReached ? "true" : "false")
        << ",\n    \"depthLimited\":" << (construction.depthLimited ? "true" : "false")
        << ",\n    \"requiredDominantBoneCount\":" << construction.requiredDominantBoneCount
        << ",\n    \"representedDominantBoneCount\":" << construction.representedDominantBoneCount
        << ",\n    \"coverageSplitCount\":" << construction.coverageSplitCount
        << ",\n    \"jointCollarTetCount\":" << std::count(result.tetSkeletonJointCollar.begin(), result.tetSkeletonJointCollar.end(), 1u)
        << ",\n    \"sourceContinuationMustLinkFaceCount\":" << construction.sourceContinuationMustLinkFaceCount
        << ",\n    \"connectivityCutVetoCount\":" << construction.connectivityCutVetoCount
        << ",\n    \"vertexConnectedComponentCount\":" << construction.vertexConnectedComponentCount
        << ",\n    \"faceConnectedComponentCount\":" << construction.faceConnectedComponentCount
        << ",\n    \"initiallyRuntimeInvalidTetCount\":" << construction.initiallyRuntimeInvalidTetCount
        << ",\n    \"runtimeInvalidTetCount\":" << construction.runtimeInvalidTetCount
        << ",\n    \"runtimeQualityRepairedTetCount\":" << construction.runtimeQualityRepairedTetCount
        << ",\n    \"runtimeQualityRepairPassesExecuted\":" << construction.runtimeQualityRepairPassesExecuted
        << ",\n    \"runtimeQualityRepairProposalCount\":" << construction.runtimeQualityRepairProposalCount
        << ",\n    \"runtimeQualityRepairMoveCount\":" << construction.runtimeQualityRepairMoveCount
        << ",\n    \"beforeRepairNonPositiveTetCount\":" << construction.beforeRepairNonPositiveTetCount
        << ",\n    \"repairedTetCount\":" << construction.repairedTetCount
        << ",\n    \"nonPositiveSampledTetCount\":" << construction.nonPositiveSampledTetCount
        << ",\n    \"finalPassIterationCount\":" << construction.finalPassIterationCount
        << ",\n    \"finalPassAccepted\":" << (construction.finalPassAccepted ? "true" : "false");
    out << ",\n    \"meanDistanceBudget\":"; number(construction.meanDistanceBudget);
    out << ",\n    \"maximumDistanceBudget\":"; number(construction.maximumDistanceBudget);
    out << ",\n    \"finalMeanDistance\":"; number(construction.finalMeanDistance);
    out << ",\n    \"finalMaximumDistance\":"; number(construction.finalMaximumDistance);
    out << ",\n    \"minimumSampledSignedVolumeRatio\":"; number(construction.minimumSampledSignedVolumeRatio);
    out << ",\n    \"minimumSampledShape\":"; number(construction.minimumSampledShape);
    out << ",\n    \"minimumSampledSingularValue\":"; number(construction.minimumSampledSingularValue);
    out << ",\n    \"maximumSampledConditionNumber\":"; number(construction.maximumSampledConditionNumber);
    out << "\n  },\n  \"tetSkeletonDomainBone\":"; array(result.tetSkeletonDomainBone);
    out << ",\n  \"tetSkeletonJointCollar\":"; array(result.tetSkeletonJointCollar);
    out << ",\n  \"sourceBoneToCageBone\":"; array(result.sourceBoneToCageBone);
    out << ",\n  \"gpuOptimizerExecuted\":" << (result.skeletonAdaptiveStats.gpuOptimizerExecuted ? "true" : "false")
        << ",\n  \"gpuSparseCheckpointCount\":" << result.skeletonAdaptiveStats.gpuSparseCheckpointCount
        << ",\n  \"gpuRejectedSparseCheckpointCount\":" << result.skeletonAdaptiveStats.gpuRejectedSparseCheckpointCount;
    out << ",\n  \"cpuOptimizerExecuted\":" << (result.skeletonAdaptiveStats.cpuOptimizerExecuted ? "true" : "false")
        << ",\n  \"cpuSparseCheckpointCount\":" << result.skeletonAdaptiveStats.cpuSparseCheckpointCount
        << ",\n  \"cpuRejectedSparseCheckpointCount\":" << result.skeletonAdaptiveStats.cpuRejectedSparseCheckpointCount;
    out<<",\n  \"poseFeedback\":";writePoseFeedbackRecord(out,result.poseFeedback);
    out<<",\n  \"skinningBindTransform\":{\"sourceBoneCount\":"<<result.skinningBindTransform.sourceBoneCount
        <<",\"uniformScale\":"<<result.skinningBindTransform.uniformScale<<",\"sourceBoneIndices\":";
    array(result.skinningBindTransform.sourceBoneIndices);out<<'}';
    out << ",\n  \"tetSkeletonLodDirectRequired\":"; array(result.tetSkeletonLodDirectRequired);
    out << ",\n  \"cageLodEnabled\":" << (result.skeletonAdaptiveStats.cageLodEnabled ? "true" : "false")
        << ",\n  \"cageLodDirectTetCount\":" << result.skeletonAdaptiveStats.cageLodDirectTetCount;
    out << ",\n  \"unsafePoseDiagnosticsCaptured\":" << (quality.unsafePoseDiagnosticsCaptured ? "true" : "false")
        << ",\n  \"tetUnsafePoseOffsets\":"; array(quality.tetUnsafePoseOffsets);
    out << ",\n  \"unsafePoseIndices\":"; array(quality.unsafePoseIndices);
    out << ",\n  \"unsafePoseReasons\":"; array(quality.unsafePoseReasons);
    out << ",\n  \"sourceTriangleFallbackReasons\":"; array(quality.sourceTriangleFallbackReasons);
    out << ",\n  \"sourceTriangleProvenance\":[";
    for (std::size_t t = 0; t < sourceTriangleProvenance.size(); ++t)
    {
        if (t) out << ',';
        const auto& provenance = sourceTriangleProvenance[t];
        out << "{\"materialIndex\":" << provenance.sourceMaterialIndex
            << ",\"nodeIndex\":" << provenance.sourceNodeIndex
            << ",\"meshIndex\":" << provenance.sourceMeshIndex
            << ",\"primitiveIndex\":" << provenance.sourcePrimitiveIndex
            << ",\"primitiveTriangleIndex\":" << provenance.sourcePrimitiveTriangleIndex << '}';
    }
    out << ']';
    out << ",\n  \"tets\":[";
    for (std::size_t t = 0; t < result.skeletonAdaptiveRepair.tets.size(); ++t)
    {
        const auto& diagnostic = result.skeletonAdaptiveRepair.tets[t];
        if (t) out << ',';
        out << "{\"tetIndex\":" << t << ",\"minimumSignedVolumeRatio\":";
        number(diagnostic.finalMinimumSignedVolumeRatio);
        out << ",\"minimumSingularValue\":"; number(diagnostic.finalMinimumSingularValue);
        out << ",\"minimumShape\":"; number(diagnostic.finalMinimumShape);
        out << ",\"runtimeInvalidPoseCount\":" << diagnostic.finalRuntimeInvalidPoseCount;
        out << ",\"maximumConditionNumber\":"; number(diagnostic.finalMaximumConditionNumber);
        out << ",\"nonPositivePoseCount\":" << diagnostic.finalNonPositivePoseCount
            << ",\"normalPoseCount\":" << diagnostic.finalNormalPoseCount << '}';
    }
    out << "],\n  \"clippedMeshes\":[";
    for (std::size_t m = 0; m < result.clippedTetSurfaceMeshes.size(); ++m)
    {
        if (m) out << ',';
        const auto& mesh = result.clippedTetSurfaceMeshes[m];
        out << "{\"tetIndex\":" << mesh.tetIndex << ",\"sourceTriangleForTriangle\":";
        array(mesh.sourceTriangleForTriangle);
        out << ",\"triangleFallbackReasons\":"; array(quality.clippedTriangleFallbackReasons[m]);
        out << '}';
    }
    out << "]\n}\n";
    out.flush();
    if (!out) throw std::runtime_error("Cannot write SkeletonAdaptive quality output: " + path.string());
}

const char* gltfExternalResourceKindName(GltfExternalResourceKind kind)
{
    switch (kind)
    {
    case GltfExternalResourceKind::Buffer: return "buffer";
    case GltfExternalResourceKind::Image: return "image";
    }
    return "unknown";
}

std::vector<GltfExternalResource> collectGltfExternalResources(
    const fs::path& gltfPath)
{
    const GltfModel model = loadGltf(gltfPath);
    std::vector<GltfExternalResource> resources;

    auto collect = [&](const char* tableName,
                       GltfExternalResourceKind kind)
    {
        const Json* table = model.root.get(tableName);
        if (!table) return;
        if (!table->isArray())
        {
            throw std::runtime_error(
                std::string("glTF ") + tableName + " must be an array");
        }
        for (std::size_t index = 0; index < table->arrayValue.size(); ++index)
        {
            const Json& item = table->arrayValue[index];
            if (!item.isObject())
            {
                throw std::runtime_error(
                    std::string("glTF ") + tableName +
                    " entry must be an object");
            }
            const std::string uri = item.stringOr("uri", "");
            if (uri.empty() || startsWithAsciiCaseInsensitive(uri, "data:"))
                continue;
            GltfExternalResource resource;
            resource.kind = kind;
            resource.tableIndex = static_cast<int>(index);
            resource.uri = uri;
            resource.resolvedPath = resolveExternalQualificationResource(
                gltfPath,
                uri,
                kind == GltfExternalResourceKind::Buffer
                    ? "glTF buffer"
                    : "glTF image");
            resources.push_back(std::move(resource));
        }
    };

    collect("buffers", GltfExternalResourceKind::Buffer);
    collect("images", GltfExternalResourceKind::Image);
    return resources;
}

AnimationInput loadAnimationInput(
    const fs::path& gltfPath,
    bool buildBoneSkinningMatrices,
    int threadCount,
    const RuntimeSamplingRequest& runtimeSampling)
{
    GltfModel model = loadGltf(gltfPath);
    std::cout << "Loaded glTF: " << model.meshes.size() << " meshes, "
              << model.nodes.size() << " nodes, " << model.skins.size()
              << " skins, " << model.animations.size() << " animations\n";
    return buildRawSourceInput(
        model,
        buildBoneSkinningMatrices,
        threadCount,
        runtimeSampling);
}

void writeRuntimePoseBank(const std::filesystem::path& path, const AnimationInput& input)
{
    const std::size_t bones=input.boneParentIndices.size();
    if(input.skinningBindTransform.enabled() || bones==0 || input.boneNames.size()!=bones ||
       input.boneSkinningMatrices.empty() || input.runtimePoseInfo.size()!=input.boneSkinningMatrices.size())
        throw std::runtime_error("Runtime pose bank requires complete original-bind matrices, palette and pose metadata");
    // Validate before opening the output so invalid input cannot truncate a bank.
    for(std::size_t frame=0;frame<input.boneSkinningMatrices.size();++frame)
    {
        const auto& info=input.runtimePoseInfo[frame];
        if(info.animationIndex < -1 || !std::isfinite(info.timeSeconds) || input.boneSkinningMatrices[frame].size()!=bones)
            throw std::runtime_error("Runtime pose bank has inconsistent frame metadata or palette size");
        for(const auto& matrix:input.boneSkinningMatrices[frame])for(float value:matrix.m)
            if(!std::isfinite(value))throw std::runtime_error("Runtime pose bank rejects non-finite matrix values");
    }
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream out(path);out.imbue(std::locale::classic());
    if(!out)throw std::runtime_error("Could not create runtime pose bank: "+path.string());
    out<<"TetCagePoseBank 1\nframes "<<input.boneSkinningMatrices.size()<<" bones "<<bones<<'\n';
    for(std::size_t bone=0;bone<bones;++bone)
        out<<"bone "<<bone<<' '<<input.boneParentIndices[bone]<<' '<<std::quoted(input.boneNames[bone])<<'\n';
    for(std::size_t frame=0;frame<input.boneSkinningMatrices.size();++frame)
    {
        const auto& info=input.runtimePoseInfo[frame];
        out<<std::setprecision(std::numeric_limits<double>::max_digits10)<<"frame "<<frame<<' '
            <<info.animationIndex<<' '<<info.timeSeconds<<' '<<std::quoted(info.animationName)<<'\n';
        out<<std::setprecision(std::numeric_limits<float>::max_digits10);
        for(std::size_t bone=0;bone<bones;++bone)
        {
            out<<"matrix "<<bone;
            for(float value:input.boneSkinningMatrices[frame][bone].m)out<<' '<<value;
            out<<'\n';
        }
    }
    out<<"end\n";out.close();
    if(!out)throw std::runtime_error("Could not finish runtime pose bank: "+path.string());
}

void readRuntimePoseBank(const std::filesystem::path& path, AnimationInput& input)
{
    const std::size_t bones=input.boneParentIndices.size();
    if(input.skinningBindTransform.enabled() || bones==0 || input.boneNames.size()!=bones)
        throw std::runtime_error("Load runtime pose banks before bind preparation with a complete source palette");
    std::ifstream in(path);in.imbue(std::locale::classic());
    if(!in)throw std::runtime_error("Could not read runtime pose bank: "+path.string());
    const auto token=[&](const char* expected)
    {
        std::string value;if(!(in>>value) || value!=expected)
            throw std::runtime_error(std::string("Runtime pose bank expected ")+expected);
    };
    token("TetCagePoseBank");int version=0;
    if(!(in>>version) || version!=1)throw std::runtime_error("Unsupported runtime pose bank version");
    token("frames");std::size_t frameCount=0,fileBones=0;
    if(!(in>>frameCount) || frameCount==0 || frameCount>1000000)
        throw std::runtime_error("Runtime pose bank frame count must be between1and1000000");
    token("bones");
    if(!(in>>fileBones) || fileBones!=bones)throw std::runtime_error("Runtime pose bank palette size differs from source");
    for(std::size_t bone=0;bone<bones;++bone)
    {
        token("bone");std::size_t index=0;int parent=0;std::string name;
        if(!(in>>index>>parent>>std::quoted(name)) || index!=bone || parent!=input.boneParentIndices[bone] || name!=input.boneNames[bone])
            throw std::runtime_error("Runtime pose bank bone order/names/parents differ from source");
    }
    std::vector<std::vector<SkinnedTetCageAPI::mat4f>> matrices;
    std::vector<SkinnedTetCageAPI::RuntimePoseInfo> infos;
    matrices.reserve(std::min<std::size_t>(frameCount,1024));infos.reserve(std::min<std::size_t>(frameCount,1024));
    for(std::size_t frame=0;frame<frameCount;++frame)
    {
        token("frame");std::size_t index=0;SkinnedTetCageAPI::RuntimePoseInfo info;
        if(!(in>>index>>info.animationIndex>>info.timeSeconds>>std::quoted(info.animationName)) ||
           index!=frame || info.animationIndex < -1 || !std::isfinite(info.timeSeconds))
            throw std::runtime_error("Runtime pose bank has invalid frame metadata");
        std::vector<SkinnedTetCageAPI::mat4f> values(bones);
        for(std::size_t bone=0;bone<bones;++bone)
        {
            token("matrix");std::size_t boneIndex=0;
            if(!(in>>boneIndex) || boneIndex!=bone)throw std::runtime_error("Runtime pose bank matrix order differs from palette");
            for(float& value:values[bone].m)
                if(!(in>>value) || !std::isfinite(value))throw std::runtime_error("Runtime pose bank matrix is truncated or non-finite");
        }
        matrices.push_back(std::move(values));infos.push_back(std::move(info));
    }
    token("end");std::string trailing;
    if(in>>trailing)throw std::runtime_error("Runtime pose bank has trailing data");
    // Transactional replacement only after all data and palette checks pass.
    input.boneSkinningMatrices=std::move(matrices);input.runtimePoseInfo=std::move(infos);
}

SkinnedTetCageAPI::BuildInput makeBuildInput(const AnimationInput& input)
{
    SkinnedTetCageAPI::BuildInput out;
    out.boneSkinningMatrices = input.boneSkinningMatrices;
    out.runtimePoseInfo = input.runtimePoseInfo;
    out.boneParentIndices = input.boneParentIndices;
    out.skeletonCageBoneRemap = input.skeletonCageBoneRemap;
    out.boneBindJointPositions = input.boneBindJointPositions;
    out.sourceBindVertices = input.sourceBindVertices;
    out.sourceTriangleIndices = input.sourceTriangleIndices;
    out.sourceBoneInfluenceCount = input.sourceBoneInfluenceCount;
    out.sourceBoneIDs = input.sourceBoneIDs;
    out.sourceBoneWeights = input.sourceBoneWeights;
    out.sourceAttributes = input.sourceAttributes;
    out.skinningBindTransform = input.skinningBindTransform;
    return out;
}

static void prepareOwnedSkinningFields(AnimationInput& input,
    SkinnedTetCageAPI::SurfaceExclusionInput* exclusions,
    const std::function<void(SkinnedTetCageAPI::BuildInput&)>& operation)
{
    const bool hadBinding=input.skinningBindTransform.enabled();
    if(input.boneSkinningMatrices.empty() || input.boneNames.size()!=input.boneSkinningMatrices.front().size())
        throw std::runtime_error("Bind normalization requires the original named bone namespace");
    SkinnedTetCageAPI::BuildInput working;working.sourceBoneInfluenceCount=input.sourceBoneInfluenceCount;
    const auto swapFields=[&]
    {
        working.boneSkinningMatrices.swap(input.boneSkinningMatrices);
        working.boneParentIndices.swap(input.boneParentIndices);
        working.boneBindJointPositions.swap(input.boneBindJointPositions);
        working.sourceBindVertices.swap(input.sourceBindVertices);
        working.sourceBoneIDs.swap(input.sourceBoneIDs);working.sourceBoneWeights.swap(input.sourceBoneWeights);
        working.skeletonCageBoneRemap.swap(input.skeletonCageBoneRemap);
        std::swap(working.skinningBindTransform,input.skinningBindTransform);
        if(exclusions)std::swap(working.surfaceExclusion,*exclusions);
    };
    swapFields();
    try{operation(working);}
    catch(...){swapFields();throw;}
    swapFields();
    const auto& binding=input.skinningBindTransform;
    if(!binding.enabled() || hadBinding)return;
    for(std::size_t b=0;b<binding.sourceBoneIndices.size();++b)
        if(b!=static_cast<std::size_t>(binding.sourceBoneIndices[b]))input.boneNames[b]=std::move(input.boneNames[static_cast<std::size_t>(binding.sourceBoneIndices[b])]);
    input.boneNames.resize(binding.sourceBoneIndices.size());
    std::cout<<"Static bind normalization: scale = "<<binding.uniformScale<<", original/active bones = "
        <<binding.sourceBoneCount<<'/'<<binding.sourceBoneIndices.size()<<"; original animation curves unchanged\n";
}

void normalizeSkinningBindSpace(AnimationInput& input,SkinnedTetCageAPI::SurfaceExclusionInput* exclusions)
{
    prepareOwnedSkinningFields(input,exclusions,[](SkinnedTetCageAPI::BuildInput& working)
        {(void)SkinnedTetCageAPI::normalizeSkinningBindSpace(working);});
}

void prepareAutomaticBuildInput(AnimationInput& input,SkinnedTetCageAPI::BuildOptions& options,
    const SkinnedTetCageAPI::BuildConfigurationSearchOptions& search,SkinnedTetCageAPI::SurfaceExclusionInput* exclusions)
{
    prepareOwnedSkinningFields(input,exclusions,[&](SkinnedTetCageAPI::BuildInput& working)
        {SkinnedTetCageAPI::prepareAutomaticBuildInput(working,options,search);});
    std::cout<<"Automatic input representation: "<<SkinnedTetCageAPI::skinningModelName(options.optimization.skinningModel)
        <<", static bind normalized = "<<(input.skinningBindTransform.enabled()?1:0)<<"; original animation unchanged\n";
}

SkinnedTetCageAPI::PoseFeedbackInput makePoseFeedbackInput(const fs::path& path,std::size_t samplesPerClip)
{
    if(samplesPerClip<2)throw std::runtime_error("Pose feedback needs at least two validation samples per clip");
    auto model=std::make_shared<GltfModel>(loadGltf(path));
    const auto defaults=computeGlobalMatrices(*model,PoseSample{-1,0});
    auto binding=std::make_shared<GltfImportBinding>(buildGltfImportBinding(*model,defaults,choosePrimarySkinForBoneMatrices(*model)));
    SkinnedTetCageAPI::PoseFeedbackInput request;request.sampleInOriginalBindSpace=true;
    for(std::size_t clip=0;clip<model->animations.size();++clip)
    {
        if(!hasNodeAnimation(model->animations[clip]))continue;
        std::set<double> keys;
        for(const auto& sampler:model->animations[clip].samplers)for(double time:sampler.times)keys.insert(time);
        if(keys.empty())keys.insert(0.0);
        const auto make=[&](double time)
        {SkinnedTetCageAPI::RuntimePoseInfo p;p.animationIndex=static_cast<int>(clip);p.timeSeconds=time;p.animationName=model->animations[clip].name;return p;};
        for(double time:keys)request.authoredKeyPoses.push_back(make(time));
        std::set<double> validation=keys;const double lo=*keys.begin(),hi=*keys.rbegin();
        for(std::size_t i=0;i<samplesPerClip;++i)validation.insert(lo+(hi-lo)*(static_cast<double>(i)/static_cast<double>(samplesPerClip-1)));
        for(double time:validation)request.validationPoses.push_back(make(time));
    }
    if(request.validationPoses.empty())
    {SkinnedTetCageAPI::RuntimePoseInfo p;p.animationIndex=-1;request.validationPoses.push_back(p);request.authoredKeyPoses.push_back(p);}
    request.samplePose=[model,binding](const SkinnedTetCageAPI::RuntimePoseInfo& pose,std::vector<SkinnedTetCageAPI::mat4f>& frame)
    {
        if(pose.animationIndex < -1 || pose.animationIndex>=static_cast<int>(model->animations.size()) || !std::isfinite(pose.timeSeconds))
            throw std::runtime_error("Feedback requested an invalid original glTF pose");
        frame=computeApiBoneSkinningMatricesFromGlobals(computeGlobalMatrices(*model,PoseSample{pose.animationIndex,pose.timeSeconds}),*binding);
    };
    return request;
}

std::vector<int> buildSkeletonCageLodBoneRemap(
    const AnimationInput& input,
    int lodLevel,
    double smallBranchAreaFraction,
    const std::vector<std::string>& preserveBones,
    const std::vector<std::string>& collapseBones,
    SkeletonCageLodRemapStats* outputStats)
{
    if (lodLevel < 0 || lodLevel > 2)
        throw std::runtime_error("Skeleton cage LOD level must be 0, 1, or 2");
    if (!std::isfinite(smallBranchAreaFraction) ||
        smallBranchAreaFraction < 0.0 || smallBranchAreaFraction > 1.0)
    {
        throw std::runtime_error(
            "Skeleton cage LOD small-branch area fraction must be in [0,1]");
    }
    const std::size_t boneCount = input.boneParentIndices.size();
    if (boneCount == 0u)
    {
        if (lodLevel != 0 || !preserveBones.empty() || !collapseBones.empty())
            throw std::runtime_error(
                "Skeleton cage LOD requires a loaded skin hierarchy");
        if (outputStats) *outputStats = SkeletonCageLodRemapStats{};
        return {};
    }
    if (!input.boneNames.empty() && input.boneNames.size() != boneCount)
        throw std::runtime_error(
            "Skeleton cage LOD received mismatched bone-name and hierarchy arrays");

    SkeletonCageLodRemapStats stats;
    stats.level = lodLevel;
    stats.boneCount = boneCount;
    std::vector<int> remap(boneCount);
    std::iota(remap.begin(), remap.end(), 0);
    std::vector<std::vector<int>> children(boneCount);
    for (std::size_t bone = 0; bone < boneCount; ++bone)
    {
        const int parent = input.boneParentIndices[bone];
        if (parent < -1 ||
            (parent >= 0 && static_cast<std::size_t>(parent) >= boneCount) ||
            parent == static_cast<int>(bone))
        {
            throw std::runtime_error(
                "Skeleton cage LOD received an invalid bone hierarchy");
        }
        if (parent >= 0)
            children[static_cast<std::size_t>(parent)].push_back(
                static_cast<int>(bone));
    }

    auto lower = [](std::string value)
    {
        std::transform(value.begin(), value.end(), value.begin(),
            [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return value;
    };
    auto isFingerName = [&](std::size_t bone)
    {
        if (input.boneNames.empty()) return false;
        const std::string name = lower(input.boneNames[bone]);
        static const char* tokens[] = {
            "thumb", "index", "middle", "ring", "pinky", "little",
            "finger", "digit"
        };
        for (const char* token : tokens)
            if (name.find(token) != std::string::npos) return true;
        return false;
    };
    std::vector<unsigned char> namedFinger(boneCount, 0u);
    for (std::size_t bone = 0; bone < boneCount; ++bone)
    {
        namedFinger[bone] = isFingerName(bone) ? 1u : 0u;
        if (namedFinger[bone] != 0u) ++stats.namedFingerBoneCount;
    }
    auto forSubtree = [&](int root, const auto& callback)
    {
        std::vector<int> stack(1u, root);
        while (!stack.empty())
        {
            const int bone = stack.back();
            stack.pop_back();
            callback(bone);
            const std::vector<int>& boneChildren =
                children[static_cast<std::size_t>(bone)];
            stack.insert(stack.end(), boneChildren.begin(), boneChildren.end());
        }
    };

    if (lodLevel > 0 && stats.namedFingerBoneCount != 0u)
    {
        std::set<int> roots;
        for (std::size_t bone = 0; bone < boneCount; ++bone)
        {
            if (namedFinger[bone] == 0u) continue;
            int root = static_cast<int>(bone);
            int parent = input.boneParentIndices[static_cast<std::size_t>(root)];
            while (parent >= 0 && namedFinger[static_cast<std::size_t>(parent)] != 0u)
            {
                root = parent;
                parent = input.boneParentIndices[static_cast<std::size_t>(root)];
            }
            roots.insert(root);
        }
        for (int root : roots)
        {
            const int parent = input.boneParentIndices[static_cast<std::size_t>(root)];
            const int target = lodLevel == 1 || parent < 0 ? root : parent;
            forSubtree(root, [&](int bone)
            {
                if (lodLevel == 1 && bone == root) return;
                remap[static_cast<std::size_t>(bone)] = target;
            });
        }
    }
    else if (lodLevel > 0 && smallBranchAreaFraction > 0.0)
    {
        // Naming-free fallback: identify small surface-supported subtrees below
        // a branching parent. It is deliberately conservative and activates
        // only when no recognizable finger names exist anywhere in the skin.
        std::vector<double> ownArea(boneCount, 0.0);
        double totalArea = 0.0;
        auto dominantBone = [&](std::size_t vertex)
        {
            int bestBone = -1;
            float bestWeight = -1.0f;
            const std::size_t begin = vertex *
                static_cast<std::size_t>(input.sourceBoneInfluenceCount);
            for (int slot = 0; slot < input.sourceBoneInfluenceCount; ++slot)
            {
                const std::size_t index = begin + static_cast<std::size_t>(slot);
                if (index >= input.sourceBoneIDs.size() ||
                    index >= input.sourceBoneWeights.size())
                    break;
                const int bone = input.sourceBoneIDs[index];
                const float weight = input.sourceBoneWeights[index];
                if (bone >= 0 && static_cast<std::size_t>(bone) < boneCount &&
                    (weight > bestWeight ||
                     (weight == bestWeight && (bestBone < 0 || bone < bestBone))))
                {
                    bestBone = bone;
                    bestWeight = weight;
                }
            }
            return bestBone;
        };
        for (std::size_t triangle = 0;
             triangle + 2u < input.sourceTriangleIndices.size(); triangle += 3u)
        {
            const int ia = input.sourceTriangleIndices[triangle + 0u];
            const int ib = input.sourceTriangleIndices[triangle + 1u];
            const int ic = input.sourceTriangleIndices[triangle + 2u];
            if (ia < 0 || ib < 0 || ic < 0 ||
                static_cast<std::size_t>(ia) >= input.sourceBindVertices.size() ||
                static_cast<std::size_t>(ib) >= input.sourceBindVertices.size() ||
                static_cast<std::size_t>(ic) >= input.sourceBindVertices.size())
                continue;
            const vec3f& a = input.sourceBindVertices[static_cast<std::size_t>(ia)];
            const vec3f& b = input.sourceBindVertices[static_cast<std::size_t>(ib)];
            const vec3f& c = input.sourceBindVertices[static_cast<std::size_t>(ic)];
            const double abx = static_cast<double>(b.x) - a.x;
            const double aby = static_cast<double>(b.y) - a.y;
            const double abz = static_cast<double>(b.z) - a.z;
            const double acx = static_cast<double>(c.x) - a.x;
            const double acy = static_cast<double>(c.y) - a.y;
            const double acz = static_cast<double>(c.z) - a.z;
            const double cx = aby * acz - abz * acy;
            const double cy = abz * acx - abx * acz;
            const double cz = abx * acy - aby * acx;
            const double area = 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
            if (!(area > 0.0) || !std::isfinite(area)) continue;
            totalArea += area;
            const int vertices[3] = { ia, ib, ic };
            for (int vertex : vertices)
            {
                const int bone = dominantBone(static_cast<std::size_t>(vertex));
                if (bone >= 0) ownArea[static_cast<std::size_t>(bone)] += area / 3.0;
            }
        }
        std::vector<double> subtreeArea = ownArea;
        std::vector<int> depth(boneCount, 0);
        for (std::size_t bone = 0; bone < boneCount; ++bone)
        {
            int parent = input.boneParentIndices[bone];
            while (parent >= 0 && depth[bone] <= static_cast<int>(boneCount))
            {
                ++depth[bone];
                parent = input.boneParentIndices[static_cast<std::size_t>(parent)];
            }
        }
        std::vector<int> order(boneCount);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b)
        {
            return depth[static_cast<std::size_t>(a)] >
                depth[static_cast<std::size_t>(b)];
        });
        for (int bone : order)
        {
            const int parent = input.boneParentIndices[static_cast<std::size_t>(bone)];
            if (parent >= 0)
                subtreeArea[static_cast<std::size_t>(parent)] +=
                    subtreeArea[static_cast<std::size_t>(bone)];
        }
        if (totalArea > 0.0)
        {
            for (std::size_t root = 0; root < boneCount; ++root)
            {
                const int parent = input.boneParentIndices[root];
                if (parent < 0 ||
                    children[static_cast<std::size_t>(parent)].size() < 3u ||
                    !(subtreeArea[root] > 0.0) ||
                    subtreeArea[root] / totalArea > smallBranchAreaFraction)
                    continue;
                ++stats.areaFallbackRootCount;
                const int target = lodLevel == 1
                    ? static_cast<int>(root)
                    : parent;
                forSubtree(static_cast<int>(root), [&](int bone)
                {
                    if (lodLevel == 1 && bone == static_cast<int>(root)) return;
                    remap[static_cast<std::size_t>(bone)] = target;
                });
            }
        }
    }

    auto resolveSelector = [&](const std::string& selector)
    {
        if (selector.empty())
            throw std::runtime_error("Skeleton cage LOD bone selector is empty");
        char* end = nullptr;
        const long numeric = std::strtol(selector.c_str(), &end, 10);
        if (end && *end == '\0')
        {
            if (numeric < 0 || static_cast<std::size_t>(numeric) >= boneCount)
                throw std::runtime_error(
                    "Skeleton cage LOD bone ID is out of range: " + selector);
            return static_cast<int>(numeric);
        }
        const std::string wanted = lower(selector);
        std::vector<int> exact;
        std::vector<int> partial;
        for (std::size_t bone = 0; bone < input.boneNames.size(); ++bone)
        {
            const std::string candidate = lower(input.boneNames[bone]);
            if (candidate == wanted) exact.push_back(static_cast<int>(bone));
            else if (!candidate.empty() && candidate.find(wanted) != std::string::npos)
                partial.push_back(static_cast<int>(bone));
        }
        const std::vector<int>& matches = exact.empty() ? partial : exact;
        if (matches.size() != 1u)
        {
            std::ostringstream message;
            message << "Skeleton cage LOD bone selector '" << selector << "' "
                    << (matches.empty() ? "did not match any bone" : "is ambiguous");
            throw std::runtime_error(message.str());
        }
        return matches.front();
    };

    std::set<int> collapseRoots;
    for (const std::string& selector : collapseBones)
        collapseRoots.insert(resolveSelector(selector));
    for (int root : collapseRoots)
    {
        const int parent = input.boneParentIndices[static_cast<std::size_t>(root)];
        if (parent < 0)
            throw std::runtime_error(
                "Cannot collapse a skeleton cage LOD root bone without an ancestor");
        forSubtree(root, [&](int bone)
        {
            remap[static_cast<std::size_t>(bone)] = parent;
        });
    }
    stats.explicitCollapseRootCount = collapseRoots.size();

    std::set<int> preserveRoots;
    for (const std::string& selector : preserveBones)
        preserveRoots.insert(resolveSelector(selector));
    for (int root : preserveRoots)
    {
        // Preserve the complete selected branch and its path to the hierarchy
        // root. Keeping the path avoids a retained distal domain whose nearest
        // retained parent skipped the API's direct parent/child collar rule.
        int ancestor = root;
        while (ancestor >= 0)
        {
            remap[static_cast<std::size_t>(ancestor)] = ancestor;
            ancestor = input.boneParentIndices[static_cast<std::size_t>(ancestor)];
        }
        forSubtree(root, [&](int bone)
        {
            remap[static_cast<std::size_t>(bone)] = bone;
        });
    }
    stats.explicitPreserveCount = preserveRoots.size();

    // Resolve chains introduced by overlapping presets/overrides.
    for (std::size_t bone = 0; bone < boneCount; ++bone)
    {
        int target = remap[bone];
        std::size_t steps = 0u;
        while (remap[static_cast<std::size_t>(target)] != target)
        {
            target = remap[static_cast<std::size_t>(target)];
            if (++steps > boneCount)
                throw std::runtime_error("Skeleton cage LOD remap contains a cycle");
        }
        remap[bone] = target;
        if (target != static_cast<int>(bone)) ++stats.collapsedBoneCount;
    }
    if (outputStats) *outputStats = stats;

    // Level zero retains the full skeleton without changing build options.
    if (stats.collapsedBoneCount == 0u && lodLevel == 0 &&
        preserveBones.empty() && collapseBones.empty())
        return {};
    return remap;
}

void writeRawTetCageObj(
    const fs::path& path,
    const std::vector<vec3f>& vertices,
    const std::vector<int>& tetIndices,
    bool writeEdges)
{
    if (tetIndices.size() % 4 != 0) throw std::runtime_error("Raw tet cage OBJ index array size must be divisible by 4");
    for (int idx : tetIndices)
    {
        if (idx < 0 || static_cast<std::size_t>(idx) >= vertices.size())
        {
            throw std::runtime_error("Raw tet cage OBJ contains a tetrahedron index outside the vertex array");
        }
    }

    const std::size_t tetCount = tetIndices.size() / 4;
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write raw tet cage OBJ: " + path.string());
    out << std::setprecision(17);
    out << "# SkinnedTetCageBuilder geometry-only tet cage snapshot\n";
    out << "# Standard OBJ records: v = vertices, f = boundary faces\n";
    out << "# Optional l records are cage edges when --write-edges is also supplied\n";
    out << "# Non-standard record retained for tetrahedral connectivity: t i j k l\n";
    out << "# This geometry-only snapshot intentionally omits skinning and error records.\n";
    out << "# It is intended for --write-pre-compaction-cage, i.e. the cage after topology cleanup but before free-vertex compaction.\n";
    out << "# vertex_count " << vertices.size() << "\n";
    out << "# tet_count " << tetCount << "\n";


    out << "o tetra_vertices\n";
    for (const vec3f& p : vertices)
    {
        out << "v " << p.x << " " << p.y << " " << p.z << "\n";
    }

    const std::vector<BoundaryFace> faces = computeBoundaryFaces(vertices, tetIndices);
    out << "o tetra_boundary\n";
    for (const BoundaryFace& f : faces)
    {
        out << "f " << (f.a + 1) << " " << (f.b + 1) << " " << (f.c + 1) << "\n";
    }

    if (writeEdges)
    {
        std::set<std::pair<int, int>> edges;
        for (std::size_t i = 0; i < tetIndices.size(); i += 4)
        {
            int v[4] = { tetIndices[i], tetIndices[i + 1], tetIndices[i + 2], tetIndices[i + 3] };
            for (int a = 0; a < 4; ++a)
            {
                for (int b = a + 1; b < 4; ++b)
                {
                    int x = v[a], y = v[b];
                    if (y < x) std::swap(x, y);
                    edges.emplace(x, y);
                }
            }
        }
        out << "o tetra_edges\n";
        for (const auto& e : edges)
        {
            out << "l " << (e.first + 1) << " " << (e.second + 1) << "\n";
        }
    }

    out << "# Begin tetrahedra as non-standard OBJ extension\n";
    for (std::size_t i = 0; i < tetIndices.size(); i += 4)
    {
        out << "t " << (tetIndices[i] + 1) << " " << (tetIndices[i + 1] + 1) << " "
            << (tetIndices[i + 2] + 1) << " " << (tetIndices[i + 3] + 1) << "\n";
    }
    out << "# End tetrahedra\n";

    std::cout << "Wrote geometry-only tet cage OBJ: " << path.string() << "\n";
    std::cout << "Boundary faces written as f records: " << faces.size() << "\n";
    if (writeEdges)
    {
        std::cout << "Cage edges written as l records\n";
    }
}

void writeTetObj(
    const fs::path& path,
    const std::vector<vec3f>& vertices,
    const std::vector<int>& tetIndices,
    const std::vector<int>& tetBoneOffsets,
    const std::vector<int>& tetBoneIDs,
    const std::vector<float>& tetBoneWeights,
    const std::vector<float>& tetReconstructionRmsErrors,
    bool writeTetReconstructionErrors,
    bool writeEdges,
    const SkinnedTetCageAPI::BuildResult* deformationRegionMetadata)
{
    if (tetIndices.size() % 4 != 0) throw std::runtime_error("Tet index array size must be divisible by 4");
    for (int index : tetIndices)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= vertices.size())
        {
            throw std::runtime_error(
                "Tet cage OBJ contains a tetrahedron index outside the vertex array");
        }
    }
    if (tetBoneOffsets.size() != vertices.size() + 1)
    {
        throw std::runtime_error("Tet cage skinning output is missing or malformed: tetBoneOffsets must contain vertex_count + 1 entries");
    }
    if (tetBoneIDs.size() != tetBoneWeights.size())
    {
        throw std::runtime_error("Tet cage skinning output is malformed: tetBoneIDs and tetBoneWeights must have the same length");
    }
    const std::size_t tetCount = tetIndices.size() / 4;
    const bool hasDqsMetadata = deformationRegionMetadata &&
        deformationRegionMetadata->skeletonAwareDqsMetadata.requiredSkinningModel !=
            ::tet_cage_dqs::SkinningModelTag::LinearBlendMatrices;
    if (writeTetReconstructionErrors && tetReconstructionRmsErrors.size() != tetCount)
    {
        throw std::runtime_error("Per-tet reconstruction-error output requested, but tetReconstructionRmsErrors does not contain exactly one final RMS value per tetrahedron");
    }

    if (!tetBoneOffsets.empty())
    {
        if (tetBoneIDs.size() >
            static_cast<std::size_t>(std::numeric_limits<int>::max()))
        {
            throw std::runtime_error(
                "Tet cage skinning output exceeds signed influence-offset capacity");
        }
        if (tetBoneOffsets.front() != 0)
        {
            throw std::runtime_error("Tet cage skinning output is malformed: first tetBoneOffsets entry must be zero");
        }
        if (tetBoneOffsets.back() != static_cast<int>(tetBoneIDs.size()))
        {
            throw std::runtime_error("Tet cage skinning output is malformed: last tetBoneOffsets entry must equal the flat influence count");
        }
        for (std::size_t i = 0; i + 1 < tetBoneOffsets.size(); ++i)
        {
            if (tetBoneOffsets[i] > tetBoneOffsets[i + 1] || tetBoneOffsets[i] < 0)
            {
                throw std::runtime_error("Tet cage skinning output is malformed: tetBoneOffsets must be monotonic and non-negative");
            }
        }
    }

    std::size_t inferredBoneCount = deformationRegionMetadata
        ? deformationRegionMetadata->skinningBoneCount
        : 0u;
    if (deformationRegionMetadata && deformationRegionMetadata->skinningBoneCount != 0u &&
        !deformationRegionMetadata->sourceBoneToCageBone.empty() &&
        deformationRegionMetadata->sourceBoneToCageBone.size() != deformationRegionMetadata->skinningBoneCount)
        throw std::runtime_error("Cage LOD map does not match the declared runtime bone namespace");
    if (deformationRegionMetadata && deformationRegionMetadata->skeletonAdaptiveStats.executed)
        inferredBoneCount = std::max(inferredBoneCount,
            deformationRegionMetadata->skeletonAdaptiveStats.sourceBoneCount);
    for (std::size_t influence = 0; influence < tetBoneIDs.size(); ++influence)
    {
        const int bone = tetBoneIDs[influence];
        const float weight = tetBoneWeights[influence];
        if (bone < 0 || !std::isfinite(weight) || weight < 0.0f)
        {
            throw std::runtime_error(
                "Tet cage skinning output is malformed: bone IDs must be non-negative and weights must be finite and non-negative");
        }
        if (deformationRegionMetadata && deformationRegionMetadata->skinningBoneCount != 0u &&
            static_cast<std::size_t>(bone) >= deformationRegionMetadata->skinningBoneCount)
            throw std::runtime_error("Tet cage bone ID is outside its declared runtime bone namespace");
        inferredBoneCount = std::max(
            inferredBoneCount, static_cast<std::size_t>(bone) + 1u);
    }
    if (deformationRegionMetadata)
    {
        inferredBoneCount = std::max(
            inferredBoneCount,
            deformationRegionMetadata->sourceBoneToCageBone.size());
        const auto& dqs =
            deformationRegionMetadata->skeletonAwareDqsMetadata;
        if (!hasDqsMetadata && !dqs.vertexReferenceBones.empty())
        {
            throw std::runtime_error(
                "Tet cage DQS metadata is malformed: an LBS result must not contain DQ reference bones");
        }
        if (hasDqsMetadata)
        {
            if (!std::isfinite(dqs.minimumNormalizedRealNorm) ||
                dqs.minimumNormalizedRealNorm <= 0.0)
            {
                throw std::runtime_error(
                    "Tet cage DQS metadata is malformed: the normalized real-blend threshold must be finite and positive");
            }
            if (dqs.vertexReferenceBones.size() != vertices.size())
            {
                throw std::runtime_error(
                    "Tet cage DQS metadata is malformed: exactly one reference bone is required per cage vertex");
            }
            if (inferredBoneCount == 0u)
            {
                throw std::runtime_error(
                    "Tet cage DQS metadata is malformed: no bone namespace can be inferred");
            }
            for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex)
            {
                const int begin = tetBoneOffsets[vertex];
                const int end = tetBoneOffsets[vertex + 1u];
                double weightSum = 0.0;
                for (int influence = begin; influence < end; ++influence)
                    weightSum += tetBoneWeights[static_cast<std::size_t>(influence)];
                const bool staticAdaptive = deformationRegionMetadata->skeletonAdaptiveStats.executed && weightSum == 0.0;
                if (!std::isfinite(weightSum) || (weightSum <= 0.0 && !staticAdaptive))
                {
                    throw std::runtime_error(
                        "Tet cage DQS metadata is malformed: every non-static cage vertex needs positive influence mass");
                }
                if (dqs.vertexReferenceBones[vertex] >= inferredBoneCount)
                {
                    throw std::runtime_error(
                        "Tet cage DQS metadata is malformed: a reference bone is out of range");
                }
            }
        }
    }

    if (deformationRegionMetadata &&
        deformationRegionMetadata->deformationRegionSeparationStats.enabled)
    {
        validateDeformationRegionObjMetadata(
            *deformationRegionMetadata, vertices.size(), tetIndices);
    }
    const bool hasSkeletonTetMetadata = deformationRegionMetadata &&
        (!deformationRegionMetadata->tetSkeletonDomainBone.empty() ||
         !deformationRegionMetadata->tetSkeletonJointCollar.empty() ||
         !deformationRegionMetadata->tetSkeletonRole.empty());
    if (hasSkeletonTetMetadata &&
        ((!deformationRegionMetadata->tetSkeletonDomainBone.empty() &&
          deformationRegionMetadata->tetSkeletonDomainBone.size() != tetCount) ||
         (!deformationRegionMetadata->tetSkeletonJointCollar.empty() &&
          deformationRegionMetadata->tetSkeletonJointCollar.size() != tetCount) ||
         (!deformationRegionMetadata->tetSkeletonRole.empty() &&
          deformationRegionMetadata->tetSkeletonRole.size() != tetCount)))
    {
        throw std::runtime_error(
            "Animation-reference cage output is malformed: each non-empty skeleton domain, role, or collar array must contain one entry per tet");
    }
    const bool hasSkeletonRuntimeMetadata = deformationRegionMetadata &&
        !deformationRegionMetadata->tetSkeletonRuntimeDiagnostics.empty();
    if (hasSkeletonRuntimeMetadata && !hasSkeletonTetMetadata)
    {
        throw std::runtime_error(
            "Animation-reference cage output is malformed: runtime diagnostics require complete skeleton domain, role, and collar arrays");
    }
    if (hasSkeletonRuntimeMetadata &&
        deformationRegionMetadata->tetSkeletonRuntimeDiagnostics.size() != tetCount)
    {
        throw std::runtime_error(
            "Animation-reference cage output is malformed: a non-empty runtime diagnostic array must contain one entry per tet");
    }
    const bool hasSkeletonCageLodMetadata = deformationRegionMetadata &&
        (!deformationRegionMetadata->tetSkeletonLodDirectRequired.empty() ||
         !deformationRegionMetadata->sourceBoneToCageBone.empty() ||
         deformationRegionMetadata->skeletonAdaptiveStats.cageLodEnabled);
    if (hasSkeletonCageLodMetadata)
    {
        if (!hasSkeletonTetMetadata ||
            deformationRegionMetadata->sourceBoneToCageBone.empty() ||
            deformationRegionMetadata->tetSkeletonLodDirectRequired.size() !=
                tetCount)
        {
            throw std::runtime_error(
                "Animation-reference cage output is malformed: cage LOD requires complete sbr/sld and skeleton tet metadata");
        }
        const std::size_t boneCount =
            deformationRegionMetadata->sourceBoneToCageBone.size();
        for (int target : deformationRegionMetadata->sourceBoneToCageBone)
        {
            if (target < 0 || static_cast<std::size_t>(target) >= boneCount)
                throw std::runtime_error(
                    "Animation-reference cage output is malformed: cage LOD remap target is out of range");
        }
        for (unsigned char directRequired :
             deformationRegionMetadata->tetSkeletonLodDirectRequired)
        {
            if (directRequired > 1u)
                throw std::runtime_error(
                    "Animation-reference cage output is malformed: cage LOD direct flags must be zero or one");
        }
    }
    if (hasSkeletonTetMetadata)
    {
        for (std::size_t tet = 0; tet < tetCount; ++tet)
        {
            if ((!deformationRegionMetadata->tetSkeletonJointCollar.empty() &&
                 deformationRegionMetadata->tetSkeletonJointCollar[tet] > 1u) ||
                (!deformationRegionMetadata->tetSkeletonRole.empty() &&
                 deformationRegionMetadata->tetSkeletonRole[tet] >
                    static_cast<unsigned char>(
                        SkinnedTetCageAPI::SkeletonTetRole::Guard)))
            {
                throw std::runtime_error(
                    "Animation-reference cage output is malformed: skeleton role and collar values are out of range");
            }
        }
    }
    if (hasSkeletonRuntimeMetadata)
    {
        for (const SkinnedTetCageAPI::SkeletonRuntimeTetDiagnostic& diagnostic :
             deformationRegionMetadata->tetSkeletonRuntimeDiagnostics)
        {
            if (!std::isfinite(diagnostic.minimumSignedVolumeRatio) ||
                !std::isfinite(diagnostic.minimumShape) ||
                !std::isfinite(diagnostic.maximumVertexWeightL1Variation) ||
                diagnostic.initiallyInvalid > 1u || diagnostic.repaired > 1u)
            {
                throw std::runtime_error(
                    "Animation-reference cage output is malformed: runtime diagnostic values must be finite and flags must be zero or one");
            }
        }
    }

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write OBJ: " + path.string());
    out << std::setprecision(17);
    out << "# SkinnedTetCageBuilder output\n";
    out << "# Standard OBJ records: v = vertices, f = boundary faces\n";
    out << "# Non-standard record retained for tetrahedral connectivity: t i j k l\n";
    out << "# Custom per-vertex skinning record readable by SkinnedTetCageDXRSample: vw vertexIndex boneID weight ...\n";
    out << "# Cage geometry: v x y z in rest space; shared by skinning and affine placement.\n";
    out << "# Optional custom per-tet direct-error record: te tetIndex maxFrameAreaWeightedRmsDistance\n";
    out << "# The te score is available when the sample app is run with --write-tet-reconstruction-errors.\n";
    out << "# Optional deformation-region records: drt, drv, vsr, and dcf (documented below).\n";
    out << "# Optional skeleton records: sdt (domain/role), srv (all-frame validity), sbr (cage-LOD bone remap), and sld (direct-required tet).\n";
    out << "# Optional DQS runtime records: skm (model), dqmin (cancellation threshold), and dqr (stable per-vertex reference bone).\n";
    if(deformationRegionMetadata)sample_utilities::writeSkinningBinding(out,deformationRegionMetadata->skinningBindTransform);
    out << "# vertex_count " << vertices.size() << "\n";
    out << "# tet_count " << tetCount << "\n";

    if (deformationRegionMetadata && deformationRegionMetadata->skeletonAdaptiveQuality.computed)
    {
        const auto& quality = deformationRegionMetadata->skeletonAdaptiveQuality;
        if (quality.tetFallbackReasons.size() != tetCount)
            throw std::runtime_error("SkeletonAdaptive cage quality table does not match tet count");
        out << "saq_version 1\n";
        for (std::size_t t = 0; t < tetCount; ++t)
        {
            if (!sample_utilities::validSkeletonAdaptiveQualityReasons(quality.tetFallbackReasons[t]))
                throw std::runtime_error("SkeletonAdaptive cage quality reason bits are invalid");
            out << "saq " << t+1 << " " << +quality.tetFallbackReasons[t] << "\n";
        }
    }

    if (hasDqsMetadata)
    {
        out << "# Begin dual-quaternion runtime metadata\n";
        for (const std::string& line : ::tet_cage_dqs::serializeMetadata(
                 deformationRegionMetadata->skeletonAwareDqsMetadata))
        {
            out << line << "\n";
        }
        out << "# End dual-quaternion runtime metadata\n";
    }

    out << "o tetra_vertices\n";
    for (const vec3f& p : vertices)
    {
        out << "v " << p.x << " " << p.y << " " << p.z << "\n";
    }



    // Non-standard custom vertex-weight records.  OBJ ignores unknown records,
    // but the companion DXR sample reads this exact format so it can animate the
    // cage directly from the exported OBJ without a separate skinning sidecar:
    //
    //     vw <1-based-cage-vertex> <boneID> <weight> [<boneID> <weight> ...]
    //
    // Bone IDs are the same IDs used by the GLB/glTF skinning matrices supplied
    // to the builder. Each offset range supplies the selected cage capacity;
    // SkeletonAdaptive can choose a capacity independent of the source stride.
    out << "# Begin per-vertex cage skinning as non-standard OBJ extension\n";
    for (std::size_t vi = 0; vi < vertices.size(); ++vi)
    {
        const int begin = tetBoneOffsets[vi];
        const int end = tetBoneOffsets[vi + 1];
        if (begin < 0 || end < begin || end > static_cast<int>(tetBoneIDs.size()))
        {
            throw std::runtime_error("Tet cage skinning output is malformed: vertex influence range is out of bounds");
        }

        out << "vw " << (vi + 1);
        for (int k = begin; k < end; ++k)
        {
            out << " " << tetBoneIDs[static_cast<std::size_t>(k)]
                << " " << tetBoneWeights[static_cast<std::size_t>(k)];
        }
        out << "\n";
    }
    out << "# End per-vertex cage skinning\n";

    const std::vector<BoundaryFace> faces = computeBoundaryFaces(vertices, tetIndices);
    out << "o tetra_boundary\n";
    for (const BoundaryFace& f : faces)
    {
        out << "f " << (f.a + 1) << " " << (f.b + 1) << " " << (f.c + 1) << "\n";
    }

    if (writeEdges)
    {
        std::set<std::pair<int, int>> edges;
        for (std::size_t i = 0; i < tetIndices.size(); i += 4)
        {
            int v[4] = { tetIndices[i], tetIndices[i + 1], tetIndices[i + 2], tetIndices[i + 3] };
            for (int a = 0; a < 4; ++a)
            {
                for (int b = a + 1; b < 4; ++b)
                {
                    int x = v[a], y = v[b];
                    if (y < x) std::swap(x, y);
                    edges.emplace(x, y);
                }
            }
        }
        out << "o tetra_edges\n";
        for (const auto& e : edges)
        {
            out << "l " << (e.first + 1) << " " << (e.second + 1) << "\n";
        }
    }

    out << "# Begin tetrahedra as non-standard OBJ extension\n";
    for (std::size_t i = 0; i < tetIndices.size(); i += 4)
    {
        out << "t " << (tetIndices[i] + 1) << " " << (tetIndices[i + 1] + 1) << " "
            << (tetIndices[i + 2] + 1) << " " << (tetIndices[i + 3] + 1) << "\n";
    }
    out << "# End tetrahedra\n";

    if (hasSkeletonTetMetadata)
    {
        const auto& metadata = *deformationRegionMetadata;
        out << "# Begin skeleton-aware tet metadata\n";
        out << "# sdt <one-based-tet> <domain-bone> <role-name> <joint-collar-or-hub>\n";
        out << "# srv <one-based-tet> <minimum-signed-volume-ratio> <minimum-shape> <worst-volume-frame> <worst-shape-frame> <maximum-vertex-weight-L1> <initially-invalid> <repaired>\n";
        if (hasSkeletonCageLodMetadata)
        {
            out << "# sbr <zero-based-source-bone> <zero-based-cage-bone>\n";
            out << "# sld <one-based-tet> <direct-skinning-required-above-slider-zero>\n";
            for (std::size_t bone = 0;
                 bone < metadata.sourceBoneToCageBone.size(); ++bone)
            {
                out << "sbr " << bone << " "
                    << metadata.sourceBoneToCageBone[bone] << "\n";
            }
        }
        for (std::size_t tet = 0; tet < tetCount; ++tet)
        {
            const int domainBone = metadata.tetSkeletonDomainBone.empty()
                ? -1 : metadata.tetSkeletonDomainBone[tet];
            const unsigned char roleValue = metadata.tetSkeletonRole.empty()
                ? static_cast<unsigned char>(SkinnedTetCageAPI::SkeletonTetRole::BoneInterior)
                : metadata.tetSkeletonRole[tet];
            const unsigned char collarValue = metadata.tetSkeletonJointCollar.empty()
                ? 0u : metadata.tetSkeletonJointCollar[tet];
            const auto role = static_cast<SkinnedTetCageAPI::SkeletonTetRole>(
                roleValue);
            out << "sdt " << (tet + 1u) << " "
                << domainBone << " "
                << SkinnedTetCageAPI::skeletonTetRoleName(role) << " "
                << static_cast<unsigned int>(collarValue) << "\n";
            if (hasSkeletonCageLodMetadata)
            {
                out << "sld " << (tet + 1u) << " "
                    << static_cast<unsigned int>(
                           metadata.tetSkeletonLodDirectRequired[tet])
                    << "\n";
            }
            if (!metadata.tetSkeletonRuntimeDiagnostics.empty())
            {
                const SkinnedTetCageAPI::SkeletonRuntimeTetDiagnostic& diagnostic =
                    metadata.tetSkeletonRuntimeDiagnostics[tet];
                out << "srv " << (tet + 1u) << " "
                    << diagnostic.minimumSignedVolumeRatio << " "
                    << diagnostic.minimumShape << " "
                    << diagnostic.worstVolumeFrame << " "
                    << diagnostic.worstShapeFrame << " "
                    << diagnostic.maximumVertexWeightL1Variation << " "
                    << static_cast<unsigned int>(diagnostic.initiallyInvalid) << " "
                    << static_cast<unsigned int>(diagnostic.repaired) << "\n";
            }
        }
        out << "# End skeleton-aware tet metadata\n";
    }

    if (deformationRegionMetadata &&
        deformationRegionMetadata->deformationRegionSeparationStats.enabled)
    {
        const auto& metadata = *deformationRegionMetadata;
        out << "# Begin deformation-region metadata as non-standard OBJ extensions\n";
        out << "# drt <one-based-tet> <zero-based-region>\n";
        out << "# drv <one-based-vertex> <zero-based-region>\n";
        out << "# vsr <one-based-vertex> <zero-based-opaque-split-root-id>\n";
        out << "# dcf <one-based-tet-a> <one-based-tet-b> <three zero-based split-root ids> <three one-based side-a vertices> <three one-based side-b vertices>\n";
        for (std::size_t tet = 0; tet < tetCount; ++tet)
            out << "drt " << (tet + 1u) << " " << metadata.tetDeformationRegion[tet] << "\n";
        for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex)
        {
            out << "drv " << (vertex + 1u) << " "
                << metadata.vertexDeformationRegion[vertex] << "\n";
            out << "vsr " << (vertex + 1u) << " "
                << metadata.vertexDeformationSplitRoot[vertex] << "\n";
        }
        for (const TetCageAPI::DeformationRegionCutFace& cut :
             metadata.deformationRegionCutFaces)
        {
            out << "dcf " << (cut.tetA + 1) << " " << (cut.tetB + 1);
            for (int root : cut.splitRootVertices) out << " " << root;
            for (int vertex : cut.tetAVertices)
            {
                out << " " << (vertex + 1);
            }
            for (int vertex : cut.tetBVertices)
            {
                out << " " << (vertex + 1);
            }
            out << "\n";
        }
        out << "# End deformation-region metadata\n";
    }


    if (writeTetReconstructionErrors)
    {
        // Non-standard custom tetrahedron-error records. The index is 1-based
        // and refers to the corresponding t record order above. te is the final
        // direct cage-approximation error for this tetrahedron:
        //
        //     te <1-based-tet-index> <finalRmsReconstructionError>
        //
        // Each value is the maximum, over bone keyframes, of the area-weighted
        // RMS distance between properly skinned clipped source samples and the
        // same samples reconstructed from the final skinned tet-cage vertices.
        // The DXR sample
        // can use these records as the hybrid dynamic-BLAS slider metric.
        out << "# Begin per-tet reconstruction RMS errors as non-standard OBJ extension\n";
        for (std::size_t ti = 0; ti < tetReconstructionRmsErrors.size(); ++ti)
        {
            const double e = std::isfinite(static_cast<double>(tetReconstructionRmsErrors[ti]))
                ? std::max(0.0, static_cast<double>(tetReconstructionRmsErrors[ti]))
                : 0.0;
            out << "te " << (ti + 1) << " " << e << "\n";
        }
        out << "# End per-tet reconstruction RMS errors\n";
    }

    std::cout << "Wrote OBJ: " << path.string() << "\n";
    std::cout << "Boundary faces written as f records: " << faces.size() << "\n";
    std::cout << "Per-vertex cage skinning records written as vw records: " << vertices.size() << "\n";
    if (hasDqsMetadata)
    {
        std::cout << "DQS runtime metadata written: skm/dqmin plus "
                  << vertices.size() << " dqr records\n";
    }

    if (hasSkeletonTetMetadata)
    {
        std::cout << "Skeleton domain/role records written as sdt records: "
                  << tetCount << "\n";
        if (!deformationRegionMetadata->tetSkeletonRuntimeDiagnostics.empty())
        {
            std::cout << "Skeleton runtime-validity records written as srv records: "
                      << tetCount << "\n";
        }
        if (hasSkeletonCageLodMetadata)
        {
            const std::size_t directCount = static_cast<std::size_t>(
                std::count_if(
                    deformationRegionMetadata->
                        tetSkeletonLodDirectRequired.begin(),
                    deformationRegionMetadata->
                        tetSkeletonLodDirectRequired.end(),
                    [](unsigned char value) { return value != 0u; }));
            std::cout << "Skeleton cage-LOD metadata written: "
                      << deformationRegionMetadata->sourceBoneToCageBone.size()
                      << " sbr and " << tetCount << " sld records ("
                      << directCount << " direct-required tets)\n";
        }
    }
    if (writeTetReconstructionErrors)
    {
        std::cout << "Per-tet reconstruction RMS error records written as te records: " << tetReconstructionRmsErrors.size() << "\n";
    }
    if (deformationRegionMetadata &&
        deformationRegionMetadata->deformationRegionSeparationStats.enabled)
    {
        std::cout << "Deformation-region metadata written: "
                  << deformationRegionMetadata->tetDeformationRegion.size()
                  << " drt, "
                  << deformationRegionMetadata->vertexDeformationRegion.size()
                  << " drv/vsr, "
                  << deformationRegionMetadata->deformationRegionCutFaces.size()
                  << " dcf records\n";
    }
}

void writeReconstructionErrorColoredTetObj(
    const fs::path& path,
    const std::vector<vec3f>& vertices,
    const std::vector<int>& tetIndices,
    const std::vector<float>& tetReconstructionRmsErrors,
    double explicitColorMax)
{
    if (tetIndices.size() % 4 != 0) throw std::runtime_error("Tet index array size must be divisible by 4");
    const std::size_t tetCount = tetIndices.size() / 4;
    if (vertices.empty() || tetCount == 0)
    {
        throw std::runtime_error("--write-reconstruction-error-colors requires a non-empty tet cage");
    }
    if (tetReconstructionRmsErrors.size() != tetCount)
    {
        throw std::runtime_error("--write-reconstruction-error-colors requires exactly one final reconstruction RMS error per tetrahedron");
    }

    double minError = std::numeric_limits<double>::infinity();
    double maxError = 0.0;
    for (float e : tetReconstructionRmsErrors)
    {
        const double d = static_cast<double>(e);
        if (!std::isfinite(d)) continue;
        const double nonNegative = std::max(0.0, d);
        minError = std::min(minError, nonNegative);
        maxError = std::max(maxError, nonNegative);
    }
    if (!std::isfinite(minError)) minError = 0.0;

    const bool explicitMax = explicitColorMax > 0.0;
    const double colorMin = explicitMax ? 0.0 : minError;
    double colorMax = explicitMax ? explicitColorMax : maxError;
    if (colorMax - colorMin <= 1e-30) colorMax = colorMin + 1.0;

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write reconstruction-error-color OBJ: " + path.string());

    out << std::setprecision(17);
    out << "# SkinnedTetCageBuilder tet cage with per-tet reconstruction-error colors\n";
    out << "# Vertex color convention: v x y z r g b, with RGB in [0,1]\n";
    out << "# Color ramp: blue = color_normalization_min/lowest error, red = color_normalization_max/highest error.\n";
    out << "# Per-tet error is the maximum, over bone keyframes, of area-weighted RMS distance\n";
    out << "# from properly skinned clipped source samples to final tet-cage reconstruction.\n";
    out << "# Non-standard numeric record per group: te tetIndex maxFrameAreaWeightedRmsDistance.\n";
    out << "# tet_count " << tetCount << "\n";
    out << "# min_tet_reconstruction_rms_error " << minError << "\n";
    out << "# max_tet_reconstruction_rms_error " << maxError << "\n";
    out << "# color_normalization_min " << colorMin << "\n";
    out << "# color_normalization_max " << colorMax << "\n";
    out << "o tet_reconstruction_error_colors\n";

    std::size_t nextVertexIndex = 1;
    for (std::size_t ti = 0; ti < tetCount; ++ti)
    {
        const int tv[4] = {
            tetIndices[4 * ti + 0],
            tetIndices[4 * ti + 1],
            tetIndices[4 * ti + 2],
            tetIndices[4 * ti + 3]
        };
        for (int a = 0; a < 4; ++a)
        {
            if (tv[a] < 0 || static_cast<std::size_t>(tv[a]) >= vertices.size())
            {
                throw std::runtime_error("Tet index out of range while writing reconstruction-error-color OBJ");
            }
        }

        const double err = std::isfinite(static_cast<double>(tetReconstructionRmsErrors[ti]))
            ? std::max(0.0, static_cast<double>(tetReconstructionRmsErrors[ti]))
            : 0.0;
        const Vec3 color = errorHeatColor(clampd((err - colorMin) / (colorMax - colorMin), 0.0, 1.0));

        // Duplicate the four tet vertices for this group so the color is truly
        // per-tet.  Shared cage vertices often belong to many tets with different
        // errors; using the original indexed cage vertices would smear colors or
        // force a viewer-specific material setup.  The custom te record keeps the
        // numeric value next to the visual group for scripts that want exact data.
        out << "g tet_reconstruction_error_" << ti << "\n";
        out << "te " << (ti + 1) << " " << err << "\n";
        const std::size_t base = nextVertexIndex;
        for (int a = 0; a < 4; ++a)
        {
            const vec3f& p = vertices[static_cast<std::size_t>(tv[a])];
            out << "v " << p.x << " " << p.y << " " << p.z << " "
                << color.x << " " << color.y << " " << color.z << "\n";
        }

        // Face winding mirrors writeTetObj() / computeBoundaryFaces().  We write
        // all four faces, not only the outer boundary, because the diagnostic is
        // per tetrahedron; internal high-error tets should remain visible when a
        // viewer uses transparency, face selection, or exploded/isolated groups.
        out << "f " << (base + 1) << " " << (base + 2) << " " << (base + 3) << "\n";
        out << "f " << (base + 0) << " " << (base + 3) << " " << (base + 2) << "\n";
        out << "f " << (base + 0) << " " << (base + 1) << " " << (base + 3) << "\n";
        out << "f " << (base + 0) << " " << (base + 2) << " " << (base + 1) << "\n";
        nextVertexIndex += 4;
    }

    std::cout << "Wrote reconstruction-error-color tet OBJ: " << path.string() << "\n";
    std::cout << "Tet reconstruction RMS min/max error: " << minError << " / " << maxError
              << ", normalization min/max: " << colorMin << " / " << colorMax << "\n";
}


void writeReconstructionErrorSurfaceColoredObj(
    const fs::path& path,
    const SkinnedTetCageAPI::ReconstructionErrorSurface& surface,
    bool useRms,
    double explicitColorMax)
{
    const std::size_t vertexCount = surface.vertices.size();
    if (vertexCount == 0 || surface.triangleIndices.empty())
        throw std::runtime_error("--write-vertex-error-colors requires a non-empty reconstruction-error surface");
    if (surface.triangleIndices.size() % 3 != 0)
        throw std::runtime_error("Reconstruction-error surface triangle index count must be divisible by three");
    if (surface.maximumDistance.size() != vertexCount ||
        surface.rmsDistance.size() != vertexCount ||
        surface.worstFrameIndex.size() != vertexCount ||
        surface.tetIndexForVertex.size() != vertexCount)
    {
        throw std::runtime_error("Reconstruction-error surface per-vertex arrays are inconsistent");
    }
    const std::size_t triangleCount = surface.triangleIndices.size() / 3;
    if (!surface.sourceTriangleForTriangle.empty() &&
        surface.sourceTriangleForTriangle.size() != triangleCount)
    {
        throw std::runtime_error("Reconstruction-error surface source-triangle metadata is inconsistent");
    }
    for (int index : surface.triangleIndices)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= vertexCount)
            throw std::runtime_error("Reconstruction-error surface contains an out-of-range triangle index");
    }

    const std::vector<float>& selected = useRms ? surface.rmsDistance : surface.maximumDistance;
    double measuredMax = 0.0;
    for (float value : selected)
    {
        if (std::isfinite(static_cast<double>(value)))
            measuredMax = std::max(measuredMax, std::max(0.0, static_cast<double>(value)));
    }
    double colorMax = explicitColorMax > 0.0 ? explicitColorMax : measuredMax;
    if (!(colorMax > 1.0e-30)) colorMax = 1.0;

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write vertex reconstruction-error OBJ: " + path.string());
    out << std::setprecision(17);
    out << "# SkinnedTetCageBuilder non-augmented clipped source surface with per-vertex reconstruction error\n";
    out << "# Vertex color convention: v x y z r g b, RGB in [0,1]\n";
    out << "# error_mode " << (useRms ? "rms-over-frames" : "maximum-over-frames") << "\n";
    out << "# measured_max_distance " << measuredMax << "\n";
    out << "# color_normalization_max " << colorMax << "\n";
    out << "# ve vertexIndex maximumDistance rmsDistance worstFrameIndex tetIndex (indices are one-based except frame/tet are zero-based)\n";
    out << "# st triangleIndex sourceTriangleIndex (triangle index is one-based, source index is zero-based)\n";
    out << "o reconstruction_error_surface\n";

    for (std::size_t i = 0; i < vertexCount; ++i)
    {
        const vec3f& p = surface.vertices[i];
        const double value = std::isfinite(static_cast<double>(selected[i]))
            ? std::max(0.0, static_cast<double>(selected[i]))
            : 0.0;
        const Vec3 color = errorHeatColor(clampd(value / colorMax, 0.0, 1.0));
        out << "v " << p.x << " " << p.y << " " << p.z << " "
            << color.x << " " << color.y << " " << color.z << "\n";
    }

    for (std::size_t i = 0; i < surface.triangleIndices.size(); i += 3)
    {
        out << "f " << (surface.triangleIndices[i + 0] + 1) << " "
            << (surface.triangleIndices[i + 1] + 1) << " "
            << (surface.triangleIndices[i + 2] + 1) << "\n";
    }

    for (std::size_t i = 0; i < vertexCount; ++i)
    {
        const double maxDistance = std::isfinite(static_cast<double>(surface.maximumDistance[i]))
            ? std::max(0.0, static_cast<double>(surface.maximumDistance[i])) : 0.0;
        const double rmsDistance = std::isfinite(static_cast<double>(surface.rmsDistance[i]))
            ? std::max(0.0, static_cast<double>(surface.rmsDistance[i])) : 0.0;
        out << "ve " << (i + 1) << " " << maxDistance << " " << rmsDistance
            << " " << surface.worstFrameIndex[i]
            << " " << surface.tetIndexForVertex[i] << "\n";
    }
    for (std::size_t i = 0; i < surface.sourceTriangleForTriangle.size(); ++i)
        out << "st " << (i + 1) << " " << surface.sourceTriangleForTriangle[i] << "\n";

    std::cout << "Wrote per-vertex reconstruction-error OBJ: " << path.string() << "\n";
    std::cout << "Error vertices = " << vertexCount
              << ", triangles = " << triangleCount
              << ", mode = " << (useRms ? "rms" : "max")
              << ", measured max = " << measuredMax
              << ", normalization max = " << colorMax << "\n";
}


void writeClippedTetSurfaceObj(
    const fs::path& path,
    const std::vector<SkinnedTetCageAPI::ClippedTetSurfaceMesh>& meshes,
    const std::vector<SampleIO::SourceTriangleProvenance>& sourceTriangleProvenance,
    const std::vector<int>& sourceTriangleTangentFrameSigns,
    double clippedSurfacePlaneOffset,
    const SkinnedTetCageAPI::SkeletonAdaptiveQualityResult* adaptiveQuality,
    const SkinnedTetCageAPI::SkinningBindTransform* binding)
{
    if (!std::isfinite(clippedSurfacePlaneOffset) || clippedSurfacePlaneOffset < 0.0)
        throw std::runtime_error("Clipped surface plane offset must be finite and non-negative");
    if (sourceTriangleTangentFrameSigns.size() != sourceTriangleProvenance.size())
        throw std::runtime_error(
            "Source-triangle tangent-frame metadata count does not match GLB provenance");
    for (int sign : sourceTriangleTangentFrameSigns)
    {
        if (sign < -1 || sign > 1)
            throw std::runtime_error("Source-triangle tangent-frame status must be -1, 0, or +1");
    }

    fs::path mtlPath = path;
    mtlPath.replace_extension(".mtl");
    writeTetGroupMaterialLibrary(mtlPath, meshes);

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write clipped per-tet surface OBJ: " + path.string());

    out << std::setprecision(17);
    out << "# Active raw source triangles clipped independently to each generated tetrahedron.\n";
    out << "# One OBJ group is written for each output tetrahedron.\n";
    out << "# Vertex records contain positions; normals, colors, UVs, tangents, and generic attributes are retained.\n";
    out << "# fm records preserve the matching GLB material and primitive provenance for every emitted face.\n";
    out << "# Standard mtllib/usemtl records are debug-only; runtime material identity comes from fm + the matching GLB.\n";
    out << "# Custom vw records attach bone IDs/weights to every clipped OBJ vertex for DXR normal skinning.\n";
    out << "# Optional bp records retain each clipped vertex's bind-space skinning input; absent means bind equals v/reference.\n";
    out << "# Custom st records map each emitted triangle ordinal to its zero-based original source triangle.\n";
    out << "# Custom tf records retain original source-corner TANGENT.w qualification: +1/-1 agree, 0 mixed/undefined.\n";
    out << "# tf is never derived from clipped/interpolated tangent.w; status 0 requires geometric tangent fallback or no normal map.\n";
    out << "# The DXR sample combines st records, the exact augmented plane offset, tet-face adjacency, and projected edge overlap.\n";
    out << "# clipped_surface_plane_offset " << clippedSurfacePlaneOffset << "\n";
    out << "# vc <v> rgb, tg <v> xyzw, and va <v> <name> <count> values preserve nonstandard vertex data.\n";
    out << "mtllib " << mtlPath.filename().string() << "\n";
    out << "# clipped_tet_mesh_count " << meshes.size() << "\n";
    if(binding)sample_utilities::writeSkinningBinding(out,*binding);
    if (adaptiveQuality)
    {
        if (!adaptiveQuality->computed || adaptiveQuality->clippedTriangleFallbackReasons.size() != meshes.size())
            throw std::runtime_error("SkeletonAdaptive fragment quality table does not match meshes");
        for (std::size_t m = 0; m < meshes.size(); ++m)
            if (meshes[m].tetIndex != static_cast<int>(m) ||
                adaptiveQuality->clippedTriangleFallbackReasons[m].size() != meshes[m].triangleIndices.size()/3)
                throw std::runtime_error("SkeletonAdaptive fragment quality IDs are inconsistent");
        out << "saq_version 1\n";
    }

    std::size_t nonEmpty = 0;
    std::size_t totalVerts = 0;
    std::size_t totalFaces = 0;
    int vertexBase = 1;
    int normalBase = 1;
    int texcoordBase = 1;
    std::size_t emittedTriangleOrdinal = 1u;

    for (const SkinnedTetCageAPI::ClippedTetSurfaceMesh& mesh : meshes)
    {
        const std::size_t faceCount = mesh.triangleIndices.size() / 3;
        if (mesh.triangleIndices.size() != faceCount * 3u ||
            mesh.sourceTriangleForTriangle.size() != faceCount)
        {
            throw std::runtime_error(
                "Clipped tet surface mesh has inconsistent triangle/source-triangle metadata");
        }
        if (std::any_of(
                mesh.sourceTriangleForTriangle.begin(),
                mesh.sourceTriangleForTriangle.end(),
                [](int sourceTriangle) { return sourceTriangle < 0; }))
        {
            throw std::runtime_error(
                "Clipped tet surface mesh contains a negative original source-triangle ID");
        }

        out << "g clipped_tet_" << mesh.tetIndex << "\n";
        out << "# local_vertices " << mesh.vertices.size()
            << " local_triangles " << faceCount << "\n";

        if (mesh.vertices.empty() || faceCount == 0)
        {
            continue;
        }

        ++nonEmpty;
        totalVerts += mesh.vertices.size();
        totalFaces += faceCount;

        out << "usemtl clipped_tet_" << mesh.tetIndex << "\n";

        int normalAttr = -1;
        int colorAttr = -1;
        int texcoordAttr = -1;
        int tangentAttr = -1;
        std::vector<int> genericAttributes;
        for (int ai = 0; ai < static_cast<int>(mesh.attributes.size()); ++ai)
        {
            const auto& a = mesh.attributes[static_cast<std::size_t>(ai)];
            std::string name = a.name;
            std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
            const std::size_t expectedValueCount =
                a.componentCount > 0
                    ? mesh.vertices.size() * static_cast<std::size_t>(a.componentCount)
                    : 0u;
            if (a.componentCount <= 0 || a.componentCount > 64 ||
                a.values.size() != expectedValueCount)
            {
                throw std::runtime_error(
                    "Clipped tet surface mesh has a malformed attribute '" +
                    a.name + "'");
            }

            if (name == "NORMAL")
            {
                if (a.componentCount != 3)
                    throw std::runtime_error("Clipped NORMAL attribute must have three components");
                normalAttr = ai;
            }
            else if (name == "COLOR_0")
            {
                if (a.componentCount != 3 && a.componentCount != 4)
                    throw std::runtime_error("Clipped COLOR_0 attribute must have three or four components");
                colorAttr = ai;
            }
            else if (name == "TEXCOORD_0")
            {
                if (a.componentCount != 2)
                    throw std::runtime_error("Clipped TEXCOORD_0 attribute must have two components");
                texcoordAttr = ai;
            }
            else if (name == "TANGENT")
            {
                if (a.componentCount != 4)
                    throw std::runtime_error("Clipped TANGENT attribute must have four components");
                tangentAttr = ai;
            }
            else
            {
                genericAttributes.push_back(ai);
            }
        }

        if (mesh.boneOffsets.size() != mesh.vertices.size() + 1 ||
            mesh.boneIDs.size() != mesh.boneWeights.size() ||
            (!mesh.boneOffsets.empty() && static_cast<std::size_t>(mesh.boneOffsets.back()) != mesh.boneIDs.size()))
        {
            throw std::runtime_error("Clipped tet surface mesh has malformed per-vertex bone influence arrays");
        }
        for (std::size_t vi = 0; vi < mesh.vertices.size(); ++vi)
        {
            const vec3f& p = mesh.vertices[vi];
            const int globalVertexIndex = vertexBase + static_cast<int>(vi);
            out << "v " << p.x << " " << p.y << " " << p.z << "\n";



            if (colorAttr >= 0)
            {
                const auto& color = mesh.attributes[static_cast<std::size_t>(colorAttr)];
                const std::size_t base = vi * static_cast<std::size_t>(color.componentCount);
                out << "vc " << globalVertexIndex
                    << " " << color.values[base + 0u]
                    << " " << color.values[base + 1u]
                    << " " << color.values[base + 2u] << "\n";
            }

            if (texcoordAttr >= 0)
            {
                const auto& uv = mesh.attributes[static_cast<std::size_t>(texcoordAttr)].values;
                out << "vt " << uv[vi * 2u + 0u]
                    << " " << uv[vi * 2u + 1u] << "\n";
            }

            if (tangentAttr >= 0)
            {
                const auto& tangent = mesh.attributes[static_cast<std::size_t>(tangentAttr)].values;
                out << "tg " << globalVertexIndex
                    << " " << tangent[vi * 4u + 0u]
                    << " " << tangent[vi * 4u + 1u]
                    << " " << tangent[vi * 4u + 2u]
                    << " " << tangent[vi * 4u + 3u] << "\n";
            }

            for (int attributeIndex : genericAttributes)
            {
                const auto& attribute = mesh.attributes[static_cast<std::size_t>(attributeIndex)];
                const std::size_t base = vi * static_cast<std::size_t>(attribute.componentCount);
                out << "va " << globalVertexIndex << " " << attribute.name
                    << " " << attribute.componentCount;
                for (int component = 0; component < attribute.componentCount; ++component)
                    out << " " << attribute.values[base + static_cast<std::size_t>(component)];
                out << "\n";
            }

            // Non-standard but deliberately simple skinning extension shared
            // with the DXR sample:
            //     vw <1-based-obj-vertex> <boneID> <weight> ...
            // These are the clipped/interpolated bone IDs and weights of the
            // GLB/source rest triangle vertex that produced this OBJ vertex.
            const int begin = mesh.boneOffsets[vi];
            const int end = mesh.boneOffsets[vi + 1];
            if (begin < 0 || end < begin || static_cast<std::size_t>(end) > mesh.boneIDs.size())
            {
                throw std::runtime_error("Clipped tet surface mesh has an invalid bone offset range");
            }

            out << "vw " << globalVertexIndex;
            for (int k = begin; k < end; ++k)
            {
                out << " " << mesh.boneIDs[static_cast<std::size_t>(k)]
                    << " " << mesh.boneWeights[static_cast<std::size_t>(k)];
            }
            out << "\n";
        }

        auto writeTriangle = [&](std::size_t faceIndex, int a, int b, int c,
                                 int na, int nb, int nc)
        {
            const int sourceTriangle = mesh.sourceTriangleForTriangle[faceIndex];
            if (sourceTriangle < 0 ||
                static_cast<std::size_t>(sourceTriangle) >= sourceTriangleProvenance.size())
            {
                throw std::runtime_error(
                    "Clipped tet surface source triangle is outside the GLB provenance table");
            }
            const SampleIO::SourceTriangleProvenance& provenance =
                sourceTriangleProvenance[static_cast<std::size_t>(sourceTriangle)];
            const int tangentFrameSign =
                sourceTriangleTangentFrameSigns[static_cast<std::size_t>(sourceTriangle)];

            // The material record deliberately precedes its face. The viewer
            // attaches it to the next parsed face, including every triangle
            // produced if a third-party writer later emits a polygon.
            out << "fm " << emittedTriangleOrdinal
                << " " << sourceTriangle
                << " " << provenance.sourceMaterialIndex
                << " " << provenance.sourceNodeIndex
                << " " << provenance.sourceMeshIndex
                << " " << provenance.sourcePrimitiveIndex
                << " " << provenance.sourcePrimitiveTriangleIndex << "\n";
            out << "tf " << emittedTriangleOrdinal << " " << tangentFrameSign << "\n";
            if (adaptiveQuality)
            {
                const unsigned char reasons = adaptiveQuality->clippedTriangleFallbackReasons[mesh.tetIndex][faceIndex];
                if (!sample_utilities::validSkeletonAdaptiveQualityReasons(reasons)) throw std::runtime_error("SkeletonAdaptive fragment quality reason bits are invalid");
                out << "saf " << emittedTriangleOrdinal << " " << +reasons << "\n";
            }

            auto writeCorner = [&](int localVertex, int oneBasedNormal)
            {
                out << (vertexBase + localVertex);
                if (texcoordAttr >= 0)
                    out << "/" << (texcoordBase + localVertex) << "/" << oneBasedNormal;
                else
                    out << "//" << oneBasedNormal;
            };

            out << "f ";
            writeCorner(a, na);
            out << " ";
            writeCorner(b, nb);
            out << " ";
            writeCorner(c, nc);
            out << "\n";
            out << "st " << emittedTriangleOrdinal << " " << sourceTriangle << "\n";
            ++emittedTriangleOrdinal;
        };

        if (normalAttr >= 0)
        {
            const auto& normals = mesh.attributes[static_cast<std::size_t>(normalAttr)].values;
            for (std::size_t i = 0; i < mesh.vertices.size(); ++i)
            {
                out << "vn " << normals[i * 3 + 0] << " " << normals[i * 3 + 1] << " " << normals[i * 3 + 2] << "\n";
            }

            for (std::size_t f = 0; f < faceCount; ++f)
            {
                const int a = mesh.triangleIndices[f * 3 + 0];
                const int b = mesh.triangleIndices[f * 3 + 1];
                const int c = mesh.triangleIndices[f * 3 + 2];
                writeTriangle(
                    f, a, b, c,
                    normalBase + a,
                    normalBase + b,
                    normalBase + c);
            }

            normalBase += static_cast<int>(mesh.vertices.size());
        }
        else
        {
            // If the GLB/source mesh did not provide vertex normals, still write
            // one geometric normal per clipped triangle so the debug OBJ has
            // useful shading information without storing extra attributes.
            const int faceNormalBase = normalBase;
            for (std::size_t f = 0; f < faceCount; ++f)
            {
                const int ia = mesh.triangleIndices[f * 3 + 0];
                const int ib = mesh.triangleIndices[f * 3 + 1];
                const int ic = mesh.triangleIndices[f * 3 + 2];
                const vec3f& pa = mesh.vertices[static_cast<std::size_t>(ia)];
                const vec3f& pb = mesh.vertices[static_cast<std::size_t>(ib)];
                const vec3f& pc = mesh.vertices[static_cast<std::size_t>(ic)];
                const Vec3 a(pa.x, pa.y, pa.z);
                const Vec3 b(pb.x, pb.y, pb.z);
                const Vec3 c(pc.x, pc.y, pc.z);
                Vec3 n = normalize(cross(b - a, c - a));
                if (!(dot(n, n) > 1.0e-20))
                    n = Vec3(0.0, 1.0, 0.0);
                out << "vn " << n.x << " " << n.y << " " << n.z << "\n";
            }

            for (std::size_t f = 0; f < faceCount; ++f)
            {
                const int a = mesh.triangleIndices[f * 3 + 0];
                const int b = mesh.triangleIndices[f * 3 + 1];
                const int c = mesh.triangleIndices[f * 3 + 2];
                const int ni = faceNormalBase + static_cast<int>(f);
                writeTriangle(f, a, b, c, ni, ni, ni);
            }

            normalBase += static_cast<int>(faceCount);
        }

        vertexBase += static_cast<int>(mesh.vertices.size());
        if (texcoordAttr >= 0)
            texcoordBase += static_cast<int>(mesh.vertices.size());
    }

    std::cout << "Wrote clipped per-tet surface OBJ: " << path.string() << "\n";
    std::cout << "Wrote clipped per-tet surface MTL: " << mtlPath.string() << "\n";
    std::cout << "Clipped per-tet surface groups: total = " << meshes.size()
              << ", non-empty = " << nonEmpty
              << ", local vertices = " << totalVerts
              << ", local triangles = " << totalFaces << "\n";
}

void writeClippedTetSurfaceObj(
    const fs::path& path,
    const std::vector<SkinnedTetCageAPI::ClippedTetSurfaceMesh>& meshes,
    const std::vector<SampleIO::SourceTriangleProvenance>& sourceTriangleProvenance,
    double clippedSurfacePlaneOffset)
{
    writeClippedTetSurfaceObj(
        path,
        meshes,
        sourceTriangleProvenance,
        std::vector<int>(sourceTriangleProvenance.size(), 0),
        clippedSurfacePlaneOffset);
}


void writeSurfaceExclusionBindings(
    const fs::path& path,
    const SkinnedTetCageAPI::SurfaceExclusionResult& exclusion)
{
    if (exclusion.selectedSourceVertices.size() != exclusion.sourceVertexRoles.size())
    {
        throw std::runtime_error("Surface exclusion result has mismatched source vertex arrays");
    }

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream out(path, std::ios::binary);
    if (!out) throw std::runtime_error("Cannot write surface exclusion bindings: " + path.string());
    out << std::setprecision(17);
    out << "# SkinnedTetCageBuilder surface exclusion and final-cage seam bindings\n";
    out << "# Source vertex and triangle IDs are zero-based flattened raw glTF indices.\n";
    out << "# sv v: selected source vertex\n";
    out << "# xt t: excluded source triangle (all three source corners selected)\n";
    out << "# vr v role: 0 unused, 1 tet-only, 2 user-only, 3 shared-boundary\n";
    out << "# be v0 v1: canonical ownership-boundary source edge\n";
    out << "# bv v tet b0 b1 b2 b3 residual: original boundary vertex tet binding\n";
    out << "# bs v0 v1 t0 t1 tet b00 b01 b02 b03 b10 b11 b12 b13: exact edge interval binding\n";
    out << "format skinned_tet_surface_exclusion 2\n";
    out << "source_vertex_count " << exclusion.selectedSourceVertices.size() << "\n";
    out << "source_triangle_count " << exclusion.sourceTriangleExcluded.size() << "\n";
    out << "selected_vertex_count " << exclusion.selectedVertexCount << "\n";
    out << "excluded_triangle_count " << exclusion.excludedTriangleCount << "\n";
    out << "active_triangle_count " << exclusion.activeTriangleCount << "\n";
    out << "boundary_vertex_count " << exclusion.boundarySourceVertexIndices.size() << "\n";
    out << "boundary_edge_count " << exclusion.boundarySourceEdges.size() << "\n";
    out << "boundary_vertex_binding_count " << exclusion.boundaryVertexBindings.size() << "\n";
    out << "boundary_segment_count " << exclusion.boundaryTetSegments.size() << "\n";
    out << "uncovered_boundary_vertex_count " << exclusion.uncoveredBoundaryVertexCount << "\n";
    out << "uncovered_boundary_edge_count " << exclusion.uncoveredBoundaryEdgeCount << "\n";
    out << "maximum_bind_pose_residual " << exclusion.maximumBindPoseResidual << "\n";

    for (std::size_t vertex = 0; vertex < exclusion.selectedSourceVertices.size(); ++vertex)
    {
        if (exclusion.selectedSourceVertices[vertex] != 0) out << "sv " << vertex << "\n";
        out << "vr " << vertex << " "
            << static_cast<int>(exclusion.sourceVertexRoles[vertex]) << "\n";
    }
    for (std::size_t triangle = 0; triangle < exclusion.sourceTriangleExcluded.size(); ++triangle)
    {
        if (exclusion.sourceTriangleExcluded[triangle] != 0) out << "xt " << triangle << "\n";
    }
    for (const std::array<int, 2>& edge : exclusion.boundarySourceEdges)
    {
        out << "be " << edge[0] << " " << edge[1] << "\n";
    }
    for (const SkinnedTetCageAPI::BoundaryVertexBinding& binding : exclusion.boundaryVertexBindings)
    {
        out << "bv " << binding.sourceVertexIndex
            << " " << binding.tetBinding.tetIndex;
        for (float value : binding.tetBinding.barycentric) out << " " << value;
        out << " " << binding.bindPoseResidual << "\n";
    }
    for (const SkinnedTetCageAPI::BoundaryTetSegment& segment : exclusion.boundaryTetSegments)
    {
        out << "bs " << segment.sourceVertex0
            << " " << segment.sourceVertex1
            << " " << segment.edgeT0
            << " " << segment.edgeT1
            << " " << segment.tetIndex;
        for (float value : segment.barycentric0) out << " " << value;
        for (float value : segment.barycentric1) out << " " << value;
        out << "\n";
    }

    std::cout << "Wrote surface exclusion bindings: " << path.string() << "\n";
}


} // namespace SampleIO
