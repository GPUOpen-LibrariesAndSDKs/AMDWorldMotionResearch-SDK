// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared immutable glTF animation evaluation and nearest-source weight transfer. Templates borrow sample records while traversal/interpolation scratch remains local to each call.

#pragma once
#include "GltfData.h"
#include <algorithm>
#include <functional>
#include <memory>
#include <numeric>
#include <set>

namespace sample_utilities
{
namespace gltf
{
inline SkinningAsset::Quat normalize(SkinningAsset::Quat q)
{
    const float len = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (len <= 0.0f) return {};
    q.x /= len; q.y /= len; q.z /= len; q.w /= len;
    return q;
}

inline SkinningAsset::Quat slerp(SkinningAsset::Quat a, SkinningAsset::Quat b, float t)
{
    a = normalize(a);
    b = normalize(b);
    float cosTheta = a.x*b.x + a.y*b.y + a.z*b.z + a.w*b.w;
    if (cosTheta < 0.0f)
    {
        b.x = -b.x; b.y = -b.y; b.z = -b.z; b.w = -b.w;
        cosTheta = -cosTheta;
    }
    if (cosTheta > 0.9995f)
    {
        return normalize({ a.x + t*(b.x-a.x), a.y + t*(b.y-a.y), a.z + t*(b.z-a.z), a.w + t*(b.w-a.w) });
    }
    const float theta = std::acos(std::max(-1.0f, std::min(1.0f, cosTheta)));
    const float sinTheta = std::sin(theta);
    const float s0 = std::sin((1.0f - t) * theta) / sinTheta;
    const float s1 = std::sin(t * theta) / sinTheta;
    return normalize({ s0*a.x + s1*b.x, s0*a.y + s1*b.y, s0*a.z + s1*b.z, s0*a.w + s1*b.w });
}

inline SkinningAsset::Mat4 identity4()
{
    SkinningAsset::Mat4 m;
    m.m[0] = m.m[5] = m.m[10] = m.m[15] = 1.0f;
    return m;
}

inline SkinningAsset::Mat4 translation4(const Vec3& t)
{
    SkinningAsset::Mat4 m = identity4();
    m.m[12] = t.x; m.m[13] = t.y; m.m[14] = t.z;
    return m;
}

inline SkinningAsset::Mat4 scale4(const Vec3& s)
{
    SkinningAsset::Mat4 m = identity4();
    m.m[0] = s.x; m.m[5] = s.y; m.m[10] = s.z;
    return m;
}

inline SkinningAsset::Mat4 rotation4(SkinningAsset::Quat q)
{
    q = normalize(q);
    const float x = q.x, y = q.y, z = q.z, w = q.w;
    const float xx = x*x, yy = y*y, zz = z*z;
    const float xy = x*y, xz = x*z, yz = y*z;
    const float wx = w*x, wy = w*y, wz = w*z;
    SkinningAsset::Mat4 r = identity4();
    r.m[0] = 1.0f - 2.0f*(yy + zz);
    r.m[1] = 2.0f*(xy + wz);
    r.m[2] = 2.0f*(xz - wy);
    r.m[4] = 2.0f*(xy - wz);
    r.m[5] = 1.0f - 2.0f*(xx + zz);
    r.m[6] = 2.0f*(yz + wx);
    r.m[8] = 2.0f*(xz + wy);
    r.m[9] = 2.0f*(yz - wx);
    r.m[10] = 1.0f - 2.0f*(xx + yy);
    return r;
}

inline SkinningAsset::Mat4 mul4(const SkinningAsset::Mat4& a, const SkinningAsset::Mat4& b)
{
    SkinningAsset::Mat4 r;
    for (int c = 0; c < 4; ++c)
    {
        for (int row = 0; row < 4; ++row)
        {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) s += a.m[k*4 + row] * b.m[c*4 + k];
            r.m[c*4 + row] = s;
        }
    }
    return r;
}

inline Vec3 transformPoint4(const SkinningAsset::Mat4& m, const Vec3& p)
{
    const float x = m.m[0]*p.x + m.m[4]*p.y + m.m[8]*p.z + m.m[12];
    const float y = m.m[1]*p.x + m.m[5]*p.y + m.m[9]*p.z + m.m[13];
    const float z = m.m[2]*p.x + m.m[6]*p.y + m.m[10]*p.z + m.m[14];
    const float w = m.m[3]*p.x + m.m[7]*p.y + m.m[11]*p.z + m.m[15];
    if (std::fabs(w) > 1e-20f && std::fabs(w - 1.0f) > 1e-6f) return { x/w, y/w, z/w };
    return { x, y, z };
}

inline Vec3 vec3FromJson(const Json* j, const Vec3& fallback)
{
    const std::vector<double> a = numberArray(j);
    if (a.size() < 3) return fallback;
    return { static_cast<float>(a[0]), static_cast<float>(a[1]), static_cast<float>(a[2]) };
}

inline SkinningAsset::Quat quatFromVec4(const SkinningAsset::Vec4& v)
{
    return normalize({ v.x, v.y, v.z, v.w });
}

inline SkinningAsset::Quat quatFromJson(const Json* j, SkinningAsset::Quat fallback)
{
    const std::vector<double> a = numberArray(j);
    if (a.size() < 4) return fallback;
    return normalize({ static_cast<float>(a[0]), static_cast<float>(a[1]), static_cast<float>(a[2]), static_cast<float>(a[3]) });
}

inline SkinningAsset::Mat4 mat4FromJson(const Json* j, const SkinningAsset::Mat4& fallback)
{
    const std::vector<double> a = numberArray(j);
    if (a.size() < 16) return fallback;
    SkinningAsset::Mat4 m;
    for (int i = 0; i < 16; ++i) m.m[i] = static_cast<float>(a[i]);
    return m;
}

template<class Asset>
void parseNodesSkinsAnimations(const GltfModel& model, Asset& asset)
{
    asset.m_nodes.clear();
    if (const Json* nodes = model.root.get("nodes"))
    {
        asset.m_nodes.resize(nodes->arrayValue.size());
        for (std::size_t i = 0; i < nodes->arrayValue.size(); ++i)
        {
            const Json& jn = nodes->arrayValue[i];
            SkinningAsset::Node n;
            n.mesh = jn.intOr("mesh", -1);
            n.skin = jn.intOr("skin", -1);
            n.translation = vec3FromJson(jn.get("translation"), {});
            n.rotation = quatFromJson(jn.get("rotation"), {});
            n.scale = vec3FromJson(jn.get("scale"), { 1.0f, 1.0f, 1.0f });
            if (const Json* m = jn.get("matrix")) { n.hasMatrix = true; n.matrix = mat4FromJson(m, identity4()); }
            if (const Json* children = jn.get("children"))
            {
                for (const Json& c : children->arrayValue) if (c.isNumber()) n.children.push_back(static_cast<int>(std::llround(c.numberValue)));
            }
            asset.m_nodes[i] = n;
        }
    }
    asset.m_parent.assign(asset.m_nodes.size(), -1);
    for (std::size_t i = 0; i < asset.m_nodes.size(); ++i)
        for (int c : asset.m_nodes[i].children)
            if (c >= 0 && c < static_cast<int>(asset.m_parent.size())) asset.m_parent[static_cast<std::size_t>(c)] = static_cast<int>(i);

    AccessorReader reader(model);
    if (const Json* skins = model.root.get("skins"))
    {
        for (const Json& js : skins->arrayValue)
        {
            SkinningAsset::Skin s;
            s.inverseBindMatrices = js.intOr("inverseBindMatrices", -1);
            if (const Json* joints = js.get("joints"))
            {
                for (const Json& j : joints->arrayValue) if (j.isNumber()) s.joints.push_back(static_cast<int>(std::llround(j.numberValue)));
            }
            if (s.inverseBindMatrices >= 0)
            {
                const std::size_t n = std::min<std::size_t>(reader.accessorCount(s.inverseBindMatrices), s.joints.size());
                for (std::size_t i = 0; i < n; ++i) s.inverseBind.push_back(reader.readMat4(s.inverseBindMatrices, i));
            }
            while (s.inverseBind.size() < s.joints.size()) s.inverseBind.push_back(identity4());
            asset.m_skins.push_back(std::move(s));
        }
    }

    if (const Json* anims = model.root.get("animations"))
    {
        for (const Json& ja : anims->arrayValue)
        {
            SkinningAsset::Animation anim;
            if (const Json* samplers = ja.get("samplers"))
            {
                for (const Json& js : samplers->arrayValue)
                {
                    SkinningAsset::AnimationSampler s;
                    s.input = js.intOr("input", -1);
                    s.output = js.intOr("output", -1);
                    s.interpolation = js.stringOr("interpolation", "LINEAR");
                    if (s.input >= 0)
                    {
                        const std::size_t n = reader.accessorCount(s.input);
                        for (std::size_t i = 0; i < n; ++i)
                        {
                            const float t = static_cast<float>(reader.readComponent(s.input, i, 0));
                            s.times.push_back(t);
                            anim.duration = std::max(anim.duration, t);
                        }
                    }
                    anim.samplers.push_back(std::move(s));
                }
            }
            if (const Json* channels = ja.get("channels"))
            {
                for (const Json& jc : channels->arrayValue)
                {
                    SkinningAsset::AnimationChannel ch;
                    ch.sampler = jc.intOr("sampler", -1);
                    if (const Json* target = jc.get("target"))
                    {
                        ch.targetNode = target->intOr("node", -1);
                        ch.path = target->stringOr("path", "");
                    }
                    anim.channels.push_back(std::move(ch));
                }
            }
            asset.m_animations.push_back(std::move(anim));
        }
    }
}

inline bool parseAttributeSetIndex(const std::string& name, const char* prefix, int& setIndex)
{
    const std::string p(prefix);
    if (name.size() <= p.size() || name.compare(0, p.size(), p) != 0) return false;
    int v = 0;
    for (std::size_t i = p.size(); i < name.size(); ++i)
    {
        if (!std::isdigit(static_cast<unsigned char>(name[i]))) return false;
        v = v * 10 + (name[i] - '0');
    }
    setIndex = v;
    return true;
}

inline std::vector<int> collectJointWeightSetIndices(const Primitive& prim)
{
    std::set<int> sets;
    for (const auto& kv : prim.attributes)
    {
        int set = -1;
        if (!parseAttributeSetIndex(kv.first, "JOINTS_", set)) continue;
        if (prim.attributes.find("WEIGHTS_" + std::to_string(set)) != prim.attributes.end()) sets.insert(set);
    }
    return std::vector<int>(sets.begin(), sets.end());
}

inline std::vector<Influence> readInfluences(const AccessorReader& reader, const Primitive& prim, std::uint32_t vi)
{
    const std::vector<int> sets = collectJointWeightSetIndices(prim);
    if (sets.empty()) return { Influence{0, 1.0f} };
    std::map<int, double> merged;
    for (int set : sets)
    {
        const auto ji = prim.attributes.find("JOINTS_" + std::to_string(set));
        const auto wi = prim.attributes.find("WEIGHTS_" + std::to_string(set));
        if (ji == prim.attributes.end() || wi == prim.attributes.end()) continue;
        const std::array<std::uint32_t, 4> joints = reader.readUVec4(ji->second, vi);
        const SkinningAsset::Vec4 w = reader.readVec4(wi->second, vi);
        const float ww[4] = { w.x, w.y, w.z, w.w };
        for (int k = 0; k < 4; ++k)
            if (std::isfinite(ww[k]) && ww[k] > 0.0f) merged[static_cast<int>(joints[k])] += ww[k];
    }
    double sum = 0.0;
    for (const auto& kv : merged) sum += kv.second;
    if (sum <= 1e-30) return { Influence{0, 1.0f} };
    std::vector<Influence> out;
    for (const auto& kv : merged) out.push_back({ kv.first, static_cast<float>(kv.second / sum) });
    std::sort(out.begin(), out.end(), [](const Influence& a, const Influence& b) { return a.weight != b.weight ? a.weight > b.weight : a.boneID < b.boneID; });
    return out;
}

template<class Asset>
int chooseSelectedSkin(const Asset& asset)
{
    std::set<int> skins;
    for (const SkinningAsset::Node& n : asset.m_nodes)
        if (n.mesh >= 0 && n.skin >= 0) skins.insert(n.skin);
    if (skins.empty()) return -1;
    if (skins.size() > 1)
    {
        throw std::runtime_error("This sample currently supports one glTF skin namespace per scene. The asset uses multiple skins.");
    }
    return *skins.begin();
}

struct SampleValue
{
    Vec3 v3;
    SkinningAsset::Quat q;
};

inline Vec3 cubicHermiteVec3(const Vec3& p0, const Vec3& m0, const Vec3& p1, const Vec3& m1, float u)
{
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
    const float h10 = u3 - 2.0f * u2 + u;
    const float h01 = -2.0f * u3 + 3.0f * u2;
    const float h11 = u3 - u2;
    return p0 * h00 + m0 * h10 + p1 * h01 + m1 * h11;
}

inline SkinningAsset::Vec4 cubicHermiteVec4(
    const SkinningAsset::Vec4& p0,
    const SkinningAsset::Vec4& m0,
    const SkinningAsset::Vec4& p1,
    const SkinningAsset::Vec4& m1,
    float u)
{
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float h00 = 2.0f * u3 - 3.0f * u2 + 1.0f;
    const float h10 = u3 - 2.0f * u2 + u;
    const float h01 = -2.0f * u3 + 3.0f * u2;
    const float h11 = u3 - u2;
    return {
        p0.x * h00 + m0.x * h10 + p1.x * h01 + m1.x * h11,
        p0.y * h00 + m0.y * h10 + p1.y * h01 + m1.y * h11,
        p0.z * h00 + m0.z * h10 + p1.z * h01 + m1.z * h11,
        p0.w * h00 + m0.w * h10 + p1.w * h01 + m1.w * h11
    };
}

inline SampleValue sampleAnimationSampler(const GltfModel& model, const SkinningAsset::AnimationSampler& sampler, float time, const std::string& path)
{
    AccessorReader reader(model);
    SampleValue out;
    if (sampler.input < 0 || sampler.output < 0 || sampler.times.empty()) return out;

    const std::size_t n = sampler.times.size();
    const bool cubic = (sampler.interpolation == "CUBICSPLINE");
    const std::size_t outputCount = reader.accessorCount(sampler.output);

    // glTF CUBICSPLINE output accessors contain triplets per key: in-tangent,
    // value, out-tangent. LINEAR and STEP contain one value per key. Handling
    // the triplet layout explicitly prevents the sample from silently treating
    // CUBICSPLINE animations as ordinary linear data.
    if (cubic)
    {
        if (outputCount < n * 3)
            throw std::runtime_error("glTF CUBICSPLINE animation sampler has too few output values.");
    }
    else if (outputCount < n)
    {
        throw std::runtime_error("glTF animation sampler has too few output values.");
    }

    auto valueIndex = [&](std::size_t key) -> std::size_t
    {
        return cubic ? key * 3 + 1 : key;
    };

    if (time <= sampler.times.front())
    {
        const std::size_t k = valueIndex(0);
        if (path == "rotation") out.q = quatFromVec4(reader.readVec4(sampler.output, k));
        else out.v3 = reader.readVec3(sampler.output, k);
        return out;
    }
    if (time >= sampler.times.back())
    {
        const std::size_t k = valueIndex(n - 1);
        if (path == "rotation") out.q = quatFromVec4(reader.readVec4(sampler.output, k));
        else out.v3 = reader.readVec3(sampler.output, k);
        return out;
    }

    auto it = std::upper_bound(sampler.times.begin(), sampler.times.end(), time);
    std::size_t i1 = static_cast<std::size_t>(it - sampler.times.begin());
    std::size_t i0 = i1 - 1;
    const float span = sampler.times[i1] - sampler.times[i0];
    const float u = span > 0.0f ? (time - sampler.times[i0]) / span : 0.0f;

    if (sampler.interpolation == "STEP")
    {
        i1 = i0;
    }

    if (path == "rotation")
    {
        if (cubic)
        {
            const SkinningAsset::Vec4 p0 = reader.readVec4(sampler.output, i0 * 3 + 1);
            SkinningAsset::Vec4 m0 = reader.readVec4(sampler.output, i0 * 3 + 2);
            const SkinningAsset::Vec4 p1 = reader.readVec4(sampler.output, i1 * 3 + 1);
            SkinningAsset::Vec4 m1 = reader.readVec4(sampler.output, i1 * 3 + 0);
            // glTF tangents are derivatives with respect to seconds; cubic
            // Hermite interpolation over normalized u scales them by delta time.
            m0.x *= span; m0.y *= span; m0.z *= span; m0.w *= span;
            m1.x *= span; m1.y *= span; m1.z *= span; m1.w *= span;
            out.q = quatFromVec4(cubicHermiteVec4(p0, m0, p1, m1, u));
        }
        else
        {
            const auto a = quatFromVec4(reader.readVec4(sampler.output, i0));
            const auto b = quatFromVec4(reader.readVec4(sampler.output, i1));
            out.q = (sampler.interpolation == "STEP") ? a : slerp(a, b, u);
        }
    }
    else
    {
        if (cubic)
        {
            const Vec3 p0 = reader.readVec3(sampler.output, i0 * 3 + 1);
            const Vec3 m0 = reader.readVec3(sampler.output, i0 * 3 + 2) * span;
            const Vec3 p1 = reader.readVec3(sampler.output, i1 * 3 + 1);
            const Vec3 m1 = reader.readVec3(sampler.output, i1 * 3 + 0) * span;
            out.v3 = cubicHermiteVec3(p0, m0, p1, m1, u);
        }
        else
        {
            const Vec3 a = reader.readVec3(sampler.output, i0);
            const Vec3 b = reader.readVec3(sampler.output, i1);
            out.v3 = (sampler.interpolation == "STEP") ? a : SampleMath::lerp(a, b, u);
        }
    }
    return out;
}

template<class Asset>
std::vector<SkinningAsset::Mat4> computeGlobalNodeMatrices(const GltfModel& model, const Asset& asset, int animIndex, float time)
{
    const int n = static_cast<int>(asset.m_nodes.size());
    std::vector<Vec3> tr(n);
    std::vector<SkinningAsset::Quat> rot(n);
    std::vector<Vec3> sc(n);
    std::vector<bool> animatedTRS(n, false);
    for (int i = 0; i < n; ++i)
    {
        tr[i] = asset.m_nodes[i].translation;
        rot[i] = asset.m_nodes[i].rotation;
        sc[i] = asset.m_nodes[i].scale;
    }
    if (animIndex >= 0 && animIndex < static_cast<int>(asset.m_animations.size()))
    {
        const auto& anim = asset.m_animations[static_cast<std::size_t>(animIndex)];
        for (const auto& ch : anim.channels)
        {
            if (ch.targetNode < 0 || ch.targetNode >= n || ch.sampler < 0 || ch.sampler >= static_cast<int>(anim.samplers.size())) continue;
            const auto& s = anim.samplers[static_cast<std::size_t>(ch.sampler)];
            if (ch.path == "translation")
            {
                tr[ch.targetNode] = sampleAnimationSampler(model, s, time, ch.path).v3;
                animatedTRS[ch.targetNode] = true;
            }
            else if (ch.path == "rotation")
            {
                rot[ch.targetNode] = sampleAnimationSampler(model, s, time, ch.path).q;
                animatedTRS[ch.targetNode] = true;
            }
            else if (ch.path == "scale")
            {
                sc[ch.targetNode] = sampleAnimationSampler(model, s, time, ch.path).v3;
                animatedTRS[ch.targetNode] = true;
            }
            // Morph-target weight channels are valid glTF animation channels,
            // but this sample does not implement morph targets. Ignore them
            // without marking the node as TRS-animated; otherwise a node that
            // uses a static matrix transform would accidentally be reset to TRS.
        }
    }

    std::vector<SkinningAsset::Mat4> local(n, identity4());
    for (int i = 0; i < n; ++i)
    {
        if (asset.m_nodes[i].hasMatrix && !animatedTRS[i]) local[i] = asset.m_nodes[i].matrix;
        else local[i] = mul4(mul4(translation4(tr[i]), rotation4(rot[i])), scale4(sc[i]));
    }

    std::vector<SkinningAsset::Mat4> global(n, identity4());
    std::vector<int> state(n, 0);
    std::function<void(int)> visit = [&](int i)
    {
        if (i < 0 || i >= n) return;
        if (state[i] == 2) return;
        if (state[i] == 1) throw std::runtime_error("Cycle in glTF node hierarchy");
        state[i] = 1;
        const int p = asset.m_parent[static_cast<std::size_t>(i)];
        if (p >= 0) { visit(p); global[i] = mul4(global[p], local[i]); }
        else global[i] = local[i];
        state[i] = 2;
    };
    for (int i = 0; i < n; ++i) visit(i);
    return global;
}

class SourceVertexKdTree
{
public:
    explicit SourceVertexKdTree(const std::vector<SourceVertex>& vertices) : m_vertices(vertices)
    {
        std::vector<int> ids(vertices.size());
        std::iota(ids.begin(), ids.end(), 0);
        m_root = build(ids, 0, static_cast<int>(ids.size()), 0);
    }
    int nearest(const Vec3& q, float& bestD2) const
    {
        bestD2 = std::numeric_limits<float>::infinity();
        int best = -1;
        nearestRecursive(m_root, q, best, bestD2);
        return best;
    }
private:
    struct Node { int vertex = -1; int axis = 0; int left = -1; int right = -1; };
    const std::vector<SourceVertex>& m_vertices;
    std::vector<Node> m_nodes;
    int m_root = -1;
    static float axisValue(const Vec3& p, int axis) { return axis == 0 ? p.x : (axis == 1 ? p.y : p.z); }
    static float dist2(const Vec3& a, const Vec3& b)
    {
        const Vec3 d = a - b;
        return SampleMath::dot(d, d);
    }
    int build(std::vector<int>& ids, int begin, int end, int depth)
    {
        if (begin >= end) return -1;
        const int axis = depth % 3;
        const int mid = (begin + end) / 2;
        std::nth_element(ids.begin() + begin, ids.begin() + mid, ids.begin() + end, [&](int a, int b)
        {
            return axisValue(m_vertices[static_cast<std::size_t>(a)].position, axis) < axisValue(m_vertices[static_cast<std::size_t>(b)].position, axis);
        });
        Node node;
        node.vertex = ids[mid];
        node.axis = axis;
        const int idx = static_cast<int>(m_nodes.size());
        m_nodes.push_back(node);
        m_nodes[static_cast<std::size_t>(idx)].left = build(ids, begin, mid, depth + 1);
        m_nodes[static_cast<std::size_t>(idx)].right = build(ids, mid + 1, end, depth + 1);
        return idx;
    }
    void nearestRecursive(int nodeIndex, const Vec3& q, int& best, float& bestD2) const
    {
        if (nodeIndex < 0) return;
        const Node& n = m_nodes[static_cast<std::size_t>(nodeIndex)];
        const Vec3 p = m_vertices[static_cast<std::size_t>(n.vertex)].position;
        const float d2 = dist2(p, q);
        if (d2 < bestD2) { bestD2 = d2; best = n.vertex; }
        const float delta = axisValue(q, n.axis) - axisValue(p, n.axis);
        const int nearChild = delta <= 0.0f ? n.left : n.right;
        const int farChild = delta <= 0.0f ? n.right : n.left;
        nearestRecursive(nearChild, q, best, bestD2);
        if (delta * delta < bestD2) nearestRecursive(farChild, q, best, bestD2);
    }
};

template<class Asset>
std::vector<float> selectedAnimationSampleTimes(const Asset& asset)
{
    std::vector<float> out;
    if (!asset.m_valid || asset.m_selectedAnimation < 0 || asset.m_selectedAnimation >= static_cast<int>(asset.m_animations.size()))
    {
        out.push_back(0.0f);
        return out;
    }

    const SkinningAsset::Animation& anim = asset.m_animations[static_cast<std::size_t>(asset.m_selectedAnimation)];
    out.push_back(0.0f);
    if (anim.duration > 0.0f) out.push_back(anim.duration);
    for (const SkinningAsset::AnimationSampler& sampler : anim.samplers)
    {
        for (float t : sampler.times)
        {
            if (std::isfinite(t)) out.push_back(std::max(0.0f, t));
        }
    }

    std::sort(out.begin(), out.end());
    std::vector<float> uniqueTimes;
    uniqueTimes.reserve(out.size());
    for (float t : out)
    {
        if (uniqueTimes.empty() || std::abs(t - uniqueTimes.back()) > 1.0e-5f)
            uniqueTimes.push_back(t);
    }
    return uniqueTimes;
}

template<class Asset>
std::vector<SkinningAsset::Mat4> sampleBoneMatrices(const GltfModel& model, const Asset& asset, float timeSeconds)
{
    std::vector<SkinningAsset::Mat4> bones(asset.m_boneCount, identity4());
    if (!asset.m_valid) return bones;

    if (!asset.m_modelStorage) return bones;

    float t = timeSeconds;
    if (asset.m_durationSeconds > 0.0f) t = std::fmod(std::max(0.0f, t), asset.m_durationSeconds);
    const std::vector<SkinningAsset::Mat4> globals = computeGlobalNodeMatrices(model, asset, asset.m_selectedAnimation, t);
    if (asset.m_selectedSkin < 0 || asset.m_selectedSkin >= static_cast<int>(asset.m_skins.size())) return bones;
    const SkinningAsset::Skin& skin = asset.m_skins[static_cast<std::size_t>(asset.m_selectedSkin)];
    for (std::size_t bi = 0; bi < skin.joints.size() && bi < bones.size(); ++bi)
    {
        const int jointNode = skin.joints[bi];
        if (jointNode >= 0 && jointNode < static_cast<int>(globals.size()))
            bones[bi] = mul4(globals[static_cast<std::size_t>(jointNode)], skin.inverseBind[bi]);
    }
    return bones;
}

template<class Asset>
std::vector<Vec3> skinVertices(
    const Asset& asset,
    const std::vector<Vec3>& restVertices,
    const std::vector<std::vector<Influence>>& vertexInfluences,
    float timeSeconds)
{
    if (!asset.m_valid || vertexInfluences.size() != restVertices.size()) return restVertices;
    const std::vector<SkinningAsset::Mat4> bones = asset.sampleBoneMatrices(timeSeconds);
    std::vector<Vec3> out(restVertices.size());
    for (std::size_t i = 0; i < restVertices.size(); ++i)
    {
        Vec3 p = {};
        float used = 0.0f;
        for (const Influence& inf : vertexInfluences[i])
        {
            if (inf.weight <= 0.0f || inf.boneID < 0 || inf.boneID >= static_cast<int>(bones.size())) continue;
            p = p + transformPoint4(bones[static_cast<std::size_t>(inf.boneID)], restVertices[i]) * inf.weight;
            used += inf.weight;
        }
        out[i] = used > 1e-20f ? p / used : restVertices[i];
    }
    return out;
}
}
}
