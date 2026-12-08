// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Loads the TetCageBuilder-specific OBJ assets consumed by the renderer. The
// combined mini-mesh OBJ is split into one MiniMesh per tet_XXXX object/group,
// including positions, indices, colors, and normals. Cage OBJ files are parsed
// for standard v records plus custom t i j k l tetrahedron records.
// -----------------------------------------------------------------------------
#include "ObjLoader.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace tetdxr
{
namespace
{
    std::string narrowPath(const std::wstring& path)
    {
        return std::filesystem::path(path).string();
    }

    std::wstring widenAscii(const std::string& s)
    {
        return std::wstring(s.begin(), s.end());
    }

    std::ifstream openTextFile(const std::wstring& path)
    {
        std::ifstream in{ std::filesystem::path(path) };
        if (!in)
        {
            throw std::runtime_error("Could not open file: " + narrowPath(path));
        }
        return in;
    }

    std::vector<std::string> splitSlashToken(const std::string& token)
    {
        std::vector<std::string> parts;
        size_t start = 0;
        while (start <= token.size())
        {
            const size_t slash = token.find('/', start);
            if (slash == std::string::npos)
            {
                parts.push_back(token.substr(start));
                break;
            }
            parts.push_back(token.substr(start, slash - start));
            start = slash + 1;
        }
        return parts;
    }

    int parseObjIndexPart(const std::string& text, int elementCount, const char* label)
    {
        if (text.empty())
        {
            throw std::runtime_error(std::string("Invalid OBJ ") + label + " index.");
        }
        int idx = std::stoi(text);
        if (idx > 0)
        {
            --idx;
        }
        else if (idx < 0)
        {
            idx = elementCount + idx;
        }
        else
        {
            throw std::runtime_error("OBJ indices are one-based; zero is invalid.");
        }
        if (idx < 0 || idx >= elementCount)
        {
            throw std::runtime_error(std::string("OBJ ") + label + " index out of range.");
        }
        return idx;
    }

    struct ObjFaceVertex
    {
        int position = -1;
        int texcoord = -1;
        int normal = -1;
    };

    ObjFaceVertex parseFaceVertex(
        const std::string& token,
        int vertexCount,
        int texcoordCount,
        int normalCount)
    {
        // OBJ face tokens can be v, v/t, v//n, or v/t/n. The renderer needs
        // position indices for the BLAS and, when present, normal indices for
        // closest-hit diffuse lighting.
        const std::vector<std::string> parts = splitSlashToken(token);
        ObjFaceVertex out;
        out.position = parseObjIndexPart(parts.empty() ? std::string{} : parts[0], vertexCount, "vertex");
        if (parts.size() >= 2 && !parts[1].empty())
        {
            out.texcoord = parseObjIndexPart(parts[1], texcoordCount, "texture coordinate");
        }
        if (parts.size() >= 3 && !parts[2].empty())
        {
            out.normal = parseObjIndexPart(parts[2], normalCount, "normal");
        }
        return out;
    }

    int parseTetIndexFromName(const std::string& name, int fallback)
    {
        const size_t pos = name.find("tet_");
        if (pos == std::string::npos)
        {
            return fallback;
        }
        size_t begin = pos + 4;
        size_t end = begin;
        while (end < name.size() && std::isdigit(static_cast<unsigned char>(name[end])))
        {
            ++end;
        }
        if (end == begin)
        {
            return fallback;
        }
        return std::stoi(name.substr(begin, end - begin));
    }

    struct LocalVertexKey
    {
        int position = -1;
        int texcoord = -1;
        int normal = -1;

        bool operator==(const LocalVertexKey& other) const
        {
            return position == other.position &&
                   texcoord == other.texcoord &&
                   normal == other.normal;
        }
    };

    struct LocalVertexKeyHash
    {
        size_t operator()(const LocalVertexKey& key) const
        {
            size_t result = static_cast<size_t>(static_cast<uint32_t>(key.position + 1));
            result ^= static_cast<size_t>(static_cast<uint32_t>(key.texcoord + 1)) +
                0x9e3779b9u + (result << 6u) + (result >> 2u);
            result ^= static_cast<size_t>(static_cast<uint32_t>(key.normal + 1)) +
                0x9e3779b9u + (result << 6u) + (result >> 2u);
            return result;
        }
    };

    struct GroupBuilder
    {
        int tetIndex = -1;
        std::string name;
        std::unordered_map<LocalVertexKey, uint32_t, LocalVertexKeyHash> localByObjVertex;
        std::vector<Float3> positions;
        std::vector<Float3> normals;
        std::vector<std::array<float, 2>> texcoords;
        std::vector<Float4> tangents;
        std::vector<Float4> colors;
        std::vector<uint8_t> hasTexcoord;
        std::vector<uint8_t> hasTangent;
        bool hasAnyAuthoredColor = false;
        std::vector<uint32_t> indices;
        std::vector<int32_t> triangleMaterialIndices;
        std::vector<int8_t> triangleTangentFrameStatus;
    };

    uint32_t addLocalVertex(
        GroupBuilder& group,
        const ObjFaceVertex& v,
        const std::vector<Float3>& globalPositions,
        const std::vector<Float3>& globalNormals,
        const std::vector<std::array<float, 2>>& globalTexcoords,
        const std::unordered_map<int, Float4>& globalTangents,
        const std::vector<Float4>& globalColors,
        const std::vector<uint8_t>& globalColorAuthored)
    {
        const LocalVertexKey key{ v.position, v.texcoord, v.normal };
        const auto found = group.localByObjVertex.find(key);
        if (found != group.localByObjVertex.end())
        {
            return found->second;
        }

        const uint32_t local = static_cast<uint32_t>(group.positions.size());
        group.localByObjVertex.emplace(key, local);
        group.positions.push_back(globalPositions[static_cast<size_t>(v.position)]);

        if (v.normal >= 0 && static_cast<size_t>(v.normal) < globalNormals.size())
        {
            group.normals.push_back(normalizeOr(globalNormals[static_cast<size_t>(v.normal)], { 0, 1, 0 }));
        }
        else
        {
            group.normals.push_back({ 0, 0, 0 });
        }

        if (v.texcoord >= 0 && static_cast<size_t>(v.texcoord) < globalTexcoords.size())
        {
            group.texcoords.push_back(globalTexcoords[static_cast<size_t>(v.texcoord)]);
            group.hasTexcoord.push_back(1u);
        }
        else
        {
            group.texcoords.push_back({ { 0.0f, 0.0f } });
            group.hasTexcoord.push_back(0u);
        }

        const auto tangent = globalTangents.find(v.position);
        if (tangent != globalTangents.end())
        {
            group.tangents.push_back(tangent->second);
            group.hasTangent.push_back(1u);
        }
        else
        {
            group.tangents.push_back({ 1.0f, 0.0f, 0.0f, 1.0f });
            group.hasTangent.push_back(0u);
        }

        if (static_cast<size_t>(v.position) < globalColors.size())
        {
            group.colors.push_back(globalColors[static_cast<size_t>(v.position)]);
            if (static_cast<size_t>(v.position) < globalColorAuthored.size() &&
                globalColorAuthored[static_cast<size_t>(v.position)] != 0u)
            {
                group.hasAnyAuthoredColor = true;
            }
        }
        else
        {
            group.colors.push_back(colorFromIndex(local));
        }
        return local;
    }

    void computeMissingNormals(GroupBuilder& group)
    {
        bool anyMissing = group.normals.size() != group.positions.size();
        if (!anyMissing)
        {
            for (const Float3& n : group.normals)
            {
                if (length(n) <= 1.0e-12f)
                {
                    anyMissing = true;
                    break;
                }
            }
        }
        if (!anyMissing)
        {
            for (Float3& n : group.normals)
            {
                n = normalizeOr(n, { 0, 1, 0 });
            }
            return;
        }

        std::vector<Float3> accumulated(group.positions.size(), { 0, 0, 0 });
        for (size_t i = 0; i + 2 < group.indices.size(); i += 3)
        {
            const uint32_t ia = group.indices[i + 0];
            const uint32_t ib = group.indices[i + 1];
            const uint32_t ic = group.indices[i + 2];
            if (ia >= group.positions.size() || ib >= group.positions.size() || ic >= group.positions.size())
            {
                continue;
            }
            const Float3 e0 = group.positions[ib] - group.positions[ia];
            const Float3 e1 = group.positions[ic] - group.positions[ia];
            const Float3 faceNormal = cross(e0, e1);
            accumulated[ia] = accumulated[ia] + faceNormal;
            accumulated[ib] = accumulated[ib] + faceNormal;
            accumulated[ic] = accumulated[ic] + faceNormal;
        }

        group.normals.resize(group.positions.size());
        for (size_t i = 0; i < group.positions.size(); ++i)
        {
            const Float3 authored = group.normals[i];
            group.normals[i] = length(authored) > 1.0e-12f
                ? normalizeOr(authored, { 0, 1, 0 })
                : normalizeOr(accumulated[i], { 0, 1, 0 });
        }
    }

    void flushGroup(std::vector<MiniMesh>& out, GroupBuilder& group)
    {
        if (group.indices.empty())
        {
            group.localByObjVertex.clear();
            group.positions.clear();
            group.normals.clear();
            group.texcoords.clear();
            group.tangents.clear();
            group.colors.clear();
            group.hasTexcoord.clear();
            group.hasTangent.clear();
            group.triangleMaterialIndices.clear();
            group.triangleTangentFrameStatus.clear();
            return;
        }

        computeMissingNormals(group);

        MiniMesh mesh;
        mesh.tetIndex = group.tetIndex >= 0 ? group.tetIndex : static_cast<int>(out.size());
        mesh.name = widenAscii(group.name.empty() ? ("tet_" + std::to_string(mesh.tetIndex)) : group.name);
        mesh.positions = std::move(group.positions);
        mesh.normals = std::move(group.normals);
        mesh.texcoords = std::move(group.texcoords);
        mesh.tangents = std::move(group.tangents);
        mesh.vertexColors = std::move(group.colors);
        mesh.hasTexcoord = std::move(group.hasTexcoord);
        mesh.hasTangent = std::move(group.hasTangent);
        mesh.indices = std::move(group.indices);
        mesh.triangleMaterialIndices = std::move(group.triangleMaterialIndices);
        mesh.triangleTangentFrameStatus = std::move(group.triangleTangentFrameStatus);

        Float4 color = colorFromIndex(static_cast<uint32_t>(mesh.tetIndex));
        if (group.hasAnyAuthoredColor && !mesh.vertexColors.empty())
        {
            color = { 0, 0, 0, 1 };
            for (const Float4& c : mesh.vertexColors)
            {
                color.x += c.x;
                color.y += c.y;
                color.z += c.z;
            }
            const float inv = 1.0f / static_cast<float>(mesh.vertexColors.size());
            color.x *= inv;
            color.y *= inv;
            color.z *= inv;
        }
        mesh.color = color;

        out.push_back(std::move(mesh));
        group = GroupBuilder{};
    }

    bool looksLikeTetGroup(const std::string& name)
    {
        return name.find("tet_") != std::string::npos;
    }
}

std::vector<MiniMesh> loadCombinedMiniMeshObj(
    const std::wstring& path,
    const std::function<void()>& heartbeat)
{
    std::ifstream in = openTextFile(path);

    std::vector<Float3> globalPositions;
    std::vector<Float3> globalNormals;
    std::vector<std::array<float, 2>> globalTexcoords;
    std::unordered_map<int, Float4> globalTangents;
    std::vector<Float4> globalColors;
    std::vector<uint8_t> globalColorAuthored;
    std::vector<MiniMesh> meshes;
    GroupBuilder current;
    current.name = "tet_000000";
    current.tetIndex = 0;
    int32_t pendingMaterialIndex = -1;
    int8_t pendingTangentFrameStatus = -2;

    std::string line;
    size_t lineCount = 0;
    while (std::getline(in, line))
    {
        ++lineCount;
        if (heartbeat && (lineCount % 8192u) == 0u)
        {
            heartbeat();
        }
        if (line.empty() || line[0] == '#')
        {
            continue;
        }

        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "v")
        {
            Float3 p;
            ss >> p.x >> p.y >> p.z;
            globalPositions.push_back(p);
            Float4 c{ 1.0f, 1.0f, 1.0f, 1.0f };
            uint8_t authoredColor = 0u;
            if (ss >> c.x >> c.y >> c.z)
            {
                c.w = 1.0f;
                authoredColor = 1u;
            }
            globalColors.push_back(c);
            globalColorAuthored.push_back(authoredColor);
        }
        else if (tag == "vn")
        {
            Float3 n;
            ss >> n.x >> n.y >> n.z;
            if (!ss || !std::isfinite(n.x) || !std::isfinite(n.y) || !std::isfinite(n.z))
                throw std::runtime_error("Invalid or non-finite vn record in combined mini-mesh OBJ.");
            globalNormals.push_back(normalizeOr(n, { 0, 1, 0 }));
        }
        else if (tag == "vt")
        {
            std::array<float, 2> uv{};
            ss >> uv[0] >> uv[1];
            if (!ss)
                throw std::runtime_error("Invalid vt record in combined mini-mesh OBJ.");
            globalTexcoords.push_back(uv);
        }
        else if (tag == "vc")
        {
            int oneBasedVertex = 0;
            Float4 color;
            ss >> oneBasedVertex >> color.x >> color.y >> color.z;
            if (!ss || oneBasedVertex <= 0 ||
                static_cast<size_t>(oneBasedVertex) > globalColors.size())
            {
                throw std::runtime_error("Invalid vc record in combined mini-mesh OBJ.");
            }
            color.w = 1.0f;
            globalColors[static_cast<size_t>(oneBasedVertex - 1)] = color;
            globalColorAuthored[static_cast<size_t>(oneBasedVertex - 1)] = 1u;
        }
        else if (tag == "tg")
        {
            int oneBasedVertex = 0;
            Float4 tangent;
            ss >> oneBasedVertex >> tangent.x >> tangent.y >> tangent.z >> tangent.w;
            if (!ss || oneBasedVertex <= 0 ||
                static_cast<size_t>(oneBasedVertex) > globalPositions.size())
            {
                throw std::runtime_error("Invalid tg record in combined mini-mesh OBJ.");
            }
            globalTangents[oneBasedVertex - 1] = tangent;
        }
        else if (tag == "fm")
        {
            // Per-face WorldMotion provenance. Only the material index is
            // needed here; all other source indices are consumed and retained
            // by builder-side diagnostics.
            int ignoredFaceOrdinal = 0;
            int ignoredSourceTriangle = -1;
            int materialIndex = -1;
            int ignoredNode = -1;
            int ignoredMesh = -1;
            int ignoredPrimitive = -1;
            int ignoredPrimitiveTriangle = -1;
            ss >> ignoredFaceOrdinal >> ignoredSourceTriangle >> materialIndex
               >> ignoredNode >> ignoredMesh >> ignoredPrimitive >> ignoredPrimitiveTriangle;
            pendingMaterialIndex = ss ? materialIndex : -1;
        }
        else if (tag == "tf")
        {
            int ignoredFaceOrdinal = 0;
            int status = 0;
            ss >> ignoredFaceOrdinal >> status;
            if (!ss || (status != -1 && status != 0 && status != 1))
                throw std::runtime_error("Invalid tf tangent-frame status in combined mini-mesh OBJ.");
            pendingTangentFrameStatus = static_cast<int8_t>(status);
        }
        else if (tag == "o" || tag == "g")
        {
            std::string name;
            ss >> name;
            if (!name.empty() && looksLikeTetGroup(name))
            {
                flushGroup(meshes, current);
                current.name = name;
                current.tetIndex = parseTetIndexFromName(name, static_cast<int>(meshes.size()));
                pendingMaterialIndex = -1;
                pendingTangentFrameStatus = -2;
            }
        }
        else if (tag == "f")
        {
            std::vector<ObjFaceVertex> face;
            std::string tok;
            while (ss >> tok)
            {
                face.push_back(parseFaceVertex(
                    tok,
                    static_cast<int>(globalPositions.size()),
                    static_cast<int>(globalTexcoords.size()),
                    static_cast<int>(globalNormals.size())));
            }
            if (face.size() < 3)
            {
                continue;
            }
            const uint32_t first = addLocalVertex(
                current, face[0], globalPositions, globalNormals,
                globalTexcoords, globalTangents, globalColors, globalColorAuthored);
            for (size_t i = 1; i + 1 < face.size(); ++i)
            {
                const uint32_t a = first;
                const uint32_t b = addLocalVertex(
                    current, face[i], globalPositions, globalNormals,
                    globalTexcoords, globalTangents, globalColors, globalColorAuthored);
                const uint32_t c = addLocalVertex(
                    current, face[i + 1], globalPositions, globalNormals,
                    globalTexcoords, globalTangents, globalColors, globalColorAuthored);
                current.indices.push_back(a);
                current.indices.push_back(b);
                current.indices.push_back(c);
                current.triangleMaterialIndices.push_back(pendingMaterialIndex);
                current.triangleTangentFrameStatus.push_back(pendingTangentFrameStatus);
            }
            pendingMaterialIndex = -1;
            pendingTangentFrameStatus = -2;
        }
    }
    if (heartbeat) heartbeat();
    flushGroup(meshes, current);

    if (meshes.empty())
    {
        throw std::runtime_error("No mini-mesh groups with triangles were found in combined OBJ: " + narrowPath(path));
    }
    return meshes;
}

TetCage loadTetCageObj(
    const std::wstring& path,
    const std::function<void()>& heartbeat)
{
    std::ifstream in = openTextFile(path);
    TetCage cage;
    cage.sourcePath = path;

    std::string line;
    size_t lineCount = 0;
    while (std::getline(in, line))
    {
        ++lineCount;
        if (heartbeat && (lineCount % 4096u) == 0u)
        {
            heartbeat();
        }
        if (line.empty() || line[0] == '#')
        {
            continue;
        }
        std::istringstream ss(line);
        std::string tag;
        ss >> tag;
        if (tag == "v")
        {
            Float3 p;
            ss >> p.x >> p.y >> p.z;
            cage.vertices.push_back(p);
        }
        else if (tag == "t")
        {
            int a = 0, b = 0, c = 0, d = 0;
            ss >> a >> b >> c >> d;
            if (a <= 0 || b <= 0 || c <= 0 || d <= 0)
            {
                throw std::runtime_error("Tet cage OBJ contains an invalid t record.");
            }
            cage.tetrahedra.push_back(static_cast<uint32_t>(a - 1));
            cage.tetrahedra.push_back(static_cast<uint32_t>(b - 1));
            cage.tetrahedra.push_back(static_cast<uint32_t>(c - 1));
            cage.tetrahedra.push_back(static_cast<uint32_t>(d - 1));
        }
    }
    if (heartbeat) heartbeat();

    if (cage.vertices.empty())
    {
        throw std::runtime_error("Tet cage OBJ contains no vertices: " + narrowPath(path));
    }
    return cage;
}

std::vector<std::wstring> loadCageListFile(const std::wstring& path)
{
    std::ifstream in = openTextFile(path);
    std::vector<std::wstring> result;
    std::string line;
    const std::filesystem::path base = std::filesystem::path(path).parent_path();
    while (std::getline(in, line))
    {
        if (line.empty() || line[0] == '#')
        {
            continue;
        }
        std::filesystem::path p(line);
        if (p.is_relative())
        {
            p = base / p;
        }
        result.push_back(p.wstring());
    }
    return result;
}
}
