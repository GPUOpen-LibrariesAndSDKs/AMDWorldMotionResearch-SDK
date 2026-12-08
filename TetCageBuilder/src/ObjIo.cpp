// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// ObjIo.cpp
// ---------
// Minimal, dependency-free OBJ loader/writer used by the sample program. It maps
// Wavefront positions, optional vertex RGB, and normals into the generic
// TetCageAPI::TriangleMesh data model used by the header-only API.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   OBJ is used here as an interchange format rather than as part of the core
//   algorithm. The loader triangulates polygon faces by fan, maps vertex colors
//   from extended `v x y z r g b` records, and averages face-referenced `vn`
//   normals onto position indices so the header API receives one attribute value
//   per position. The writer preserves tet connectivity with custom `t i j k l`
//   records because Wavefront OBJ has no standard tetrahedron primitive.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "../../utilities/OutputDirectories.h"
#include "ObjIo.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace tetcage_app
{
namespace
{
struct FaceToken
{
    int vertex = -1;
    int normal = -1;
};

std::string lowerString(std::string s)
{
    for (char& c : s)
    {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

bool parseObjIndex(const std::string& text, int currentCount, int& out, std::string& error, const char* kind)
{
    if (text.empty())
    {
        error = std::string("Empty OBJ ") + kind + " index.";
        return false;
    }

    try
    {
        std::size_t pos = 0;
        int raw = std::stoi(text, &pos);
        if (pos != text.size())
        {
            error = std::string("Invalid OBJ ") + kind + " index: " + text;
            return false;
        }
        if (raw == 0)
        {
            error = std::string("OBJ ") + kind + " index 0 is invalid.";
            return false;
        }

        int idx = raw > 0 ? raw - 1 : currentCount + raw;
        if (idx < 0 || idx >= currentCount)
        {
            std::ostringstream oss;
            oss << "OBJ " << kind << " index out of range: " << text
                << " with " << currentCount << " records currently loaded.";
            error = oss.str();
            return false;
        }

        out = idx;
        return true;
    }
    catch (const std::exception&)
    {
        error = std::string("Invalid OBJ ") + kind + " index: " + text;
        return false;
    }
}

bool parseObjFaceToken(
    const std::string& token,
    int currentVertexCount,
    int currentNormalCount,
    FaceToken& out,
    std::string& error)
{
    out = FaceToken{};

    std::array<std::string, 3> parts{};
    std::size_t start = 0;
    int part = 0;
    while (true)
    {
        if (part >= 3)
        {
            error = "OBJ face token has too many slash-separated fields: " + token;
            return false;
        }

        std::size_t slash = token.find('/', start);
        if (slash == std::string::npos)
        {
            parts[static_cast<std::size_t>(part)] = token.substr(start);
            break;
        }

        parts[static_cast<std::size_t>(part)] = token.substr(start, slash - start);
        start = slash + 1u;
        ++part;
    }

    if (!parseObjIndex(parts[0], currentVertexCount, out.vertex, error, "vertex"))
    {
        error += " Token: " + token;
        return false;
    }

    if (!parts[2].empty())
    {
        if (!parseObjIndex(parts[2], currentNormalCount, out.normal, error, "normal"))
        {
            error += " Token: " + token;
            return false;
        }
    }

    return true;
}

void addNormalToVertex(
    std::vector<TetCageAPI::vec3f>& sums,
    std::vector<int>& counts,
    int vertexIndex,
    const TetCageAPI::vec3f& n)
{
    TetCageAPI::vec3f& s = sums[static_cast<std::size_t>(vertexIndex)];
    s.x += n.x;
    s.y += n.y;
    s.z += n.z;
    ++counts[static_cast<std::size_t>(vertexIndex)];
}

int findAttribute(const TetCageAPI::TriangleMesh& mesh, const std::vector<std::string>& names, int minComponents)
{
    for (std::size_t i = 0; i < mesh.attributes.size(); ++i)
    {
        const TetCageAPI::VertexAttribute& attr = mesh.attributes[i];
        if (attr.components < minComponents)
        {
            continue;
        }

        std::string lname = lowerString(attr.name);
        for (const std::string& n : names)
        {
            if (lname == n)
            {
                return static_cast<int>(i);
            }
        }
    }
    return -1;
}

void validateTetObjIndexStream(
    const std::vector<int>& indices,
    std::size_t recordWidth,
    std::size_t vertexCount,
    const char* recordName,
    const std::filesystem::path& path)
{
    if (recordWidth == 0u || (indices.size() % recordWidth) != 0u)
    {
        throw std::runtime_error(
            std::string("Tet cage OBJ ") + recordName +
            " index count is not divisible by its record width while writing " +
            path.string());
    }
    for (int index : indices)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= vertexCount)
        {
            throw std::runtime_error(
                std::string("Tet cage OBJ ") + recordName +
                " references a vertex outside the output array while writing " +
                path.string());
        }
    }
}

bool tetContainsVertex(
    const std::vector<int>& tetrahedra,
    std::size_t tetIndex,
    int vertex)
{
    const std::size_t begin = tetIndex * 4u;
    return std::find(
        tetrahedra.begin() + static_cast<std::ptrdiff_t>(begin),
        tetrahedra.begin() + static_cast<std::ptrdiff_t>(begin + 4u),
        vertex) != tetrahedra.begin() + static_cast<std::ptrdiff_t>(begin + 4u);
}

void validateDeformationRegionObjMetadata(
    const TetCageAPI::CageBuildResult& metadata,
    std::size_t vertexCount,
    const std::vector<int>& tetrahedra,
    const std::filesystem::path& path)
{
    const std::size_t tetCount = tetrahedra.size() / 4u;
    if (metadata.cage.vertices.size() != vertexCount ||
        metadata.cage.tetrahedra != tetrahedra ||
        metadata.tetDeformationRegion.size() != tetCount ||
        metadata.vertexDeformationRegion.size() != vertexCount ||
        metadata.vertexDeformationSplitRoot.size() != vertexCount)
    {
        throw std::runtime_error(
            "Deformation-region OBJ metadata does not match the final cage topology while writing " +
            path.string());
    }
    if (metadata.deformationRegionCutFaces.size() !=
        metadata.deformationRegionSeparationStats.cutInterfaceCount)
    {
        throw std::runtime_error(
            "Deformation-region OBJ cut-face count disagrees with the separation statistics while writing " +
            path.string());
    }
    for (int root : metadata.vertexDeformationSplitRoot)
    {
        if (root < 0)
        {
            throw std::runtime_error(
                "Deformation-region OBJ metadata contains a negative split-root ID while writing " +
                path.string());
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
                "Deformation-region cut-face metadata contains an invalid tet pair while writing " +
                path.string());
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
                    "Deformation-region cut-face metadata contains invalid split-root IDs while writing " +
                    path.string());
            }
            if (sideA < 0 || sideB < 0 ||
                static_cast<std::size_t>(sideA) >= vertexCount ||
                static_cast<std::size_t>(sideB) >= vertexCount ||
                !tetContainsVertex(tetrahedra, static_cast<std::size_t>(cut.tetA), sideA) ||
                !tetContainsVertex(tetrahedra, static_cast<std::size_t>(cut.tetB), sideB))
            {
                throw std::runtime_error(
                    "Deformation-region cut-face metadata contains a side vertex outside its owning tet while writing " +
                    path.string());
            }
            if (metadata.vertexDeformationSplitRoot[static_cast<std::size_t>(sideA)] != root ||
                metadata.vertexDeformationSplitRoot[static_cast<std::size_t>(sideB)] != root)
            {
                throw std::runtime_error(
                    "Deformation-region cut-face side vertices disagree with split-root lineage while writing " +
                    path.string());
            }
            hasCopiedSideVertex = hasCopiedSideVertex || sideA != sideB;
            for (std::size_t previous = 0; previous < corner; ++previous)
            {
                if (sideA == cut.tetAVertices[previous] ||
                    sideB == cut.tetBVertices[previous])
                {
                    throw std::runtime_error(
                        "Deformation-region cut-face metadata contains a degenerate side face while writing " +
                        path.string());
                }
            }
        }
        if (!hasCopiedSideVertex)
        {
            throw std::runtime_error(
                "Deformation-region cut-face metadata describes an interface with no copied vertex while writing " +
                path.string());
        }
    }
}
} // namespace

bool loadObj(const std::filesystem::path& path, TetCageAPI::TriangleMesh& mesh, std::string& error)
{
    std::ifstream in(path);
    if (!in)
    {
        error = "Could not open OBJ file: " + path.string();
        return false;
    }

    mesh = TetCageAPI::TriangleMesh{};
    std::vector<TetCageAPI::vec3f> objNormals;
    std::vector<TetCageAPI::vec3f> normalSums;
    std::vector<int> normalCounts;
    std::vector<TetCageAPI::vec3f> vertexColors;
    bool sawAnyVertexColor = false;
    bool sawAnyFaceNormal = false;

    std::string line;
    int lineNumber = 0;
    while (std::getline(in, line))
    {
        ++lineNumber;
        std::istringstream iss(line);
        std::string tag;
        if (!(iss >> tag))
        {
            continue;
        }
        if (!tag.empty() && tag[0] == '#')
        {
            continue;
        }

        if (tag == "v")
        {
            std::vector<double> values;
            double value = 0.0;
            while (iss >> value)
            {
                values.push_back(value);
            }
            if (values.size() < 3u)
            {
                std::ostringstream oss;
                oss << path.string() << ':' << lineNumber << ": vertex record needs at least x y z.";
                error = oss.str();
                return false;
            }

            mesh.positions.emplace_back(
                static_cast<float>(values[0]),
                static_cast<float>(values[1]),
                static_cast<float>(values[2]));
            normalSums.emplace_back();
            normalCounts.push_back(0);

            if (values.size() >= 6u)
            {
                vertexColors.emplace_back(
                    static_cast<float>(values[3]),
                    static_cast<float>(values[4]),
                    static_cast<float>(values[5]));
                sawAnyVertexColor = true;
            }
            else
            {
                vertexColors.emplace_back(1.0f, 1.0f, 1.0f);
            }
        }
        else if (tag == "vn")
        {
            double x = 0.0;
            double y = 0.0;
            double z = 0.0;
            if (!(iss >> x >> y >> z))
            {
                std::ostringstream oss;
                oss << path.string() << ':' << lineNumber << ": normal record needs x y z.";
                error = oss.str();
                return false;
            }
            objNormals.emplace_back(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
        }
        else if (tag == "f")
        {
            std::vector<FaceToken> face;
            std::string token;
            while (iss >> token)
            {
                FaceToken ft;
                if (!parseObjFaceToken(
                    token,
                    static_cast<int>(mesh.positions.size()),
                    static_cast<int>(objNormals.size()),
                    ft,
                    error))
                {
                    std::ostringstream oss;
                    oss << path.string() << ':' << lineNumber << ": " << error;
                    error = oss.str();
                    return false;
                }
                face.push_back(ft);
            }

            if (face.size() < 3u)
            {
                std::ostringstream oss;
                oss << path.string() << ':' << lineNumber << ": face has fewer than three vertices.";
                error = oss.str();
                return false;
            }

            auto addTriangle = [&](const FaceToken& a, const FaceToken& b, const FaceToken& c)
            {
                mesh.indices.push_back(a.vertex);
                mesh.indices.push_back(b.vertex);
                mesh.indices.push_back(c.vertex);

                if (a.normal >= 0)
                {
                    addNormalToVertex(normalSums, normalCounts, a.vertex, objNormals[static_cast<std::size_t>(a.normal)]);
                    sawAnyFaceNormal = true;
                }
                if (b.normal >= 0)
                {
                    addNormalToVertex(normalSums, normalCounts, b.vertex, objNormals[static_cast<std::size_t>(b.normal)]);
                    sawAnyFaceNormal = true;
                }
                if (c.normal >= 0)
                {
                    addNormalToVertex(normalSums, normalCounts, c.vertex, objNormals[static_cast<std::size_t>(c.normal)]);
                    sawAnyFaceNormal = true;
                }
            };

            for (std::size_t i = 1; i + 1u < face.size(); ++i)
            {
                addTriangle(face[0], face[i], face[i + 1u]);
            }
        }
    }

    if (mesh.positions.empty())
    {
        error = "OBJ has no vertex positions: " + path.string();
        return false;
    }
    if (mesh.indices.empty())
    {
        error = "OBJ has no faces: " + path.string();
        return false;
    }

    if (sawAnyFaceNormal)
    {
        TetCageAPI::VertexAttribute normalAttr;
        normalAttr.name = "normal";
        normalAttr.components = 3;
        normalAttr.postClip = TetCageAPI::AttributePostProcess::NormalizeVec3;
        normalAttr.values.resize(mesh.positions.size() * 3u, 0.0f);

        for (std::size_t i = 0; i < mesh.positions.size(); ++i)
        {
            TetCageAPI::vec3f n = normalSums[i];
            double len = std::sqrt(static_cast<double>(n.x) * n.x + static_cast<double>(n.y) * n.y + static_cast<double>(n.z) * n.z);
            if (std::isfinite(len) && len > 1e-30)
            {
                n.x = static_cast<float>(static_cast<double>(n.x) / len);
                n.y = static_cast<float>(static_cast<double>(n.y) / len);
                n.z = static_cast<float>(static_cast<double>(n.z) / len);
            }
            else
            {
                n = TetCageAPI::vec3f(0.0f, 0.0f, 0.0f);
            }

            normalAttr.values[i * 3u + 0u] = n.x;
            normalAttr.values[i * 3u + 1u] = n.y;
            normalAttr.values[i * 3u + 2u] = n.z;
        }
        mesh.attributes.push_back(std::move(normalAttr));
    }

    if (sawAnyVertexColor)
    {
        TetCageAPI::VertexAttribute colorAttr;
        colorAttr.name = "color";
        colorAttr.components = 3;
        colorAttr.postClip = TetCageAPI::AttributePostProcess::None;
        colorAttr.values.resize(mesh.positions.size() * 3u, 1.0f);
        for (std::size_t i = 0; i < mesh.positions.size(); ++i)
        {
            const TetCageAPI::vec3f& c = vertexColors[i];
            colorAttr.values[i * 3u + 0u] = c.x;
            colorAttr.values[i * 3u + 1u] = c.y;
            colorAttr.values[i * 3u + 2u] = c.z;
        }
        mesh.attributes.push_back(std::move(colorAttr));
    }

    try
    {
        TetCageAPI::validateTriangleMesh(mesh);
    }
    catch (const std::exception& ex)
    {
        error = std::string("Invalid mesh loaded from ") + path.string() + ": " + ex.what();
        return false;
    }

    return true;
}

TetCageAPI::TriangleMesh loadObjOrThrow(const std::filesystem::path& path)
{
    TetCageAPI::TriangleMesh mesh;
    std::string error;
    if (!loadObj(path, mesh, error))
    {
        throw std::runtime_error(error);
    }
    return mesh;
}

int findNormalAttribute(const TetCageAPI::TriangleMesh& mesh)
{
    for (std::size_t i = 0; i < mesh.attributes.size(); ++i)
    {
        const TetCageAPI::VertexAttribute& attr = mesh.attributes[i];
        std::string lname = lowerString(attr.name);
        if (attr.components == 3 &&
            (attr.postClip == TetCageAPI::AttributePostProcess::NormalizeVec3 || lname == "normal" || lname == "normals" || lname == "n"))
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}

int findColorAttribute(const TetCageAPI::TriangleMesh& mesh)
{
    return findAttribute(mesh, { "color", "colors", "rgb", "rgba", "vertex_color", "vertexcolor" }, 3);
}

void writeTetObj(
    const std::filesystem::path& path,
    const std::vector<TetCageAPI::vec3f>& vertices,
    const std::vector<int>& tetrahedra,
    const std::vector<int>& faceTriangles,
    const std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>* perTetErrorStats,
    const std::string& perTetErrorLabel,
    const TetCageAPI::CageBuildResult* deformationRegionMetadata)
{
    validateTetObjIndexStream(
        tetrahedra, 4u, vertices.size(), "tetrahedron", path);
    validateTetObjIndexStream(
        faceTriangles, 3u, vertices.size(), "face", path);
    const std::size_t tetCount = tetrahedra.size() / 4u;
    if (perTetErrorStats && perTetErrorStats->size() != tetCount)
    {
        throw std::runtime_error(
            "Per-tet error statistics count does not match tetrahedron count while writing " +
            path.string());
    }
    if (deformationRegionMetadata &&
        deformationRegionMetadata->deformationRegionSeparationStats.enabled)
    {
        validateDeformationRegionObjMetadata(
            *deformationRegionMetadata, vertices.size(), tetrahedra, path);
    }

    sample_utilities::io::ensureOutputParentDirectory(path);

    std::ofstream out(path);
    if (!out)
    {
        throw std::runtime_error("Could not write OBJ file: " + path.string());
    }

    out << "# Tetrahedral cage OBJ generated by TetCageBuilder\n";
    out << "# Standard OBJ has no native tetrahedron primitive.\n";
    out << "# This file writes v records, triangular f records for visualization,\n";
    out << "# and custom t a b c d records for tetrahedral connectivity.\n";
    out << "# OBJ indices below are 1-based.\n";
    out << "# vertices " << vertices.size() << "\n";
    out << "# tetrahedra " << (tetrahedra.size() / 4u) << "\n";
    if (perTetErrorStats)
    {
        out << "# per-tet reconstruction errors are stored as custom OBJ records below.\n";
        out << "# te tet_index_1_based sample_count min_distance avg_distance max_distance rms_distance mean_squared_distance\n";
        if (!perTetErrorLabel.empty())
        {
            out << "# per-tet reconstruction error label: " << perTetErrorLabel << "\n";
        }
    }
    out << std::setprecision(9);

    for (const TetCageAPI::vec3f& p : vertices)
    {
        out << "v " << p.x << ' ' << p.y << ' ' << p.z << '\n';
    }

    out << "# visualization faces\n";
    for (std::size_t i = 0; i + 2u < faceTriangles.size(); i += 3u)
    {
        out << "f " << (faceTriangles[i] + 1) << ' '
            << (faceTriangles[i + 1u] + 1) << ' '
            << (faceTriangles[i + 2u] + 1) << '\n';
    }

    out << "# tetrahedral connectivity\n";
    for (std::size_t i = 0; i + 3u < tetrahedra.size(); i += 4u)
    {
        out << "t " << (tetrahedra[i] + 1) << ' '
            << (tetrahedra[i + 1u] + 1) << ' '
            << (tetrahedra[i + 2u] + 1) << ' '
            << (tetrahedra[i + 3u] + 1) << '\n';
    }

    if (deformationRegionMetadata &&
        deformationRegionMetadata->deformationRegionSeparationStats.enabled)
    {
        const TetCageAPI::CageBuildResult& metadata =
            *deformationRegionMetadata;
        out << "# deformation-region metadata (non-standard OBJ extensions)\n";
        out << "# drt <one-based-tet> <zero-based-region>\n";
        out << "# drv <one-based-vertex> <zero-based-region>\n";
        out << "# vsr <one-based-vertex> <zero-based-opaque-split-root-id>\n";
        out << "# dcf <one-based-tet-a> <one-based-tet-b> <three zero-based split-root ids> <three one-based side-a vertices> <three one-based side-b vertices>\n";
        for (std::size_t tet = 0; tet < tetCount; ++tet)
            out << "drt " << (tet + 1u) << ' '
                << metadata.tetDeformationRegion[tet] << '\n';
        for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex)
        {
            out << "drv " << (vertex + 1u) << ' '
                << metadata.vertexDeformationRegion[vertex] << '\n';
            out << "vsr " << (vertex + 1u) << ' '
                << metadata.vertexDeformationSplitRoot[vertex] << '\n';
        }
        for (const TetCageAPI::DeformationRegionCutFace& cut :
             metadata.deformationRegionCutFaces)
        {
            out << "dcf " << (cut.tetA + 1) << ' ' << (cut.tetB + 1);
            for (int root : cut.splitRootVertices) out << ' ' << root;
            for (int vertex : cut.tetAVertices)
            {
                out << ' ' << (vertex + 1);
            }
            for (int vertex : cut.tetBVertices)
            {
                out << ' ' << (vertex + 1);
            }
            out << '\n';
        }
    }

    if (perTetErrorStats)
    {
        out << "# per-tet reconstruction error records\n";
        out << std::setprecision(17);
        for (std::size_t tetIndex = 0; tetIndex < perTetErrorStats->size(); ++tetIndex)
        {
            const TetCageAPI::EmbeddedSurfaceDistanceStats& s = (*perTetErrorStats)[tetIndex];
            out << "te " << (tetIndex + 1u) << ' '
                << s.sampleCount << ' '
                << s.minDistance << ' '
                << s.averageDistance << ' '
                << s.maxDistance << ' '
                << s.rmsDistance << ' '
                << s.meanSquaredDistance << '\n';
        }
    }
}

void writeTriangleMeshObj(
    const std::filesystem::path& path,
    const TetCageAPI::TriangleMesh& mesh,
    const std::vector<std::string>& comments,
    const RgbColor* overrideColor)
{
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream out(path);
    if (!out)
    {
        throw std::runtime_error("Could not write OBJ file: " + path.string());
    }

    out << "# Triangle mesh OBJ generated by TetCageBuilder\n";
    for (const std::string& c : comments)
    {
        out << "# " << c << '\n';
    }

    const int normalAttr = findNormalAttribute(mesh);
    const int colorAttr = overrideColor ? -1 : findColorAttribute(mesh);

    if (!mesh.attributes.empty())
    {
        out << "# clipped vertex attributes:";
        for (const TetCageAPI::VertexAttribute& attr : mesh.attributes)
        {
            out << ' ' << attr.name << '(' << attr.components;
            if (attr.postClip == TetCageAPI::AttributePostProcess::NormalizeVec3)
            {
                out << ",normalize_vec3";
            }
            out << ')';
        }
        out << '\n';
        out << "# OBJ serialization writes normal attributes as vn and color/rgb attributes as vertex RGB.\n";
    }

    out << std::setprecision(9);
    for (std::size_t i = 0; i < mesh.positions.size(); ++i)
    {
        const TetCageAPI::vec3f& p = mesh.positions[i];
        out << "v " << p.x << ' ' << p.y << ' ' << p.z;
        if (overrideColor)
        {
            out << ' ' << overrideColor->r << ' ' << overrideColor->g << ' ' << overrideColor->b;
        }
        else if (colorAttr >= 0)
        {
            const TetCageAPI::VertexAttribute& attr = mesh.attributes[static_cast<std::size_t>(colorAttr)];
            std::size_t base = i * static_cast<std::size_t>(attr.components);
            out << ' ' << attr.values[base + 0u] << ' ' << attr.values[base + 1u] << ' ' << attr.values[base + 2u];
        }
        out << '\n';
    }

    if (normalAttr >= 0)
    {
        const TetCageAPI::VertexAttribute& attr = mesh.attributes[static_cast<std::size_t>(normalAttr)];
        for (std::size_t i = 0; i < mesh.positions.size(); ++i)
        {
            std::size_t base = i * static_cast<std::size_t>(attr.components);
            out << "vn " << attr.values[base + 0u] << ' '
                << attr.values[base + 1u] << ' '
                << attr.values[base + 2u] << '\n';
        }
    }

    for (std::size_t i = 0; i + 2u < mesh.indices.size(); i += 3u)
    {
        int a = mesh.indices[i] + 1;
        int b = mesh.indices[i + 1u] + 1;
        int c = mesh.indices[i + 2u] + 1;
        if (normalAttr >= 0)
        {
            out << "f " << a << "//" << a << ' '
                << b << "//" << b << ' '
                << c << "//" << c << '\n';
        }
        else
        {
            out << "f " << a << ' ' << b << ' ' << c << '\n';
        }
    }
}

void writeBindingFile(
    const std::filesystem::path& path,
    const std::vector<TetCageAPI::CageBinding>& bindings)
{
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream out(path);
    if (!out)
    {
        throw std::runtime_error("Could not write binding file: " + path.string());
    }
    out << TetCageAPI::makeBindingReport(bindings);
}

} // namespace tetcage_app
