// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// ClippedTetExport.cpp
// --------------------
// Converts API-produced clipped tet meshes into OBJ/MTL files. OBJ has no
// standard tetrahedron primitive, so these writers focus on visualization:
// per-tet clipped surfaces and optional material/vertex colors.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   The API returns clipped triangle meshes in memory. This file turns them into
//   OBJ assets for inspection or for downstream tools such as the DXR sample. The
//   per-tet exporter writes many small files; the combined exporter writes one OBJ
//   with object/group/material names per non-empty tet and also embeds per-vertex
//   RGB values for viewers that understand that common OBJ extension.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "../../utilities/OutputDirectories.h"
#include "ClippedTetExport.h"

#include "ObjIo.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace tetcage_app
{
namespace
{
std::string paddedTetObjFileName(std::size_t index, std::size_t width)
{
    std::ostringstream oss;
    oss << "tet_" << std::setw(static_cast<int>(width)) << std::setfill('0') << index << ".obj";
    return oss.str();
}

std::string paddedTetObjectName(std::size_t index, std::size_t width)
{
    std::ostringstream oss;
    oss << "tet_" << std::setw(static_cast<int>(width)) << std::setfill('0') << index;
    return oss.str();
}

RgbColor hsvToRgb(double h, double s, double v)
{
    h = h - std::floor(h);
    s = std::max(0.0, std::min(1.0, s));
    v = std::max(0.0, std::min(1.0, v));

    double c = v * s;
    double hp = h * 6.0;
    double x = c * (1.0 - std::fabs(std::fmod(hp, 2.0) - 1.0));
    double m = v - c;

    double rp = 0.0;
    double gp = 0.0;
    double bp = 0.0;

    if (hp < 1.0)
    {
        rp = c;
        gp = x;
    }
    else if (hp < 2.0)
    {
        rp = x;
        gp = c;
    }
    else if (hp < 3.0)
    {
        gp = c;
        bp = x;
    }
    else if (hp < 4.0)
    {
        gp = x;
        bp = c;
    }
    else if (hp < 5.0)
    {
        rp = x;
        bp = c;
    }
    else
    {
        rp = c;
        bp = x;
    }

    return { rp + m, gp + m, bp + m };
}

RgbColor colorForTetIndex(std::size_t tetIndex)
{
    constexpr double GoldenRatioConjugate = 0.6180339887498948482;
    double hue = std::fmod(static_cast<double>(tetIndex) * GoldenRatioConjugate, 1.0);
    return hsvToRgb(hue, 0.68, 0.95);
}
} // namespace

ClippedTetWriteStats writeClippedTetObjDirectory(
    const std::filesystem::path& directory,
    const std::vector<TetCageAPI::ClippedTetMesh>& clipped,
    const TetCageAPI::TetCageMesh& cage,
    double outwardPlaneOffset)
{
    if (std::filesystem::exists(directory))
    {
        std::filesystem::remove_all(directory);
    }
    std::filesystem::create_directories(directory);

    ClippedTetWriteStats stats;
    stats.directory = directory;
    stats.tetrahedra = cage.tetrahedra.size() / 4u;

    std::size_t width = std::max<std::size_t>(6, std::to_string(std::max<std::size_t>(1, stats.tetrahedra)).size());
    for (const TetCageAPI::ClippedTetMesh& one : clipped)
    {
        std::size_t tetBase = static_cast<std::size_t>(one.tetIndex) * 4u;
        std::vector<std::string> comments;
        comments.push_back("Source mesh triangles clipped to one augmented tetrahedron");
        comments.push_back("tetrahedron_index_zero_based " + std::to_string(one.tetIndex));
        if (tetBase + 3u < cage.tetrahedra.size())
        {
            std::ostringstream oss;
            oss << "cage_tet_vertex_indices_1_based "
                << (cage.tetrahedra[tetBase] + 1) << ' '
                << (cage.tetrahedra[tetBase + 1u] + 1) << ' '
                << (cage.tetrahedra[tetBase + 2u] + 1) << ' '
                << (cage.tetrahedra[tetBase + 3u] + 1);
            comments.push_back(oss.str());
        }
        {
            std::ostringstream oss;
            oss << std::setprecision(17) << "clip_plane_offset_outward " << outwardPlaneOffset;
            comments.push_back(oss.str());
        }
        comments.push_back("offset rule: facePoint += clip_plane_offset_outward * outward_unit_normal");
        comments.push_back("fragments " + std::to_string(one.fragmentCount));
        comments.push_back("output_triangles " + std::to_string(one.mesh.indices.size() / 3u));

        std::filesystem::path path = directory / paddedTetObjFileName(static_cast<std::size_t>(one.tetIndex), width);
        writeTriangleMeshObj(path, one.mesh, comments, nullptr);

        ++stats.files;
        if (!one.mesh.indices.empty())
        {
            ++stats.nonEmptyFiles;
        }
        stats.fragments += one.fragmentCount;
        stats.outputTriangles += one.mesh.indices.size() / 3u;
        stats.outputVertices += one.mesh.positions.size();
    }

    std::filesystem::path manifest = directory / "manifest.txt";
    sample_utilities::io::ensureOutputParentDirectory(manifest);
    std::ofstream out(manifest);
    if (!out)
    {
        throw std::runtime_error("Could not write clipped tet manifest: " + manifest.string());
    }
    out << "# Per-tetrahedron clipped OBJ export manifest\n";
    out << "directory " << directory.string() << "\n";
    out << "clip_plane_offset_outward " << std::setprecision(17) << outwardPlaneOffset << "\n";
    out << "tetrahedra " << stats.tetrahedra << "\n";
    out << "files " << stats.files << "\n";
    out << "non_empty_files " << stats.nonEmptyFiles << "\n";
    out << "fragments " << stats.fragments << "\n";
    out << "output_vertices " << stats.outputVertices << "\n";
    out << "output_triangles " << stats.outputTriangles << "\n";

    return stats;
}

CombinedClippedWriteStats writeCombinedClippedTetObjFile(
    const std::filesystem::path& objPath,
    const std::vector<TetCageAPI::ClippedTetMesh>& clipped,
    const TetCageAPI::TetCageMesh& cage,
    double outwardPlaneOffset)
{
    std::filesystem::path mtlPath = objPath;
    mtlPath.replace_extension(".mtl");

    sample_utilities::io::ensureOutputParentDirectory(objPath);

    std::ofstream obj(objPath);
    if (!obj)
    {
        throw std::runtime_error("Could not write combined clipped tet OBJ file: " + objPath.string());
    }

    sample_utilities::io::ensureOutputParentDirectory(mtlPath);

    std::ofstream mtl(mtlPath);
    if (!mtl)
    {
        throw std::runtime_error("Could not write combined clipped tet MTL file: " + mtlPath.string());
    }

    CombinedClippedWriteStats stats;
    stats.objPath = objPath;
    stats.mtlPath = mtlPath;
    stats.tetrahedra = cage.tetrahedra.size() / 4u;

    std::size_t width = std::max<std::size_t>(6, std::to_string(std::max<std::size_t>(1, stats.tetrahedra)).size());

    obj << "# Source mesh triangles clipped to all augmented tetrahedra\n";
    obj << "# One OBJ object/group is written per non-empty clipped tetrahedron.\n";
    obj << "# Every object uses a distinct material color. Vertex RGB values are also written.\n";
    obj << "# clip_plane_offset_outward " << std::setprecision(17) << outwardPlaneOffset << "\n";
    obj << "# offset rule: facePoint += clip_plane_offset_outward * outward_unit_normal\n";
    obj << "# tetrahedra " << stats.tetrahedra << "\n";
    obj << "mtllib " << mtlPath.filename().string() << "\n";
    obj << std::setprecision(9);

    mtl << "# Materials for combined per-tetrahedron clipped OBJ export\n";
    mtl << "# Kd is generated from the zero-based tetrahedron index.\n";
    mtl << std::setprecision(9);

    std::size_t nextVertexIndex = 1;
    std::size_t nextNormalIndex = 1;
    for (const TetCageAPI::ClippedTetMesh& one : clipped)
    {
        if (one.mesh.indices.empty())
        {
            continue;
        }

        std::string objectName = paddedTetObjectName(static_cast<std::size_t>(one.tetIndex), width);
        std::string materialName = objectName + "_mat";
        RgbColor color = colorForTetIndex(static_cast<std::size_t>(one.tetIndex));
        int normalAttr = findNormalAttribute(one.mesh);

        mtl << "\nnewmtl " << materialName << "\n";
        mtl << "Ka " << (0.12 * color.r) << ' ' << (0.12 * color.g) << ' ' << (0.12 * color.b) << "\n";
        mtl << "Kd " << color.r << ' ' << color.g << ' ' << color.b << "\n";
        mtl << "Ks 0 0 0\n";
        mtl << "d 1\n";
        mtl << "illum 1\n";

        obj << "\n";
        obj << "o " << objectName << "\n";
        obj << "g " << objectName << "\n";
        obj << "usemtl " << materialName << "\n";
        obj << "# tetrahedron_index_zero_based " << one.tetIndex << "\n";
        std::size_t tetBase = static_cast<std::size_t>(one.tetIndex) * 4u;
        if (tetBase + 3u < cage.tetrahedra.size())
        {
            obj << "# cage_tet_vertex_indices_1_based "
                << (cage.tetrahedra[tetBase] + 1) << ' '
                << (cage.tetrahedra[tetBase + 1u] + 1) << ' '
                << (cage.tetrahedra[tetBase + 2u] + 1) << ' '
                << (cage.tetrahedra[tetBase + 3u] + 1) << "\n";
        }
        obj << "# fragments " << one.fragmentCount << "\n";
        obj << "# output_triangles " << (one.mesh.indices.size() / 3u) << "\n";
        obj << "# color_rgb " << color.r << ' ' << color.g << ' ' << color.b << "\n";

        const std::size_t baseVertex = nextVertexIndex;
        const std::size_t baseNormal = nextNormalIndex;
        for (const TetCageAPI::vec3f& p : one.mesh.positions)
        {
            obj << "v " << p.x << ' ' << p.y << ' ' << p.z << ' '
                << color.r << ' ' << color.g << ' ' << color.b << "\n";
            ++nextVertexIndex;
            ++stats.outputVertices;
        }

        if (normalAttr >= 0)
        {
            const TetCageAPI::VertexAttribute& attr = one.mesh.attributes[static_cast<std::size_t>(normalAttr)];
            for (std::size_t i = 0; i < one.mesh.positions.size(); ++i)
            {
                std::size_t base = i * static_cast<std::size_t>(attr.components);
                obj << "vn " << attr.values[base + 0u] << ' '
                    << attr.values[base + 1u] << ' '
                    << attr.values[base + 2u] << "\n";
                ++nextNormalIndex;
            }
        }

        for (std::size_t i = 0; i + 2u < one.mesh.indices.size(); i += 3u)
        {
            int ia = one.mesh.indices[i];
            int ib = one.mesh.indices[i + 1u];
            int ic = one.mesh.indices[i + 2u];
            std::size_t va = baseVertex + static_cast<std::size_t>(ia);
            std::size_t vb = baseVertex + static_cast<std::size_t>(ib);
            std::size_t vc = baseVertex + static_cast<std::size_t>(ic);
            if (normalAttr >= 0)
            {
                std::size_t na = baseNormal + static_cast<std::size_t>(ia);
                std::size_t nb = baseNormal + static_cast<std::size_t>(ib);
                std::size_t nc = baseNormal + static_cast<std::size_t>(ic);
                obj << "f " << va << "//" << na << ' '
                    << vb << "//" << nb << ' '
                    << vc << "//" << nc << "\n";
            }
            else
            {
                obj << "f " << va << ' ' << vb << ' ' << vc << "\n";
            }
        }

        ++stats.coloredMeshes;
        stats.fragments += one.fragmentCount;
        stats.outputTriangles += one.mesh.indices.size() / 3u;
    }

    return stats;
}

} // namespace tetcage_app
