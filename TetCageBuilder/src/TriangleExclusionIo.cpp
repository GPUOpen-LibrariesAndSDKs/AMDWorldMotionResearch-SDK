// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// TriangleExclusionIo.cpp
// -----------------------
// Writes deterministic reports and compact OBJ subsets for triangle exclusion.

#include "pch.h"
#include "../../utilities/OutputDirectories.h"
#include "TriangleExclusionIo.h"

#include "ObjIo.h"

#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace tetcage_app
{
namespace
{

const char* vertexRoleName(TetCageAPI::TriangleExclusionVertexRole role)
{
    switch (role)
    {
    case TetCageAPI::TriangleExclusionVertexRole::Unused: return "unused";
    case TetCageAPI::TriangleExclusionVertexRole::TetOnly: return "tet_only";
    case TetCageAPI::TriangleExclusionVertexRole::UserOnly: return "user_only";
    case TetCageAPI::TriangleExclusionVertexRole::SharedBoundary: return "shared_boundary";
    }
    return "unknown";
}

TetCageAPI::TriangleMesh makeCompactOwnershipSubset(
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::TriangleExclusionResult& result,
    bool selectExcluded)
{
    const std::size_t triangleCount = sourceMesh.indices.size() / 3u;
    if (result.sourceTriangleExcluded.size() != triangleCount)
    {
        throw std::runtime_error(
            "Triangle exclusion result does not match the source triangle count while exporting an OBJ subset.");
    }

    std::vector<unsigned char> used(sourceMesh.positions.size(), 0u);
    std::size_t selectedTriangleCount = 0u;
    for (std::size_t triangle = 0u; triangle < triangleCount; ++triangle)
    {
        const bool excluded = result.sourceTriangleExcluded[triangle] != 0u;
        if (excluded != selectExcluded)
        {
            continue;
        }
        ++selectedTriangleCount;
        for (std::size_t corner = 0u; corner < 3u; ++corner)
        {
            const int index = sourceMesh.indices[triangle * 3u + corner];
            if (index < 0 || static_cast<std::size_t>(index) >= sourceMesh.positions.size())
            {
                throw std::runtime_error("Source mesh index is out of range while exporting an ownership subset.");
            }
            used[static_cast<std::size_t>(index)] = 1u;
        }
    }

    TetCageAPI::TriangleMesh subset;
    std::vector<int> oldToNew(sourceMesh.positions.size(), -1);
    subset.positions.reserve(sourceMesh.positions.size());
    for (std::size_t sourceVertex = 0u; sourceVertex < sourceMesh.positions.size(); ++sourceVertex)
    {
        if (used[sourceVertex] == 0u)
        {
            continue;
        }
        if (subset.positions.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        {
            throw std::runtime_error("Ownership subset has too many vertices for int indices.");
        }
        oldToNew[sourceVertex] = static_cast<int>(subset.positions.size());
        subset.positions.push_back(sourceMesh.positions[sourceVertex]);
    }

    subset.attributes.reserve(sourceMesh.attributes.size());
    for (const TetCageAPI::VertexAttribute& sourceAttribute : sourceMesh.attributes)
    {
        if (sourceAttribute.components <= 0)
        {
            throw std::runtime_error("Source mesh attribute has a non-positive component count.");
        }
        const std::size_t components = static_cast<std::size_t>(sourceAttribute.components);
        if (sourceAttribute.values.size() != sourceMesh.positions.size() * components)
        {
            throw std::runtime_error("Source mesh attribute size mismatch while exporting an ownership subset.");
        }

        TetCageAPI::VertexAttribute destinationAttribute;
        destinationAttribute.name = sourceAttribute.name;
        destinationAttribute.components = sourceAttribute.components;
        destinationAttribute.postClip = sourceAttribute.postClip;
        destinationAttribute.values.reserve(subset.positions.size() * components);
        for (std::size_t sourceVertex = 0u; sourceVertex < sourceMesh.positions.size(); ++sourceVertex)
        {
            if (used[sourceVertex] == 0u)
            {
                continue;
            }
            const std::size_t begin = sourceVertex * components;
            destinationAttribute.values.insert(
                destinationAttribute.values.end(),
                sourceAttribute.values.begin() + static_cast<std::ptrdiff_t>(begin),
                sourceAttribute.values.begin() + static_cast<std::ptrdiff_t>(begin + components));
        }
        subset.attributes.push_back(std::move(destinationAttribute));
    }

    subset.indices.reserve(selectedTriangleCount * 3u);
    for (std::size_t triangle = 0u; triangle < triangleCount; ++triangle)
    {
        const bool excluded = result.sourceTriangleExcluded[triangle] != 0u;
        if (excluded != selectExcluded)
        {
            continue;
        }
        for (std::size_t corner = 0u; corner < 3u; ++corner)
        {
            const int sourceVertex = sourceMesh.indices[triangle * 3u + corner];
            const int destinationVertex = oldToNew[static_cast<std::size_t>(sourceVertex)];
            if (destinationVertex < 0)
            {
                throw std::runtime_error("Ownership subset vertex mapping is incomplete.");
            }
            subset.indices.push_back(destinationVertex);
        }
    }
    return subset;
}

} // namespace

void writeTriangleExclusionReport(
    const std::filesystem::path& path,
    const TetCageAPI::TriangleExclusionResult& result)
{
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream output(path, std::ios::binary);
    if (!output)
    {
        throw std::runtime_error("Could not write triangle exclusion report: " + path.string());
    }

    output << "# TetCageBuilder triangle exclusion report\n";
    output << "# All source triangle and vertex IDs are zero-based.\n";
    output << "any_exclusion " << (result.anyExclusion ? 1 : 0) << '\n';
    output << "source_triangle_count " << result.sourceTriangleExcluded.size() << '\n';
    output << "source_vertex_count " << result.sourceVertexRoles.size() << '\n';
    output << "active_triangle_count " << result.activeTriangleCount << '\n';
    output << "excluded_triangle_count " << result.excludedTriangleCount << '\n';
    output << "shared_boundary_vertex_count " << result.sharedBoundaryVertexCount << '\n';
    output << "boundary_edge_count " << result.boundaryEdges.size() << "\n\n";

    output << "# triangle source_triangle_id ownership\n";
    for (std::size_t triangle = 0u; triangle < result.sourceTriangleExcluded.size(); ++triangle)
    {
        output << "triangle " << triangle << ' '
            << (result.sourceTriangleExcluded[triangle] != 0u ? "excluded" : "active") << '\n';
    }

    output << "\n# vertex source_vertex_id selected active role compact_active_vertex_id\n";
    for (std::size_t vertex = 0u; vertex < result.sourceVertexRoles.size(); ++vertex)
    {
        const int compact = vertex < result.originalSourceVertexToActiveVertex.size()
            ? result.originalSourceVertexToActiveVertex[vertex]
            : -1;
        const int selected = vertex < result.selectedSourceVertices.size() &&
            result.selectedSourceVertices[vertex] != 0u ? 1 : 0;
        const int active = vertex < result.activeSourceVertices.size() &&
            result.activeSourceVertices[vertex] != 0u ? 1 : 0;
        output << "vertex " << vertex << ' ' << selected << ' ' << active << ' '
            << vertexRoleName(result.sourceVertexRoles[vertex]) << ' ' << compact << '\n';
    }

    output << "\n# active_triangle compact_active_triangle_id original_source_triangle_id\n";
    for (std::size_t activeTriangle = 0u;
         activeTriangle < result.activeSourceTriangleOriginalIndices.size();
         ++activeTriangle)
    {
        output << "active_triangle " << activeTriangle << ' '
            << result.activeSourceTriangleOriginalIndices[activeTriangle] << '\n';
    }

    output << "\n# active_vertex compact_active_vertex_id original_source_vertex_id\n";
    for (std::size_t activeVertex = 0u;
         activeVertex < result.activeSourceVertexOriginalIndices.size();
         ++activeVertex)
    {
        output << "active_vertex " << activeVertex << ' '
            << result.activeSourceVertexOriginalIndices[activeVertex] << '\n';
    }

    output << "\n# boundary_edge source_vertex_0 source_vertex_1\n";
    for (const TetCageAPI::TriangleExclusionBoundaryEdge& edge : result.boundaryEdges)
    {
        output << "boundary_edge " << edge.sourceVertex0 << ' ' << edge.sourceVertex1 << '\n';
    }
}

void writeTriangleOwnershipObj(
    const std::filesystem::path& path,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::TriangleExclusionResult& result,
    bool writeExcludedTriangles)
{
    TetCageAPI::TriangleMesh subset = makeCompactOwnershipSubset(
        sourceMesh,
        result,
        writeExcludedTriangles);

    std::vector<std::string> comments;
    comments.push_back("TetCageBuilder source triangle ownership subset");
    comments.push_back(writeExcludedTriangles
        ? "ownership excluded caller_owned"
        : "ownership active tet_owned");
    comments.push_back("source triangle IDs remain available in the companion exclusion report");
    writeTriangleMeshObj(path, subset, comments, nullptr);
}

} // namespace tetcage_app
