// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared boundary records and borrowed mesh views for clipped-surface seam matching. Generic adapters retain each sample scene type without copying its vertex streams.

#pragma once
#include "GltfData.h"
#include <algorithm>
#include <array>
#include <cstdint>
#include <sstream>
#include <set>
#include <stdexcept>
#include <vector>

namespace sample_utilities
{
namespace geometry
{
namespace SampleMath = sample_utilities::math;
using SampleMath::Vec3;
struct Tet
{
    std::array<int, 4> v{};
};
struct Triangle
{
    std::array<uint32_t, 3> i{};
};
struct TetFaceIncidence
{
    int tetIndex = -1;
    int faceIndex = -1;
};

struct Vec2d
{
    double x = 0.0;
    double y = 0.0;
};


struct WeldedMiniMeshVertex
{
    Vec3 position;
    std::vector<uint32_t> localVertices;
};

struct LocalBoundaryEdge
{
    uint32_t weldedVertex0 = 0;
    uint32_t weldedVertex1 = 0;
    int sourceTriangle = -1;
};

struct MicroMeshBoundaryTopology
{
    std::vector<WeldedMiniMeshVertex> weldedVertices;
    std::vector<LocalBoundaryEdge> boundaryEdges;
};

struct SharedBoundaryEdgeRef
{
    int tetIndex = -1;
    int faceIndex = -1;
    std::size_t boundaryEdgeIndex = 0;
};

struct SharedBoundaryEdgeGroup
{
    std::vector<SharedBoundaryEdgeRef> lowTetEdges;
    std::vector<SharedBoundaryEdgeRef> highTetEdges;
};

struct SharedFaceFrame
{
    Vec3 origin;
    Vec3 axisU;
    Vec3 axisV;
    Vec3 normal;
    double scale = 0.0;
};

struct CopiedFaceInterfaceMatch
{
    std::size_t taggedSegmentPairs = 0;
    std::size_t unclassifiedSegmentPairs = 0;
};

static constexpr int TetFaceCorners[4][3] = {
    { 1, 2, 3 },
    { 0, 2, 3 },
    { 0, 1, 3 },
    { 0, 1, 2 }
};


struct BoundaryMeshView
{
    const std::vector<math::Vec3>& vertices;
    const std::vector<Triangle>& triangles;
    const std::vector<int>& sourceTriangleForTriangle;
};

Vec2d operator-(const Vec2d& a, const Vec2d& b);
Vec2d operator*(const Vec2d& a, double s);
double dot2(const Vec2d& a, const Vec2d& b);
double cross2(const Vec2d& a, const Vec2d& b);
double length2(const Vec2d& v);
double squaredDistance(const Vec3& a, const Vec3& b);
std::int64_t quantizedCellCoordinate(double value, double inverseCellSize);
MicroMeshBoundaryTopology buildMicroMeshBoundaryTopology(
    const BoundaryMeshView& mesh,
    double weldTolerance);
Vec2d projectToSharedFace(const SharedFaceFrame& frame, const Vec3& point);
double signedDistanceToSharedFace(const SharedFaceFrame& frame, const Vec3& point);
bool boundaryEdgeLiesOnAugmentedSharedFace(
    const SharedFaceFrame& frame,
    const Vec3& p0,
    const Vec3& p1,
    double clippedSurfacePlaneOffset,
    double distanceTolerance);
bool projectedSegmentsSharePositiveOverlap(
    const Vec2d& a0,
    const Vec2d& a1,
    const Vec2d& b0,
    const Vec2d& b1,
    double distanceTolerance,
    double overlapTolerance);
template<class Scene>
std::array<int, 3> sortedTetFaceVertexIndices(
    const Scene& scene,
    const TetFaceIncidence& face)
{
    const Tet& tet = scene.tets[static_cast<std::size_t>(face.tetIndex)];
    std::array<int, 3> key = {
        tet.v[static_cast<std::size_t>(TetFaceCorners[face.faceIndex][0])],
        tet.v[static_cast<std::size_t>(TetFaceCorners[face.faceIndex][1])],
        tet.v[static_cast<std::size_t>(TetFaceCorners[face.faceIndex][2])]
    };
    std::sort(key.begin(), key.end());
    return key;
}
double normalizedBoneWeightTotalVariation(
    const std::vector<gltf::Influence>& a,
    const std::vector<gltf::Influence>& b);
std::string trim(const std::string& s);
void storeTetReconstructionError(
    std::size_t zeroBasedTet,
    float value,
    std::vector<float>& errors,
    bool& hasErrors);
void parseTetReconstructionErrorRecord(
    std::istringstream& is,
    std::size_t& sequentialIndex,
    std::vector<float>& errors,
    bool& hasErrors);

template<class Mesh>
MicroMeshBoundaryTopology buildMicroMeshBoundaryTopology(const Mesh& mesh, double weldTolerance)
{
    return buildMicroMeshBoundaryTopology(
        BoundaryMeshView{mesh.vertices, mesh.triangles, mesh.sourceTriangleForTriangle},
        weldTolerance);
}

template<class Scene>
void markSharedBoundaryEdge(
    Scene& scene,
    const std::vector<MicroMeshBoundaryTopology>& topologies,
    const SharedBoundaryEdgeRef& ref)
{
    if (ref.tetIndex < 0 || static_cast<std::size_t>(ref.tetIndex) >= scene.microMeshes.size())
        throw std::runtime_error("Shared mini-mesh edge references an invalid tet.");
    if (ref.faceIndex < 0 || ref.faceIndex >= 4)
        throw std::runtime_error("Shared mini-mesh edge references an invalid tet face.");

    auto& mesh = scene.microMeshes[static_cast<std::size_t>(ref.tetIndex)];
    const MicroMeshBoundaryTopology& topology = topologies[static_cast<std::size_t>(ref.tetIndex)];
    if (ref.boundaryEdgeIndex >= topology.boundaryEdges.size())
        throw std::runtime_error("Shared mini-mesh edge index is out of range.");

    const LocalBoundaryEdge& edge = topology.boundaryEdges[ref.boundaryEdgeIndex];
    const std::uint8_t faceBit = static_cast<std::uint8_t>(1u << ref.faceIndex);
    const uint32_t endpoints[2] = { edge.weldedVertex0, edge.weldedVertex1 };
    for (uint32_t endpoint : endpoints)
    {
        if (static_cast<std::size_t>(endpoint) >= topology.weldedVertices.size())
            throw std::runtime_error("Shared mini-mesh edge endpoint is out of range.");
        for (uint32_t localVertex : topology.weldedVertices[endpoint].localVertices)
        {
            if (static_cast<std::size_t>(localVertex) >= mesh.sharedBorderFaceMask.size())
                throw std::runtime_error("Shared mini-mesh edge local vertex is out of range.");
            mesh.sharedBorderFaceMask[localVertex] |= faceBit;
        }
    }
}

template<class Scene>
void updateUnsafeCopiedFaceBoneWeightDiagnostics(Scene& scene)
{
    scene.seamStats.unsafeCoincidentCageVertexPairMismatchCount = 0u;
    scene.seamStats.maximumBoneWeightTotalVariationMismatch = 0.0f;
    if (scene.cageVertexInfluences.size() != scene.restVertices.size()) return;

    for (const std::array<int, 2>& pair : scene.unsafeCoincidentCageVertexPairs)
    {
        if (pair[0] < 0 || pair[1] < 0 ||
            static_cast<std::size_t>(pair[1]) >= scene.cageVertexInfluences.size())
        {
            throw std::runtime_error(
                "Unsafe copied-face diagnostic references an invalid cage vertex.");
        }
        const double mismatch = normalizedBoneWeightTotalVariation(
            scene.cageVertexInfluences[static_cast<std::size_t>(pair[0])],
            scene.cageVertexInfluences[static_cast<std::size_t>(pair[1])]);
        scene.seamStats.maximumBoneWeightTotalVariationMismatch = std::max(
            scene.seamStats.maximumBoneWeightTotalVariationMismatch,
            static_cast<float>(mismatch));
        if (mismatch > 1.0e-5)
            ++scene.seamStats.unsafeCoincidentCageVertexPairMismatchCount;
    }
}


template<class Scene>
std::array<uint32_t, 3> geometricTetFaceKey(
    const Scene& scene,
    const std::vector<uint32_t>& referenceVertexWeldIds,
    const TetFaceIncidence& face)
{
    const Tet& tet = scene.tets[static_cast<std::size_t>(face.tetIndex)];
    std::array<uint32_t, 3> key = {
        referenceVertexWeldIds[static_cast<std::size_t>(
            tet.v[static_cast<std::size_t>(TetFaceCorners[face.faceIndex][0])])],
        referenceVertexWeldIds[static_cast<std::size_t>(
            tet.v[static_cast<std::size_t>(TetFaceCorners[face.faceIndex][1])])],
        referenceVertexWeldIds[static_cast<std::size_t>(
            tet.v[static_cast<std::size_t>(TetFaceCorners[face.faceIndex][2])])]
    };
    std::sort(key.begin(), key.end());
    return key;
}

template<class Scene>
void appendUnsafeCopiedFaceVertexPairs(
    Scene& scene,
    const std::vector<uint32_t>& referenceVertexWeldIds,
    const TetFaceIncidence& a,
    const TetFaceIncidence& b,
    std::set<std::array<int, 2>>& uniquePairs)
{
    const Tet& tetA = scene.tets[static_cast<std::size_t>(a.tetIndex)];
    const Tet& tetB = scene.tets[static_cast<std::size_t>(b.tetIndex)];
    for (int cornerA = 0; cornerA < 3; ++cornerA)
    {
        const int vertexA = tetA.v[static_cast<std::size_t>(
            TetFaceCorners[a.faceIndex][cornerA])];
        for (int cornerB = 0; cornerB < 3; ++cornerB)
        {
            const int vertexB = tetB.v[static_cast<std::size_t>(
                TetFaceCorners[b.faceIndex][cornerB])];
            if (vertexA == vertexB) continue;
            if (referenceVertexWeldIds[static_cast<std::size_t>(vertexA)] !=
                referenceVertexWeldIds[static_cast<std::size_t>(vertexB)])
            {
                continue;
            }
            uniquePairs.insert({ std::min(vertexA, vertexB), std::max(vertexA, vertexB) });
        }
    }
}
}
}
