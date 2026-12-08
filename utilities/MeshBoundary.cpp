// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared geometric weld, boundary extraction and projected-segment matching. These algorithms classify real source-surface continuations while sample adapters retain routing policy.

#include "MeshBoundary.h"
#include <cctype>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <tuple>

namespace sample_utilities
{
namespace geometry
{
Vec2d operator-(const Vec2d& a, const Vec2d& b) { return { a.x - b.x, a.y - b.y }; }

Vec2d operator*(const Vec2d& a, double s) { return { a.x * s, a.y * s }; }

double dot2(const Vec2d& a, const Vec2d& b) { return a.x * b.x + a.y * b.y; }

double cross2(const Vec2d& a, const Vec2d& b) { return a.x * b.y - a.y * b.x; }

double length2(const Vec2d& v) { return std::sqrt(dot2(v, v)); }

double squaredDistance(const Vec3& a, const Vec3& b)
{
    const double dx = static_cast<double>(a.x) - static_cast<double>(b.x);
    const double dy = static_cast<double>(a.y) - static_cast<double>(b.y);
    const double dz = static_cast<double>(a.z) - static_cast<double>(b.z);
    return dx * dx + dy * dy + dz * dz;
}

std::int64_t quantizedCellCoordinate(double value, double inverseCellSize)
{
    const long double q = std::floor(
        static_cast<long double>(value) * static_cast<long double>(inverseCellSize));
    const long double low = static_cast<long double>(std::numeric_limits<std::int64_t>::min() + 2);
    const long double high = static_cast<long double>(std::numeric_limits<std::int64_t>::max() - 2);
    if (q < low || q > high)
        throw std::runtime_error("Mini-mesh coordinates exceed the seam weld hash range.");
    return static_cast<std::int64_t>(q);
}

MicroMeshBoundaryTopology buildMicroMeshBoundaryTopology(
    const BoundaryMeshView& mesh,
    double weldTolerance)
{
    if (!(weldTolerance > 0.0) || !std::isfinite(weldTolerance))
        throw std::runtime_error("Mini-mesh weld tolerance must be finite and positive.");
    if (mesh.sourceTriangleForTriangle.size() != mesh.triangles.size())
        throw std::runtime_error("Mini-mesh source-triangle mapping does not match its triangle count.");

    MicroMeshBoundaryTopology topology;
    if (mesh.vertices.empty()) return topology;

    using CellKey = std::array<std::int64_t, 3>;
    const double inverseCellSize = 1.0 / weldTolerance;
    const double weldToleranceSquared = weldTolerance * weldTolerance;
    const uint32_t invalidWeldedVertex = std::numeric_limits<uint32_t>::max();
    std::map<CellKey, std::vector<uint32_t>> buckets;
    std::vector<uint32_t> localToWelded(mesh.vertices.size(), invalidWeldedVertex);

    for (std::size_t localVertex = 0; localVertex < mesh.vertices.size(); ++localVertex)
    {
        const Vec3& p = mesh.vertices[localVertex];
        const CellKey cell = {
            quantizedCellCoordinate(p.x, inverseCellSize),
            quantizedCellCoordinate(p.y, inverseCellSize),
            quantizedCellCoordinate(p.z, inverseCellSize)
        };

        uint32_t best = invalidWeldedVertex;
        for (int dz = -1; dz <= 1; ++dz)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const CellKey neighbor = {
                        cell[0] + dx,
                        cell[1] + dy,
                        cell[2] + dz
                    };
                    const auto found = buckets.find(neighbor);
                    if (found == buckets.end()) continue;
                    for (uint32_t candidate : found->second)
                    {
                        if (squaredDistance(
                                p,
                                topology.weldedVertices[static_cast<std::size_t>(candidate)].position) <=
                            weldToleranceSquared)
                        {
                            if (best == invalidWeldedVertex || candidate < best)
                                best = candidate;
                        }
                    }
                }
            }
        }

        if (best == invalidWeldedVertex)
        {
            if (topology.weldedVertices.size() >=
                static_cast<std::size_t>(std::numeric_limits<uint32_t>::max()))
            {
                throw std::runtime_error("Mini-mesh has too many welded vertices for 32-bit indexing.");
            }
            best = static_cast<uint32_t>(topology.weldedVertices.size());
            WeldedMiniMeshVertex welded;
            welded.position = p;
            topology.weldedVertices.push_back(std::move(welded));
            buckets[cell].push_back(best);
        }

        localToWelded[localVertex] = best;
        topology.weldedVertices[static_cast<std::size_t>(best)].localVertices.push_back(
            static_cast<uint32_t>(localVertex));
    }

    struct EdgeOccurrence
    {
        std::size_t count = 0;
        int sourceTriangle = -1;
    };

    std::map<std::pair<uint32_t, uint32_t>, EdgeOccurrence> occurrences;
    for (std::size_t triangleIndex = 0; triangleIndex < mesh.triangles.size(); ++triangleIndex)
    {
        const Triangle& triangle = mesh.triangles[triangleIndex];
        const uint32_t localCorners[3] = {
            triangle.i[0], triangle.i[1], triangle.i[2]
        };
        uint32_t weldedCorners[3] = {};
        for (int corner = 0; corner < 3; ++corner)
        {
            const uint32_t local = localCorners[corner];
            if (static_cast<std::size_t>(local) >= mesh.vertices.size())
                throw std::runtime_error("Mini-mesh triangle references a local vertex outside the mesh.");
            weldedCorners[corner] = localToWelded[static_cast<std::size_t>(local)];
        }

        for (int edge = 0; edge < 3; ++edge)
        {
            uint32_t a = weldedCorners[edge];
            uint32_t b = weldedCorners[(edge + 1) % 3];
            if (a == b) continue;
            if (a > b) std::swap(a, b);
            EdgeOccurrence& occurrence = occurrences[{ a, b }];
            if (occurrence.count == 0u)
                occurrence.sourceTriangle = mesh.sourceTriangleForTriangle[triangleIndex];
            ++occurrence.count;
        }
    }

    const double minimumBoundaryEdgeLength = weldTolerance * 2.0;
    for (const auto& item : occurrences)
    {
        const EdgeOccurrence& occurrence = item.second;
        if (occurrence.count != 1u) continue;
        const Vec3& p0 = topology.weldedVertices[item.first.first].position;
        const Vec3& p1 = topology.weldedVertices[item.first.second].position;
        if (std::sqrt(squaredDistance(p0, p1)) <= minimumBoundaryEdgeLength)
            continue;

        LocalBoundaryEdge edge;
        edge.weldedVertex0 = item.first.first;
        edge.weldedVertex1 = item.first.second;
        edge.sourceTriangle = occurrence.sourceTriangle;
        topology.boundaryEdges.push_back(edge);
    }
    return topology;
}

Vec2d projectToSharedFace(const SharedFaceFrame& frame, const Vec3& point)
{
    const Vec3 delta = point - frame.origin;
    return {
        static_cast<double>(SampleMath::dot(delta, frame.axisU)),
        static_cast<double>(SampleMath::dot(delta, frame.axisV))
    };
}

double signedDistanceToSharedFace(const SharedFaceFrame& frame, const Vec3& point)
{
    return static_cast<double>(SampleMath::dot(point - frame.origin, frame.normal));
}

bool boundaryEdgeLiesOnAugmentedSharedFace(
    const SharedFaceFrame& frame,
    const Vec3& p0,
    const Vec3& p1,
    double clippedSurfacePlaneOffset,
    double distanceTolerance)
{
    const double d0 = signedDistanceToSharedFace(frame, p0);
    const double d1 = signedDistanceToSharedFace(frame, p1);
    if (!std::isfinite(d0) || !std::isfinite(d1)) return false;

    // A clipping-generated border edge lies on one plane, so its endpoints
    // should have nearly identical signed distance from the true shared face.
    if (std::fabs(d0 - d1) > 2.0 * distanceTolerance) return false;

    if (clippedSurfacePlaneOffset > 0.0)
    {
        // Adjacent tets offset the same shared face in opposite directions.
        // Compare absolute distance so the test is independent of face winding.
        return std::fabs(std::fabs(d0) - clippedSurfacePlaneOffset) <= distanceTolerance &&
               std::fabs(std::fabs(d1) - clippedSurfacePlaneOffset) <= distanceTolerance;
    }

    return std::fabs(d0) <= distanceTolerance &&
           std::fabs(d1) <= distanceTolerance;
}

bool projectedSegmentsSharePositiveOverlap(
    const Vec2d& a0,
    const Vec2d& a1,
    const Vec2d& b0,
    const Vec2d& b1,
    double distanceTolerance,
    double overlapTolerance)
{
    const Vec2d da = a1 - a0;
    const Vec2d db = b1 - b0;
    const double lengthA = length2(da);
    const double lengthB = length2(db);
    const double minimumLength = std::min(lengthA, lengthB);
    if (!(minimumLength > overlapTolerance)) return false;

    const double sineAngle = std::fabs(cross2(da, db)) / (lengthA * lengthB);
    const double angleTolerance = std::min(
        0.05,
        std::max(1.0e-3, 2.0 * distanceTolerance / minimumLength));
    if (sineAngle > angleTolerance) return false;

    const Vec2d direction = (lengthA >= lengthB)
        ? da * (1.0 / lengthA)
        : db * (1.0 / lengthB);
    const Vec2d perpendicular = { -direction.y, direction.x };

    const double aOffset = 0.5 * (dot2(a0, perpendicular) + dot2(a1, perpendicular));
    const double bOffset = 0.5 * (dot2(b0, perpendicular) + dot2(b1, perpendicular));
    if (std::fabs(aOffset - bOffset) > distanceTolerance) return false;

    const double aProjection0 = dot2(a0, direction);
    const double aProjection1 = dot2(a1, direction);
    const double bProjection0 = dot2(b0, direction);
    const double bProjection1 = dot2(b1, direction);
    const double aMin = std::min(aProjection0, aProjection1);
    const double aMax = std::max(aProjection0, aProjection1);
    const double bMin = std::min(bProjection0, bProjection1);
    const double bMax = std::max(bProjection0, bProjection1);
    const double overlap = std::min(aMax, bMax) - std::max(aMin, bMin);
    return overlap > overlapTolerance;
}


double normalizedBoneWeightTotalVariation(
    const std::vector<gltf::Influence>& a,
    const std::vector<gltf::Influence>& b)
{
    std::map<int, double> weightsA;
    std::map<int, double> weightsB;
    double sumA = 0.0;
    double sumB = 0.0;
    for (const gltf::Influence& influence : a)
    {
        if (influence.weight <= 0.0f || influence.boneID < 0) continue;
        weightsA[influence.boneID] += influence.weight;
        sumA += influence.weight;
    }
    for (const gltf::Influence& influence : b)
    {
        if (influence.weight <= 0.0f || influence.boneID < 0) continue;
        weightsB[influence.boneID] += influence.weight;
        sumB += influence.weight;
    }
    if (!(sumA > 0.0) || !(sumB > 0.0))
        return (sumA > 0.0) == (sumB > 0.0) ? 0.0 : 1.0;

    std::set<int> bones;
    for (const auto& item : weightsA) bones.insert(item.first);
    for (const auto& item : weightsB) bones.insert(item.first);
    double l1 = 0.0;
    for (int bone : bones)
    {
        l1 += std::fabs(weightsA[bone] / sumA - weightsB[bone] / sumB);
    }
    return std::min(1.0, 0.5 * l1);
}

std::string trim(const std::string& s)
{
    std::size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    std::size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    return s.substr(a, b - a);
}

void storeTetReconstructionError(
    std::size_t zeroBasedTet,
    float value,
    std::vector<float>& errors,
    bool& hasErrors)
{
    hasErrors = true;
    if (zeroBasedTet >= errors.size())
        errors.resize(zeroBasedTet + 1, 0.0f);
    // Builder errors are non-negative model-space distances. Clamp malformed
    // hand-authored negative values instead of reversing the threshold meaning.
    errors[zeroBasedTet] = std::max(0.0f, value);
}

void parseTetReconstructionErrorRecord(
    std::istringstream& is,
    std::size_t& sequentialIndex,
    std::vector<float>& errors,
    bool& hasErrors)
{
    // Preferred builder form:
    //     te <1-based-tet-index> <maxFrameAreaWeightedRmsDistance>
    // A compact `te <value>` form remains useful for tiny hand-written tests.
    std::string first;
    if (!(is >> first)) return;

    std::string second;
    if (is >> second)
    {
        try
        {
            const int oneBasedTet = std::stoi(first);
            const float value = std::stof(second);
            if (oneBasedTet > 0)
                storeTetReconstructionError(static_cast<std::size_t>(oneBasedTet - 1), value, errors, hasErrors);
        }
        catch (const std::exception&)
        {
            // Malformed custom records are ignored; geometry records remain strict.
        }
        return;
    }

    try
    {
        storeTetReconstructionError(sequentialIndex++, std::stof(first), errors, hasErrors);
    }
    catch (const std::exception&)
    {
        // Ignore malformed compact records.
    }
}
}
}
