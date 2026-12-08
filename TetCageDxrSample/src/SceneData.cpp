// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Validates and preprocesses loaded scene data before it reaches D3D12. This is
// where mini-mesh/tet indices are checked, missing normals are generated, bounds
// are computed, and rest-tet inverse bases are prepared for the instance-transform
// formula used by the compute shader.
// -----------------------------------------------------------------------------
#include "SceneData.h"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace tetdxr
{
namespace
{
    bool finite(float value)
    {
        return std::isfinite(value);
    }

    bool finite(const Float3& value)
    {
        return finite(value.x) && finite(value.y) && finite(value.z);
    }

    bool finite(const Float4& value)
    {
        return finite(value.x) && finite(value.y) && finite(value.z) && finite(value.w);
    }

    int unitTangentSign(float value)
    {
        if (std::fabs(value - 1.0f) <= 1.0e-3f) return 1;
        if (std::fabs(value + 1.0f) <= 1.0e-3f) return -1;
        return 0;
    }

    void requireTetIndex(const TetCage& cage, int tetIndex)
    {
        if (tetIndex < 0 || static_cast<size_t>(tetIndex * 4 + 3) >= cage.tetrahedra.size())
        {
            throw std::runtime_error("Mini-mesh references a tet index that is not present in the rest cage.");
        }
    }

    void ensureMiniMeshNormals(MiniMesh& mesh)
    {
        // Ray tracing provides only the primitive index and hit barycentrics to
        // the closest-hit shader. The shader therefore needs a normal array with
        // one entry per mini-mesh vertex. If the combined OBJ did not provide vn
        // records, build simple area-weighted vertex normals from the mini-mesh
        // triangles. This is a visualization fallback rather than a replacement
        // for authored normals.
        const size_t vertexCount = mesh.positions.size();
        bool needRebuild = mesh.normals.size() != vertexCount;
        if (!needRebuild)
        {
            for (const Float3& n : mesh.normals)
            {
                if (length(n) <= 1.0e-12f)
                {
                    needRebuild = true;
                    break;
                }
            }
        }

        if (needRebuild)
        {
            std::vector<Float3> accumulated(vertexCount, { 0, 0, 0 });
            for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3)
            {
                const uint32_t ia = mesh.indices[i + 0];
                const uint32_t ib = mesh.indices[i + 1];
                const uint32_t ic = mesh.indices[i + 2];
                if (ia >= vertexCount || ib >= vertexCount || ic >= vertexCount)
                {
                    continue;
                }
                const Float3 e0 = mesh.positions[ib] - mesh.positions[ia];
                const Float3 e1 = mesh.positions[ic] - mesh.positions[ia];
                const Float3 faceNormal = cross(e0, e1);
                accumulated[ia] = accumulated[ia] + faceNormal;
                accumulated[ib] = accumulated[ib] + faceNormal;
                accumulated[ic] = accumulated[ic] + faceNormal;
            }
            mesh.normals.resize(vertexCount);
            for (size_t i = 0; i < vertexCount; ++i)
            {
                mesh.normals[i] = normalizeOr(accumulated[i], { 0, 1, 0 });
            }
        }
        else
        {
            for (Float3& n : mesh.normals)
            {
                n = normalizeOr(n, { 0, 1, 0 });
            }
        }
    }

}

NormalMapTangentMode classifyNormalMapTangentMode(
    const MiniMesh& mesh,
    size_t triangleIndex)
{
    const size_t first = triangleIndex * 3u;
    if (first + 2u >= mesh.indices.size())
    {
        return NormalMapTangentMode::Disabled;
    }

    const uint32_t i0 = mesh.indices[first + 0u];
    const uint32_t i1 = mesh.indices[first + 1u];
    const uint32_t i2 = mesh.indices[first + 2u];
    const uint32_t maxIndex = std::max(i0, std::max(i1, i2));
    if (maxIndex >= mesh.tangents.size() ||
        maxIndex >= mesh.texcoords.size() ||
        maxIndex >= mesh.hasTangent.size() ||
        maxIndex >= mesh.hasTexcoord.size() ||
        mesh.hasTangent[i0] == 0u || mesh.hasTangent[i1] == 0u ||
        mesh.hasTangent[i2] == 0u || mesh.hasTexcoord[i0] == 0u ||
        mesh.hasTexcoord[i1] == 0u || mesh.hasTexcoord[i2] == 0u)
    {
        return NormalMapTangentMode::Disabled;
    }

    const int sign0 = unitTangentSign(mesh.tangents[i0].w);
    const int sign1 = unitTangentSign(mesh.tangents[i1].w);
    const int sign2 = unitTangentSign(mesh.tangents[i2].w);
    const bool clippedUnitSignsAgree =
        sign0 != 0 && sign0 == sign1 && sign0 == sign2;

    int sourceStatus = -2;
    if (triangleIndex < mesh.triangleTangentFrameStatus.size())
    {
        sourceStatus = mesh.triangleTangentFrameStatus[triangleIndex];
    }

    // tf=0 is authoritative even when clipping linearly produced fractional w.
    // A declared uniform source frame is usable only when all three retained
    // corners still carry that exact unit sign. Without tf, conservatively use
    // the exported frame only for unanimous unit signs. No path votes on w.
    if (sourceStatus == 0)
    {
        return NormalMapTangentMode::ReconstructFromCurrentTriangle;
    }
    if (sourceStatus == -1 || sourceStatus == 1)
    {
        return clippedUnitSignsAgree && sign0 == sourceStatus
            ? NormalMapTangentMode::Exported
            : NormalMapTangentMode::Disabled;
    }
    return clippedUnitSignsAgree
        ? NormalMapTangentMode::Exported
        : NormalMapTangentMode::ReconstructFromCurrentTriangle;
}

void validateAndPrepareScene(
    TetScene& scene,
    const std::function<void()>& heartbeat)
{
    if (scene.miniMeshes.empty())
    {
        throw std::runtime_error("The combined mini-mesh OBJ did not contain any triangles.");
    }
    if (scene.restCage.vertices.empty() || scene.restCage.tetrahedra.empty())
    {
        throw std::runtime_error("The rest cage did not contain vertices and tetrahedra.");
    }
    if (scene.cageFrames.empty())
    {
        scene.cageFrames.push_back(scene.restCage);
    }

    for (const TetCage& frame : scene.cageFrames)
    {
        if (frame.vertices.size() != scene.restCage.vertices.size())
        {
            throw std::runtime_error("A cage keyframe has a different vertex count than the rest cage.");
        }
        if (!frame.tetrahedra.empty() && frame.tetrahedra != scene.restCage.tetrahedra)
        {
            throw std::runtime_error("A cage keyframe has different tetrahedron topology than the rest cage.");
        }
    }

    const size_t tetCount = scene.restCage.tetrahedra.size() / 4;
    scene.restTransformsByTet.assign(tetCount, {});

    for (size_t tet = 0; tet < tetCount; ++tet)
    {
        if (heartbeat && (tet % 4096u) == 0u) heartbeat();
        const uint32_t i0 = scene.restCage.tetrahedra[tet * 4 + 0];
        const uint32_t i1 = scene.restCage.tetrahedra[tet * 4 + 1];
        const uint32_t i2 = scene.restCage.tetrahedra[tet * 4 + 2];
        const uint32_t i3 = scene.restCage.tetrahedra[tet * 4 + 3];
        if (i0 >= scene.restCage.vertices.size() || i1 >= scene.restCage.vertices.size() ||
            i2 >= scene.restCage.vertices.size() || i3 >= scene.restCage.vertices.size())
        {
            throw std::runtime_error("Rest cage contains a tetrahedron with an out-of-range vertex index.");
        }

        const Float3& v0 = scene.restCage.vertices[i0];
        const Float3& v1 = scene.restCage.vertices[i1];
        const Float3& v2 = scene.restCage.vertices[i2];
        const Float3& v3 = scene.restCage.vertices[i3];
        const Matrix3x3 basis = makeRestBasis(v0, v1, v2, v3);

        TetPrecomputedTransform pre;
        pre.tetIndex = static_cast<int>(tet);
        pre.restV0 = v0;
        pre.valid = invert(basis, pre.restBasisInverse);
        scene.restTransformsByTet[tet] = pre;
    }

    scene.bounds = {};
    for (const Float3& p : scene.restCage.vertices)
    {
        expand(scene.bounds, p);
    }
    const bool normalMapContractActive = std::any_of(
        scene.gltfMaterials.materials.begin(),
        scene.gltfMaterials.materials.end(),
        [](const GltfNormalMapMaterial& material)
        {
            return material.normalImageIndex >= 0;
        });

    size_t miniMeshIndex = 0;
    for (MiniMesh& mesh : scene.miniMeshes)
    {
        if (heartbeat && (miniMeshIndex % 1024u) == 0u) heartbeat();
        ++miniMeshIndex;
        requireTetIndex(scene.restCage, mesh.tetIndex);
        if (mesh.positions.empty() || mesh.indices.empty())
        {
            throw std::runtime_error("A mini-mesh group is empty.");
        }
        ensureMiniMeshNormals(mesh);

        const size_t vertexCount = mesh.positions.size();
        const size_t triangleCount = mesh.indices.size() / 3u;
        if (mesh.texcoords.size() != vertexCount)
            mesh.texcoords.assign(vertexCount, std::array<float, 2>{ { 0.0f, 0.0f } });
        if (mesh.tangents.size() != vertexCount)
            mesh.tangents.assign(vertexCount, Float4{ 1.0f, 0.0f, 0.0f, 1.0f });
        if (mesh.vertexColors.size() != vertexCount)
            mesh.vertexColors.assign(vertexCount, Float4{ 1.0f, 1.0f, 1.0f, 1.0f });
        if (mesh.hasTexcoord.size() != vertexCount)
            mesh.hasTexcoord.assign(vertexCount, 0u);
        if (mesh.hasTangent.size() != vertexCount)
            mesh.hasTangent.assign(vertexCount, 0u);
        if (mesh.triangleMaterialIndices.size() != triangleCount)
            mesh.triangleMaterialIndices.assign(triangleCount, -1);
        if (mesh.triangleTangentFrameStatus.size() != triangleCount)
            mesh.triangleTangentFrameStatus.assign(triangleCount, static_cast<int8_t>(-2));

        for (const Float3& p : mesh.positions)
        {
            if (!finite(p))
                throw std::runtime_error("Mini-mesh contains a non-finite position.");
        }
        for (const Float3& n : mesh.normals)
        {
            if (!finite(n))
                throw std::runtime_error("Mini-mesh contains a non-finite normal.");
        }

        for (size_t vertex = 0; vertex < vertexCount; ++vertex)
        {
            if (normalMapContractActive && mesh.hasTexcoord[vertex] != 0u &&
                (!finite(mesh.texcoords[vertex][0]) || !finite(mesh.texcoords[vertex][1])))
            {
                throw std::runtime_error("Mini-mesh contains a non-finite TEXCOORD_0 value.");
            }
            if (normalMapContractActive && mesh.hasTangent[vertex] != 0u)
            {
                Float4& tangent = mesh.tangents[vertex];
                if (!finite(tangent))
                    throw std::runtime_error("Mini-mesh contains a non-finite TANGENT value.");
                const Float3 xyz{ tangent.x, tangent.y, tangent.z };
                const Float3 normalized = normalizeOr(xyz, { 0.0f, 0.0f, 0.0f });
                // Length/orthogonality drift is diagnostic rather than a load
                // error in the integration contract. A zero/cancelled xyz is
                // also irrelevant for a tf=0 triangle; the
                // shader reconstructs its frame from current positions/UVs.
                if (length(normalized) > 1.0e-12f)
                {
                    tangent.x = normalized.x;
                    tangent.y = normalized.y;
                    tangent.z = normalized.z;
                }
            }
            if (!finite(mesh.vertexColors[vertex]))
                throw std::runtime_error("Mini-mesh contains a non-finite COLOR_0 value.");
        }

        for (size_t triangle = 0; triangle < triangleCount; ++triangle)
        {
            const size_t first = triangle * 3u;
            if (mesh.indices[first] >= vertexCount ||
                mesh.indices[first + 1u] >= vertexCount ||
                mesh.indices[first + 2u] >= vertexCount)
            {
                throw std::runtime_error("Mini-mesh contains an out-of-range triangle index.");
            }

            const int materialIndex = mesh.triangleMaterialIndices[triangle];
            if (materialIndex < 0 ||
                static_cast<size_t>(materialIndex) >= scene.gltfMaterials.materials.size())
            {
                continue; // Explicit diffuse fallback; never material 0.
            }
            const GltfNormalMapMaterial& material =
                scene.gltfMaterials.materials[static_cast<size_t>(materialIndex)];
            if (material.normalImageIndex < 0)
                continue;
            if (static_cast<size_t>(material.normalImageIndex) >= scene.gltfMaterials.images.size())
                throw std::runtime_error("glTF material references an invalid resolved normal-map image.");

            const uint32_t i0 = mesh.indices[first + 0u];
            const uint32_t i1 = mesh.indices[first + 1u];
            const uint32_t i2 = mesh.indices[first + 2u];
            if (mesh.hasTexcoord[i0] == 0u || mesh.hasTexcoord[i1] == 0u ||
                mesh.hasTexcoord[i2] == 0u || mesh.hasTangent[i0] == 0u ||
                mesh.hasTangent[i1] == 0u || mesh.hasTangent[i2] == 0u)
            {
                throw std::runtime_error(
                    "A normal-mapped clipped triangle is missing TEXCOORD_0 or TANGENT data. "
                    "Regenerate it with the updated tet-cage builder.");
            }

            const NormalMapTangentMode tangentMode =
                classifyNormalMapTangentMode(mesh, triangle);
            if (tangentMode == NormalMapTangentMode::Disabled)
            {
                const int sourceStatus = mesh.triangleTangentFrameStatus[triangle];
                if (sourceStatus == -1 || sourceStatus == 1)
                {
                    throw std::runtime_error(
                        "A normal-mapped clipped triangle declares tf=+/-1 but its three "
                        "TANGENT.w values do not all match that unit sign.");
                }
                throw std::runtime_error(
                    "A normal-mapped clipped triangle is missing TEXCOORD_0 or TANGENT data. "
                    "Regenerate it with the updated tet-cage builder.");
            }
        }
    }
    if (heartbeat) heartbeat();
}

Matrix3x4 computeInstanceTransform(const TetScene& scene, size_t miniMeshIndex, const CagePlaybackPose& pose)
{
    if (miniMeshIndex >= scene.miniMeshes.size())
    {
        throw std::runtime_error("Invalid mini-mesh index.");
    }
    if (scene.cageFrames.empty())
    {
        throw std::runtime_error("No cage frames have been loaded.");
    }

    const size_t frame0 = std::min(pose.frame0, scene.cageFrames.size() - 1u);
    const size_t frame1 = std::min(pose.frame1, scene.cageFrames.size() - 1u);
    const float alpha = std::clamp(pose.alpha, 0.0f, 1.0f);
    const MiniMesh& mini = scene.miniMeshes[miniMeshIndex];
    const int tetIndex = mini.tetIndex;
    if (tetIndex < 0 || static_cast<size_t>(tetIndex) >= scene.restTransformsByTet.size())
    {
        return translationMatrix({ 0, 0, 0 });
    }

    const TetPrecomputedTransform& pre = scene.restTransformsByTet[static_cast<size_t>(tetIndex)];
    if (!pre.valid)
    {
        // Degenerate rest tetrahedra cannot define a stable basis. The renderer
        // leaves such instances in rest space rather than producing NaNs.
        return translationMatrix(pre.restV0);
    }

    const TetCage& f0 = scene.cageFrames[frame0];
    const TetCage& f1 = scene.cageFrames[frame1];
    const uint32_t i0 = scene.restCage.tetrahedra[static_cast<size_t>(tetIndex) * 4 + 0];
    const uint32_t i1 = scene.restCage.tetrahedra[static_cast<size_t>(tetIndex) * 4 + 1];
    const uint32_t i2 = scene.restCage.tetrahedra[static_cast<size_t>(tetIndex) * 4 + 2];
    const uint32_t i3 = scene.restCage.tetrahedra[static_cast<size_t>(tetIndex) * 4 + 3];

    const auto lerpVertex = [alpha](const Float3& a, const Float3& b) -> Float3
    {
        return a * (1.0f - alpha) + b * alpha;
    };

    return multiplyAnimatedBasisByRestInverse(
        lerpVertex(f0.vertices[i0], f1.vertices[i0]),
        lerpVertex(f0.vertices[i1], f1.vertices[i1]),
        lerpVertex(f0.vertices[i2], f1.vertices[i2]),
        lerpVertex(f0.vertices[i3], f1.vertices[i3]),
        pre.restBasisInverse);
}
}
