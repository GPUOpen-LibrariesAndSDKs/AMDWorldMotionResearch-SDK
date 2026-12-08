// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Defines the CPU-side scene model shared by loading and rendering: mini-meshes,
// tet cages, precomputed rest transforms, and playback poses. These structs are
// deliberately serializable/simple so an external asset tool or renderer can
// map them back to TetCageBuilder OBJ outputs.
// -----------------------------------------------------------------------------

#include "MathUtil.h"

#include <cstddef>
#include <cstdint>
#include <array>
#include <functional>
#include <string>
#include <vector>

namespace tetdxr
{
    // Material/image subset of the source glTF/GLB needed by the clipped OBJ
    // normal-map path. The clipped OBJ remains authoritative for geometry and
    // per-face material provenance; the matching glTF/GLB supplies material
    // constants and the external normal-map URI chain.
    struct GltfNormalMapImage
    {
        std::wstring canonicalPath;
    };

    struct GltfNormalMapMaterial
    {
        Float4 baseColorFactor{ 1.0f, 1.0f, 1.0f, 1.0f };
        int normalImageIndex = -1;
        float normalScale = 1.0f;
        bool doubleSided = false;
    };

    struct GltfNormalMapPackage
    {
        std::wstring sourcePath;
        std::vector<GltfNormalMapImage> images;
        std::vector<GltfNormalMapMaterial> materials;

        bool loaded() const { return !sourcePath.empty(); }
    };

    enum class NormalMapTangentMode : uint32_t
    {
        Disabled = 0,
        Exported = 1,
        ReconstructFromCurrentTriangle = 2
    };

    struct MiniMesh
    {
        // One mini-mesh corresponds to one non-empty tetrahedron from the
        // TetCageBuilder combined clipped OBJ output.
        int tetIndex = -1;
        std::wstring name;
        std::vector<Float3> positions;
        std::vector<Float3> normals;   // One object-space normal per local position.
        std::vector<std::array<float, 2>> texcoords;
        // Clipped tangent stream. Uniform frames retain exact glTF w=+/-1;
        // tf=0 mixed-source clipping may produce finite fractional w, which is
        // ignored by the current-triangle geometric reconstruction.
        std::vector<Float4> tangents;
        std::vector<Float4> vertexColors;
        std::vector<uint8_t> hasTexcoord;
        std::vector<uint8_t> hasTangent;
        std::vector<uint32_t> indices;

        // One source-glTF material index and one optional source tangent-frame
        // status per emitted OBJ triangle. -1 material means the untextured/debug
        // fallback. Tangent status is -2 when no `tf` record was supplied,
        // -1/+1 for a source triangle with a uniform handedness sign, and 0 for
        // a mixed/undefined source frame that must use the compatibility path.
        std::vector<int32_t> triangleMaterialIndices;
        std::vector<int8_t> triangleTangentFrameStatus;
        Float4 color;
    };

    struct TetCage
    {
        std::wstring sourcePath;
        std::vector<Float3> vertices;
        std::vector<uint32_t> tetrahedra; // 4 indices per tet, zero-based.
    };

    struct TetPrecomputedTransform
    {
        int tetIndex = -1;
        Float3 restV0;
        Matrix3x3 restBasisInverse;
        bool valid = false;
    };

    // Continuous playback pose. frame0 and frame1 identify the two loaded tet-cage
    // keyframes used for interpolation, and alpha is the blend amount from frame0
    // to frame1. The renderer uses these values on the GPU to tween the cage
    // vertices before building the frame's DXR instance descriptors.
    struct CagePlaybackPose
    {
        size_t frame0 = 0;
        size_t frame1 = 0;
        float alpha = 0.0f;
    };

    struct TetScene
    {
        std::vector<MiniMesh> miniMeshes;
        TetCage restCage;
        std::vector<TetCage> cageFrames;
        std::vector<TetPrecomputedTransform> restTransformsByTet;
        GltfNormalMapPackage gltfMaterials;
        Bounds3 bounds;
    };

    void validateAndPrepareScene(
        TetScene& scene,
        const std::function<void()>& heartbeat = {});

    // Portable contract helper used by validation/tests and mirrored by the
    // GPU triangle record. It never interpolates or votes on TANGENT.w.
    NormalMapTangentMode classifyNormalMapTangentMode(
        const MiniMesh& mesh,
        size_t triangleIndex);

    // CPU reference for the affine transform. Runtime playback computes the
    // same transform on the GPU in BuildInstanceDescs.hlsl.
    Matrix3x4 computeInstanceTransform(const TetScene& scene, size_t miniMeshIndex, const CagePlaybackPose& pose);
}
