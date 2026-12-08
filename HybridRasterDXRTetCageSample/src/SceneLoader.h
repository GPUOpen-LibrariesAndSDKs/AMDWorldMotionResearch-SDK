// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// CPU scene contract for an attributable side-by-side benchmark. It retains the
// source mesh and per-tet fragment streams, shared material/tangent metadata,
// stable ownership ranges, and copied-face safety results before GPU upload.

#pragma once

#include "GltfSkinning.h"
#include "../../utilities/MeshBoundary.h"
#include "MathUtil.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

// Optional, platform-neutral startup reporting used by the Win32 front end.
// Keeping the callback here free of HWND/D3D12 types preserves the portable
// loader tests and lets existing callers omit it entirely.
using StartupProgressCallback =
    std::function<void(float fraction, const std::string& status)>;


using Tet = sample_utilities::geometry::Tet;
using Triangle = sample_utilities::geometry::Triangle;

struct MicroMesh
{
    // Vertices in rest object space as read from the clipped-fragment OBJ.
    // The renderer converts them to rest-tet-local coordinates, p - tet.v0,
    // before building the static DXR BLAS.
    std::vector<SampleMath::Vec3> vertices;

    // Per-local-vertex normals from the clipped fragment OBJ.  When the OBJ
    // does not provide normals, the loader creates geometric face normals.
    std::vector<SampleMath::Vec3> normals;

    // Optional normal-map corner data exported by the current builder as OBJ
    // vt and custom tg records. Position/normal/texcoord seams remain distinct
    // in the local remap. A triangle whose source material uses normalTexture
    // must have all three attributes; no-map assets remain backward compatible.
    std::vector<GltfSkinning::TexCoord2> texcoords;
    std::vector<GltfSkinning::Tangent4> tangents;
    std::vector<std::uint8_t> normalMapAttributesPresentForVertex;
    std::vector<std::uint8_t> normalMapAttributesPresentForTriangle;
    bool hasNormalMapVertexAttributes = false;

    // Per-local-vertex clipped bone influences from custom vw records emitted
    // by SkinnedTetCageBuilder.  If absent, the loader falls back to bone 0 with
    // weight 1 so that non-skeletal/simple examples still render.
    std::vector<std::vector<GltfSkinning::Influence>> vertexInfluences;

    std::vector<Triangle> triangles;

    // One original raw source-triangle ID per emitted mini-mesh triangle.  The
    // builder sample writes this sample-side metadata as required `st` records.
    // It lets the DXR sample distinguish an actual cross-tet continuation of
    // the same clipped source triangle from unrelated border geometry on the
    // same tet face. The sample loader rejects incomplete `st` metadata.
    std::vector<int> sourceTriangleForTriangle;

    // Builder `tf` status for each output face: +1/-1 only when all ORIGINAL
    // GLB source-corner tangent signs agree, 0 for mixed/undefined, and 2 when
    // tf is absent. The renderer never interpolates or votes on w.
    std::vector<std::int8_t> tangentHandednessForTriangle;

    // Four-bit mask per local vertex. Bit f means this vertex belongs to an
    // actual mini-mesh border edge that continues through tet face f into the
    // neighboring mini-mesh.  Face f is opposite tet vertex f, matching the
    // tetrahedral barycentric coordinate convention.  The compute shader uses
    // the mask at runtime: a directly skinned vertex is snapped to the affine
    // tet deformation only when at least one connected neighbor currently uses
    // the affine/static-BLAS path.
    std::vector<std::uint8_t> sharedBorderFaceMask;
};

struct CageAnimation
{
    // Optional cage-keyframe animation used when no glTF/GLB skeletal asset is supplied.
    float framesPerSecond = 24.0f;
    std::vector<std::vector<SampleMath::Vec3>> frames;
    bool empty() const { return frames.empty(); }
};

struct MicroMeshSeamStats
{
    // Boundary edges are computed after a scale-aware geometric weld, because
    // clipped source triangles are intentionally emitted without cross-fragment
    // index sharing.
    std::size_t boundaryEdgeCount = 0;
    std::size_t sourceTaggedBoundaryEdgeCount = 0;
    std::size_t sharedFaceCandidateEdgeCount = 0;

    // A pair is accepted only when both sides refer to the same original source
    // triangle and their projected edge segments overlap on the shared tet face.
    std::size_t matchedSharedEdgeGroupCount = 0;
    std::size_t matchedSegmentPairCount = 0;
    std::size_t matchedBoundaryEdgeCount = 0;
    std::size_t markedMicroVertexCount = 0;

    // Deformation-region separation may create distinct cage indices at the
    // same rest-space face. The affine-only benchmark cannot render a copied
    // interface safely when the same source triangle continues through it.
    std::size_t coincidentCopiedFacePairCount = 0;
    std::size_t unsafeVisibleSurfaceInterfaceCount = 0;
    std::size_t unsafeMatchedSegmentPairCount = 0;
    std::size_t conservativelyForcedUnclassifiedInterfaceCount = 0;
    std::size_t forcedDirectTetCount = 0;
    std::size_t unsafeCoincidentCageVertexPairCount = 0;
    std::size_t unsafeCoincidentCageVertexPairMismatchCount = 0;
    float maximumBoneWeightTotalVariationMismatch = 0.0f;
};

struct TetCageScene
{
    std::vector<SampleMath::Vec3> restVertices;
    std::vector<Tet> tets;

    // Optional per-tetrahedron direct reconstruction errors read from custom
    // builder OBJ records:
    //     te <1-based-tet-index> <maxFrameAreaWeightedRmsDistance>
    // The latest builder can write these records into the main cage OBJ with
    // --write-tet-reconstruction-errors or into the colored cage OBJ written by
    // --write-reconstruction-error-colors. The value is the maximum, over the
    // sampled animation frames, of area-weighted RMS source/cage distance.
    bool hasTetReconstructionErrors = false;
    std::vector<float> tetReconstructionErrors;

    std::vector<MicroMesh> microMeshes;

    // Exact outward offset used to create the augmented clipped fragments. The
    // sample builder serializes this value in the fragment OBJ. It is used only
    // by the sample loader's shared-edge classifier; it is not part of the
    // reusable TetCageAPI data model.
    float clippedSurfacePlaneOffset = 0.0f;

    // Neighbor across each tet face, or -1 at the outside of the cage.  Face f
    // is opposite tet vertex f.  This is derived from shared cage face topology
    // and uploaded once for runtime selective seam snapping.
    std::vector<std::array<int, 4>> tetFaceNeighbors;
    MicroMeshSeamStats seamStats;

    // Populated by the copied-face safety audit. The benchmark is affine-only and
    // rejects a scene if any entry is nonzero rather than silently displaying
    // a cracked composite surface.
    std::vector<std::uint8_t> forceDirectSkinningTets;
    std::vector<std::array<int, 2>> unsafeCoincidentCageVertexPairs;

    GltfSkinning::SkinningAsset skinningAsset;
    std::vector<std::vector<GltfSkinning::Influence>> cageVertexInfluences;

    CageAnimation cageAnimation;

    bool hasSkeletalPlayback() const { return skinningAsset.valid() && cageVertexInfluences.size() == restVertices.size(); }
};

TetCageScene loadTetCageScene(
    const std::string& cageObjPath,
    const std::string& fragmentsObjPath,
    const std::string& gltfPath,
    int animationIndex,
    const std::string& cageAnimationPath = std::string(),
    const std::string& reconstructionErrorObjPath = std::string(),
    const StartupProgressCallback& startupProgress = StartupProgressCallback{});

// Builds tet-face adjacency and marks mini-mesh vertices that lie on an actual
// shared border edge. Clipped vertices are geometrically welded inside each
// mini-mesh before boundary extraction. Candidate edges must then (1) lie on
// the serialized augmented plane of a shared tet face, (2) carry the same
// original source-triangle ID on both sides, and (3) overlap as projected line
// segments on that face. The first optional tolerance adds object-space slack
// beyond the automatic float-precision tolerance; the second controls projected
// segment matching relative to the shared-face size.
void buildMicroMeshSeamAdjacency(
    TetCageScene& scene,
    float additionalFaceDistanceTolerance = 0.0f,
    float sharedEdgeRelativeTolerance = 2.0e-4f,
    const StartupProgressCallback& startupProgress = StartupProgressCallback{});

std::string sceneStats(const TetCageScene& scene);

// Returns the current animated/skinned tet-cage vertices. With a GLB/glTF input,
// this skins restVertices from skeleton matrices each frame. Without GLB/glTF,
// it evaluates the optional cage-keyframe file or uses the rest pose.
std::vector<SampleMath::Vec3> sampleCageVertices(const TetCageScene& scene, float timeSeconds);

// Converts a micro-mesh from rest object space into the local coordinate system
// assumed by the tetrahedral instance-transform method: pLocal = pRest - v0Rest.
MicroMesh makeMicroMeshLocalToRestTetV0(const TetCageScene& scene, uint32_t tetIndex);
