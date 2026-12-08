// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// CPU scene contract between file loading and rendering. It keeps tet ownership,
// mini-mesh provenance, skinning, material/tangent data, reconstruction errors,
// actual continuation masks, and copied-face direct-render safety state explicit
// so a renderer backend never has to infer semantic ownership from draw order.

#pragma once

#include "GltfSkinning.h"
#include "../../utilities/MeshBoundary.h"
#include "MathUtil.h"
#include "StartupProgress.h"
#include "TetCageUpdateRuntimeContract.h"
#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>


struct FragmentTriangleProvenance
{
    int sourceTriangleIndex = -1;
    int sourceMaterialIndex = -1;
    int sourceNodeIndex = -1;
    int sourceMeshIndex = -1;
    int sourcePrimitiveIndex = -1;
    int sourcePrimitiveTriangleIndex = -1;
};

struct FragmentVertexAttribute
{
    std::string name;
    int componentCount = 0;
    std::vector<float> values;
};

using Tet = sample_utilities::geometry::Tet;
using Triangle = sample_utilities::geometry::Triangle;

struct MicroMesh
{
    // Fragment positions from OBJ `v`, in the affine basis's object space.
    // Builder-produced fragments use rest positions.
    std::vector<SampleMath::Vec3> vertices;

    // Per-vertex authored normals from the clipped fragment OBJ. Missing
    // normals are reconstructed geometrically. Direct rendering skins these
    // directions; affine shading can derive its frame from BLAS geometry.
    std::vector<SampleMath::Vec3> normals;

    // Clipped COLOR_0 modulation exported as custom `vc` records. Missing
    // values default to white, leaving the glTF material factor unchanged.
    std::vector<SampleMath::Vec3> colors;

    // Retained material-compatible vertex streams. Normal-mapped materials use
    // TEXCOORD_0 plus bind-authored tangent.xyz after the direct LBS/DQS path.
    // Static BLAS shading can derive a geometric frame from its triangles.
    // Presence bits distinguish authored zero values from safe defaults.
    std::vector<std::array<float, 2>> texcoords;
    std::vector<std::array<float, 4>> tangents;
    std::vector<std::uint8_t> hasExplicitTexcoord;
    std::vector<std::uint8_t> hasExplicitTangent;
    std::vector<FragmentVertexAttribute> attributes;

    // Per-local-vertex clipped bone influences from custom vw records emitted
    // by SkinnedTetCageBuilder.  If absent, the loader falls back to bone 0 with
    // weight 1 so that non-skeletal/simple examples still render.
    std::vector<std::vector<GltfSkinning::Influence>> vertexInfluences;

    // True only when every referenced clipped OBJ position supplied an
    // explicit vw/bw/skin record. Ordinary affine rendering uses the
    // bone-0 fallback, but the copied-surface defense requires real fragment
    // weights before it can safely mark a tet direct above slider zero.
    bool hasCompleteExplicitVertexInfluences = true;

    std::vector<Triangle> triangles;

    // One original raw source-triangle ID per emitted mini-mesh triangle. The
    // builder sample writes this sample-side metadata as `st` records; a
    // contract-only file can supply the same ID as fm.sourceTriangleIndex.
    // It lets either renderer distinguish an actual cross-tet continuation of
    // the same clipped source triangle from unrelated border geometry on the
    // same tet face. If neither source exists, the triangle still renders but
    // does not participate in selective seam matching.
    std::vector<int> sourceTriangleForTriangle;
    bool hasAdaptiveQuality = false;
    std::vector<std::uint8_t> adaptiveTriangleReasons; // saf: one entry per triangle

    // One `fm` record per face when material provenance is available. Missing
    // or malformed records retain the all-(-1) fallback, which a renderer maps
    // to its white, nonmetallic, rough, diffuse-only material.
    std::vector<FragmentTriangleProvenance> triangleProvenance;

    // Per clipped triangle tangent-handedness qualification. +1/-1 is an
    // agreed source TANGENT.w sign. Zero requests the guide section 7.2
    // geometric UV-frame fallback. An explicit zero `tf` is
    // authoritative; explicit +/- is cross-checked against all clipped corner
    // signs. Without tf, only unanimous unit signs use the exported frame.
    std::vector<std::int8_t> tangentFrameStatus;

    // Four-bit mask per local render vertex. Bit f means the vertex belongs to
    // an actual clipped-surface boundary edge that continues through tet face f
    // into the neighboring mini-mesh. Face f is opposite cage-tet vertex f.
    // The loader may geometrically weld reference positions to classify an
    // endpoint, but it marks every represented render vertex without merging
    // topology or attributes. At runtime a direct vertex with this bit is
    // overwritten by its tet-affine current/previous position only if the
    // connected neighbor's final mode is affine. Direct/direct stays skinned;
    // an exterior or merely coincident edge never receives a bit.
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

    // A deformation-region split can replace one or more vertices of a
    // split tet face with distinct indices at the same rest-space
    // positions.  Such a copied interface is intentional only when no source
    // surface crosses it.  The loader geometrically welds cage-face corners and
    // uses matching source-triangle border segments to detect copied interfaces
    // that cut the visible composite surface.
    std::size_t coincidentCopiedFacePairCount = 0;
    std::size_t unsafeVisibleSurfaceInterfaceCount = 0;
    std::size_t unsafeMatchedSegmentPairCount = 0;
    std::size_t conservativelyForcedUnclassifiedInterfaceCount = 0;
    std::size_t forcedDirectTetCount = 0;

    // Bone-weight diagnostics cover distinct cage indices at corresponding
    // corners of unsafe copied faces.  The mismatch is total-variation distance
    // (half the L1 distance) between normalized bone-weight distributions, so
    // it lies in [0,1].
    std::size_t unsafeCoincidentCageVertexPairCount = 0;
    std::size_t unsafeCoincidentCageVertexPairMismatchCount = 0;
    float maximumBoneWeightTotalVariationMismatch = 0.0f;

    std::size_t normalMappedTriangleCount = 0;
    std::size_t geometricTangentFallbackTriangleCount = 0;
};

struct TetCageScene
{
    // Rest-space skinning-source control points from OBJ `v` records.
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

    // Exact outward offset used to create augmented clipped fragments. The
    // sample builder serializes this optional value in the fragment OBJ; a
    // contract-only file can omit it and use the zero/exact-plane default. It
    // is used only by the sample loader's shared-edge classifier and is not
    // part of the reusable TetCageAPI data model.
    float clippedSurfacePlaneOffset = 0.0f;

    // Neighbor across each tet face, or -1 at the outside of the cage.  Face f
    // is opposite tet vertex f.  This is derived from shared cage face topology
    // and uploaded once for runtime selective seam snapping.
    std::vector<std::array<int, 4>> tetFaceNeighbors;
    MicroMeshSeamStats seamStats;

    // One byte per tet. A nonzero entry means a geometrically copied cage face
    // was found to carry a continuing source-surface segment. Affine transforms
    // on the two independently weighted cage copies are not watertight, so the
    // skinned viewer always selects its directly skinned dynamic mini-mesh BLAS
    // for both sides, independently of the user reconstruction-error threshold.
    std::vector<std::uint8_t> forceDirectSkinningTets;

    bool hasAdaptiveQuality = false;
    std::vector<std::uint8_t> adaptiveTetReasons; // complete saq table, final cage IDs
    std::vector<std::uint8_t> adaptiveDirectRequiredTets; // whole-mini-mesh routing and copied-face closure
    std::size_t adaptiveDirectRequiredTetCount = 0;

    // Complete `sld` table emitted by a skeleton cage-LOD build. These flags
    // are ORed into forceDirectSkinningTets after copied-face auditing. They
    // remain separately counted so startup/UI diagnostics do not mislabel a
    // deliberate LOD fallback as a copied-surface defect.
    bool hasSkeletonCageLod = false;
    std::vector<std::uint8_t> cageLodDirectRequiredTets;
    std::size_t cageLodDirectRequiredTetCount = 0u;
    std::size_t combinedForcedDirectTetCount = 0u;

    // Deduplicated pairs of distinct, coincident cage-vertex indices on unsafe
    // copied interfaces. Retained only for deterministic startup diagnostics.
    std::vector<std::array<int, 2>> unsafeCoincidentCageVertexPairs;

    sample_utilities::SkinningBinding skinningBinding;
    GltfSkinning::SkinningAsset skinningAsset;
    GltfSkinning::MaterialAsset keyframeMaterials;
    const GltfSkinning::MaterialAsset& materialAsset() const
    {
        return keyframeMaterials.sourcePath().empty()
            ? static_cast<const GltfSkinning::MaterialAsset&>(skinningAsset)
            : keyframeMaterials;
    }
    std::vector<std::vector<GltfSkinning::Influence>> cageVertexInfluences;

    // Runtime skinning contract serialized by the cage writer. An absent
    // model tag selects LBS. DQS files carry a positive cancellation threshold and
    // exactly one stable hemisphere-reference bone per cage vertex.
    tet_cage_sample::RuntimeSkinningModel skinningModel =
        tet_cage_sample::RuntimeSkinningModel::LinearBlend;
    float minimumDqRealNorm = 0.0f;
    std::vector<std::uint32_t> cageVertexDqReferenceBones;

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
    const StartupProgressCallback& progress = {},
    GltfSkinning::AssetLoadPolicy assetPolicy = GltfSkinning::AssetLoadPolicy::Dxr,
    bool allowMissingTextures = false);

// Builds reciprocal tet-face adjacency and marks only real clipped-surface
// continuations. Reference positions are geometrically welded inside each
// mini-mesh for boundary classification only. A candidate must then (1) lie on
// the serialized augmented plane of a shared tet face, (2) carry the same
// original source-triangle ID on both sides, and (3) have positive projected
// segment overlap in one shared-face frame; one-long-to-several-short matches
// are allowed. These conditions prevent cage adjacency or coincident limbs from
// creating a false snap. The first optional tolerance adds object-space slack
// beyond the automatic float-precision tolerance; the second controls projected
// segment matching relative to the shared-face size. See
// docs/SkinnedHybridBorderSnapping.md for the runtime half of the contract.
void buildMicroMeshSeamAdjacency(
    TetCageScene& scene,
    float additionalFaceDistanceTolerance = 0.0f,
    float sharedEdgeRelativeTolerance = 2.0e-4f,
    const StartupProgressCallback& progress = {});

// Validates the clipped vt/tg contract for triangles whose resolved GLB
// material has normalTexture. An explicit +/- tf requires matching unit corner
// signs; tf=0 is an authoritative geometric-frame fallback. Without tf, only
// unanimous unit signs use the exported frame and every other finite pattern
// falls back geometrically. Triangles without a normal map remain unchanged.
void validateNormalMappedFragmentContract(
    TetCageScene& scene,
    const StartupProgressCallback& progress = {});

std::string sceneStats(const TetCageScene& scene);

// Returns the current animated/skinned tet-cage vertices. With a GLB/glTF input,
// this skins restVertices from skeleton matrices each frame. Without GLB/glTF,
// it evaluates the optional cage-keyframe file or uses the rest pose.
std::vector<SampleMath::Vec3> sampleCageVertices(const TetCageScene& scene, float timeSeconds);

// Converts a mini-mesh from reference object space into the local coordinate
// system assumed by the tetrahedral instance transform:
// pLocal = pReference - v0Reference. Direct upload uses unlocalized skinning
// points from the original world-space rest mini-mesh.
MicroMesh makeMicroMeshLocalToReferenceTetV0(
    const TetCageScene& scene,
    uint32_t tetIndex);

inline const std::vector<SampleMath::Vec3>& cageReferenceVertices(const TetCageScene& scene)
{
    return scene.restVertices;
}

// Use on world-space mini-meshes, before conversion to tet-local BLAS positions.
inline const std::vector<SampleMath::Vec3>& microMeshSkinningVertices(const MicroMesh& mesh)
{
    return mesh.vertices;
}
