// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

/*
Sample app IO declarations.

The API itself does not know about GLB/glTF or OBJ. This layer loads skeletal
assets, builds fixed-stride source influences and sampled bone matrices, and
writes sample outputs.
*/

#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

#include "TetCageAPI.h"

namespace SampleIO
{

// Adapt owned skin/frame fields to shared API preparation without copying mesh
// data. Automatic representation selection is based on matrix content.
struct AnimationInput;
void prepareAutomaticBuildInput(AnimationInput& input,SkinnedTetCageAPI::BuildOptions& options,
    const SkinnedTetCageAPI::BuildConfigurationSearchOptions& search,SkinnedTetCageAPI::SurfaceExclusionInput* exclusions);
struct AutomaticSearchReportInfo
{
    SkinnedTetCageAPI::BuildConfigurationObjective objective = SkinnedTetCageAPI::BuildConfigurationObjective::FirstValid;
    int errorSamplesPerClip = 0;
    std::string errorMetric;
    std::vector<SkinnedTetCageAPI::RuntimePoseInfo> errorPoses;
};
void writeBuildConfigurationSearchJson(const std::filesystem::path& path,
    const SkinnedTetCageAPI::BuildConfigurationSearchResult& search,
    const AutomaticSearchReportInfo* reportInfo = nullptr);

// Builder-side description of the core glTF normal-texture reference chain.
// The matching GLB/glTF remains authoritative at render time; these records are
// retained so the sample can validate material metadata before cage output
// and integrations can inspect resolved paths. Image files are optional for
// cage construction; rendering and package qualification require their bytes.
struct GltfSamplerMetadata
{
    int samplerIndex = -1;
    int magFilter = 9729; // LINEAR glTF default
    int minFilter = 9729; // LINEAR glTF default
    int wrapS = 10497;    // REPEAT glTF default
    int wrapT = 10497;    // REPEAT glTF default
};

struct GltfImageMetadata
{
    int imageIndex = -1;
    std::string name;
    std::string uri;
    std::string mimeType;
    int bufferView = -1;
    bool dataUri = false;
    bool externalFile = false;
    std::filesystem::path resolvedExternalPath;
};

struct GltfTextureMetadata
{
    int textureIndex = -1;
    std::string name;
    int samplerIndex = -1;
    int sourceImageIndex = -1;
};

struct GltfMaterialNormalTextureMetadata
{
    int materialIndex = -1;
    std::string name;
    bool doubleSided = false;
    bool hasNormalTexture = false;
    int textureIndex = -1;
    int texCoord = 0;
    double scale = 1.0;
};

struct GltfNormalTextureAssetMetadata
{
    std::filesystem::path sourceAssetPath;
    bool proceduralNormalTexturesDeclared = false;
    std::vector<GltfSamplerMetadata> samplers;
    std::vector<GltfImageMetadata> images;
    std::vector<GltfTextureMetadata> textures;
    std::vector<GltfMaterialNormalTextureMetadata> materials;
    std::size_t normalMappedMaterialCount = 0;
    std::size_t referencedExternalImageCount = 0;
    std::size_t referencedEmbeddedImageCount = 0;
    std::size_t consistentPositiveTriangleCount = 0;
    std::size_t consistentNegativeTriangleCount = 0;
    std::size_t mixedSignTriangleCount = 0;
};

// Qualification-side inventory of every external file referenced directly by
// glTF buffers[] or images[]. Embedded GLB chunks, bufferView-backed images,
// and data URIs are intentionally absent because their bytes are already
// covered by the primary asset digest. Paths are resolved with strict
// relative-URI rules before qualification records them.
enum class GltfExternalResourceKind
{
    Buffer,
    Image
};

struct GltfExternalResource
{
    GltfExternalResourceKind kind = GltfExternalResourceKind::Buffer;
    int tableIndex = -1;
    std::string uri;
    std::filesystem::path resolvedPath;
};

const char* gltfExternalResourceKindName(GltfExternalResourceKind kind);

std::vector<GltfExternalResource> collectGltfExternalResources(
    const std::filesystem::path& gltfPath);

// Provenance for one triangle in AnimationInput::sourceTriangleIndices.  The
// source triangle index is the zero-based position of this record in
// sourceTriangleProvenance.  The remaining indices address the original GLB
// tables and are serialized to the clipped-fragment OBJ's custom `fm` record.
// Keeping this mapping outside the reusable TetCageAPI lets the header-only API
// stay file-format independent while preserving the material identity needed by
// WorldMotion-style renderers.
struct SourceTriangleProvenance
{
    int sourceMaterialIndex = -1;
    int sourceNodeIndex = -1;
    int sourceMeshIndex = -1;
    int sourcePrimitiveIndex = -1;
    int sourcePrimitiveTriangleIndex = -1;
};


struct AnimationInput
{
    // Bone matrices sampled at animation poses when requested. Layout:
    // boneSkinningMatrices[frame][boneID].
    std::vector<std::vector<SkinnedTetCageAPI::mat4f>> boneSkinningMatrices;

    // One-to-one provenance for the dense runtime samples above. Supplying it
    // turns a failing API frame number into an animation name and time code.
    std::vector<SkinnedTetCageAPI::RuntimePoseInfo> runtimePoseInfo;

    // Nearest ancestor joint in the flattened API bone namespace, or -1 for a
    // root. Required by rest-space skeleton-aware and SkeletonAdaptive modes.
    std::vector<int> boneParentIndices;
    std::vector<std::string> boneNames;

    // Resolved source-bone -> retained cage-domain map. Empty means full
    // skeleton with an identity articulation mapping.
    std::vector<int> skeletonCageBoneRemap;

    // Bind/object-space joint pivots in the flattened API bone namespace.
    // These distinguish deliberate joint hubs from generic mixed-domain tets.
    std::vector<SkinnedTetCageAPI::vec3f> boneBindJointPositions;

    // Bind-coordinate source surface and fixed-stride skinning data. Skinned
    // primitives retain authored POSITION values; rigid node offsets are baked
    // into the same bind coordinates with one positive bone weight per vertex.
    // Original skin IDs are preserved; independent rigid nodes append helpers.
    std::vector<SkinnedTetCageAPI::vec3f> sourceBindVertices;
    std::vector<int> sourceTriangleIndices;
    std::vector<SourceTriangleProvenance> sourceTriangleProvenance;

    // One value per source triangle. +1/-1 means all three ORIGINAL glTF
    // TANGENT.w values share that sign. Zero means absent, mixed, or otherwise
    // undefined. This classification deliberately never uses clipped or
    // interpolated tangent values; the fragment writer emits it as `tf`.
    std::vector<int> sourceTriangleTangentFrameSigns;

    // Parsed and validated normalTexture -> texture -> image/sampler metadata.
    // External image paths may refer to absent files; cage building uses no pixels.
    // The original asset is still the material authority selected by each
    // fragment OBJ `fm` record.
    GltfNormalTextureAssetMetadata normalTextureAssets;
    int sourceBoneInfluenceCount = 4;
    std::vector<int> sourceBoneIDs;
    std::vector<float> sourceBoneWeights;

    // Generic source attributes forwarded through per-tet clipping.
    std::vector<SkinnedTetCageAPI::VertexAttribute> sourceAttributes;
    SkinnedTetCageAPI::SkinningBindTransform skinningBindTransform;
};

// Runtime sampling density; construction always uses the source rest surface.
struct RuntimeSamplingRequest
{
    int runtimeKeyIntervalSubdivisions = 1;
    int uniformSampleCount = 0; // temporary test adapter: evenly spaced times over each clip
};

AnimationInput loadAnimationInput(
    const std::filesystem::path& gltfPath,
    bool buildBoneSkinningMatrices,
    int threadCount = 0,
    const RuntimeSamplingRequest& runtimeSampling = {});

SkinnedTetCageAPI::BuildInput makeBuildInput(const AnimationInput& input);
// Exact decimal round trip of original-bind float matrices and pose metadata.
// Palette names/parents must match the loaded source; a bad bank leaves input unchanged.
void readRuntimePoseBank(const std::filesystem::path& path, AnimationInput& input);
void writeRuntimePoseBank(const std::filesystem::path& path, const AnimationInput& input);
void normalizeSkinningBindSpace(AnimationInput& input,
    SkinnedTetCageAPI::SurfaceExclusionInput* exclusions = nullptr);
SkinnedTetCageAPI::PoseFeedbackInput makePoseFeedbackInput(
    const std::filesystem::path& gltfPath,std::size_t validationSamplesPerClip);
// Reuses the API's exact feedback validator with a frozen build transaction and
// zero rebuild/addition budget. Fitting and feedback times are excluded.
SkinnedTetCageAPI::PoseFeedbackStats validateOriginalPoseHoldout(
    const std::filesystem::path& gltfPath,
    SkinnedTetCageAPI::BuildInput& input,SkinnedTetCageAPI::BuildResult& result,
    const SkinnedTetCageAPI::BuildOptions& options,
    std::size_t feedbackSamplesPerClip,std::size_t holdoutSamplesPerClip);
void writePoseQualityJson(const std::filesystem::path& path,
    const SkinnedTetCageAPI::PoseFeedbackStats& feedback,
    const SkinnedTetCageAPI::PoseFeedbackStats& holdout);

struct SkeletonCageLodRemapStats
{
    int level = 0;
    std::size_t boneCount = 0;
    std::size_t collapsedBoneCount = 0;
    std::size_t namedFingerBoneCount = 0;
    std::size_t areaFallbackRootCount = 0;
    std::size_t explicitPreserveCount = 0;
    std::size_t explicitCollapseRootCount = 0;
};

// Builds a deterministic ancestor-only remap for the selected cage LOD. Bone
// selectors accept a zero-based API bone ID or a unique case-insensitive name.
// Explicit collapse is applied before explicit preserve, so preservation wins.
std::vector<int> buildSkeletonCageLodBoneRemap(
    const AnimationInput& input,
    int lodLevel,
    double smallBranchAreaFraction,
    const std::vector<std::string>& preserveBones,
    const std::vector<std::string>& collapseBones,
    SkeletonCageLodRemapStats* stats = nullptr);


// Writes sampled quality for the selected LBS/DQS model, retaining original
// source-triangle IDs and whole-triangle direct-skinning reasons.
void writeSkeletonAdaptiveQualityJson(
    const std::filesystem::path& path,
    const SkinnedTetCageAPI::BuildResult& result,
    const std::vector<SourceTriangleProvenance>& sourceTriangleProvenance);

void writeRawTetCageObj(
    const std::filesystem::path& path,
    const std::vector<SkinnedTetCageAPI::vec3f>& vertices,
    const std::vector<int>& tetIndices,
    bool writeEdges);

// Main cage OBJ. In addition to standard v/f/l records and custom t/vw records,
// it may emit one direct-error `te` record per tetrahedron. An animation-
// reference BuildResult adds a complete indexed `rv` affine-reference stream
// while `v` remains the skinning control. Skeleton-aware output also records per-tet `sdt`
// domain/role metadata and `srv` all-frame validity/repair evidence. Cage-LOD
// output adds the resolved `sbr` bone map and complete per-tet `sld` direct
// fallback mask. DQS output adds one `skm` model record, one positive `dqmin`
// cancellation threshold, and a complete indexed `dqr` reference-bone table.
// SkeletonAdaptive adds complete indexed `saq` quality reasons, permits explicit
// static `vw` rows, and retains sourceBoneCount for saved DQS references that
// were pruned out of every live positive-weight row.
// Separated results preserve region IDs, split-root lineage, and full-face cut
// metadata.
void writeTetObj(
    const std::filesystem::path& path,
    const std::vector<SkinnedTetCageAPI::vec3f>& vertices,
    const std::vector<int>& tetIndices,
    const std::vector<int>& tetBoneOffsets,
    const std::vector<int>& tetBoneIDs,
    const std::vector<float>& tetBoneWeights,
    const std::vector<float>& tetReconstructionRmsErrors,
    bool writeTetReconstructionErrors,
    bool writeEdges,
    const SkinnedTetCageAPI::BuildResult* deformationRegionMetadata = nullptr);

void writeReconstructionErrorColoredTetObj(
    const std::filesystem::path& path,
    const std::vector<SkinnedTetCageAPI::vec3f>& vertices,
    const std::vector<int>& tetIndices,
    const std::vector<float>& tetReconstructionRmsErrors,
    double explicitColorMax);

// Writes the non-augmented clipped source surface colored by either per-vertex
// maximum error over frames or RMS error over frames. Exact values are retained
// in custom `ve` records.
void writeReconstructionErrorSurfaceColoredObj(
    const std::filesystem::path& path,
    const SkinnedTetCageAPI::ReconstructionErrorSurface& surface,
    bool useRms,
    double explicitColorMax);

// Writes grouped mini-mesh geometry, clipped skinning `vw` records, and one
// sample-side `st` and `tf` record per emitted triangle. `st` preserves the original
// source-triangle ID so the DXR sample can identify actual shared cross-tet
// border edges without making the reusable API depend on OBJ. `tf` preserves
// the source triangle's original, non-interpolated tangent handedness status
// (+1, -1, or 0 for mixed/undefined). The clipping
// offset is emitted as a comment so the sample loader can classify boundaries
// against the exact augmented tet-face planes used by this build. For the
// skeleton-aware mode, `v` is reference geometry and complete indexed `bp`
// records retain the corresponding bind-space direct-skinning inputs.
// SkeletonAdaptive adds complete emitted-triangle `saf` reasons for either
// LBS or DQS and preserves explicit static (zero-weight) fragment rows.
void writeClippedTetSurfaceObj(
    const std::filesystem::path& path,
    const std::vector<SkinnedTetCageAPI::ClippedTetSurfaceMesh>& meshes,
    const std::vector<SourceTriangleProvenance>& sourceTriangleProvenance,
    const std::vector<int>& sourceTriangleTangentFrameSigns,
    double clippedSurfacePlaneOffset,
    const SkinnedTetCageAPI::SkeletonAdaptiveQualityResult* adaptiveQuality = nullptr,
    const SkinnedTetCageAPI::SkinningBindTransform* binding = nullptr);

// Overload without a qualification table. Emits tf status 0 for every source face.
void writeClippedTetSurfaceObj(
    const std::filesystem::path& path,
    const std::vector<SkinnedTetCageAPI::ClippedTetSurfaceMesh>& meshes,
    const std::vector<SourceTriangleProvenance>& sourceTriangleProvenance,
    double clippedSurfacePlaneOffset);

void writeSurfaceExclusionBindings(
    const std::filesystem::path& path,
    const SkinnedTetCageAPI::SurfaceExclusionResult& exclusion);

} // namespace SampleIO
