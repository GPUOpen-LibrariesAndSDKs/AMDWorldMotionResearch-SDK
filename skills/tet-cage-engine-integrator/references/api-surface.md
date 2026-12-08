# TetCageAPI public surface

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

## Exact indexed vertex packing

`TetCageAPI::vertex_reuse` exposes `ExactVertexRemap`, `makeExactVertexRemap`,
`compactExactVertexTuples`, `exactFloatWord` and `hashExactWord` from Base.
Hash/equality callbacks receive original indices. Compare complete payloads,
including attributes, ownership and deformation bindings; equal payloads must
hash equally. Hash collisions still require equality. Remap indices through
`oldToNew`, then compact each parallel array using the ascending `first`
representatives and its positive tuple stride. Keep inputs immutable while
building the map. This is exact reuse, with no tolerance weld or averaging.

## Automatic original-pose feedback and uniform scale

The active header adds `SkinningModel::DualQuaternionUniformScale`, explicit
`normalizeSkinningBindSpace` and `applySkinningBindTransformToFrame`, and
`buildTetCageWithPoseFeedback`. Read the skinned builder README's DQS/bind/feedback
section for ownership, strict limits, serialized binding and supported transforms.
Use the callback overload to validate the complete native GPU transaction.
Never substitute animation edits for sampling original poses. Matrix-SRV DXR
and Vulkan playback consume the same normalized binding/model metadata.

`buildTetCageAutomatically`, `BuildConfigurationSearchOptions`,
`BuildConfigurationSearchResult` and typed `BuildConfigurationError` add bounded
configuration search over the existing numerical builders. Preserve the
requested mode/preset/model/backend, strict floors and hard resource limits.
See [automatic configuration](skinned.md#automatic-configuration); selection,
independent holdouts and application error measurements have separate roles.

## Contents

1. Feature selection
2. Static/keyframe API
3. Skinned API
4. Ownership and errors
5. Records to avoid
6. CMake targets

## 1. Feature selection

Use the current shared `include/TetCageAPI.h`.

```cpp
TETCAGEAPI_ENABLE_STATIC_KEYFRAME
TETCAGEAPI_ENABLE_SKINNED
TETCAGEAPI_ENABLE_OMM
D3D12_GPU_SUPPORT
```

Defining none of the three `TETCAGEAPI_ENABLE_*` macros enables only the static/keyframe module. Define `TETCAGEAPI_ENABLE_SKINNED` and `TETCAGEAPI_ENABLE_OMM` explicitly when required. Prefer explicit selection in engine targets and keep the same values in every translation unit of one binary.

## 2. Static/keyframe API

Primary records:

```cpp
TetCageAPI::TriangleMesh
TetCageAPI::VertexAttribute
TetCageAPI::CageBuildOptions
TetCageAPI::CageBuildResult
TetCageAPI::KeyframeMeshSequence
TetCageAPI::AdaptiveKeyframeRefinementOptions
TetCageAPI::AdaptiveKeyframeRefinementPass
TetCageAPI::AdaptiveKeyframeRefinementResult
TetCageAPI::AdaptiveKeyframeRefinementStop
TetCageAPI::AdaptiveKeyframeRefinementEvent
TetCageAPI::TetCageMesh
TetCageAPI::CageBinding
TetCageAPI::ClipOptions
TetCageAPI::EmbeddedTetSurface
TetCageAPI::CageOptimizationOptions
TetCageAPI::DeformationRegionSeparationOptions
TetCageAPI::DeformationRegionSeparationStats
TetCageAPI::DeformationRegionCutFace
```

Primary calls:

```cpp
TetCageAPI::buildCage(...)
TetCageAPI::buildBindingsForCage(...)
TetCageAPI::deformCageVertices(...)
TetCageAPI::deformCageVerticesForKeyframes(...)
TetCageAPI::clipSurfaceToAugmentedTets(...)
TetCageAPI::buildEmbeddedSurfaceSamples(...)
TetCageAPI::computeEmbeddedSurfaceDistanceStats(...)
TetCageAPI::computeEmbeddedSurfacePerTetDistanceStats(...)
TetCageAPI::refineCageBySplittingTets(...)
TetCageAPI::refineCageForKeyframes(...)
TetCageAPI::mergeEmbeddedSurfacePerTetDistanceStats(...)
TetCageAPI::separateDeformingRegionsForKeyframes(...)
TetCageAPI::optimizeCageForKeyframe(...)
TetCageAPI::computeAnimatedTetQualityStats(...)
```

Canonical enum spellings are `BindingMode::Pca` and `SingleTetConstructionMethod::{Sphere,Pca,Optimize}`. Static single-tet builds use `CageBuildOptions::singleTet.constrainBaseFaceToMinimumYPlane`; skinned builds use `BuildOptions::topology.singleTet.constrainBaseFaceToMinimumYPlane`.

`CageBinding` is public/serializable and contains a `TriangleFrameBinding` fallback plus optional `PcaFrameBinding` data.

## 3. Skinned API

Primary records:

```cpp
SkinnedTetCageAPI::BuildInput
SkinnedTetCageAPI::BuildOptions
SkinnedTetCageAPI::BuildResult
SkinnedTetCageAPI::SkeletonAdaptiveSelectionOptions
SkinnedTetCageAPI::SkeletonAdaptivePrioritizedBuildResult
SkinnedTetCageAPI::SkeletonAdaptiveObjective
SkinnedTetCageAPI::SkeletonConstructionPolicies
SkinnedTetCageAPI::SkeletonConstructionPreset
SkinnedTetCageAPI::SkeletonAdaptiveStats // current construction, coverage and runtime statistics
SkinnedTetCageAPI::SurfaceExclusionInput
SkinnedTetCageAPI::SurfaceExclusionResult
SkinnedTetCageAPI::ReconstructionErrorStats
SkinnedTetCageAPI::ReconstructionErrorSurface
SkinnedTetCageAPI::TetReconstructionRmsSummary
SkinnedTetCageAPI::TetReconstructionRmsComparison
```

Grouped options:

```cpp
BuildOptions::topology       // mode, exact XYZ initial grid, padding, single-tet settings
BuildOptions::refinement     // pass count, split size, max-frame RMS threshold
BuildOptions::cleanup        // snap and degenerate-tet cleanup
BuildOptions::skeletonAdaptive // rest-space LBS/DQS conforming construction and quality policy
BuildOptions::deformationRegionSeparation // opt-in close-region topology repair
BuildOptions::compaction     // safe free-boundary-vertex movement
BuildOptions::skinning       // deterministic cage-weight initialization
BuildOptions::optimization   // optional Adam skin-weight optimization
BuildOptions::diagnostics    // final direct-error computation
BuildOptions::opacityMicromaps // OMM-enabled configurations only
BuildOptions::execution      // thread count and progress logging
```

Primary calls:

```cpp
SkinnedTetCageAPI::applySkeletonConstructionPreset(...)
SkinnedTetCageAPI::applySkeletonConstructionPolicies(...)
SkinnedTetCageAPI::resolveSkeletonConstructionPolicies(...)
SkinnedTetCageAPI::buildTetCage(...)
SkinnedTetCageAPI::buildTetCageWithPriorities(...)
SkinnedTetCageAPI::selectSkeletonAdaptiveCandidate(...)
SkinnedTetCageAPI::expandVertexRegionSourceVertexDomains(...)
SkinnedTetCageAPI::computeTetReconstructionRmsErrors(...)
SkinnedTetCageAPI::computeTetReconstructionRmsErrorsWithSummary(...)
SkinnedTetCageAPI::computeTetReconstructionRmsComparison(...)
SkinnedTetCageAPI::writeTetReconstructionRmsSummary(...)
SkinnedTetCageAPI::computeReconstructionErrorSurface(...)
SkinnedTetCageAPI::evaluateTetPointBinding(...)
SkinnedTetCageAPI::evaluateTetBarycentricPoint(...)
```

Adaptive skinned refinement is driven by maximum per-frame, area-weighted RMS position residual. Do not add stretch, bend, or curvature score paths.

All builders consume rest positions for cage and clipped geometry.

Use `applySkeletonConstructionPreset(options, SkeletonConstructionPreset::Aware)`
to select the aware SkeletonAdaptive quality policy. Supply the complete
hierarchy and every intended runtime frame; rest joint pivots and frame
name/time metadata are recommended. Adaptive construction retains full source
influences, distinct source-dominant bone coverage, parent/child continuity,
branch separation and bounded weight-field repair. Rest and supplied runtime
tets must satisfy the configured volume/shape floors. Single-tet topology,
independent region separation and public compaction cannot be combined with
SkeletonAdaptive. CPU and sample D3D12 Adam are supported.

`result.tetVertices` and clipped `vertices` are rest positions for both affine
geometry and direct skinning. Preserve skeleton domain/collar/role metadata,
`skeletonAdaptiveStats` coverage and `skeletonAdaptiveQuality` per-tet runtime
quality/fallback diagnostics. `skinningBoneCount` retains the runtime namespace even
when a DQS hemisphere reference no longer has positive weight. Preserve those
reference rows and their normalization threshold. After external weight edits,
call `repairSkeletonAwareRuntimeValidity` before scoring/export.

An ancestor-only `BuildInput::skeletonCageBoneRemap` coarsens cage domains and influences
while clipping and original source/fragment influences remain unchanged.
Preserve `BuildResult::sourceBoneToCageBone` and `BuildResult::tetSkeletonLodDirectRequired` with its
configured neighbor halo. These serialize as `sbr`/`sld`; current writers emit
rest `v` positions for affine placement and direct skinning.

When separation runs, preserve the complete safety metadata, not just global
region labels. Static/keyframe output includes:

```cpp
CageBuildResult::tetDeformationRegion
CageBuildResult::vertexDeformationRegion
CageBuildResult::vertexDeformationSplitRoot
CageBuildResult::deformationRegionCutFaces
TetCageMesh::vertexSourceTriangleOffsets
TetCageMesh::vertexSourceTriangleIndices
TetCageMesh::tetSourceTriangleOffsets
TetCageMesh::tetSourceTriangleIndices
TetCageMesh::tetClippingSourceTriangleOffsets
TetCageMesh::tetClippingSourceTriangleIndices
TetCageMesh::deformationRegionVertexSplitRoot
TetCageMesh::deformationRegionCutFaces
```

Skinned `BuildResult` includes the corresponding diagnostic labels,
`vertexDeformationSplitRoot`, `deformationRegionCutFaces`, per-tet
`tetRegionClippingSourceTriangleOffsets` and
`tetRegionClippingSourceTriangleIndices`, and per-vertex
`vertexRegionSourceVertexOffsets` and `vertexRegionSourceVertexIndices`.
External nearest-source initializer hosts should use and expand the latter
with
`expandVertexRegionSourceVertexDomains(...)`.

Global region labels are deterministic vertex-connected component IDs for one
build only. They are not clipping domains. The per-tet clipping CSR is exact
positive-area ownership plus one current full-index-shared face-neighbor halo;
it is non-transitive and does not cross a copied cut face.

## 4. Ownership and errors

External optimizer preparation lives in `SkinnedTetCageAPI::external`:
`OptimizationMesh`, `OptimizationSamples`, `DualQuaternionFrames`, portable
sample/range/priority helpers, ordinary sparse checkpoint policy,
`AdaptiveGpuOptimizationSession` and `buildWithExternalOptimizerRefinement`.
The optional D3D12 packers accept the opaque sample and DQS handles. Session
input/seed/options are borrowed until its single final install; keep them alive
and unchanged. Its mesh/DQS views cannot outlive the session. Owned mesh/DQS
handle copies share immutable preparation. The sample adapter uses no API
private types, and remains responsible for device work and synchronization.

Public calls are synchronous. Inputs and non-owning views stay valid for the call. Results own their vector-backed output. OMM views and D3D12 pointers remain caller-owned.

Calls can throw `std::runtime_error`; allocation can throw `std::bad_alloc`. Worker exceptions are forwarded to the caller.

Thread count convention: `0` automatic, `1` serial, `N` at most `N` workers.

## 5. Records to avoid

Never depend on:

```cpp
TetCageAPI::detail
TetCageAPI::skinned::detail
SkinnedTetCageAPI::detail
```

Do not copy sample OBJ/glTF parser structs into the engine-facing API. Do not create project-local copies of `TetCageAPI.h`.

## 6. CMake targets

The bundled CMake package maps workflow selection to interface targets:

```cmake
TetCage::Static
TetCage::Skinned
TetCage::StaticOmm
TetCage::SkinnedOmm
TetCage::All
TetCage::AllOmm
TetCage::BuilderD3D12  # Windows only
```

Prefer these targets over manually repeating feature definitions. `TetCage::Header` is the shared base dependency; linked alone it follows the header's implicit static/keyframe default. Prefer a workflow target.

## SkeletonAdaptive integration

`TetCageMode::SkeletonAdaptive` is a separate rest-space LBS/DQS build mode.

DQS selection uses `optimization.skinningModel = SkinningModel::DualQuaternionRigid`
or `--skinning-model dqs` with `--tet-mode skeleton-adaptive`. Source samples,
control cells, refinement, domain copies, fold repair, star fitting and final
quality all use the selected model. DQS requires finite proper rotation and
translation matrices for every sampled bone; scale, shear and reflections are
rejected even if `rejectNonRigidMatrices` is false. The CLI also requires
`--dq-rigidity-tolerance <= 1e-3` to match DXR playback. Sample additional poses
when interpolation between authored keys matters.

Each bound DQS cage corner selects a deterministic dominant reference bone and
keeps that hemisphere reference through repair and fitting, including when its
weight is later pruned. Preserve the complete
`skeletonAwareDqsMetadata.vertexReferenceBones` table and its normalization
threshold. `SkeletonAdaptiveStats::sourceBoneCount` retains the original bone
namespace for export; a saved reference need not have positive weight in a row.
Explicit static domains keep zero-weight rows and use identity skinning in DXR.
Cancelling initial blends fail explicitly; cancelling repair/fitting proposals
are rejected without installing a partial field. The mode retains its own CPU
construction solver, with optional constrained CPU Adam. D3D12 Adam and post-optimizer topology retries are supported.

The sampled reason tables are model-specific: DQS quality must be evaluated with
DQS playback. `SkinnedTetCageDXRSample` supports LBS/DQS adaptive cages with
mandatory direct routing and explicit static rows. `SkinnedTetCageVulkanRTSample`
supports LBS/DQS affine playback only when all reason bits are zero and every
cage row has positive mass. The current `HybridRasterDXRTetCageSample` uses LBS
for skeletal updates; use skinned DXR or skinned Vulkan for DQS assets.

Supply the bone hierarchy and sampled skinning matrices. Domain separation,
corner cutting, fold repair and fidelity star fitting are independent switches.
Preserve confined source-candidate rows and split vertex IDs when reprocessing
the result; position-only rebinding can join separated skeleton branches again.
Source and cage influence capacities are independent and configurable. Binding
and playback do not introduce a fixed four-, eight-, or twelve-bone limit.

`BuildResult::skeletonAdaptiveQuality` contains sampled reason bits: 1 for
nonpositive volume, 2 for insufficient normal transport, 4 for a configured
volume-ratio floor and 8 for a configured shape floor. `ReportOnly`
returns diagnostics, `RequirePositiveVolume` requires positive sampled volume,
`RequireVolumeRatioAndShape` enforces configured volume/shape floors, and
`RequireNormalTransport` also enforces the configured minimum singular value.
All strict policies honor explicitly configured floors. Requirements cover supplied poses; they do not bound unsampled times.

Builder OBJ pairs carry `saq_version 1`, complete indexed cage `saq` records,
and complete emitted-triangle `saf` records. JSON export is optional. Preserve
matching source IDs, reason bytes, original skin, cage weights and fragment
weights. Recompute reasons after changing geometry, weights, poses or thresholds.

The skinned DXR viewer promotes a whole mini-mesh when its tet or any fragment
requires direct skinning. Reasons are unioned over every fragment of an original
triangle, so healthy owners can also be promoted. It renders the exported
fragments through its existing dynamic BLAS path and does not add a second
whole-source-triangle draw. Keep original reason bytes separate from the
expanded routing mask. At slider zero, adaptive requirements stay direct;
optional selectors suspend. If adaptive fallback is present, the combined
copied-face/LOD forced set also stays direct at zero. Use the final mode for
skinning, BLAS updates, TLAS selection, border snapping, normals and motion.
The private GPU error-buffer marker is -1 for mandatory rows; +INF remains an
optional forced marker. Original `te` scores and the constant/root ABI stay fixed.

Direct-required playback needs the matching skinned source asset and complete
explicit fragment weights. Adaptive cage rows must also be explicit. Positive-weight
influences must address bones in the loaded skin. DXR explicit zero-weight rows remain
static. Direct skinning cannot fix an authored source collapse or reflection.
Mixed direct/affine border vertices keep the existing cage-continuation snap;
direct/direct boundaries stay directly skinned.

The Vulkan and raster/DXR hybrid tet consumers are affine-only. They accept
matching complete all-zero reason tables and reject nonzero requirements.
Animated adaptive playback also needs complete explicit positive cage rows;
use skinned DXR for static rows. Strict normal-quality construction can produce
an affine-only input when the cage meets the configured sampled criterion.

## Reconstruction budgets

All current skinned modes share relative-error diagnostics and sparse-output
scoring. CPU and sample-side GPU stopping/retries follow the
[builder budget contract](../../../SkinnedTetCageBuilder/README.md#shared-bounding-box-relative-reconstruction-error).
SingleTetrahedron cannot add topology; both skeleton presets use adaptive retries.

## Optional original-triangle barycentrics

The static and skinned APIs can return a 2D source correspondence for every
clipped vertex, independently of OMM. It is disabled by default:

```cpp
// Static/keyframe clipping:
TetCageAPI::ClipOptions clipOptions;
clipOptions.outputSourceTriangleBarycentrics2D = true;

// Skinned construction, including SkeletonAdaptive and skeleton-aware modes:
SkinnedTetCageAPI::BuildOptions buildOptions;
buildOptions.outputSourceTriangleBarycentrics2D = true;
```

`ClippedTetMesh::sourceTriangleBarycentrics2D` and
`ClippedTetSurfaceMesh::sourceTriangleBarycentrics2D` contain one
`std::array<float, 2>` per local vertex. For output triangle `f`, obtain its
original triangle ID from `sourceTriangleForTriangle[f]`, then use each local
vertex index to read `(u,v)`. Reconstruct its source position as
`p = (1-u-v)*p0 + u*p1 + v*p2`, where `p0,p1,p2` follow the original input
triangle index order. Static/keyframe correspondence uses the original source
mesh; skinned correspondence uses `BuildInput::sourceBindVertices`.

The clipper interpolates the correspondence in double precision before storing
float pairs. It preserves original IDs through source exclusion and local
clipping domains. Fan triangles can share a corner and its pair because they
come from the same original triangle. Corners belonging to different source
triangles are kept separate even when their positions coincide; do not weld
them without retaining a separate correspondence per original triangle.

When disabled, the vector remains empty and no output payload is allocated.
An enabled empty mini-mesh also has an empty vector. No OMM macro, source OMM
input or OMM barycentric-output flag is required. Existing OMM-only three-weight
`sourceTriangleBarycentrics` retains its own option and behavior; the two outputs
can be requested independently. The flag adds correspondence only and does
not change geometry, topology, influence weights or attributes.

This is a public API output. Current sample OBJ writers do not serialize the
2D pairs or expose a CLI switch; applications can retain them in their own
cooked format alongside the original triangle IDs.

## Skeleton construction policies

Both skeleton presets select SkeletonAdaptive. Configure
`BuildOptions::skeletonAdaptive` after applying the preset. Both presets
support LBS/DQS, ancestor cage LOD, CPU/sample-side D3D12 Adam, budget stopping
and conforming post-optimizer retries.

Use the original `input.boneSkinningMatrices` for sampled playback. Upload
cage rest vertices, tet indices and bone influences from the same build result.
The builder repairs cage weights without modifying the animation matrices.
Inspect `BuildResult::skeletonAdaptiveQuality`, `skeletonAdaptiveRepair` and
`skeletonAdaptiveStats` for the final cage quality and repair outcomes.
Generate intermediate matrices with the runtime's actual interpolation and include
them in the build input when construction/weight repair should account for them.
Quality measurements cover the supplied samples only.

Use the canonical builder documentation for the complete current contracts:

- [Policies and guarantees](../../../SkinnedTetCageBuilder/README.md#skeleton-construction-policy-contract)
- [Preset and CLI selectors](../../../SkinnedTetCageBuilder/README.md#unified-skeleton-selectors-and-presets)
- [Cage LOD](../../../SkinnedTetCageBuilder/README.md#adaptive-cage-lod)
- [CPU Adam and stopping](../../../SkinnedTetCageBuilder/README.md#adaptive-cpu-adam-and-stopping)
- [D3D12 optimization](../../../SkinnedTetCageBuilder/README.md#adaptive-d3d12-optimization)
- [Topology retries](../../../SkinnedTetCageBuilder/README.md#adaptive-post-optimizer-refinement-retries)
- [Shared engine contract](../../../SkinnedTetCageBuilder/README.md#common-skeleton-engine-contract)
