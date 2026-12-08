# Integration contracts

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

Use these API, geometry and renderer requirements when adapting the sample
techniques into an engine.

## API and build

- For the Tet Cage distribution, a solution-level `LICENSE.txt` contains the zlib License text.
- Every project-authored source, shader, script, and Visual Studio project/build file in that distribution carries `Copyright (c) 2026 Advanced Micro Devices, Inc.` and `SPDX-License-Identifier: Zlib` in syntax-appropriate comments. External engine files keep their existing licensing; copied Tet Cage files retain the zlib notice.
- Exactly one physical `TetCageAPI.h` exists in the integration tree.
- All consuming projects reference that shared path.
- Feature macros are identical across translation units in one binary.
- CPU-only targets preprocess without Windows/D3D12 declarations.
- OMM is absent when `TETCAGEAPI_ENABLE_OMM` is not defined.
- No engine code depends on `detail` namespaces.
- Exceptions are caught at the engine module boundary.
- CMake integrations link a workflow target (`TetCage::Static`, `TetCage::Skinned`, or an OMM variant) rather than duplicating feature macros ad hoc.
- `add_subdirectory(...)` consumption does not build samples by default.
- Installed `find_package(TetCageAPI CONFIG)` targets propagate the include path, C++17, and thread dependency.
- D3D12, DXR, and the Vulkan-sample CMake options fail clearly on
  non-Windows hosts.
- With the Vulkan option enabled on Windows, missing SDK discovery skips only
  `TetCageVulkanRTSample` and `SkinnedTetCageVulkanRTSample`; the established targets remain configurable.
- Both Vulkan projects compile the shared platform-neutral skinned scene and
  glTF loaders in place and do not carry project-local copies.
- The Vulkan shader build uses SDK `glslc`, targets Vulkan 1.2, and deploys
  cage/instance compute plus ray-generation, primary/shadow miss and any-hit, and closest-hit SPIR-V
  modules beneath the executable's `shaders` directory.
- Static cage/fragment records and current/previous cage outputs use device-
  local memory; host-visible buffers are bounded upload/readback staging only.
- Skeletal playback produces LBS and DQS current/previous cage output with
  the shared `sampleCageVertices` pose convention; matching-topology keyframe playback requires
  GPU interpolation from the immutable frame-major device-local array. Only a
  static pose uses the CPU-authored upload fallback.
- Previous cage time advances only after a successful presentation.
- Every non-empty tet fragment has one immutable BLAS whose vertices are
  `pReference - v0Reference`; local indices never escape that fragment.
- The affine instance transform is `Acurrent * inverse(Mreference)` with
  translation `a0`, an exact 64-byte Vulkan instance layout, the owning tet as
  custom index, and a zero mask for unusable current tets.
- GPU instance generation completes before TLAS update; TLAS update completes
  before ray traversal. Cross-queue cage production is synchronized by a
  semaphore at the instance-compute consumer stage.
- BLAS/TLAS storage, scratch, instance records, SBT, and ray output used during
  frames are device local. Host-visible allocations are bounded startup upload
  or diagnostic readback staging only.
- The SBT has primary and shadow miss/hit records: primary uses any-hit plus
  closest-hit, shadow uses any-hit without closest-hit. The output image transitions storage -> transfer source -> storage,
  while the acquired image transitions transfer destination -> present.
- Closest hit maps `gl_InstanceCustomIndexEXT` to the owning tet range and
  `gl_PrimitiveID` to one local fragment triangle before reading attributes.
- Fragment positions, indices, ranges, normal/base-color/`TEXCOORD_0`
  attributes, per-triangle material indices, and material factors/texture
  slots are immutable device-local buffers. Normals and tangents use the same
  object-space basis as their fragment geometry.
- Affine normals use the inverse transpose, with a finite geometric fallback.
  Tangent-space normal mapping uses affine tangents and consistent `tf`/`tg`
  frames or a reconstructed current geometric UV frame; invalid frames keep
  the unperturbed normal.
- Material inputs support external PNG/JPEG, GLB buffer-view and base64 images.
  Slot zero is white; at most 63 authored color/normal views are accepted.
  Color RGB is sRGB; normal maps and alpha are linear. Preserve full mip chains,
  authored samplers, UV0 and matching primary-ray alpha/color LOD calculations.
  MASK and single-sided material rejection apply consistently to primary and
  shadow rays. BLEND uses opaque depth and binary shadow occlusion.
- Directional hard shadows are on by default, use geometric-normal offsets and
  leave ambient/emissive unshadowed. Require recursion depth two when enabled;
  `--shadows off` supports depth-one devices. General transparency,
  metallic-roughness textures and environment lighting remain unsupported.
- Both Vulkan samples are affine-only by design: their CLI/configuration carries no
  reconstruction-error selector, its renderer has no representation slider or
  direct-fragment dispatch, and no BLAS requests update support. Only the TLAS
  is updated during animation.

## Geometry

- Source indices are in range, and attribute counts match their vertex streams.
- `cellsX`, `cellsY`, and `cellsZ` are positive exact source-space grid counts,
  and both workflows apply the same `paddingFraction` convention.
- The uncullled regular grid contains `(cellsX+1)*(cellsY+1)*(cellsZ+1)`
  vertices and `6*cellsX*cellsY*cellsZ` tetrahedra before filtering.
- Cage tet indices are in range and oriented consistently.
- When the minimum-Y single-tet constraint is enabled, exactly three cage
  vertices lie at the active source minimum Y, the fourth lies above, and all
  source points remain inside after optional shrink.
- No unexpected inverted or degenerate tets appear over animation.
- For rest-space skeleton-aware builds, require positive rest
  tets, one face-connected topology unless intentionally relaxed, distinct tet
  coverage for every active source-dominant bone, and the configured signed-
  volume-ratio/shape floors in every supplied runtime frame after bounded
  weight repair. These checks cover the declared runtime samples only.
- For skeleton cage LOD, require that every remap target is the source bone or
  one of its hierarchy ancestors, preserve source coverage/connectivity and all
  runtime validity floors, and require complete result remap/direct-mask
  metadata. LOD is domain coarsening, not arbitrary final-tet deletion.
- Cage and clipped geometry use rest positions for skinning and affine placement.
- Clipped mini-mesh ranges cover their vertex/index buffers exactly.
- Every source triangle has one rendering owner after exclusion.
- Excluded boundary segment coverage is complete unless intentionally relaxed.
- Preserve source-supported and unresolved occupied mixed shared faces as hard
  MUST-LINK groups before cannot-link coloring. Ordinary region separation also
  protects empty ownership conservatively. Skeleton sampled-motion cutting
  discards source-empty full-volume guard cells and omits their air-only links;
  geometric source/face contact remains protected beside those cells.
- A cannot-link internal to one MUST-LINK group is reported and remains joined;
  it never opens the source-supported face.
- Separation metadata matches final topology: one split root per final vertex,
  valid tet/side indices for every realized full-face cut, and stable tet order
  through supported compaction.
- Per-tet augmented-clipping CSR contains exact ownership plus one current
  full-index-shared face-neighbor halo only. It is non-transitive, does not cross
  copied cuts, and is not reconstructed from global region labels.

## Animation

- Matching-topology keyframes preserve source topology and ordering.
- Adaptive keyframe refinement uses `refineCageForKeyframes` with a borrowed
  `KeyframeMeshSequence` of later frames; no adapter duplicates its numerical loop.
- Preserve zero/one top-fraction semantics and the selected-parent per-pass cap.
  Pass-limit observations are pre-split and are not a final-field acceptance test.
- Rebinding preserves original cull/compaction diagnostics and pre-compaction
  geometry without recompacting; frame callbacks are never retained.
- Bindings are rebuilt after every rest-cage topology/position change.
- Skinned bone IDs are valid and weights are finite/normalized.
- Current and previous pose rules are identical at constrained borders.
- Error thresholds use model-space units and the documented strict comparison.
- Runtime-set adapters include every
  intended animation, authored keys, and a documented in-between sampling
  density. Unsampled-time validity is never implied.

## Sample-derived DXR techniques

- The slider range and score field use only strict `te > threshold`; no stretch, bend, curvature, `ts`, or `ve` field is a slider selector.
- Exact slider zero disables optional selectors. Adaptive requirements stay
  direct and updated, including the combined copied-face/LOD forced set when
  adaptive fallback exists. Only assets without requirements use the all-affine
  baseline; optional safety candidates resume above zero.
- Affine mini-mesh BLAS vertices and TLAS transforms use one documented
  affine-reference-local/world-space convention.
- The affine instance transform is `Acurrent * inverse(Mreference)` with
  explicit row/column handling and a rest-space reference basis.
- Direct mini-mesh and cage LBS use bind controls, while affine bases, quality
  denominators, barycentrics, and mixed-border snaps use reference geometry.
- The cage-generation dispatch completes before the instance-descriptor dispatch consumes its output.
- Initial dynamic-BLAS scratch covers both build and update requirements.
- When the optional quality fallback is enabled, current and previous tets are checked for finite coordinates, reference-relative orientation, reference-relative volume, and minimum-altitude/max-edge shape.
- The CPU quality mirror is multi-threaded, classifies only non-empty BLAS-owning tets, and uses conservative thresholds.
- Above zero, the CPU records dynamic BLAS updates only for high-`te` tets,
  conservative quality candidates, persistent copied-surface safety tets, or
  persistent skeleton-LOD direct-required tets.
- GPU instance classification repeats the final quality condition and gates it by the CPU candidate bit.
- Only final direct-path mini-meshes are skinned, and only CPU-selected candidate BLASes are updated.
- The whole mini-mesh skinning/update stage is skipped when no error, quality,
  copied-surface, cage-LOD or mandatory adaptive candidate exists.
- Border snapping occurs only on actual direct/affine continuation edges.
- The direct side is overwritten with its own reference coordinate evaluated
  in the current/previous cage tet; it is not blended or snapped to a cage
  corner, and the decision uses the final per-tet representation.
- Current and previous border positions receive the same snap rule.
- Direct/direct borders remain fully skinned.
- Cage-face adjacency alone is not treated as proof of a shared surface edge.
- Snapped normals/tangents use the affine map or a final-position geometric UV
  frame; mixed direct/affine frames are not interpolated blindly.
- Geometrically copied faces are classified separately using source-triangle
  identity, augmented-plane association, and positive projected segment
  overlap; the classification never welds cage indices.
- Above slider zero, both tets of a source-crossing copied face are forced
  direct, while different tagged source surfaces remain independent. Exact
  zero suspends that repair only when no adaptive requirement exists.
- Missing copied-face provenance takes a conservative direct fallback when
  geometric border segments overlap.
- Cage-keyframe-only or incomplete-fragment-weight inputs fail clearly when the
  forced direct path is unavailable; an affine-only benchmark rejects the same
  unsafe cage.
- A partial, duplicate, out-of-range, or non-binary `sld` table is rejected.
  Every marked tet has complete original-skeleton fragment influences. Exact
  slider zero suspends optional fragment work when no adaptive requirement
  exists. Adaptive fallback keeps the combined forced set active at zero;
  above zero every marked tet stays active independently of finite `te`.

## Motion vectors and history

- Motion uses the engine's declared format, units, sign, and lookup equation.
- The sample convention is `R32G32_FLOAT`, normalized UV, `previousUv - currentUv`, and `currentUv + motion` for history lookup.
- Current and previous points are projected by their corresponding rendered cameras.
- The projection math matches ray generation's NDC/UV Y convention.
- First-frame current and previous camera, cage, and bone states are identical.
- Misses, behind-camera points, and non-finite projections produce invalid/zero motion.
- Valid off-screen previous UVs are not silently clamped before the temporal consumer evaluates them.
- Affine hits solve one current-world tet coordinate and reuse it in both cage poses.
- Directly skinned hits use the current DXR hit plus previous triangle-barycentric reconstruction.
- No independent previous-tet barycentric solve is used for an affine material point.

## Normals and shading

- The normal policy is explicit for affine and direct paths.
- Keyframe affine normals use inverse-transpose instance transformation when following the sample.
- Skinned sample-style normals use current source skinning consistently and are normalized.
- Affine geometry uses directions in its rest-space basis or a geometric frame.
- Position seam constraints and normal/tangent continuity are separate requirements.

## Determinism and performance

- Deterministic stages produce the same output independently of worker count.
- Avoid engine-job and API-thread-pool oversubscription.
- Reuse prepared D3D12 optimizer resources across compatible keyframes.
- Profile before moving branch-heavy topology or clipping work to the GPU.

## Default policies

- With no `TETCAGEAPI_ENABLE_*` macro, `TetCageAPI.h` exposes the static/keyframe API; skinned and OMM declarations are absent.
- `TetCageBuilder` starts with adaptive refinement, fixed-topology optimization and compaction disabled.
- `SkinnedTetCageBuilder` starts in `TetCageMode::Uniform`, with cage-weight optimization and free-vertex compaction disabled.
- Adaptive-only skinned CLI options such as `--levels` and `--reconstruction-error-refine-threshold` select adaptive mode.
- Skeleton construction uses rest geometry and supplied runtime samples.
- The aware SkeletonAdaptive preset supports conforming refinement, dominant-bone
  coverage, sibling separation, parent/child hubs/collars, adaptive quality metadata and
  CPU/D3D12 optimizer handoff. It emits only rest positions and repairs weights
  without moving rest geometry. Single tet and public compaction are incompatible.
- Skeleton cage LOD preserves original fragment weights, ancestor-chain resolution, direct-mask halos, `sbr`/`sld` metadata and order-independent builder profile overrides. Descendant/cross-branch maps are rejected.
- OMM inputs include CPU source descriptors, payloads, histograms, geometry mappings and triangle references. Clipped fragments receive regenerated child payloads or special references, rebuilt histograms and complete ordinary/OMM partitions. Bundled samples do not need to consume OMMs.

## SkeletonAdaptive integration

`TetCageMode::SkeletonAdaptive` is a separate rest-space LBS/DQS build mode.

Use the original `input.boneSkinningMatrices` for sampled playback. Upload
cage rest vertices, tet indices and bone influences from the same build result.
The builder repairs cage weights without modifying the animation matrices.
Inspect `BuildResult::skeletonAdaptiveQuality`, `skeletonAdaptiveRepair` and
`skeletonAdaptiveStats` for the final cage quality and repair outcomes.
Generate intermediate matrices with the runtime's actual interpolation and include
them in the build input when construction/weight repair should account for them.
Quality measurements cover the supplied samples only.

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

SkeletonAdaptive cage LOD uses the existing original-namespace `sbr` map and
complete `sdt`/`sld` tables. Remapping changes cage fields only; source animation
and fragment weights remain authored. Its direct mask includes positive minority
collapsed influences and augmented fragments before shared-face halo expansion.
Named CLI LOD profiles select soft construction defaults on SkeletonAdaptive;
explicit skeleton controls override them.
