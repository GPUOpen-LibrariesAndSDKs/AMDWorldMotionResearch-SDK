# Techniques demonstrated by the bundled samples

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

## Contents

1. How to use this reference
2. Builder-sample orchestration patterns
3. Common DXR data contract
4. Static/keyframe DXR pattern
5. Skinned affine/direct DXR pattern
6. TAA motion-vector reconstruction
7. Current/previous history rules
8. Selective mini-mesh skinning and BLAS updates
9. Mixed-mode border snapping
10. Normal and shading policies
11. Engine adaptation checklist
12. Source map

## 1. How to use this reference

Use the bundled samples as implementation evidence, not as an engine API contract. Before changing renderer code, inspect the current source files listed in the source map because bindings and resource layouts can evolve.

Preserve reusable invariants:

- one owning tet per clipped mini-mesh;
- stable cage topology with explicit bind and affine-reference spaces;
- explicit current and previous poses;
- one correspondence model per render path;
- one direct/affine selection predicate;
- exact resource and synchronization ordering;
- matching current/previous seam constraints;
- a declared motion-vector sign and unit convention.

Do not copy these sample-only details into a production API unless the user asks:

- OBJ or glTF parsing;
- custom `te`, `st`, or `clipped_surface_plane_offset` text records;
- descriptor-table slot numbers;
- hard-coded root signatures;
- debug colors and UI controls;
- sample working-directory assumptions.

## 2. Builder-sample orchestration patterns

Use the builder applications to learn how public API primitives are composed into complete asset-cooking workflows.

### Static/keyframe builder

Preserve this order:

```text
load engine mesh arrays
-> resolve exclusion
-> build/cull/compact rest cage
-> build triangle or PCA bindings
-> evaluate matching-topology keyframes
-> optionally measure error and split/rebind
-> generate final augmented clipped mini-meshes
-> write or serialize cage, bindings, ranges, and diagnostics
```

Use the API-owned `refineCageForKeyframes` coordinator for adaptive keyframe
construction. The sample's `AdaptiveRefine` wrapper supplies only input loading
and reporting. `KeyframeMeshSequence` borrows later frames, while
`AdaptiveKeyframeRefinementOptions` controls the preserved one-to-four split,
error targets, ranking and per-pass parent limit. Returned pass errors precede
their split; a pass-limit result is not target attainment. After a caller-owned
topology change, rebuild bindings and embedded correspondences before measuring
the next pass. Generate final render mini-meshes only after topology is fixed.

### Skinned builder

Preserve this order:

```text
load rest mesh, influences, and sampled bone poses
-> resolve excluded caller-owned region
-> build coarse cage in rest space
-> fit cage weights
-> measure direct source-versus-tet reconstruction error
-> refine high-error tets and refit weights
-> optional independent rest-space separation, or integrated skeleton-domain
   separation plus rest-space all-frame weight repair for skeleton-aware mode
-> finalize topology and optional weight optimization
-> compute per-tet/per-vertex diagnostics
-> generate final clipped mini-meshes and seam bindings
```

Use `te` as the per-tet maximum-over-frames area-weighted RMS distance used by the hybrid renderer. Keep sample file records as one possible serialization, not part of `TetCageAPI.h`.

## 3. Common DXR data contract

Retain enough cooked data to implement the two playback samples' runtime techniques:

- rest cage positions, shared by skinning controls and affine reference geometry;
- four cage indices per tet;
- current and previous cage positions;
- one clipped mini-mesh range per tet;
- rest mini-mesh positions, triangle indices, normals, and skinning data as needed;
- source-triangle metadata when continuation-edge detection needs it;
- per-tet reconstruction error for hybrid selection;
- affine-reference tet inverse bases for instance transforms and seam constraints;
- current and previous camera state.

Keep the relation among `tetIndex`, mini-mesh range, BLAS, and error record stable. Do not infer ownership from draw order after cooking.

## 4. Static/keyframe DXR pattern

### Static BLAS layout

Build one static BLAS for each non-empty clipped tet mini-mesh. Express its vertices in rest-tet-local coordinates by removing the rest position of tet vertex 0. The sample applies this offset through the DXR geometry transform during BLAS construction rather than permanently rewriting the CPU positions.

Let the rest basis be:

```text
Mrest = [v1Rest-v0Rest, v2Rest-v0Rest, v3Rest-v0Rest]
```

For the current cage pose, let:

```text
Acurrent = [v1Current-v0Current, v2Current-v0Current, v3Current-v0Current]
```

Build the TLAS instance linear transform as:

```text
Acurrent * inverse(Mrest)
```

and use `v0Current` as the translation.

Write the 3x4 transform rows explicitly. Avoid relying on implicit C++/HLSL matrix-major conventions.

### GPU cage interpolation and instance generation

Use two compute dispatches:

1. interpolate or otherwise generate the complete current cage vertex buffer;
2. consume that complete buffer to generate `D3D12_RAYTRACING_INSTANCE_DESC` records.

Do not combine these stages into one dispatch and assume global synchronization across thread groups.

Keep current and previous cage buffers double-buffered. Build the previous buffer from the last rendered pose, not merely the last requested animation time.

### TLAS and shading

Use the generated instance descriptor buffer directly as TLAS input. Rebuild or update the TLAS according to the engine's instance-layout policy.

Interpolate object-space vertex normals with DXR triangle barycentrics. For the affine instance path, transform them with the inverse transpose of the current instance's 3x3 linear part. Handle near-singular transforms with a defined fallback.

## 5. Skinned affine/direct DXR pattern

Keep the slider-controlled score predicate strict and separate from safety overrides:

```text
errorFallback(tet) = te[tet] > threshold
```

The current skinned DXR sample optionally adds:

```text
qualityFallback(tet) = poorQuality(currentTet) OR poorQuality(previousTet)
surfaceSafetyFallback(tet) = sourceCrossingCopiedFace(tet)
usesDirectSkinning(tet) = adaptiveDirectRequired(tet) OR
                         (dynamicFallbackEnabled AND
                          (errorFallback(tet) OR qualityFallback(tet) OR
                           surfaceSafetyFallback(tet) OR
                           skeletonLodDirectRequired(tet)))
```

The slider range and displayed score remain `te`-only. An amount-style UI maps
zero to a cutoff above `max(te)` and one to cutoff zero, without changing the
strict predicate. In the current sample, `dynamicFallbackEnabled` is also zero
at that endpoint, so optional error and quality selectors suspend. Adaptive
requirements bypass that flag, and their combined copied-face/LOD forced set
stays active at zero. Without such requirements, no dynamic update is recorded.
A positive amount re-enables optional selectors.
`poorQuality` checks finite positions, orientation relative
to the affine-reference determinant, absolute animated/reference determinant
ratio, and minimum altitude divided by maximum edge.
The copied-surface selector is mandatory safety state above zero; it is not a
reconstruction score. Exact zero is an all-affine baseline only for assets
without adaptive requirements.

Because D3D12 BLAS updates are command-list operations, mirror the quality condition on the CPU when selective updates are required. Multi-thread cage skinning and classification, use slightly conservative CPU thresholds, and upload one candidate bit per tet. Then run GPU classification before mini-mesh skinning: the GPU repeats the exact quality condition but may select quality fallback only when the CPU candidate bit is set. This permits harmless extra CPU-selected updates but prevents a GPU-selected BLAS from being stale.

Use the resulting final render mode consistently in:

- selective mini-mesh skinning;
- mixed direct/affine seam snapping;
- TLAS instance descriptor generation;
- hit-shader shading path;
- hit-shader motion correspondence.

At every amount, include mandatory adaptive tets in CPU BLAS update recording.
Above zero, also include high-`te` tets, conservative quality candidates,
copied-surface safety and cage-LOD candidates. The
sample keeps original finite `te` values for display. The private +INF marker
represents optional forced candidates; a negative marker represents mandatory
adaptive rows before slider gating. Mandatory rows join the CPU update set at
every slider position.

### Affine path

For a tet whose final mode is affine:

- keep the static affine-reference-local BLAS;
- generate the affine tet instance transform from the current skinned cage;
- use the static BLAS GPU address;
- avoid direct mini-mesh position skinning;
- reconstruct motion from current/previous cage vertices.

If the current animated tet basis is near singular relative to the reference
determinant, disable the instance or use an explicitly defined fallback rather
than producing an invalid transform.


### Direct path

For a tet whose final mode is direct:

- skin only this tet's mini-mesh vertices and current normals;
- generate both current and previous skinned positions;
- build/update a world-space dynamic BLAS;
- use an identity TLAS instance transform;
- reconstruct previous motion from triangle correspondence.

Allocate persistent dynamic-BLAS scratch for both operations:

```text
max(ScratchDataSizeInBytes, UpdateScratchDataSizeInBytes)
```

The first build still needs full build scratch even when `ALLOW_UPDATE` is enabled.

### Cage-keyframe fallback

When no skeleton-driven mini-mesh skinning source is available, use the cage-
keyframe affine path only. Do not select a dynamic BLAS that cannot be refreshed
from a matching previous/current mini-mesh pose. If a load-time classification finds a
source-crossing copied interface, reject the asset rather than entering this
affine-only path.

## 6. TAA motion-vector reconstruction

The bundled DXR samples write:

```text
format  = DXGI_FORMAT_R32G32_FLOAT
units   = normalized texture coordinates
motion  = previousUv - currentUv
lookup  = currentUv + motion
```

Project the current world point with the camera that rendered the current frame. Project the previous world point with the camera that rendered the previous frame. Match the exact UV-to-NDC convention used by ray generation, including the texture-space Y direction.

Return zero motion for misses, non-finite projections, or positions behind either camera. Do not clamp valid off-screen UVs; allow the temporal consumer to reject out-of-range history coordinates.

### Static/keyframe affine correspondence

Use the current DXR world hit only to identify one material coordinate in the current tet:

```hlsl
float3 hit = WorldRayOrigin() + RayTCurrent() * WorldRayDirection();
float4 b = barycentricInTet(hit, c0, c1, c2, c3);
float3 currentWorld = recombineTet(b, c0, c1, c2, c3);
float3 previousWorld = recombineTet(b, p0, p1, p2, p3);
```

Do not solve a separate coordinate against the previous tet. Reuse the current-pose coordinate to preserve material identity.

Do not clamp `b`. Augmented clipping can place a valid mini-mesh fragment slightly outside the exact tet while still following the same affine continuation.

### Skinned affine correspondence

Use the same current-world-space solve as the static/keyframe sample:

1. express the DXR hit in current world space;
2. solve against the current skinned world-space cage tet;
3. recombine in the current cage;
4. recombine the same 4D coordinate in the previous skinned cage.

This keeps both affine samples aligned and avoids mixing reference-local and
current-world correspondence conventions.

### Directly skinned correspondence

A directly skinned mini-mesh is not generally affine inside its owning tet. Do not reconstruct its hit from tet barycentrics.

Use:

```text
currentWorld  = current DXR world hit
previousWorld = same triangle and DXR triangle barycentrics
                evaluated over previous skinned triangle vertices
```

Generate previous skinned mini-mesh vertices with the same skinning and seam-snap rules used for the current vertices.

### Engine camera adaptation

Map this convention explicitly to the engine's temporal contract. If the engine expects pixels, NDC, or the opposite sign, convert once at the boundary and document it. Use the actual current/previous camera state that corresponds to the rendered geometry. Handle projection jitter consistently with the engine's TAA implementation rather than assuming the sample's camera representation is universal.

## 7. Current/previous history rules

Initialize the first rendered frame with identical current and previous state:

- current cage equals previous cage;
- current bone matrices equal previous bone matrices;
- current camera equals previous camera;
- current seam selection equals previous seam selection for the same threshold.

This produces zero first-frame motion and avoids undefined history.

Advance history only after the current frame's pose has become the rendered pose. Do not overwrite previous buffers before closest-hit consumes them.

When a positive threshold amount or animated-tet quality changes, compute the CPU candidate
union for the current frame, including persistent copied-surface safety tets,
skin the cage, run GPU instance/mode classification, then skin newly direct
mini-meshes and update only CPU-selected candidate BLASes. The CPU candidate
gate must be conservative enough that every GPU-selected fallback was updated.

## 8. Selective mini-mesh skinning and BLAS updates

Dispatching one thread per global mini-mesh vertex is acceptable, but return before influence reads and writes when the GPU-written owner-tet mode is affine.

For an affine owner, skip:

- current and previous mini-mesh point skinning;
- normal skinning;
- influence traversal;
- dynamic vertex-buffer writes;
- dynamic BLAS updates.

If no error, quality, or copied-surface safety tet uses the direct path, skip
the entire mini-mesh skinning dispatch, related transitions/UAV barriers, and
all dynamic BLAS updates.

Keep cage skinning separate: all cage vertices are still needed to construct affine instance transforms and motion for every tet.

## 9. Mixed-mode border snapping

Precompute actual cross-tet mini-mesh continuation edges at load or cook time. The sample combines:

1. reciprocal cage-face adjacency;
2. scale-aware geometric welding inside each mini-mesh;
3. true boundary-edge extraction after welding;
4. association with the exact augmented tet clipping plane;
5. matching original source-triangle IDs on both sides;
6. projection into one shared face frame;
7. positive segment overlap, including one-long-to-several-short edge matches.

Store a four-bit shared-face mask per mini-mesh render vertex. Keep cage
adjacency and actual surface continuation separate: neighboring tets do not
imply that their surface fragments meet. The geometric weld is for
classification only; expand accepted welded endpoints back to all represented
render vertices without merging topology, normals, UVs, or tangents.

At runtime:

```text
direct + direct   -> keep shared border fully skinned
direct + affine   -> snap only the direct side to tet-affine positions
affine + affine   -> no direct mini-mesh update
exterior/unmatched -> do not snap
```

At an edge or corner touching several faces, snap when any actually connected neighbor is affine.

Each direct vertex needs both its bind-space LBS/DQS input and its affine
reference-local point. If `M_ref` is the owning reference-tet basis, compute
`b123 = inverse(M_ref) * (p_ref - v0_ref)`. Apply the snap to both current and
previous positions:

```text
current direct position  -> v0_current  + currentTetBasis  * b123
previous direct position -> v0_previous + previousTetBasis * b123
```

This overwrites only the direct side with the exact tet-animated position of
that same fragment vertex. It does not select a cage corner, average direct and
affine results, or weld the mini-meshes. The affine static-BLAS/TLAS side
already evaluates the same reference point. Make the decision from the final
per-tet render mode after every error, quality, copied-face, and skeleton-LOD
selector. This prevents motion vectors from describing geometry different from
the geometry used by the current and previous BLASes.

Transform a snapped vertex normal with the inverse transpose of the current
affine map and its tangent with the affine direction map. If any corner of a
triangle is snapped, reconstruct one geometric current-pose UV frame for the
whole triangle instead of interpolating direct and affine tangent frames.

The sample's `st` and `clipped_surface_plane_offset` records support this classifier, but an engine should store equivalent structured metadata in its cooked format.

### Copied-face defense

Deformation-region separation can intentionally replace one or more corners of
a split tet face with distinct indices at the same rest positions.
That removes ordinary index-based face adjacency. Classify these geometric face
pairs separately without welding their vertices:

1. geometrically weld only the three rest-space corners for classification;
2. require opposite incident tet sides;
3. extract mini-mesh boundary segments on each augmented face plane;
4. require the same source-triangle ID and positive projected overlap; and
5. force both incident tets direct when such a visible continuation exists.

When one side lacks provenance but the boundary segments overlap, the sample
uses the conservative direct fallback. When both sides have different valid
source IDs, preserve the intentional source-disjoint separation. Direct/direct
geometry needs no affine snap across the copied face. Report affected interface
and tet counts plus the maximum difference between corresponding copied cage
bone-weight distributions.

An affine-only renderer has no watertight fallback and should reject a detected
source-crossing copied face. Do not blindly weld or snap all coincident faces;
that would undo intentional limb separation.

## 10. Normal and shading policies

The samples demonstrate two valid, different policies.

### Static/keyframe sample

Interpolate rest/object-space normals and transform them by the inverse transpose of the current affine instance transform. This is the conventional normal transform for non-uniform affine deformation.

### Skinned sample

Use source skinning for mini-mesh normals:

- direct path: read normals written by the selective mini-mesh skinning compute pass;
- affine path: interpolate rest normals and apply the tet inverse transpose in closest hit.

The direct and affine paths use their respective deformation frames. Hybrid provides a separate source-normal interpolation option for tet-animated positions. These are sample policies, not requirements of the Tet Cage API; preserve consistent seam shading.

After positional seam constraints, recompute or blend normals/tangents when continuity matters. Keep geometric crack prevention independent from shading continuity.

## 11. Engine adaptation checklist

Before implementing a sample-derived technique, write down:

- rest, object, world, view, NDC, and UV conventions;
- row/column-major matrix layout and multiplication order;
- BLAS vertex space for each path;
- current and previous resource ownership;
- the direct/affine predicate and threshold units;
- first-frame history initialization;
- motion-vector format, units, sign, and lookup equation;
- invalid/behind-camera policy;
- normal transform policy;
- seam-continuation metadata and tolerance policy;
- split-root/cut-face metadata and copied-face safety classification;
- BLAS build/update scratch and resource barriers;
- whether TLAS instance layout permits update or requires rebuild.

Preserve these invariants when adapting the sample's descriptor layout to the engine.

## 12. Source map

Inspect these files when available:

```text
TetCageBuilder/src/AdaptiveRefine.cpp
TetCageBuilder/src/KeyframeDeform.cpp
TetCageBuilder/src/ClippedTetExport.cpp

SkinnedTetCageBuilder/src/main.cpp
SkinnedTetCageBuilder/src/ModelIO.cpp

TetCageDxrSample/shaders/BuildInstanceDescs.hlsl
TetCageDxrSample/shaders/Raytracing.hlsl
TetCageDxrSample/src/DxrRenderer.cpp
TetCageDxrSample/src/SceneData.cpp

SkinnedTetCageDXRSample/shaders/TetCageUpdate.hlsl
SkinnedTetCageDXRSample/shaders/Raytracing.hlsl
SkinnedTetCageDXRSample/src/DxrRenderer.cpp
SkinnedTetCageDXRSample/src/SceneLoader.cpp
SkinnedTetCageDXRSample/src/GltfSkinning.cpp

HybridRasterDXRTetCageSample/shaders/FullMesh.hlsl
HybridRasterDXRTetCageSample/shaders/ShadowRaytracing.hlsl
HybridRasterDXRTetCageSample/shaders/TetCageUpdate.hlsl
HybridRasterDXRTetCageSample/shaders/TetRaster.hlsl
HybridRasterDXRTetCageSample/src/DxrRenderer.cpp
HybridRasterDXRTetCageSample/src/GltfSkinning.cpp
HybridRasterDXRTetCageSample/src/SceneLoader.cpp

TetCageVulkanRTSample/src/KeyframeSceneLoader.cpp
TetCageVulkanRTSample/src/VulkanSampleApplication.cpp
TetCageVulkanRTSample/src/VulkanSampleConfig.cpp

SkinnedTetCageVulkanRTSample/src/main.cpp
SkinnedTetCageVulkanRTSample/src/VulkanPlatform.cpp
SkinnedTetCageVulkanRTSample/src/VulkanTetDeformation.cpp
SkinnedTetCageVulkanRTSample/src/VulkanTetRayTracing.cpp
SkinnedTetCageVulkanRTSample/src/VulkanSampleApplication.cpp
SkinnedTetCageVulkanRTSample/src/VulkanSampleConfig.cpp
SkinnedTetCageVulkanRTSample/src/VulkanSdkProbe.cpp
```

The two Vulkan projects are intentionally separate executables. They link the
platform-neutral `GltfSkinning` and `SceneLoader` implementation from
`SkinnedTetCageDXRSample/src` in place. Do not fork those files merely to give
the Vulkan project local copies. Its current platform layer owns a Win32
window, the required KHR ray-tracing features, graphics/compute/present queue
selection, primary-ray presentation, per-frame/per-image synchronization,
out-of-date recreation, and native startup progress. Its device-local scene
owner uploads cage topology, influences, affine-reference and bind fragment
geometry, per-tet ranges, triangle indices, immutable normal/color attributes,
clipped `TEXCOORD_0`, per-triangle material indices, and a compact glTF
material table with bounded base-color texture slots.
Skeletal playback dispatches a
Vulkan 1.2 GLSL compute shader that writes separate current/previous cage
buffers using LBS, rigid DQS or positive-uniform-scale DQS. Matching-topology keyframe
playback uploads the complete frame-major cage array once and dispatches
`TetCageKeyframes.comp` with bracketing frame indices/alphas for current and
last-presented poses; only a truly static pose uses the CPU staging fallback.
Its ray owner builds immutable reference-local
per-tet BLASes, generates exact Vulkan affine instances from the current cage,
updates one serialized TLAS, dispatches a minimal primary-ray SBT, and blits a
device-local storage image into the acquired swapchain image. Its closest-hit
path indexes per-tet fragment ranges with the instance custom index and local
triangles with primitive ID, interpolates immutable vertex color and
reference-normal records, transforms normals with the affine inverse
transpose, and falls back to the transformed geometric triangle normal.
Per-triangle provenance selects material factors and bounded base-color/normal
texture views; invalid provenance uses the explicit fallback. Reserve slot zero
for white and at most 63 authored color/normal views. Slot zero is a 1x1 white texture.
Accept external PNG/JPEG,
GLB buffer-view images and base64 image data URIs. Decode color RGB as sRGB,
alpha as linear, and normal maps as linear. Preserve authored glTF samplers,
full mip chains and UV0. Any-hit and closest-hit independently reconstruct
matching primary-ray-footprint LOD from the primary-ray cone; invalid/sub-texel
cases use LOD zero. MASK alpha below cutoff is rejected consistently by
any-hit and closest-hit. BLEND uses opaque depth and blends against the known
miss gradient.

Transform normal-map tangents with the affine direction map and normals with
the inverse transpose. Preserve consistent `tf`/`tg` frames; otherwise reconstruct
the current geometric UV frame. Invalid frames retain the unperturbed normal.
Normal mapping changes shading, not geometry or direct/affine ownership.

Trace one hard directional shadow ray per lit hit by default. Keep separate
primary/shadow miss and any-hit records; shadow material acceptance rejects
single-sided backfaces and MASK cutouts, and treats BLEND as a binary occluder.
Use geometric-normal offsets, leave ambient/emissive unshadowed, and preserve
`--shadows off` for comparisons or recursion-depth-one hardware. Shadows need
recursion depth at least two. No ground receiver or soft/fractional shadow is
added. Metallic-roughness textures, environment lighting, general sorted
transparency and general secondary-ray texture LOD propagation remain unsupported.

Both Vulkan samples remain affine-only: immutable mini-BLASes, animated TLAS,
no reconstruction-error slider, directly skinned fragments or dynamic BLAS updates.
See [the Vulkan material and shadow contracts](../../../SkinnedTetCageVulkanRTSample/README.md#base-color-texture-contract)
and the current shared GLSL source for exact buffer/SBT layouts.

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

SkeletonAdaptive cage LOD uses the existing original-namespace `sbr` map and
complete `sdt`/`sld` tables. Remapping changes cage fields only; source animation
and fragment weights remain authored. Its direct mask includes positive minority
collapsed influences and augmented fragments before shared-face halo expansion.
Named CLI LOD profiles select soft construction defaults on SkeletonAdaptive;
explicit skeleton controls override them.

### Hybrid source-skinned fragment normals

Hybrid's skinned-normal option uses a normal-only GPU pass over original source
vertices and saved source-triangle interpolation in the tet raster VS. Preserve
the source field without normalizing at clipped vertices. Position skinning is
skipped by that pass. Source tangent work is retained only for vertices incident
to normal maps; unmapped fragment vertices skip tangent loads. Keep DEFAULT heap
resources, mixed-sign UV fallback and the N-key title/HUD hint. Actual VS capture
is checked against every original triangle corner, plus an independent source CS
oracle; geometry/cage/inverse checks and numerical tolerances remain unchanged.

Exact API reuse includes all attributes and skeletal influence rows within each
tet. Source-relative vertex coordinates retain separate source domains. OMM
geometry-part indices are remapped without changing primitive order/references.
Hybrid also compares complete raster/source-normal bindings before sharing.
