# Hybrid animation and rendering

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

## Excluded caller-owned patch

Surface exclusion divides ownership. Render every source triangle through exactly one path.

1. Extract triangles whose `sourceTriangleExcluded` entry is nonzero into a caller-owned patch.
2. Keep active triangles only in returned tet mini-meshes.
3. Insert permanent patch vertices at every unique `edgeT0` and `edgeT1` in `boundaryTetSegments`.
4. Fully animate only the patch and any intentional narrow transition ring.
5. Animate the cage/tet-owned mesh through the tet path.
6. Constrain original boundary vertices with `evaluateTetPointBinding(...)`.
7. Constrain inserted edge vertices with `evaluateTetBarycentricPoint(...)`.
8. Apply the same constraints to current and previous positions.
9. Recompute or blend normals/tangents after final positions are known.

Endpoint-only constraints are insufficient when one source edge crosses several tetrahedra: the tet side is a piecewise-affine polyline.

## DXR affine/direct hybrid

Keep the reconstruction-error slider on one strict predicate:

```text
te > threshold  -> directly skinned dynamic BLAS
te <= threshold -> static mini-mesh BLAS + affine tet instance
```

If the UI presents an amount slider, map its zero endpoint to a cutoff one
representable value above `max(te)`, and its one endpoint to cutoff zero. This
makes zero exactly no `te`-selected dynamic BLASes while keeping the stored
scores and strict predicate unchanged. The current sample additionally gates
optional dynamic selectors off at exact zero. With no adaptive requirements
this yields the tet-only baseline. Adaptive-required mini-meshes and their
combined copied-face/LOD forced set stay direct and updated at zero; optional
geometry-safety selectors resume above zero.

An engine may add the sample's opt-in animated-tet quality safety override without changing the slider or `te` values:

```text
direct = (te > threshold) OR poorQuality(currentTet) OR poorQuality(previousTet)
```

The current skinned sample also has a copied-surface defense above zero:

```text
direct = adaptiveDirectRequired(tet) OR
         ((sliderAmount > 0) AND
         ((te > threshold)
          OR poorQuality(currentTet)
          OR poorQuality(previousTet)
          OR sourceCrossingCopiedFace(tet)))
```

A skeleton-LOD asset adds one more persistent selector:

```text
direct = adaptiveDirectRequired(tet) OR
         ((sliderAmount > 0) AND
         ((te > threshold)
          OR poorQuality(currentTet)
          OR poorQuality(previousTet)
          OR sourceCrossingCopiedFace(tet)
          OR skeletonLodDirectRequired(tet)))
```

The complete indexed `sld` table carries that per-tet bit. It marks source
support whose cage-domain bone was collapsed plus a face-neighbor guard. These
tets retain original fragment weights and therefore restore omitted finger or
other small-branch articulation through direct LBS above zero. Merge this mask
with copied-face safety for dispatch and BLAS selection, but retain separate
diagnostic counts. The descriptive `sbr` table records the source-to-ancestor
cage-bone map and does not itself select rendering work.

At load/cook time, group cage faces by geometrically coincident affine-reference corners
without welding their indices. Classify a copied interface as unsafe only when
clipped-fragment boundary segments continue across it with the same source-
triangle ID and positive projected overlap. If provenance is missing but the
segments overlap geometrically, take the conservative direct fallback. Mark
both incident tets. Different tagged source surfaces remain independent.

`poorQuality` covers non-finite vertices, orientation reversal relative to the rest tet, relative-volume collapse, and a low minimum-altitude/maximum-edge ratio. Mirror this inexpensive cage-level predicate on the CPU with a configurable multi-threaded pass so the command list records updates only for a conservative dynamic-BLAS candidate subset. Repeat the exact final criterion in the GPU instance-classification pass and gate it by the CPU candidate bit.

Selectively skin only vertices owned by final direct-path tets. Record dynamic
BLAS updates for the union of error, conservative quality, copied-surface, and
skeleton-LOD candidates. If that union is empty, skip the mini-mesh skinning
dispatch and dynamic BLAS updates.

If no skeleton-driven fragment skinning path exists, reject an unsafe copied
interface rather than rendering it affinely. An affine-only comparison renderer
must likewise reject it. Viewer-side handling is defense in depth; a correctly
built cage should already preserve source-continuation faces through the core
MUST-LINK invariant.

At load/cook time, detect actual cross-tet mini-mesh continuation edges. Cage
adjacency is not sufficient. Geometrically weld reference positions for
classification only, extract true mini-mesh boundary edges, require reciprocal
tet-face adjacency and matching source-triangle provenance, project the
segments to one face frame, and require positive overlap. Preserve the render
vertices and their shading attributes as independent data.

At runtime:

```text
direct + direct -> keep both borders fully skinned
direct + affine -> snap only the direct side to tet-affine positions
affine + affine -> no dynamic skinning
exterior/unmatched border -> do not snap
```

At edge/corner junctions, snap when any actually connected neighbor is affine.

The snap is an exact one-sided position replacement. For every direct fragment
vertex retain a bind-space skinning input and
`referenceLocal = pReference - v0Reference`. Let
`b123 = inverse(referenceTetBasis) * referenceLocal`. When a marked neighbor's
final mode is affine, overwrite the direct result with:

```text
current  = v0Current  + b1(v1Current  - v0Current)
                       + b2(v2Current  - v0Current)
                       + b3(v3Current  - v0Current)
previous = v0Previous + b1(v1Previous - v0Previous)
                       + b2(v2Previous - v0Previous)
                       + b3(v3Previous - v0Previous)
```

This is the tet-animated position of that fragment vertex. It is not a snap to
one of the four cage vertices and it is not a blend. The static-BLAS affine side
already evaluates the same reference-local point, so only the direct side must
be written. Use the final per-tet representation decision, not a conservative
CPU update candidate. Applying the same decision and coordinate to current and
previous positions keeps the dynamic BLAS and temporal motion consistent.


## Motion vectors

Write normalized UV motion for temporal reprojection:

```text
motion = projectedPreviousWorld - projectedCurrentWorld
historyUv = currentUv + motion
```

For tet-affine hits, solve the current DXR world hit against the current world-space cage tet, then recombine the same 4D coordinate in current and previous cages. For directly skinned mini-meshes, use the current DXR hit and evaluate the same triangle barycentrics over previous skinned triangle vertices.

Read [sample-techniques.md](sample-techniques.md) for the complete sample-derived BLAS, history, projection, selective-skinning, seam, and normal-handling patterns.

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
