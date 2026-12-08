# Static and matching-topology keyframe integration

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

## Build order

The regular-grid path is ordered deliberately:

```text
active-source selection
-> padded grid
-> clipping-based empty-tet culling
-> unreferenced-vertex removal
-> optional initial rest-cage compaction
-> triangle/PCA bindings
-> optional refineCageForKeyframes subdivision and rebinding
-> final clipping / deformation / optional position optimization
```

For motion-aware separation, defer compaction until after adaptive refinement
and separation, then build the final region-restricted bindings.

Single-tet mode skips grid culling and compaction. Set `options.singleTet.constrainBaseFaceToMinimumYPlane = true` when one face must be horizontal at the active source minimum Y; the three base vertices stay on that plane during containment repair and optional shrink.

Any operation that changes rest-cage positions, vertex count, indexing, or connectivity invalidates bindings. Rebuild with `buildBindingsForCage(...)` after adaptive splitting or application topology edits.

## Minimal static build

The `TetCageBuilder` sample's no-option path uses this uniform build and keeps adaptive splitting, fixed-topology keyframe optimization, and compaction disabled. Additional keyframe inputs request bindings/deformation only; optimization remains opt-in.

```cpp
TetCageAPI::TriangleMesh mesh = makeMesh(engineMesh);
TetCageAPI::CageBuildOptions options;
options.initialGrid.cellsX = 16;
options.initialGrid.cellsY = 16;
options.initialGrid.cellsZ = 16;
options.initialGrid.paddingFraction = 0.05;
options.buildBindings = false;
options.threadCount = workerBudget;

TetCageAPI::CageBuildResult result = TetCageAPI::buildCage(mesh, options);
```

The three counts are exact totals across the padded active-source AABB in
source-space X/Y/Z. `paddingFraction` expands both sides of every axis by a
fraction of the active-source diagonal; each Cartesian cell is split into six
tetrahedra before optional empty-tet culling.

Consume `result.cage.vertices` and four indices per tet in `result.cage.tetrahedra`.

The demonstration CLI selects the same constrained single-tet path with
`--single-tet-min-y-face`.

## Keyframe bindings

```cpp
options.buildBindings = true;
options.bindingMode = TetCageAPI::BindingMode::Pca;
options.pcaNeighborCount = 10;
```

All keyframes must share source topology and vertex ordering. Reuse the final frame-0 tet connectivity for every cage frame.

Use `deformCageVertices(...)` for one frame or `deformCageVerticesForKeyframes(...)` for a batch. The batch policy may distribute work over cage vertices or keyframes; avoid nested oversubscription in an engine job system.

## Adaptive keyframe topology

Use the API-owned `refineCageForKeyframes(referenceMesh, initialBuild, sequence,
buildOptions, refinementOptions)` loop. Pass the initial result by move when it
need not be retained. Initial bindings must exist. `sequence.frameCount` counts
only later frames; `sequence.frame(i)` returns a `const TriangleMesh&` borrowed
until the next frame request. This supports existing engine meshes or one reused
streaming scratch mesh without retaining frame data or callbacks after return.

`AdaptiveKeyframeRefinementOptions` maps the builder's controls directly:

| Field | Default / contract |
|---|---|
| `maxPasses` | 0 disables refinement. |
| `targetRms`, `targetMax` | 0 disables a target; all positive object-unit targets must pass. |
| `splitTopFraction` | 0.10; both 0 and 1 retain all eligible tets. |
| `maxSplitTetsPerPass` | 0 is unlimited selected parents, not a final tet-count limit. |
| `normalWeight` | 0; orientation-insensitive normal ranking, not inversion prevention. |
| `observe` | Optional synchronous Started/Evaluated/SplitSelected/Refined events. |

The API constructs non-augmented embedded samples, aggregates per-tet frame
errors, selects high-error tets, splits each selected parent one-to-four and
rebuilds bindings using the supplied binding mode, normal convention and thread
budget. It preserves source exclusions and original cull/compaction diagnostics
and the optional pre-compaction snapshot. Rebinding does not rerun compaction.

The result owns `build`, `passes` and `stop`. Stops distinguish Disabled,
NoKeyframes, SingleTetrahedron, ErrorTargetReached, NoEligibleTets and PassLimit.
Single-tet detection follows `buildOptions.singleTet.enabled`. Pass errors are
measured before each split; a pass-limit return performs no extra final-field
evaluation and does not certify target attainment. Public diagnostics can score
the final cage. Callback exceptions and topology mismatches propagate.

Ordinary requested compaction happens during the initial build before its
bindings; motion-aware separation instead defers compaction until after the
adaptive loop and separation. Final augmented clipping and optional fixed-
topology position optimization follow final topology. The low-level split and
binding functions remain available for caller-defined algorithms.

## Close articulated regions

If disconnected parts share coarse tets in frame 0 but move independently,
defer compaction and final bindings, then call
`separateDeformingRegionsForKeyframes(...)` with at least one matching-topology
animated mesh and `DeformationRegionSeparationOptions::enabled = true`. The
function refines mixed tets, creates persistent topology cuts, applies the
requested deferred compaction, and rebuilds region-restricted bindings.

Classification is based on area-integrated moments of the exact polygons
clipped to each tet. For every disconnected local patch pair, the maximum
sampled-pose RMS residual after fitting one common rigid transform must exceed
the motion threshold. Common translation/rotation is therefore not a split,
while opposing rotations can be detected without centroid displacement. The
final partition first marks source-continuation and unresolved mixed/empty
shared faces as hard MUST-LINK. Within each cage-vertex star, collapse those
transitive groups before deterministic group-level cannot-link coloring. A
cannot-link inside one group remains joined and is reported rather than opening
a source-supported face. Proven source-disjoint groups still separate when they
meet along a face, edge, or point.

Do not use exact single-tet mode for this workflow. Inspect
`deformationRegionSeparationStats.finalMixedTetCount`; unresolved mixed tets
are deliberately retained and reported rather than assigned to one region.
`maxMotionSamples` includes the reference pose; use `0` for all supplied poses
or a value of at least `2`. The repair cannot see unsampled motion and does not
cut a source bridge that remains edge-connected after trajectory-aware seam
welding. Preserve coincident output copies, split-root lineage, realized cut-
face records, and exact/local ownership metadata. Global region IDs are build-
local connectivity diagnostics, not semantic ownership labels.

When creating augmented embedded samples or clipped mini-meshes, use the stored
per-tet clipping domain: exact positive-area source ownership plus one non-
transitive halo from current full-index-shared face neighbors. A copied cut face
contributes no halo, and a remote reconnection must not expand the domain.

## Cooked output

Store at minimum:

- rest cage vertices;
- four indices per tet;
- final binding records or baked cage frames;
- flattened mini-mesh vertex/index buffers and a per-tet range table;
- source/material/attribute metadata required by the renderer;
- per-vertex split roots, explicit full-face cuts, and exact/local per-tet
  source-domain CSR when separation is enabled;
- version and source/settings hashes.
