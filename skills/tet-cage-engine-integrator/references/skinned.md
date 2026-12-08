# Skinned cage integration

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

The API consumes rest vertices, source triangle indices, authored fixed-stride
bone IDs/weights and sampled bone matrices. Configure source and cage influence
capacities independently; neither is restricted to four. DQS requires proper
rigid transforms and preserves original-namespace hemisphere anchors.

## Automatic original-pose feedback and uniform scale

The active header adds `SkinningModel::DualQuaternionUniformScale`, explicit
`normalizeSkinningBindSpace` and `applySkinningBindTransformToFrame`, and
`buildTetCageWithPoseFeedback`. Read the skinned builder README's DQS/bind/feedback
section for ownership, strict limits, serialized binding and supported transforms.
Use the callback overload to validate the complete native GPU transaction.
The coordinator prioritizes each tet's worst failed time and uses spare pose
slots for other observed failures. Neighbor keys are distinct earlier/later
times on the same clip. This improves coverage within the existing caller
budgets; it does not edit animation or relax quality acceptance.
Never substitute animation edits for sampling original poses. After normalization,
set `PoseFeedbackInput::sampleInOriginalBindSpace = true` if the sampler evaluates
the original rig; its default expects canonical API matrices. Normalization rejects
unweighted static rows for non-unit scale. Keep a common posed/world error reference
when comparing normalized and original builds; rest-diagonal percentages change. Matrix-SRV DXR
and Vulkan playback consume the same normalized binding/model metadata.

## Automatic configuration

Call `buildTetCageAutomatically(input, options, poses, search)` to search bounded
initial pose banks, permitted cage settings and influence capacities. The API
retains the explicit construction/playback contract; it does not select a less
strict preset. Source influence counts supply the default preference, within a
separate hard cap. Original animation sampling replaces manual pose selection.
All candidates share selection times and need a fresh independent final holdout.
Failed configurations and holdouts remain recorded; backend/unexpected failures
and global budget stops cannot trigger blind retries or CPU substitution.

The external transaction receives source, construction options, strict validation
options, clipping offset and the preceding cage by move. Complete requested
native optimization after either a refit or a fresh construction. The default
CPU overload reuses the same API helpers. Accepted results retain their selected
fitting bank; failure restores the prepared entry bank. Exact compatible static
bind preparation may occur once, preserving world motion and binding metadata.
Explicit rigid DQS stays strict; allowing both DQS scale variants is a separate
permission. No source animation curves change.

The CLI opt-in is `--auto-build`; its implicit mode is aware, while the API
preserves the supplied `BuildOptions` mode. `--skinning-model auto-dqs` explicitly
permits rigid/uniform-scale classification. `--auto-objective
first-valid|influences|error` exposes first acceptance, lower actual influence
count or lower common-pose reconstruction error; first-valid is the default.
It tries preferred/input capacity across the configured initial pose banks
before expanding capacity for the current cage settings. The hard influence
cap still applies. `--auto-preferred-influences 0` infers the input preference;
`--auto-max-influences` sets the cap. Error ranking can select more influences
for lower measured error. First-valid search does not prove minimum bone count
or best fidelity. Advanced API error ranking/acceptance requires a comparable
common-bank measurement callback; the sample provides it for error mode. Read the
[builder configuration guide](../../../SkinnedTetCageBuilder/README.md#finding-a-build-configuration)
for current defaults, controls, sampler coordinate semantics and JSON reports.

## Experimental penalty continuation

Set `options.skeletonAdaptive.penaltyContinuation.levels = 9` only for an
explicit LBS, rigid-DQS or uniform-scale-DQS experiment; zero remains the default. The API compares unchanged
repair against continuation plus the same repair from identical arriving cages
and poses, using the same influence cap and strict quality checks. Statistics
at `skeletonAdaptiveStats.penaltyContinuation` distinguish the raw trial from the
retained result. A rejected trial restores the exact baseline field. This is a
serial CPU repair experiment, exposed by the builder's `--skeleton-penalty-*`
controls, with no GPU continuation shader;
it does not modify animation, append poses or change runtime formats.

Within continuation, `retainFeasibleCheckpoint = true` preserves a stage that
passes every supplied runtime/normal check if later cleanup loses quality or
increases mean error. Weights and their diagnostics are restored together.
`normalConditioningWeight = 1` optionally adds signed weak-stretch penalties;
its default is zero, preserving the volume proposal trajectory. The soft target
is `normalTargetMultiplier` (default two) times the unchanged hard normal floor.
For a previous-prototype control, set both checkpoint retention and this extra
penalty off. Inspect raw cleanup diagnostics separately from the selected field.
DQS uses local Gauss-Newton models from the existing exact Jacobians; actual
pruned nonlinear positions, volume and singular values decide acceptance.
Anchors stay fixed even at zero live weight and are included in immutable
comparison identities. Preserve model/bind metadata in runtime integrations;
the DQS rigidity and positive-uniform-scale rules are unchanged.

## Choose construction and fitting

- Uniform distributes tetrahedra on a grid; optional error refinement adds detail.
- Adaptive refines the same starting grid from sampled reconstruction error.
- SingleTetrahedron encloses the entire source with one coarse affine region.
- SkeletonAdaptive follows skeleton domains, confines cut bindings and refines
  sampled reconstruction error.
- SkeletonAdaptive with aware policies adds distinct dominant-bone coverage,
  source-continuation collars, face connectivity and sampled quality floors.

Both skeleton presets use one rest-space construction engine. Apply the preset
before tuning `skeletonAdaptive` fields. Independent ordinary region separation,
free-vertex compaction is unavailable for SkeletonAdaptive.
Supply sampled bone matrices for quality evaluation and animation fitting;
construction uses the rest geometry.

```cpp
SkinnedTetCageAPI::BuildOptions options;
SkinnedTetCageAPI::applySkeletonConstructionPreset(options,
    SkinnedTetCageAPI::SkeletonConstructionPreset::Aware);
options.skeletonAdaptive.controlCells = 16;
auto result = SkinnedTetCageAPI::buildTetCage(input, options);
```

Use the original `input.boneSkinningMatrices` for sampled playback. Upload
cage rest vertices, tet indices and bone influences from the same build result.
The builder repairs cage weights without modifying the animation matrices.
Inspect `BuildResult::skeletonAdaptiveQuality`, `skeletonAdaptiveRepair` and
`skeletonAdaptiveStats` for the final cage quality and repair outcomes.
Generate intermediate matrices with the runtime's actual interpolation and include
them in the build input when construction/weight repair should account for them.
Quality measurements cover the supplied samples only.

Skeleton cage repair is enabled by default. `foldRepairMode` selects `FoldOnly`
or the default `ErrorAwarePolish`. `foldRepairFinalPassIterations` defaults to
zero; a positive value opts into an additional LBS/DQS constrained pass after guarded
repair and star fitting. LBS and DQS repair candidates stay within allowed cut
support throughout guarded acceptance, with no later support projection. A positive
final-pass budget also permits a borrowed-support initializer, evaluated after projection
and residual repair. If incomplete, its final field is compared with a guarded
candidate from the same entry field. Both must preserve entry-positive volumes
and entry-passing runtime quality at every supplied pose. Eligible fields rank
by runtime-invalid tets, folded tet/pose observations, minimum signed-volume
ratio, then surface error. A deeper existing inversion is a tie-breaker, not a
veto. If neither field is eligible, retain the entry field. Topology, influence
capacity and cut support remain fixed; strict final acceptance is unchanged.
The constrained residual step itself accepts only fewer folded tets after
reevaluating stored float rows.

`buildTetCageWithPriorities` evaluates influence budgets using hard limits and
lexicographically ordered `FoldCount`, `BoneInfluenceCount` and `MeanError`
objectives. `preferredInfluenceCount = 0` derives the starting budget from the
input's actual positive unique influences per vertex, excluding padded slots
and unused rig joints. Pruning keeps the largest weights and renormalizes.

The sample imports one glTF/GLB skin namespace and obtains bind pivots from
inverse bind matrices. Fixed rigid attachments reuse an ancestor joint with one
weight; independent node motion appends helper bones. Retain the complete matrix
table in runtime integrations; original-skin-only sample viewers cannot play
appended helper exports. Texture bytes are optional for construction. Morph
animation is outside the adapter and its sampled-quality coverage.

```text
SkinnedTetCageBuilder.exe input.glb cage.obj --auto-build --skinning-model lbs --write-clipped-tet-surfaces fragments.obj --threads 0
```

Ordinary and both skeleton presets support CPU/sample-side D3D12 Adam and shared
budget stopping. Uniform/Adaptive and both skeleton presets support conforming
post-optimizer retries; SingleTetrahedron stays one tet. Each topology gets fresh
optimizer state. Compare the installed sparse field on all supplied poses and
retain the complete best valid asset after later failed attempts.

## Budgeted quality search

For bounded quality search, set `BuildConfigurationSearchOptions::maximumExportedTets`
and the `MeanError` objective with a common-pose `measureError` callback. The API
supplies generic refinement/fitting profiles or accepts explicit
`BuildConfigurationSearchProfile` alternatives (root cells, mean/max-distance
targets, star sweeps/iterations and optional Adam iterations). Scale-relative
distances use the active source diagonal. Every completed transaction and final
field must fit the exported budget; this is separate from the constructor's
full-volume working cap. Oversized attempts are recorded as `OutputTetBudget`
and can guide bounded distance bisections. All strict dense/holdout gates remain.
The CLI exposes `--auto-max-tets`, repeatable `--auto-search-profile` or
`--auto-search-profile-percent`, and `--auto-budget-refinements`. Prefer the
generic defaults before supplying explicit portfolios; do not encode asset names
or change source motion to obtain a pass. Existing Adam settings/backend and
skinning model are inherited; only the profile's Adam iteration budget varies.

## Output and renderer handoff

`tetVertices` and clipped `vertices` are rest positions for skinning and affine
placement. Preserve source-triangle provenance, cut indices, source/retained cage
bone namespace, source influences and DQS anchors. Ancestor cage LOD coarsens cage
controls while authored fragment weights retain fine motion. Fallback reason
closure applies to every descendant of a marked original triangle.

Pass `&result.skeletonAdaptiveQuality` to paired OBJ export helpers whenever
`result.skeletonAdaptiveStats.executed`, including the aware selector. Treat
sampled quality as a contract over supplied poses, not continuous-time proof.
Cage and fragment exports each use a single rest-position stream.
The skinned DXR viewer supports hybrid direct/affine rendering; Vulkan is affine
only, and the comparison sample supports LBS. Respect each renderer's documented
restrictions and exact direct/affine border snapping.

## Detailed contracts

- [Mode overview and full builder reference](../../../SkinnedTetCageBuilder/README.md)
- [Skeleton policies](../../../SkinnedTetCageBuilder/README.md#skeleton-construction-policy-contract)
- [Selectors](../../../SkinnedTetCageBuilder/README.md#unified-skeleton-selectors-and-presets)
- [Quality and DXR playback](../../../SkinnedTetCageBuilder/README.md#adaptive-quality-transport-and-dxr-playback)
- [Cage LOD](../../../SkinnedTetCageBuilder/README.md#adaptive-cage-lod)
- [Budget controls](../../../SkinnedTetCageBuilder/README.md#shared-bounding-box-relative-reconstruction-error)
- [Adaptive retries](../../../SkinnedTetCageBuilder/README.md#adaptive-post-optimizer-refinement-retries)
- [Hybrid border snapping](../../../SkinnedTetCageDXRSample/README.md#mixed-directaffine-border-snapping)
