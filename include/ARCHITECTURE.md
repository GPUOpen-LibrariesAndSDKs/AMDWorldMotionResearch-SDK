<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# API architecture and algorithms

This reference explains the reusable implementation in `TetCageAPI.h`. Sample
I/O, GPU device ownership and rendering remain outside the header. The project
READMEs contain run commands; option declarations remain the exhaustive reference.

The header-only API has a single include entry point and five companions.
Shared foundations are separate from the keyframe and bone-animation workflows;
GPU and OMM support are conditional. All six headers form the distribution.
Internal fold-ordering and constrained-residual helpers retain one shared
implementation, also reused by the comparison harness.

## Header layout

Include `TetCageAPI.h` and keep all six API headers together in your include
directory. The entry header applies the existing feature macros and loads only
the selected workflows and optional modules. Include companion headers through
this entry point so every translation unit uses the same feature configuration.

| Header | Responsibility |
|---|---|
| `TetCageAPI.h` | Feature selection and the public include entry point. |
| `TetCageAPI_Base.h` | Shared types, math, geometry, clipping primitives, threading and numerical foundations. |
| `TetCageAPI_Keyframe.h` | Static and matching-topology keyframe construction, bindings, adaptive refinement and CPU fitting. |
| `TetCageAPI_Skinned.h` | Bone-animation construction, LBS/DQS weights, repair, CPU fitting, pose feedback and automatic configuration. |
| `TetCageAPI_OMM.h` | Optional portable OMM types, conservative rebaking and encoding. |
| `TetCageAPI_D3D12.h` | Optional GPU types, resources, embedded compute shaders and builder acceleration. |

The dependency order is base, optional OMM, selected animation workflows, then
optional D3D12. The base has no dependency on either animation workflow. The
companions are included once and do not include one another. OMM fields and
clipping hooks remain conditional in the workflow records and shared clipping
paths; ordinary clipping has one implementation per existing workflow contract.

No feature macros selects static/keyframe only. Define
`TETCAGEAPI_ENABLE_SKINNED` for bone animation, or both workflow macros for both
APIs. `TETCAGEAPI_ENABLE_OMM` and `D3D12_GPU_SUPPORT` retain their existing opt-in
semantics. CPU builds do not load the GPU header or require Windows headers.
OMM-disabled builds do not load the OMM header. Public namespaces, call signatures,
defaults and ownership rules are unchanged. CMake installs all six headers.

## External optimizer boundary

`SkinnedTetCageAPI::external` owns portable rest-mesh/sample preparation, DQS
cache conversion, whole-tet priority batching and sparse checkpoint policy.
Opaque preparation handles keep implementation records private; the optional
D3D12 module packs their existing payload directly. Mesh and DQS cache copies
share immutable owned storage. Scalar batching queries avoid diagnostic copies.

`AdaptiveGpuOptimizationSession` borrows the input, seed and options until its
single final installation. They must stay alive and unchanged. Its mesh/DQS views
borrow the fixed-address session and cannot outlive it. Checkpoints retain the
same bone eligibility, descending-weight top-N pruning and renormalization,
saved DQS references, entry-quality guard, repair and budget scoring.
`buildWithExternalOptimizerRefinement` owns bounded retry/selection policy and
verifies fixed rest geometry around the supplied optimizer callback.

The sample's `GpuAssistD3D12.h/.cpp` uses these supported operations without
accessing API `detail` namespaces. It continues to own adapter/device selection,
resources, command recording, queues, submission and synchronization. This
boundary changes code ownership; numerical methods, animations and quality
thresholds are unchanged.

## Qualification scope

The current engineering acceptance target prioritizes dense original-animation
LBS/DQS success across the complete positive validation matrix, with fidelity close
to the reference implementation on its original evaluation models. The paper's exact
32-pose reproduction remains a reference measurement. Dense correctness and
local/temporal quality determine promotion; a closer sparse-sampling score does
not waive a regression. Construction/fitting, feedback and independently held-out
validation have separate coverage; finite sampling does not certify all times.

This target is not yet complete. Existing algorithms and default sampling are
described below and in the builder/runner guides. The mean-distance and capped-
support refinement from the paper32 experiment remains external research code;
it is not part of this header. Automatic configuration below reuses the current
repair methods; it does not integrate that external paper experiment.

## Automatic configuration ownership

`buildTetCageAutomatically` owns the bounded parameter portfolio, typed failure
routing, input-frame-bank isolation, candidate eligibility/selection and fresh
holdout epochs. It reuses original-pose feedback and weights-only fixed-cage
repair before reconstruction. Geometry stays shared across attempts; original
frame tables are moved into a restoration guard rather than copying the model.
The selected fitting bank is retained on success; failure restores the prepared
entry bank. Samplers keep the original animation immutable. New compatible
static bind normalization uses the existing atomic operation once, preserving
posed source points and palette metadata. Existing prepared samplers retain
their original/API-space flag semantics.

Constructor and final-validation options remain separate. Normal, volume and
shape floors cannot be lowered. Accepted fields also satisfy the hard influence
cap and normalized unique positive rows after pruning. The requested preset,
coverage/connectivity requirements and skinning family stay fixed. Explicit
rigid DQS remains strict; allowing both DQS scale variants is an explicit
contract, validated from matrices without asset identities.

The five-argument transaction callback receives construction options, validation
options and the prior cage by move. The sample completes native GPU work after
construction or refit on every transaction; no CPU replacement is hidden. Typed
construction/structure/feedback failures can advance the portfolio; unsupported
input, unexpected errors and backend failures fail closed. JSON retains all
attempts, actual fitting times and started/completed transaction counts.

`BuildConfigurationSearchOptions::maximumExportedTets` is a hard limit on the
returned field, distinct from the skeleton constructor's full-volume working
limit. Every completed construction/refit is checked before feedback validation
or error scoring, and the final frozen field is checked again. Oversized results
use the nonfatal `OutputTetBudget` classification and retain their actual count.
`BuildConfigurationSearchProfile` couples root resolution, mean/max-distance
refinement targets and star/optional Adam effort. Relative distances use the
active indexed source diagonal, excluding unused vertices. Error search with an
output budget supplies generic profiles unless the caller provides its own;
existing first-valid/unlimited behavior is retained. Bounded measured-distance
bisections can explore between selection-valid and oversized fields without
assuming monotone tet counts. Preset, skinning family, backend, source animation
and runtime quality floors remain fixed. Each profile still uses the shared
selection bank and final independent holdout; no external asset recipe is needed.

Selection uses common original times. Final frozen-field holdouts exclude
fitting and selection times and require adequate new coverage per animated
clip. A failed holdout may enter a later bounded selection epoch only with a
new finer independent holdout. Static inputs are reported separately.

Once a selection-valid candidate exists, the controller reserves the final 20%
of a finite time budget for independent validation. A late first candidate goes
straight to holdout under the unchanged hard deadline; the reserve cannot cut
construction short before any feasible field exists. First-valid mode validates
immediately. The selected field must finish its complete holdout before export.

Before the first invalid/uncovered/folded-count improvement, a failed field earns
an automatic inactivity allowance equal to the larger of a generic portfolio
time share and twice its measured initial build/validation cost. This permits a
refit plus cold rebuild without letting an unproductive attempt spend the whole
budget. Count improvement removes that time allowance. The existing separate
three-round guard stops consecutive validated rounds lacking count or meaningful
worst-margin improvement, allowing two short setbacks before abandoning repair. Setting maximumStalledFeedbackRounds=0 disables both
automatic progress guards; explicit attempt and hard global limits remain.
First-valid search retains the preferred capacity across configured initial
pose banks before expanding it for the current cage settings. Error-ranked
search still interleaves capacities; influence-priority ordering is unchanged.

Cooperative checks run between CPU star colors, repair/penalty sweeps,
constrained residual iterations, CPU Adam steps and pose-validation batches.
Typed budget exceptions pass through numerical proposal/retry guards; other
rejection and rollback behavior stays unchanged. Returned policies restore the
caller execution callback instead of retaining search-stack references.
External native transactions remain synchronous and own their GPU completion;
checks never destroy in-flight GPU work.
No invalid candidate is published on exhaustion. Advanced comparable error
ranking is callback-owned; first-valid CLI search does not imply global
optimality or near-reference/local-motion fidelity. See the [configuration guide](../SkinnedTetCageBuilder/README.md#finding-a-build-configuration).

## Independent binding limits and exact-pose comparisons

`SkeletonAdaptiveOptions::initialCageInfluenceCount = 0` preserves coupled
initial/final binding limits. A positive value limits only freshly bound
positive weights, keeping the highest weights and renormalizing before padding
to `cageInfluenceCount`. Repair may use the full final capacity. Invalid initial
limits fail; automatic capacity portfolios respect the explicit initial limit.
The source-point neighborhood remains separately controlled by
`bindingNeighborCount`. Default callers retain their previous behavior.

The sample can serialize/import exact original-bind matrix banks, including
palette identity, times and clip metadata; the header remains format-neutral.
Fixed-cage comparisons reuse the public `repairSkeletonAwareRuntimeValidity`
transaction with complete adaptive ownership metadata. Geometry and topology
remain unchanged, and rejected strict repair does not commit a partial field.
The external-reference comparison adapter reuses current clipping helpers to
construct that metadata and calls the public repair, without duplicating a
solver or admitting rejected output as an accepted cage.

## Experimental penalty continuation

`SkeletonAdaptiveOptions::penaltyContinuation.levels` defaults to zero. When
enabled, repair snapshots its arriving sparse corner field, runs the unchanged
repair as a baseline, restores the same field and runs a continuation stage
followed by the same repair. Mesh, cut support and original pose matrices remain
shared and immutable; fingerprints verify the matched entry and immutable data.
Only mutable repair payloads are copied. Default-off repair takes its original
path without comparison storage. LBS, rigid DQS and positive-uniform-scale DQS
share the same checkpoint and full-field eligibility logic.

The serial corner-block stage uses exact clipped support area with a configurable
area floor, longest rest edge and the existing volume margin. Penalty strength
starts at `initialWeight` and increases fourfold per level. Both fidelity and
penalty use common area/diagonal normalization. A quadratic fidelity surrogate
and affine squared volume hinges drive simplex-projected FISTA with active-set
backtracking. Final acceptance evaluates true area-weighted L1 position error
plus the penalty after largest-weight pruning and renormalization to the caller's
existing influence capacity. Existing per-star quality guards remain active.

DQS replaces affine bone-position columns with the existing exact DQS weight
Jacobians, rebuilt at every corner/sweep update. Its quadratic fidelity model
is centered at the current weights, and volume/stretch hinges are local
linearizations. FISTA solves this local Gauss-Newton model; it does not assume
nonlinear DQS energy is convex. Bounded true-loss backtracking evaluates the
actual pruned DQS corner and every affected original pose. Never-active model
terms bound only the local model; the full nonlinear energy is always checked.
The compact derivative palette includes the fixed reference at zero weight when
needed. Uniform-scale derivatives reuse the same evaluator. Matched-entry and
immutable-data fingerprints include the DQS model, normalization epsilon and
all fixed anchors; checkpoint restoration retains those anchors too.

The default `retainFeasibleCheckpoint = true` saves a continuation field only
after every original supplied pose passes the existing runtime floors and
normal threshold. Each internal exploratory/guarded attempt owns its checkpoint.
After the unchanged cleanup, a failing or higher-L1-error field yields to this
fully feasible field before the ordinary complete-field selector. Corner data,
stats and repair rows are restored together; final quality/provenance is then
computed from the selected field. Source matrices, rest topology and the source
pose table are shared, not copied. Disabling the checkpoint with zero normal
weight reproduces the prior volume-only prototype.

`normalConditioningWeight` defaults to zero. Positive values add squared weak-
stretch hinges to the proposal and true objective. The existing Jacobi quality
routine optionally returns its singular modes; default validation uses the same
singular values and acceptance predicate. A fixed corner changes the affine map
by `deltaPosition * restBarycentricGradient^T`, yielding directional stretch
derivatives from left/right singular vectors. The weakest mode is signed
negative for inverted tets; unsigned stretch would resist crossing the collapse
needed for unfolding. The soft target is `normalTargetMultiplier` times the
unchanged floor. FISTA/backtracking uses affine mode surrogates, then actual
stored-field singular values and L1 decide acceptance. No second SVD validator
or alternate normal-quality policy is introduced.

The complete trial must preserve every baseline-positive pose, every passing
runtime-quality observation and every passing normal-transport observation,
even under a weaker configured runtime policy. Unresolved folds cannot worsen.
Eligible trials rank invalid/folded tet counts before true L1 mean error; otherwise
the exact baseline field and diagnostics are restored. The existing strict
quality rejection runs on the selected field. Statistics retain both raw routes
and rejection reasons. The current exploratory/guarded fallback reruns the stage
from the original entry; counters describe the selected internal attempt and
route timings include the retry. Caching this identical stage is a future
performance improvement. A volume hinge alone does not ensure normal transport.
No animation edits, new poses, topology changes, hidden bone limit or GPU
continuation shader implementation are introduced. Current downstream optimizers and
runtime readers retain their existing contracts; this comparison covers repair.

## Public surfaces and ownership

The optional `normalizeSkinningBindSpace` preparation moves a common static
uniform scale into rest coordinates and compacts the positive-source bone
palette before cage LOD. Bone-based surface-exclusion selectors follow the compacted palette while source vertex/triangle identities stay fixed. Its persisted `SkinningBindTransform` maps frames
only after the original hierarchy has been evaluated. It validates all supplied
frames before commit and rejects animated/nonuniform scale. Non-unit normalization
also rejects unweighted static rows before mutation. No animation keys
or curves are edited.

`buildTetCageWithPoseFeedback` wraps the complete CPU or external/GPU build
transaction with bounded original-pose evaluation. A caller sampler supplies a
validation pool and authored key times; the coordinator prioritizes the worst
failed pose per tet. Distinct worst-per-tet times consume the budget before
their authored-key neighbours, so one tet's neighbourhood cannot displace another
tet's observed worst failure. Spare slots cover other detected failures.
Selected neighborhoods include distinct earlier/later authored keys when enabled
and budget permits; an exact key is not its own neighbor. One reusable score per validation
pose avoids retaining every tet/pose failure. It appends frame tables to
the caller's input, reports each round separately from construction quality,
and rejects exhausted limits. Ordinary `buildTetCage` behavior is unchanged.
The default CPU feedback overload first calls `tryRepairPoseFeedbackCage` to
refit the preceding skeleton cage against newly appended frames, preserving its
geometry, cut ownership, fragments and influence cap. An invalid refit falls
back to full construction. CPU Adam and post-optimizer refinement requests keep
fresh construction. A four-argument external transaction receives the previous
`BuildResult&&` without copying it; three-argument callbacks retain their cold
behavior. The sample uses the four-argument form and executes native GPU Adam
after refitting or reconstructing, before feedback validates the result. This
does not change any standalone fold-repair solver or acceptance threshold.
An engine supplies its original sampler and automatically enumerated dense/key
times; the coordinator selects actual feedback constraints without a pose picker.
Set `PoseFeedbackInput::sampleInOriginalBindSpace = true` for raw original-rig
matrices after normalization; otherwise the sampler must return API-space frames.
The CLI sets that flag itself. Normalization changes rest-space references;
use an explicitly common error reference for comparisons across this preparation,
and convert budgets rather than comparing default rest-diagonal percentages.

`SkinningModel::DualQuaternionUniformScale` retains positive isotropic bone
scale alongside the rigid DQ. Its unsigned scale mean multiplies the rest point
before normalized rotation and translation. Forward/reverse weight Jacobians,
CPU repair/Adam and native D3D12 reconstruction/Adam include scale derivatives.
Rigid DQS remains strict; shear, reflection and nonuniform scale are rejected.
API D3D12 DQ and cached blend records use 48-byte strides; host uploads must be
rebuilt. The skinned DXR/Vulkan viewers keep their matrix upload formats and
apply matching model/bind metadata. Finite pose checks do not certify all times.

`TetCageAPI` contains static/keyframe geometry, clipping, binding, diagnostics
and cage-position optimization. `SkinnedTetCageAPI` adds rest-space skeletal
construction and influence fitting. OMM support is opt-in through
`TETCAGEAPI_ENABLE_OMM`; D3D12 support is guarded by `D3D12_GPU_SUPPORT`.
Use consistent feature definitions across every translation unit.

Inputs are ordinary caller-owned arrays. Results own their vectors; borrowed
source views and GPU interfaces must survive the synchronous call. File names,
OBJ records and GLB material conventions belong to adapters. Reused worker-local
scratch avoids allocating a new polygon, influence row or converted mesh in
inner loops without creating a cross-call geometry cache.

A static mesh starts from `TriangleMesh::positions` and `indices`, followed by
`buildCage`. Skinned construction consumes `BuildInput::sourceBindVertices`,
original triangle indices, fixed-stride source influences and sampled skinning
matrices. Skeleton construction also needs the bone hierarchy. The result's
rest cage, influences and per-tet fragments form one coherent asset; preserve
its ordering and namespace when serializing.

Current skeleton construction reports through `BuildResult::skeletonAdaptiveStats`,
per-tet `tetSkeletonRuntimeDiagnostics` and explicit domain/role/LOD arrays.
`BuildOptions` exposes only supported construction selectors; ordinary rest-space
compaction remains independent of skeleton policy presets. Runtime repair and
pose feedback evaluate the original sampled animation against the rest cage.
They do not construct an inverse-posed cage. DQS hemisphere references remain
part of the forward skinning and serialization contract.

## Minimal array integration

```cpp
TetCageAPI::TriangleMesh mesh;
mesh.positions = applicationPositions;
mesh.indices = applicationTriangleIndices;
TetCageAPI::CageBuildOptions options;
options.buildBindings = true;
TetCageAPI::CageBuildResult built = TetCageAPI::buildCage(mesh, options);
```

For skinned arrays, enable the skinned header surface consistently and populate
`BuildInput` with rest positions, triangle indices, fixed-stride bone IDs/weights
and the sampled matrix table. Call `SkinnedTetCageAPI::buildTetCage` with an
explicit `BuildOptions::topology.mode`; apply a skeleton preset before overriding
`options.skeletonAdaptive`. File parsing is deliberately outside this sequence.

## Tetrahedral representation

A tet with rest corners r0..r3 defines the basis B0 = [r1-r0, r2-r0, r3-r0].
For a rest fragment point p, solve q = inverse(B0)*(p-r0). The four barycentric
weights are (1-q.x-q.y-q.z, q.x, q.y, q.z). Given posed corners c0..c3,
reconstruct p' = c0 + B1*q, where B1 = [c1-c0, c2-c0, c3-c0]. This is one affine
map per tet, even when its corner trajectories come from nonlinear skinning.

The renderer can therefore build a static BLAS in reference-local coordinates
and animate only its instance transform. A nearly singular or inverted posed
tet can produce invalid geometry/normal transport, so reconstruction distance
alone is not a sufficient quality criterion. Affine shading normals use the
inverse transpose of the linear map; tangent directions use the linear map.

## Construction and clipping pipeline

Grid paths build a padded lattice and cull cells with no owned source surface.
One-tet construction chooses a containing tetrahedron instead. Binding,
refinement, separation or compaction run according to the selected workflow,
then final clipping uses the finalized topology and ownership.

Clipping intersects each candidate source triangle with the tet half-spaces.
The polygon carries interpolated positions, attributes, influences and source
correspondence through plane intersections, then triangulates into a per-tet
mini-mesh. Candidate acceleration structures avoid testing every source triangle
against every tet. Source triangle IDs stay in the original input domain.

Non-augmented tets define occupancy and error samples. An outward clipping
plane offset can add a small overlap to exported fragments; that export offset
must not be mistaken for a different reconstruction surface. Where cuts exist,
exact local ownership plus an immediate full-face-neighbor halo limits clipping.
The halo does not traverse a deliberately cut face or expand through a whole
connected component.

## Keyframe bindings and position fitting

A triangle-frame binding stores a cage point in a selected local source-triangle
frame; PCA binding uses a nearby source-point neighborhood and falls back when
degenerate. Evaluation uses the same source vertex/triangle ordering in each
keyframe. Adaptive splits change cage topology and require regenerated bindings.

`refineCageForKeyframes` owns adaptive static/keyframe construction on an
already built reference cage. `KeyframeMeshSequence` supplies borrowed later
meshes without file I/O or retained frame tables. The API aggregates errors,
selects high-error parents, performs one-to-four refinement and rebuilds
bindings; the sample maps options, streams OBJ input and reports progress.
`AdaptiveKeyframeRefinementOptions` bounds passes, target RMS/maximum error,
selected-parent fraction/count and optional normal ranking. The result owns
the build, pass statistics and stopping reason. It preserves disabled/no-frame/
single-tet behavior, score/tie ordering, original cull/compaction metadata and
the pre-compaction snapshot. Rebinding never reruns compaction. Pass errors
precede each split; no extra post-limit evaluation is implied. Source meshes
are immutable and the coordinator retains no caller callbacks.

The position optimizer reconstructs embedded samples through tet barycentrics
and compares them with their source-triangle correspondences in a target
keyframe. The data gradient scatters residuals to the four tet corners through
those weights. Anchor, edge, volume and Laplacian terms regularize the result.
Adam/AdamW or momentum SGD update positions on fixed connectivity. Best-cage
tracking evaluates the full data term so a stochastic final iterate need not
be the published cage. Regularizers do not prove inversion-free animation.

## Skeletal skinning and influence fitting

LBS computes a weighted sum of transformed rest points. Rigid DQS converts proper-rigid
matrices to dual quaternions, aligns signs to a deterministic reference and
normalizes the blend with a cancellation guard. Scaling/shearing matrices or
cancelling blends violate that rigid-DQS contract. The explicit uniform-scale
model retains positive isotropic scale as described above. Persist reference
bones in the exported palette, including references absent from retained
positive weights, and retain its original-rig binding when normalized.

Source skinning and cage skinning have separate influence capacities. Source
attributes/influences are interpolated into fragments; output pruning does not
justify truncating input to four bones. Explicit static rows represent identity
motion where the selected path supports them.

The skinned optimizer fits cage bone weights against supplied animated source
samples while rest vertices and topology stay fixed. Its dense softmax field
uses clipped fan-triangle centroid samples weighted by area; published sparse
weights are pruned and stored as floats. The returned-cage polygon-vertex
metric and sampled quality must be evaluated on that installed sparse field.
A lower dense training loss can coexist with worse sparse reconstruction.

## SkeletonAdaptive engine and explicit policies

A coarse Freudenthal lattice inside a padded cube is refined by conforming
Maubach bisection. A control lattice supplies comparison error/size budgets.
Modified-Shepard source-point binding combines authored influences within the
permitted source domain, then limits the cage row to its configured capacity.
Point-neighbor count is independent of bone influence capacity.

Dominant-bone source domains, hierarchy or sampled-motion features distinguish
independent parts. Corner cuts duplicate coincident cage positions and restrict
each copy's source candidates. True source-continuation contacts veto cuts.
The conformity closure can split beyond a criterion depth; full-volume tet
limits bound closure as well as requested refinement. Empty guard cells support
construction decisions and are removed before publication.

The aware preset adds distinct source-supported dominant-bone coverage, joint
continuation collars, connectivity and sampled runtime requirements. Coverage
uses deterministic matching between required bones and supported tets; it does
not imply a pure one-bone field. Connectivity policy can veto cuts and cannot
create a bridge through empty space. These policies share one construction
engine and one terminal publisher.

Aware is a structural-policy preset, not a promise of lower reconstruction error
or fewer folds. Its coverage, continuation and connectivity constraints can need
more tets or reject a model that adaptive accepts. Adaptive is the usual starting
point; opt into aware when these structural requirements matter. Compare quality
under matched construction budgets, poses, influences and error definitions.

Fixed-rest fold/quality repair changes weights with touched-star guards. It
protects previously passing tet/pose criteria and keeps each restricted cut
corner on its entry support during guarded updates. Component proposals use
common eligible joints. Acceptance evaluates the pruned, stored float rows;
there is no later support projection that can reopen accepted folds. Residual
DQS stars receive bounded single-joint direction trials when the optional final
solver is disabled: hard capacity
pruning can defeat a dense gradient step. These trials keep the same candidate
support, fixed hemisphere references, stored-float evaluation and complete-star
guards; they do not activate the optional final pass.

Opting into the LBS/DQS final pass also permits a broader borrowed-support
initializer. Projection and residual solving are part of its candidate
evaluation. Before publication, validate the complete confined float field and
preserve entry-passing poses. If recovery is incomplete, compare a guarded
candidate built from the same entry field with the same post-fit/residual
budget. Require both final candidates to preserve every entry-positive volume
and every entry-passing runtime-quality observation. Rank eligible fields by
runtime-invalid tets, folded tet/pose observations, minimum signed-volume ratio,
then surface error. A more negative unresolved fold affects ranking only after
the counts tie. If neither candidate is eligible, retain the entry field. Strict
final acceptance and the more conservative per-step guards remain unchanged. Shared
post-processing avoids separate fitting or export implementations; statistics
describe the retained candidate and verbose logs record additional trials.
Fidelity fitting can recover error after repair: LBS uses constrained quadratic
simplex fitting; DQS uses an analytic point-weight Jacobian with projected,
backtracked nonlinear steps. Independent corners can run by deterministic
vertex coloring. Finite local searches can fail even when a feasible field
exists; no sampled test certifies unprovided poses.

The optional LBS/DQS constrained final pass runs after repair and star fitting. Its support
retains current positive influences within the cage capacity and permitted cut
domains. It accepts only a reduction in folded tets after reevaluating stored
float weights, while preserving previously passing quality criteria. Its
iteration budget defaults to zero. LBS retains its linear point map; DQS
uses the actual normalized rigid-dual-quaternion map and analytic weight
Jacobian in the same bounded optimizer and line search. Cancellation trials
are rejected, persisted sign references stay fixed, and derivative scratch is
reused per sparse support row. Call-local ranked-support scratch retains
capacity between vertices; no shared or persistent mutable scratch is introduced.

Opt-in `SkeletonRepairSupportPolicy::Automatic` evaluates protected and
cross-domain weight repair from the identical entry field. `Protected` remains
the default; cross-domain permission is explicit. The same builder/source cache,
geometry, pose matrices and hard influence cap serve both candidates. Only mutable
field/repair payloads are retained. A caller-owned `BuildInput::repairSelectionPoses`
uses the existing `PoseFeedbackInput` evaluator, streamed one matrix frame at a
time, with bone-namespace, finiteness and bind-coordinate checks. No validation
pose is silently omitted or turned into a fitting pose. Its lifetime covers the
synchronous operation. Selection compares original fitting poses too, checking
float LBS playback alongside the existing double diagnostics, or the unchanged
normalized DQS model/reference anchors. It preserves protected passing quality,
normality, positive observations and per-tet fold severity before ranking counts
and fitting surface error. Ties retain protected repair. Strict policies also
reject unresolved selection-pool failures. Binding permission masks are restored
on every exit; geometry/source ownership never changes. Diagnostics retain both
quality summaries, actual influence counts and the matrix fingerprint. This CPU
prototype adds no shader format; CPU/native optimizer pipelines are not yet qualified.

Influence-budget selection uses hard fold/error/capacity limits before an
explicit lexicographic objective order. The preferred starting budget defaults
to the input's maximum positive unique influences per vertex, independently of
rig size or padded stride. Each candidate uses the same supplied motion and
error definition; pruning keeps the largest weights and renormalizes.

## Quality and optimizer stopping

Signed-volume ratio tests orientation/volume relative to rest. Shape measures
posed volume against edge scale. Normal-transport policy also checks the
smallest singular value of the rest-to-posed map. Failure reasons are carried
at tet and original-triangle level so renderers can choose direct fallback or
reject an affine-only asset. Repair can increase reconstruction error.

Shared skinned diagnostics compare directly skinned source points with their
tet-barycentric reconstruction, using area-weighted clipped polygon vertices.
Percentage budgets divide distance by the active source rest bounding-box
diagonal, excluding unused/excluded vertices and cage padding. Budget stopping
checks all enabled limits and all supplied poses on sparse candidates, not the
latest minibatch objective. A compliant initial cage needs no Adam updates.

Post-optimizer retries are a separate coordinator: score the installed result,
refine eligible high-contribution regions within caps, rebuild necessary data
and optimize again. Candidate selection uses final sparse scores and quality.
SingleTetrahedron cannot grow topology. Mandatory construction repair is not a
retry and can run even when the retry count is zero.

## Optional source correspondence and OMMs

Set `ClipOptions::outputSourceTriangleBarycentrics2D` for static/keyframe clips
or `BuildOptions::outputSourceTriangleBarycentrics2D` for skinned construction.
`sourceTriangleForTriangle` retains original IDs and
`sourceTriangleBarycentrics2D` stores a pair per local vertex; disabled output is
empty. Sample OBJ writers do not serialize these pairs.

For a clipped vertex in source triangle (p0,p1,p2), optional 2D coordinates
(u,v) mean p = (1-u-v)*p0 + u*p1 + v*p2. Original-triangle IDs plus these pairs
allow applications to reconstruct source attributes independently of OMM.
Corners belonging to different original triangles remain distinct.

OMM resampling maps each child fragment's microtriangles into the original
triangle's barycentric domain and derives conservative opacity coverage from
the source OMM. Encoded special references are preserved; generated entries
are deduplicated and ordinary/OMM geometry streams are separated for BLAS input.
Returned payloads own their bytes and descriptors. API OMM support does not
imply that every sample renderer consumes it.

## Hybrid source-normal interpolation (sample)

In Hybrid, **N** switches affine tet normals and source-skinned normals. A normal-only
compute pass skins original source vertices once per copy; the raster vertex
shader interpolates three source results with saved barycentrics while positions
remain tet-affine. Normal/tangent resources are DEFAULT heap buffers. Source
tangent work and fragment tangent reads are skipped when unused by normal maps.
The title/HUD retain the N-key hint. Geometry, source animation and shadows are
preserved. Full mode retains source-mesh LBS shading; this option is LBS-only.

### Exact clipped-vertex reuse

Keyframe and skeletal clipping share deterministic exact remapping in Base.
Applications can use `TetCageAPI::vertex_reuse::makeExactVertexRemap` and
`compactExactVertexTuples` for indexed packing without depending on private
implementation namespaces. Hash/equality callbacks compare original indices;
equal payloads need equal hashes, and equality must include every rendering and
deformation field. Apply the returned `oldToNew` to triangle indices and the
ascending `first` representatives to all parallel attribute arrays.
Compaction reuses complete emitted float payloads within one tet and preserves
triangle order/provenance. Skeletal comparison includes all bone IDs and weights;
both paths include every attribute channel. It performs no tolerance weld,
position adjustment, weight pruning or averaging. Per-vertex source-relative
barycentric output retains triangle domains; OMM partition indices follow any
remap. Consumers must follow triangle indices, not assume source-triangle vertex
blocks. The Hybrid raster packer also preserves material seams and source-normal
functions while sharing compatible corners. Geometry remains identical per
triangle corner even though local vertex counts and index values can change.

## Parallel execution boundaries

Independent queries, clips and samples use bounded workers and local scratch.
Deterministic reductions or ownership rules keep publication coherent. Mutating
repair/separation proposals require conflict or touched-star checks; launching
all of them concurrently would violate those guards. GPU acceleration covers
selected math, not every construction or acceptance stage. Refer to the builder
architecture guides for CPU versus D3D12 execution and measured recipes.
