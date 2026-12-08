<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Skinned builder architecture and algorithms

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
optimality or near-reference/local-motion fidelity. See the [configuration guide](README.md#finding-a-build-configuration).

## Bind normalization, scale-aware DQS and feedback ownership

The self-contained API header owns `SkinningBindTransform`, explicit pre-LOD
`normalizeSkinningBindSpace`, frame remapping and the bounded
`buildTetCageWithPoseFeedback` coordinator. Normalization validates all matrices
and allocation capacity before in-place geometry/palette commit; it does not
copy the large source mesh. The sample importer supplies immutable original
glTF sampling and authored key times. Feedback appends selected original frame
tables, preserving their ownership for subsequent GPU optimization and reports.
The full-transaction callback validates after external optimizer completion.
Its fourth argument receives the preceding candidate by move. The API's shared
`tryRepairPoseFeedbackCage` refits that fixed skeleton cage against all appended
frames before a cold rebuild. It retains topology, ownership, fragments and
capacity. Failed/invalid refits fall back to construction. The sample executes
native GPU Adam after either route; seed reuse never replaces a GPU transaction.
CPU Adam and post-optimizer refinement retain fresh construction. The default
CPU API overload uses the same refit helper without requested Adam/refinement;
existing three-argument external callbacks retain cold-build behavior.
The API adds distinct worst-per-tet times before their authored neighbours,
then fills spare slots with other observed validation failures, within the same
caller limits. Authored-key
neighbors are strictly distinct times on the same clip. Existing frame tables
are not resampled or edited; selected original poses are appended.

`DualQuaternionUniformScale` shares rigid-DQS hemisphere normalization,
reference bones, repair and sparse pruning, but retains positive isotropic bone
scale. Scale is blended without hemisphere signs; point and analytic weight
derivatives include that factor. Embedded D3D12 shaders mirror sparse source,
dense/fixed cage and cached optimizer evaluation. The API GPU DQ and cached
blend records now have a 48-byte stride: the added float4 stores scale or
scale-sum/weight-mass. Hosts must rebuild their uploads. Matrix upload formats
and the viewers' constant-buffer layouts are unchanged.

The shared sample binding serializer is `utilities/SkinningBinding.h`; the API
keeps its own self-contained public record and adapters serialize equivalent
fields. `sbind 1 <factor> <originalBoneCount> <runtimeBoneCount>` and indexed
`sbone <outputIndex> <sourceBone>` rows must agree between cage and fragments.
Pose feedback quality is separate from construction-frame quality and cannot
claim continuous-time certification. Rebuild/pose limits fail closed.

The adapter's independent holdout path reuses this coordinator with an already
final field and zero rebuild/addition budgets. It removes construction and
feedback times before validation. The result is moved through the callback;
neither geometry nor influences are copied or optimized again, and the original
feedback statistics are restored afterwards. Failure prevents export. Shared
JSON serialization writes both feedback and holdout records. Grid feedback uses
`--pose-quality-policy` without the implicit skeleton-mode selection of the
existing skeleton-specific quality option. The generic `--pose-min-volume-ratio`
and `--pose-min-shape` controls likewise retain the requested topology. The sample
copies construction options once and raises only transaction validation floors
to max(existing, requested). Its callback retains original construction and GPU
optimizer policy, while the coordinator checks the complete result, including
every fitting frame, against the stronger floors. Holdout uses those same floors.
This separation avoids changing solver trajectories just to measure a stricter
final field; no candidate below any requested final floor can be published.
These paths cover LBS and DQS after
CPU or native GPU optimization under the same quality predicates.

## Experimental continuation ownership

The API owns the default-off `skeletonAdaptive.penaltyContinuation` stage and
its matched current-repair fallback. The importer, animation sampler, command
line and shaders do not implement this algorithm. Enable it in API options;
there is no production CLI flag. The maintainer comparison executable uses this
sample's importer with a fixed pose bank and independently checks exported float
weights and sampled quality. It disables Adam, compaction and automatic feedback
to isolate repair. See [API architecture](../include/ARCHITECTURE.md#experimental-penalty-continuation)
for the surrogate, normalization and per-pose retention guarantees.

Continuation retains a fully feasible stage before cleanup and restores its
weights, stats and repair rows if cleanup loses quality or increases mean error.
Its optional signed weak-stretch penalty reuses the validator's SVD and leaves
all final thresholds unchanged. Both changes live in the API header; adapters
and viewers consume the same weights and formats. Extra diagnostics identify
the saved checkpoint, raw cleanup failures and mean/peak error tradeoffs.
DQS proposals reuse exact rigid/uniform-scale weight Jacobians and fixed
reference bones, followed by actual nonlinear stored-field acceptance. DQS
input validation, bind preparation and serialized runtime semantics are unchanged.

## Adapter, engine and publication

`ModelIO.cpp` flattens supported GLB/glTF skin data into source rest positions,
original triangle indices, arbitrary fixed-stride influences, attributes and
sampled column-major bone matrices. Material/primitive provenance remains in
sample I/O. `CommandLine.cpp` maps user options; `GpuAssistD3D12` owns optional
device execution. The header-only API owns construction, clipping, scoring,
repair and portable fitting. The sample writes results only after construction
and requested acceptance stages complete.

Construction statistics come from the current `skeletonAdaptiveStats` record;
runtime diagnostics and LOD are serialized from their per-tet arrays and bone
remap. The writer requires complete, consistent LOD metadata whenever either
the remap, direct-required mask or current construction statistics indicate LOD.

The sample includes `include/TetCageAPI.h`, which selects the shared base
and `TetCageAPI_Skinned.h`. Construction, cage-weight repair, feedback and search
reside in the skinned module. Optional GPU and OMM work is in the corresponding
companion headers; there is no separate repair-core dependency.

The single-skin adapter derives joint bind positions from inverse bind matrices,
independently of the default node pose. Skinned positions retain their authored
bind coordinates. Rigid offsets are baked into that coordinate system, with one
weight of 1.0 on an ancestor joint for constant offsets or an appended helper for
independent node motion. Normals use the inverse transpose, tangents the linear
map and reflected frames adjust tangent handedness. Singular bindings and invalid
joint references are rejected. Runtime integrations must retain helper matrices;
viewers rebuilding only the original skin cannot play appended helper exports.
Missing image bytes do not block construction. Morph deformation is not imported;
an animated-morph warning limits quality claims to skeletal/node motion. Authored,
uniform and feedback pose enumeration skip morph-only clips.
When none of the clips contains node TRS animation, one default pose is
used. Mixed clips retain their node channels and aggregate key times.

Selected animation times are runtime quality/fitting samples, not alternate
construction geometry. Original skin IDs remain stable; helper IDs are appended. Exclusions remove
caller-owned surface from the active domain while retaining original triangle
identity and seam bindings.

## Ordinary cage construction

Uniform begins with a padded regular grid, clips occupancy and removes empty
output tets. Adaptive measures source skinning against tet interpolation and
refines where the maximum per-frame area-weighted RMS exceeds its criterion.
SingleTetrahedron fits one containing tet and deliberately retains one topology.
Optional ordinary region separation and compaction precede final publication.

Influence initialization combines nearby source information and propagates
weights to cage corners. Source and cage capacities are independent. Bone IDs
can repeat in source slots; combine their positive contributions before dominant
selection or truncation. The full source motion remains the target, even when
the cage stores fewer influences.

## SkeletonAdaptive construction engine

A padded cube starts from a coarse Freudenthal lattice. A control cage supplies
error/size reference budgets. Conforming Maubach bisection refines the map
actually produced by posed cage corners. Conformity closure is charged against
the full-volume tet cap and can extend beyond the criterion depth; the builder
fails rather than exporting hanging faces when limits prevent completion.

Modified-Shepard binding gathers permitted source points and combines their
influences, then prunes to cage capacity. Neighbor count is a spatial binding
parameter, not a bone limit. Dominant-bone domains and hierarchy relationships
identify independent parts; sampled-motion/feature separation can instead test
whether local patches share a rigid motion and compatible articulation.

Exact positive-area triangle/tet ownership detects crossing surfaces even when
no source vertex lies in a cell. Corner cuts duplicate cage indices while
preserving rest positions. Each side binds only to permitted source candidates.
Actual source contact or continuation vetoes unsafe cuts, including contacts
beside empty guard cells. The published local clipping halo crosses only intact
full faces. Empty guard cells do not become public cage tets.

## Aware guarantees as policies

The aware preset selects this same engine with stricter explicit policies.
Distinct dominant-bone coverage uses deterministic matching: each required
source-supported bone receives a distinct supporting tet. Refinement can grow
support until caps are reached. Coverage does not mean one-hot weights or a
pure-bone volume.

Source-continuation collars protect shared surface around joints and authored
seams. Connectivity can require vertex or full-face connections; disconnection
can veto a cut batch but cannot invent an empty-space bridge. Bone bind pivots
help classify joint hubs. Dominant labels, collar/role arrays and ownership are
published at final tet indices by the shared terminal publisher.

Runtime quality policies evaluate signed-volume ratio, shape and optionally
normal-transport singular value at supplied poses. Report-only policies retain
reason masks; strict policies can reject residual failure. All accepted weights
are pruned, stored as floats and reevaluated using the selected skinning model.
A finite repair search is not a proof of feasibility or between-pose validity.

Aware is an opt-in structural contract on this engine. It does not guarantee
lower error or fewer folds than adaptive, and stricter requirements can grow the
cage or reject a model. Start with adaptive unless distinct bone support,
continuation collars and face connectivity are required. Preset comparisons
need equal construction budgets as well as equal motion and influence limits.

## Fixed-rest repair and fidelity fitting

Fold repair uses bounded vertex-star updates, residual component consensus and
common-bone proposals. With the optional final solver disabled, residual DQS
stars also try individual joint directions
to cross capacity-pruning support changes that can stall a dense gradient step.
These main-repair trials use the existing stored-float, complete-star guards and
do not activate the optional final pass. Quality repair tests volume/shape/normal thresholds.
Touched-star guards preserve already passing tet/pose criteria; confined cut
copies retain their entry joints during guarded updates, and static rows stay
identity. Component proposals use joints common to all participating allowed
supports. Each accepted update is evaluated after capacity pruning and float
storage; no later cut-support projection changes the accepted field. Rest vertices,
connectivity, source ownership and DQS references remain fixed.

A positive LBS/DQS final-pass budget also enables the borrowed-support initializer.
Its internal non-monotone descent/consensus may borrow joints, but projection is
part of candidate construction. Evaluate the resulting stored field after the
shared post-fit/residual pipeline. If it remains unsafe or incomplete, solve a
guarded candidate from the identical entry field. Both completed fields must
preserve entry-positive volumes and entry-passing runtime tet/pose criteria.
Rank eligible candidates by runtime-invalid tets, folded tet/pose observations,
minimum signed-volume ratio, then surface error. A deeper existing inversion is
a tie-breaker after the counts, not an automatic veto. If neither candidate is
eligible, retain the entry field. This complete-field selection does not relax
individual repair-step guards or strict final quality acceptance. Static
rows remain fixed. The returned stage counters describe the retained candidate;
verbose output records the additional attempt. Both searches share error,
quality, star-fitting, residual solving and final publication code.

Fidelity fitting follows repair for changed rows and neighbors. LBS yields a
quadratic constrained simplex problem solved with the existing accelerated
projected solver. DQS recomputes analytic point-weight derivatives and uses
projected/backtracked steps on the nonlinear residual. Candidate fractions are
pruned and quality-tested before installation. Deterministic coloring permits
independent corners to be processed in parallel without shared-star conflicts.
Repair can worsen distance, so final error is recomputed after acceptance.

The optional LBS/DQS constrained final pass runs after guarded repair and star fitting on the
final published topology. Its configured iteration budget defaults to zero.
Support stays within allowed bones and influence capacity; acceptance reevaluates
stored float weights and protects previously passing sampled quality. The same optimizer uses linear LBS or nonlinear normalized-DQS points and
weight derivatives; DQS cancellation trials are rejected, and persisted sign
references remain fixed. Repair
changes cage weights, preserving the supplied animation matrices.

The API priority search can compare influence budgets using hard fold/error/capacity
limits and an explicit ordering of folds, bone influences and mean error. Its
default preferred count comes from actual positive input influences. Pruning
sorts by weight, keeps the highest weights and renormalizes to one. The search
uses the same motion/error definitions for every candidate; the CLI does not
automatically perform that full API candidate sweep.

## LBS, DQS and cage LOD

LBS blends transformed rest points. Proper-rigid DQS aligns dual-quaternion signs
to persisted hemisphere references, normalizes and guards cancellation. Source,
cage and direct fragments must use the same model. A saved reference bone can
remain necessary after positive-weight pruning, so preserve `skinningBoneCount`
and indexed reference metadata.

Ancestor cage LOD remaps fine bone domains for construction while keeping the
original animation and source influences. `sourceBoneToCageBone` and per-tet
`tetSkeletonLodDirectRequired` describe the result. A simpler cage does not
reproduce omitted finger motion affinely; those fragments can require direct
skinning. It must not be confused with deleting bones from the source animation.

## Adam objective and sparse output

The dense optimizer fits cage weight logits against clipped fan-triangle centroid
samples, area weighted over selected animation frames. Softmax produces positive
normalized weights. Adam updates logits using moment estimates; optional decay,
initialization noise and prioritized sampling alter the optimization trajectory.
A seed and equal batch sizes improve comparability but do not imply CPU/GPU parity.

For export, weights are reduced to fixed influence capacity and stored as floats.
Skeleton quality repair/acceptance can reject a changed checkpoint and retain
the previous accepted sparse field. Training loss, sparse checkpoint score and
final reconstruction diagnostics therefore need separate labels. The measured
recipes deliberately disable initialization noise and optimizer retries; the
scene recipe also disables decay.

## GPU resource and scheduling design

The adapter accesses the API through `SkinnedTetCageAPI::external`, never its
private namespaces. Portable API preparation handles retain rest meshes,
clipped fp64 samples and DQS caches; public D3D12 packers read those payloads
without an intermediate sample copy. The API also owns priority batching,
ordinary sparse pruning/scoring, adaptive checkpoint repair/acceptance and
bounded retry selection. Existing algorithms and thresholds remain shared.
Adaptive sessions borrow input/seed/options through one final install; their
borrowed mesh/DQS views cannot outlive the fixed-address session. Device,
resource, command and synchronization ownership stays in the sample.

CPU construction and external GPU checkpoints share the API's cage-capacity
resolver: a zero request means `max(8, sourceBoneInfluenceCount)`, while an
explicit positive request is preserved. GPU adoption and final installation use
that same capacity; an incompatible seed is rejected rather than resized.

The D3D12 sample uses persistent GPU-local input resources and one mapped upload
arena containing immutable slots for bounded groups of updates. Sample compaction
reuses CPU vectors; a global UAV ordering barrier separates Adam updates that
reuse scratch. Up to eight updates can be submitted together before a fence,
subject to memory/work limits. This reduces submission/allocation overhead but
does not turn CPU construction or acceptance into GPU work.

A checkpoint captures exact weights after a known update. One asynchronous CPU
score/repair task can overlap later GPU work; lookahead is bounded by the next
checkpoint or priority refresh. If budget stopping accepts that snapshot, it
publishes those exact weights and discards later lookahead. Logits, moments and
random-stream continuity stay resident through checkpoints. CPU repair does not
silently overwrite the resident optimizer state. One host thread disables overlap.
The final checkpoint and dependency boundaries still require synchronization.

Logical update counts describe the published checkpoint; physical submitted
updates and discarded lookahead are reported separately. Adapter/runtime budget
and shader-work caps can shrink effective batches. Low utilization can reflect
small batches, CPU scoring/repair or synchronization. GPU acceleration is highly
experimental; native speed and accuracy need measurement on the target device.

## Error budgets and post-optimizer retries

Shared sparse scoring uses area-weighted non-augmented clipped polygon vertices
over all supplied poses. Distances can be normalized by the active rest source
bounding-box diagonal, excluding unused/excluded vertices and padding. Every
enabled budget must pass; a minibatch loss cannot authorize a stop.

A retry coordinator scores the installed field, uses per-region/tet error
contributions to select bounded conforming refinement, rebuilds derived data
and re-optimizes. Rest-space skeleton policies remain active for candidates.
A retry can fail to improve and the selected result can remain the seed. This
coordinator is separate from mandatory quality repair and absent in one-tet mode.

## Exact pose banks and comparison controls

Before bind preparation, `ModelIO` can export or transactionally import a
versioned original-bind matrix bank. Palette names/order/parents must match;
finite float matrices and double times round-trip without resampling. Imported
fitting banks exclude automatic configuration, pose feedback and uniform
resampling. Read-only holdouts remain separate. Format parsing and file I/O
stay outside the API header.

CLI controls map directly to independent initial/final cage influence counts,
repair support and all penalty-continuation fields. They do not select a
different animation or relax a quality policy. Initial pruning reuses the
header's largest-weight selection and normalization, while repair retains the
full final capacity. Fixed external cages need the public repair transaction
and complete adaptive metadata, as illustrated by the maintainer comparison
adapter; normal CLI construction does not guarantee reference topology.

## Output records and renderer decisions

Cage OBJ `t` connectivity and `vw` influences share one rest-position stream.
Fragments preserve `st` original triangle IDs, `fm` material/primitive provenance,
normal/UV/tangent attributes and authored source weights. `sbr`/`sld` carry cage
LOD information. DQS adds `skm`, `dqmin` and complete `dqr` references. Adaptive
`saq`/`saf` reason masks retain orientation/normal and volume/shape failures.
Keep matching tables and group/tet identity across serialization.

The skinned DXR viewer can route marked mini-meshes to direct skinning and snap
real mixed-mode continuations to affine borders. Vulkan and hybrid raster/DXR
tet paths reject required direct fallback. Optional source 2D barycentrics and
OMM resampling are independent API outputs; the sample format does not expose
all API payloads. See the API architecture guide for their correspondence flow.

The optional CLI automatic objective selects FirstValid, InfluenceCount or
MeanError without changing admissibility. AutomaticSearchScoring.h adapts the
existing public reconstruction diagnostic to one frozen common-pose bank
(125 samples/clip by default), caches only needed source arrays and evaluated
matrices, and reports normalized area-weighted RMS. Candidate fitting losses
are never reused as comparable scores. ModelIO records the objective, metric,
scoring times and per-attempt score. The callback releases its cached data before
exports and never retains the controller's temporary sampler. The regular CLI
default and native backend transaction contracts are unchanged.
