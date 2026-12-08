<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Static and keyframe builder architecture

## Code ownership and data flow

`src/main.cpp` orchestrates file loading, construction and export. `CliOptions`
parses sample policy; OBJ I/O is independent of the API. `AdaptiveRefine`,
`CageOptimize`, `KeyframeDeform`, `ClippedTetExport` and `ReconstructionStats`
call the reusable algorithms in `include/TetCageAPI.h`. The header consumes
arrays; application code owns paths, reporting and optional D3D12 setup.

The entry header selects the shared base and `TetCageAPI_Keyframe.h`; optional GPU and OMM implementations reside in their companion headers. Shared sample I/O
and rendering utilities are application code, outside the API dependency.

The pipeline is: source OBJ -> cage topology -> optional separation/compaction
and bindings -> target cage frames -> optional position optimization -> final
clipping and reports. Source and keyframe meshes must preserve vertex and
triangle order. A later topology edit invalidates earlier bindings.

## Grid and one-tet construction

Uniform construction covers the padded source bounds with a tetrahedral grid.
Culling uses source intersection; empty cells need not be exported. The
single-tet path fits one containing tet using its selected method and bypasses
grid culling/compaction. It represents one affine region and cannot resolve
independently moving parts without approximation error.

Triangle-frame binding records each cage vertex relative to a selected source
triangle. The default unit-normal basis avoids triangle-area scaling of the
normal coordinate. PCA binding constructs a local frame from nearby source
vertices and falls back to triangle binding for degenerate neighborhoods.
PCA neighbor count describes source points, not skeleton influences.

## Reconstruction objective

Embedded clipped-surface samples store both tet barycentrics and source-triangle
correspondence. For target frame f, prediction is sum_i(b_i*c_i(f)); the target
point uses the source triangle's interpolation weights on that frame's mesh.
Their difference is a positional residual. The diagnostic CSV accumulates
sample-count MSE/RMS, mean and maximum distance over these samples.

The optimizer data gradient distributes each residual to the four cage corners
with the same barycentric weights. Anchor regularization discourages large
movement from the binding cage. Edge and signed-volume terms preserve local
structure; Laplacian terms smooth displacement. These terms influence fitting
but are not a hard global validity proof.

Adam maintains first/second gradient moments; AdamW adds its configured decay,
and momentum SGD uses the alternate update rule. Relative learning rate scales
with the target bounding-box diagonal. Full batches use every embedded sample;
stochastic batches approximate that data term. Best-cage checks evaluate full
data error and can return an earlier iterate. The CSV's binding/optimized rows
are more useful for output accuracy than a minibatch loss alone.

## CPU and D3D12 paths

CPU work can be scheduled by cage vertices or independent keyframes within a
bounded thread budget. Independent target frames own optimizer state and output
paths. Shared source/topology data remain read-only.

The optional D3D12 path uses caller-supplied device/queue/list/allocator
interfaces; the sample creates them once around its run. Prepared source data
can be reused across target frames. GPU kernels form sample residual/gradient
contributions and update Adam state; synchronization and final readback are part
of this backend's cost. Its batch control is `gpuBatchSize` (`--gpu-batch-size`),
independent of the CPU `--opt-batch-size`. Matching requested fitting settings
does not establish floating-point equality or a speedup. Native GPU results
remain unmeasured for the documented comparison recipe.

## Adaptive refinement, separation and compaction

`refineCageForKeyframes` owns the complete adaptive loop in the API header;
`AdaptiveRefine` supplies only file loading and progress/CSV presentation.
`KeyframeMeshSequence` borrows each later frame until the next callback; one
scratch mesh is sufficient. Initial bindings must exist. Deformation uses the
binding policy's unit-normal convention and threading. Returned results own
their cage, bindings, per-pass observations and explicit stopping reason.

Each pass builds non-augmented embedded correspondences and aggregates per-tet
distance statistics in frame order using sample-count weighting. Selection
ranks `(MSE + normalWeight * normalDiscrepancy) * sqrt(sampleCount)`, retaining
the existing score-only sort/tie behavior and threshold eligibility. The
normal discrepancy averages `1 - abs(dot(n1,n2))`; it is not an inversion test.
Zero and one top fractions both retain all eligible tets; the optional cap
limits selected parent tets per pass. Splits are one-to-four and preserve the
parent boundary faces. Rebinding follows every split; cull/compaction metadata
and the pre-compaction snapshot survive, without repeating compaction.

All positive global RMS/maximum targets must pass before early stopping. A
pass-limit return preserves the original behavior: it does not add a final
evaluation after the last split, so pass errors refer to pre-split cages.
Disabled/no-frame/single-tet cases return unchanged data. Callback exceptions
and topology mismatches propagate. This remains a CPU topology-construction
stage, distinct from optional fixed-topology CPU/D3D12 Adam. When motion-aware
separation is requested, the sample defers compaction until after adaptive
refinement and separation; ordinary initial compaction precedes refinement.

Motion-aware separation classifies locally disconnected surface patches using
motion residuals; common rigid motion does not by itself force a cut. True
source continuations form hard link constraints. Compatible stars can be split
into distinct indices at coincident positions. Exact source ownership and a
one-face-neighbor clipping halo preserve separation without losing continuing
surfaces. Never position-weld those copies after export.

Compaction proposes tighter rest-cage vertices and accepts only candidates
passing containment, source ownership, orientation and shape/volume guards.
Splitting modes can change topology before final bindings. A tight rest cage
alone does not guarantee good animated volume or approximation.

## Clipping and handoff

Triangle/tet half-space clipping transports source attributes and provenance
through polygon intersections, then triangulates per tet. The optional outward
plane offset adds export overlap; reconstruction diagnostics use unexpanded
geometry. Combined OBJ groups identify mini-mesh/tet ownership. Optional source
2D barycentrics and OMM payloads are API features beyond the sample OBJ format.

Export one rest cage and consistent per-target cage frames. Renderers use the
rest basis B0 and posed basis B1 to form each affine transform B1*inverse(B0).
Normals need inverse-transpose transport. Matching topology makes the BLASes
static while cage animation updates TLAS transforms.

## Exported separation metadata

OBJ records `drt` and `drv` describe diagnostic tet/vertex regions; `vsr`
identifies split roots and `dcf` identifies realized full-face cuts. Region IDs
are local diagnostic labels, not cross-build identities or clipping allowlists.
Preserve these distinctions together with exact source ownership when cooking
or reprocessing separated cages.
