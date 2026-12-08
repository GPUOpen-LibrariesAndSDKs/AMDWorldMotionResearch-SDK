<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Hybrid skinned DXR architecture

## Scaled DQS and original-rig binding

The shared scene loader parses identical cage/fragment static-binding records
through `utilities/SkinningBinding.h`. It requires complete explicit skin rows,
evaluates the original rig first, then applies palette compaction and linear
scale division in `SkinningAsset::sampleBoneMatrices`. Complete cage rows bypass
unnecessary nearest-source transfer, whose original coordinates differ after
normalization. Original helper-bone limitations and morph exclusions still apply.

Runtime model 2 preserves positive uniform scale. Shared CPU DQS and the GPU
matrix-to-DQ converters validate the normalized rotation and blend unsigned
scale separately, using it for point deformation. Positive isotropic scale
does not change the normalized rotation of directions. Rigid model 1 retains
its old checks; unknown models, unsupported transforms and inconsistent bindings
are rejected. Builder feedback requires no runtime animation changes.

## Asset preparation and representation selection

The CPU scene loader preserves rest cage/fragments, variable influences,
source-triangle/material provenance and LBS/DQS metadata. It builds adjacency,
fragment border segments and copied-face diagnostics. Animation curves supply
current/previous bone matrices; GPU compute deforms cage corners and selected
fragments. Per-tet state chooses affine or direct geometry.

The GLB pose loader rebuilds the original skin's matrix table. Exports with
appended importer helper bones need a runtime extension retaining those helper
matrices before playback; attachments reusing original joints need no extra
bone namespace. Animated morph targets are outside this skeletal matrix path.

Affine fragments share immutable per-tet BLASes. Direct fragments use updateable
mini-BLASes with current-pose vertices. Reconstruction thresholds can select
extra direct work, while adaptive quality, cage LOD and unsafe continuations
can require it. The representation slider cannot disable mandatory fallback.
The final per-tet mode must be decided before mixed-border constraints and BLAS
updates, so geometry and shading see one coherent ownership decision.

## Seam classification and exact constraints

Reference cage adjacency narrows candidate interfaces. Visible fragment edges
must also share original source-triangle provenance and overlap in projected
boundary segments. Position coincidence alone would incorrectly join nearby
limbs. Copied faces that lost index adjacency but still cut a visible source
continuation are conservatively promoted on both sides; missing provenance can
require a conservative direct choice rather than an assumed affine join.

A direct border vertex adjacent to a real affine continuation stores a rest-tet
coordinate. In reference-local form, q = inverse(B0)*(p_reference-r0). Replace
its current position with c0+B_current*q and previous position with p0+B_previous*q.
This is exact one-sided replacement, not averaging with source skinning.
Direct/direct borders remain directly skinned. Exterior/unrelated coincident
edges do not inherit this constraint.

Snapped normals and tangents follow the same affine map. Any dynamic triangle
with a snapped corner uses a geometric current-pose UV tangent frame, avoiding
mixing affine and directly skinned parity in one interpolated frame. This local
fallback may differ from a source normal map's smooth baked tangent frame.

## LBS/DQS evaluation and LOD

Cage and direct fragments use the exported skinning model. DQS validates finite
proper-rigid matrices, uses persisted cage references for sign alignment and
applies the serialized cancellation threshold. Fragment reference bones are
derived deterministically from fixed influences. CPU bounds/quality evaluation
uses the same runtime math. Explicit empty rows stay at rest; malformed weighted
rows or invalid DQS transforms fail rather than silently switching models.

Ancestor cage LOD keeps original source bone animation while reducing cage
control. `sld` direct masks preserve fine articulation where the cage cannot.
Original bone namespace and DQS anchors must survive output pruning and loading.
A coarser cage therefore changes affine coverage, not the source animation itself.

## GPU frame and acceleration-structure flow

Stage current/previous matrices and selection constants; compute cage/direct
vertices and final representation; impose mixed-border constraints; update
required dynamic BLASes; write instances over static/dynamic BLAS addresses;
update the TLAS; dispatch rays. Barriers and fences protect transitions and
frame-indexed staging. Direct work costs scale with selected geometry and BLAS
updates; affine work primarily changes transforms over static geometry.

Persistent compute/ray/AS inputs use DEFAULT heaps, with bounded UPLOAD staging
and explicit READBACK where CPU observation is required. Startup builds geometry,
materials, shaders and AS resources on each launch; responsive progress does not
mean a binary cache is being cooked. Per-frame resource lifetimes must extend
through their GPU fences.

Stateless barrier descriptors and acceleration-structure sizing/checks reuse
`utilities/DxrUtilities.h`. Renderer ownership and command recording remain local.

## Shading and temporal correspondence

Per-face `fm` resolves original GLB material constants; clipped RGB multiplies
base color. This DXR material path supports directional GGX lighting, hard
shadows and external PNG normal maps with UV0 and compatible sampler/tangent
metadata. It does not implement base-color texture cutouts or general alpha
transparency. Normal views remain linear; mip selection estimates primary-ray
footprint. Material sidedness applies to primary and shadow acceptance.

Affine hits reuse one tet coordinate across current/previous cages. Direct hits
reuse triangle identity and barycentrics on previous directly skinned vertices.
Motion output is previous UV minus current UV. Mixed-boundary previous vertices
must be snapped too, otherwise a visually closed seam still produces inconsistent
motion. Shading normal perturbation never changes the geometric shadow offset.

## Failure boundaries

Direct fallback can address the tet approximation, not collapse/reflection in
the authored source itself. Required direct mini-meshes need complete source
weights and the matching skeleton. Cage-keyframe-only input cannot synthesize
those data. Rebuilding weights, pose samples or quality thresholds requires
matching regenerated quality tables and fragments, not just substituting a GLB.
