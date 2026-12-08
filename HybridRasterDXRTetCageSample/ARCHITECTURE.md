<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Raster/DXR comparison architecture

## Two resident representations

Both modes share scene, copies, camera, animation and lighting. Tet mode uses
builder fragments, cage skinning and per-tet affine transforms. Full mode uses
the source mesh with conventional per-copy LBS. Both primary paths rasterize;
DXR supplies directional hard shadows. Keeping both representations resident
makes mode switching immediate but increases total memory use.

The sample owns instance placement and independent animation phases. Shared
sample utilities handle parsing, immutable animation sampling, math and Windows
resources. Rendering policy remains local; the tet path is affine-only and
LBS-only even though shared loaders understand broader metadata.

The current GLB animation loader rebuilds original skin matrices. Cage exports
using appended helper bones need an extended runtime matrix table before
playback; the sample does not infer those helper trajectories from cage weights.
Animated morph targets are outside this skeletal matrix path.

## Tet frame path

Evaluate per-copy current/previous bone matrices, skin cage corners and derive
per-tet affine transforms. Raster shaders reconstruct clipped fragment positions
from their cage/tet coordinates. Shadow instances point to shared static
mini-BLASes; each copy has its own transforms, then one current TLAS represents
the scene. Static fragment geometry does not require per-frame BLAS deformation.

Near-singular/unsafe geometry is not repaired by a representation threshold.
Required adaptive/direct LOD metadata or visible copied-face cuts is rejected
because this benchmark has no hybrid direct-fragment path. Use a qualified
rest-space LBS cage or the hybrid skinned DXR viewer for those cases.

## Optional source-skinned normals

Affine normals remain the default. In skinned mode, `FullMeshNormalsCS` skins
original source normals once per copy, using the same normalized LBS field as the
full-mesh path. It skips source positions and unused tangents. The tet vertex
shader loads three source normals and interpolates the saved barycentrics without
normalizing at the clipped vertex. Pixel shading normalizes the interpolated
field. Mapped tangents follow the same source interpolation; unmapped fragments
skip tangent loads. Full-mesh shared vertices retain tangent work if any incident
material requires it, and mixed-sign UV fallback remains.

Each shared raster vertex has a 28-byte source binding: three source indices,
three weights and a tangent-use flag. Zero-weight terms refer to a valid active
source corner, avoiding reads of unwritten tangent records. Active source terms
are ordered canonically for exact binding comparisons. All arrays use DEFAULT
heaps and bindings are shared across copies. No normal-only fragment bone loop
or transient animated fragment-normal buffer remains.

Exact raster compaction compares all packed attributes, tet owner and the full
source binding through the public `TetCageAPI::vertex_reuse` packing helpers.
Different source-triangle IDs alone do not force a split.
Independent GPU validation compares every original triangle corner against the
actual indexed vertex output, rather than repeating the production deduplication
key. Static geometry, cage, affine and inverse-transpose checks remain intact.

Both PSOs and resources are prepared at startup. **N** switches them immediately,
preserving geometry and source motion and resetting timing history. The title and
HUD advertise **N: switch tet normals** only when supported. Static-only input
retains the five-parameter root; full mode keeps source-mesh shading. Source-normal
preparation contributes to cage-skin timing, so compare complete GPU frame times.

## Full-mesh frame path

Skin the source vertices for each copy and rasterize those current positions.
Update its full-mesh BLAS using the allowed-update path, then update the TLAS
instances used by shadow rays. Full-mesh skinning and BLAS maintenance scale
with source geometry and independently animated copies rather than just cage
vertices/transforms. This path is the conventional comparison workload.

## Timing interpretation

The GPU HUD records pass timings and rolling averages/p95 values, alongside
raster geometry counts. Tab switches both visible/shadow representations and
resets history; compare equivalent animation/camera and instance settings.
Frames are CPU/GPU serialized, so isolated pass timings do not predict the
throughput of an engine with different queue overlap or frame buffering.
Changing copy count, topology and material workload changes the experiment.

## Material and shadow differences

Both raster paths use compatible material factors and normal-map lighting;
base-color textures/general transparency are outside the sample. Raster pixel
shaders enforce material sidedness even with cull-none raster state. The hard-
shadow path uses a whole-object two-sided approximation and does not sample
normal maps. Thus its shadow policy is not identical to the Vulkan viewer's
alpha/sidedness any-hit path. Ground is a shadow receiver in this comparison.

Affine normal transport uses inverse transpose. Raster derivative helpers can
construct current-surface tangent frames where needed. Normal maps alter
lighting only; they do not change shadow geometry. Shared HLSL contains math,
not resource declarations or a universal material policy.

## Resources and startup

Both representations' geometry, AS and constant data use GPU-local DEFAULT
resources with upload staging for changing data. Startup parses assets, decodes
images, compiles shaders and builds resources on every launch. No binary cache
is written. Shader directories, common includes and DXC runtime dependencies
must be deployed together. Memory and timing observations include the choice
to keep both resident, not merely the currently displayed representation.

DXR barrier descriptors and acceleration-structure sizing/checks reuse
`utilities/DxrUtilities.h`; resource ownership and command order stay local.

The ray-generation, miss and hit entries are separate one-record shader tables.
Each table start is aligned to `D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT`
(64 bytes). The shader-table buffer uses that spacing between entries; the
32-byte shader-record alignment alone does not satisfy table-start alignment.
