<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Keyframe Vulkan implementation architecture

## Shared renderer, separate input adapter

This sample uses static/keyframe cage input and the common Vulkan renderer from
`SkinnedTetCageVulkanRTSample`. The keyframe scene loader owns reference cage,
combined fragments and repeated/listed cage frames. Optional source GLB loading
is material-only; it does not replace cage animation with skeletal motion.
The CPU sample config, Win32 front end and scene adapter are separate from the
shared GPU deformation/ray-tracing implementation.

## Frame-major cage interpolation

All matching-topology frames are uploaded into one device-local frame-major
array. Time controls choose current and previous bracketing frames and alphas.
`TetCageKeyframes.comp` interpolates both output cage arrays in one dispatch.
A short push-constant record replaces per-frame uploads of every cage vertex.
The reference cage remains fixed; it is not reselected at each time step.

`TetCageInstances.comp` combines the current tet basis with each immutable
inverse reference basis and BLAS address. Reference-local fragment BLASes stay
static; exact affine instance records feed the current TLAS update. Degenerate
current maps are masked. Preserve cage vertex order and four-index tet topology
across every frame; equal vertex counts alone do not prove compatible assets.

## Shared hit path

Instance custom index and primitive ID locate fragment positions, smooth normals,
UV/color, tangent orientation and material provenance. Normals use inverse
transpose and tangents use the affine direction map with parity. Optional GLB
material data resolve constants and external/embedded PNG/JPEG color/normal
images. Without it, clipped RGB remains visible through an explicit fallback.
The source material table must retain the numbering referenced by `fm`.

The shared path uses explicit ray-footprint mip selection, MASK/sidedness any hit,
a bounded color/normal descriptor table and hard directional shadow rays. BLEND
is an opaque-depth approximation; general transparency and metallic-roughness
textures are unsupported. See the [shared Vulkan architecture](../SkinnedTetCageVulkanRTSample/ARCHITECTURE.md)
for shader stages, SBT, image views, LOD and shadow algorithms rather than
maintaining a second copy of that implementation description.

## Host/device boundaries

Startup creates device-local geometry, keyframes, shader tables, images and AS
resources using bounded staging. Frame constants select interpolation; compute
writes cages/instances, synchronization exposes them to TLAS build/tracing,
and the rendered image is presented. Current/previous selection follows
successfully presented poses. Camera/resize input does not rebuild static BLAS
geometry or source material data.

The app compiles the canonical shared GLSL into its deployed SPIR-V set through
Vulkan SDK glslc. It has no direct-fragment fallback, dynamic mini-BLAS skinning
or material-table remapping at runtime. Source asset qualification and the
builder's animated-quality checks remain essential for affine playback.
