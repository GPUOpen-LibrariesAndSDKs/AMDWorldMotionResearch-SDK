<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Keyframe DXR renderer architecture

## CPU/GPU boundary

`App`, `CommandLine`, `ObjLoader` and `SceneData` own window/input and asset
preparation. `D3D12Context`, `ShaderCompiler` and `DxrRenderer` own GPU execution.
The viewer consumes the builder's asset format; it does not compile the builder
API or reconstruct cages from source meshes.

Startup loads matching rest topology and fragment groups, expands cage lists,
uploads immutable geometry/material data and compiles DXC shader libraries.
Each nonempty tet fragment gets a static BLAS in reference-local coordinates.
Per-frame work interpolates cage vertices, builds affine instance transforms,
updates the TLAS and traces primary/shadow rays. No binary asset cache is written.

## Affine instance construction

For rest basis B0 and current basis B1, the linear map is A = B1*inverse(B0).
A local fragment coordinate p-r0 maps to c0 + A*(p-r0). BLAS reference coordinates
and instance transforms must use this same convention. Tet ownership resolves
shader attribute ranges and material provenance at a hit. Nearly singular posed
maps need quality handling; unchanged BLAS topology does not imply safe deformation.

All cage frames can be uploaded once. Compute selects bracketing frames and
interpolation weights, writing current and previous cage buffers. Static BLASes
stay fixed; changing affine TLAS instances is the core acceleration advantage.
The reference cage remains fixed while posed cages change.

## Hit attributes, normals and motion

Closest hit recovers its tet/fragment and barycentrically interpolates source
attributes. Normal transport uses inverse transpose; tangent transport uses the
affine direction map followed by orthogonalization. Optional normal mapping
changes shading, not BLAS geometry or ray offsets.

For affine temporal correspondence, solve one tet coordinate from the current
hit and reuse it in both current and previous cage frames. Re-solving an
unrelated previous hit would not track the same material point. The shader
provides current/previous motion data for temporal integration; the sample's
output is not itself a complete temporal antialiasing implementation.

## Materials and resource lifetime

Optional source GLB material numbering is resolved through clipped per-face
provenance. The supported material path uses constants and external PNG normal
maps with UV0/tangent metadata, not general base-color texture/alpha rendering.
Normal maps use linear views and an explicit primary-ray footprint for mip choice.
Material absence uses an explicit fallback rather than accidental material zero.

Long-lived frame inputs, geometry and shader tables use DEFAULT resources.
Uploads stage initial assets and changing constants; GPU references must remain
valid until the associated fence completes. Static BLAS build inputs can be
released after startup when no update path needs them. Preserve deployed shader
include paths and DXC runtime DLLs for runtime compilation.

## Source reuse

Resource-transition and UAV descriptors, acceleration-structure prebuild checks
and aligned initial/update scratch requirements reuse `utilities/DxrUtilities.h`
across the DXR viewers. Each renderer retains resource ownership and recording
order; the shared helpers do not issue commands or create devices.

Small HLSL math functions are shared through `shaders/shared`; resource layouts,
entry points and sample policy stay local. The static/keyframe viewer does not
inherit the skinned viewer's directly animated mini-BLAS path merely by sharing
math or file conventions. Use its animated-quality/error reports to decide
whether a cage is suitable for purely affine playback.
