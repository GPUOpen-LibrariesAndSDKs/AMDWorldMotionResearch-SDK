<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Affine Vulkan implementation architecture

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

## Host ownership and startup

`VulkanSampleConfig` owns CLI policy. The application/platform layer owns Win32,
Vulkan device/queues/swapchain, startup progress and diagnostics. Shared skinned
scene/animation loaders preserve source influences, provenance and DQS metadata.
`VulkanTetDeformation` owns cage compute resources; `VulkanTetRayTracing` owns
mini-BLASes, TLAS, shader binding table, textures and ray output.

The GLB animation loader rebuilds original skin matrices. Exports containing
appended importer helper bones require a runtime extension supplying the full
helper matrix table; current playback cannot recover it from cage bindings.
Animated morph targets are outside the skeletal matrix path.

Per-image fence ownership protects swapchain command reuse. Startup chooses a Vulkan RT device, loads compatible assets, uploads device-local
buffers/images and builds immutable per-tet BLASes. Host-visible memory is staging
or readback, not the long-lived shader working set. Required direct-fragment
fallback, static cage rows and unsafe affine interfaces are rejected before
rendering rather than routed into a second geometry representation.

## Cage deformation and instance generation

`TetCageSkin.comp` reads rest positions, influence ranges/items and current/
previous column-major bone matrices. It writes two device-local vec4 cage arrays.
A 16-byte push constant gives vertex/bone counts, LBS/DQS model and cancellation
threshold. DQS uses persisted hemisphere references and checks proper rotation;
model 2 factors positive uniform scale before those checks and retains it in
point evaluation.
A compute readback check can compare the result with CPU evaluation at startup.

`TetCageKeyframes.comp` is the alternative cage producer for matching-topology
frames. Frame-major storage is uploaded once; a 32-byte push constant supplies
current/previous bracketing indices and interpolation weights. It avoids a
per-frame full-cage vertex upload.

`TetCageInstances.comp` reads current corners, topology and immutable inverse
reference bases/BLAS addresses, writing 64-byte Vulkan instance records. The
linear map is B_current*inverse(B_reference), with translation consistent with
reference-local mini-mesh positions. Degenerate current maps receive a zero
visibility mask. Compute writes are made visible to AS build/traversal before
the TLAS is updated. Mini-BLAS geometry and fragment attributes remain unchanged.

## Ray pipeline and shader binding table

Primary stages are ray generation, miss, any hit and closest hit. A separate
shadow miss/any-hit pair adds hard directional visibility. Five groups occupy
raygen plus paired primary/shadow miss and hit regions. Record starts/strides
obey queried device handle and base alignment. Shadow recursion requires depth
two; the disabled path requests depth one. No ray-query extension is required.

`gl_InstanceCustomIndexEXT` (instance custom index) resolves the fragment/tet range; `gl_PrimitiveID` addresses
a local triangle. Device-local buffers provide reference-local positions,
indices, attributes, per-triangle material/orientation and material factors.
The bounded combined image/sampler table reserves slot zero for white fallback.
All GLSL source is canonical under this project's shader directory and compiled
by Vulkan SDK glslc for Vulkan 1.2; the static/keyframe viewer reuses it.

## Affine attributes and normal mapping

Interpolated reference normals use transpose(mat3(worldToObject)), which is the
inverse-transpose direction map. Geometric triangle normals provide a fallback.
Exported tangents use the affine linear map, orthogonalization and determinant
parity. Consistent `tf`/unit tangent signs preserve authored handedness; mixed,
missing or unusable directions use a geometric UV frame. Degenerate frames keep
the unperturbed normal rather than guessing a tangent.

Normal images use linear UNORM, decode RGB into [-1,1], scale X/Y and normalize.
Color images use sRGB RGB with linear alpha. A texture used for both roles needs
distinct views/slots; at most 63 authored color/normal views share the table.
The image owner builds full mip chains during startup; supplied glTF sampler
filters/address modes define sampling, including whether mip levels are exposed.
Normal mapping never modifies AS geometry or geometric ray-offset normals.

## Material acceptance and explicit LOD

`fm` source material index selects factors/images from the matching GLB table,
including `baseColorFactor` and `doubleSided`.
Only consumed materials allocate slots; invalid provenance selects an explicit
fallback. Explicit clipped UV0 is required when a material uses a texture.
External PNG/JPEG, buffer-view images and base64 data URIs decode through WIC;
range/MIME validation rejects malformed consumed inputs.

Ray stages have no implicit texture derivatives. Primary-ray spread times hit
distance (`gl_HitTEXT`) estimates world footprint. Transformed triangle UV/world edge ratios
convert it into texels; log2 footprint, clamped to the available mip range,
selects LOD. Invalid, degenerate, subtexel and 1x1 cases use LOD zero. Any-hit
MASK and closest-hit color use the same calculation; each normal image uses
its own dimensions. This is a ray-cone estimate, not general secondary-ray
differential propagation.

Any hit rejects single-sided back faces and MASK samples below cutoff. OPAQUE
ignores combined alpha. BLEND keeps opaque depth and composites the accepted
surface over the known miss gradient; it is not multi-layer transparency.
Closest hit combines clipped RGB, base-color factors/textures, emissive and
compact metallic/roughness directional lighting. General environment lighting
and metallic-roughness textures are not implemented.

## Shadow rays

Each accepted lit hit can trace one terminate-on-first-blocker shadow ray, with
skip-closest-hit and a distinct shadow payload. Primary and shadow wrappers
share material acceptance. BLEND blocks opaquely. Ambient/emissive terms remain
unshadowed. The receiver's camera-ray footprint is inherited for MASK blocker
LOD; directional shadow travel does not substitute for camera distance.

A geometric normal facing the light offsets the origin, with cage-scale and
coordinate-precision floors. Exact origin tet/primitive IDs suppress self-hit
without ignoring every triangle in that tet. Normal maps do not affect alpha,
blocker geometry or offsets. There is no extra ground receiver or fractional
transmission.

## Frame lifetime and presentation

Cage compute, instance writes, TLAS update, ray dispatch and presentation follow
explicit synchronization. The previous cage corresponds to the previous
successfully presented pose. Resize/camera changes refresh the affected commands
without rebuilding static BLASes/materials. Static resources and allocations
remain resident; `--frame-count` provides a bounded presentation run and
`--log-file` records startup/device/scene diagnostics.
