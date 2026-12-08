<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# SkinnedTetCageVulkanRTSample

> Experimental research source code **- provided as is.** This source code and its sample
> applications are intended for evaluation and experimental integration work. Interfaces,
> file conventions, performance, and behavior may change without notice.

Render skeletal LBS/DQS cages through immutable per-tet BLASes and animated
affine TLAS instances, with glTF materials and directional hard shadows.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Run `SkinnedTetCageBuilder` with its supplied default arguments first, from the package
root. This viewer's Visual Studio and launcher defaults use those generated
cages and matching fragments with `scene.glb`. Select this viewer as the
startup project and press F5, or run `RunDemo.cmd -Viewer SkinnedTetCageVulkanRTSample`.
Use `-BinDirectory build/bin/Release` for a custom build location. See
[inputs and launch options](../assets/demo/README.md).

The following command matches the viewer project default:

```bat
SkinnedTetCageVulkanRTSample.exe --cage generated/skinned/scene_uniform_7_tet_cage.obj --fragments generated/skinned/scene_uniform_7_fragments.obj --gltf scene.glb --animation-index 0
```

Use the matching affine character build from `SkinnedTetCageBuilder` and its
original GLB. Commands assume the executable is on `PATH`.

```bat
SkinnedTetCageVulkanRTSample.exe --cage generated/character_cage.obj --fragments generated/character_fragments.obj --gltf character.glb --animation-index 0
```

Shadows are on by default; disable them for comparison or a depth-1 device:

```bat
SkinnedTetCageVulkanRTSample.exe --cage generated/character_cage.obj --fragments generated/character_fragments.obj --gltf character.glb --animation-index 0 --shadows off
```

## Geometry and compatibility

The sample is affine-only by design: no reconstruction-error slider, directly
skinned fragments or dynamic mini-BLASes. Compute skins the current/previous
cage and authors affine instances; the TLAS updates while mini-BLAS geometry
and fragment/material data remain fixed. Runtime resources are device-local;
host-visible allocations serve bounded upload/readback staging.

Keep cage, fragments and original GLB together. LBS, proper-rigid DQS and positive-uniform-scale DQS
are supported through asset metadata. Preserve DQS `skm`, `dqmin` and indexed
`dqr` reference bones. Complete positive cage-weight rows are required for
animated affine playback. Explicit static cage rows, nonzero adaptive `saq`/`saf`
reasons, LOD direct requirements or unsafe visible copied-face continuations
need the [skinned DXR viewer](../SkinnedTetCageDXRSample/README.md). The loader
rejects these cases rather than displaying a broken affine approximation.

The aware normal-quality builder example is a useful affine starting point.
It validates supplied samples only; check intermediate animation times as well.
Use `--gltf` for skeletal animation or `--anim` for supported cage-keyframe input;
a supplied GLB takes precedence over `--anim`.

## Affine hit attributes and lighting contract

Closest hit interpolates clipped normals, RGB and UVs. Normals use the affine
inverse transpose; unusable normals fall back to the geometric triangle normal.
The matching GLB material table, selected by `fm`, supplies base color,
`emissiveFactor`, `metallicFactor`, `roughnessFactor`, alpha and sidedness.
Missing provenance uses an explicit white, rough, nonmetallic fallback, never
material zero. A fixed directional light and ambient term provide compact
material lighting, not a full image-based PBR renderer.

## Base-color texture contract

Both Vulkan viewers support external PNG and JPEG images, GLB/glTF buffer-view
images and base64 data URIs. Keep external paths relative to the GLB. Mapped
triangles require explicit `TEXCOORD_0` in clipped `vt` records; other UV sets or
missing UVs fail loading. Base-color views decode sRGB RGB with linear alpha;
normal views remain linear. Authored glTF filtering/addressing is respected.

The descriptor table reserves a white fallback and permits at most 63 authored
color/normal views combined. Each image has a full mip chain. Explicit
primary-ray footprint LOD uses the same calculation for alpha acceptance and
color shading, avoiding mismatched mip decisions. Material/sampler/image data
and static mini-BLASes are never updated during animation.

`TetCageAnyHit.rahit` applies single-sided back-face rejection and MASK alpha
cutoff. OPAQUE ignores alpha. BLEND retains opaque depth and blends over the
known miss background; it is not general sorted transparency. Missing RGB
alpha in the clipped format is not reconstructed. Metallic-roughness textures
and environment lighting are unsupported.

## Tangent-space normal-map contract

Normal maps require UV0 and a valid material image. Consistent `tf` / `tg`
metadata supplies the tangent frame; mixed or missing handedness uses a geometric
UV frame. Invalid/degenerate frames keep the unperturbed normal. Tangents follow
the affine direction map while normals use the inverse transpose, preserving
orientation under shear and nonuniform scale. Normal maps change shading only.
The geometric fallback can differ from a smoothly baked tangent frame.

## Directional shadow contract

`--shadows on|off` controls one hard directional shadow ray per lit hit. Shadow
acceptance shares material alpha/sidedness policy; BLEND blocks opaquely.
Ambient and emissive light stay unshadowed. There is no added ground receiver,
soft shadow or fractional transmission. Ray offsets use geometric normals.
Shadows require recursion depth at least two; use `--shadows off` if startup
reports a depth-1 device.

## Uniform-scale DQS and normalized bindings

`skm dual-quaternion-uniform-scale` selects positive uniform scale per bone,
with the same unsigned scale blend used by the API. `skm dual-quaternion` keeps
strict proper-rigid validation. Both models preserve fixed `dqr` hemisphere
references and `dqmin` cancellation guards. Scale, shear and reflection are
never silently projected away.

When `sbind`/`sbone` records are present, cage and fragments must carry identical,
complete bindings and explicit weights. The loader evaluates the full original
glTF rig, then compacts its matrix palette and divides the 3x3 linear parts by
the persisted static factor. Keep the matching original glTF unchanged. Normalized files require this
binding-aware reader, even when their skinning model is LBS.
Automatic feedback runs offline in the builder; playback consumes its exported
field and metadata and does not modify animation curves.

`--allow-missing-textures` explicitly omits absent external normal/base-color
images for geometry/animation checks, including Hellhound. Existing images and
other material validation retain their normal behavior. The default remains
strict. This option does not add missing texture appearance.

## Camera controls

| Input | Action |
|---|---|
| Right mouse | Look around |
| W/S, A/D, Q/E | Forward/back, left/right, down/up |
| Shift | Faster movement |
| R or Home | Reset camera |
| Escape | Release mouse capture and clear held keys |

Focus loss releases capture. Resizing preserves camera pose. Both Vulkan
viewers use these controls.

## Command line and startup

Run `--help` for all accepted switches. Common controls are `--width`, `--height`,
`--gpu-index`, `--vsync` / `--no-vsync`, `--frame-count` and `--log-file`.
A positive frame count exits after that many presented frames; zero is interactive.
The log file is overwritten at launch. DXR-only slider/direct controls are rejected.

Initialization loads assets, validates metadata, uploads resources and builds
shaders/acceleration structures each launch; it does not write binary caches.
Errors identify the incompatible asset or device requirement. Preserve the
original material/image package and use a log when diagnosing startup failures.

## Implementation reference

The [PDF guide](SkinnedTetCageVulkanRTSample_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

## Build requirements

The supplied Visual Studio project uses `v145` (Visual Studio 2026 with C++ tools).
CMake also supports VS2022 with `vs2022-d3d12-dxr` (CMake 3.21+)
and VS2026 with `vs2026-d3d12-dxr` (CMake 4.2+). See the
[CMake guide](../BUILDING_WITH_CMAKE.md#presets) for configuration and runtime dependencies.

A Windows Vulkan SDK with glslc and Vulkan RT support is required.
See the [shader guide](shaders/README.md) for SPIR-V deployment.

## License

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](../LICENSE.txt).
