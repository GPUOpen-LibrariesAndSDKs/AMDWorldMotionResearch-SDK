<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# SkinnedTetCageDXRSample

Display skeletal cages using affine tet fragments and selected directly skinned
mini-meshes. The direct path handles high-error or unsafe fragments while shared
border constraints preserve surface continuity.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Run `SkinnedTetCageBuilder` with its supplied default arguments first, from the package
root. This viewer's Visual Studio and launcher defaults use those generated
cages and matching fragments with `scene.glb`. Select this viewer as the
startup project and press F5, or run `RunDemo.cmd -Viewer SkinnedTetCageDXRSample`.
Use `-BinDirectory build/bin/Release` for a custom build location. See
[inputs and launch options](../assets/demo/README.md).

The following command matches the viewer project default:

```bat
SkinnedTetCageDXRSample.exe --cage generated/skinned/scene_uniform_7_tet_cage.obj --fragments generated/skinned/scene_uniform_7_fragments.obj --gltf scene.glb --animation-index 0
```

Use the matching `character.glb` outputs from the skinned builder's aware example:

```bat
SkinnedTetCageDXRSample.exe --cage generated/character_cage.obj --fragments generated/character_fragments.obj --gltf character.glb --animation-index 0
```

The representation slider is hidden by default. To display it:

```bat
SkinnedTetCageDXRSample.exe --cage generated/character_cage.obj --fragments generated/character_fragments.obj --gltf character.glb --animation-index 0 --show-slider
```

Use the corresponding `generated/optimized_cpu_character_*` or
`generated/optimized_gpu_character_*` files to inspect Adam results. Run
`--help` for all threshold, camera, playback and diagnostic options.

## Representation and input requirements

Keep cage, fragments and original GLB from the same builder run. Tet connectivity,
vertex order, original triangle/material provenance and influence rows must agree.
`--gltf` selects skeletal animation; optional `--anim` cage-keyframe input is
ignored when a GLB is supplied and cannot drive directly skinned fragments.

LBS/DQS is read from asset metadata. Rigid DQS requires proper-rigid matrices and
complete `skm`, `dqmin` and indexed `dqr` records; preserve saved reference bones
even when pruning removes their positive cage weights. Explicit zero-weight rows
remain static. Direct mini-meshes require complete exported fragment influences.

Error thresholds select additional direct mini-meshes. SkeletonAdaptive quality
reasons (`saq`/`saf`) and unsafe copied-face continuations can force direct
rendering. Required adaptive fallbacks remain active at slider zero; it cannot
disable mandatory safety requirements. Cage LOD `sbr`/`sld` metadata preserves
original fine articulation through direct fragments. Static affine BLASes stay
fixed; directly skinned mini-BLASes update with the pose.

## Mixed direct/affine border snapping

A real source continuation between direct and affine fragments imposes a hard
positional constraint on the direct side. Store its rest-tet coordinate
(`referenceLocal = p_reference - v0_reference` in the shader's local basis),
then evaluate that coordinate in current and previous animated cages. Replace
the corresponding direct vertex positions exactly. Source-triangle identity
and overlapping boundary segments establish continuation; adjacency or
coincident positions alone do not. This is not a blend or a snap to a corner.

Direct/direct borders remain fully skinned. Affine/affine borders need no direct
update. Snapped normals/tangents follow the affine continuation; for a dynamic
triangle with a snapped corner, closest hit rebuilds one geometric current-pose UV frame.
Motion vectors use the same current/previous constraint. Ambiguous visible
copied-face interfaces force both sides direct; inputs without the required
fragment skinning data are rejected.

## Materials and shading

The clipped OBJ supplies positions, `vn`, UV0 `vt`, vertex `vc` color, tangent
`tg`, original-triangle `st` and per-face `fm` material provenance. The original
GLB supplies material constants and supported `normalTexture` PNG references.
Do not reorder the GLB material table without rebuilding fragments. Invalid
provenance selects an explicit white diffuse fallback.

The viewer uses directional GGX material lighting, hard shadows and an ambient
floor. Base color combines clipped RGB with `baseColorFactor`; base-color
textures and alpha-cutout/transparency are not sampled. Material `doubleSided`
controls primary/shadow back-face acceptance. Normal maps require UV0 and
compatible tangent metadata; `tf` preserves triangle handedness, with a geometric
UV-frame fallback for mixed/undefined signs. External PNG normal maps use linear
views, normal-aware mipmaps and explicit ray-footprint LOD. Keep their URI-relative
layout beside the GLB. Affine normals use the inverse transpose.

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

## Controls and startup

The slider is opt-in with `--show-slider`; M toggles lit/tet-color views. In tet
colors, pure red means the tet is using a directly skinned, updateable mini-BLAS.
Other controls are listed by `--help`.
Startup loads geometry/materials, analyzes seams, compiles shaders and builds
GPU resources each launch. It does not write binary asset caches. The progress
window remains responsive through the first frame. Runtime buffers use DEFAULT
heaps with frame-indexed upload staging for changing pose data.

## Implementation reference

The [PDF guide](SkinnedTetCageDXRSample_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

## Build requirements

The supplied Visual Studio project uses `v145` (Visual Studio 2026 with C++ tools).
CMake also supports VS2022 with `vs2022-d3d12-dxr` (CMake 3.21+)
and VS2026 with `vs2026-d3d12-dxr` (CMake 4.2+). See the
[CMake guide](../BUILDING_WITH_CMAKE.md#presets) for configuration and runtime dependencies.

Deploy the project shaders, [shared HLSL includes](../shaders/shared/README.md)
and DXC runtime DLLs with the executable.

## License

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](../LICENSE.txt).
