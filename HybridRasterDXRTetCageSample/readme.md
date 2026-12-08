<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# HybridRasterDXRTetCageSample

Compare tet-animated geometry with full-mesh LBS across independently animated
copies. Both paths rasterize primary visibility and trace DXR hard shadows.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Run `SkinnedTetCageBuilder` with its supplied default arguments first, from the package
root. This viewer's Visual Studio and launcher defaults use those generated
cages and matching fragments with `scene.glb`. Select this viewer as the
startup project and press F5, or run `RunDemo.cmd -Viewer HybridRasterDXRTetCageSample`.
Use `-BinDirectory build/bin/Release` for a custom build location. See
[inputs and launch options](../assets/demo/README.md).

The following command matches the viewer project default:

```bat
HybridRasterDXRTetCageSample.exe --cage generated/skinned/scene_uniform_7_tet_cage.obj --fragments generated/skinned/scene_uniform_7_fragments.obj --gltf scene.glb --animation-index 0 --instances 4 --instance-grid 2,2 --mode tet
```

These commands use the skinned builder's uniform `scene.glb` cage/fragment pair.
Replace paths with one matching build; DQS and required direct tet fallback are
unsupported in the tet path.

```bat
HybridRasterDXRTetCageSample.exe --cage generated/uniform_cage.obj --fragments generated/uniform_fragments.obj --gltf scene.glb --animation-index 0 --instances 16 --instance-grid 4,4 --mode tet --no-vsync
```

```bat
HybridRasterDXRTetCageSample.exe --cage generated/uniform_cage.obj --fragments generated/uniform_fragments.obj --gltf scene.glb --animation-index 0 --instances 16 --instance-grid 4,4 --mode full --no-vsync
```

## How the comparison works

Tet mode interpolates/skins cage vertices, rasterizes the clipped fragments and
updates affine TLAS instances over shared static per-tet BLASes. Full mode skins
the original mesh separately for each copy, rasterizes it and updates its full
BLAS. Both representations remain resident. Tab switches primary visibility and
shadow geometry together and resets timing history. The comparison includes
rendering and acceleration-structure work; it is not a general engine benchmark.

The GPU HUD shows pass timings, rolling statistics and geometry counts. Frames
are CPU/GPU serialized, so results depend on that scheduling model as well as
hardware, asset and instance count. Use the same pose, material, camera and
instance settings when comparing modes.

## Tet shading normals

Tet mode defaults to `--tet-normal-mode affine`, transporting normals with the
cage inverse transpose. `--tet-normal-mode skinned` instead skins original source
vertex normals once in a GPU compute pass and interpolates those results at
mini-mesh vertices using saved source-triangle barycentrics. Positions remain
tet-affine. This restores the original source-normal interpolation field.

```bat
HybridRasterDXRTetCageSample.exe --cage generated/skinned/scene_uniform_7_tet_cage.obj --fragments generated/skinned/scene_uniform_7_fragments.obj --gltf scene.glb --mode tet --tet-normal-mode skinned
```

Source bindings, weights and copy-major normal/tangent buffers use DEFAULT heaps.
The normal-only compute entry skips position skinning. Both it and full-mesh
skinning skip tangents for source vertices unused by normal maps; shared source
vertices retain tangents if any incident material needs them. Unmapped fragments
also skip tangent-buffer reads. Normal-map validation and mixed-sign geometric UV
fallback remain. No vertex-shader matrix inverse is computed.

Press **N** to switch source-skinned and tet-animated normals. The title and HUD
show **N: switch tet normals** and the active mode when switching is available.
Switching resets timing history and preserves positions, source animation and
shadow geometry. Full mode retains its original source-mesh LBS shading.
The skinned-normal option requires the matching animated GLB and is LBS-only.
The normal preparation pass contributes to cage-skin timing; raster time includes
interpolation. Compare complete GPU frame time for performance decisions.

### Vertex sharing

Both API clippers reuse exact complete vertex payloads inside each tet. Genuine
normal/UV/custom-attribute/weight seams and per-vertex source-relative coordinate
domains remain separate. Hybrid also shares identical packed raster attributes
and equivalent source-normal bindings, rather than treating every source-triangle
ID as a seam. Triangle order, material provenance and geometry are preserved.
Copies in different tets retain their own deformation owner.

## Controls

| Input | Action |
|---|---|
| Tab | Switch tet/full representation |
| N | Switch source-skinned / tet-animated normals |
| H / R | Toggle timing HUD / reset timing history |
| Space or P | Pause/resume animation |
| Right mouse | Look around |
| W/S, A/Y or D | Move forward/back, left/right |
| Escape | Exit |

`--mode`, `--instances`, `--instance-grid`, animation and display options are
listed by `--help`. The default comparison uses a 4 x 4 grid of copies.

## Inputs, materials and limits

Use rest-space LBS assets. Preserve matching cage/fragment topology, influences,
GLB material numbering and original source-triangle provenance. SkeletonAdaptive
quality reasons or unsafe copied-face continuations requiring direct fragments
are rejected; use [skinned DXR](../SkinnedTetCageDXRSample/README.md) for those assets.
A sampled-safe build still needs checking at actual playback times.

Both paths support material constants and normal maps; base-color textures and
general transparency are outside this sample. Raster pixel shading enforces
material `doubleSided`; hard shadows use the documented whole-object two-sided
approximation. Normal maps change shading, not shadow geometry. Ground receives
the same directional hard shadows. Affine normals use inverse-transpose transforms.

## Startup and deployment

Assets, material images, shaders and acceleration structures are prepared on
every launch; no binary asset cache is written. Startup reports progress until
the first frame. Long-lived GPU resources use DEFAULT heaps, with staging for
changing inputs. Preserve project shaders, [shared HLSL includes](../shaders/shared/README.md)
and DXC runtime DLLs beside the executable.

## Implementation reference

The [PDF guide](HybridRasterDXRTetCageSample_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

## Build requirements

The supplied Visual Studio project uses `v145` (Visual Studio 2026 with C++ tools).
CMake also supports VS2022 with `vs2022-d3d12-dxr` (CMake 3.21+)
and VS2026 with `vs2026-d3d12-dxr` (CMake 4.2+). See the
[CMake guide](../BUILDING_WITH_CMAKE.md#presets) for configuration and runtime dependencies.

## License

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](../LICENSE.txt).
