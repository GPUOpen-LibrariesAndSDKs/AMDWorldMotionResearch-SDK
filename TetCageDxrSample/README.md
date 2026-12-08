<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# TetCageDxrSample

Display static or matching-topology cage animation with Direct3D 12/DXR.
Per-tet fragments keep static BLASes; affine cage transforms animate TLAS instances.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Run `TetCageBuilder` with its supplied default arguments first, from the package
root. This viewer's Visual Studio and launcher defaults use those generated
cages and matching fragments and play all five keyframes. Select this viewer as the
startup project and press F5, or run `RunDemo.cmd -Viewer TetCageDxrSample`.
Use `-BinDirectory build/bin/Release` for a custom build location. See
[inputs and launch options](../assets/demo/README.md).

The following command matches the viewer project default:

```bat
TetCageDxrSample.exe --mini-mesh generated/keyframe/frame0_clipped_tets_combined.obj --rest-cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame1_deformed_tet_cage.obj --cage generated/keyframe/frame2_deformed_tet_cage.obj --cage generated/keyframe/frame3_deformed_tet_cage.obj --cage generated/keyframe/frame4_deformed_tet_cage.obj --fps 2 --loop-mode pingpong
```

Use the matching output from `TetCageBuilder`; commands assume the executable
is on `PATH`. The static example below matches the builder's static example.

```bat
TetCageDxrSample.exe --mini-mesh generated/static/frame0_clipped_tets_combined.obj --rest-cage generated/static/frame0_tet_cage.obj
```

For the five-file CPU Adam output (use `generated/optimized_gpu` for GPU output):

```bat
TetCageDxrSample.exe --mini-mesh generated/optimized/frame0_clipped_tets_combined.obj --rest-cage generated/optimized/frame0_tet_cage.obj --cage generated/optimized/frame0_tet_cage.obj --cage generated/optimized/frame1_optimized_tet_cage.obj --cage generated/optimized/frame2_optimized_tet_cage.obj --cage generated/optimized/frame3_optimized_tet_cage.obj --cage generated/optimized/frame4_optimized_tet_cage.obj --fps 24 --loop-mode pingpong
```

## Playback and inputs

`--rest-cage` supplies the affine reference; repeated `--cage` or `--cage-list`
supplies matching cage frames. Without an explicit rest cage the first cage
frame is used. Preserve vertex order and tet connectivity. `--fps` sets intervals
per second; `--playback-seconds` can override duration and `--loop-mode` selects
wrap, pingpong or once. Use `--help` for all options.

The renderer interpolates current/previous cage positions on the GPU, updates
affine TLAS transforms and leaves mini-BLAS geometry fixed. Motion vectors
recompose the same tet coordinate in current and previous cages. This viewer
does not perform skeletal skinning or direct-fragment fallback.

## Materials and normal maps

Clipped vertex colors supply base color. Optional `--gltf source.glb` resolves
`fm` material provenance and supported normal textures; it does not drive
animation. Keep material numbering and image URIs consistent with the source.
The sample supports material constants and external linear PNG normal maps
with explicit UV0 and compatible tangent metadata. Base-color textures and
general alpha transparency are not implemented in this DXR viewer. Missing
material provenance uses an explicit fallback rather than material zero.

## Controls and startup

Right mouse enables look; WASD moves the camera. See `--help` for playback
controls and window options. A progress bar tracks initialization through the first frame.
Startup loads assets, compiles shaders and creates GPU resources on every launch; it does not write a binary asset cache. Runtime
buffers and static mini-BLAS data reside in GPU-local DEFAULT resources, with
bounded upload staging for changing data.

## Implementation reference

The [PDF guide](TetCageDxrSample_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

## Build requirements

The supplied Visual Studio project uses `v145` (Visual Studio 2026 with C++ tools).
CMake also supports VS2022 with `vs2022-d3d12-dxr` (CMake 3.21+)
and VS2026 with `vs2026-d3d12-dxr` (CMake 4.2+). See the
[CMake guide](../BUILDING_WITH_CMAKE.md#presets) for configuration and runtime dependencies.

Keep the deployed project shader directory, `shaders/shared` and DXC runtime
DLLs beside the executable; see [shared HLSL deployment](../shaders/shared/README.md).

## License

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](../LICENSE.txt).
