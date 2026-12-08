<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# TetCageVulkanRTSample

Render static surfaces or matching-topology cage keyframes with Windows Vulkan
ray tracing. Per-tet fragments keep immutable BLASes while compute-authored
affine instances update the TLAS.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Run `TetCageBuilder` with its supplied default arguments first, from the package
root. This viewer's Visual Studio and launcher defaults use those generated
cages and matching fragments and play all five keyframes. Select this viewer as the
startup project and press F5, or run `RunDemo.cmd -Viewer TetCageVulkanRTSample`.
Use `-BinDirectory build/bin/Release` for a custom build location. See
[inputs and launch options](../assets/demo/README.md).

The following command matches the viewer project default:

```bat
TetCageVulkanRTSample.exe --mini-mesh generated/keyframe/frame0_clipped_tets_combined.obj --rest-cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame1_deformed_tet_cage.obj --cage generated/keyframe/frame2_deformed_tet_cage.obj --cage generated/keyframe/frame3_deformed_tet_cage.obj --cage generated/keyframe/frame4_deformed_tet_cage.obj --fps 2 --loop-mode pingpong
```

These paths match `TetCageBuilder` output. Commands assume the executable is on `PATH`.

```bat
TetCageVulkanRTSample.exe --mini-mesh generated/static/frame0_clipped_tets_combined.obj --rest-cage generated/static/frame0_tet_cage.obj
```

For CPU Adam cage frames (replace the directory for GPU output):

```bat
TetCageVulkanRTSample.exe --mini-mesh generated/optimized/frame0_clipped_tets_combined.obj --rest-cage generated/optimized/frame0_tet_cage.obj --cage generated/optimized/frame0_tet_cage.obj --cage generated/optimized/frame1_optimized_tet_cage.obj --cage generated/optimized/frame2_optimized_tet_cage.obj --cage generated/optimized/frame3_optimized_tet_cage.obj --cage generated/optimized/frame4_optimized_tet_cage.obj --fps 24 --loop-mode pingpong
```

## Playback inputs

`--rest-cage` selects the affine reference. Repeated `--cage` or `--cage-list`
provides matching cage frames; absent an explicit rest cage, the first frame is
used. A cage-list file lists one path per line. Preserve vertex order and tet
connectivity. `--fps` controls intervals per second, `--playback-seconds` can
set duration and `--loop-mode` chooses wrap, pingpong or once. Use `--help` for
all accepted options.

Current/previous cage interpolation and affine-instance construction run on the
GPU. BLAS geometry remains static and only the TLAS instances change. This
viewer does not perform skeletal skinning or directly skinned fragment fallback.

## Materials, controls and limits

Optional `--gltf source.glb` loads the matching material table and images for
clipped `fm` records; it does not use GLB animation or geometry for playback.
Without a GLB, clipped colors use the fallback material. Image formats, UV0,
normal maps, alpha and texture limits follow the shared
[Vulkan material contract](../SkinnedTetCageVulkanRTSample/README.md#base-color-texture-contract).
Metallic-roughness textures and general transparency are unsupported.

Shadows are on by default; `--shadows off` disables them or permits depth-1
hardware. The fixed hard-shadow path shares material acceptance. There is no
added ground receiver. Both Vulkan viewers share
[camera controls](../SkinnedTetCageVulkanRTSample/README.md#camera-controls).
`--frame-count`, `--log-file`, `--gpu-index`, window and presentation controls
support bounded runs and diagnostics.

## Startup and deployment

Assets, images and GPU resources are prepared on every launch, with progress
and optional logging. No binary asset cache is written. Preserve the matching
cage/fragment pair and URI-relative source images. Long-lived frame resources
are device-local; upload/readback staging remains bounded.

## Implementation reference

The [PDF guide](TetCageVulkanRTSample_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

## Build requirements

The supplied Visual Studio project uses `v145` (Visual Studio 2026 with C++ tools).
CMake also supports VS2022 with `vs2022-d3d12-dxr` (CMake 3.21+)
and VS2026 with `vs2026-d3d12-dxr` (CMake 4.2+). See the
[CMake guide](../BUILDING_WITH_CMAKE.md#presets) for configuration and runtime dependencies.

A Windows Vulkan SDK with glslc and Vulkan RT hardware is required.
See the [shader guide](shaders/README.md) for SPIR-V deployment.

## License

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](../LICENSE.txt).
