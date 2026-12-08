<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Shared HLSL helpers

The three DXR samples include the shared HLSL functions in this directory. Run
a viewer to exercise them; the include files do not have their own executable.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Run the two comparison paths that share these helpers:

```bat
HybridRasterDXRTetCageSample.exe --cage generated/uniform_cage.obj --fragments generated/uniform_fragments.obj --gltf scene.glb --mode tet
HybridRasterDXRTetCageSample.exe --cage generated/uniform_cage.obj --fragments generated/uniform_fragments.obj --gltf scene.glb --mode full
```

Use matching rest-space LBS assets. More examples are in the
[comparison sample guide](../../HybridRasterDXRTetCageSample/README.md#run-examples).

## Overview

The three DXR sample projects share small HLSL includes authored in this folder.
The source shaders include them through `../../shaders/shared/`, so the same
relative tree works in a source checkout and beside a deployed executable.

| Include | Consumers | Behavior |
|---|---|---|
| `TetCageBonePoint.hlsli` | Skinned DXR and hybrid updates/full-mesh skinning | Column-major bone point transforms |
| `TetCageBoneMatrix.hlsli` | Skinned DXR update/hit; hybrid update/full-mesh skinning | Upper-3x3 bone direction transforms |
| `TetCageUpdateMath.hlsli` | Skinned DXR and hybrid updates | Safe normalization, determinant, instance bit packing, finite checks and tet shape |
| `TetCageBarycentric.hlsli` | Static/keyframe and skinned DXR hits | Unclamped world-space tet barycentrics and recombination for motion vectors |
| `TetCageRasterMath.hlsli` | Hybrid full mesh and tet raster | Normal normalization and perpendicular direction |
| `TetCageColor.hlsli` | Hybrid full mesh, tet raster and shadow composite | Linear-to-sRGB conversion |
| `TetCageDerivativeFrame.hlsli` | Hybrid full mesh and tet raster | Pixel-derivative normal-map tangent frames and handedness |

Includes do not declare resources, constants or shader entry points. Consumer
buffer layouts, registers, matrix conventions, thresholds, summation order,
normal fallbacks, direct/affine ownership, seam snapping, alpha/shadow handling
and current/previous motion reconstruction retain their existing contracts.
Include the bone helpers after `BoneMatrix` is defined; include derivative frame
helpers after the raster normalization helpers.

The header-only builder's optimizer shaders remain embedded in the API and do
not depend on runtime HLSL files. GLSL for Vulkan is owned by the Vulkan shader
project. DQS layouts and material/fallback policy remain renderer-specific.

## Build and deployment

CMake registers shared includes as target sources and copies them to
`bin/<config>/shaders/shared/`. The always-run shared copy target is reused by
consuming samples so parallel builds have one writer per include. Editing an
include or deleting a deployed copy refreshes it on the next requested sample
build, even when the executable is current.

Visual Studio project files register the same canonical includes and deploy
them to `$(TargetDir)shaders/shared/`. Their MSBuild Copy tasks skip unchanged
files and retry transient file locks during parallel project builds.

Keep these directories together in a delivered runtime package:

```text
<executable directory>/shaders/shared/
<executable directory>/TetCageDxrSample/shaders/
<executable directory>/SkinnedTetCageDXRSample/shaders/
<executable directory>/HybridRasterDXRTetCageSample/shaders/
```

Deploy the sample directories you use and their common includes. Runtime DXC
compilation uses an include handler and the selected shader's parent directory,
so includes resolve from that shader tree. Custom shader locations must retain
this relative common tree. See [CMake deployment](../../BUILDING_WITH_CMAKE.md#dxc-runtime-deployment).
