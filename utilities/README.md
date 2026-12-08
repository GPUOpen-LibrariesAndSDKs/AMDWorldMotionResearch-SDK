<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Shared sample C++ utilities

The sample builders and viewers share parsing, animation, geometry and renderer
helpers here. These utilities are compiled into their consumers; they are not
a separate executable.

`SkinningBinding.h` shares strict `sbind`/`sbone` serialization, parsing and
runtime matrix remapping between the skinned builder, DXR and Vulkan samples.
It validates matching original/output palettes and static bind factors.
`TetCageRuntimeDqs.h` supplies CPU point evaluation for rigid DQS and positive
uniform-scale DQS, matching the active matrix-SRV shaders.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

DXR resource-transition/UAV descriptors and acceleration-structure scratch-size
rules share one implementation in `DxrUtilities.h`. The static, skinned and
hybrid viewers use those helpers; callers retain command recording and resource
lifetime ownership.

Run a consumer that uses these helpers:

```bat
SkinnedTetCageBuilder.exe scene.glb generated/uniform_cage.obj --uniform-cage --write-clipped-tet-surfaces generated/uniform_fragments.obj --threads 0
SkinnedTetCageDXRSample.exe --cage generated/uniform_cage.obj --fragments generated/uniform_fragments.obj --gltf scene.glb --animation-index 0
```

Replace the asset paths with your files. See the
[builder examples](../SkinnedTetCageBuilder/README.md#run-examples) and
[viewer examples](../SkinnedTetCageDXRSample/README.md#run-examples) for more modes.

## Overview

The builder and viewer samples share their common algorithms here. The public
[header API](../include/TetCageAPI.h) remains independently usable and does not
include or link these private sample utilities.

| Files | Shared responsibility | Consumers |
|---|---|---|
| `Json.h`, `Json.cpp` | Owned JSON values, parsing dialects, numeric arrays and binary/base64 decoding | Skinned builder, skinned DXR, hybrid and both Vulkan viewers |
| `GltfData.h`, `GltfAnimation.h` | Buffer/accessor records, arbitrary influence sets, immutable animation sampling and nearest-source search | Skinned DXR, hybrid and both Vulkan viewers |
| `SkeletonAdaptiveQuality.h` | Shared version-1 reason-byte validation, including volume/shape floor bits | Skinned builder, skinned DXR, hybrid and Vulkan readers using those loaders |
| `SampleMath.h` | CPU vector, matrix and tet-affine math | Skinned DXR, hybrid and both Vulkan viewers |
| `MeshBoundary.h`, `MeshBoundary.cpp` | Borrowed mesh views, geometric weld/boundary extraction, projected seam matching and copied-face diagnostics | Skinned DXR, hybrid and both Vulkan viewers |
| `RendererMath.h`, `RendererMath.cpp` | CPU quality guards, point skinning and animation bounds | Skinned DXR, hybrid and both Vulkan viewers (shared scene-loader DQS) |
| `OutputDirectories.h` | Creates missing parent directories for cages, materials and separately selected reports before opening files | Both offline builders |
| `StringUtilities.h`, `StringUtilities.cpp` | Strict numeric CLI conversion | Both Vulkan viewers |
| `Win32Util.h`, `WindowUtilities.h` | UTF path conversion, HRESULT diagnostics, DXR mouse/threshold UI, Vulkan startup layout and message routing | Windows viewer front ends |
| `DxrUtilities.h`, `DxrUtilities.cpp` | Borrowed camera state, buffer descriptors/creation and swap-chain creation | Skinned DXR and hybrid viewers |

Compiled portable code belongs to the private CMake target
`TetCageSampleUtilities`. Windows DXR resource/camera code belongs to
`TetCageDxrUtilities`. The hand-authored Visual Studio projects list the same
needed `.cpp` files under **Shared Utilities** and disable builder precompiled
headers for those files. See the [CMake build guide](../BUILDING_WITH_CMAKE.md#shared-sample-utilities).
Template helpers support sample-specific scene types; forwarding headers keep
include paths local without duplicating implementations.

## Policy and ownership

The API does not depend on these sample utilities. Borrowed geometry/camera
views do not own their inputs; output containers remain owned by their callers.
Scratch stays per call or per worker. Each sample owns its material, skinning,
quality/fallback and rendering policies, so shared helpers do not imply identical
features across DXR, hybrid and Vulkan viewers.

`RendererMath.cpp::skinCagePointDqsCpu` uses the portable runtime DQS core
directly from influence rows without temporary bone/weight vectors. Consumers
must compile its shared implementation when linking scene-loader DQS support.
