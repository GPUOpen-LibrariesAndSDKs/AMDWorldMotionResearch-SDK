<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Vulkan shaders

These sources supply cage deformation, affine instances, material hits and hard
shadows for the Vulkan viewers. They are shader stages, not a separate executable.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Run examples

Use the consuming viewer with matching builder output:

```bat
TetCageVulkanRTSample.exe --mini-mesh generated/static/frame0_clipped_tets_combined.obj --rest-cage generated/static/frame0_tet_cage.obj
```

## Overview

The canonical GLSL sources live in `SkinnedTetCageVulkanRTSample/shaders`.
Both viewers compile them; the static/keyframe viewer uses cage-keyframe
interpolation rather than skeletal skinning. Compute stages write current/
previous cages and affine instance records. Ray stages trace static mini-BLASes
through the current TLAS and share material, normal-map and shadow logic.

CMake and Visual Studio use Vulkan SDK `glslc --target-env=vulkan1.2` to build
SPIR-V, deployed under the executable's `shaders` directory. Preserve the compiled
files with the viewer. Edit canonical sources and rebuild to refresh them.

For stage responsibilities, resource flow and algorithm details, see the
[implementation architecture](../ARCHITECTURE.md) and [viewer guide](../README.md).
