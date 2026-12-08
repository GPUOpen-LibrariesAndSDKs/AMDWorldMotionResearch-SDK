<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# TetCageAPI

TetCageAPI is a header-only C++ library for building tetrahedral cages around
static, keyframe-animated and skinned surfaces. It splits the surface into
fragments that follow cage deformation. This repository includes the API,
two builders, five viewers and example assets.

The API consumes arrays and vectors and is independent of OBJ, glTF/GLB and other file formats.

> Experimental research source code, provided as is. Interfaces and behavior
> may change. GPU acceleration is highly experimental; CPU construction and
> optimization remain available.

## Choose a workflow

| Goal | Project | Purpose |
|---|---|---|
| Build static or matching-topology OBJ keyframe cages | [TetCageBuilder](TetCageBuilder/README.md) | Construct, refine and fit cages |
| Build skinned GLB/glTF cages | [SkinnedTetCageBuilder](SkinnedTetCageBuilder/README.md) | Grid or skeleton-driven construction with LBS/DQS |
| View static/keyframe cages with DXR | [TetCageDxrSample](TetCageDxrSample/README.md) | Animate surface fragments through the cage |
| View skinned cages with DXR | [SkinnedTetCageDXRSample](SkinnedTetCageDXRSample/README.md) | Cage playback with selected direct-skinning fallback |
| Compare cage and original-mesh animation | [HybridRasterDXRTetCageSample](HybridRasterDXRTetCageSample/README.md) | Raster/DXR comparison using LBS |
| View static/keyframe cages with Vulkan | [TetCageVulkanRTSample](TetCageVulkanRTSample/README.md) | Cage-keyframe playback |
| View skinned cages with Vulkan | [SkinnedTetCageVulkanRTSample](SkinnedTetCageVulkanRTSample/README.md) | Affine cage playback using LBS/DQS |

## Overview

The builders prepare cages and matching clipped fragments; the viewers play
them using keyframe positions or skeletal animation. Keep each cage, fragment
file and source animation together.

Both builders support uniform or adaptive grids and a single enclosing
tetrahedron. Skinned models also support skeleton-adaptive construction, with
optional aware policies for stricter coverage and quality checks. Cage repair
adjusts weights while preserving the original animation. The skinned builder
[automatic mode](SkinnedTetCageBuilder/README.md#automatic-configuration)
searches construction and repair settings, influence limits and fitting profiles
against validation poses, with an optional exported-tet budget. The builder
READMEs explain influence/error priorities and CPU/GPU fitting; CPU execution is
the default.

Construction modes suit different inputs. The project READMEs explain their
requirements, settings and validation limits. The skinned DXR viewer supports
direct-skinning fallbacks; Vulkan and the comparison viewer have narrower
playback requirements.

## Build and try the examples

Build the supplied Visual Studio solution with Visual Studio 2026 C++ tools,
or follow [Building with CMake](BUILDING_WITH_CMAKE.md) for VS2022/VS2026,
CPU/GPU configurations and API consumption. The viewers require Windows and
the corresponding graphics SDK and hardware.

Run the matching builder with its project defaults before starting a viewer:

- **Keyframes:** `TetCageBuilder` reads root-level `frame0.obj` through `frame4.obj` as one sequence and builds a uniform `7 x 7 x 7` cage. Both keyframe viewers use all five generated cage frames and matching fragments under `generated/keyframe/`.
- **Skinned:** `SkinnedTetCageBuilder` builds root-level `scene.glb` uniformly at `7 x 7 x 7`. Both skinned viewers and the comparison viewer use its matching outputs under `generated/skinned/` with the original GLB.

Then select the viewer as the startup project and press F5. The
[skinned builder README](SkinnedTetCageBuilder/README.md#bundled-character-with-skeletonadaptive)
also gives a skeleton-adaptive example for root-level `character.glb`.
See [example inputs and launcher usage](assets/demo/README.md) for `RunDemo.cmd`
and the alternate prebuilt procedural cages.

## API integration and further reading

Include [TetCageAPI.h](include/TetCageAPI.h) and keep all six API headers
together. Static/keyframe and bone-animation workflows share a base module;
GPU acceleration and opacity micromaps (OMMs) are optional.

Use the [API architecture guide](include/ARCHITECTURE.md) for module ownership
and integration details, and the [engine-integration guidance](skills/tet-cage-engine-integrator/SKILL.md)
for bringing the API into an engine. Each project's README contains its
commands and controls; its adjacent PDF adds implementation details.
AI tools assisted in writing the API and samples.

## License

All bundled demo assets under `assets/demo/`—models, textures, material files,
buffers, cage/keyframe data, clipped fragments and launch files—are AMD procedural
demo content. Copyright (c) 2026 Advanced Micro Devices, Inc. They are distributed
under the zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](LICENSE.txt).
The exact shipped files, their checksums, provenance and licenses are listed in
[the bundled asset license inventory](assets/demo/LICENSES.json).

The file 'character.glb' is a modified model from the Universal Animation Library (https://quaternius.itch.io/universal-animation-library) it is distributed under the CC0 1.0 license (https://creativecommons.org/publicdomain/zero/1.0). All other model files have been procedurally generated by C++ code that has been written inside AMD. They are distributed under the zlib License.

The root-level `scene.glb` and `frame0.obj` through `frame4.obj` are the AMD
procedural model files covered by that zlib notice. The same inventory records
all seven required root files, their licenses and current approved hashes.

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](LICENSE.txt).
