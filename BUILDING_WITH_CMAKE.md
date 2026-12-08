<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Building and consuming TetCageAPI with CMake

CMake support is provided alongside the hand-authored Visual Studio projects.
It preserves `include/TetCageAPI.h` as the entry point, installing it with
`TetCageAPI_Base.h`, `TetCageAPI_Keyframe.h`, `TetCageAPI_Skinned.h`,
`TetCageAPI_D3D12.h` and `TetCageAPI_OMM.h`. Each consumer uses one consistent
feature-macro set; optional GPU/OMM headers load only when enabled.

## Quick start

Run preset commands from the repository root. Ninja and VS2022 presets require
CMake 3.21 or newer; VS2026 presets require CMake 4.2 or newer. The Ninja presets
also require Ninja and a C++17 compiler on `PATH`. Each Visual Studio preset
requires its named Visual Studio version, the Desktop development with C++
workload and a Windows SDK.

Portable CPU builders:

```bash
cmake --preset ninja-release
cmake --build --preset ninja-release
```

Windows D3D12 builders, DXR samples, and the Vulkan samples when their SDK is installed:

```bat
cmake --preset vs2022-d3d12-dxr
cmake --build --preset vs2022-d3d12-dxr-release
```

With Visual Studio 2026 and CMake 4.2+:

```bat
cmake --preset vs2026-d3d12-dxr
cmake --build --preset vs2026-d3d12-dxr-release
```

Generated executables are under each build directory's `bin/<configuration>/`
folder; for example, `out/build/ninja-release/bin/Release/TetCageBuilder`
(on Windows, add `.exe`).

## Presets

| Configure preset | Purpose |
|---|---|
| `ninja-debug` | Debug portable builders |
| `ninja-release` | Release portable builders |
| `vs2022-cpu` | VS2022 CPU builder projects; CMake 3.21+ |
| `vs2022-d3d12-dxr` | VS2022 D3D12 builders, DXR samples, and optional Vulkan samples; CMake 3.21+ |
| `vs2026-cpu` | VS2026 CPU builder projects; CMake 4.2+ |
| `vs2026-d3d12-dxr` | VS2026 D3D12 builders, DXR samples, and optional Vulkan samples; CMake 4.2+ |

The Visual Studio presets are visible only on Windows. Create a local
`CMakeUserPresets.json` for machine-specific SDK/compiler paths; the repository
does not supply one.

The VS2022 generator is `Visual Studio 17 2022`; the VS2026 generator is
`Visual Studio 18 2026`. Both target x64. VS2026 presets inherit the corresponding
VS2022 feature settings, so changing a shared CPU/GPU policy updates both.
Each preset expands `${presetName}` into its own build and install directories;
do not reuse a configured VS2022 build directory for VS2026.

CMake selects each generator's native toolset: `v143` for VS2022 and `v145` for
VS2026. Presets use the native toolset and select the installed generator instance.
For an intentional override, use a local user preset or a fresh explicit
configure with `-T`; `CMAKE_GENERATOR_INSTANCE` selects a particular installed
instance. The upstream [VS2022 generator documentation](https://cmake.org/cmake/help/latest/generator/Visual%20Studio%2017%202022.html)
and [VS2026 generator documentation](https://cmake.org/cmake/help/latest/generator/Visual%20Studio%2018%202026.html)
describe these options and minimum CMake versions.

Build presets provide Debug and Release variants for each Visual Studio version.
All seven supplied `.vcxproj` projects use `v145` in every configuration.
Build `TetCageBuilders.sln` with Visual Studio 2026 and the v145 C++ tools
installed. CMake-generated projects use their preset generator's toolset.

## Project options

| Option | Default | Meaning |
|---|---:|---|
| `TETCAGE_BUILD_STATIC_BUILDER` | On at top level | Build `TetCageBuilder` |
| `TETCAGE_BUILD_SKINNED_BUILDER` | On at top level | Build `SkinnedTetCageBuilder` |
| `TETCAGE_BUILD_DXR_SAMPLES` | On for top-level Windows builds | Build all three Windows DXR samples |
| `TETCAGE_BUILD_VULKAN_SAMPLE` | On for top-level Windows builds | Probe the Vulkan SDK and build both Vulkan sample executables when found |
| `TETCAGE_ENABLE_BUILDER_D3D12` | Off | Enable optional D3D12 builder backends |
| `TETCAGE_ENABLE_PCH` | On | Precompile the public header per builder target |
| `TETCAGE_WARNINGS_AS_ERRORS` | Off | Treat sample warnings as errors |
| `TETCAGE_CONFIGURE_EVALUATION_DEBUGGER` | Auto | Use evaluation arguments when inputs exist and shared defaults are disabled |
| `TETCAGE_CONFIGURE_DEMO_DEBUGGER` | On at top level | Use shared builder defaults and viewer arguments for their generated outputs |
| `TETCAGE_COPY_DXC_RUNTIME` | On | Copy `dxcompiler.dll` and `dxil.dll` beside DXR executables |
| `TETCAGE_DXC_RUNTIME_DIR` | Empty | Explicit directory containing the DXC runtime DLLs |
| `TETCAGE_INSTALL` | On at top level | Install/export the header-only package |

Non-Windows builds must leave DXR, Vulkan-sample, and builder-D3D12 options
disabled. The Vulkan samples are currently Windows-only.

## CMake API targets

| Target | Enabled header surface |
|---|---|
| `TetCage::Header` | Low-level base; prefer a workflow target |
| `TetCage::Static` | Static and matching-topology keyframe API |
| `TetCage::Skinned` | Skinned API |
| `TetCage::StaticOmm` | Static/keyframe plus CPU OMM support |
| `TetCage::SkinnedOmm` | Skinned plus CPU OMM support |
| `TetCage::All` | Both builder workflows |
| `TetCage::AllOmm` | Both workflows plus CPU OMM support |
| `TetCage::BuilderD3D12` | Windows D3D12 builder support; combine with a workflow target |

In-tree consumer:

```cmake
add_subdirectory(path/to/TetCageAPI TetCageAPI-build)
target_link_libraries(MyAssetCooker PRIVATE TetCage::Skinned)
```

OMM-enabled consumer:

```cmake
target_link_libraries(MyAssetCooker PRIVATE TetCage::SkinnedOmm)
```

Windows D3D12-enabled consumer:

```cmake
target_link_libraries(MyAssetCooker
    PRIVATE
        TetCage::Skinned
        TetCage::BuilderD3D12)
```

Source-tree consumption defaults builders, rendering samples, and install rules
off.

## Installed package

The package version is `2026.10.0`.

```bash
cmake --install out/build/ninja-release --prefix /chosen/prefix
```

Downstream project:

```cmake
find_package(TetCageAPI CONFIG REQUIRED)
target_link_libraries(MyAssetCooker PRIVATE TetCage::Static)
```

Set `CMAKE_PREFIX_PATH` or `TetCageAPI_DIR` when CMake cannot locate the chosen
prefix.

## Bundled inputs and sample defaults

The package includes small procedural sources and prebuilt viewer cages under
`assets/demo/`. The supplied solution has default arguments for all seven apps.
CMake Visual Studio generators set the same arguments from `assets/demo/launch.json`
when `TETCAGE_CONFIGURE_DEMO_DEBUGGER=ON`; the working directory is the source
root. The shared defaults take precedence over evaluation debugger arguments
when both options are enabled. Builders read `frame0.obj` through `frame4.obj`
as one keyframe sequence, or `scene.glb` uniformly, at `7 x 7 x 7`, writing
`generated/keyframe/` or `generated/skinned/`. The package always includes those
six inputs plus `character.glb` at its root. After compilation, run the matching
builder with its defaults before selecting a viewer and pressing F5. Both
keyframe viewers consume all five generated cage frames and the matching rest
fragments; skinned and hybrid viewers consume the generated scene cage and
fragments with `scene.glb`. The small prebuilt procedural cages remain alternate
inputs and are not overwritten by the builders.
From the package root, `RunDemo.cmd -Viewer TetCageVulkanRTSample -BinDirectory build/bin/Release`
also launches a built viewer. See [demo usage](assets/demo/README.md).

The two builders are portable CPU applications unless builder D3D12 support is
enabled on Windows. The established DXR rendering samples are Windows-only and
compile HLSL through DXC at runtime. `TetCageVulkanRTSample` and
`SkinnedTetCageVulkanRTSample` are separate Windows ports. The first consumes
the static/keyframe workflow, uploads matching-topology cage frames once, and
interpolates current/previous cages in Vulkan compute. The second loads the
shared skinned scene contract. Both own a
Win32 Vulkan device/swapchain/present loop plus device-local cage/fragment
buffers. Build-time `glslc` compilation produces nine Vulkan 1.2 modules:
cage skinning, cage keyframes, affine instances, primary ray generation/miss/hit
stages, and separately typed shadow miss/any-hit stages. Shared GLSL includes
are shader build dependencies. The
sample dispatches current/previous LBS or DQS cage updates, builds static
per-tet BLASes, updates one affine TLAS,
and presents primary rays with interpolated fragment colors, inverse-transpose
affine normals, device-local external or embedded PNG/JPEG color/normal images,
immutable glTF samplers, material alpha/sidedness policy and directional shadows. Texture decoding uses
Windows WIC, so the target also links `ole32` and `windowscodecs`. It is
intentionally affine-only:
no reconstruction-error slider, direct-fragment skinning, or dynamic mini-BLAS
target is compiled.

With `TETCAGE_BUILD_VULKAN_SAMPLE=ON`, CMake calls `find_package(Vulkan QUIET)`.
If the SDK is unavailable, configuration continues and only the Vulkan sample
targets are skipped. Install the Vulkan SDK, ensure CMake can locate it (normally through
`VULKAN_SDK`) and that the SDK supplies `glslc`, reconfigure, and build the
target explicitly:

```bat
cmake --build --preset vs2022-d3d12-dxr-release --target SkinnedTetCageVulkanRTSample
cmake --build --preset vs2022-d3d12-dxr-release --target TetCageVulkanRTSample
```

When `scene.glb` and `frame0.obj` through `frame4.obj` are present, generated
Visual Studio projects receive evaluation arguments. Builder outputs go below
`generated/keyframe/` and `generated/skinned/`; the viewers consume those
files. The compact source package still builds without the optional
assets.

Convenience targets are available when their inputs exist:

```bash
cmake --build out/build/ninja-release --target run_TetCageBuilder_evaluation
cmake --build out/build/ninja-release --target run_SkinnedTetCageBuilder_evaluation
```

OBJ and glTF/GLB are sample adapters only. The API consumes engine-neutral
arrays.

## Shared sample utilities

The private `TetCageSampleUtilities` target compiles common portable C++ code
for the skinned builder and viewer adapters. `TetCageDxrUtilities` compiles the
common Windows DXR camera and resource helpers when DXR samples are enabled.
Sample targets link their required utility target; CMake
compiles each shared implementation once per build configuration.

These targets are sample implementation details and are excluded from the
installed/exported `TetCage::` header API targets. Disabling samples
keeps an API-only consumer independent of the utilities. In the hand-authored
Visual Studio solution, each consumer lists the needed utility sources under
**Shared Utilities**, with precompiled headers disabled for those sources.
When copying a sample out of the source archive, keep the sibling
[utilities directory](utilities/README.md) and its relative include layout.

## DXC runtime deployment

When DXR samples are enabled, CMake links `dxcompiler` and copies
`dxcompiler.dll` and `dxil.dll` beside each executable. It searches the selected
Windows SDK and `TETCAGE_DXC_RUNTIME_DIR`. An integration that deploys DXC
separately can configure:

```bat
-DTETCAGE_COPY_DXC_RUNTIME=OFF
```

The DXR targets also copy their HLSL below the executable directory. Shared
includes are authored in `shaders/shared/` and deployed to the same relative
folder below `bin/<config>/`. One shared copy task is reused across targets to
avoid concurrent writes during parallel builds. Keep this tree with the sample
shader directories; see [shared HLSL deployment](shaders/shared/README.md).
Runtime file dependencies refresh HLSL, DXC DLLs, and Vulkan SPIR-V files on every
requested sample build, including shader-only builds and deleted output files.
For the static DXR viewer, launch from the executable directory or the source
root so its relative shader paths resolve.

## MSVC header and object-file limits

The shared MSVC settings enable `/bigobj` for every sample target; all seven
standalone Visual Studio projects have the same option in their common settings.
This supports header-heavy translation units while retaining function-level
linking. GPU consumers select their workflow feature macro together with
`D3D12_GPU_SUPPORT`.

After replacing header/source/project files, rebuild the selected configuration
so a stale precompiled header cannot mask the update.
