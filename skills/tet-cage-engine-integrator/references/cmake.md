<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.
<!-- SPDX-License-Identifier: Zlib -->

# CMake integration

Use this reference when adding TetCageAPI to a CMake project, modifying the bundled CMake files, installing the API, or generating Visual Studio/Ninja build environments.

## Preferred targets

Link one workflow target to every translation unit that includes `TetCageAPI.h`:

```cmake
TetCage::Static
TetCage::Skinned
TetCage::StaticOmm
TetCage::SkinnedOmm
TetCage::All
TetCage::AllOmm
```

On Windows, add `TetCage::BuilderD3D12` to a workflow target when builder-side compute acceleration is required. The D3D12 target supplies `D3D12_GPU_SUPPORT`, `d3d12`, `dxgi`, and `d3dcompiler`.

Prefer a workflow target. When `TetCage::Header` is linked alone, the header's normal implicit static/keyframe default applies; it is mainly exported as the shared dependency of the workflow targets.

## Source-tree consumption

```cmake
add_subdirectory(path/to/TetCageAPI TetCageAPI-build)

target_link_libraries(MyCooker PRIVATE TetCage::Skinned)
```

The bundled project defaults sample applications and install rules off when consumed as a subdirectory. Enable them only when the parent project explicitly wants them. The developer archive contains no automated-test infrastructure or CTest presets.

## Installed-package consumption

```cmake
find_package(TetCageAPI CONFIG REQUIRED)

target_link_libraries(MyCooker PRIVATE TetCage::Static)
```

Set `CMAKE_PREFIX_PATH` or `TetCageAPI_DIR` to the installed package location. The package imports `Threads::Threads` automatically.

## Toolchain and presets

Use C++17 and the matching toolchain/preset. The supplied hand-authored solution
uses v145 and requires Visual Studio 2026 C++ tools. CMake supports VS2022 with
`vs2022-d3d12-dxr` (CMake 3.21+) and VS2026 with `vs2026-d3d12-dxr`
(CMake 4.2+); require the desktop C++ workload and Windows SDK. Ninja presets
require Ninja on PATH. Run presets from the project root. CMake executables
are emitted under `out/build/<preset>/bin/<configuration>/`, including
`bin/Release/` for `ninja-release`.

In the supplied native solution, `Debug`/`Release` builders are CPU-only and
`DebugD3D12`/`ReleaseD3D12` define `D3D12_GPU_SUPPORT`. Native outputs use
`bin/x64/<configuration>/`. CMake enables builder GPU support separately with
`TETCAGE_ENABLE_BUILDER_D3D12=ON`; the D3D12/DXR presets enable it, so their
CMake `Release` build includes GPU support. Check the selected executable,
not just whether renderer projects support D3D12. GPU acceleration is highly
experimental; do not imply a measured speedup or error improvement.

## Bundled build options

```text
TETCAGE_BUILD_STATIC_BUILDER
TETCAGE_BUILD_SKINNED_BUILDER
TETCAGE_BUILD_DXR_SAMPLES
TETCAGE_BUILD_VULKAN_SAMPLE
TETCAGE_ENABLE_BUILDER_D3D12
TETCAGE_ENABLE_PCH
TETCAGE_WARNINGS_AS_ERRORS
  TETCAGE_CONFIGURE_EVALUATION_DEBUGGER
  TETCAGE_CONFIGURE_DEMO_DEBUGGER
TETCAGE_COPY_DXC_RUNTIME
TETCAGE_DXC_RUNTIME_DIR
TETCAGE_INSTALL
```

Keep DXR, Vulkan-sample, and builder-D3D12 options Windows-only. CPU builder targets must remain free of platform rendering dependencies when those options are disabled. The Vulkan option must probe the SDK quietly and skip only `TetCageVulkanRTSample` and `SkinnedTetCageVulkanRTSample` when it is missing.

The shared debugger defaults take precedence when both debugger options are enabled. Developer packages always carry the seven approved root inputs. Builder defaults use all five OBJ frames as one keyframe sequence on a 7 x 7 x 7 grid or build the scene GLB uniformly at 7 x 7 x 7; generated cages/fragments go under generated/keyframe or generated/skinned. Run the matching builder before launching a viewer. Both keyframe viewer defaults use all five generated cage frames and matching rest fragments; skinned and hybrid viewer defaults use the generated scene cage/fragment pair with scene.glb. Small prebuilt procedural cages remain alternate inputs.

## DXR targets

The DXR samples compile HLSL through DXC at runtime. Their CMake targets must:

- link `dxcompiler` and the D3D12/DXGI libraries;
- copy `dxcompiler.dll` and `dxil.dll`, unless deployment is explicitly disabled;
- copy the HLSL files beneath the executable directory using the paths expected by the source;
- refresh runtime files on shader-only builds and restore deleted copies without requiring an executable relink;
- retain Visual Studio debugger working directories and bundled-asset arguments when evaluation setup is requested.

Do not replace the builder API's `D3DCompile`/Shader Model 5.1 path with DXC merely because the DXR viewers use DXC.

## Vulkan sample targets

`TetCageVulkanRTSample` and `SkinnedTetCageVulkanRTSample` are separate
Windows executables. They link
`Vulkan::Vulkan`, `comctl32`, `ole32`, and `windowscodecs`, defines
`VK_USE_PLATFORM_WIN32_KHR`, and
compiles the existing platform-neutral
`SkinnedTetCageDXRSample/src/GltfSkinning.cpp` and `SceneLoader.cpp` directly
rather than copying them. The current target owns a Win32 window and a Vulkan
device/swapchain/present loop, device-local cage/fragment buffers, immutable
reference-local per-tet BLASes, GPU-authored affine instances, one updateable
TLAS, a primary-ray pipeline/SBT, and an extent-dependent storage image. CMake
and Visual Studio invoke the SDK's `glslc` for the cage and instance compute
shaders plus ray-generation, primary/shadow miss and any-hit, and closest-hit shaders, then deploy every
SPIR-V module under the executable's `shaders` directory. Keep intermediate
shader outputs separate for each build configuration, and include generated
modules in the runtime-file dependency graph. Clear empty or invalid cached
compiler paths before probing for `glslc` on `PATH`. CMake must not add
the target when Vulkan discovery fails, and a missing SDK must not block any
builder or DXR target. When Vulkan is found but `glslc` is absent, fail the
requested Vulkan target clearly instead of producing an executable with a
missing runtime shader.

Both targets are deliberately affine-only. The keyframe executable adds its
own CLI/loader and uses the shared backend's device-local frame array plus
`TetCageKeyframes.comp`; the skinned executable uses LBS/DQS compute. Do not add reconstruction-error
selection, direct-fragment compute, dynamic-BLAS shaders/resources, or a
representation slider to its build graph.

The hit group reads the deformation owner's device-local fragment positions,
global indices, per-tet ranges, normal/base-color records, per-triangle
material indices, clipped `TEXCOORD_0`, and a material table with bounded
base-color and normal texture slots. A 64-entry combined image/sampler array reserves slot
zero for a white fallback and exposes at most 63 authored color/normal views. Any-hit
samples alpha for glTF MASK and single-sided rejection; closest-hit performs
inverse-transpose affine normal transformation and samples sRGB base color.
The ray owner generates complete mip chains, and both hit shaders use the same
explicit primary-ray-footprint LOD (with LOD zero for invalid or sub-texel
footprints). WIC decodes external, buffer-view and base64 PNG/JPEG images at startup; the image, sampler,
staging, and mip-generation code remains part of the existing ray owner, so
there is no extra source file to add to either build graph.

The hand-authored Visual Studio projects have `ActiveCfg` and `Build.0`
mappings for `Debug`, `Release`, `DebugD3D12`, and `ReleaseD3D12`, all on x64.
Both Vulkan samples therefore participate in **Build Solution**. Require a
Vulkan SDK with headers, loader library, and `glslc` before building the whole
solution; use the CMake SDK probe when a conditional build is required.

Preserve normal-map and hard-shadow shader dependencies. The shared ray backend
uses a separate shadow miss/any-hit group and supports `--shadows on|off`.
Keep depth-two recursion when shadows are enabled; depth-one hardware requires
shadows off. See the current shared Vulkan shader guide for deployed module names.
