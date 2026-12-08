# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Builds the Windows hybrid raster-plus-DXR tet-cage sample. Runtime HLSL, DXC
# binaries, and evaluation assets are deployed beside the executable so it can
# compare tet-affine rasterization with full-mesh skinning and BLAS updates.

set(_hybrid_raster_rt_tet_cage_sample_sources
    src/DxrRenderer.cpp
    src/GltfSkinning.cpp
    src/SampleApplication.cpp
    src/SampleConfig.cpp
    src/SceneLoader.cpp
    src/main.cpp)

set(_hybrid_raster_rt_tet_cage_sample_headers
    src/DxrRenderer.h
    src/GltfSkinning.h
    src/MathUtil.h
    src/PerInstanceWorkerPool.h
    src/SampleApplication.h
    src/SampleConfig.h
    src/SceneLoader.h
    src/Win32Util.h)

set(_hybrid_raster_rt_tet_cage_sample_shaders
    shaders/FullMesh.hlsl
    shaders/GpuTimingHud.hlsl
    shaders/TetCageUpdate.hlsl
    shaders/TetRaster.hlsl
    shaders/ShadowRaytracing.hlsl)

set(_tetcage_shared_hlsl
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageBoneMatrix.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageBonePoint.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageColor.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageDerivativeFrame.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageRasterMath.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageUpdateMath.hlsli"
)

add_executable(HybridRasterDXRTetCageSample WIN32
    ${_tetcage_shared_hlsl}
    ${_hybrid_raster_rt_tet_cage_sample_sources}
    ${_hybrid_raster_rt_tet_cage_sample_headers}
    ${_hybrid_raster_rt_tet_cage_sample_shaders}
    README.md
    HybridRasterDXRTetCageSample_User_Guide.pdf)

target_include_directories(HybridRasterDXRTetCageSample PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_definitions(HybridRasterDXRTetCageSample PRIVATE
    WIN32 _WINDOWS UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(HybridRasterDXRTetCageSample PRIVATE
    d3d12 dxgi dxguid dxcompiler shell32 comctl32 windowscodecs ole32)
tetcage_apply_common_cpp_settings(HybridRasterDXRTetCageSample)
set_target_properties(HybridRasterDXRTetCageSample PROPERTIES FOLDER "Samples/DXR")

set_source_files_properties(${_hybrid_raster_rt_tet_cage_sample_shaders}
    PROPERTIES HEADER_FILE_ONLY TRUE)
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES
    ${_hybrid_raster_rt_tet_cage_sample_sources}
    ${_hybrid_raster_rt_tet_cage_sample_headers}
    ${_hybrid_raster_rt_tet_cage_sample_shaders}
    README.md
    HybridRasterDXRTetCageSample_User_Guide.pdf)

source_group("Documentation" FILES README.md HybridRasterDXRTetCageSample_User_Guide.pdf)

foreach(_shader IN LISTS _hybrid_raster_rt_tet_cage_sample_shaders)
    tetcage_copy_runtime_file(HybridRasterDXRTetCageSample
        "${CMAKE_CURRENT_SOURCE_DIR}/${_shader}"
        "HybridRasterDXRTetCageSample/shaders")
endforeach()
tetcage_copy_dxc_runtime(HybridRasterDXRTetCageSample)

set(_hybrid_raster_rt_tet_cage_sample_evaluation_args
    "--cage \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_tet_cage.obj\" --fragments \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_fragments.obj\" --gltf \"${PROJECT_SOURCE_DIR}/scene.glb\" --animation-index 0 --instances 16 --instance-grid 4,4")
tetcage_set_visual_studio_debugger(
    HybridRasterDXRTetCageSample
    "${_hybrid_raster_rt_tet_cage_sample_evaluation_args}")

# Shared source files are authored once and deployed to the same relative tree.
set_source_files_properties(${_tetcage_shared_hlsl} PROPERTIES HEADER_FILE_ONLY TRUE)
source_group("Shaders/Shared" FILES ${_tetcage_shared_hlsl})
foreach(_shared_shader IN LISTS _tetcage_shared_hlsl)
    tetcage_copy_runtime_file(HybridRasterDXRTetCageSample "${_shared_shader}" "shaders/shared" SHARED)
endforeach()

# Common algorithms are compiled once in the private sample utility targets.
target_link_libraries(HybridRasterDXRTetCageSample PRIVATE TetCageSampleUtilities TetCageDxrUtilities)
