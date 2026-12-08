# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Builds the Windows DXR 1.0 hybrid skinned viewer. The target packages its HLSL
# and DXC runtime beside the executable, while all cage construction remains an
# offline responsibility of SkinnedTetCageBuilder or an engine asset pipeline.

set(_skinned_dxr_sources
    src/DxrRenderer.cpp
    src/GltfSkinning.cpp
    src/SampleApplication.cpp
    src/SampleConfig.cpp
    src/SceneLoader.cpp
    src/main.cpp)

set(_skinned_dxr_headers
    src/DxrRenderer.h
    src/GltfSkinning.h
    src/MathUtil.h
    src/SampleApplication.h
    src/SampleConfig.h
    src/SceneLoader.h
    src/StartupProgress.h
    src/TetCageDqsObservedMetadata.h
    src/TetCageRuntimeDqs.h
    src/TetCageUpdateRuntimeContract.h
    src/Win32Util.h)

set(_skinned_dxr_shaders
    shaders/Raytracing.hlsl
    shaders/TetCageUpdate.hlsl)

set(_tetcage_shared_hlsl
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageBarycentric.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageBoneMatrix.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageBonePoint.hlsli"
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageUpdateMath.hlsli"
)

add_executable(SkinnedTetCageDXRSample WIN32
    ${_tetcage_shared_hlsl}
    ${_skinned_dxr_sources}
    ${_skinned_dxr_headers}
    ${_skinned_dxr_shaders}
    README.md
    SkinnedTetCageDXRSample_User_Guide.pdf)

target_include_directories(SkinnedTetCageDXRSample PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_definitions(SkinnedTetCageDXRSample PRIVATE
    WIN32 _WINDOWS UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(SkinnedTetCageDXRSample PRIVATE
    d3d12 dxgi dxguid dxcompiler shell32 comctl32 windowscodecs ole32)
tetcage_apply_common_cpp_settings(SkinnedTetCageDXRSample)
set_target_properties(SkinnedTetCageDXRSample PROPERTIES FOLDER "Samples/DXR")

set_source_files_properties(${_skinned_dxr_shaders} PROPERTIES HEADER_FILE_ONLY TRUE)
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES
    ${_skinned_dxr_sources}
    ${_skinned_dxr_headers}
    ${_skinned_dxr_shaders}
    README.md
    SkinnedTetCageDXRSample_User_Guide.pdf)

foreach(_shader IN LISTS _skinned_dxr_shaders)
    tetcage_copy_runtime_file(SkinnedTetCageDXRSample
        "${CMAKE_CURRENT_SOURCE_DIR}/${_shader}"
        "SkinnedTetCageDXRSample/shaders")
endforeach()
tetcage_copy_dxc_runtime(SkinnedTetCageDXRSample)

set(_skinned_dxr_evaluation_args
    "--cage \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_tet_cage.obj\" --fragments \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_fragments.obj\" --gltf \"${PROJECT_SOURCE_DIR}/scene.glb\" --animation-index 0")
tetcage_set_visual_studio_debugger(SkinnedTetCageDXRSample "${_skinned_dxr_evaluation_args}")

# Shared source files are authored once and deployed to the same relative tree.
set_source_files_properties(${_tetcage_shared_hlsl} PROPERTIES HEADER_FILE_ONLY TRUE)
source_group("Shaders/Shared" FILES ${_tetcage_shared_hlsl})
foreach(_shared_shader IN LISTS _tetcage_shared_hlsl)
    tetcage_copy_runtime_file(SkinnedTetCageDXRSample "${_shared_shader}" "shaders/shared" SHARED)
endforeach()

# Common algorithms are compiled once in the private sample utility targets.
target_link_libraries(SkinnedTetCageDXRSample PRIVATE TetCageSampleUtilities TetCageDxrUtilities)
