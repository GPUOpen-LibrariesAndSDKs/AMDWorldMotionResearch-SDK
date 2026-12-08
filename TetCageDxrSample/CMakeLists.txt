# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Builds the Windows DXR 1.0 keyframe-cage viewer and packages its runtime HLSL,
# DXC binaries, and evaluation assets. Cage generation and keyframe binding are
# offline inputs; this target only demonstrates playback and rendering.

set(_tetcage_dxr_sources
    src/App.cpp
    src/CameraController.cpp
    src/CommandLine.cpp
    src/D3D12Context.cpp
    src/D3D12Helpers.cpp
    src/DxrRenderer.cpp
    src/GltfNormalMap.cpp
    src/ObjLoader.cpp
    src/SceneData.cpp
    src/ShaderCompiler.cpp
    src/main.cpp)

set(_tetcage_dxr_headers
    src/App.h
    src/CameraController.h
    src/CommandLine.h
    src/D3D12Context.h
    src/D3D12Helpers.h
    src/DxrRenderer.h
    src/GltfNormalMap.h
    src/MathUtil.h
    src/ObjLoader.h
    src/SceneData.h
    src/ShaderCompiler.h)

set(_tetcage_dxr_shaders
    shaders/BuildInstanceDescs.hlsl
    shaders/Raytracing.hlsl)

set(_tetcage_shared_hlsl
    "${PROJECT_SOURCE_DIR}/shaders/shared/TetCageBarycentric.hlsli"
)

add_executable(TetCageDxrSample WIN32
    ${_tetcage_shared_hlsl}
    ${_tetcage_dxr_sources}
    ${_tetcage_dxr_headers}
    ${_tetcage_dxr_shaders}
    README.md
    TetCageDxrSample_User_Guide.pdf)

target_include_directories(TetCageDxrSample PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
target_compile_definitions(TetCageDxrSample PRIVATE
    UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN)
target_link_libraries(TetCageDxrSample PRIVATE
    d3d12 dxgi dxguid dxcompiler windowscodecs ole32 comctl32)
tetcage_apply_common_cpp_settings(TetCageDxrSample)
set_target_properties(TetCageDxrSample PROPERTIES FOLDER "Samples/DXR")

set_source_files_properties(${_tetcage_dxr_shaders} PROPERTIES HEADER_FILE_ONLY TRUE)
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES
    ${_tetcage_dxr_sources}
    ${_tetcage_dxr_headers}
    ${_tetcage_dxr_shaders}
    README.md
    TetCageDxrSample_User_Guide.pdf)

foreach(_shader IN LISTS _tetcage_dxr_shaders)
    tetcage_copy_runtime_file(TetCageDxrSample
        "${CMAKE_CURRENT_SOURCE_DIR}/${_shader}"
        "TetCageDxrSample/shaders")
endforeach()
tetcage_copy_dxc_runtime(TetCageDxrSample)

set(_tetcage_dxr_evaluation_args
    "--mini-mesh \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame0_clipped_tets_combined.obj\" --rest-cage \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame0_tet_cage.obj\" --cage \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame0_tet_cage.obj\" --cage \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame1_deformed_tet_cage.obj\" --cage \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame2_deformed_tet_cage.obj\" --cage \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame3_deformed_tet_cage.obj\" --cage \"${PROJECT_SOURCE_DIR}/generated/keyframe/frame4_deformed_tet_cage.obj\" --playback-seconds 4 --loop-mode pingpong")
tetcage_set_visual_studio_debugger(TetCageDxrSample "${_tetcage_dxr_evaluation_args}")

# Shared source files are authored once and deployed to the same relative tree.
set_source_files_properties(${_tetcage_shared_hlsl} PROPERTIES HEADER_FILE_ONLY TRUE)
source_group("Shaders/Shared" FILES ${_tetcage_shared_hlsl})
foreach(_shared_shader IN LISTS _tetcage_shared_hlsl)
    tetcage_copy_runtime_file(TetCageDxrSample "${_shared_shader}" "shaders/shared" SHARED)
endforeach()
