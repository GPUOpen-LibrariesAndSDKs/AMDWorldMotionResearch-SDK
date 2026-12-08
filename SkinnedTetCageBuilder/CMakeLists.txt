# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Builds the skinned offline sample against TetCage::Skinned. The optional
# TetCage::BuilderD3D12 dependency enables only builder-side optimization and
# diagnostics; file import, topology mutation, clipping, and export stay CPU
# code in every configuration.

set(_skinned_builder_sources
    src/CommandLine.cpp
    src/GpuAssistD3D12.cpp
    src/ModelIO.cpp
    src/main.cpp)

set(_skinned_builder_headers
    src/AutomaticSearchScoring.h
    src/CommandLine.h
    src/GpuAssistD3D12.h
    src/ModelIO.h
    src/pch.h)

add_executable(SkinnedTetCageBuilder
    "${PROJECT_SOURCE_DIR}/include/TetCageAPI.h"
    ${_skinned_builder_sources}
    ${_skinned_builder_headers}
    README.md
    SkinnedTetCageBuilder_User_Guide.pdf)

target_sources(SkinnedTetCageBuilder PRIVATE "${PROJECT_SOURCE_DIR}/utilities/OutputDirectories.h")
source_group("Shared Utilities" FILES "${PROJECT_SOURCE_DIR}/utilities/OutputDirectories.h")
target_link_libraries(SkinnedTetCageBuilder PRIVATE TetCage::Skinned)
target_include_directories(SkinnedTetCageBuilder PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
tetcage_apply_common_cpp_settings(SkinnedTetCageBuilder)
tetcage_enable_precompiled_header(SkinnedTetCageBuilder "${CMAKE_CURRENT_SOURCE_DIR}/src/pch.h")
set_target_properties(SkinnedTetCageBuilder PROPERTIES FOLDER "Samples/Builders")

if(WIN32)
    target_compile_definitions(SkinnedTetCageBuilder PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CONSOLE)
endif()
if(TETCAGE_ENABLE_BUILDER_D3D12)
    target_link_libraries(SkinnedTetCageBuilder PRIVATE TetCage::BuilderD3D12)
endif()

source_group("Shared API" FILES "${PROJECT_SOURCE_DIR}/include/TetCageAPI.h")
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES
    ${_skinned_builder_sources}
    ${_skinned_builder_headers}
    README.md
    SkinnedTetCageBuilder_User_Guide.pdf)

set(_skinned_builder_evaluation_args
    "\"${PROJECT_SOURCE_DIR}/scene.glb\" \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_tet_cage.obj\" --uniform-cage --cells 7 7 7 --write-clipped-tet-surfaces \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_fragments.obj\" --write-tet-reconstruction-errors --report-reconstruction-error --write-reconstruction-error \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_reconstruction_error.txt\" --write-reconstruction-error-colors \"${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_reconstruction_error.obj\"")
tetcage_set_visual_studio_debugger(SkinnedTetCageBuilder "${_skinned_builder_evaluation_args}")

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR AND
   TETCAGE_HAVE_BUNDLED_EVALUATION_ASSETS)
    add_custom_target(run_SkinnedTetCageBuilder_evaluation
        COMMAND ${CMAKE_COMMAND} -E make_directory "${PROJECT_SOURCE_DIR}/generated/skinned"
        COMMAND $<TARGET_FILE:SkinnedTetCageBuilder>
            "${PROJECT_SOURCE_DIR}/scene.glb"
            "${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_tet_cage.obj"
            --uniform-cage
            --cells 7 7 7
            --write-clipped-tet-surfaces "${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_fragments.obj"
            --write-tet-reconstruction-errors
            --report-reconstruction-error
            --write-reconstruction-error "${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_reconstruction_error.txt"
            --write-reconstruction-error-colors "${PROJECT_SOURCE_DIR}/generated/skinned/scene_uniform_7_reconstruction_error.obj"
        DEPENDS SkinnedTetCageBuilder
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
        USES_TERMINAL
        VERBATIM)
    set_target_properties(run_SkinnedTetCageBuilder_evaluation PROPERTIES FOLDER "Evaluation Runs")
endif()

# Common algorithms are compiled once in the private sample utility targets.
target_link_libraries(SkinnedTetCageBuilder PRIVATE TetCageSampleUtilities)
