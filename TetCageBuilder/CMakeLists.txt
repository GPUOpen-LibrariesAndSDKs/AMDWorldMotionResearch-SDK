# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Builds the static/matching-keyframe offline sample against TetCage::Static.
# Optional builder-side D3D12 acceleration is attached separately so ordinary
# CPU builds remain portable and keep all topology, clipping, and file I/O free
# of Windows dependencies.

set(_tetcage_builder_sources
    src/AdaptiveRefine.cpp
    src/CageOptimize.cpp
    src/CliOptions.cpp
    src/ClippedTetExport.cpp
    src/ConsoleReport.cpp
    src/IndexSelection.cpp
    src/KeyframeDeform.cpp
    src/MeshUtils.cpp
    src/ObjIo.cpp
    src/ReconstructionStats.cpp
    src/TriangleExclusionIo.cpp
    src/main.cpp)

set(_tetcage_builder_headers
    src/AdaptiveRefine.h
    src/CageOptimize.h
    src/CliOptions.h
    src/ClippedTetExport.h
    src/ConsoleReport.h
    src/IndexSelection.h
    src/KeyframeDeform.h
    src/MeshUtils.h
    src/ObjIo.h
    src/ParallelForItems.h
    src/ReconstructionStats.h
    src/TriangleExclusionIo.h
    src/pch.h)

add_executable(TetCageBuilder
    "${PROJECT_SOURCE_DIR}/include/TetCageAPI.h"
    ${_tetcage_builder_sources}
    ${_tetcage_builder_headers}
    README.md
    TetCageBuilder_User_Guide.pdf)

target_sources(TetCageBuilder PRIVATE "${PROJECT_SOURCE_DIR}/utilities/OutputDirectories.h")
source_group("Shared Utilities" FILES "${PROJECT_SOURCE_DIR}/utilities/OutputDirectories.h")
target_link_libraries(TetCageBuilder PRIVATE TetCage::Static)
target_include_directories(TetCageBuilder PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/src")
tetcage_apply_common_cpp_settings(TetCageBuilder)
tetcage_enable_precompiled_header(TetCageBuilder "${CMAKE_CURRENT_SOURCE_DIR}/src/pch.h")
set_target_properties(TetCageBuilder PROPERTIES FOLDER "Samples/Builders")

if(WIN32)
    target_compile_definitions(TetCageBuilder PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CONSOLE)
endif()
if(TETCAGE_ENABLE_BUILDER_D3D12)
    target_link_libraries(TetCageBuilder PRIVATE TetCage::BuilderD3D12)
endif()

source_group("Shared API" FILES "${PROJECT_SOURCE_DIR}/include/TetCageAPI.h")
source_group(TREE "${CMAKE_CURRENT_SOURCE_DIR}" FILES
    ${_tetcage_builder_sources}
    ${_tetcage_builder_headers}
    README.md
    TetCageBuilder_User_Guide.pdf)

set(_tetcage_builder_evaluation_args
    "--out \"${PROJECT_SOURCE_DIR}/generated/keyframe\" --cells 7 7 7 --write-combined-clipped-tet-obj --write-per-tet-reconstruction-errors --reconstruction-distance-stats \"${PROJECT_SOURCE_DIR}/generated/keyframe/reconstruction_distance_stats.csv\" \"${PROJECT_SOURCE_DIR}/frame0.obj\" \"${PROJECT_SOURCE_DIR}/frame1.obj\" \"${PROJECT_SOURCE_DIR}/frame2.obj\" \"${PROJECT_SOURCE_DIR}/frame3.obj\" \"${PROJECT_SOURCE_DIR}/frame4.obj\"")
tetcage_set_visual_studio_debugger(TetCageBuilder "${_tetcage_builder_evaluation_args}")

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR AND
   TETCAGE_HAVE_BUNDLED_EVALUATION_ASSETS)
    add_custom_target(run_TetCageBuilder_evaluation
        COMMAND ${CMAKE_COMMAND} -E make_directory "${PROJECT_SOURCE_DIR}/generated/keyframe"
        COMMAND $<TARGET_FILE:TetCageBuilder>
            --out "${PROJECT_SOURCE_DIR}/generated/keyframe"
            --cells 7 7 7
            --write-combined-clipped-tet-obj
            --write-per-tet-reconstruction-errors
            --reconstruction-distance-stats "${PROJECT_SOURCE_DIR}/generated/keyframe/reconstruction_distance_stats.csv"
            "${PROJECT_SOURCE_DIR}/frame0.obj"
            "${PROJECT_SOURCE_DIR}/frame1.obj"
            "${PROJECT_SOURCE_DIR}/frame2.obj"
            "${PROJECT_SOURCE_DIR}/frame3.obj"
            "${PROJECT_SOURCE_DIR}/frame4.obj"
        DEPENDS TetCageBuilder
        WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
        USES_TERMINAL
        VERBATIM)
    set_target_properties(run_TetCageBuilder_evaluation PROPERTIES FOLDER "Evaluation Runs")
endif()
