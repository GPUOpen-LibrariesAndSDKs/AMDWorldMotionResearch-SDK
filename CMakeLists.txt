# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Top-level build definition for the header-only API, its workflow-specific
# interface targets, the two offline builders, three Windows DXR samples, and
# the separate Windows Vulkan platform samples. Platform rendering features are
# deliberately gated so portable CPU consumers keep a dependency-free path.

cmake_minimum_required(VERSION 3.21)

project(TetCageAPI VERSION 2026.10.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(Threads REQUIRED)

set_property(GLOBAL PROPERTY USE_FOLDERS ON)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")
include(TetCageBuildHelpers)

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    set(_tetcage_top_level_default ON)
else()
    set(_tetcage_top_level_default OFF)
endif()

set(_tetcage_evaluation_asset_files
    character.glb
    scene.glb
    frame0.obj
    frame1.obj
    frame2.obj
    frame3.obj
    frame4.obj)
set(TETCAGE_HAVE_BUNDLED_EVALUATION_ASSETS ON)
foreach(_asset IN LISTS _tetcage_evaluation_asset_files)
    if(NOT EXISTS "${PROJECT_SOURCE_DIR}/${_asset}")
        set(TETCAGE_HAVE_BUNDLED_EVALUATION_ASSETS OFF)
    endif()
endforeach()

option(TETCAGE_BUILD_STATIC_BUILDER
    "Build the static/matching-topology keyframe sample application"
    ${_tetcage_top_level_default})
option(TETCAGE_BUILD_SKINNED_BUILDER
    "Build the skinned sample application"
    ${_tetcage_top_level_default})

if(WIN32 AND _tetcage_top_level_default)
    set(_tetcage_dxr_default ON)
    set(_tetcage_vulkan_default ON)
else()
    set(_tetcage_dxr_default OFF)
    set(_tetcage_vulkan_default OFF)
endif()
option(TETCAGE_BUILD_DXR_SAMPLES
    "Build the three Windows DirectX Raytracing sample applications"
    ${_tetcage_dxr_default})
option(TETCAGE_BUILD_VULKAN_SAMPLE
    "Build the Windows Vulkan ray-tracing samples when the Vulkan SDK is available"
    ${_tetcage_vulkan_default})
option(TETCAGE_ENABLE_BUILDER_D3D12
    "Enable D3D12 acceleration in both builder sample applications"
    OFF)
option(TETCAGE_ENABLE_PCH
    "Use CMake precompiled headers for the builder sample applications"
    ON)
option(TETCAGE_WARNINGS_AS_ERRORS
    "Treat compiler warnings as errors for sample targets"
    OFF)
option(TETCAGE_CONFIGURE_EVALUATION_DEBUGGER
    "Populate Visual Studio debugger arguments for the bundled evaluation assets"
    ${TETCAGE_HAVE_BUNDLED_EVALUATION_ASSETS})
option(TETCAGE_CONFIGURE_DEMO_DEBUGGER
    "Populate Visual Studio debugger arguments for bundled builder inputs and viewer demos"
    ${_tetcage_top_level_default})
option(TETCAGE_COPY_DXC_RUNTIME
    "Copy dxcompiler.dll and dxil.dll beside CMake-built DXR executables"
    ON)
set(TETCAGE_DXC_RUNTIME_DIR "" CACHE PATH
    "Directory containing dxcompiler.dll and dxil.dll for the DXR samples")
option(TETCAGE_INSTALL
    "Install and export the header-only CMake package"
    ${_tetcage_top_level_default})

if(TETCAGE_CONFIGURE_EVALUATION_DEBUGGER AND
   NOT TETCAGE_HAVE_BUNDLED_EVALUATION_ASSETS)
    message(WARNING
        "Evaluation debugger arguments were requested, but scene.glb and/or "
        "frame0.obj through frame4.obj are absent. The source-only package "
        "builds normally; supply the optional evaluation-asset bundle before running them.")
endif()

if(TETCAGE_BUILD_DXR_SAMPLES AND NOT WIN32)
    message(FATAL_ERROR "TETCAGE_BUILD_DXR_SAMPLES requires Windows and DirectX 12.")
endif()
if(TETCAGE_BUILD_VULKAN_SAMPLE AND NOT WIN32)
    message(FATAL_ERROR "TETCAGE_BUILD_VULKAN_SAMPLE currently requires Windows.")
endif()
if(TETCAGE_ENABLE_BUILDER_D3D12 AND NOT WIN32)
    message(FATAL_ERROR "TETCAGE_ENABLE_BUILDER_D3D12 requires Windows and DirectX 12.")
endif()

# Base header target. Workflow targets below add the public feature-selection
# definitions so every translation unit sees a consistent API surface.
add_library(TetCageHeader INTERFACE)
add_library(TetCage::Header ALIAS TetCageHeader)
set_target_properties(TetCageHeader PROPERTIES EXPORT_NAME Header)
target_include_directories(TetCageHeader INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
target_compile_features(TetCageHeader INTERFACE cxx_std_17)
target_link_libraries(TetCageHeader INTERFACE Threads::Threads)

add_library(TetCageStatic INTERFACE)
add_library(TetCage::Static ALIAS TetCageStatic)
set_target_properties(TetCageStatic PROPERTIES EXPORT_NAME Static)
target_link_libraries(TetCageStatic INTERFACE TetCageHeader)
target_compile_definitions(TetCageStatic INTERFACE TETCAGEAPI_ENABLE_STATIC_KEYFRAME=1)

add_library(TetCageSkinned INTERFACE)
add_library(TetCage::Skinned ALIAS TetCageSkinned)
set_target_properties(TetCageSkinned PROPERTIES EXPORT_NAME Skinned)
target_link_libraries(TetCageSkinned INTERFACE TetCageHeader)
target_compile_definitions(TetCageSkinned INTERFACE TETCAGEAPI_ENABLE_SKINNED=1)

add_library(TetCageStaticOmm INTERFACE)
add_library(TetCage::StaticOmm ALIAS TetCageStaticOmm)
set_target_properties(TetCageStaticOmm PROPERTIES EXPORT_NAME StaticOmm)
target_link_libraries(TetCageStaticOmm INTERFACE TetCageStatic)
target_compile_definitions(TetCageStaticOmm INTERFACE TETCAGEAPI_ENABLE_OMM=1)

add_library(TetCageSkinnedOmm INTERFACE)
add_library(TetCage::SkinnedOmm ALIAS TetCageSkinnedOmm)
set_target_properties(TetCageSkinnedOmm PROPERTIES EXPORT_NAME SkinnedOmm)
target_link_libraries(TetCageSkinnedOmm INTERFACE TetCageSkinned)
target_compile_definitions(TetCageSkinnedOmm INTERFACE TETCAGEAPI_ENABLE_OMM=1)

add_library(TetCageAll INTERFACE)
add_library(TetCage::All ALIAS TetCageAll)
set_target_properties(TetCageAll PROPERTIES EXPORT_NAME All)
target_link_libraries(TetCageAll INTERFACE TetCageStatic TetCageSkinned)

add_library(TetCageAllOmm INTERFACE)
add_library(TetCage::AllOmm ALIAS TetCageAllOmm)
set_target_properties(TetCageAllOmm PROPERTIES EXPORT_NAME AllOmm)
target_link_libraries(TetCageAllOmm INTERFACE TetCageAll)
target_compile_definitions(TetCageAllOmm INTERFACE TETCAGEAPI_ENABLE_OMM=1)

set(_tetcage_export_targets
    TetCageHeader
    TetCageStatic
    TetCageSkinned
    TetCageStaticOmm
    TetCageSkinnedOmm
    TetCageAll
    TetCageAllOmm)

if(WIN32)
    add_library(TetCageBuilderD3D12 INTERFACE)
    add_library(TetCage::BuilderD3D12 ALIAS TetCageBuilderD3D12)
    set_target_properties(TetCageBuilderD3D12 PROPERTIES EXPORT_NAME BuilderD3D12)
    target_compile_definitions(TetCageBuilderD3D12 INTERFACE
        D3D12_GPU_SUPPORT=1
        NOMINMAX
        WIN32_LEAN_AND_MEAN)
    target_link_libraries(TetCageBuilderD3D12 INTERFACE d3d12 dxgi d3dcompiler)
    list(APPEND _tetcage_export_targets TetCageBuilderD3D12)
endif()

if(TETCAGE_BUILD_SKINNED_BUILDER OR TETCAGE_BUILD_DXR_SAMPLES OR
   TETCAGE_BUILD_VULKAN_SAMPLE)
    add_subdirectory(utilities)
endif()

if(TETCAGE_BUILD_STATIC_BUILDER)
    add_subdirectory(TetCageBuilder)
endif()
if(TETCAGE_BUILD_SKINNED_BUILDER)
    add_subdirectory(SkinnedTetCageBuilder)
endif()
if(TETCAGE_BUILD_DXR_SAMPLES)
    add_subdirectory(TetCageDxrSample)
    add_subdirectory(SkinnedTetCageDXRSample)
    add_subdirectory(HybridRasterDXRTetCageSample)
endif()
if(TETCAGE_BUILD_VULKAN_SAMPLE)
    find_package(Vulkan QUIET)
    if(Vulkan_FOUND)
        add_subdirectory(TetCageVulkanRTSample)
        add_subdirectory(SkinnedTetCageVulkanRTSample)
    else()
        message(WARNING
            "TETCAGE_BUILD_VULKAN_SAMPLE is ON, but the Vulkan SDK was not found. "
            "Skipping SkinnedTetCageVulkanRTSample and TetCageVulkanRTSample; the remaining targets are unaffected.")
    endif()
endif()

# Make the interface targets available to another project that consumes this
# source tree through add_subdirectory().
export(TARGETS ${_tetcage_export_targets}
    NAMESPACE TetCage::
    FILE "${CMAKE_CURRENT_BINARY_DIR}/TetCageAPITargets.cmake")
configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/TetCageAPIConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/TetCageAPIConfig.cmake"
    INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/TetCageAPI")
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/TetCageAPIConfigVersion.cmake"
    VERSION "${PROJECT_VERSION}"
    COMPATIBILITY SameMajorVersion)

if(TETCAGE_INSTALL)
    install(FILES
        include/TetCageAPI.h
        include/TetCageAPI_Base.h
        include/TetCageAPI_Keyframe.h
        include/TetCageAPI_Skinned.h
        include/TetCageAPI_D3D12.h
        include/TetCageAPI_OMM.h
        DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
    install(TARGETS ${_tetcage_export_targets}
        EXPORT TetCageAPITargets)
    install(EXPORT TetCageAPITargets
        NAMESPACE TetCage::
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/TetCageAPI")
    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/TetCageAPIConfig.cmake"
        "${CMAKE_CURRENT_BINARY_DIR}/TetCageAPIConfigVersion.cmake"
        DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/TetCageAPI")
endif()
