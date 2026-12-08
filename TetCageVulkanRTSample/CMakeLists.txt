# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Separate matching-topology keyframe executable. The Vulkan platform and ray
# backend are shared at source level with the skinned sample so device feature,
# memory, synchronization, and shader-binding-table fixes stay single-sourced.

set(_keyframe_vulkan_local_sources
    src/KeyframeSceneLoader.cpp
    src/VulkanSampleConfig.cpp
    src/VulkanSampleApplication.cpp
    src/VulkanSdkProbe.cpp
    src/main.cpp)
set(_keyframe_vulkan_local_headers
    src/KeyframeSceneLoader.h
    src/VulkanSampleConfig.h
    src/VulkanSampleApplication.h
    src/VulkanSdkProbe.h)

set(_keyframe_vulkan_backend_sources
    ../SkinnedTetCageVulkanRTSample/src/VulkanPlatform.cpp
    ../SkinnedTetCageVulkanRTSample/src/VulkanTetDeformation.cpp
    ../SkinnedTetCageVulkanRTSample/src/VulkanTetRayTracing.cpp
    ../SkinnedTetCageDXRSample/src/GltfSkinning.cpp
    ../SkinnedTetCageDXRSample/src/SceneLoader.cpp)
set(_keyframe_vulkan_backend_headers
    "../SkinnedTetCageVulkanRTSample/src/VulkanSampleGui.h"
    "../SkinnedTetCageVulkanRTSample/src/VulkanSampleDiagnostics.h"
    ../SkinnedTetCageVulkanRTSample/src/VulkanSampleCamera.h
    ../SkinnedTetCageVulkanRTSample/src/VulkanSampleCameraInput.h
    ../SkinnedTetCageVulkanRTSample/src/VulkanPlatform.h
    ../SkinnedTetCageVulkanRTSample/src/VulkanShadowContract.h
    ../SkinnedTetCageVulkanRTSample/src/VulkanNormalMapContract.h
    ../SkinnedTetCageVulkanRTSample/src/VulkanTetDeformation.h
    ../SkinnedTetCageVulkanRTSample/src/VulkanTetRayTracing.h
    ../SkinnedTetCageDXRSample/src/GltfSkinning.h
    ../SkinnedTetCageDXRSample/src/MathUtil.h
    ../SkinnedTetCageDXRSample/src/SceneLoader.h
    ../SkinnedTetCageDXRSample/src/StartupProgress.h
    ../SkinnedTetCageDXRSample/src/TetCageDqsObservedMetadata.h
    ../SkinnedTetCageDXRSample/src/TetCageRuntimeDqs.h
    ../SkinnedTetCageDXRSample/src/TetCageUpdateRuntimeContract.h
    ../SkinnedTetCageDXRSample/src/Win32Util.h)

set(_keyframe_vulkan_shaders
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageSkin.comp"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageKeyframes.comp"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageInstances.comp"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageRaygen.rgen"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageMiss.rmiss"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageClosestHit.rchit"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageAnyHit.rahit"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageShadowMiss.rmiss"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageShadowAnyHit.rahit")
set(_vulkan_shader_includes
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageAnyHit.glsl"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/shaders/TetCageShadow.glsl")

set(_keyframe_vulkan_glslc "${Vulkan_GLSLC_EXECUTABLE}")
if(NOT _keyframe_vulkan_glslc OR NOT EXISTS "${_keyframe_vulkan_glslc}")
    unset(_keyframe_vulkan_glslc)
    unset(_keyframe_vulkan_glslc CACHE)
    find_program(_keyframe_vulkan_glslc NAMES glslc
        HINTS "$ENV{VULKAN_SDK}/Bin" "$ENV{VULKAN_SDK}/Bin32")
endif()
if(NOT _keyframe_vulkan_glslc)
    message(FATAL_ERROR
        "TetCageVulkanRTSample requires glslc from the Vulkan SDK.")
endif()

set(_keyframe_vulkan_shader_binaries)
foreach(_shader IN LISTS _keyframe_vulkan_shaders)
    get_filename_component(_shader_name "${_shader}" NAME)
    set(_shader_binary
        "${CMAKE_CURRENT_BINARY_DIR}/shaders/$<CONFIG>/${_shader_name}.spv")
    add_custom_command(
        OUTPUT "${_shader_binary}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory
            "${CMAKE_CURRENT_BINARY_DIR}/shaders/$<CONFIG>"
        COMMAND "${_keyframe_vulkan_glslc}" --target-env=vulkan1.2 -O
            "${_shader}" -o "${_shader_binary}"
        DEPENDS "${_shader}" ${_vulkan_shader_includes}
        COMMENT "Compiling keyframe Vulkan shader ${_shader_name}"
        VERBATIM)
    list(APPEND _keyframe_vulkan_shader_binaries "${_shader_binary}")
endforeach()
add_custom_target(TetCageVulkanRTSampleShaders
    DEPENDS ${_keyframe_vulkan_shader_binaries})

add_executable(TetCageVulkanRTSample WIN32
    ${_keyframe_vulkan_local_sources}
    ${_keyframe_vulkan_local_headers}
    ${_keyframe_vulkan_backend_sources}
    ${_keyframe_vulkan_backend_headers}
    ${_keyframe_vulkan_shaders}
    ${_vulkan_shader_includes}
    shaders/README.md
    README.md
    TetCageVulkanRTSample_User_Guide.pdf)
add_dependencies(TetCageVulkanRTSample TetCageVulkanRTSampleShaders)
foreach(_shader_binary IN LISTS _keyframe_vulkan_shader_binaries)
    tetcage_copy_runtime_file(TetCageVulkanRTSample
        "${_shader_binary}" "shaders" GENERATED TetCageVulkanRTSampleShaders)
endforeach()

target_include_directories(TetCageVulkanRTSample PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageVulkanRTSample/src"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageDXRSample/src")
target_compile_definitions(TetCageVulkanRTSample PRIVATE
    WIN32 _WINDOWS UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN
    VK_USE_PLATFORM_WIN32_KHR)
target_link_libraries(TetCageVulkanRTSample PRIVATE
    Vulkan::Vulkan
    comctl32
    shell32
    ole32
    windowscodecs)
tetcage_apply_common_cpp_settings(TetCageVulkanRTSample)
set_target_properties(TetCageVulkanRTSample PROPERTIES
    FOLDER "Samples/Vulkan")

source_group("Source Files" FILES ${_keyframe_vulkan_local_sources})
source_group("Header Files" FILES ${_keyframe_vulkan_local_headers})
source_group("Shared Vulkan Backend" FILES
    ${_keyframe_vulkan_backend_sources}
    ${_keyframe_vulkan_backend_headers})
source_group("Shaders" FILES
    ${_keyframe_vulkan_shaders}
    ${_vulkan_shader_includes}
    shaders/README.md)
source_group("Documentation" FILES README.md TetCageVulkanRTSample_User_Guide.pdf)

# Common algorithms are compiled once in the private sample utility targets.
target_link_libraries(TetCageVulkanRTSample PRIVATE TetCageSampleUtilities)
