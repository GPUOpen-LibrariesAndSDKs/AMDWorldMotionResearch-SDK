# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# The platform layer is local to this Vulkan sample. The proven CPU asset
# loader remains single-sourced with the skinned DXR sample.

set(_vulkan_sample_local_sources
    src/VulkanSampleConfig.cpp
    src/VulkanSampleApplication.cpp
    src/VulkanPlatform.cpp
    src/VulkanTetDeformation.cpp
    src/VulkanTetRayTracing.cpp
    src/VulkanSdkProbe.cpp
    src/main.cpp)

set(_vulkan_sample_local_headers
    src/VulkanSampleGui.h
    src/VulkanSampleDiagnostics.h
    src/VulkanSampleCamera.h
    src/VulkanSampleCameraInput.h
    src/VulkanSampleConfig.h
    src/VulkanSampleApplication.h
    src/VulkanPlatform.h
    src/VulkanShadowContract.h
    src/VulkanNormalMapContract.h
    src/VulkanTetDeformation.h
    src/VulkanTetRayTracing.h
    src/VulkanSdkProbe.h)

set(_vulkan_shader_sources
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageSkin.comp"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageKeyframes.comp"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageInstances.comp"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageRaygen.rgen"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageMiss.rmiss"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageClosestHit.rchit"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageAnyHit.rahit"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageShadowMiss.rmiss"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageShadowAnyHit.rahit")
set(_vulkan_shader_includes
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageAnyHit.glsl"
    "${CMAKE_CURRENT_SOURCE_DIR}/shaders/TetCageShadow.glsl")
set(_vulkan_glslc "${Vulkan_GLSLC_EXECUTABLE}")
if(NOT _vulkan_glslc OR NOT EXISTS "${_vulkan_glslc}")
    unset(_vulkan_glslc)
    unset(_vulkan_glslc CACHE)
    find_program(_vulkan_glslc NAMES glslc
        HINTS "$ENV{VULKAN_SDK}/Bin" "$ENV{VULKAN_SDK}/Bin32")
endif()
if(NOT _vulkan_glslc)
    message(FATAL_ERROR
        "SkinnedTetCageVulkanRTSample requires glslc from the Vulkan SDK.")
endif()

set(_vulkan_shader_binaries)
foreach(_vulkan_shader IN LISTS _vulkan_shader_sources)
    get_filename_component(_vulkan_shader_name "${_vulkan_shader}" NAME)
    set(_vulkan_shader_binary
        "${CMAKE_CURRENT_BINARY_DIR}/shaders/$<CONFIG>/${_vulkan_shader_name}.spv")
    add_custom_command(
        OUTPUT "${_vulkan_shader_binary}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory
            "${CMAKE_CURRENT_BINARY_DIR}/shaders/$<CONFIG>"
        COMMAND "${_vulkan_glslc}" --target-env=vulkan1.2 -O
            "${_vulkan_shader}" -o "${_vulkan_shader_binary}"
        DEPENDS "${_vulkan_shader}" ${_vulkan_shader_includes}
        COMMENT "Compiling Vulkan shader ${_vulkan_shader_name}"
        VERBATIM)
    list(APPEND _vulkan_shader_binaries "${_vulkan_shader_binary}")
endforeach()
add_custom_target(SkinnedTetCageVulkanRTSampleShaders
    DEPENDS ${_vulkan_shader_binaries})

set(_vulkan_sample_shared_sources
    ../SkinnedTetCageDXRSample/src/GltfSkinning.cpp
    ../SkinnedTetCageDXRSample/src/SceneLoader.cpp)

set(_vulkan_sample_shared_headers
    ../SkinnedTetCageDXRSample/src/GltfSkinning.h
    ../SkinnedTetCageDXRSample/src/MathUtil.h
    ../SkinnedTetCageDXRSample/src/SceneLoader.h
    ../SkinnedTetCageDXRSample/src/StartupProgress.h
    ../SkinnedTetCageDXRSample/src/TetCageDqsObservedMetadata.h
    ../SkinnedTetCageDXRSample/src/TetCageRuntimeDqs.h
    ../SkinnedTetCageDXRSample/src/TetCageUpdateRuntimeContract.h
    ../SkinnedTetCageDXRSample/src/Win32Util.h)

add_executable(SkinnedTetCageVulkanRTSample WIN32
    ${_vulkan_sample_local_sources}
    ${_vulkan_sample_local_headers}
    ${_vulkan_sample_shared_sources}
    ${_vulkan_sample_shared_headers}
    ${_vulkan_shader_sources}
    ${_vulkan_shader_includes}
    shaders/README.md
    README.md
    SkinnedTetCageVulkanRTSample_User_Guide.pdf)

add_dependencies(SkinnedTetCageVulkanRTSample
    SkinnedTetCageVulkanRTSampleShaders)
foreach(_shader_binary IN LISTS _vulkan_shader_binaries)
    tetcage_copy_runtime_file(SkinnedTetCageVulkanRTSample
        "${_shader_binary}" "shaders" GENERATED SkinnedTetCageVulkanRTSampleShaders)
endforeach()

target_include_directories(SkinnedTetCageVulkanRTSample PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${PROJECT_SOURCE_DIR}/SkinnedTetCageDXRSample/src")
target_compile_definitions(SkinnedTetCageVulkanRTSample PRIVATE
    WIN32 _WINDOWS UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN
    VK_USE_PLATFORM_WIN32_KHR)
target_link_libraries(SkinnedTetCageVulkanRTSample PRIVATE
    Vulkan::Vulkan
    comctl32
    shell32
    ole32
    windowscodecs)
tetcage_apply_common_cpp_settings(SkinnedTetCageVulkanRTSample)
set_target_properties(SkinnedTetCageVulkanRTSample PROPERTIES
    FOLDER "Samples/Vulkan")

source_group("Source Files" FILES ${_vulkan_sample_local_sources})
source_group("Header Files" FILES ${_vulkan_sample_local_headers})
source_group("Shared Asset Loader\\Source Files" FILES
    ${_vulkan_sample_shared_sources})
source_group("Shared Asset Loader\\Header Files" FILES
    ${_vulkan_sample_shared_headers})
source_group("Shaders" FILES
    ${_vulkan_shader_sources}
    ${_vulkan_shader_includes}
    shaders/README.md)
source_group("Documentation" FILES README.md SkinnedTetCageVulkanRTSample_User_Guide.pdf)

# Common algorithms are compiled once in the private sample utility targets.
target_link_libraries(SkinnedTetCageVulkanRTSample PRIVATE TetCageSampleUtilities)
