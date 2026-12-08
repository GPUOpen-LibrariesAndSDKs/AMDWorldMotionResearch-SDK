# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Shared CMake helpers for compiler warnings, C++17 settings, Visual Studio
# organization, debugger arguments, runtime assets, and DXC deployment. These
# functions centralize build policy only; they do not choose an API workflow or
# enable a Windows feature unless the calling target requests it.

include_guard(GLOBAL)

function(tetcage_apply_common_cpp_settings target)
    target_compile_features(${target} PRIVATE cxx_std_17)
    set_target_properties(${target} PROPERTIES
        CXX_EXTENSIONS OFF
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/$<CONFIG>"
    )
    tetcage_set_demo_debugger(${target})

    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /sdl /bigobj /utf-8 /Zc:__cplusplus /permissive- /MP)
        if(TETCAGE_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE /WX)
        endif()
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic)
        if(TETCAGE_WARNINGS_AS_ERRORS)
            target_compile_options(${target} PRIVATE -Werror)
        endif()
    endif()
endfunction()

function(tetcage_set_demo_debugger target)
    set(_launch_file "${PROJECT_SOURCE_DIR}/assets/demo/launch.json")
    if(TETCAGE_CONFIGURE_DEMO_DEBUGGER AND CMAKE_GENERATOR MATCHES "Visual Studio" AND EXISTS "${_launch_file}")
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_launch_file}")
        file(READ "${_launch_file}" _launch)
        string(JSON _count ERROR_VARIABLE _error LENGTH "${_launch}" "${target}")
        if(NOT _error AND _count GREATER 0)
            math(EXPR _last "${_count}-1")
            set(_arguments "")
            foreach(_i RANGE 0 ${_last})
                string(JSON _argument GET "${_launch}" "${target}" ${_i})
                string(APPEND _arguments " \"${_argument}\"")
            endforeach()
            string(STRIP "${_arguments}" _arguments)
            set_target_properties(${target} PROPERTIES
                VS_DEBUGGER_WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
                VS_DEBUGGER_COMMAND_ARGUMENTS "${_arguments}")
        endif()
    endif()
endfunction()

function(tetcage_enable_precompiled_header target header)
    if(TETCAGE_ENABLE_PCH)
        target_precompile_headers(${target} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:${header}>")
    endif()
endfunction()

function(tetcage_set_visual_studio_debugger target arguments)
    if(TETCAGE_CONFIGURE_EVALUATION_DEBUGGER AND
       NOT TETCAGE_CONFIGURE_DEMO_DEBUGGER AND
       CMAKE_GENERATOR MATCHES "Visual Studio")
        set_target_properties(${target} PROPERTIES
            VS_DEBUGGER_WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
            VS_DEBUGGER_COMMAND_ARGUMENTS "${arguments}"
        )
    endif()
endfunction()

# GENERATED permits outputs of shader custom commands that do not exist at
# configure time. Runtime copies must run even when the executable is current.
function(tetcage_copy_runtime_file target source_file destination_subdirectory)
    if(NOT EXISTS "${source_file}" AND NOT "${ARGV3}" STREQUAL "GENERATED")
        message(FATAL_ERROR "Runtime file does not exist: ${source_file}")
    endif()

    get_filename_component(_runtime_name "${source_file}" NAME)
    # Matches tetcage_apply_common_cpp_settings without referring to the
    # executable's TARGET_FILE_DIR, which would introduce a dependency cycle.
    set(_runtime_destination "${CMAKE_BINARY_DIR}/bin/$<CONFIG>")
    if(destination_subdirectory)
        string(APPEND _runtime_destination "/${destination_subdirectory}")
    endif()
    if("${ARGV3}" STREQUAL "SHARED")
        # Multiple sample targets consume the same include tree. One copy task
        # prevents concurrent writers to a shared output during parallel builds.
        string(SHA1 _runtime_key "${source_file}|${destination_subdirectory}")
        set(_runtime_target "TetCageSharedRuntime_${_runtime_key}")
        if(TARGET ${_runtime_target})
            add_dependencies(${target} ${_runtime_target})
            return()
        endif()
    else()
        string(SHA1 _runtime_key "${target}|${source_file}|${destination_subdirectory}")
        set(_runtime_target "${target}_runtime_${_runtime_key}")
    endif()
    add_custom_target(${_runtime_target}
        COMMAND ${CMAKE_COMMAND} -E make_directory "${_runtime_destination}"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${source_file}"
            "${_runtime_destination}/${_runtime_name}"
        DEPENDS "${source_file}"
        VERBATIM)
    set_target_properties(${_runtime_target} PROPERTIES FOLDER "Samples/Runtime Files")
    # A shared generated output must finish in its producer target before a
    # second target checks the same file, especially with parallel Make builds.
    if("${ARGV3}" STREQUAL "GENERATED" AND ARGC GREATER 4)
        add_dependencies(${_runtime_target} ${ARGV4})
    endif()
    add_dependencies(${target} ${_runtime_target})
endfunction()

function(tetcage_copy_dxc_runtime target)
    if(NOT WIN32 OR NOT TETCAGE_COPY_DXC_RUNTIME)
        return()
    endif()

    set(_runtime_hints)
    if(TETCAGE_DXC_RUNTIME_DIR)
        list(APPEND _runtime_hints "${TETCAGE_DXC_RUNTIME_DIR}")
    endif()

    if(CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION)
        if(DEFINED ENV{WindowsSdkDir})
            file(TO_CMAKE_PATH "$ENV{WindowsSdkDir}" _windows_sdk_dir)
            list(APPEND _runtime_hints
                "${_windows_sdk_dir}/bin/${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}/x64")
        endif()
        list(APPEND _runtime_hints
            "C:/Program Files (x86)/Windows Kits/10/bin/${CMAKE_VS_WINDOWS_TARGET_PLATFORM_VERSION}/x64")
    endif()

    if(DEFINED ENV{WindowsSdkDir} AND DEFINED ENV{WindowsSDKVersion})
        file(TO_CMAKE_PATH "$ENV{WindowsSdkDir}" _windows_sdk_dir)
        set(_windows_sdk_version "$ENV{WindowsSDKVersion}")
        string(REGEX REPLACE "[/\\\\]+$" "" _windows_sdk_version "${_windows_sdk_version}")
        list(APPEND _runtime_hints
            "${_windows_sdk_dir}/bin/${_windows_sdk_version}/x64")
    endif()

    find_file(TETCAGE_DXCOMPILER_DLL
        NAMES dxcompiler.dll
        HINTS ${_runtime_hints}
        DOC "Path to dxcompiler.dll used by the DXR samples")
    find_file(TETCAGE_DXIL_DLL
        NAMES dxil.dll
        HINTS ${_runtime_hints}
        DOC "Path to dxil.dll used by the DXR samples")

    if(NOT TETCAGE_DXCOMPILER_DLL OR NOT TETCAGE_DXIL_DLL)
        message(FATAL_ERROR
            "The DXR samples require dxcompiler.dll and dxil.dll. "
            "Install a Windows SDK that provides DXC, set TETCAGE_DXC_RUNTIME_DIR, "
            "or configure with -DTETCAGE_COPY_DXC_RUNTIME=OFF and provide the DLLs at runtime.")
    endif()

    tetcage_copy_runtime_file(${target} "${TETCAGE_DXCOMPILER_DLL}" "")
    tetcage_copy_runtime_file(${target} "${TETCAGE_DXIL_DLL}" "")
endfunction()
