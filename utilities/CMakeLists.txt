# Copyright (c) 2026 Advanced Micro Devices, Inc.
# SPDX-License-Identifier: Zlib

# Private sample utilities. These targets are never exported with the header API.
add_library(TetCageSampleUtilities STATIC
    Json.cpp MeshBoundary.cpp RendererMath.cpp StringUtilities.cpp
    Json.h GltfData.h GltfAnimation.h SkinningBinding.h MeshBoundary.h RendererMath.h
    OutputDirectories.h SampleMath.h SkeletonAdaptiveQuality.h StringUtilities.h Win32Util.h WindowUtilities.h)
tetcage_apply_common_cpp_settings(TetCageSampleUtilities)
set_target_properties(TetCageSampleUtilities PROPERTIES FOLDER "Samples/Utilities")
if(WIN32)
    target_compile_definitions(TetCageSampleUtilities PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

if(TETCAGE_BUILD_DXR_SAMPLES)
    add_library(TetCageDxrUtilities STATIC DxrUtilities.cpp DxrUtilities.h)
    target_compile_definitions(TetCageDxrUtilities PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    target_link_libraries(TetCageDxrUtilities PRIVATE d3d12 dxgi)
    tetcage_apply_common_cpp_settings(TetCageDxrUtilities)
    set_target_properties(TetCageDxrUtilities PROPERTIES FOLDER "Samples/Utilities")
endif()
