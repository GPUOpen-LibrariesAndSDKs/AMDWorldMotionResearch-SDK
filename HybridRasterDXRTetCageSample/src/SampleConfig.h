// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Immutable launch configuration shared by the Win32 front end and renderer.
// Defaults select the documented 4 x 4 comparison grid and preserve identical
// asset, lighting, camera, and animation inputs for both runtime modes.

#pragma once

#include <cstdint>
#include <string>

enum class TetNormalMode { Affine, Skinned };

struct SampleConfig
{
    std::string cageObj;
    std::string fragmentsObj;

    // Primary animation source. When provided, the sample evaluates the glTF
    // animation curves on the CPU, stages current/previous bone matrices for
    // every benchmark copy, and uses GPU compute to skin all tet cages and build
    // one compact TLAS descriptor range per copy.
    std::string gltfFile;
    int animationIndex = 0;

    // Optional cage-keyframe animation source. It is ignored when gltfFile is
    // set. The CPU path supports the same copy grid and phase
    // schedule as the skeletal path.
    std::string cageAnimationFile;

    // Shadow-only DXR library. Primary visibility remains conventional rasterization.
    std::string shaderFile =
        "HybridRasterDXRTetCageSample/shaders/ShadowRaytracing.hlsl";
    std::string rasterShaderFile =
        "HybridRasterDXRTetCageSample/shaders/TetRaster.hlsl";
    std::string tetUpdateShaderFile =
        "HybridRasterDXRTetCageSample/shaders/TetCageUpdate.hlsl";
    std::string fullMeshShaderFile =
        "HybridRasterDXRTetCageSample/shaders/FullMesh.hlsl";
    std::string gpuTimingHudShaderFile =
        "HybridRasterDXRTetCageSample/shaders/GpuTimingHud.hlsl";

    uint32_t width = 1280;
    uint32_t height = 720;
    bool vsync = true;
    bool pause = false;
    bool gpuTimingHud = true;
    // The default remains the tet-animated representation. --mode full starts
    // in the conventional full-skinned-mesh/full-BLAS comparison path.
    bool startFullMeshMode = false;
    // Geometry stays tet-affine in both modes. Skinned shading reuses the
    // original source normal/tangent field and adds per-frame GPU work.
    TetNormalMode tetNormalMode = TetNormalMode::Affine;
    float playbackSpeed = 1.0f;

    // Multi-copy benchmark layout. By default, 16 independently animated
    // copies occupy a centered 4 x 4 XZ grid. If --instances is used without an
    // explicit --instance-grid, the renderer chooses a near-square grid.
    uint32_t instanceCount = 16;
    uint32_t instanceGridColumns = 4;
    uint32_t instanceGridRows = 4;
    bool instanceGridExplicit = false;

    // Center-to-center XZ spacing in model units. 0 selects automatic spacing
    // from the animation-wide horizontal object bounds.
    float instanceSpacing = 0.0f;

    // Independent deterministic normalized animation phases are enabled by
    // default. Copy zero stays at phase zero; all remaining copies use a stable
    // hash of this seed. The same schedule is intended to be reused by the full
    // skinned-mesh comparison path.
    bool independentAnimationPhases = true;
    uint32_t animationPhaseSeed = 0x6d2b79f5u;

    // 0.0 means fully automatic camera fit. A positive value is treated as a
    // user-requested minimum orbit distance.
    float cameraDistance = 0.0f;

    // Ground and directional hard-shadow controls. A zero groundSize or
    // shadowBias selects scale-aware automatic values. groundYOverride keeps
    // zero itself available as a valid explicit height. directionToLight is the
    // world-space direction from a receiver toward the directional light.
    bool groundYOverride = false;
    float groundY = 0.0f;
    float groundSize = 0.0f;
    float shadowBias = 0.0f;
    float shadowStrength = 0.72f;
    float lightDirectionX = -0.40f;
    float lightDirectionY = 0.82f;
    float lightDirectionZ = -0.38f;


};

SampleConfig parseCommandLine(int argc, wchar_t** argv);
std::string usageText();
