// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Complete user-configurable launch contract for the skinned DXR viewer. The
// defaults preserve lit-material rendering and strict te-threshold selection;
// runtime hotkeys change presentation without rewriting this immutable config.

#pragma once

#include <cstdint>
#include <string>

struct SampleConfig
{
    std::string cageObj;
    std::string fragmentsObj;

    // Optional OBJ containing per-tet reconstruction-error records:
    //     te <1-based-tet-index> <maxFrameAreaWeightedRmsDistance>
    // SkinnedTetCageBuilder can write the same records directly into
    // the main cage OBJ with --write-tet-reconstruction-errors. It can also emit
    // a separate colored cage OBJ with --write-reconstruction-error-colors; this
    // path lets the renderer merge those records into an otherwise unchanged
    // cage OBJ.
    std::string reconstructionErrorObj;

    // Primary animation source. When provided, the sample evaluates the glTF
    // animation curves on the CPU, stages current/previous bone matrices, and
    // uses GPU compute to skin the tet cage and build TLAS instance descriptors.
    std::string gltfFile;
    int animationIndex = 0;
    bool allowMissingTextures = false;

    // Optional cage-keyframe animation source. It is ignored when
    // gltfFile is set and cannot drive dynamic BLAS skinning.
    std::string cageAnimationFile;

    std::string shaderFile = "SkinnedTetCageDXRSample/shaders/Raytracing.hlsl";
    std::string tetUpdateShaderFile = "SkinnedTetCageDXRSample/shaders/TetCageUpdate.hlsl";

    uint32_t width = 1280;
    uint32_t height = 720;
    bool vsync = true;
    bool pause = false;
    float playbackSpeed = 1.0f;

    // 0.0 means fully automatic camera fit. A positive value is treated as a
    // user-requested minimum orbit distance.
    float cameraDistance = 0.0f;

    // Per-tet direct reconstruction-error threshold for switching from the
    // affine static-BLAS path to a directly skinned dynamic mini-mesh BLAS:
    //     te > threshold  -> dynamic BLAS
    //     te <= threshold -> affine tet instance
    // A negative value initializes the threshold just above the largest loaded
    // te value, suspending optional direct selectors at startup. Mandatory
    // SkeletonAdaptive direct requirements remain active.
    float dynamicReconstructionErrorThreshold = -1.0f;

    // Display the interactive reconstruction-error slider/label when the loaded
    // scene supports them. Visibility does not change the rendering policy.
    bool showSlider = false;

    // Optional animated-tet quality safety fallback. When enabled, a tet also
    // uses the directly skinned dynamic BLAS when its current or previous pose
    // is inverted, non-finite, below the relative-volume threshold, or below the
    // minimum-altitude/max-edge shape threshold. This is independent of `te`.
    bool directSkinPoorQualityTets = false;
    float directSkinMinimumTetVolumeRatio = 1.0e-4f;
    float directSkinMinimumTetShapeRatio = 1.0e-3f;

    // CPU worker count for the mirrored cage-skinning and tet-quality pass used
    // to select only the dynamic BLASes that must be updated. 0 = automatic,
    // 1 = serial, N > 1 = at most N workers.
    uint32_t directSkinQualityThreadCount = 0;

    // Optional unattended runtime qualification. When nonzero, the sample
    // follows its normal asset/D3D12/DXR initialization path, presents exactly
    // this many completed frames, writes a machine-readable JSON result, and
    // exits without publishing the interactive controls.
    uint32_t qualificationFrames = 0;
    std::string qualificationReport;

    bool qualificationEnabled() const { return qualificationFrames != 0u; }
};

SampleConfig parseCommandLine(int argc, wchar_t** argv);
std::string usageText();
