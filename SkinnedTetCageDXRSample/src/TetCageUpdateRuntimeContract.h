// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// CPU-side mirror of the skinned update shader constants and DQS model tags,
// with strict validation before values reach a renderer's GPU dispatch.

#pragma once
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace tet_cage_sample
{
enum class RuntimeSkinningModel : std::uint32_t
{
    LinearBlend = 0u,
    DualQuaternion = 1u,
    DualQuaternionUniformScale = 2u,
};

inline bool usesDualQuaternion(RuntimeSkinningModel model) noexcept
{
    return model == RuntimeSkinningModel::DualQuaternion ||
           model == RuntimeSkinningModel::DualQuaternionUniformScale;
}
inline const char* runtimeSkinningModelName(RuntimeSkinningModel model)
{
    switch(model) {
    case RuntimeSkinningModel::LinearBlend: return "linear-blend";
    case RuntimeSkinningModel::DualQuaternion: return "dual-quaternion";
    case RuntimeSkinningModel::DualQuaternionUniformScale: return "dual-quaternion-uniform-scale";
    }
    throw std::invalid_argument("unknown runtime skinning model");
}

// Private GPU error-buffer marker. Ordinary exported te values are nonnegative;
// a negative marker selects mandatory adaptive skinning before slider gating.
constexpr float AdaptiveDirectMarker = -1.0f;

inline bool selectDynamicMicroMesh(bool available, bool adaptiveRequired,
    bool sliderSelectorsEnabled, bool optionalCandidate)
{
    return available && (adaptiveRequired || (sliderSelectorsEnabled && optionalCandidate));
}

// Must match TetCageUpdate.hlsl exactly. Former padding fields carry the DQS
// selector and cancellation threshold, so the structure retains its 48-byte size.
struct TetCageUpdateConstants
{
    std::uint32_t vertexCount = 0u;
    std::uint32_t instanceCount = 0u;
    std::uint32_t boneCount = 0u;
    std::uint32_t microVertexCount = 0u;

    float reconstructionErrorThreshold = 0.0f;
    std::uint32_t dynamicFallbackEnabled = 0u;
    std::uint32_t tetQualityFallbackEnabled = 0u;
    std::uint32_t skinningModel = 0u;

    float minimumTetVolumeRatio = 0.0f;
    float minimumTetShapeRatio = 0.0f;
    float minimumDqRealNorm = 0.0f;
    std::uint32_t reserved = 0u;
};

static_assert(sizeof(TetCageUpdateConstants) == 48u,
              "TetCage update constant layout changed");
static_assert(offsetof(TetCageUpdateConstants, skinningModel) == 28u,
              "HLSL/C++ skinning-model offset mismatch");
static_assert(offsetof(TetCageUpdateConstants, minimumDqRealNorm) == 40u,
              "HLSL/C++ DQS-threshold offset mismatch");

inline void configureRuntimeSkinning(
    TetCageUpdateConstants& constants,
    RuntimeSkinningModel model,
    float minimumDqRealNorm)
{
    (void)runtimeSkinningModelName(model);
    constants.skinningModel = static_cast<std::uint32_t>(model);
    if (usesDualQuaternion(model))
    {
        if (!(minimumDqRealNorm > 0.0f))
            throw std::invalid_argument(
                "A DQS cage requires a positive dqmin threshold");
        constants.minimumDqRealNorm = minimumDqRealNorm;
    }
    else
    {
        constants.minimumDqRealNorm = 0.0f;
    }
}
} // namespace tet_cage_sample
