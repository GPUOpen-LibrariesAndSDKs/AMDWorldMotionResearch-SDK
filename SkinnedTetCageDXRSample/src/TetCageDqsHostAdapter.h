// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Portable adapter that validates a DQS asset contract and maps it to the
// constant-buffer fields shared with the skinned DXR update shader.

#pragma once
#include "TetCageUpdateRuntimeContract.h"
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace tet_cage_sample
{
struct DqsAssetRuntimeContract
{
    RuntimeSkinningModel model = RuntimeSkinningModel::LinearBlend;
    float minimumRealBlendNorm = 0.0f;
    std::vector<std::uint32_t> cageReferenceBones;
};

inline void validateDqsAssetRuntimeContract(
    const DqsAssetRuntimeContract& contract,
    std::size_t cageVertexCount,
    std::size_t boneCount)
{
    if (contract.model == RuntimeSkinningModel::LinearBlend)
    {
        if (!contract.cageReferenceBones.empty())
            throw std::runtime_error(
                "An LBS cage must not carry DQS reference-bone records");
        return;
    }
    if (!std::isfinite(contract.minimumRealBlendNorm) ||
        contract.minimumRealBlendNorm <= 0.0f)
        throw std::runtime_error(
            "A DQS cage requires a finite positive dqmin value");
    if (contract.cageReferenceBones.size() != cageVertexCount)
        throw std::runtime_error(
            "A DQS cage requires exactly one dqr record per cage vertex");
    for (std::size_t i = 0; i < contract.cageReferenceBones.size(); ++i)
    {
        if (contract.cageReferenceBones[i] >= boneCount)
            throw std::runtime_error(
                "DQS cage reference bone is outside the loaded skeleton");
    }
}

inline void configureUpdateConstantsFromAsset(
    TetCageUpdateConstants& constants,
    const DqsAssetRuntimeContract& contract,
    std::size_t cageVertexCount,
    std::size_t boneCount)
{
    validateDqsAssetRuntimeContract(
        contract, cageVertexCount, boneCount);
    configureRuntimeSkinning(
        constants, contract.model, contract.minimumRealBlendNorm);
}
} // namespace tet_cage_sample
