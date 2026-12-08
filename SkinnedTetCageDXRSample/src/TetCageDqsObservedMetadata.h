// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Strict, scene-local parser for the optional DQS records in a cage OBJ.
// The caller owns one CageDqsMetadata object per load; no process-global state
// is retained, so multiple scenes can be loaded independently and concurrently.

#pragma once

#include "TetCageUpdateRuntimeContract.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace tet_cage_sample
{
struct CageDqsMetadata
{
    RuntimeSkinningModel model = RuntimeSkinningModel::LinearBlend;
    float minimumRealBlendNorm = 0.0f;
    bool sawSkinningModel = false;
    bool sawMinimumRealBlendNorm = false;
    bool malformed = false;
    std::string malformedReason;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> referenceBones;
};

inline std::string lowerAscii(std::string text)
{
    std::transform(text.begin(), text.end(), text.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

inline void markCageDqsMetadataMalformed(
    CageDqsMetadata& metadata,
    const std::string& reason)
{
    metadata.malformed = true;
    if (metadata.malformedReason.empty())
        metadata.malformedReason = reason;
}

inline bool hasTrailingToken(std::istringstream& stream)
{
    std::string trailing;
    return static_cast<bool>(stream >> trailing);
}

// Parses one source line consumed by the production cage loader. Unknown OBJ
// records are ignored. Recognized DQS records are strict and reject trailing
// fields so malformed metadata cannot silently change runtime skinning.
inline void parseCageDqsMetadataLine(
    CageDqsMetadata& metadata,
    const std::string& sourceLine)
{
    std::string line = sourceLine;
    const std::size_t comment = line.find('#');
    if (comment != std::string::npos)
        line.resize(comment);
    std::istringstream stream(line);
    std::string tag;
    if (!(stream >> tag))
        return;
    tag = lowerAscii(tag);
    if (tag == "skm")
    {
        std::string value;
        if (!(stream >> value) || hasTrailingToken(stream))
        {
            markCageDqsMetadataMalformed(
                metadata, "skm record must contain exactly one model");
            return;
        }
        value = lowerAscii(value);
        RuntimeSkinningModel parsed;
        if (value == "dual-quaternion" || value == "dual_quaternion" ||
            value == "dqs")
            parsed = RuntimeSkinningModel::DualQuaternion;
        else if (value == "dual-quaternion-uniform-scale")
            parsed = RuntimeSkinningModel::DualQuaternionUniformScale;
        else if (value == "linear-blend" || value == "linear_blend" ||
                 value == "lbs")
            parsed = RuntimeSkinningModel::LinearBlend;
        else
        {
            markCageDqsMetadataMalformed(
                metadata, "unknown skm model: " + value);
            return;
        }
        if (metadata.sawSkinningModel)
        {
            markCageDqsMetadataMalformed(
                metadata,
                metadata.model == parsed
                    ? "duplicate skm record"
                    : "conflicting skm records");
            return;
        }
        metadata.sawSkinningModel = true;
        metadata.model = parsed;
    }
    else if (tag == "dqmin")
    {
        double value = 0.0;
        if (!(stream >> value) || hasTrailingToken(stream) ||
            !std::isfinite(value) || value <= 0.0 ||
            value > static_cast<double>(std::numeric_limits<float>::max()))
        {
            markCageDqsMetadataMalformed(
                metadata, "dqmin must contain exactly one finite positive value");
            return;
        }
        if (metadata.sawMinimumRealBlendNorm)
        {
            markCageDqsMetadataMalformed(metadata, "duplicate dqmin record");
            return;
        }
        metadata.sawMinimumRealBlendNorm = true;
        metadata.minimumRealBlendNorm = static_cast<float>(value);
    }
    else if (tag == "dqr")
    {
        std::uint64_t vertexOneBased = 0;
        std::uint64_t bone = 0;
        if (!(stream >> vertexOneBased >> bone) || hasTrailingToken(stream) ||
            vertexOneBased == 0 ||
            vertexOneBased > std::numeric_limits<std::uint32_t>::max() ||
            bone > std::numeric_limits<std::uint32_t>::max())
        {
            markCageDqsMetadataMalformed(metadata, "invalid dqr record");
            return;
        }
        metadata.referenceBones.emplace_back(
            static_cast<std::uint32_t>(vertexOneBased - 1u),
            static_cast<std::uint32_t>(bone));
    }
}

// Validates completeness and returns the reference bones in cage-vertex order.
// Passing max(size_t) as boneCount defers the bone-range check until the glTF
// asset is available while still validating the complete indexed dqr table.
inline std::vector<std::uint32_t> validateAndOrderCageDqsMetadata(
    const CageDqsMetadata& metadata,
    std::size_t cageVertexCount,
    std::size_t boneCount = std::numeric_limits<std::size_t>::max())
{
    if (metadata.malformed)
        throw std::runtime_error("Invalid DQS cage metadata: " +
                                 metadata.malformedReason);
    if (metadata.model == RuntimeSkinningModel::LinearBlend)
    {
        if (metadata.sawMinimumRealBlendNorm || !metadata.referenceBones.empty())
            throw std::runtime_error(
                "An LBS cage must not carry dqmin or dqr records");
        return {};
    }
    if (!metadata.sawSkinningModel)
        throw std::runtime_error("A DQS cage is missing skm metadata");
    if (!metadata.sawMinimumRealBlendNorm ||
        !(metadata.minimumRealBlendNorm > 0.0f))
        throw std::runtime_error("A DQS cage is missing a valid dqmin record");
    if (metadata.referenceBones.size() != cageVertexCount)
        throw std::runtime_error(
            "A DQS cage requires exactly one dqr record per cage vertex");

    std::vector<std::uint32_t> ordered(cageVertexCount, 0u);
    std::unordered_set<std::uint32_t> vertices;
    vertices.reserve(metadata.referenceBones.size());
    for (const auto& item : metadata.referenceBones)
    {
        if (item.first >= cageVertexCount)
            throw std::runtime_error("dqr cage vertex is out of range");
        if (boneCount != std::numeric_limits<std::size_t>::max() &&
            item.second >= boneCount)
            throw std::runtime_error("dqr bone is out of range");
        if (!vertices.insert(item.first).second)
            throw std::runtime_error("duplicate dqr cage vertex record");
        ordered[item.first] = item.second;
    }
    return ordered;
}

template<class Constants>
inline void configureUpdateConstantsFromCageDqsMetadata(
    Constants& constants,
    const CageDqsMetadata& metadata)
{
    (void)validateAndOrderCageDqsMetadata(
        metadata,
        static_cast<std::size_t>(constants.vertexCount),
        static_cast<std::size_t>(constants.boneCount));
    constants.skinningModel = static_cast<std::uint32_t>(metadata.model);
    constants.minimumDqRealNorm =
        tet_cage_sample::usesDualQuaternion(metadata.model)
            ? metadata.minimumRealBlendNorm : 0.0f;
}
} // namespace tet_cage_sample
