// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include "SceneData.h"

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace tetdxr
{
    struct NormalMapMipLevel
    {
        uint32_t width = 0;
        uint32_t height = 0;
        std::vector<uint8_t> rgba;
    };

    // Portable normal-aware box reduction used by the WIC/D3D12 upload path.
    // D3D12 floor-halves each mip dimension; area-overlap weights ensure every
    // source row/column still contributes for odd/NPOT dimensions.
    NormalMapMipLevel buildNormalAwareMipLevel(
        const NormalMapMipLevel& source,
        const std::function<void()>& heartbeat = {});

    // Loads only the source glTF/GLB material -> normalTexture -> texture ->
    // external PNG chain needed by TetCageDxrSample. Geometry continues to come
    // from the builder's clipped OBJ and is associated through per-face `fm`.
    GltfNormalMapPackage loadGltfNormalMapPackage(
        const std::wstring& path,
        const std::function<void()>& heartbeat = {});
}
