// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Declares the OBJ/cage input helpers. These are intentionally narrow loaders
// for TetCageBuilder output rather than general-purpose OBJ importers. The DXR
// renderer depends on the resulting MiniMesh and TetCage structures, not on text
// parsing details.
// -----------------------------------------------------------------------------

#include "SceneData.h"

#include <functional>
#include <string>
#include <vector>

namespace tetdxr
{
    std::vector<MiniMesh> loadCombinedMiniMeshObj(
        const std::wstring& path,
        const std::function<void()>& heartbeat = {});
    TetCage loadTetCageObj(
        const std::wstring& path,
        const std::function<void()>& heartbeat = {});
    std::vector<std::wstring> loadCageListFile(const std::wstring& path);
}
