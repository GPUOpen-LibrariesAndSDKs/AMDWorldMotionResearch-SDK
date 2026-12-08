// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// MeshUtils.h
// -----------
// Small mesh validation helpers used by the sample program. The keyframe workflow
// requires identical topology and vertex indexing across all OBJ inputs.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   The topology checks are intentionally sample-side: the API accepts raw mesh
//   vectors and can be used in systems that guarantee topology through other means.
//   The command-line sample validates because OBJ sequences are easy to mismatch.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"

#include <string>

namespace tetcage_app
{

bool sameTopology(const TetCageAPI::TriangleMesh& a, const TetCageAPI::TriangleMesh& b, std::string& error);
void requireSameTopology(const TetCageAPI::TriangleMesh& a, const TetCageAPI::TriangleMesh& b, const std::string& fileName);

} // namespace tetcage_app
