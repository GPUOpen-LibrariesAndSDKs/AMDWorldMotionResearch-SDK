// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// ClippedTetExport.h
// ------------------
// Application-side OBJ export helpers for clipped per-tetrahedron mini-meshes.
// The clipping itself is performed by the header-only TetCageAPI; this file
// only declares writer utilities used by the sample executable.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   These declarations describe output statistics only; they do not define what
//   clipping means. The geometric rule - move each tet face plane outward by an
//   absolute distance along its outward unit normal - lives in the API clipping
//   functions and is controlled by TetCageAPI::ClipOptions.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"

#include <filesystem>
#include <vector>

namespace tetcage_app
{

struct ClippedTetWriteStats
{
    std::filesystem::path directory;
    std::size_t tetrahedra = 0;
    std::size_t files = 0;
    std::size_t nonEmptyFiles = 0;
    std::size_t fragments = 0;
    std::size_t outputTriangles = 0;
    std::size_t outputVertices = 0;
};

struct CombinedClippedWriteStats
{
    std::filesystem::path objPath;
    std::filesystem::path mtlPath;
    std::size_t tetrahedra = 0;
    std::size_t coloredMeshes = 0;
    std::size_t fragments = 0;
    std::size_t outputTriangles = 0;
    std::size_t outputVertices = 0;
};

ClippedTetWriteStats writeClippedTetObjDirectory(
    const std::filesystem::path& directory,
    const std::vector<TetCageAPI::ClippedTetMesh>& clipped,
    const TetCageAPI::TetCageMesh& cage,
    double outwardPlaneOffset);

CombinedClippedWriteStats writeCombinedClippedTetObjFile(
    const std::filesystem::path& objPath,
    const std::vector<TetCageAPI::ClippedTetMesh>& clipped,
    const TetCageAPI::TetCageMesh& cage,
    double outwardPlaneOffset);

} // namespace tetcage_app
