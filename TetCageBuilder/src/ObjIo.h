// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// ObjIo.h
// -------
// Minimal OBJ input/output routines for the sample application. The reusable API
// receives plain vectors of positions, attributes, and indices and does not know
// about file formats.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   These routines are intentionally minimal and dependency-free so the sample can
//   run from plain OBJ data. Production integrations may replace this file with a
//   richer asset pipeline while still passing vectors into TetCageAPI.h.
// -----------------------------------------------------------------------------
#include "TetCageAPI.h"

#include <filesystem>
#include <string>
#include <vector>

namespace tetcage_app
{

struct RgbColor
{
    double r = 1.0;
    double g = 1.0;
    double b = 1.0;
};

bool loadObj(const std::filesystem::path& path, TetCageAPI::TriangleMesh& mesh, std::string& error);
TetCageAPI::TriangleMesh loadObjOrThrow(const std::filesystem::path& path);

void writeTetObj(
    const std::filesystem::path& path,
    const std::vector<TetCageAPI::vec3f>& vertices,
    const std::vector<int>& tetrahedra,
    const std::vector<int>& faceTriangles,
    const std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>* perTetErrorStats = nullptr,
    const std::string& perTetErrorLabel = std::string(),
    const TetCageAPI::CageBuildResult* deformationRegionMetadata = nullptr);

void writeTriangleMeshObj(
    const std::filesystem::path& path,
    const TetCageAPI::TriangleMesh& mesh,
    const std::vector<std::string>& comments,
    const RgbColor* overrideColor = nullptr);

void writeBindingFile(
    const std::filesystem::path& path,
    const std::vector<TetCageAPI::CageBinding>& bindings);

int findNormalAttribute(const TetCageAPI::TriangleMesh& mesh);
int findColorAttribute(const TetCageAPI::TriangleMesh& mesh);

} // namespace tetcage_app
