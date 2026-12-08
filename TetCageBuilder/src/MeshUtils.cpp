// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// MeshUtils.cpp
// -------------
// Validation utilities for topology-stable keyframe sequences. The deformation
// and refinement algorithms assume that all keyframes share the same vertex and
// triangle index buffers as frame 0.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   Binding and refinement both rely on stable topology. Triangle bindings store
//   a source triangle index; PCA bindings store source vertex indices; refinement
//   stores source triangle index plus flat barycentric coordinates. If later OBJ
//   files reorder vertices or faces, those correspondences would point to the
//   wrong places, so this file performs an early fail-fast validation.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "MeshUtils.h"

#include <sstream>
#include <stdexcept>

namespace tetcage_app
{

bool sameTopology(const TetCageAPI::TriangleMesh& a, const TetCageAPI::TriangleMesh& b, std::string& error)
{
    if (a.positions.size() != b.positions.size())
    {
        std::ostringstream oss;
        oss << "Keyframe vertex count mismatch. First has " << a.positions.size()
            << ", current has " << b.positions.size() << '.';
        error = oss.str();
        return false;
    }

    if (a.indices.size() != b.indices.size())
    {
        std::ostringstream oss;
        oss << "Keyframe triangle-index buffer size mismatch. First has " << a.indices.size()
            << ", current has " << b.indices.size() << '.';
        error = oss.str();
        return false;
    }

    for (std::size_t i = 0; i < a.indices.size(); ++i)
    {
        if (a.indices[i] != b.indices[i])
        {
            std::ostringstream oss;
            oss << "Keyframe connectivity mismatch at index-buffer entry " << i
                << ". First has " << a.indices[i] << ", current has " << b.indices[i] << '.';
            error = oss.str();
            return false;
        }
    }

    return true;
}

void requireSameTopology(const TetCageAPI::TriangleMesh& a, const TetCageAPI::TriangleMesh& b, const std::string& fileName)
{
    std::string error;
    if (!sameTopology(a, b, error))
    {
        throw std::runtime_error(error + " File: " + fileName);
    }
}

} // namespace tetcage_app
