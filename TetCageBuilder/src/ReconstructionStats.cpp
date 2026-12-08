// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// ReconstructionStats.cpp
// -----------------------
// Console and CSV reporting for reconstruction-distance diagnostics. These
// diagnostics compare tet-barycentric reconstructed embedded samples against
// their high-resolution source-triangle correspondences on each keyframe.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   The reconstruction error printed here is the same data term used by the
//   correspondence-based cage refinement: tet-barycentric embedded samples are
//   recombined through a cage frame and compared to the matching point on the
//   full keyframe mesh using the stored source triangle/barycentric coordinates.
//   Reporting min/average/max/RMS/MSE makes it easier to distinguish outliers from
//   broad improvements.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "../../utilities/OutputDirectories.h"
#include "ReconstructionStats.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace tetcage_app
{
namespace
{
std::string csvEscape(const std::string& value)
{
    bool needsQuotes = false;
    for (char c : value)
    {
        if (c == ',' || c == '"' || c == '\n' || c == '\r')
        {
            needsQuotes = true;
            break;
        }
    }

    if (!needsQuotes)
    {
        return value;
    }

    std::string out;
    out.reserve(value.size() + 2u);
    out.push_back('"');
    for (char c : value)
    {
        if (c == '"')
        {
            out.push_back('"');
        }
        out.push_back(c);
    }
    out.push_back('"');
    return out;
}
} // namespace

bool wantsReconstructionDistanceReport(const Options& opt)
{
    return opt.printReconstructionDistanceStats || opt.writeReconstructionDistanceStats;
}

bool wantsPerTetReconstructionErrorOutput(const Options& opt)
{
    return opt.writePerTetReconstructionErrors;
}

bool wantsEmbeddedSurfaceDiagnostics(const Options& opt)
{
    return wantsReconstructionDistanceReport(opt) || wantsPerTetReconstructionErrorOutput(opt);
}

std::filesystem::path reconstructionDistanceStatsOutputPath(const Options& opt)
{
    if (!opt.reconstructionDistanceStatsPath.empty())
    {
        return opt.reconstructionDistanceStatsPath;
    }
    return opt.outDir / "reconstruction_distance_stats.csv";
}

void printReconstructionDistanceStatsRow(
    std::ostream& out,
    const ReconstructionDistanceStatsRow& row)
{
    const std::ios::fmtflags oldFlags = out.flags();
    const std::streamsize oldPrecision = out.precision();

    out << std::setprecision(8);
    out << "  reconstruction error [" << row.stage << "] " << row.inputName << ":\n";
    out << "    samples:          " << row.stats.sampleCount << '\n';
    out << "    mean squared err: " << row.stats.meanSquaredDistance << " object_units^2\n";
    out << "    RMS distance:     " << row.stats.rmsDistance << " object_units\n";
    out << "    average distance: " << row.stats.averageDistance << " object_units\n";
    out << "    min / max dist:   " << row.stats.minDistance << " / "
        << row.stats.maxDistance << " object_units\n";

    out.flags(oldFlags);
    out.precision(oldPrecision);
}

void writeReconstructionDistanceStatsCsv(
    const std::filesystem::path& path,
    const std::vector<ReconstructionDistanceStatsRow>& rows)
{
    sample_utilities::io::ensureOutputParentDirectory(path);
    std::ofstream out(path, std::ios::binary);
    if (!out)
    {
        throw std::runtime_error("Could not open reconstruction distance stats CSV for writing: " + path.string());
    }

    out << "frame_input_index,input,stage,sample_count,min_distance,avg_distance,max_distance,rms_distance,mean_squared_distance\n";
    out << std::setprecision(17);
    for (const ReconstructionDistanceStatsRow& row : rows)
    {
        out << row.frameInputIndex << ','
            << csvEscape(row.inputName) << ','
            << csvEscape(row.stage) << ','
            << row.stats.sampleCount << ','
            << row.stats.minDistance << ','
            << row.stats.averageDistance << ','
            << row.stats.maxDistance << ','
            << row.stats.rmsDistance << ','
            << row.stats.meanSquaredDistance << '\n';
    }
}

void mergePerTetDistanceStats(
    std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>& aggregate,
    const std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>& frameStats)
{
    TetCageAPI::mergeEmbeddedSurfacePerTetDistanceStats(aggregate, frameStats);
}

void mergePerTetDistanceStats(
    std::vector<TetCageAPI::EmbeddedSurfaceDistanceStats>& aggregate,
    const TetCageAPI::EmbeddedSurfacePerTetDistanceStats& frameStats)
{
    mergePerTetDistanceStats(aggregate, frameStats.perTet);
}

void writeStaticSourceReconstructionDistanceStatsIfRequested(
    const Options& opt,
    const TetCageAPI::TriangleMesh& sourceMesh,
    const TetCageAPI::CageBuildResult& build,
    std::ostream& out)
{
    if (!wantsReconstructionDistanceReport(opt))
    {
        return;
    }

    out << "Building embedded clipped source surface for reconstruction error reporting...\n";
    const TetCageAPI::EmbeddedTetSurface embedded = TetCageAPI::buildEmbeddedSurfaceSamples(
        sourceMesh,
        build.cage,
        opt.threadCount);
    out << "  embedded vertices:  " << embedded.vertexCount << '\n';
    out << "  embedded triangles: " << embedded.triangleCount << '\n';

    ReconstructionDistanceStatsRow sourceRow;
    sourceRow.frameInputIndex = 0u;
    sourceRow.inputName = opt.inputs.front().filename().string();
    sourceRow.stage = "source";
    sourceRow.stats = TetCageAPI::computeEmbeddedSurfaceDistanceStats(
        sourceMesh,
        embedded,
        build.cage.vertices,
        opt.threadCount);

    if (opt.printReconstructionDistanceStats)
    {
        printReconstructionDistanceStatsRow(out, sourceRow);
    }

    if (opt.writeReconstructionDistanceStats)
    {
        const std::filesystem::path statsPath = reconstructionDistanceStatsOutputPath(opt);
        writeReconstructionDistanceStatsCsv(statsPath, { sourceRow });
        out << "Wrote " << statsPath.string() << '\n';
    }
}

} // namespace tetcage_app
