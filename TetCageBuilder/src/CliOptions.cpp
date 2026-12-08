// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// CliOptions.cpp
// --------------
// Parses the sample executable command line and converts it to TetCageAPI
// option structures. Keeping parsing here makes main.cpp a short, readable
// example of how to call the header-only API.


// -----------------------------------------------------------------------------
// SAMPLE SOURCE GUIDE
// Code-reading notes:
//   The parser is intentionally strict: numeric options reject trailing text and
//   invalid ranges before any geometry is built. Equivalent option spellings
//   map to the same validated fields, while help text uses the primary names:
//   "sample app", "refinement", "PCA", and "reconstruction error".
//   Conversion helpers at the bottom copy validated CLI values into the public
//   API option structs. That boundary is useful when auditing defaults, because
//   the CLI can enable bindings automatically for keyframe input while the API
//   default buildCage(...) remains static-cage-only.
// -----------------------------------------------------------------------------
#include "pch.h"
#include "CliOptions.h"

#include "IndexSelection.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

namespace tetcage_app
{
namespace
{
int parseIntStrict(const std::string& s, const std::string& name)
{
    try
    {
        std::size_t pos = 0;
        int v = std::stoi(s, &pos);
        if (pos != s.size()) throw std::invalid_argument("trailing characters");
        return v;
    }
    catch (const std::exception&)
    {
        throw std::runtime_error("Invalid integer for " + name + ": " + s);
    }
}

double parseDoubleStrict(const std::string& s, const std::string& name)
{
    try
    {
        std::size_t pos = 0;
        double v = std::stod(s, &pos);
        if (pos != s.size()) throw std::invalid_argument("trailing characters");
        return v;
    }
    catch (const std::exception&)
    {
        throw std::runtime_error("Invalid number for " + name + ": " + s);
    }
}

unsigned int parseUnsignedStrict(const std::string& s, const std::string& name)
{
    try
    {
        if (s.empty() || s.front() == '-')
        {
            throw std::invalid_argument("negative or empty value");
        }
        std::size_t pos = 0;
        const unsigned long long value = std::stoull(s, &pos);
        if (pos != s.size() || value > static_cast<unsigned long long>(std::numeric_limits<unsigned int>::max()))
        {
            throw std::invalid_argument("out of range or trailing characters");
        }
        return static_cast<unsigned int>(value);
    }
    catch (const std::exception&)
    {
        throw std::runtime_error("Invalid unsigned integer for " + name + ": " + s);
    }
}

TetCageAPI::SingleTetConstructionMethod parseSingleTetConstructionMethod(const std::string& s)
{
    if (s == "sphere" || s == "bounding-sphere")
    {
        return TetCageAPI::SingleTetConstructionMethod::Sphere;
    }
    if (s == "pca" || s == "pca-support")
    {
        return TetCageAPI::SingleTetConstructionMethod::Pca;
    }
    if (s == "optimize" || s == "optimise" || s == "optimized" || s == "optimised")
    {
        return TetCageAPI::SingleTetConstructionMethod::Optimize;
    }
    throw std::runtime_error("Invalid --single-tet-method value: " + s + ". Expected sphere, pca, or optimize.");
}

TetCageAPI::BindingMode parseBindingMode(const std::string& s)
{
    if (s == "triangle" || s == "tri" || s == "nearest-triangle")
    {
        return TetCageAPI::BindingMode::Triangle;
    }

    if (s == "pca10" || s == "pca" || s == "closest10-pca" || s == "closest-pca")
    {
        return TetCageAPI::BindingMode::Pca;
    }

    throw std::runtime_error("Invalid --binding-mode value: " + s + ". Expected triangle or pca.");
}

DeformParallelism parseDeformParallelism(const std::string& s)
{
    if (s == "vertices" ||
        s == "vertex" ||
        s == "cage-vertices" ||
        s == "cage_vertices" ||
        s == "within-keyframe" ||
        s == "within_keyframe")
    {
        return DeformParallelism::CageVertices;
    }

    if (s == "keyframes" ||
        s == "keyframe" ||
        s == "frames" ||
        s == "frame" ||
        s == "across-keyframes" ||
        s == "across_keyframes")
    {
        return DeformParallelism::Keyframes;
    }

    throw std::runtime_error(
        "Invalid --deform-parallelism value: " + s +
        ". Expected vertices or keyframes.");
}



TetCageAPI::CompactionCandidateMode parseCompactionMode(const std::string& s)
{
    if (s == "conservative-contact" || s == "conservative" || s == "contact")
    {
        return TetCageAPI::CompactionCandidateMode::ConservativeContact;
    }
    if (s == "boundary")
    {
        return TetCageAPI::CompactionCandidateMode::Boundary;
    }
    if (s == "boundary-split" || s == "split" || s == "vertex-star-split")
    {
        return TetCageAPI::CompactionCandidateMode::BoundarySplit;
    }
    if (s == "boundary-vertex-edge-split" ||
        s == "vertex-edge-split" ||
        s == "edge-star-split" ||
        s == "split-vertex-and-edge-stars")
    {
        return TetCageAPI::CompactionCandidateMode::BoundaryVertexEdgeSplit;
    }
    throw std::runtime_error(
        "Invalid cage compaction mode: " + s +
        ". Expected conservative-contact, boundary, boundary-split, or boundary-vertex-edge-split.");
}


TetCageAPI::CageOptimizerType parseOptimizerType(const std::string& s)
{
    if (s == "adamw" || s == "adam-w")
    {
        return TetCageAPI::CageOptimizerType::AdamW;
    }
    if (s == "adam")
    {
        return TetCageAPI::CageOptimizerType::Adam;
    }
    if (s == "sgd" || s == "momentum" || s == "sgd-momentum")
    {
        return TetCageAPI::CageOptimizerType::SgdMomentum;
    }
    throw std::runtime_error("Invalid --optimizer value: " + s + ". Expected adamw, adam, or sgd-momentum.");
}

OptimizerBackend parseOptimizerBackend(const std::string& s)
{
    if (s == "cpu" || s == "portable" || s == "host")
    {
        return OptimizerBackend::Cpu;
    }
    if (s == "d3d12" || s == "gpu" || s == "direct3d12" || s == "directx12")
    {
        return OptimizerBackend::D3D12;
    }
    throw std::runtime_error("Invalid --optimizer-backend value: " + s + ". Expected cpu or d3d12.");
}



int logicalThreadCountForScheduling(int requestedThreadCount)
{
    // The sample app exposes --threads as either an explicit worker count or
    // zero for automatic hardware selection. The automatic parallelism heuristic
    // needs a concrete number so it can decide whether it is better to spend
    // workers inside each keyframe or across different keyframes.
    if (requestedThreadCount > 0)
    {
        return requestedThreadCount;
    }

    const unsigned int hardwareThreads = std::thread::hardware_concurrency();
    return hardwareThreads == 0u ? 1 : static_cast<int>(hardwareThreads);
}
} // namespace

const char* toString(DeformParallelism mode)
{
    switch (mode)
    {
    case DeformParallelism::CageVertices:
        return "vertices";
    case DeformParallelism::Keyframes:
        return "keyframes";
    }
    return "vertices";
}

const char* toString(OptimizerBackend backend)
{
    switch (backend)
    {
    case OptimizerBackend::Cpu:
        return "cpu";
    case OptimizerBackend::D3D12:
        return "d3d12";
    }
    return "cpu";
}

void printUsage(const char* exe)
{
    std::cout
        << "Usage:\n"
        << "  " << exe << " [options] first.obj [key1.obj key2.obj ...]\n\n"
        << "Default workflow: build one uniform 16 x 16 x 16 cage. Adaptive tet\n"
        << "splitting, cage-keyframe optimization, and rest-cage compaction are\n"
        << "disabled unless their corresponding options are supplied.\n\n"
        << "Options:\n"
        << "  --out DIR             Output directory. Default: tet_cage_output\n"
        << "  --cells NX NY NZ      Exact initial grid cells along source-space X, Y, and Z. Default: 16 16 16\n"
        << "  --padding F           Padding on each side as a fraction of source diagonal. Default: 0.05\n"
        << "  --single-tet-cage     Build exactly one bounding tetrahedron instead of a regular grid.\n"
        << "                        Aliases: --single-tetrahedron-cage, --bounding-tet-cage.\n"
        << "                        This bypasses grid construction, empty-tet culling, and compaction.\n"
        << "  --single-tet-method MODE\n"
        << "                        Bounding method: sphere, pca, or optimize. Default: optimize.\n"
        << "  --single-tet-min-y-face\n"
        << "                        Put one tet face exactly in the horizontal plane at the\n"
        << "                        active input geometry's minimum Y coordinate.\n"
        << "  --single-tet-no-shrink\n"
        << "                        Disable optional vertex shrink. This is already the default.\n"
        << "  --single-tet-shrink-vertices\n"
        << "                        Enable optional vertex shrink. With --single-tet-min-y-face,\n"
        << "                        the horizontal base plane remains fixed. Off by default.\n"
        << "  --single-tet-shrink-passes N\n"
        << "                        Number of shrink passes. Default: 3.\n"
        << "  --single-tet-containment-tolerance F\n"
        << "                        Absolute source-vertex inside-test tolerance. Default: 1e-8.\n"
        << "  --threads N           API/app worker threads. 0=auto, 1=single-threaded. Default: 0\n"
        << "  --deform-parallelism MODE\n"
        << "                        Keyframe deformation scheduling: vertices or keyframes.\n"
        << "                        vertices = sequential keyframes, parallel cage vertices.\n"
        << "                        keyframes = parallel keyframes, one deformation/refinement thread per keyframe.\n"
        << "                        Default: vertices normally. In refinement mode, the\n"
        << "                        automatic choice is keyframes only when the number of\n"
        << "                        later keyframes is at least the logical thread count.\n"
        << "                        Aliases: --deform-parallelization MODE,\n"
        << "                        --refine-parallelism MODE, --opt-parallelism MODE.\n"
        << "  --parallelize-keyframes\n"
        << "                        Shortcut for --deform-parallelism keyframes. Aliases:\n"
        << "                        --optimize-keyframes-in-parallel, --refine-keyframes-in-parallel.\n"
        << "  --parallelize-vertices\n"
        << "                        Shortcut for --deform-parallelism vertices.\n"
        << "  --refine-cage-keyframes\n"
        << "                        Refine binding-mode cage keyframes with embedded clipped\n"
        << "                        surface samples and source-triangle correspondences.\n"
        << "                        Aliases: --optimize-cage-sequence, --optimize-cages,\n"
        << "                        --optimise-cages. Unless explicitly overridden, the\n"
        << "                        sample app chooses vertex- or keyframe-parallel\n"
        << "                        scheduling from the keyframe/thread-count ratio.\n"
        << "  --write-starting-cages\n"
        << "                        In refinement mode, also write the starting cage\n"
        << "                        for each keyframe as <stem>_starting_tet_cage.obj.\n"
        << "                        Aliases: --write-initial-cages, --write-binding-cages,\n"
        << "                        --write-refinement-start-cages.\n"
        << "  --print-reconstruction-error\n"
        << "                        Print per-cage reconstruction error to the console. This is\n"
        << "                        enabled by default for source/deformed/optimized cages.\n"
        << "  --no-print-reconstruction-error\n"
        << "                        Disable the console reconstruction error report. CSV output,\n"
        << "                        if requested, is still written.\n"
        << "  --write-reconstruction-distance-stats\n"
        << "                        Write a CSV report with min/avg/max/RMS/MSE distances from\n"
        << "                        embedded tet-barycentric reconstructions to their linked\n"
        << "                        full-mesh keyframe positions.\n"
        << "  --reconstruction-distance-stats FILE\n"
        << "                        Same as --write-reconstruction-distance-stats, but choose\n"
        << "                        the CSV path explicitly. Aliases: --distance-stats FILE,\n"
        << "                        --reconstruction-error-stats FILE.\n"
        << "  --write-per-tet-reconstruction-errors\n"
        << "                        Rewrites the frame-0 tet cage OBJ with custom `te`\n"
        << "                        records containing per-tet reconstruction errors\n"
        << "                        aggregated over the final output cage keyframes.\n"
        << "                        Also accepted: --write-per-tet-deformation-errors,\n"
        << "                        --write-per-tet-errors, --write-tet-error-records.\n"
        << "  --adaptive-refine-cage-keyframes\n"
        << "                        Error-driven cage generation pass. Measures per-tet keyframe\n"
        << "                        reconstruction error, locally splits high-error tets, and\n"
        << "                        rebuilds bindings before final outputs.\n"
        << "  --adaptive-refine-passes N\n"
        << "                        Maximum adaptive local refinement passes. Enables the mode.\n"
        << "  --target-reconstruction-rms F / --target-reconstruction-max F\n"
        << "                        Stop adaptive refinement once aggregated RMS/max error is\n"
        << "                        below the requested object-unit threshold.\n"
        << "  --adaptive-refine-top-fraction F\n"
        << "                        Fraction of high-error tets to split per pass. Default: 0.10.\n"
        << "  --adaptive-refine-max-tets N\n"
        << "                        Optional cap on split tets per adaptive pass. 0=no cap.\n"
        << "  --separate-deforming-regions\n"
        << "                        Detect locally disconnected source patches with incompatible\n"
        << "                        keyframe motion, refine mixed tets, and split unsupported\n"
        << "                        shared cage stars before deferred compaction and bindings.\n"
        << "                        Requires at least one matching-topology keyframe.\n"
        << "  --region-separation-max-passes N\n"
        << "                        Maximum mixed-tet refinement passes. Default: 6.\n"
        << "  --region-separation-min-edge F\n"
        << "                        Smallest edge eligible for separation refinement. 0=auto.\n"
        << "  --region-separation-motion-threshold F\n"
        << "                        Relative-motion incompatibility threshold in object units. 0=auto.\n"
        << "  --region-separation-feature-overlap F\n"
        << "                        Shared feature-weight overlap threshold in [0,1]. Default: 0.2.\n"
        << "                        The keyframe builder has no feature weights; the setting is\n"
        << "                        accepted for shared CLI/API parity with the skinned builder.\n"
        << "  --region-separation-min-area-fraction F\n"
        << "                        Ignore clipped patch slivers below this fraction in [0,1]. Default: 0.01.\n"
        << "  --region-separation-source-weld-tolerance F\n"
        << "                        Reference-position tolerance for welding source seams. 0=auto.\n"
        << "  --region-separation-source-weld-motion-tolerance F\n"
        << "                        Trajectory tolerance for welding source seams. 0=auto.\n"
        << "  --region-separation-max-motion-samples N\n"
        << "                        Maximum evenly distributed poses, including the reference pose.\n"
        << "                        0=all; a nonzero value must be at least 2. Default: 16.\n"
        << "                        Advanced region-separation options configure values only;\n"
        << "                        use --separate-deforming-regions to enable the topology pass.\n"
        << "  --write-animated-tet-quality-stats / --animated-tet-quality-stats FILE\n"
        << "                        Write CSV diagnostics for signed volume, volume ratio,\n"
        << "                        inverted tets, and shape quality over cage keyframes.\n"
        << "  --compact-cage\n"
        << "                        Run optional frame-0 cage compaction after empty-tet\n"
        << "                        culling and before bindings/final clipping. Aliases:\n"
        << "                        --shrink-cage, --compact-free-cage-vertices.\n"
        << "  --cage-compaction-mode MODE\n"
        << "                        Candidate mode: conservative-contact, boundary,\n"
        << "                        boundary-split, or boundary-vertex-edge-split.\n"
        << "                        Alias: --free-vertex-compaction-candidate-mode MODE.\n"
        << "  --cage-compaction-padding F\n"
        << "                        Scratch occupied-bounds padding in object units. 0=auto.\n"
        << "                        Alias: --free-vertex-compaction-padding F.\n"
        << "  --cage-compaction-max-move-fraction F\n"
        << "                        Per-axis move cap relative to mean tet edge. Default: 0.5\n"
        << "  --cage-compaction-min-volume-ratio F\n"
        << "                        Minimum affected-tet volume ratio. Default: 0.2\n"
        << "  --cage-compaction-min-altitude-ratio F\n"
        << "                        Minimum min-altitude/max-edge quality. Default: 1e-4\n"
        << "  --cage-compaction-containment-epsilon F\n"
        << "                        Scratch-vertex containment slack. 0=auto.\n"
        << "  --cage-compaction-area-tolerance F\n"
        << "                        No-new-clipped-area tolerance. 0=auto.\n"
        << "  --cage-compaction-iterations N\n"
        << "                        Binary-search iterations per proposed move. Default: 18\n"
        << "  --write-pre-compaction-cage\n"
        << "                        With --compact-cage, write the post-cull/pre-shrink cage\n"
        << "                        as <stem>_pre_compaction_tet_cage.obj.\n"
        << "  --pre-compaction-cage FILE\n"
        << "                        Choose the pre-compaction cage OBJ path explicitly.\n"
        << "  --optimizer MODE      Cage optimizer: adamw, adam, or sgd-momentum. Default: adamw\n"
        << "                        Alias: --opt-optimizer MODE.\n"
        << "  --optimizer-backend MODE\n"
        << "                        Refinement backend: cpu or d3d12. Default: cpu.\n"
        << "                        d3d12 uses the optional D3D12_GPU_SUPPORT compute backend.\n"
        << "                        Aliases: --opt-backend, --optimizer-device, --gpu-optimizer.\n"
        << "  --prioritize-high-error-tets\n"
        << "                        Optional CPU/GPU mini-batch mode that mixes uniform\n"
        << "                        samples with samples drawn from high-error tets.\n"
        << "                        Use the --gpu-* alias to also force the D3D12 backend.\n"
        << "  --priority-refresh-interval N\n"
        << "                        Rebuild high-error-tet batches every N iterations. Default: 50.\n"
        << "                        Use 0 to prioritize only from the initial binding cage.\n"
        << "                        CPU priority scoring uses --threads; D3D12 priority\n"
        << "                        refreshes also read back the current GPU cage.\n"
        << "  --priority-uniform-fraction F\n"
        << "                        Uniform fraction in each priority batch. Default: 0.3\n"
        << "  --priority-alpha F\n"
        << "                        Error exponent for high-error tet priorities. Default: 0.75\n"
        << "  --priority-sample-count-power F\n"
        << "                        Sample-count exponent in tet priority score. Default: 0.5\n"
        << "  --gpu-best-cage-check-interval N\n"
        << "                        D3D12 backend full-data-error check interval. Default: 10\n"
        << "  --gpu-batch-size N  D3D12 backend mini-batch size. 0=full batch. Default: 65536\n"
        << "                        Uses compact atomics-free mini-batch sample lists and\n"
        << "                        256-record influence tiles prepared once and reused. Aliases:\n"
        << "                        --gpu-minibatch-size, --gpu-mini-batch-size.\n"
        << "  --gpu-full-batch    Shortcut for --gpu-batch-size 0.\n"
        << "  --gpu-prioritize-high-error-tets\n"
        << "                        Alias for --prioritize-high-error-tets that also selects\n"
        << "                        --optimizer-backend d3d12.\n"
        << "  --gpu-priority-refresh-interval N\n"
        << "  --gpu-priority-uniform-fraction F\n"
        << "  --gpu-priority-alpha F\n"
        << "  --gpu-priority-sample-count-power F\n"
        << "                        D3D12-forcing aliases for the generic --priority-* options.\n"
        << "  --gpu-validate-final-loss-on-cpu\n"
        << "                        After GPU optimization, run an extra CPU final-loss pass\n"
        << "                        for validation. Slower; keep disabled for timing.\n"
        << "  --opt-iterations N    Optimization iterations per keyframe. Default: 500\n"
        << "  --opt-batch-size N    Embedded vertices per stochastic batch. 0=full batch. Default: 4096\n"
        << "  --opt-learning-rate F Relative optimizer learning rate. Default: 0.001\n"
        << "                        Effective step = F * target keyframe bounding-box diagonal.\n"
        << "                        Alias: --opt-relative-learning-rate F.\n"
        << "  --opt-absolute-learning-rate F\n"
        << "                        Use an absolute object-space optimizer step instead of\n"
        << "                        the default bounding-box-relative step.\n"
        << "  --opt-keep-best-cage / --opt-no-keep-best-cage\n"
        << "                        Return the best full-data-error cage seen during optimization\n"
        << "                        rather than the last stochastic iterate. Default: keep best.\n"
        << "  --opt-best-cage-check-interval N\n"
        << "                        Full-data error check interval for best-cage tracking. Default: 1\n"
        << "  --opt-beta1 F         Adam/AdamW beta1 or SGD momentum. Default: 0.9\n"
        << "  --opt-beta2 F         Adam/AdamW beta2. Default: 0.999\n"
        << "  --opt-epsilon F       Adam/AdamW epsilon. Default: 1e-8\n"
        << "  --opt-weight-decay F  AdamW displacement weight decay. Default: 0.0001\n"
        << "  --opt-data-weight F   Source-triangle correspondence data term weight. Default: 1\n"
        << "  --opt-anchor-weight F\n"
        << "                        Keep refined cage near starting cage. Default: 0.05\n"
        << "                        Also accepted: --opt-temporal-weight.\n"
        << "  --opt-edge-weight F   Preserve cage edge lengths. Default: 0.01\n"
        << "  --opt-volume-weight F Preserve signed tet volumes. Default: 0.01\n"
        << "  --opt-laplacian-weight F\n"
        << "                        Smooth neighboring cage displacements. Default: 0.01\n"
        << "  --opt-normal-weight F\n"
        << "                        Adds normal-aware scoring for adaptive tet selection.\n"
        << "                        The current Adam data gradient remains position-based. Default: 0\n"
        << "  --opt-least-squares-init\n"
        << "                        Run a block-Jacobi least-squares cage initializer before\n"
        << "                        Adam/AdamW refinement.\n"
        << "  --opt-ls-init-iterations N\n"
        << "                        Iterations for the least-squares initializer. Default: 8\n"
        << "  --opt-ls-anchor-weight F\n"
        << "                        Anchor weight used by the least-squares initializer. Default: 0.05\n"
        << "  --opt-propagate-unconstrained-vertices\n"
        << "                        Smooth displacement onto weak or unconstrained cage vertices\n"
        << "                        before Adam/AdamW refinement.\n"
        << "  --opt-unconstrained-iterations N\n"
        << "                        Laplacian propagation iterations. Default: 16\n"
        << "  --opt-gradient-clip-relative F\n"
        << "                        Clip per-vertex gradient length to F * bbox diagonal. Default: 0/off\n"
        << "  --opt-max-step-relative F\n"
        << "                        Clamp each per-iteration cage-vertex update to F * bbox diagonal. Default: 0/off\n"
        << "  --opt-random-seed N   Stochastic batch seed. Default: 1337\n"
        << "  --binding-mode MODE   Vertex binding frame for keyframe deformation: triangle or pca.\n"
        << "                        pca10 selects PCA with the default 10-vertex neighborhood.\n"
        << "                        Default when bindings are needed: triangle.\n"
        << "  --pca-neighbor-count N\n"
        << "                        Closest source vertices used by PCA bindings. Default: 10.\n"
        << "                        Minimum: 3. This option also enables PCA binding mode.\n"
        << "                        Aliases: --pca-neighbour-count, --pca-vertices, --pca-k.\n"
        << "  --pca-binding         Shortcut for --binding-mode pca.\n"
        << "  --pca10-binding       Shortcut for PCA with the default neighborhood size.\n"
        << "  --unit-normal         Use unit triangle normals. This is now the default.\n"
        << "                        Applies to triangle mode and PCA fallback bindings.\n"
        << "  --area-scaled-normal  Use the area-scaled cross-product normal basis.\n"
        << "                        Alias: --no-unit-normal.\n"
        << "  --all-tet-faces       Write all tet faces as OBJ f records, including internal faces.\n"
        << "  --keep-empty-tets     Disable clipping-based culling and keep the full regular grid.\n"
        << "\nTriangle exclusion (zero-based original source IDs):\n"
        << "  --exclude-triangles LIST\n"
        << "                        Exclude explicit source triangle IDs. LIST accepts\n"
        << "                        comma/semicolon/space separators and ranges, e.g. 2,7-10.\n"
        << "  --exclude-triangles-file FILE\n"
        << "                        Read triangle IDs/ranges from a text file; # starts comments.\n"
        << "  --exclude-vertices LIST\n"
        << "                        Select source vertices. A triangle is excluded only when all\n"
        << "                        three indexed corners are selected. Same LIST syntax.\n"
        << "  --exclude-vertices-file FILE\n"
        << "                        Read selected source vertex IDs/ranges from a text file.\n"
        << "  --write-triangle-exclusion-report\n"
        << "                        Write original-domain masks, roles, maps, and boundary edges.\n"
        << "  --triangle-exclusion-report FILE\n"
        << "                        Choose the exclusion report path and enable the report.\n"
        << "  --write-triangle-ownership-objs\n"
        << "                        Write compact tet-owned and caller-owned source OBJ subsets.\n"
        << "\nClipped mini-mesh geometry export:\n"
        << "  --write-clipped-tet-objs\n"
        << "                        Export one OBJ per final source mesh tet containing source\n"
        << "                        mesh triangles clipped to that tet's augmented planes.\n"
        << "  --write-combined-clipped-tet-obj\n"
        << "                        Export all non-empty per-tet clipped meshes into one OBJ,\n"
        << "                        with one colored material/object per tetrahedron.\n"
        << "  --combined-clipped-tet-obj FILE\n"
        << "                        Same as --write-combined-clipped-tet-obj, but choose\n"
        << "                        the combined OBJ path explicitly. A same-name .mtl is written.\n"
        << "  --clip-plane-offset D Outward distance for augmented clipping planes in object units.\n"
        << "                        Default: 2.5e-06. Supplying this option alone also enables\n"
        << "                        --write-clipped-tet-objs.\n"
        << "  --help                Show this help.\n\n"
        << "API note:\n"
        << "  Cage construction, triangle exclusion, binding, deformation, clipping,\n"
        << "  reconstruction diagnostics, and optimization live in include/TetCageAPI.h.\n"
        << "  Use TetCageAPI::buildCage(...) for cage construction.\n"
        << "  This CLI is only a file-I/O and workflow demonstration.\n\n"
        << "Output:\n"
        << "  <first_stem>_tet_cage.obj for the source mesh cage.\n"
        << "  <key_stem>_deformed_tet_cage.obj for each later keyframe in binding mode.\n"
        << "  <key_stem>_optimized_tet_cage.obj for each later keyframe in optimization mode.\n"
        << "  <key_stem>_starting_tet_cage.obj is written in refinement mode when requested.\n"
        << "  reconstruction_distance_stats.csv is written when distance stats are requested.\n"
        << "  cage_bindings.txt is written when later keyframes are supplied.\n"
        << "  <first_stem>_clipped_tets/tet_XXXXXX.obj files are written when requested.\n"
        << "  <first_stem>_clipped_tets_combined.obj/.mtl are written when requested.\n"
        << "  triangle_exclusion_report.txt and ownership OBJ subsets are optional.\n"
        << ""
        << "";
}

Options parseArgs(int argc, char** argv)
{
    Options opt;

    for (int i = 1; i < argc; ++i)
    {
        std::string a = argv[i];
        auto needValue = [&](const std::string& flag) -> std::string
        {
            if (i + 1 >= argc)
            {
                throw std::runtime_error("Missing value after " + flag);
            }
            return argv[++i];
        };

        if (a == "--help" || a == "-h")
        {
            printUsage(argv[0]);
            std::exit(0);
        }
        else if (a == "--out")
        {
            opt.outDir = needValue(a);
        }
        else if (a == "--cells")
        {
            if (i + 3 >= argc)
            {
                throw std::runtime_error("--cells requires NX NY NZ.");
            }
            opt.cellsX = parseIntStrict(argv[++i], "--cells NX");
            opt.cellsY = parseIntStrict(argv[++i], "--cells NY");
            opt.cellsZ = parseIntStrict(argv[++i], "--cells NZ");
            if (opt.cellsX < 1 || opt.cellsY < 1 || opt.cellsZ < 1)
            {
                throw std::runtime_error("--cells values must all be at least 1.");
            }
        }
        else if (a == "--padding")
        {
            opt.paddingFraction = parseDoubleStrict(needValue(a), a);
            if (opt.paddingFraction < 0.0)
            {
                throw std::runtime_error("--padding must be non-negative.");
            }
        }
        else if (a == "--threads")
        {
            opt.threadCount = parseIntStrict(needValue(a), a);
            if (opt.threadCount < 0)
            {
                throw std::runtime_error("--threads must be non-negative. Use 0 for automatic thread count.");
            }
        }
        else if (a == "--single-tet-cage" ||
                 a == "--single-tetrahedron-cage" ||
                 a == "--bounding-tet-cage" ||
                 a == "--bounding-tetrahedron-cage")
        {
            opt.singleTetCage = true;
        }
        else if (a == "--single-tet-method" ||
                 a == "--bounding-tet-method")
        {
            opt.singleTetMethod = parseSingleTetConstructionMethod(needValue(a));
            opt.singleTetCage = true;
        }
        else if (a == "--single-tet-min-y-face")
        {
            opt.singleTetMinYFace = true;
            opt.singleTetCage = true;
        }
        else if (a == "--single-tet-no-shrink" ||
                 a == "--single-tet-disable-shrink" ||
                 a == "--bounding-tet-no-shrink")
        {
            opt.singleTetShrink = false;
            opt.singleTetCage = true;
        }
        else if (a == "--single-tet-shrink-vertices" ||
                 a == "--bounding-tet-shrink-vertices")
        {
            opt.singleTetShrink = true;
            opt.singleTetCage = true;
        }
        else if (a == "--single-tet-shrink-passes" ||
                 a == "--bounding-tet-shrink-passes")
        {
            opt.singleTetShrinkPasses = parseIntStrict(needValue(a), a);
            if (opt.singleTetShrinkPasses < 1) throw std::runtime_error(a + " must be at least 1.");
            opt.singleTetCage = true;
        }
        else if (a == "--single-tet-containment-tolerance" ||
                 a == "--bounding-tet-containment-tolerance")
        {
            opt.singleTetContainmentTolerance = parseDoubleStrict(needValue(a), a);
            if (opt.singleTetContainmentTolerance < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.singleTetCage = true;
        }
        else if (a == "--deform-parallelism" ||
                 a == "--deform-parallelization" ||
                 a == "--refine-parallelism" ||
                 a == "--optimization-parallelism" ||
                 a == "--opt-parallelism")
        {
            opt.deformParallelism = parseDeformParallelism(needValue(a));
            opt.deformParallelismWasSet = true;
        }
        else if (a == "--parallelize-keyframes" ||
                 a == "--parallelise-keyframes" ||
                 a == "--optimize-keyframes-in-parallel" ||
                 a == "--optimise-keyframes-in-parallel" ||
                 a == "--refine-keyframes-in-parallel")
        {
            opt.deformParallelism = DeformParallelism::Keyframes;
            opt.deformParallelismWasSet = true;
        }
        else if (a == "--parallelize-vertices" || a == "--parallelise-vertices")
        {
            opt.deformParallelism = DeformParallelism::CageVertices;
            opt.deformParallelismWasSet = true;
        }
        else if (a == "--optimize-cage-sequence" ||
                 a == "--optimise-cage-sequence" ||
                 a == "--refine-cage-keyframes" ||
                 a == "--refine-cage-sequence" ||
                 a == "--optimize-cages" ||
                 a == "--optimise-cages")
        {
            opt.refineCageKeyframes = true;
        }
        else if (a == "--write-refinement-start-cages" ||
                 a == "--write-optimization-start-cages" ||
                 a == "--write-binding-start-cages")
        {
            opt.writeStartingCages = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--write-starting-cages" ||
                 a == "--write-initial-cages" ||
                 a == "--write-binding-cages")
        {
            opt.writeStartingCages = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--print-reconstruction-error" ||
                 a == "--print-reconstruction-distance-stats")
        {
            opt.printReconstructionDistanceStats = true;
        }
        else if (a == "--no-print-reconstruction-error" ||
                 a == "--no-reconstruction-error-print" ||
                 a == "--no-print-reconstruction-distance-stats")
        {
            opt.printReconstructionDistanceStats = false;
        }
        else if (a == "--write-reconstruction-distance-stats" ||
                 a == "--write-reconstruction-error-stats" ||
                 a == "--write-distance-stats")
        {
            opt.writeReconstructionDistanceStats = true;
        }
        else if (a == "--reconstruction-distance-stats" ||
                 a == "--reconstruction-error-stats" ||
                 a == "--distance-stats")
        {
            opt.reconstructionDistanceStatsPath = needValue(a);
            opt.writeReconstructionDistanceStats = true;
        }
        else if (a == "--write-per-tet-reconstruction-errors" ||
                 a == "--write-per-tet-deformation-errors" ||
                 a == "--write-per-tet-errors" ||
                 a == "--write-tet-error-records" ||
                 a == "--write-per-tet-error-records" ||
                 a == "--annotate-source-cage-with-tet-errors")
        {
            opt.writePerTetReconstructionErrors = true;
        }
        else if (a == "--adaptive-refine-cage-keyframes" ||
                 a == "--adaptive-cage-refinement" ||
                 a == "--error-driven-cage-refinement")
        {
            opt.adaptiveRefineCageKeyframes = true;
            if (opt.adaptiveRefinePasses <= 0) opt.adaptiveRefinePasses = 1;
        }
        else if (a == "--adaptive-refine-passes" || a == "--max-adaptive-refinement-passes")
        {
            opt.adaptiveRefinePasses = parseIntStrict(needValue(a), a);
            if (opt.adaptiveRefinePasses < 0) throw std::runtime_error(a + " must be non-negative.");
            opt.adaptiveRefineCageKeyframes = opt.adaptiveRefinePasses > 0;
        }
        else if (a == "--target-reconstruction-rms")
        {
            opt.targetReconstructionRms = parseDoubleStrict(needValue(a), a);
            if (opt.targetReconstructionRms < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.adaptiveRefineCageKeyframes = true;
            if (opt.adaptiveRefinePasses <= 0) opt.adaptiveRefinePasses = 1;
        }
        else if (a == "--target-reconstruction-max")
        {
            opt.targetReconstructionMax = parseDoubleStrict(needValue(a), a);
            if (opt.targetReconstructionMax < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.adaptiveRefineCageKeyframes = true;
            if (opt.adaptiveRefinePasses <= 0) opt.adaptiveRefinePasses = 1;
        }
        else if (a == "--adaptive-refine-top-fraction")
        {
            opt.adaptiveRefineTopFraction = parseDoubleStrict(needValue(a), a);
            if (opt.adaptiveRefineTopFraction < 0.0 || opt.adaptiveRefineTopFraction > 1.0) throw std::runtime_error(a + " must be in [0, 1].");
            opt.adaptiveRefineCageKeyframes = true;
            if (opt.adaptiveRefinePasses <= 0) opt.adaptiveRefinePasses = 1;
        }
        else if (a == "--adaptive-refine-max-tets")
        {
            opt.adaptiveRefineMaxTets = parseIntStrict(needValue(a), a);
            if (opt.adaptiveRefineMaxTets < 0) throw std::runtime_error(a + " must be non-negative. Use 0 for no cap.");
            opt.adaptiveRefineCageKeyframes = true;
            if (opt.adaptiveRefinePasses <= 0) opt.adaptiveRefinePasses = 1;
        }
        else if (a == "--separate-deforming-regions")
        {
            opt.deformationRegionSeparation.enabled = true;
        }
        else if (a == "--region-separation-max-passes")
        {
            opt.deformationRegionSeparation.maxRefinementPasses = parseIntStrict(needValue(a), a);
            if (opt.deformationRegionSeparation.maxRefinementPasses < 0)
            {
                throw std::runtime_error(a + " must be non-negative.");
            }
        }
        else if (a == "--region-separation-min-edge")
        {
            opt.deformationRegionSeparation.minEdgeLength = parseDoubleStrict(needValue(a), a);
            if (!std::isfinite(opt.deformationRegionSeparation.minEdgeLength) ||
                opt.deformationRegionSeparation.minEdgeLength < 0.0)
            {
                throw std::runtime_error(a + " must be a finite non-negative number. Use 0 for automatic selection.");
            }
        }
        else if (a == "--region-separation-motion-threshold")
        {
            opt.deformationRegionSeparation.motionThreshold = parseDoubleStrict(needValue(a), a);
            if (!std::isfinite(opt.deformationRegionSeparation.motionThreshold) ||
                opt.deformationRegionSeparation.motionThreshold < 0.0)
            {
                throw std::runtime_error(a + " must be a finite non-negative number. Use 0 for automatic selection.");
            }
        }
        else if (a == "--region-separation-feature-overlap")
        {
            opt.deformationRegionSeparation.featureOverlapThreshold = parseDoubleStrict(needValue(a), a);
            if (!std::isfinite(opt.deformationRegionSeparation.featureOverlapThreshold) ||
                opt.deformationRegionSeparation.featureOverlapThreshold < 0.0 ||
                opt.deformationRegionSeparation.featureOverlapThreshold > 1.0)
            {
                throw std::runtime_error(a + " must be a finite number in [0, 1].");
            }
        }
        else if (a == "--region-separation-min-area-fraction")
        {
            opt.deformationRegionSeparation.minPatchAreaFraction = parseDoubleStrict(needValue(a), a);
            if (!std::isfinite(opt.deformationRegionSeparation.minPatchAreaFraction) ||
                opt.deformationRegionSeparation.minPatchAreaFraction < 0.0 ||
                opt.deformationRegionSeparation.minPatchAreaFraction > 1.0)
            {
                throw std::runtime_error(a + " must be a finite number in [0, 1].");
            }
        }
        else if (a == "--region-separation-source-weld-tolerance")
        {
            opt.deformationRegionSeparation.sourceWeldTolerance = parseDoubleStrict(needValue(a), a);
            if (!std::isfinite(opt.deformationRegionSeparation.sourceWeldTolerance) ||
                opt.deformationRegionSeparation.sourceWeldTolerance < 0.0)
            {
                throw std::runtime_error(a + " must be a finite non-negative number. Use 0 for automatic selection.");
            }
        }
        else if (a == "--region-separation-source-weld-motion-tolerance")
        {
            opt.deformationRegionSeparation.sourceWeldMotionTolerance = parseDoubleStrict(needValue(a), a);
            if (!std::isfinite(opt.deformationRegionSeparation.sourceWeldMotionTolerance) ||
                opt.deformationRegionSeparation.sourceWeldMotionTolerance < 0.0)
            {
                throw std::runtime_error(a + " must be a finite non-negative number. Use 0 for automatic selection.");
            }
        }
        else if (a == "--region-separation-max-motion-samples")
        {
            opt.deformationRegionSeparation.maxMotionSamples = parseIntStrict(needValue(a), a);
            if (opt.deformationRegionSeparation.maxMotionSamples < 0)
            {
                throw std::runtime_error(a + " must be non-negative. Use 0 to sample every supplied pose.");
            }
            if (opt.deformationRegionSeparation.maxMotionSamples == 1)
            {
                throw std::runtime_error(a + " must be 0 (all poses) or at least 2 so the reference and an animated pose can both be sampled.");
            }
        }
        else if (a == "--write-animated-tet-quality-stats")
        {
            opt.writeAnimatedTetQualityStats = true;
        }
        else if (a == "--animated-tet-quality-stats")
        {
            opt.animatedTetQualityStatsPath = needValue(a);
            opt.writeAnimatedTetQualityStats = true;
        }
        else if (a == "--compact-cage" ||
                 a == "--shrink-cage" ||
                 a == "--compact-free-cage-vertices" ||
                 a == "--compact-free-vertices")
        {
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-mode" ||
                 a == "--free-vertex-compaction-candidate-mode")
        {
            opt.compactionMode = parseCompactionMode(needValue(a));
            opt.compactCage = true;
        }
        else if (a == "--free-vertex-compaction-split-vertex-stars")
        {
            opt.compactionMode = TetCageAPI::CompactionCandidateMode::BoundarySplit;
            opt.compactCage = true;
        }
        else if (a == "--free-vertex-compaction-split-edge-stars" ||
                 a == "--free-vertex-compaction-split-vertex-and-edge-stars")
        {
            opt.compactionMode = TetCageAPI::CompactionCandidateMode::BoundaryVertexEdgeSplit;
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-padding" || a == "--free-vertex-compaction-padding")
        {
            opt.compactionPadding = parseDoubleStrict(needValue(a), a);
            if (opt.compactionPadding < 0.0) throw std::runtime_error(a + " must be non-negative. Use 0 for automatic padding.");
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-max-move-fraction" || a == "--free-vertex-compaction-max-move-fraction")
        {
            opt.compactionMaxMoveFraction = parseDoubleStrict(needValue(a), a);
            if (opt.compactionMaxMoveFraction < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-min-volume-ratio" || a == "--free-vertex-compaction-min-volume-ratio")
        {
            opt.compactionMinVolumeRatio = parseDoubleStrict(needValue(a), a);
            if (opt.compactionMinVolumeRatio < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-min-altitude-ratio" || a == "--free-vertex-compaction-min-altitude-ratio")
        {
            opt.compactionMinAltitudeRatio = parseDoubleStrict(needValue(a), a);
            if (opt.compactionMinAltitudeRatio < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-containment-epsilon" || a == "--free-vertex-compaction-containment-epsilon")
        {
            opt.compactionContainmentEpsilon = parseDoubleStrict(needValue(a), a);
            if (opt.compactionContainmentEpsilon < 0.0) throw std::runtime_error(a + " must be non-negative. Use 0 for automatic tolerance.");
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-area-tolerance" ||
                 a == "--cage-compaction-area-gain-tolerance" ||
                 a == "--free-vertex-compaction-area-tolerance")
        {
            opt.compactionAreaTolerance = parseDoubleStrict(needValue(a), a);
            if (opt.compactionAreaTolerance < 0.0) throw std::runtime_error(a + " must be non-negative. Use 0 for automatic tolerance.");
            opt.compactCage = true;
        }
        else if (a == "--cage-compaction-iterations" ||
                 a == "--free-vertex-compaction-iterations")
        {
            opt.compactionIterations = parseIntStrict(needValue(a), a);
            if (opt.compactionIterations < 1) throw std::runtime_error(a + " must be at least 1.");
            opt.compactCage = true;
        }
        else if (a == "--write-pre-compaction-cage")
        {
            opt.writePreCompactionCage = true;
            opt.compactCage = true;
        }
        else if (a == "--pre-compaction-cage")
        {
            opt.preCompactionCagePath = needValue(a);
            opt.writePreCompactionCage = true;
            opt.compactCage = true;
        }
        else if (a == "--optimizer" || a == "--opt-optimizer")
        {
            opt.optOptimizer = parseOptimizerType(needValue(a));
            opt.refineCageKeyframes = true;
        }
        else if (a == "--optimizer-backend" ||
                 a == "--opt-backend" ||
                 a == "--optimizer-device")
        {
            opt.optimizerBackend = parseOptimizerBackend(needValue(a));
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-optimizer" || a == "--d3d12-optimizer")
        {
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--prioritize-high-error-tets" ||
                 a == "--prioritise-high-error-tets" ||
                 a == "--priority-batches" ||
                 a == "--high-error-tet-batches")
        {
            opt.gpuPrioritizeHighErrorTets = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--priority-refresh-interval")
        {
            opt.gpuPriorityRefreshInterval = parseIntStrict(needValue(a), a);
            if (opt.gpuPriorityRefreshInterval < 0) throw std::runtime_error(a + " must be non-negative. Use 0 for initial-only priority batches.");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--priority-uniform-fraction")
        {
            opt.gpuPriorityUniformFraction = parseDoubleStrict(needValue(a), a);
            if (opt.gpuPriorityUniformFraction < 0.0 || opt.gpuPriorityUniformFraction > 1.0) throw std::runtime_error(a + " must be in [0, 1].");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--priority-alpha")
        {
            opt.gpuPriorityAlpha = parseDoubleStrict(needValue(a), a);
            if (opt.gpuPriorityAlpha < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--priority-sample-count-power")
        {
            opt.gpuPrioritySampleCountPower = parseDoubleStrict(needValue(a), a);
            if (opt.gpuPrioritySampleCountPower < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--cpu-optimizer")
        {
            opt.optimizerBackend = OptimizerBackend::Cpu;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-best-cage-check-interval")
        {
            opt.gpuBestCageCheckInterval = parseIntStrict(needValue(a), a);
            if (opt.gpuBestCageCheckInterval <= 0) throw std::runtime_error(a + " must be positive.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-batch-size" ||
                 a == "--gpu-minibatch-size" ||
                 a == "--gpu-mini-batch-size")
        {
            opt.gpuBatchSize = parseIntStrict(needValue(a), a);
            if (opt.gpuBatchSize < 0) throw std::runtime_error(a + " must be non-negative. Use 0 for full-batch.");
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-full-batch")
        {
            opt.gpuBatchSize = 0;
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-prioritize-high-error-tets" ||
                 a == "--gpu-prioritise-high-error-tets" ||
                 a == "--gpu-priority-batches" ||
                 a == "--gpu-high-error-tet-batches")
        {
            opt.gpuPrioritizeHighErrorTets = true;
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-priority-refresh-interval")
        {
            opt.gpuPriorityRefreshInterval = parseIntStrict(needValue(a), a);
            if (opt.gpuPriorityRefreshInterval < 0) throw std::runtime_error(a + " must be non-negative. Use 0 for initial-only priority batches.");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-priority-uniform-fraction")
        {
            opt.gpuPriorityUniformFraction = parseDoubleStrict(needValue(a), a);
            if (opt.gpuPriorityUniformFraction < 0.0 || opt.gpuPriorityUniformFraction > 1.0) throw std::runtime_error(a + " must be in [0, 1].");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-priority-alpha")
        {
            opt.gpuPriorityAlpha = parseDoubleStrict(needValue(a), a);
            if (opt.gpuPriorityAlpha < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-priority-sample-count-power")
        {
            opt.gpuPrioritySampleCountPower = parseDoubleStrict(needValue(a), a);
            if (opt.gpuPrioritySampleCountPower < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.gpuPrioritizeHighErrorTets = true;
            opt.optimizerBackend = OptimizerBackend::D3D12;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--gpu-validate-final-loss-on-cpu")
        {
            opt.gpuValidateFinalLossOnCpu = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-iterations")
        {
            opt.optIterations = parseIntStrict(needValue(a), a);
            if (opt.optIterations < 0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-batch-size")
        {
            opt.optBatchSize = parseIntStrict(needValue(a), a);
            if (opt.optBatchSize < 0) throw std::runtime_error(a + " must be non-negative. Use 0 for full-batch.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-learning-rate" ||
                 a == "--opt-lr" ||
                 a == "--opt-relative-learning-rate" ||
                 a == "--opt-relative-lr")
        {
            opt.optLearningRate = parseDoubleStrict(needValue(a), a);
            if (opt.optLearningRate < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.optUseAbsoluteLearningRate = false;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-absolute-learning-rate" ||
                 a == "--opt-absolute-lr" ||
                 a == "--opt-learning-rate-absolute" ||
                 a == "--opt-lr-absolute")
        {
            opt.optAbsoluteLearningRate = parseDoubleStrict(needValue(a), a);
            if (opt.optAbsoluteLearningRate < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.optUseAbsoluteLearningRate = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-keep-best-cage")
        {
            opt.optKeepBestCage = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-no-keep-best-cage" ||
                 a == "--opt-no-best-cage" ||
                 a == "--opt-return-last-cage")
        {
            opt.optKeepBestCage = false;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-best-cage-check-interval")
        {
            opt.optBestCageCheckInterval = parseIntStrict(needValue(a), a);
            if (opt.optBestCageCheckInterval <= 0) throw std::runtime_error(a + " must be positive.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-beta1")
        {
            opt.optBeta1 = parseDoubleStrict(needValue(a), a);
            if (!(opt.optBeta1 >= 0.0 && opt.optBeta1 < 1.0)) throw std::runtime_error(a + " must be in [0, 1).");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-beta2")
        {
            opt.optBeta2 = parseDoubleStrict(needValue(a), a);
            if (!(opt.optBeta2 >= 0.0 && opt.optBeta2 < 1.0)) throw std::runtime_error(a + " must be in [0, 1).");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-epsilon")
        {
            opt.optEpsilon = parseDoubleStrict(needValue(a), a);
            if (!(opt.optEpsilon > 0.0)) throw std::runtime_error(a + " must be positive.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-weight-decay")
        {
            opt.optWeightDecay = parseDoubleStrict(needValue(a), a);
            if (opt.optWeightDecay < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-data-weight")
        {
            opt.optDataWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optDataWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-temporal-weight" || a == "--opt-anchor-weight")
        {
            opt.optAnchorWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optAnchorWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-edge-weight" || a == "--opt-edge-length-weight")
        {
            opt.optEdgeLengthWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optEdgeLengthWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-volume-weight")
        {
            opt.optVolumeWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optVolumeWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-laplacian-weight" || a == "--opt-smooth-weight")
        {
            opt.optLaplacianWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optLaplacianWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-normal-weight")
        {
            opt.optNormalWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optNormalWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-least-squares-init" || a == "--opt-ls-init")
        {
            opt.optLeastSquaresInitialization = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-ls-init-iterations" || a == "--opt-least-squares-iterations")
        {
            opt.optLeastSquaresIterations = parseIntStrict(needValue(a), a);
            if (opt.optLeastSquaresIterations < 0) throw std::runtime_error(a + " must be non-negative.");
            opt.optLeastSquaresInitialization = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-ls-anchor-weight" || a == "--opt-least-squares-anchor-weight")
        {
            opt.optLeastSquaresAnchorWeight = parseDoubleStrict(needValue(a), a);
            if (opt.optLeastSquaresAnchorWeight < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.optLeastSquaresInitialization = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-propagate-unconstrained-vertices")
        {
            opt.optPropagateUnconstrainedVertices = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-unconstrained-iterations")
        {
            opt.optUnconstrainedPropagationIterations = parseIntStrict(needValue(a), a);
            if (opt.optUnconstrainedPropagationIterations < 0) throw std::runtime_error(a + " must be non-negative.");
            opt.optPropagateUnconstrainedVertices = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-unconstrained-threshold")
        {
            opt.optUnconstrainedVertexThreshold = parseDoubleStrict(needValue(a), a);
            if (opt.optUnconstrainedVertexThreshold < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.optPropagateUnconstrainedVertices = true;
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-gradient-clip-relative")
        {
            opt.optGradientClipRelative = parseDoubleStrict(needValue(a), a);
            if (opt.optGradientClipRelative < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-max-step-relative")
        {
            opt.optMaxStepRelative = parseDoubleStrict(needValue(a), a);
            if (opt.optMaxStepRelative < 0.0) throw std::runtime_error(a + " must be non-negative.");
            opt.refineCageKeyframes = true;
        }
        else if (a == "--opt-random-seed" || a == "--opt-seed")
        {
            opt.optRandomSeed = parseUnsignedStrict(needValue(a), a);
            opt.refineCageKeyframes = true;
        }
        else if (a == "--binding-mode")
        {
            opt.bindingMode = parseBindingMode(needValue(a));
        }
        else if (a == "--pca-neighbor-count" ||
                 a == "--pca-neighbour-count" ||
                 a == "--pca-vertices" ||
                 a == "--pca-k")
        {
            opt.pcaNeighborCount = parseIntStrict(needValue(a), a);
            if (opt.pcaNeighborCount < 3)
            {
                throw std::runtime_error(a + " must be at least 3.");
            }
            opt.bindingMode = TetCageAPI::BindingMode::Pca;
        }
        else if (a == "--pca10-binding" || a == "--pca10" || a == "--pca-binding" || a == "--pca")
        {
            opt.bindingMode = TetCageAPI::BindingMode::Pca;
        }
        else if (a == "--unit-normal")
        {
            opt.unitNormal = true;
        }
        else if (a == "--area-scaled-normal" || a == "--no-unit-normal")
        {
            opt.unitNormal = false;
        }
        else if (a == "--all-tet-faces")
        {
            opt.allTetFaces = true;
        }
        else if (a == "--keep-empty-tets")
        {
            opt.keepEmptyTets = true;
        }
        else if (a == "--exclude-triangles" || a == "--exclude-triangle")
        {
            appendIndexSelectionSpec(
                needValue(a),
                a,
                opt.excludedSourceTriangleIndices);
        }
        else if (a == "--exclude-triangles-file" || a == "--exclude-triangle-file")
        {
            appendIndexSelectionFile(
                needValue(a),
                opt.excludedSourceTriangleIndices);
        }
        else if (a == "--exclude-vertices" || a == "--exclude-vertex")
        {
            appendIndexSelectionSpec(
                needValue(a),
                a,
                opt.excludedSourceVertexIndices);
        }
        else if (a == "--exclude-vertices-file" || a == "--exclude-vertex-file")
        {
            appendIndexSelectionFile(
                needValue(a),
                opt.excludedSourceVertexIndices);
        }
        else if (a == "--write-triangle-exclusion-report" ||
                 a == "--write-exclusion-report")
        {
            opt.writeTriangleExclusionReport = true;
        }
        else if (a == "--triangle-exclusion-report" || a == "--exclusion-report")
        {
            opt.triangleExclusionReportPath = needValue(a);
            opt.writeTriangleExclusionReport = true;
        }
        else if (a == "--write-triangle-ownership-objs" ||
                 a == "--write-exclusion-objs")
        {
            opt.writeTriangleOwnershipObjs = true;
        }
        else if (a == "--write-clipped-tet-objs" || a == "--export-clipped-tet-objs")
        {
            opt.writeClippedTetObjs = true;
        }
        else if (a == "--write-combined-clipped-tet-obj" ||
                 a == "--write-combined-clipped-tets-obj" ||
                 a == "--write-clipped-tets-combined")
        {
            opt.writeCombinedClippedTetObj = true;
        }
        else if (a == "--combined-clipped-tet-obj")
        {
            opt.combinedClippedTetObjPath = needValue(a);
            opt.writeCombinedClippedTetObj = true;
        }
        else if (a == "--clip-plane-offset")
        {
            opt.clipPlaneOffset = parseDoubleStrict(needValue(a), a);
            if (opt.clipPlaneOffset < 0.0)
            {
                throw std::runtime_error("--clip-plane-offset must be non-negative.");
            }
            opt.clipPlaneOffsetWasSet = true;
        }
        else if (!a.empty() && a[0] == '-')
        {
            throw std::runtime_error("Unknown option: " + a);
        }
        else
        {
            opt.inputs.emplace_back(a);
        }
    }

    if (opt.inputs.empty())
    {
        throw std::runtime_error("At least one OBJ file is required.");
    }

    sortAndUniqueIndices(opt.excludedSourceTriangleIndices);
    sortAndUniqueIndices(opt.excludedSourceVertexIndices);

    if (opt.refineCageKeyframes && opt.inputs.size() < 2u)
    {
        throw std::runtime_error("--optimize-cage-sequence / --refine-cage-keyframes requires a source OBJ and at least one later keyframe OBJ.");
    }
    if (opt.deformationRegionSeparation.enabled && opt.inputs.size() < 2u)
    {
        throw std::runtime_error("--separate-deforming-regions requires a source OBJ and at least one later matching-topology keyframe OBJ.");
    }
    if (opt.deformationRegionSeparation.enabled && opt.singleTetCage)
    {
        throw std::runtime_error("--separate-deforming-regions is incompatible with --single-tet-cage because one tetrahedron cannot represent a persistent separation interface.");
    }
    if (opt.deformationRegionSeparation.enabled && opt.keepEmptyTets)
    {
        throw std::runtime_error("--separate-deforming-regions is incompatible with --keep-empty-tets; the topology pass requires clipping-based empty-tet culling.");
    }

    // Refinement jobs are independent once the binding-mode starting cages
    // exist, so keyframe-parallel scheduling can be very effective for long
    // sequences. For short sequences, however, running one optimizer per
    // keyframe can leave many logical threads idle. The automatic heuristic
    // therefore keeps vertex-parallel processing when the number of later
    // keyframes is below the logical thread count, and switches to keyframe
    // parallelism only when there are enough independent keyframe jobs.
    if (opt.refineCageKeyframes && !opt.deformParallelismWasSet)
    {
        const std::size_t laterKeyframeCount = opt.inputs.size() - 1u;
        const int logicalThreads = logicalThreadCountForScheduling(opt.threadCount);
        opt.deformParallelism =
            (laterKeyframeCount < static_cast<std::size_t>(logicalThreads))
                ? DeformParallelism::CageVertices
                : DeformParallelism::Keyframes;
    }


    if (opt.clipPlaneOffsetWasSet && !opt.writeClippedTetObjs && !opt.writeCombinedClippedTetObj)
    {
        opt.writeClippedTetObjs = true;
    }

    return opt;
}

bool needsDeformationBindings(const Options& opt)
{
    return opt.inputs.size() > 1u;
}

bool needsCageOptimization(const Options& opt)
{
    return opt.refineCageKeyframes;
}

bool hasTriangleExclusion(const Options& opt)
{
    return !opt.excludedSourceTriangleIndices.empty() ||
        !opt.excludedSourceVertexIndices.empty();
}


bool needsClippedMeshes(const Options& opt)
{
    return opt.writeClippedTetObjs || opt.writeCombinedClippedTetObj;
}

TetCageAPI::CageBuildOptions makeCageBuildOptions(const Options& opt)
{
    TetCageAPI::CageBuildOptions out;
    out.initialGrid.cellsX = opt.cellsX;
    out.initialGrid.cellsY = opt.cellsY;
    out.initialGrid.cellsZ = opt.cellsZ;
    out.initialGrid.paddingFraction = opt.paddingFraction;
    out.threadCount = opt.threadCount;
    out.singleTet.enabled = opt.singleTetCage;
    out.singleTet.method = opt.singleTetMethod;
    out.singleTet.constrainBaseFaceToMinimumYPlane = opt.singleTetMinYFace;
    out.singleTet.shrinkToMeshVertices = opt.singleTetShrink;
    out.singleTet.shrinkPasses = opt.singleTetShrinkPasses;
    out.singleTet.containmentTolerance = opt.singleTetContainmentTolerance;
    out.keepEmptyTets = opt.keepEmptyTets;
    out.unitTriangleNormal = opt.unitNormal;
    out.bindingMode = opt.bindingMode;
    out.pcaNeighborCount = opt.pcaNeighborCount;
    out.buildBindings = needsDeformationBindings(opt);
    out.compaction.enabled = opt.compactCage && !opt.singleTetCage;
    out.compaction.candidateMode = opt.compactionMode;
    out.compaction.threadCount = opt.threadCount;
    out.compaction.occupiedBoundsPadding = static_cast<float>(opt.compactionPadding);
    out.compaction.maxMoveFraction = static_cast<float>(opt.compactionMaxMoveFraction);
    out.compaction.minVolumeRatio = static_cast<float>(opt.compactionMinVolumeRatio);
    out.compaction.minAltitudeRatio = static_cast<float>(opt.compactionMinAltitudeRatio);
    out.compaction.containmentEpsilon = static_cast<float>(opt.compactionContainmentEpsilon);
    out.compaction.areaGainTolerance = static_cast<float>(opt.compactionAreaTolerance);
    out.compaction.binarySearchIterations = opt.compactionIterations;
    out.compaction.storePreCompactionCage = opt.writePreCompactionCage;
    out.triangleExclusion.sourceTriangleIndices = opt.excludedSourceTriangleIndices;
    out.triangleExclusion.sourceVertexIndices = opt.excludedSourceVertexIndices;
    return out;
}

TetCageAPI::ClipOptions makeClipOptions(const Options& opt)
{
    TetCageAPI::ClipOptions out;
    out.outwardPlaneOffset = static_cast<float>(opt.clipPlaneOffset);
    out.includeEmptyTets = true;
    out.threadCount = opt.threadCount;
    return out;
}

TetCageAPI::DeformOptions makeDeformOptions(const Options& opt)
{
    TetCageAPI::DeformOptions out;
    out.unitTriangleNormal = opt.unitNormal;
    out.threadCount = opt.threadCount;
    return out;
}

TetCageAPI::CageOptimizationOptions makeCageOptimizationOptions(const Options& opt)
{
    TetCageAPI::CageOptimizationOptions out;
    out.iterations = opt.optIterations;
    out.batchSize = opt.optBatchSize;
    out.threadCount = opt.threadCount;
    out.optimizer = opt.optOptimizer;
    out.randomSeed = opt.optRandomSeed;
    out.learningRate = static_cast<float>(opt.optLearningRate);
    out.useAbsoluteLearningRate = opt.optUseAbsoluteLearningRate;
    out.absoluteLearningRate = static_cast<float>(opt.optAbsoluteLearningRate);
    out.beta1 = static_cast<float>(opt.optBeta1);
    out.beta2 = static_cast<float>(opt.optBeta2);
    out.epsilon = static_cast<float>(opt.optEpsilon);
    out.weightDecay = static_cast<float>(opt.optWeightDecay);
    out.dataWeight = static_cast<float>(opt.optDataWeight);
    out.anchorWeight = static_cast<float>(opt.optAnchorWeight);
    out.edgeLengthWeight = static_cast<float>(opt.optEdgeLengthWeight);
    out.volumeWeight = static_cast<float>(opt.optVolumeWeight);
    out.laplacianWeight = static_cast<float>(opt.optLaplacianWeight);
    out.keepBestCage = opt.optKeepBestCage;
    out.bestCageCheckInterval = opt.optBestCageCheckInterval;
    out.prioritizeHighErrorTets = opt.gpuPrioritizeHighErrorTets;
    out.priorityRefreshInterval = opt.gpuPriorityRefreshInterval;
    out.priorityUniformFraction = static_cast<float>(opt.gpuPriorityUniformFraction);
    out.priorityAlpha = static_cast<float>(opt.gpuPriorityAlpha);
    out.prioritySampleCountPower = static_cast<float>(opt.gpuPrioritySampleCountPower);
    out.normalWeight = static_cast<float>(opt.optNormalWeight);
    out.leastSquaresInitialization = opt.optLeastSquaresInitialization;
    out.leastSquaresInitializationIterations = opt.optLeastSquaresIterations;
    out.leastSquaresInitializationAnchorWeight = static_cast<float>(opt.optLeastSquaresAnchorWeight);
    out.propagateUnconstrainedVertices = opt.optPropagateUnconstrainedVertices;
    out.unconstrainedPropagationIterations = opt.optUnconstrainedPropagationIterations;
    out.unconstrainedVertexWeightThreshold = static_cast<float>(opt.optUnconstrainedVertexThreshold);
    out.gradientClipRelative = static_cast<float>(opt.optGradientClipRelative);
    out.maxStepRelative = static_cast<float>(opt.optMaxStepRelative);
    return out;
}

} // namespace tetcage_app
