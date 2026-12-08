// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

/*
Command-line parsing for the skinned sample app.

The parser maps user-facing modes onto the current grouped BuildOptions fields:
topology, direct-error refinement, cleanup, deformation-region separation,
compaction, skinning, optimization, diagnostics, and execution. It also owns
sample-only output and D3D12 adapter controls. Ordinary adaptive topology is
driven only by direct animated reconstruction error; the explicitly selected
skeleton presets use SkeletonAdaptive with explicit structural/quality policies. Advanced
flags never silently enable separation, compaction, or optimization.
*/

#include "pch.h"

#include "CommandLine.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace SampleCLI
{
namespace
{

double parseDoubleArg(int& i, int argc, char** argv)
{
    if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value after ") + argv[i]);
    return std::stod(argv[++i]);
}

int parseIntArg(int& i, int argc, char** argv)
{
    if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value after ") + argv[i]);
    return std::stoi(argv[++i]);
}

std::string parseStringArg(int& i, int argc, char** argv)
{
    if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value after ") + argv[i]);
    return argv[++i];
}

std::string lower(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c)
    {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

bool parseOnOffArg(int& i, int argc, char** argv)
{
    const std::string value = lower(parseStringArg(i, argc, argv));
    if (value == "on") return true;
    if (value == "off") return false;
    throw std::runtime_error("Expected on or off, got: " + value);
}

std::string trim(std::string value)
{
    const auto isSpace = [](unsigned char c) { return std::isspace(c) != 0; };
    const auto first = std::find_if_not(value.begin(), value.end(), isSpace);
    const auto last = std::find_if_not(value.rbegin(), value.rend(), isSpace).base();
    if (first >= last) return {};
    return std::string(first, last);
}

bool tryParseUnsigned32(const std::string& text, int base, std::uint32_t& value)
{
    if (text.empty() || text.front() == '-') return false;
    try
    {
        std::size_t consumed = 0;
        const unsigned long long parsed = std::stoull(text, &consumed, base);
        if (consumed != text.size() || parsed > std::numeric_limits<std::uint32_t>::max()) return false;
        value = static_cast<std::uint32_t>(parsed);
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

bool tryParseSigned32(const std::string& text, int base, std::int32_t& value)
{
    if (text.empty()) return false;
    try
    {
        std::size_t consumed = 0;
        const long long parsed = std::stoll(text, &consumed, base);
        if (consumed != text.size() ||
            parsed < std::numeric_limits<std::int32_t>::min() ||
            parsed > std::numeric_limits<std::int32_t>::max())
        {
            return false;
        }
        value = static_cast<std::int32_t>(parsed);
        return true;
    }
    catch (const std::exception&)
    {
        return false;
    }
}

bool tryParseLuid(const std::string& text, std::int32_t& highPart, std::uint32_t& lowPart)
{
    const std::size_t separator = text.find(':');
    if (separator == std::string::npos || text.find(':', separator + 1) != std::string::npos) return false;
    const std::string highText = text.substr(0, separator);
    const std::string lowText = text.substr(separator + 1);
    auto decimalOrHexBase = [](const std::string& component)
    {
        const std::size_t prefix = !component.empty() &&
            (component.front() == '+' || component.front() == '-') ? 1u : 0u;
        return component.size() >= prefix + 2u && component[prefix] == '0' &&
               (component[prefix + 1u] == 'x' || component[prefix + 1u] == 'X')
            ? 16
            : 10;
    };
    return tryParseSigned32(highText, decimalOrHexBase(highText), highPart) &&
           tryParseUnsigned32(lowText, decimalOrHexBase(lowText), lowPart);
}

SampleGpu::GpuAdapterSelector parseGpuAdapterSelectorArg(int& i, int argc, char** argv)
{
    const std::string original = trim(parseStringArg(i, argc, argv));
    if (original.empty()) throw std::runtime_error("--gpu-adapter requires a non-empty selector");

    SampleGpu::GpuAdapterSelector selector;
    const std::string folded = lower(original);
    if (folded.rfind("index:", 0) == 0)
    {
        if (!tryParseUnsigned32(original.substr(6), 10, selector.index))
            throw std::runtime_error("Invalid --gpu-adapter index. Use a non-negative zero-based decimal index.");
        selector.kind = SampleGpu::GpuAdapterSelectorKind::Index;
        return selector;
    }

    if (folded.rfind("luid:", 0) == 0)
    {
        if (!tryParseLuid(original.substr(5), selector.luidHighPart, selector.luidLowPart))
            throw std::runtime_error("Invalid --gpu-adapter LUID. Use luid:HIGH:LOW with decimal or 0x components.");
        selector.kind = SampleGpu::GpuAdapterSelectorKind::Luid;
        return selector;
    }

    if (folded.rfind("name:", 0) == 0)
    {
        selector.nameSubstring = trim(original.substr(5));
        if (selector.nameSubstring.empty())
            throw std::runtime_error("Invalid --gpu-adapter name. The name substring must not be empty.");
        selector.kind = SampleGpu::GpuAdapterSelectorKind::NameSubstring;
        return selector;
    }

    const bool decimalIndex = std::all_of(original.begin(), original.end(), [](unsigned char c)
    {
        return std::isdigit(c) != 0;
    });
    if (decimalIndex)
    {
        if (!tryParseUnsigned32(original, 10, selector.index))
            throw std::runtime_error("Invalid --gpu-adapter index. Use a non-negative zero-based decimal index.");
        selector.kind = SampleGpu::GpuAdapterSelectorKind::Index;
        return selector;
    }

    if (tryParseLuid(original, selector.luidHighPart, selector.luidLowPart))
    {
        selector.kind = SampleGpu::GpuAdapterSelectorKind::Luid;
        return selector;
    }

    selector.kind = SampleGpu::GpuAdapterSelectorKind::NameSubstring;
    selector.nameSubstring = original;
    return selector;
}

void appendIntListArg(int& i, int argc, char** argv, std::vector<int>& output)
{
    std::string text = parseStringArg(i, argc, argv);
    for (char& c : text)
    {
        if (c == ',' || c == ';') c = ' ';
    }

    std::size_t begin = 0;
    bool foundAny = false;
    while (begin < text.size())
    {
        while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) ++begin;
        if (begin >= text.size()) break;
        std::size_t end = begin;
        while (end < text.size() && !std::isspace(static_cast<unsigned char>(text[end]))) ++end;
        const std::string token = text.substr(begin, end - begin);
        std::size_t consumed = 0;
        const int value = std::stoi(token, &consumed);
        if (consumed != token.size()) throw std::runtime_error("Invalid integer list token: " + token);
        output.push_back(value);
        foundAny = true;
        begin = end;
    }
    if (!foundAny) throw std::runtime_error("Expected at least one integer in list argument");
}

SkinnedTetCageAPI::TetCageMode parseTetCageModeArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "adaptive") return SkinnedTetCageAPI::TetCageMode::Adaptive;
    if (mode == "skeleton-adaptive") return SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive;
    if (mode == "uniform" || mode == "coarse" || mode == "no-adaptive") return SkinnedTetCageAPI::TetCageMode::Uniform;
    if (mode == "single-tetrahedron" || mode == "single-tet" || mode == "single" || mode == "bounding-tet" || mode == "one-tet")
        return SkinnedTetCageAPI::TetCageMode::SingleTetrahedron;
    throw std::runtime_error("Unknown tet cage mode: " + mode + ". Use adaptive, uniform, single-tetrahedron, or skeleton-adaptive.");
}

TetCageAPI::SingleTetConstructionMethod parseSingleTetrahedronMethodArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "sphere" || mode == "fast") return TetCageAPI::SingleTetConstructionMethod::Sphere;
    if (mode == "pca" || mode == "principal") return TetCageAPI::SingleTetConstructionMethod::Pca;
    if (mode == "optimize" || mode == "optimized" || mode == "optimise" || mode == "search")
        return TetCageAPI::SingleTetConstructionMethod::Optimize;
    throw std::runtime_error("Unknown single-tetrahedron method: " + mode + ". Use sphere, pca, or optimize.");
}

TetCageAPI::CompactionCandidateMode parseFreeVertexCompactionCandidateModeArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "conservative-contact" || mode == "conservative" || mode == "contact")
        return TetCageAPI::CompactionCandidateMode::ConservativeContact;
    if (mode == "boundary" || mode == "surface")
        return TetCageAPI::CompactionCandidateMode::Boundary;
    if (mode == "boundary-split" || mode == "vertex-star-split")
        return TetCageAPI::CompactionCandidateMode::BoundarySplit;
    if (mode == "boundary-vertex-edge-split" || mode == "boundary-edge-split" || mode == "vertex-edge-star-split" || mode == "edge-star-split")
        return TetCageAPI::CompactionCandidateMode::BoundaryVertexEdgeSplit;
    throw std::runtime_error(
        "Unknown free-vertex compaction candidate mode: " + mode +
        ". Use conservative-contact, boundary, boundary-split, or boundary-vertex-edge-split.");
}

SkinnedTetCageAPI::SkinningModel parseSkinningModelArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "linear-blend" || mode == "lbs" || mode == "linear" || mode == "matrix")
        return SkinnedTetCageAPI::SkinningModel::LinearBlendMatrices;
    if (mode == "dual-quaternion" || mode == "dual-quat" || mode == "dqs" || mode == "dq")
        return SkinnedTetCageAPI::SkinningModel::DualQuaternionRigid;
    if (mode == "dual-quaternion-uniform-scale" || mode == "dqs-uniform-scale")
        return SkinnedTetCageAPI::SkinningModel::DualQuaternionUniformScale;
    throw std::runtime_error("Unknown skinning model: " + mode + ". Use linear-blend, dual-quaternion or dual-quaternion-uniform-scale.");
}

SkinnedTetCageAPI::SkinningInitializationMode parseSkinningInitializationModeArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "nearest" || mode == "nearest-source" || mode == "closest")
        return SkinnedTetCageAPI::SkinningInitializationMode::NearestSource;
    if (mode == "lbs-barycentric-average" || mode == "barycentric-average" || mode == "barycentric" || mode == "paper-lbs" || mode == "paper")
        return SkinnedTetCageAPI::SkinningInitializationMode::LbsBarycentricAverage;
    throw std::runtime_error("Unknown skinning initialization mode: " + mode + ". Use nearest-source or lbs-barycentric-average.");
}

int parseSkeletonCageLodArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "0" || mode == "full" || mode == "full-skeleton") return 0;
    if (mode == "1" || mode == "finger-chain" || mode == "finger-chains" ||
        mode == "proximal-fingers") return 1;
    if (mode == "2" || mode == "major" || mode == "major-bones" ||
        mode == "hands") return 2;
    throw std::runtime_error(
        "Unknown cage LOD: " + mode +
        ". Use full (0), finger-chain (1), or major-bones (2).");
}

VertexErrorMode parseVertexErrorModeArg(int& i, int argc, char** argv)
{
    const std::string mode = lower(parseStringArg(i, argc, argv));
    if (mode == "max" || mode == "maximum" || mode == "worst") return VertexErrorMode::Maximum;
    if (mode == "rms" || mode == "root-mean-square") return VertexErrorMode::Rms;
    throw std::runtime_error("Unknown vertex error mode: " + mode + ". Use max or rms.");
}

void requireFiniteNonNegative(double value, const char* option)
{
    if (!std::isfinite(value) || value < 0.0)
        throw std::runtime_error(std::string(option) + " must be finite and non-negative");
}

} // namespace

void printUsage()
{
    std::cout <<
        "Usage:\n"
        "  SkinnedTetCageBuilder.exe input.glb output.obj [options]\n"
        "  SkinnedTetCageBuilder.exe --list-gpu-adapters\n\n"
        "Default workflow: build a uniform 16 x 16 x 16 cage. Adaptive splitting,\n"
        "free-vertex compaction, and cage-weight optimization are disabled unless\n"
        "their corresponding options are supplied.\n\n"
        "Adaptive mode refines only from direct animated reconstruction error. For each\n"
        "tet and animation frame, the builder compares properly skinned source-surface\n"
        "samples with barycentric reconstruction from the four skinned tet vertices.\n"
        "The split score is the maximum, over frames, of area-weighted RMS distance.\n\n"
        "Skeleton construction uses the SkeletonAdaptive engine with explicit policies.\n\n"
        "Cage topology:\n"
        "  --tet-mode <adaptive|uniform|single-tetrahedron|skeleton-adaptive>  Default: uniform\n"
        "  --skeleton-control-cells <n>          Uniform control cube resolution; default 32\n"
        "  --skeleton-root-cells <n>             Adaptive root cube resolution; default 4\n"
        "  --skeleton-max-depth <n>              Criterion bisection depth; default 24\n"
        "  --skeleton-max-tets <n>               Full-volume/control cell limit; default 1000000\n"
        "  --skeleton-mean-error-percent <x>     Mean sample distance as % of rest diagonal; default 0.5\n"
        "  --skeleton-max-sample-distance <x>    Maximum sample distance; 0 uses control maximum\n"
        "  --skeleton-binding-neighbors <n>      Source-point neighbors; default 8, independent of bone count\n"
        "  --skeleton-padding <fraction>         Cube padding relative to largest span; default 0.05\n"
        "  --skeleton-domain-separation <on|off> Hierarchy-based content refinement; default on\n"
        "  --skeleton-corner-cutting <on|off>     Safe coincident copies with confined binding; default on\n"
        "  --skeleton-domain-min-area-fraction <0..1>  Merge small adjacent bone domains; default 0.002\n"
        "  --skeleton-separation-chain-hops <n>  Independent beyond this chain distance; default 4\n"
        "  --skeleton-separation-fork-hops <n>   Independent across forks beyond this distance; default 2 (0 uses chain)\n"
        "  --skeleton-separation-min-cell-fraction <x>  Content size floor/control cell side; default 0.25\n"
        "  --skeleton-separation-split-budget <n>  Criterion split limit; 0 uses control occupied-tet count\n"
        "  --skeleton-cage-influences <n>        Cage slots; 0 uses max(8, source stride), default 0\n"
        "  --skeleton-initial-cage-influences <n> Fresh binding limit; 0 uses cage slots, repair may use all slots\n"
        "  --skeleton-repair-support <protected|cross-domain|automatic>  Default protected\n"
        "  --skeleton-penalty-levels <n>        Continuation levels 0..32; default 0 (disabled)\n"
        "  --skeleton-penalty-sweeps <n>        Sweeps per level; default 8\n"
        "  --skeleton-penalty-iterations <n>    Steps per corner; default 100\n"
        "  --skeleton-penalty-initial-weight <x> Positive initial penalty; default 1\n"
        "  --skeleton-penalty-area-floor <x>    Area floor fraction 0..1; default 0.03\n"
        "  --skeleton-penalty-normal-weight <x> Nonnegative conditioning weight; default 0\n"
        "  --skeleton-penalty-normal-target <x> Normal-floor multiplier 1..16; default 2\n"
        "  --skeleton-penalty-retain-checkpoint <on|off> Default on; final quality guards retained\n"
        "  --skeleton-fold-repair <on|off>       Sampled weights-only repair; default on\n"
        "  --skeleton-repair-iterations <n>      Descent sweep limit; default 64 (0 disables repair)\n"
        "  --skeleton-repair-volume-margin <x>  Signed-volume ratio target in (0,1]; default 0.05\n"
        "  --skeleton-repair-error-weight <x>   Area-weighted surface-error term; 0 disables it\n"
        "  --skeleton-repair-final-pass-iterations <n> Constrained LBS/DQS residual repair in allowed support; default 0\n"
        "  --skeleton-repair-polish-iterations <n> Bounded post-repair surface polish; default 14\n"
        "  --skeleton-repair-mode <name>        fold-only or error-aware-polish (default error-aware-polish)\n"
        "  --skeleton-repair-pose <index>       Add a repair pose index (repeatable; default all)\n"
        "  --skeleton-repair-component-cap <n>  Residual component corner limit; 0 uses max(64,NV/16)\n"
        "  --skeleton-require-positive-tets <on|off>  Reject unresolved sampled folds; default off\n"
        "  --skeleton-star-optimization <on|off> Fidelity fit after fold repair; default on\n"
        "  --skeleton-star-sweeps <n>           Colour sweeps; default 16 (0 disables fitting)\n"
        "  --skeleton-star-iterations <n>       LBS FISTA / nonlinear DQS steps; default 80\n"
        "  --skeleton-star-angle-weight <x>     Negative: hard guard, 0: off, positive: soft; default 1\n"
        "  --skeleton-normal-min-singular-value <x>  Normal-transport pose threshold; default 0.001\n"
        "  --skeleton-quality-policy <report|positive|normal|volume-shape>  Final sampled quality policy; default report\n"
        "  --skeleton-capture-unsafe-poses <on|off>  Include sparse tet/pose reasons; default off\n"
        "  --write-skeleton-quality <file.json>  Export quality and whole-triangle fallback recommendations\n"
        "  SkeletonAdaptive uses rest-space LBS or rigid DQS, independent capacities and optional CPU Adam.\n"
        "  Direct-skinning recommendations cover supplied poses; renderer fallback is caller-owned.\n"
        "  --adaptive-cage | --uniform-cage | --single-tet-cage\n"
        "  --cells NX NY NZ                      Exact initial grid cells along source-space X, Y, and Z; default 16 16 16\n"
        "  --padding <fraction>                   Padding on each side as a fraction of active-source diagonal; default 0.05\n"
        "  --levels <n>                           Maximum direct-error refinement passes; selects adaptive mode\n"
        "  --min-size <distance>                  0 = automatic minimum split edge; selects adaptive mode\n"
        "  --reconstruction-error-refine-threshold <distance>\n"
        "                                         0 = 0.25% of active-source diagonal; selects adaptive mode\n"
        "  --reconstruction-error-refine-percent <percent>\n"
        "      Adaptive or opted-in Uniform worst-frame per-tet RMS / bind-space diagonal.\n"
        "  --single-tet-method <sphere|pca|optimize>\n"
        "  --single-tet-min-y-face\n"
        "      Put one tet face exactly at the active input geometry's minimum Y.\n"
        "  --single-tet-shrink\n"
        "  --single-tet-shrink-passes <n>\n"
        "  --single-tet-containment-epsilon <x>\n"
        "  --cage-vertex-snap-radius <x>          0 = automatic\n"
        "  --disable-cage-vertex-snap\n"
        "  --degenerate-tet-volume6-epsilon <x>  0 = automatic\n\n"
        "Runtime sampling and SkeletonAdaptive quality:\n"
        "  --runtime-animation-substeps <n>      Subintervals per authored key interval; default 4\n"
        "  --runtime-uniform-samples <n>        Evenly spaced poses per clip; 0 keeps authored-key sampling\n"
        "  --runtime-pose-bank <path>           Exact original-bind matrix bank; no fitting-pose resampling\n"
        "  --write-runtime-pose-bank <path>     Export loaded matrices and pose times before bind preparation\n"
        "  --skeleton-runtime-min-volume-ratio <x>  Runtime signed-volume floor\n"
        "  --skeleton-runtime-min-shape <x>      Runtime abs(volume6)/maxEdge^3 floor\n"
        "  --skeleton-runtime-repair-passes <n>  Fixed-rest sampled quality repair passes; default 4\n"
        "  --skeleton-runtime-repair-blend <x>   Per-pass repair blend; default 0.5\n\n"
        "SkeletonAdaptive rest-space cage (off by default):\n"
        "  --skeleton-preset <adaptive|aware>   Both use SkeletonAdaptive; aware adds guarantees\n"
        "  --skeleton-coverage <none|dominant>\n"
        "  --skeleton-connectivity <unrestricted|vertex|face>\n"
        "  --skeleton-joint-continuity <contact|collars>\n"
        "  --skeleton-branch-separation <hierarchy|motion>\n"
        "  --allow-uncovered-dominant-bones  Permit a coarse cage to merge a source-dominant bone\n"
        "  --allow-disconnected-skeleton-cage  Permit more than one final vertex-connected domain\n"
        "  --allow-vertex-connected-skeleton-cage\n"
        "                                         Permit edge/vertex-only component stitching\n"
        "  --cage-lod <full|finger-chain|major-bones> (aliases: 0, 1, 2)\n"
        "                                         Merge small skeleton branches into ancestor cage domains\n"
        "  --skeleton-cage-lod-small-branch-area-fraction <0..1>\n"
        "                                         Unnamed-rig fallback; default 0.015\n"
        "  --skeleton-lod-direct-halo <n>       Face-neighbor direct-render guard; default 1\n"
        "  --skeleton-cage-preserve-bone <name|id>  Preserve a selected subtree; repeatable\n"
        "  --skeleton-cage-collapse-bone <name|id>  Collapse a selected subtree; repeatable\n"
        "  LOD 1 defaults: control/root/depth = 10/2/18; LOD 2 = 7/1/16.\n"
        "  Explicit adaptive construction controls override LOD profiles.\n"
        "  Skeleton construction uses rest geometry; feedback/search sample original motion.\n"
        "  The aware preset preserves dominant-bone coverage, source-continuation\n"
        "  collars, face connectivity and sampled runtime volume/shape floors.\n"
        "  Both presets use fixed-rest repair and fitting. Linear-blend and\n"
        "  strict proper-rigid dual-quaternion skinning are supported.\n\n"
        "Deformation-region separation (off by default):\n"
        "  --separate-deforming-regions          Separate close, independently moving surface regions before compaction\n"
        "  --region-separation-max-passes <n>    Maximum mixed-tet subdivision passes; default 6\n"
        "  --region-separation-min-edge <x>      0 = automatic minimum subdivision edge\n"
        "  --region-separation-motion-threshold <x>\n"
        "                                         0 = automatic relative-motion threshold\n"
        "  --region-separation-feature-overlap <0..1>\n"
        "                                         Bone-weight overlap threshold; default 0.20\n"
        "  --region-separation-min-area-fraction <0..1>\n"
        "                                         Ignore smaller clipped patches; default 0.01\n"
        "  --region-separation-source-weld-tolerance <x>\n"
        "  --region-separation-source-weld-motion-tolerance <x>\n"
        "                                         0 = automatic seam-weld tolerances\n"
        "  --region-separation-max-motion-samples <n>\n"
        "                                         Includes reference pose; 0 = all, otherwise >= 2; default 16\n"
        "  Advanced region-separation options configure values only. Use\n"
        "  --separate-deforming-regions to enable the independent rest-space\n"
        "  pass; SkeletonAdaptive uses its own branch-separation policies.\n\n"
        "Safe free-vertex compaction (off by default):\n"
        "  --compact-free-cage-vertices\n"
        "  --free-vertex-compaction-candidate-mode <conservative-contact|boundary|boundary-split|boundary-vertex-edge-split>\n"
        "  --free-vertex-compaction-padding <x>\n"
        "  --free-vertex-compaction-max-move-fraction <x>\n"
        "  --free-vertex-compaction-min-volume-ratio <x>\n"
        "  --free-vertex-compaction-min-altitude-ratio <x>\n"
        "  --free-vertex-compaction-containment-epsilon <x>\n"
        "  --free-vertex-compaction-iterations <n>\n"

        "Surface exclusion and seam bindings:\n"
        "  --exclude-source-vertices <id,id,...>\n"
        "  --exclude-bones <id,id,...>\n"
        "  --exclude-bone-weight-threshold <x>\n"
        "  --boundary-binding-epsilon <x>\n"
        "  --allow-incomplete-exclusion-boundary\n"
        "  --write-exclusion-bindings <path.txt>\n\n"
        "Cage skinning:\n"
        "  --skin-init-mode <lbs-barycentric-average|nearest-source>\n"
        "  --skin-init-laplacian-iterations <n>\n"
        "  --skin-init-laplacian-tolerance <x>\n"
        "  --optimize-tet-bone-weights           Enable CPU cage-weight optimization; off by default\n"
        "  --gpu-optimize-tet-bone-weights       Ordinary, skeleton-aware and SkeletonAdaptive D3D12 configurations\n"
        "  --skinning-model <linear-blend|dual-quaternion|dual-quaternion-uniform-scale|auto-dqs>\n"
        "  --auto-build  Bounded initialization/cage/influence search with strict shared selection and fresh holdouts\n"
        "  --auto-max-attempts <n>  Complete configuration attempt cap; default 12\n"
        "  --auto-objective <first-valid|influences|error>  Default first-valid; all quality floors retained\n"
        "  --auto-error-samples <n>  Common scoring poses per clip for error objective; default 125\n"
        "  --auto-max-influences <n>  Hard positive influence cap; default 8\n"
        "  --auto-preferred-influences <n>  0 infers actual input influences (default)\n"
        "  --auto-initial-samples <n>  Repeatable initial-pose portfolio (default 129,65)\n"
        "  --auto-required-samples <n>  Repeatable additional common validation grids\n"
        "  --auto-control-cells <n>  Repeatable control-resolution portfolio\n"
        "  --auto-padding <x>  Repeatable padding portfolio\n"
        "  --auto-max-tets <n>  Hard exported tet limit; 0 unlimited (separate from --skeleton-max-tets)\n"
        "  --auto-search-profile <root,mean,maxDist,sweeps,steps,adam>  Repeatable coupled refinement/fitting profile\n"
        "  --auto-search-profile-percent <root,mean,maxDistPercent,sweeps,steps,adam>  Scale-independent variant\n"
        "      root/steps 0, mean/maxDist/sweeps/adam -1 inherit; adam 0 disables, positive enables Adam\n"
        "      Empty portfolio + error objective + tet limit explores generic refinement/fitting profiles\n"
        "  --auto-budget-refinements <n>  Distance bisections between feasible and oversized profiles; default 4\n"
        "  --auto-selection-samples <n>  Common selection grid per clip; default 32769\n"
        "  --auto-holdout-samples <n>  Initial independent holdout grid; default 65537\n"
        "  --auto-validation-epochs <n>  Fresh-holdout recovery epochs; default 2\n"
        "  --auto-time-limit <seconds>  Cooperative CPU/transaction limit incl. final validation; 0 unlimited\n"
        "  --auto-report <path>  Attempt/selected-configuration JSON (default beside cage)\n"
        "  --auto-normalize-bind <on|off>  Permit exact static bind-unit preparation; default on\n"
        "  --normalize-bind-space  Bake a common static bind scale and compact unused source bones\n"
        "  --pose-feedback  Automatically add failing original poses and neighboring authored keys\n"
        "  --pose-holdout-samples <n>  Validate a disjoint original-pose grid after fitting; default 0\n"
        "  --pose-quality-policy <report|positive|normal|volume-shape>  Feedback/holdout policy; preserves cage mode\n"
        "  --pose-min-volume-ratio <x>            Feedback/holdout volume floor; preserves cage mode\n"
        "  --pose-min-shape <x>                   Feedback/holdout shape floor; preserves cage mode\n"
        "  --write-pose-quality <path>  Write feedback and independent frozen-field holdout results\n"
        "  --pose-feedback-validation-samples <n>  Uniform validation samples per clip plus keys; default 1025\n"
        "  --pose-feedback-max-rebuilds <n>  Maximum complete CPU/GPU rebuilds; default 3\n"
        "  --pose-feedback-max-added-poses <n>  Total added original-pose budget; default 128\n"
        "  --pose-feedback-add-per-round <n>  Added-pose budget per round; default 32\n"
        "  --pose-feedback-max-validation-poses <n>  Total validation-pool cap; default 65536\n"
        "  --skin-opt-stop-on-error-budgets     CPU/GPU cages; all frames, finalized output\n"
        "  --skin-opt-budget-check-interval <n> Adam updates between checks; default 10\n"
        "  --gpu-opt-updates-per-submit <n> Highly experimental GPU batching, 1..8; default 8\n"
        "  --gpu-opt-no-overlap-checkpoints Disable speculative GPU/CPU checkpoint overlap\n"
        "  --uniform-error-refinement         Opt-in local bisection of Uniform seed\n"
        "  --post-opt-refinement              CPU/GPU Uniform/Adaptive/SkeletonAdaptive retries; default 2\n"
        "  --post-opt-refinement-retries <n>   Enable retries; 0 scores initial optimized cage\n"
        "  --post-opt-refinement-max-tets <n>  Hard seed/closure tet cap; default 100000\n"
        "  --skin-opt-iterations <n>\n"
        "  --skin-opt-learning-rate <x>\n"
        "  --skin-opt-batch-frames <n>\n"
        "  --skin-opt-batch-fragments <n>\n"
        "  --skin-opt-init-noise <x>\n"
        "  --skin-opt-weight-decay <x>\n"
        "  --skin-opt-seed <n>\n"
        "  --skin-opt-prioritized-tets\n"
        "  --skin-opt-priority-mix <0..1>\n"
        "  --skin-opt-priority-alpha <x>\n"
        "  --skin-opt-priority-refresh <n>\n"
        "  --skin-opt-priority-warmup <n>\n"
        "  --skin-opt-priority-final-uniform <n>\n"
        "  --skin-opt-priority-epsilon <x>\n"
        "  --skin-opt-dq-normalize-epsilon <x>\n"
        "  --skin-opt-dq-gradient-clip <x>\n"
        "  --skin-opt-dq-allow-scale-shear-projection  Ordinary rest-space DQS only\n"
        "  --skin-opt-dq-rigidity-tolerance <x>\n\n"
        "D3D12 adapter selection:\n"
        "  --list-gpu-adapters                    List hardware adapters/capabilities and exit\n"
        "  --gpu-adapter <selector>               Use one zero-based list index, HIGH:LOW LUID,\n"
        "                                         or case-insensitive name substring\n"
        "                                         (explicit index:, luid:, and name: prefixes are accepted)\n\n"
        "Diagnostics and output:\n"
        "  --report-candidate-budget-contributions  Retain final per-tet budget contributions\n"
        "  --report-reconstruction-error\n"
        "  --reconstruction-mean-error-percent <percent>\n"
        "  --reconstruction-rms-error-percent <percent>\n"
        "  --reconstruction-max-error-percent <percent>\n"
        "      Final sampled budgets for any mode, % of active bind-space diagonal; 0 disables.\n"
        "  --write-reconstruction-error <path.txt>\n"
        "  --write-tet-reconstruction-errors     Add custom te records to main cage OBJ\n"
        "  --write-reconstruction-error-colors <path.obj>\n"
        "                                         Color tetrahedra by max-frame area-weighted RMS\n"
        "  --reconstruction-error-color-max <distance>\n"
        "  --write-vertex-error-colors <path.obj>\n"
        "                                         Color non-augmented clipped source vertices\n"
        "  --vertex-error-mode <max|rms>           Default: max over animation frames\n"
        "  --vertex-error-color-max <distance>     0 = automatic\n"
        "  --gpu-reconstruction-error             D3D12 final diagnostic; reference-aware for pose cages\n"
        "  --write-clipped-tet-surfaces <path.obj>\n"
        "  --clipped-surface-plane-offset <x>\n"
        "  --write-pre-compaction-cage <path.obj>\n"
        "  --write-edges\n"
        "  --threads <n>                           0 = automatic\n"
        "  --quiet\n";
}

ProgramOptions parseOptions(int argc, char** argv)
{
    if (argc <= 1)
    {
        printUsage();
        std::exit(0);
    }

    ProgramOptions opt;
    bool topologyExplicit = false;
    auto explicitTopology = opt.build.topology.mode;
    bool presetExplicit=false, coverageExplicit=false, connectivityExplicit=false, normalExplicit=false;
    bool continuityExplicit=false, branchExplicit=false, qualityExplicit=false;
    bool rootExplicit=false, controlExplicit=false, depthExplicit=false;
    bool unsupportedRegionExplicit=false, regionPassesExplicit=false, regionMinEdgeExplicit=false;
    bool motionExplicit=false, featureExplicit=false, weldExplicit=false, weldMotionExplicit=false, patchExplicit=false;
    bool volumeExplicit=false, shapeExplicit=false, repairPassesExplicit=false, repairBlendExplicit=false, haloExplicit=false;
    bool poseQualityExplicit=false,autoInitialExplicit=false,autoControlExplicit=false,autoPaddingExplicit=false;
    bool autoObjectiveExplicit=false,autoErrorSamplesExplicit=false;
    bool starSweepsExplicit=false,starIterationsExplicit=false,finalPassExplicit=false,maxTetsExplicit=false;
    auto preset=SkinnedTetCageAPI::SkeletonConstructionPreset::Adaptive;
    auto policyOverrides=SkinnedTetCageAPI::makeSkeletonConstructionPolicies(preset);
    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argv[i];
        if(a=="--auto-build"){opt.automaticBuild=true;continue;}
        if(a=="--auto-objective")
        {
            const auto value=parseStringArg(i,argc,argv);autoObjectiveExplicit=true;
            using Objective=SkinnedTetCageAPI::BuildConfigurationObjective;
            if(value=="first-valid")opt.automaticSearch.objective=Objective::FirstValid;
            else if(value=="influences")opt.automaticSearch.objective=Objective::InfluenceCount;
            else if(value=="error")opt.automaticSearch.objective=Objective::MeanError;
            else throw std::runtime_error("--auto-objective requires first-valid, influences or error");
            continue;
        }
        if(a=="--auto-error-samples")
        {opt.automaticErrorSamplesPerClip=parseIntArg(i,argc,argv);autoErrorSamplesExplicit=true;continue;}
        if(a=="--auto-max-attempts"){const int n=parseIntArg(i,argc,argv);if(n<1)throw std::runtime_error("Automatic attempts must be positive");opt.automaticSearch.maximumAttempts=static_cast<std::size_t>(n);continue;}
        if(a=="--auto-max-influences"){opt.automaticSearch.maximumInfluences=parseIntArg(i,argc,argv);continue;}
        if(a=="--auto-preferred-influences"){opt.automaticSearch.preferredInfluenceCount=parseIntArg(i,argc,argv);continue;}
        if(a=="--auto-initial-samples"){if(!autoInitialExplicit)opt.automaticSearch.initialPoseCounts.clear();autoInitialExplicit=true;opt.automaticSearch.initialPoseCounts.push_back(parseIntArg(i,argc,argv));continue;}
        if(a=="--auto-required-samples"){opt.automaticSearch.requiredPoseCounts.push_back(parseIntArg(i,argc,argv));continue;}
        if(a=="--auto-control-cells"){if(!autoControlExplicit)opt.automaticSearch.controlCellCounts.clear();autoControlExplicit=true;opt.automaticSearch.controlCellCounts.push_back(parseIntArg(i,argc,argv));continue;}
        if(a=="--auto-padding"){if(!autoPaddingExplicit)opt.automaticSearch.paddingFractions.clear();autoPaddingExplicit=true;opt.automaticSearch.paddingFractions.push_back(parseDoubleArg(i,argc,argv));continue;}
        if(a=="--auto-max-tets" || a=="--auto-budget-refinements")
        {
            const int n=parseIntArg(i,argc,argv);if(n<0)throw std::runtime_error(a+" must be nonnegative");
            if(a=="--auto-max-tets")opt.automaticSearch.maximumExportedTets=static_cast<std::size_t>(n);
            else opt.automaticSearch.maximumBudgetRefinements=n;
            continue;
        }
        if(a=="--auto-search-profile" || a=="--auto-search-profile-percent")
        {
            auto value=parseStringArg(i,argc,argv);std::replace(value.begin(),value.end(),',',' ');
            std::istringstream fields(value);fields.imbue(std::locale::classic());
            SkinnedTetCageAPI::BuildConfigurationSearchProfile profile;double distance=-1;std::string extra;
            if(!(fields>>profile.rootCells>>profile.meanErrorPercentOfDiagonal>>distance>>profile.starOptimizationSweeps
                >>profile.starOptimizationIterations>>profile.optimizationIterations) || (fields>>extra))
                throw std::runtime_error(a+" requires root,mean,maxDistance,sweeps,steps,adamIterations");
            if(a=="--auto-search-profile-percent")profile.maximumSampleDistancePercentOfDiagonal=distance;
            else profile.maximumSampleDistance=distance;
            opt.automaticSearch.profiles.push_back(profile);continue;
        }
        if(a=="--auto-selection-samples" || a=="--auto-holdout-samples")
        {const int n=parseIntArg(i,argc,argv);if(n<2)throw std::runtime_error("Automatic sample grids need at least two poses");
            if(a=="--auto-selection-samples")opt.automaticSearch.selectionSamplesPerClip=static_cast<std::size_t>(n);
            else opt.automaticSearch.holdoutSamplesPerClip=static_cast<std::size_t>(n);continue;}
        if(a=="--auto-validation-epochs"){opt.automaticSearch.maximumValidationEpochs=parseIntArg(i,argc,argv);continue;}
        if(a=="--auto-time-limit"){opt.automaticSearch.maximumSeconds=parseDoubleArg(i,argc,argv);continue;}
        if(a=="--auto-report"){opt.automaticSearchJson=parseStringArg(i,argc,argv);continue;}
        if(a=="--auto-normalize-bind"){opt.automaticSearch.normalizeStaticBindScale=parseOnOffArg(i,argc,argv);continue;}
        // Sibling branches keep MSVC nesting bounded as the CLI grows.
        if (a == "--help" || a == "-h")
        {
            printUsage();
            std::exit(0);
        }
        if (a=="--skeleton-preset"){
            const auto value=lower(parseStringArg(i,argc,argv));
            if (value=="adaptive") preset=SkinnedTetCageAPI::SkeletonConstructionPreset::Adaptive;
            else if (value=="aware") preset=SkinnedTetCageAPI::SkeletonConstructionPreset::Aware;
            else throw std::runtime_error("--skeleton-preset must be adaptive or aware");
            presetExplicit=true;continue;
        }
        if (a=="--skeleton-coverage"){
            const auto value=lower(parseStringArg(i,argc,argv));
            if (value=="none")policyOverrides.boneCoverage=SkinnedTetCageAPI::SkeletonBoneCoveragePolicy::NoRequiredCoverage;
            else if (value=="dominant")policyOverrides.boneCoverage=SkinnedTetCageAPI::SkeletonBoneCoveragePolicy::DistinctDominantBoneTets;
            else throw std::runtime_error("--skeleton-coverage must be none or dominant");
            coverageExplicit=true;continue;
        }
        if (a=="--skeleton-connectivity"){
            const auto value=lower(parseStringArg(i,argc,argv));
            if (value=="unrestricted")policyOverrides.connectivity=SkinnedTetCageAPI::SkeletonConnectivityPolicy::Unrestricted;
            else if (value=="vertex")policyOverrides.connectivity=SkinnedTetCageAPI::SkeletonConnectivityPolicy::VertexConnected;
            else if (value=="face")policyOverrides.connectivity=SkinnedTetCageAPI::SkeletonConnectivityPolicy::FaceConnected;
            else throw std::runtime_error("--skeleton-connectivity must be unrestricted, vertex or face");
            connectivityExplicit=true;continue;
        }
        if (a=="--skeleton-joint-continuity"){
            const auto value=lower(parseStringArg(i,argc,argv));
            if (value=="contact")policyOverrides.jointContinuity=SkinnedTetCageAPI::SkeletonJointContinuityPolicy::CutContactProtection;
            else if (value=="collars")policyOverrides.jointContinuity=SkinnedTetCageAPI::SkeletonJointContinuityPolicy::SourceContinuationCollars;
            else throw std::runtime_error("--skeleton-joint-continuity must be contact or collars");
            continuityExplicit=true;continue;
        }
        if (a=="--skeleton-branch-separation"){
            const auto value=lower(parseStringArg(i,argc,argv));
            if (value=="hierarchy")policyOverrides.branchSeparation=SkinnedTetCageAPI::SkeletonBranchSeparationPolicy::HierarchyDistance;
            else if (value=="motion")policyOverrides.branchSeparation=SkinnedTetCageAPI::SkeletonBranchSeparationPolicy::SampledMotionAndFeatures;
            else throw std::runtime_error("--skeleton-branch-separation must be hierarchy or motion");
            branchExplicit=true;continue;
        }
        if (a == "--cells")
        {
            if (i + 3 >= argc) throw std::runtime_error("--cells requires NX NY NZ");
            opt.build.topology.initialGrid.cellsX = parseIntArg(i, argc, argv);
            opt.build.topology.initialGrid.cellsY = parseIntArg(i, argc, argv);
            opt.build.topology.initialGrid.cellsZ = parseIntArg(i, argc, argv);
            continue;
        }
        if (a == "--padding") { opt.build.topology.initialGrid.paddingFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--levels")
        {
            opt.build.refinement.maxPasses = parseIntArg(i, argc, argv);
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Adaptive;
            continue;
        }
        if (a == "--min-size")
        {
            opt.build.refinement.minSplitEdgeLength = parseDoubleArg(i, argc, argv);
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Adaptive;
            continue;
        }
        if (a == "--reconstruction-error-refine-threshold" || a == "--refine-reconstruction-error-threshold" || a == "--error-threshold")
        {
            opt.build.refinement.maxFrameRmsThreshold = parseDoubleArg(i, argc, argv);
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Adaptive;
            continue;
        }
        if (a == "--tet-mode" || a == "--build-mode" || a == "--cage-mode")
        {
            opt.build.topology.mode = parseTetCageModeArg(i, argc, argv);
            topologyExplicit = true; explicitTopology = opt.build.topology.mode;
            continue;
        }
        if (a == "--reconstruction-error-refine-percent")
        {
            opt.build.refinement.maxFrameRmsPercentOfDiagonal = parseDoubleArg(i, argc, argv);
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Adaptive;
            continue;
        }
        if (a == "--skeleton-control-cells") { controlExplicit=true; opt.build.skeletonAdaptive.controlCells = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-root-cells") { rootExplicit=true; opt.build.skeletonAdaptive.rootCells = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-max-depth") { depthExplicit=true; opt.build.skeletonAdaptive.maxDepth = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-max-tets")
        {
            maxTetsExplicit=true;
            const int count = parseIntArg(i, argc, argv);
            if (count < 6) throw std::runtime_error("--skeleton-max-tets must be at least 6");
            opt.build.skeletonAdaptive.maxTetCount = static_cast<std::size_t>(count);
            continue;
        }
        if (a == "--skeleton-mean-error-percent") { opt.build.skeletonAdaptive.meanErrorPercentOfDiagonal = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-max-sample-distance") { opt.build.skeletonAdaptive.maximumSampleDistance = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-binding-neighbors") { opt.build.skeletonAdaptive.bindingNeighborCount = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-padding") { opt.build.skeletonAdaptive.paddingFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-domain-separation") { opt.build.skeletonAdaptive.domainSeparation = parseOnOffArg(i, argc, argv); continue; }
        if (a == "--skeleton-corner-cutting") { opt.build.skeletonAdaptive.cornerCutting = parseOnOffArg(i, argc, argv); continue; }
        if (a == "--skeleton-cage-influences") { opt.build.skeletonAdaptive.cageInfluenceCount = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-initial-cage-influences") { opt.build.skeletonAdaptive.initialCageInfluenceCount = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-support")
        {
            const auto value=lower(parseStringArg(i,argc,argv));
            if(value=="protected")opt.build.skeletonAdaptive.repairSupport=SkinnedTetCageAPI::SkeletonRepairSupportPolicy::Protected;
            else if(value=="cross-domain")opt.build.skeletonAdaptive.repairSupport=SkinnedTetCageAPI::SkeletonRepairSupportPolicy::CrossDomain;
            else if(value=="automatic")opt.build.skeletonAdaptive.repairSupport=SkinnedTetCageAPI::SkeletonRepairSupportPolicy::Automatic;
            else throw std::runtime_error("--skeleton-repair-support must be protected, cross-domain or automatic");
            continue;
        }
        if (a == "--skeleton-penalty-levels") { opt.build.skeletonAdaptive.penaltyContinuation.levels=parseIntArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-sweeps") { opt.build.skeletonAdaptive.penaltyContinuation.sweepsPerLevel=parseIntArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-iterations") { opt.build.skeletonAdaptive.penaltyContinuation.iterationsPerCorner=parseIntArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-initial-weight") { opt.build.skeletonAdaptive.penaltyContinuation.initialWeight=parseDoubleArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-area-floor") { opt.build.skeletonAdaptive.penaltyContinuation.areaFloorFraction=parseDoubleArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-normal-weight") { opt.build.skeletonAdaptive.penaltyContinuation.normalConditioningWeight=parseDoubleArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-normal-target") { opt.build.skeletonAdaptive.penaltyContinuation.normalTargetMultiplier=parseDoubleArg(i,argc,argv);continue; }
        if (a == "--skeleton-penalty-retain-checkpoint") { opt.build.skeletonAdaptive.penaltyContinuation.retainFeasibleCheckpoint=parseOnOffArg(i,argc,argv);continue; }
        if (a == "--skeleton-fold-repair") { opt.build.skeletonAdaptive.foldRepair = parseOnOffArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-iterations") { opt.build.skeletonAdaptive.foldRepairMaxIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-volume-margin") { opt.build.skeletonAdaptive.foldRepairVolumeMargin = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-error-weight") { opt.build.skeletonAdaptive.foldRepairErrorWeight = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-final-pass-iterations") { finalPassExplicit=true;opt.build.skeletonAdaptive.foldRepairFinalPassIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-polish-iterations") { opt.build.skeletonAdaptive.foldRepairPolishIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-mode")
        {
            const std::string mode = lower(parseStringArg(i, argc, argv));
            if (mode == "fold-only") opt.build.skeletonAdaptive.foldRepairMode = SkinnedTetCageAPI::SkeletonAdaptiveFoldRepairMode::FoldOnly;
            else if (mode == "error-aware-polish") opt.build.skeletonAdaptive.foldRepairMode = SkinnedTetCageAPI::SkeletonAdaptiveFoldRepairMode::ErrorAwarePolish;
            else throw std::runtime_error("--skeleton-repair-mode must be fold-only or error-aware-polish");
            continue;
        }
        if (a == "--skeleton-repair-pose") { opt.build.skeletonAdaptive.foldRepairPoseIndices.push_back(parseIntArg(i, argc, argv)); continue; }
        if (a == "--skeleton-require-positive-tets") { opt.build.skeletonAdaptive.requirePositiveSampledTets = parseOnOffArg(i, argc, argv); continue; }
        if (a == "--skeleton-quality-policy" || a == "--pose-quality-policy")
        {
            qualityExplicit=qualityExplicit || a=="--skeleton-quality-policy";
            poseQualityExplicit=poseQualityExplicit || a=="--pose-quality-policy";
            const std::string policy = lower(parseStringArg(i, argc, argv));
            if (policy == "report") opt.build.skeletonAdaptive.qualityPolicy = SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::ReportOnly;
            else if (policy == "positive") opt.build.skeletonAdaptive.qualityPolicy = SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequirePositiveVolume;
            else if (policy == "normal") opt.build.skeletonAdaptive.qualityPolicy = SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequireNormalTransport;
            else if (policy == "volume-shape") opt.build.skeletonAdaptive.qualityPolicy = SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequireVolumeRatioAndShape;
            else throw std::runtime_error(a+" must be report, positive, normal or volume-shape");
            continue;
        }
        if (a == "--skeleton-capture-unsafe-poses") { opt.build.skeletonAdaptive.captureUnsafePoseDiagnostics = parseOnOffArg(i, argc, argv); continue; }
        if (a == "--write-skeleton-quality") { opt.skeletonQualityJson = parseStringArg(i, argc, argv); continue; }
        if (a == "--skeleton-star-optimization") { opt.build.skeletonAdaptive.starOptimization = parseOnOffArg(i, argc, argv); continue; }
        if (a == "--skeleton-star-sweeps") { starSweepsExplicit=true;opt.build.skeletonAdaptive.starOptimizationSweeps = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-star-iterations") { starIterationsExplicit=true;opt.build.skeletonAdaptive.starOptimizationIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-star-angle-weight") { opt.build.skeletonAdaptive.starAngleGuardWeight = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-normal-min-singular-value") { normalExplicit=true; opt.build.skeletonAdaptive.normalPoseMinimumSingularValue = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-repair-component-cap")
        {
            const int count = parseIntArg(i, argc, argv);
            if (count < 0) throw std::runtime_error("--skeleton-repair-component-cap must be non-negative");
            opt.build.skeletonAdaptive.foldRepairComponentCap = static_cast<std::size_t>(count);
            continue;
        }
        if (a == "--skeleton-domain-min-area-fraction") { opt.build.skeletonAdaptive.domainMinAreaFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-separation-chain-hops") { opt.build.skeletonAdaptive.separationChainHops = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-separation-fork-hops") { opt.build.skeletonAdaptive.separationForkHops = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-separation-min-cell-fraction") { opt.build.skeletonAdaptive.separationMinimumCellFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-separation-split-budget")
        {
            const int count = parseIntArg(i, argc, argv);
            if (count < 0) throw std::runtime_error("--skeleton-separation-split-budget must be non-negative");
            opt.build.skeletonAdaptive.separationSplitBudget = static_cast<std::size_t>(count);
            continue;
        }
        if (a == "--uniform-cage" || a == "--no-adaptive" || a == "--no-adaptive-refinement")
        {
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Uniform; topologyExplicit = true; explicitTopology = opt.build.topology.mode;
            continue;
        }
        if (a == "--adaptive-cage")
        {
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Adaptive; topologyExplicit = true; explicitTopology = opt.build.topology.mode;
            continue;
        }
        if (a == "--single-tet-cage" || a == "--single-tetrahedron-cage" || a == "--bounding-tet-cage" || a == "--one-tet-cage")
        {
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::SingleTetrahedron; topologyExplicit = true; explicitTopology = opt.build.topology.mode;
            continue;
        }
        if (a == "--single-tet-method" || a == "--single-tetrahedron-method" || a == "--bounding-tet-method") { opt.build.topology.singleTet.method = parseSingleTetrahedronMethodArg(i, argc, argv); continue; }
        if (a == "--single-tet-min-y-face")
        {
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::SingleTetrahedron;
            topologyExplicit = true; explicitTopology = opt.build.topology.mode;
            opt.build.topology.singleTet.constrainBaseFaceToMinimumYPlane = true;
            continue;
        }
        if (a == "--single-tet-shrink" || a == "--shrink-single-tet" || a == "--bounding-tet-shrink") { opt.build.topology.singleTet.shrinkVertices = true; continue; }
        if (a == "--single-tet-shrink-passes" || a == "--bounding-tet-shrink-passes") { opt.build.topology.singleTet.shrinkPasses = parseIntArg(i, argc, argv); continue; }
        if (a == "--single-tet-containment-epsilon" || a == "--bounding-tet-containment-epsilon") { opt.build.topology.singleTet.containmentEpsilon = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--cage-vertex-snap-radius" || a == "--final-vertex-snap-radius" || a == "--vertex-snap-radius")
        {
            opt.build.cleanup.vertexSnapRadius = parseDoubleArg(i, argc, argv);
            opt.build.cleanup.enabled = true;
            continue;
        }
        if (a == "--disable-cage-vertex-snap" || a == "--disable-final-vertex-snap" || a == "--no-cage-vertex-snap") { opt.build.cleanup.enabled = false; continue; }
        if (a == "--degenerate-tet-volume6-epsilon" || a == "--final-degenerate-tet-volume6-epsilon") { opt.build.cleanup.degenerateTetVolume6Epsilon = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--runtime-animation-substeps" || a == "--runtime-key-interval-subdivisions") { opt.runtimeKeyIntervalSubdivisions = parseIntArg(i, argc, argv); continue; }
        if (a == "--runtime-uniform-samples") { opt.runtimeUniformSampleCount = parseIntArg(i, argc, argv); continue; }
        if (a == "--pose-min-volume-ratio") { opt.poseMinimumVolumeRatio=parseDoubleArg(i,argc,argv);continue; }
        if (a == "--pose-min-shape") { opt.poseMinimumShape=parseDoubleArg(i,argc,argv);continue; }
        if (a == "--skeleton-runtime-min-volume-ratio")
        {
            volumeExplicit=true;
            opt.build.skeletonAdaptive.minimumRuntimeSignedVolumeRatio = parseDoubleArg(i, argc, argv);
            continue;
        }
        if (a == "--skeleton-runtime-min-shape")
        {
            shapeExplicit=true;
            opt.build.skeletonAdaptive.minimumRuntimeShape = parseDoubleArg(i, argc, argv);
            continue;
        }
        if (a == "--cage-lod" || a == "--skeleton-cage-lod")
        {
            opt.skeletonCageLodLevel = parseSkeletonCageLodArg(i, argc, argv);
            opt.skeletonCageLodExplicit = true;
            continue;
        }
        if (a == "--skeleton-cage-lod-small-branch-area-fraction") { opt.skeletonCageLodSmallBranchAreaFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skeleton-lod-direct-halo") { haloExplicit=true; opt.build.skeletonAdaptive.cageLodDirectTetNeighborLayers = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-cage-preserve-bone")
        {
            opt.skeletonCagePreserveBones.push_back(parseStringArg(i, argc, argv));
            continue;
        }
        if (a == "--skeleton-cage-collapse-bone")
        {
            opt.skeletonCageCollapseBones.push_back(parseStringArg(i, argc, argv));
            continue;
        }
        if (a == "--skeleton-runtime-repair-passes") { repairPassesExplicit=true; opt.build.skeletonAdaptive.runtimeQualityRepairPasses = parseIntArg(i, argc, argv); continue; }
        if (a == "--skeleton-runtime-repair-blend") { repairBlendExplicit=true; opt.build.skeletonAdaptive.runtimeQualityRepairBlend = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--separate-deforming-regions") { opt.build.deformationRegionSeparation.enabled = true; continue; }
        if (a == "--region-separation-max-passes") { regionPassesExplicit=true; opt.build.deformationRegionSeparation.maxRefinementPasses = parseIntArg(i, argc, argv); continue; }
        if (a == "--region-separation-min-edge") { regionMinEdgeExplicit=true; opt.build.deformationRegionSeparation.minEdgeLength = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--region-separation-motion-threshold") { motionExplicit=true; opt.build.deformationRegionSeparation.motionThreshold = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--region-separation-feature-overlap") { featureExplicit=true; opt.build.deformationRegionSeparation.featureOverlapThreshold = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--region-separation-min-area-fraction") { patchExplicit=true; opt.build.deformationRegionSeparation.minPatchAreaFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--region-separation-source-weld-tolerance") { weldExplicit=true; opt.build.deformationRegionSeparation.sourceWeldTolerance = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--region-separation-source-weld-motion-tolerance") { weldMotionExplicit=true; opt.build.deformationRegionSeparation.sourceWeldMotionTolerance = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--region-separation-max-motion-samples") { unsupportedRegionExplicit=true; opt.build.deformationRegionSeparation.maxMotionSamples = parseIntArg(i, argc, argv); continue; }
        if (a == "--compact-free-cage-vertices" || a == "--compact-cage" || a == "--compact-free-vertices") { opt.build.compaction.enabled = true; continue; }
        if (a == "--free-vertex-compaction-candidate-mode" || a == "--compact-cage-candidate-mode") { opt.build.compaction.candidateMode = parseFreeVertexCompactionCandidateModeArg(i, argc, argv); continue; }
        if (a == "--free-vertex-compaction-split-vertex-stars" || a == "--compact-cage-split-vertex-stars" || a == "--split-vertex-stars")
        {
            opt.build.compaction.enabled = true;
            opt.build.compaction.candidateMode = TetCageAPI::CompactionCandidateMode::BoundarySplit;
            continue;
        }
        if (a == "--free-vertex-compaction-split-edge-stars" || a == "--free-vertex-compaction-split-vertex-and-edge-stars" || a == "--compact-cage-split-edge-stars" || a == "--split-edge-stars")
        {
            opt.build.compaction.enabled = true;
            opt.build.compaction.candidateMode = TetCageAPI::CompactionCandidateMode::BoundaryVertexEdgeSplit;
            continue;
        }
        if (a == "--free-vertex-compaction-padding" || a == "--compact-cage-padding") { opt.build.compaction.occupiedBoundsPadding = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--free-vertex-compaction-max-move-fraction" || a == "--compact-cage-max-move-fraction") { opt.build.compaction.maxMoveFraction = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--free-vertex-compaction-min-volume-ratio" || a == "--compact-cage-min-volume-ratio") { opt.build.compaction.minVolumeRatio = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--free-vertex-compaction-min-altitude-ratio" || a == "--compact-cage-min-altitude-ratio") { opt.build.compaction.minAltitudeRatio = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--free-vertex-compaction-containment-epsilon" || a == "--compact-cage-containment-epsilon") { opt.build.compaction.containmentEpsilon = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--free-vertex-compaction-iterations" || a == "--compact-cage-iterations") { opt.build.compaction.binarySearchIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--exclude-source-vertices" || a == "--exclude-source-vertex" || a == "--exclude-vertices") { appendIntListArg(i, argc, argv, opt.surfaceExclusion.sourceVertexIndices); continue; }
        if (a == "--exclude-bones" || a == "--exclude-bone" || a == "--exclude-bone-ids") { appendIntListArg(i, argc, argv, opt.surfaceExclusion.boneIDs); continue; }
        if (a == "--exclude-bone-weight-threshold") { opt.surfaceExclusion.boneWeightThreshold = static_cast<float>(parseDoubleArg(i, argc, argv)); continue; }
        if (a == "--boundary-binding-epsilon" || a == "--exclusion-boundary-binding-epsilon") { opt.surfaceExclusion.boundaryBindingEpsilon = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--allow-incomplete-exclusion-boundary") { opt.surfaceExclusion.requireCompleteBoundaryBindings = false; continue; }
        if (a == "--write-exclusion-bindings" || a == "--write-boundary-bindings" || a == "--write-surface-exclusion") { opt.exclusionBindingsOutput = parseStringArg(i, argc, argv); continue; }
        if (a == "--threads" || a == "--thread-count" || a == "--jobs") { opt.build.execution.threadCount = parseIntArg(i, argc, argv); continue; }
        if (a == "--quiet")
        {
            opt.build.execution.verbose = false;
            opt.build.deformationRegionSeparation.verbose = false;
            continue;
        }
        if (a == "--list-gpu-adapters") { opt.listGpuAdapters = true; continue; }
        if (a == "--gpu-adapter") { opt.gpuAdapter = parseGpuAdapterSelectorArg(i, argc, argv); continue; }
        if (a == "--gpu-reconstruction-error" || a == "--d3d12-reconstruction-error") { opt.gpuReconstructionError = true; continue; }
        if (a == "--gpu-optimize-tet-bone-weights" || a == "--gpu-skin-optimizer" || a == "--d3d12-skin-optimizer")
        {
            opt.gpuTetBoneOptimizer = true;
            opt.build.optimization.enabled = true;
            continue;
        }
        if (a == "--optimize-tet-bone-weights" || a == "--optimize-skinning" || a == "--optimize-cage-skinning") { opt.build.optimization.enabled = true; continue; }
        if (a == "--skin-opt-skinning-model" || a == "--skinning-model" || a == "--skin-opt-skinning")
        {
            if(i+1<argc && lower(argv[i+1])=="auto-dqs")
            {++i;opt.automaticDqs=true;opt.build.optimization.skinningModel=SkinnedTetCageAPI::SkinningModel::DualQuaternionRigid;}
            else{opt.automaticDqs=false;opt.build.optimization.skinningModel=parseSkinningModelArg(i,argc,argv);}continue;
        }
        if (a == "--runtime-pose-bank") { opt.runtimePoseBank=parseStringArg(i,argc,argv);continue; }
        if (a == "--write-runtime-pose-bank") { opt.runtimePoseBankOutput=parseStringArg(i,argc,argv);continue; }
        if (a == "--normalize-bind-space") { opt.normalizeBindSpace = true; continue; }
        if (a == "--pose-feedback") { opt.poseFeedbackEnabled = true; continue; }
        if (a == "--pose-holdout-samples") { opt.poseHoldoutSamples = parseIntArg(i, argc, argv); continue; }
        if (a == "--write-pose-quality") { opt.poseQualityJson = parseStringArg(i, argc, argv); continue; }
        if (a == "--pose-feedback-validation-samples") { opt.poseFeedbackValidationSamples = parseIntArg(i, argc, argv); continue; }
        if (a == "--pose-feedback-max-rebuilds") { opt.poseFeedback.maximumRebuilds = parseIntArg(i, argc, argv);opt.automaticSearch.feedback.maximumRebuilds=opt.poseFeedback.maximumRebuilds;continue; }
        if (a == "--pose-feedback-max-added-poses") { const int n=parseIntArg(i,argc,argv);if(n<0)throw std::runtime_error("Feedback pose limits must be nonnegative");opt.poseFeedback.maximumAddedPoses=static_cast<std::size_t>(n);opt.automaticSearch.feedback.maximumAddedPoses=static_cast<std::size_t>(n);continue; }
        if (a == "--pose-feedback-add-per-round") { const int n=parseIntArg(i,argc,argv);if(n<0)throw std::runtime_error("Feedback pose limits must be nonnegative");opt.poseFeedback.maximumAddedPosesPerRound=static_cast<std::size_t>(n);opt.automaticSearch.feedback.maximumAddedPosesPerRound=static_cast<std::size_t>(n);continue; }
        if (a == "--pose-feedback-max-validation-poses") { const int n=parseIntArg(i,argc,argv);if(n<1)throw std::runtime_error("Feedback validation limit must be positive");opt.poseFeedback.maximumValidationPoses=static_cast<std::size_t>(n);opt.automaticSearch.maximumValidationPoses=static_cast<std::size_t>(n);opt.automaticSearch.feedback.maximumValidationPoses=static_cast<std::size_t>(n);continue; }
        if (a == "--skin-opt-dual-quaternion" || a == "--skin-opt-dqs" || a == "--dual-quaternion-skinning" || a == "--dqs") { opt.build.optimization.skinningModel = SkinnedTetCageAPI::SkinningModel::DualQuaternionRigid; continue; }
        if (a == "--skin-opt-lbs" || a == "--linear-blend-skinning" || a == "--lbs") { opt.build.optimization.skinningModel = SkinnedTetCageAPI::SkinningModel::LinearBlendMatrices; continue; }
        if (a == "--skin-init-mode" || a == "--skin-initialization" || a == "--skin-init") { opt.build.skinning.initializationMode = parseSkinningInitializationModeArg(i, argc, argv); continue; }
        if (a == "--skin-init-laplacian-iterations" || a == "--skin-init-laplacian-iters") { opt.build.skinning.laplacianIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-init-laplacian-tolerance" || a == "--skin-init-laplacian-tol") { opt.build.skinning.laplacianTolerance = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-init-paper-lbs" || a == "--paper-lbs-skin-init") { opt.build.skinning.initializationMode = SkinnedTetCageAPI::SkinningInitializationMode::LbsBarycentricAverage; continue; }
        if (a == "--skin-init-nearest-source" || a == "--nearest-source-skin-init") { opt.build.skinning.initializationMode = SkinnedTetCageAPI::SkinningInitializationMode::NearestSource; continue; }
        if (a == "--skin-opt-dq-normalize-epsilon" || a == "--dq-normalize-epsilon") { opt.build.optimization.dualQuaternion.normalizeEpsilon = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-dq-gradient-clip" || a == "--dq-gradient-clip") { opt.build.optimization.dualQuaternion.gradientClip = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-dq-allow-scale-shear-projection" || a == "--dq-allow-scale-shear-projection") { opt.build.optimization.dualQuaternion.rejectNonRigidMatrices = false; continue; }
        if (a == "--skin-opt-dq-reject-non-rigid" || a == "--dq-reject-non-rigid") { opt.build.optimization.dualQuaternion.rejectNonRigidMatrices = true; continue; }
        if (a == "--skin-opt-dq-rigidity-tolerance" || a == "--dq-rigidity-tolerance") { opt.build.optimization.dualQuaternion.rigidityTolerance = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-stop-on-error-budgets") { opt.build.optimization.stopWhenErrorBudgetsReached = true; continue; }
        if (a == "--gpu-opt-updates-per-submit") { opt.gpuOptimizerExecution.updatesPerSubmission = parseIntArg(i, argc, argv); continue; }
        if (a == "--gpu-opt-no-overlap-checkpoints") { opt.gpuOptimizerExecution.overlapCheckpoints = false; continue; }
        if (a == "--skin-opt-budget-check-interval") { opt.build.optimization.budgetCheckInterval = parseIntArg(i, argc, argv); continue; }
        if (a == "--uniform-error-refinement") { opt.build.refinement.enableUniformRefinement = true; continue; }
        if (a == "--post-opt-refinement") { opt.build.postOptimizerRefinement.enabled = true; continue; }
        if (a == "--post-opt-refinement-retries")
        {
            opt.build.postOptimizerRefinement.enabled = true;
            opt.build.postOptimizerRefinement.maxRetries = parseIntArg(i, argc, argv);
            continue;
        }
        if (a == "--post-opt-refinement-max-tets")
        {
            const int cap = parseIntArg(i, argc, argv);
            if (cap <= 0) throw std::runtime_error("--post-opt-refinement-max-tets must be positive");
            opt.build.postOptimizerRefinement.maxTetCount = static_cast<std::size_t>(cap);
            continue;
        }
        if (a == "--skin-opt-iterations" || a == "--skinning-opt-iterations") { opt.build.optimization.iterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-opt-learning-rate" || a == "--skinning-opt-learning-rate") { opt.build.optimization.learningRate = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-batch-frames") { opt.build.optimization.batchFrames = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-opt-batch-fragments") { opt.build.optimization.batchFragments = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-opt-init-noise") { opt.build.optimization.initialNoise = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-weight-decay") { opt.build.optimization.weightDecay = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-seed")
        {
            const int seed = parseIntArg(i, argc, argv);
            if (seed < 0) throw std::runtime_error("--skin-opt-seed must be non-negative");
            opt.build.optimization.seed = static_cast<unsigned int>(seed);
            continue;
        }
        if (a == "--skin-opt-prioritized-tets" || a == "--skin-opt-hard-tets" || a == "--skin-opt-high-error-tets") { opt.build.optimization.priority.enabled = true; continue; }
        if (a == "--skin-opt-priority-mix") { opt.build.optimization.priority.mix = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-priority-alpha") { opt.build.optimization.priority.alpha = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--skin-opt-priority-refresh") { opt.build.optimization.priority.refreshInterval = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-opt-priority-warmup") { opt.build.optimization.priority.warmupIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-opt-priority-final-uniform") { opt.build.optimization.priority.finalUniformIterations = parseIntArg(i, argc, argv); continue; }
        if (a == "--skin-opt-priority-epsilon") { opt.build.optimization.priority.epsilon = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--write-edges") { opt.writeEdges = true; continue; }
        if (a == "--write-pre-compaction-cage" || a == "--write-precompact-cage" || a == "--write-uncompacted-cage" || a == "--write-cage-before-compaction") { opt.preCompactionCageObj = parseStringArg(i, argc, argv); continue; }
        if (a == "--write-tet-reconstruction-errors" || a == "--write-tet-reconstruction-error" || a == "--write-tet-reconstruction-rms-errors" || a == "--write-te")
        {
            opt.writeTetReconstructionErrors = true;
            opt.build.diagnostics.computeReconstructionError = true;
            continue;
        }
        if (a == "--write-reconstruction-error-colors" || a == "--write-reconstruction-colors" || a == "--write-tet-reconstruction-colors" || a == "--write-reconstruction-error-obj")
        {
            opt.build.diagnostics.computeReconstructionError = true;
            opt.reconstructionErrorColorObj = parseStringArg(i, argc, argv);
            continue;
        }
        if (a == "--reconstruction-error-color-max" || a == "--reconstruction-color-max") { opt.reconstructionErrorColorMax = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--write-vertex-error-colors" || a == "--write-reconstruction-vertex-colors" || a == "--write-surface-error-colors") { opt.vertexErrorColorObj = parseStringArg(i, argc, argv); continue; }
        if (a == "--vertex-error-mode" || a == "--surface-error-mode") { opt.vertexErrorMode = parseVertexErrorModeArg(i, argc, argv); continue; }
        if (a == "--vertex-error-color-max" || a == "--surface-error-color-max") { opt.vertexErrorColorMax = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--write-clipped-tet-surfaces" || a == "--write-clipped-surfaces" || a == "--write-tet-fragments") { opt.clippedTetSurfaceObj = parseStringArg(i, argc, argv); continue; }
        if (a == "--clipped-surface-plane-offset" || a == "--clip-tet-plane-offset" || a == "--fragment-plane-offset")
        {
            opt.clippedTetSurfacePlaneOffset = parseDoubleArg(i, argc, argv);
            opt.clippedTetSurfacePlaneOffsetExplicit = true;
            continue;
        }
        if (a == "--report-candidate-budget-contributions")
        {
            opt.build.diagnostics.computeCandidateBudgetContributions = true;
            opt.build.diagnostics.computeReconstructionError = true;
            continue;
        }
        if (a == "--report-reconstruction-error" || a == "--reconstruction-error" || a == "--compute-reconstruction-error") { opt.build.diagnostics.computeReconstructionError = true; continue; }
        if (a == "--reconstruction-mean-error-percent") { opt.build.diagnostics.meanErrorPercentOfDiagonal = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--reconstruction-rms-error-percent") { opt.build.diagnostics.rmsErrorPercentOfDiagonal = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--reconstruction-max-error-percent") { opt.build.diagnostics.maximumErrorPercentOfDiagonal = parseDoubleArg(i, argc, argv); continue; }
        if (a == "--write-reconstruction-error" || a == "--write-reconstruction-error-report")
        {
            opt.build.diagnostics.computeReconstructionError = true;
            opt.reconstructionErrorReport = parseStringArg(i, argc, argv);
            continue;
        }
        if (!a.empty() && a[0] == '-') throw std::runtime_error("Unknown option: " + a);
        positional.push_back(a);
    }

    if (opt.listGpuAdapters)
    {
        if (!positional.empty())
            throw std::runtime_error("--list-gpu-adapters does not take input or output paths");
        return opt;
    }

    if (positional.size() != 2)
    {
        printUsage();
        throw std::runtime_error("Expected input.glb and output.obj paths");
    }
    opt.input = positional[0];
    opt.output = positional[1];

    // Retry edge/pass controls must respect an explicitly chosen seed mode
    // regardless of the order of the regular-grid refinement flags.
    if (opt.build.postOptimizerRefinement.enabled && topologyExplicit)
        opt.build.topology.mode = explicitTopology;

    if (opt.build.refinement.enableUniformRefinement)
    {
        if (topologyExplicit && explicitTopology != SkinnedTetCageAPI::TetCageMode::Uniform)
            throw std::runtime_error("--uniform-error-refinement conflicts with an explicit non-Uniform topology");
        // Refinement controls normally select Adaptive. The Uniform opt-in
        // overrides that implicit selection regardless of argument order.
        opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::Uniform;
    }
    if(opt.automaticDqs && !opt.automaticBuild)throw std::runtime_error("auto-dqs requires --auto-build; explicit rigid DQS stays strict");
    if(!opt.automaticBuild && (opt.automaticSearch.maximumExportedTets>0 || !opt.automaticSearch.profiles.empty()))
        throw std::runtime_error("Automatic output budgets and search profiles require --auto-build");
    if(opt.gpuTetBoneOptimizer && std::any_of(opt.automaticSearch.profiles.begin(),opt.automaticSearch.profiles.end(),
        [](const auto& p){return p.optimizationIterations==0;}))
        throw std::runtime_error("GPU automatic profiles must retain the requested optimizer; use -1 or a positive Adam iteration count");
    if((autoObjectiveExplicit || autoErrorSamplesExplicit) && !opt.automaticBuild)
        throw std::runtime_error("--auto-objective and --auto-error-samples require --auto-build");
    if(autoErrorSamplesExplicit && opt.automaticSearch.objective!=SkinnedTetCageAPI::BuildConfigurationObjective::MeanError)
        throw std::runtime_error("--auto-error-samples requires --auto-objective error");
    if(opt.automaticErrorSamplesPerClip<2 || static_cast<std::size_t>(opt.automaticErrorSamplesPerClip)>opt.automaticSearch.maximumValidationPoses)
        throw std::runtime_error("--auto-error-samples must be at least two and fit the automatic pose-pool limit");
    if(opt.automaticSearch.objective==SkinnedTetCageAPI::BuildConfigurationObjective::MeanError &&
        std::find(opt.automaticSearch.requiredPoseCounts.begin(),opt.automaticSearch.requiredPoseCounts.end(),opt.automaticErrorSamplesPerClip)==opt.automaticSearch.requiredPoseCounts.end())
        opt.automaticSearch.requiredPoseCounts.push_back(opt.automaticErrorSamplesPerClip);
    if(opt.automaticBuild)
    {
        const bool budgetQuality=opt.automaticSearch.maximumExportedTets>0 &&
            opt.automaticSearch.objective==SkinnedTetCageAPI::BuildConfigurationObjective::MeanError;
        if(!topologyExplicit && !presetExplicit){preset=SkinnedTetCageAPI::SkeletonConstructionPreset::Aware;presetExplicit=true;}
        opt.poseFeedbackEnabled=true;
        if(!qualityExplicit && !poseQualityExplicit){opt.build.skeletonAdaptive.qualityPolicy=SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequireNormalTransport;poseQualityExplicit=true;}
        opt.poseMinimumVolumeRatio=std::max(1.0e-6,opt.poseMinimumVolumeRatio);
        opt.poseMinimumShape=std::max(1.0e-8,opt.poseMinimumShape);
        if(opt.runtimeUniformSampleCount==0)opt.runtimeUniformSampleCount=129;
        if(!controlExplicit)opt.build.skeletonAdaptive.controlCells=preset==SkinnedTetCageAPI::SkeletonConstructionPreset::Aware?16:8;
        if(!rootExplicit)opt.build.skeletonAdaptive.rootCells=budgetQuality || preset==SkinnedTetCageAPI::SkeletonConstructionPreset::Aware?4:2;
        if(!depthExplicit)opt.build.skeletonAdaptive.maxDepth=budgetQuality || preset==SkinnedTetCageAPI::SkeletonConstructionPreset::Aware?18:8;
        if(!maxTetsExplicit)opt.build.skeletonAdaptive.maxTetCount=budgetQuality || preset==SkinnedTetCageAPI::SkeletonConstructionPreset::Aware?150000:40000;
        if(!starSweepsExplicit)opt.build.skeletonAdaptive.starOptimizationSweeps=2;
        if(!starIterationsExplicit)opt.build.skeletonAdaptive.starOptimizationIterations=16;
        if(!finalPassExplicit)opt.build.skeletonAdaptive.foldRepairFinalPassIterations=512;
        if(finalPassExplicit)opt.automaticSearch.minimumFinalPassIterations=opt.build.skeletonAdaptive.foldRepairFinalPassIterations;
        opt.automaticSearch.allowUniformScaleDqs=opt.automaticDqs;
        if(opt.poseHoldoutSamples>0)opt.automaticSearch.holdoutSamplesPerClip=std::max(opt.automaticSearch.holdoutSamplesPerClip,static_cast<std::size_t>(opt.poseHoldoutSamples));
        if(opt.automaticSearch.maximumInfluences<1 || opt.automaticSearch.preferredInfluenceCount<0 ||
            opt.automaticSearch.maximumValidationEpochs<1 || opt.automaticSearch.maximumValidationEpochs>4 ||
            !std::isfinite(opt.automaticSearch.maximumSeconds) || opt.automaticSearch.maximumSeconds<0)
            throw std::runtime_error("Automatic build limits are invalid");
        if(opt.automaticSearchJson.empty())opt.automaticSearchJson=opt.output.parent_path()/(opt.output.stem().string()+"_search.json");
        if(opt.poseQualityJson.empty())opt.poseQualityJson=opt.output.parent_path()/(opt.output.stem().string()+"_poses.json");
    }
    const bool explicitAdaptive=topologyExplicit && explicitTopology==SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive;
    const bool lodRequest=opt.skeletonCageLodExplicit || !opt.skeletonCagePreserveBones.empty() || !opt.skeletonCageCollapseBones.empty();
    const bool unified=presetExplicit || explicitAdaptive || lodRequest || volumeExplicit || shapeExplicit ||
        repairPassesExplicit || repairBlendExplicit || haloExplicit || motionExplicit || featureExplicit ||
        weldExplicit || weldMotionExplicit || patchExplicit || qualityExplicit || normalExplicit ||
        coverageExplicit || connectivityExplicit || continuityExplicit || branchExplicit || unsupportedRegionExplicit;
    if (unified)
    {
        if (!explicitAdaptive && !presetExplicit &&
            opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::Uniform)
            opt.build.topology.mode = SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive;
        if (opt.build.topology.mode==SkinnedTetCageAPI::TetCageMode::SingleTetrahedron || opt.build.refinement.enableUniformRefinement)
            throw std::runtime_error("Skeleton presets use SkeletonAdaptive; single-tet and Uniform error-refinement controls conflict");
        auto skeletonOptions=opt.build;
        skeletonOptions.topology.mode=SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive;
        auto policies=presetExplicit ? SkinnedTetCageAPI::makeSkeletonConstructionPolicies(preset)
            : SkinnedTetCageAPI::resolveSkeletonConstructionPolicies(skeletonOptions);
        if (normalExplicit)policies.normalPoseMinimumSingularValue=opt.build.skeletonAdaptive.normalPoseMinimumSingularValue;
        if (opt.build.skeletonAdaptive.requirePositiveSampledTets && policies.runtimeQuality==SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::ReportOnly)
            policies.runtimeQuality=SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::PositiveVolume;
        if (regionPassesExplicit || regionMinEdgeExplicit || unsupportedRegionExplicit)
            throw std::runtime_error("Independent region-separation pass, edge, and sample limits do not apply to SkeletonAdaptive; use --skeleton-max-depth/--skeleton-max-tets");
        if (coverageExplicit)policies.boneCoverage=policyOverrides.boneCoverage;
        if (connectivityExplicit)policies.connectivity=policyOverrides.connectivity;
        if (continuityExplicit)policies.jointContinuity=policyOverrides.jointContinuity;
        if (branchExplicit)policies.branchSeparation=policyOverrides.branchSeparation;
        if (qualityExplicit || poseQualityExplicit){const auto q=opt.build.skeletonAdaptive.qualityPolicy;
            policies.runtimeQuality=q==SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::ReportOnly ? SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::ReportOnly :
                q==SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequirePositiveVolume ? SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::PositiveVolume :
                q==SkinnedTetCageAPI::SkeletonAdaptiveQualityPolicy::RequireNormalTransport ? SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::NormalTransport : SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::VolumeRatioAndShape;}
        if (volumeExplicit)policies.minimumRuntimeSignedVolumeRatio=opt.build.skeletonAdaptive.minimumRuntimeSignedVolumeRatio;
        if (shapeExplicit)policies.minimumRuntimeShape=opt.build.skeletonAdaptive.minimumRuntimeShape;
        if ((volumeExplicit || shapeExplicit) && !qualityExplicit && !poseQualityExplicit &&
            policies.runtimeQuality == SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::ReportOnly)
            policies.runtimeQuality = SkinnedTetCageAPI::SkeletonRuntimeQualityPolicy::VolumeRatioAndShape;
        // LOD profiles tune the common construction engine; explicit engine knobs win.
        if (lodRequest && opt.skeletonCageLodLevel>0){const bool fingers=opt.skeletonCageLodLevel==1;
            if (!controlExplicit)opt.build.skeletonAdaptive.controlCells=fingers ? 10 : 7;
            if (!rootExplicit)opt.build.skeletonAdaptive.rootCells=fingers ? 2 : 1;
            if (!depthExplicit)opt.build.skeletonAdaptive.maxDepth=fingers ? 18 : 16;}
        auto& adaptive=opt.build.skeletonAdaptive;
        const auto& regions=opt.build.deformationRegionSeparation;
        if (motionExplicit)adaptive.motionThreshold=regions.motionThreshold;
        if (featureExplicit)adaptive.featureOverlapThreshold=regions.featureOverlapThreshold;
        if (weldExplicit)adaptive.sourceWeldTolerance=regions.sourceWeldTolerance;
        if (weldMotionExplicit)adaptive.sourceWeldMotionTolerance=regions.sourceWeldMotionTolerance;
        if (patchExplicit)adaptive.minMotionPatchAreaFraction=regions.minPatchAreaFraction;
        SkinnedTetCageAPI::applySkeletonConstructionPolicies(opt.build,policies);
    }
    if (unified && SkinnedTetCageAPI::usesDualQuaternion(opt.build.optimization.skinningModel) &&
        (!opt.build.optimization.dualQuaternion.rejectNonRigidMatrices || opt.build.optimization.dualQuaternion.rigidityTolerance>1.e-3))
        throw std::runtime_error("Skeleton construction DQS requires proper-rigid rejection and tolerance <= 1e-3");
    if (!unified && (coverageExplicit || connectivityExplicit || continuityExplicit || branchExplicit))
        throw std::runtime_error("Skeleton policies require --skeleton-preset or --tet-mode skeleton-adaptive");
    if (!opt.skeletonQualityJson.empty() && opt.build.topology.mode != SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive)
        throw std::runtime_error("--write-skeleton-quality requires skeleton construction");

    if (opt.build.refinement.maxPasses < 0) throw std::runtime_error("--levels must be non-negative");
    if (opt.build.topology.initialGrid.cellsX < 1 ||
        opt.build.topology.initialGrid.cellsY < 1 ||
        opt.build.topology.initialGrid.cellsZ < 1)
    {
        throw std::runtime_error("--cells values must all be at least 1");
    }
    requireFiniteNonNegative(
        opt.build.topology.initialGrid.paddingFraction,
        "--padding");
    requireFiniteNonNegative(opt.build.refinement.minSplitEdgeLength, "--min-size");
    requireFiniteNonNegative(opt.build.refinement.maxFrameRmsThreshold, "--reconstruction-error-refine-threshold");
    requireFiniteNonNegative(opt.build.refinement.maxFrameRmsPercentOfDiagonal, "--reconstruction-error-refine-percent");
    requireFiniteNonNegative(opt.build.diagnostics.meanErrorPercentOfDiagonal, "--reconstruction-mean-error-percent");
    requireFiniteNonNegative(opt.build.diagnostics.rmsErrorPercentOfDiagonal, "--reconstruction-rms-error-percent");
    requireFiniteNonNegative(opt.build.diagnostics.maximumErrorPercentOfDiagonal, "--reconstruction-max-error-percent");
    if (opt.build.topology.mode != SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive &&
        opt.build.refinement.maxFrameRmsPercentOfDiagonal > 0.0 &&
        (opt.build.refinement.maxFrameRmsThreshold > 0.0 ||
         !(opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::Adaptive ||
           (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::Uniform && (opt.build.refinement.enableUniformRefinement || opt.build.postOptimizerRefinement.enabled)))))
        throw std::runtime_error("--reconstruction-error-refine-percent requires Adaptive or opted-in Uniform mode and no explicit absolute threshold");
    if (opt.build.refinement.enableUniformRefinement && opt.build.topology.mode != SkinnedTetCageAPI::TetCageMode::Uniform)
        throw std::runtime_error("--uniform-error-refinement requires Uniform mode");
    SampleGpu::detail::validateGpuOptimizerExecution(opt.gpuOptimizerExecution);
    if (opt.build.optimization.budgetCheckInterval < 1)
        throw std::runtime_error("--skin-opt-budget-check-interval must be positive");
    if (opt.build.optimization.stopWhenErrorBudgetsReached &&
        (!opt.build.optimization.enabled ||
         !(opt.build.diagnostics.meanErrorPercentOfDiagonal > 0.0 ||
           opt.build.diagnostics.rmsErrorPercentOfDiagonal > 0.0 ||
           opt.build.diagnostics.maximumErrorPercentOfDiagonal > 0.0 ||
           opt.build.refinement.maxFrameRmsPercentOfDiagonal > 0.0)))
        throw std::runtime_error("--skin-opt-stop-on-error-budgets requires optimization and a positive relative error budget");
    SkinnedTetCageAPI::validatePostOptimizerRefinementOptions(opt.build);
    opt.build.diagnostics.computeReconstructionError = opt.build.diagnostics.computeReconstructionError ||
        opt.build.refinement.maxFrameRmsPercentOfDiagonal > 0.0 ||
        opt.build.diagnostics.meanErrorPercentOfDiagonal > 0.0 ||
        opt.build.diagnostics.rmsErrorPercentOfDiagonal > 0.0 ||
        opt.build.diagnostics.maximumErrorPercentOfDiagonal > 0.0;
    requireFiniteNonNegative(opt.build.cleanup.vertexSnapRadius, "--cage-vertex-snap-radius");
    requireFiniteNonNegative(opt.build.cleanup.degenerateTetVolume6Epsilon, "--degenerate-tet-volume6-epsilon");
    requireFiniteNonNegative(opt.build.skeletonAdaptive.minimumRuntimeSignedVolumeRatio,
        "--skeleton-runtime-min-volume-ratio");
    requireFiniteNonNegative(opt.build.skeletonAdaptive.minimumRuntimeShape,
        "--skeleton-runtime-min-shape");
    requireFiniteNonNegative(opt.poseMinimumVolumeRatio,"--pose-min-volume-ratio");
    requireFiniteNonNegative(opt.poseMinimumShape,"--pose-min-shape");
    if((opt.poseMinimumVolumeRatio>0 || opt.poseMinimumShape>0) && !opt.poseFeedbackEnabled && opt.poseHoldoutSamples==0)
        throw std::runtime_error("Pose validation floors require feedback or an independent holdout");
    if (opt.build.skeletonAdaptive.cageLodDirectTetNeighborLayers < 0)
        throw std::runtime_error("--skeleton-lod-direct-halo must be non-negative");
    if (!std::isfinite(opt.skeletonCageLodSmallBranchAreaFraction) ||
        opt.skeletonCageLodSmallBranchAreaFraction < 0.0 ||
        opt.skeletonCageLodSmallBranchAreaFraction > 1.0)
    {
        throw std::runtime_error(
            "--skeleton-cage-lod-small-branch-area-fraction must be finite and in [0,1]");
    }
    if (opt.build.skeletonAdaptive.runtimeQualityRepairPasses < 0)
        throw std::runtime_error("--skeleton-runtime-repair-passes must be non-negative");
    if (!std::isfinite(opt.build.skeletonAdaptive.runtimeQualityRepairBlend) ||
        opt.build.skeletonAdaptive.runtimeQualityRepairBlend <= 0.0 ||
        opt.build.skeletonAdaptive.runtimeQualityRepairBlend > 1.0)
    {
        throw std::runtime_error("--skeleton-runtime-repair-blend must be finite and in (0,1]");
    }
    if (opt.runtimeKeyIntervalSubdivisions < 1)
        throw std::runtime_error("--runtime-animation-substeps must be positive");
    if (opt.runtimeUniformSampleCount < 0)
        throw std::runtime_error("--runtime-uniform-samples must be non-negative");
    if (!opt.runtimePoseBank.empty() && (opt.automaticBuild || opt.poseFeedbackEnabled || opt.runtimeUniformSampleCount>0))
        throw std::runtime_error("An exact runtime pose bank cannot be combined with automatic search, pose feedback or uniform resampling");
    if (opt.build.skeletonAdaptive.initialCageInfluenceCount<0 ||
        (opt.build.skeletonAdaptive.cageInfluenceCount>0 && opt.build.skeletonAdaptive.initialCageInfluenceCount>opt.build.skeletonAdaptive.cageInfluenceCount) ||
        (opt.automaticBuild && opt.build.skeletonAdaptive.initialCageInfluenceCount>opt.automaticSearch.maximumInfluences))
        throw std::runtime_error("Initial cage influence limit must fit the nonnegative repair/output capacity");
    SkinnedTetCageAPI::validateSkeletonPenaltyContinuationOptions(opt.build.skeletonAdaptive.penaltyContinuation,
        opt.build.skeletonAdaptive.normalPoseMinimumSingularValue);
    if(opt.poseFeedbackValidationSamples<2 || opt.poseFeedback.maximumRebuilds<0)
        throw std::runtime_error("Feedback validation needs at least two samples per clip and a nonnegative rebuild limit");
    if(opt.poseHoldoutSamples<0 || opt.poseHoldoutSamples==1)
        throw std::runtime_error("Independent holdout needs zero or at least two samples per clip");
    if(opt.poseHoldoutSamples>0 && opt.poseQualityJson.empty())
        throw std::runtime_error("--pose-holdout-samples requires --write-pose-quality");

    if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive &&
        SkinnedTetCageAPI::usesDualQuaternion(opt.build.optimization.skinningModel) &&
        (!opt.build.optimization.dualQuaternion.rejectNonRigidMatrices ||
         opt.build.optimization.dualQuaternion.rigidityTolerance > 1.0e-3))
        throw std::runtime_error("SkeletonAdaptive DQS output requires proper-rigid matrices, --dq-reject-non-rigid and --dq-rigidity-tolerance <= 1e-3 to match DXR playback");

    if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SkeletonAdaptive && opt.build.compaction.enabled)
    {
        throw std::runtime_error("SkeletonAdaptive cages cannot be combined with --compact-free-cage-vertices");
    }
    // Unified skeleton construction uses fixed-rest sparse fitting and
    // sampled policy repair. It does not solve selected-pose controls.
    if (opt.build.deformationRegionSeparation.maxRefinementPasses < 0)
        throw std::runtime_error("--region-separation-max-passes must be non-negative");
    requireFiniteNonNegative(opt.build.deformationRegionSeparation.minEdgeLength, "--region-separation-min-edge");
    requireFiniteNonNegative(opt.build.deformationRegionSeparation.motionThreshold, "--region-separation-motion-threshold");
    requireFiniteNonNegative(opt.build.deformationRegionSeparation.sourceWeldTolerance, "--region-separation-source-weld-tolerance");
    requireFiniteNonNegative(opt.build.deformationRegionSeparation.sourceWeldMotionTolerance, "--region-separation-source-weld-motion-tolerance");
    if (!std::isfinite(opt.build.deformationRegionSeparation.featureOverlapThreshold) ||
        opt.build.deformationRegionSeparation.featureOverlapThreshold < 0.0 ||
        opt.build.deformationRegionSeparation.featureOverlapThreshold > 1.0)
    {
        throw std::runtime_error("--region-separation-feature-overlap must be finite and in [0,1]");
    }
    if (!std::isfinite(opt.build.deformationRegionSeparation.minPatchAreaFraction) ||
        opt.build.deformationRegionSeparation.minPatchAreaFraction < 0.0 ||
        opt.build.deformationRegionSeparation.minPatchAreaFraction > 1.0)
    {
        throw std::runtime_error("--region-separation-min-area-fraction must be finite and in [0,1]");
    }
    if (opt.build.deformationRegionSeparation.maxMotionSamples < 0 ||
        opt.build.deformationRegionSeparation.maxMotionSamples == 1)
    {
        throw std::runtime_error(
            "--region-separation-max-motion-samples must be 0 or at least 2");
    }
    requireFiniteNonNegative(opt.build.topology.singleTet.containmentEpsilon, "--single-tet-containment-epsilon");
    if (opt.build.topology.singleTet.shrinkPasses < 1) throw std::runtime_error("--single-tet-shrink-passes must be positive");
    if (opt.build.execution.threadCount < 0) throw std::runtime_error("--threads must be non-negative");
    if (opt.build.skinning.laplacianIterations < 0) throw std::runtime_error("--skin-init-laplacian-iterations must be non-negative");
    requireFiniteNonNegative(opt.build.skinning.laplacianTolerance, "--skin-init-laplacian-tolerance");
    if (opt.build.optimization.iterations < 0) throw std::runtime_error("--skin-opt-iterations must be non-negative");
    if (opt.build.optimization.batchFrames <= 0) throw std::runtime_error("--skin-opt-batch-frames must be positive");
    if (opt.build.optimization.batchFragments <= 0) throw std::runtime_error("--skin-opt-batch-fragments must be positive");
    if (!std::isfinite(opt.build.optimization.learningRate) || !(opt.build.optimization.learningRate > 0.0)) throw std::runtime_error("--skin-opt-learning-rate must be positive and finite");
    requireFiniteNonNegative(opt.build.optimization.initialNoise, "--skin-opt-init-noise");
    requireFiniteNonNegative(opt.build.optimization.weightDecay, "--skin-opt-weight-decay");
    if (!std::isfinite(opt.build.optimization.priority.mix) || opt.build.optimization.priority.mix < 0.0 || opt.build.optimization.priority.mix > 1.0) throw std::runtime_error("--skin-opt-priority-mix must be finite and in [0,1]");
    requireFiniteNonNegative(opt.build.optimization.priority.alpha, "--skin-opt-priority-alpha");
    if (opt.build.optimization.priority.refreshInterval < 0) throw std::runtime_error("--skin-opt-priority-refresh must be non-negative");
    if (opt.build.optimization.priority.warmupIterations < 0) throw std::runtime_error("--skin-opt-priority-warmup must be non-negative");
    if (opt.build.optimization.priority.finalUniformIterations < 0) throw std::runtime_error("--skin-opt-priority-final-uniform must be non-negative");
    requireFiniteNonNegative(opt.build.optimization.priority.epsilon, "--skin-opt-priority-epsilon");
    if (!std::isfinite(opt.build.optimization.dualQuaternion.normalizeEpsilon) || opt.build.optimization.dualQuaternion.normalizeEpsilon <= 0.0) throw std::runtime_error("--skin-opt-dq-normalize-epsilon must be positive and finite");
    requireFiniteNonNegative(opt.build.optimization.dualQuaternion.gradientClip, "--skin-opt-dq-gradient-clip");
    requireFiniteNonNegative(opt.build.optimization.dualQuaternion.rigidityTolerance, "--skin-opt-dq-rigidity-tolerance");
    requireFiniteNonNegative(opt.build.compaction.occupiedBoundsPadding, "--free-vertex-compaction-padding");
    if (!std::isfinite(opt.build.compaction.maxMoveFraction) || opt.build.compaction.maxMoveFraction <= 0.0) throw std::runtime_error("--free-vertex-compaction-max-move-fraction must be finite and positive");
    if (!std::isfinite(opt.build.compaction.minVolumeRatio) || opt.build.compaction.minVolumeRatio < 0.0 || opt.build.compaction.minVolumeRatio > 1.0) throw std::runtime_error("--free-vertex-compaction-min-volume-ratio must be finite and in [0,1]");
    requireFiniteNonNegative(opt.build.compaction.minAltitudeRatio, "--free-vertex-compaction-min-altitude-ratio");
    requireFiniteNonNegative(opt.build.compaction.containmentEpsilon, "--free-vertex-compaction-containment-epsilon");
    if (opt.build.compaction.binarySearchIterations < 1) throw std::runtime_error("--free-vertex-compaction-iterations must be positive");
    requireFiniteNonNegative(opt.reconstructionErrorColorMax, "--reconstruction-error-color-max");
    requireFiniteNonNegative(opt.vertexErrorColorMax, "--vertex-error-color-max");
    requireFiniteNonNegative(opt.clippedTetSurfacePlaneOffset, "--clipped-surface-plane-offset");
    requireFiniteNonNegative(opt.surfaceExclusion.boneWeightThreshold, "--exclude-bone-weight-threshold");
    requireFiniteNonNegative(opt.surfaceExclusion.boundaryBindingEpsilon, "--boundary-binding-epsilon");

    if (opt.build.topology.mode == SkinnedTetCageAPI::TetCageMode::SingleTetrahedron && opt.build.refinement.maxPasses != 3)
    {
        // maxLevels is ignored in single-tet mode. Do not fail; keep CLI scripts simple.
    }

    return opt;
}

SkinnedTetCageAPI::BuildOptions poseValidationOptions(const ProgramOptions& options)
{
    auto validation=options.build;
    validation.skeletonAdaptive.minimumRuntimeSignedVolumeRatio=std::max(
        validation.skeletonAdaptive.minimumRuntimeSignedVolumeRatio,options.poseMinimumVolumeRatio);
    validation.skeletonAdaptive.minimumRuntimeShape=std::max(
        validation.skeletonAdaptive.minimumRuntimeShape,options.poseMinimumShape);
    return validation;
}

} // namespace SampleCLI
