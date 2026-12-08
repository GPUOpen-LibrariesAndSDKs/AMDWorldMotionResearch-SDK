// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Converts the sample's cage/fragment OBJ records plus optional glTF animation
// data into one validated CPU Scene. Besides parsing, this file computes real
// cross-tet continuation edges, border-snap masks, and copied-face safety tets;
// it never welds deformation-region vertex copies or allocates GPU resources.
//
// Reading map: parse the cage and its skin/error records; parse each fragment
// and per-face provenance; validate the optional GLB material/animation bridge;
// construct exact shared-index face adjacency; classify true fragment-border
// continuation; finally audit geometrically coincident copied faces and mark
// direct-safety candidates. Exact slider zero can suspend those candidates for
// a deliberate pure-tet diagnostic. Each stage preserves original tet ownership.

#include "../../utilities/SkeletonAdaptiveQuality.h"
#include "SceneLoader.h"
#include "../../utilities/RendererMath.h"
#include "TetCageDqsObservedMetadata.h"
#include "TetCageRuntimeDqs.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <unordered_map>

using SampleMath::Vec3;

namespace
{
using sample_utilities::geometry::TetFaceIncidence;
using sample_utilities::geometry::Vec2d;
using sample_utilities::geometry::WeldedMiniMeshVertex;
using sample_utilities::geometry::LocalBoundaryEdge;
using sample_utilities::geometry::MicroMeshBoundaryTopology;
using sample_utilities::geometry::SharedBoundaryEdgeRef;
using sample_utilities::geometry::SharedBoundaryEdgeGroup;
using sample_utilities::geometry::SharedFaceFrame;
using sample_utilities::geometry::CopiedFaceInterfaceMatch;
using sample_utilities::geometry::TetFaceCorners;
using sample_utilities::geometry::geometricTetFaceKey;
using sample_utilities::geometry::appendUnsafeCopiedFaceVertexPairs;
using sample_utilities::geometry::squaredDistance;
using sample_utilities::geometry::quantizedCellCoordinate;
using sample_utilities::geometry::buildMicroMeshBoundaryTopology;
using sample_utilities::geometry::projectToSharedFace;
using sample_utilities::geometry::signedDistanceToSharedFace;
using sample_utilities::geometry::boundaryEdgeLiesOnAugmentedSharedFace;
using sample_utilities::geometry::projectedSegmentsSharePositiveOverlap;
using sample_utilities::geometry::sortedTetFaceVertexIndices;
using sample_utilities::geometry::normalizedBoneWeightTotalVariation;
using sample_utilities::geometry::trim;
using sample_utilities::geometry::storeTetReconstructionError;
using sample_utilities::geometry::parseTetReconstructionErrorRecord;
using sample_utilities::geometry::markSharedBoundaryEdge;
using sample_utilities::geometry::updateUnsafeCopiedFaceBoneWeightDiagnostics;
using sample_utilities::geometry::dot2;
using sample_utilities::geometry::cross2;
using sample_utilities::geometry::length2;


std::streamoff streamSize(std::ifstream& file)
{
    const std::streampos original = file.tellg();
    file.seekg(0, std::ios::end);
    const std::streampos end = file.tellg();
    file.clear();
    file.seekg(original);
    if (end == std::streampos(-1)) return 0;
    return static_cast<std::streamoff>(end);
}

void reportTextFileProgress(
    std::ifstream& file,
    std::streamoff byteCount,
    std::size_t lineCount,
    const StartupProgressCallback& progress,
    const char* status)
{
    if (!progress || (lineCount & 4095u) != 0u || byteCount <= 0) return;
    const std::streampos position = file.tellg();
    if (position == std::streampos(-1)) return;
    const double fraction = std::clamp(
        static_cast<double>(static_cast<std::streamoff>(position)) /
            static_cast<double>(byteCount),
        0.0,
        1.0);
    reportStartupProgress(progress, static_cast<float>(fraction), status);
}

struct ObjFaceRef
{
    int vertex = -1;
    int texcoord = -1;
    int normal = -1;
};

int parseObjElementIndex(const std::string& text, int count, const char* what)
{
    if (text.empty()) return -1;
    int idx = std::stoi(text);
    if (idx < 0) idx = count + idx + 1;
    if (idx <= 0 || idx > count) throw std::runtime_error(std::string("OBJ ") + what + " index out of range.");
    return idx - 1;
}

ObjFaceRef parseObjFaceRef(
    const std::string& token,
    int vertexCount,
    int texcoordCount,
    int normalCount)
{
    ObjFaceRef r;
    const std::size_t s0 = token.find('/');
    if (s0 == std::string::npos)
    {
        r.vertex = parseObjElementIndex(token, vertexCount, "vertex");
        return r;
    }

    const std::string vertexText = token.substr(0, s0);
    if (vertexText.empty()) throw std::runtime_error("OBJ face record is missing a vertex index.");
    r.vertex = parseObjElementIndex(vertexText, vertexCount, "vertex");
    const std::size_t s1 = token.find('/', s0 + 1);
    if (s1 == std::string::npos)
    {
        const std::string texcoordText = token.substr(s0 + 1);
        if (!texcoordText.empty())
            r.texcoord = parseObjElementIndex(texcoordText, texcoordCount, "texture coordinate");
    }
    else
    {
        const std::string texcoordText = token.substr(s0 + 1, s1 - s0 - 1);
        if (!texcoordText.empty())
            r.texcoord = parseObjElementIndex(texcoordText, texcoordCount, "texture coordinate");
        const std::string normalText = token.substr(s1 + 1);
        if (!normalText.empty()) r.normal = parseObjElementIndex(normalText, normalCount, "normal");
    }
    return r;
}

std::vector<GltfSkinning::Influence> defaultInfluence()
{
    return std::vector<GltfSkinning::Influence>{ GltfSkinning::Influence{ 0, 1.0f } };
}

int parseTetIndexFromGroup(const std::string& groupName)
{
    // Both builders author zero-based ownership in the name. An OBJ object
    // and its group may name the same tet; neither declaration is a counter.
    // Multiple group names may include ordinary labels alongside one tet owner.
    std::istringstream names(groupName);
    std::string name;
    int result = -1;
    while (names >> name)
    {
        if (!name.empty() && name.front() == '#') break;
        std::size_t start = 0u;
        if (name.compare(0, 12, "clipped_tet_") == 0) start = 12u;
        else if (name.compare(0, 4, "tet_") == 0) start = 4u;
        else continue;

        if (start == name.size())
            throw std::runtime_error("Missing index in tet group '" + name + "'.");
        int index = 0;
        for (std::size_t digit = start; digit < name.size(); ++digit)
        {
            const unsigned char c = static_cast<unsigned char>(name[digit]);
            if (!std::isdigit(c))
                throw std::runtime_error("Invalid index in tet group '" + name + "'.");
            const int value = c - static_cast<unsigned char>('0');
            if (index > (std::numeric_limits<int>::max() - value) / 10)
                throw std::runtime_error("Index overflow in tet group '" + name + "'.");
            index = index * 10 + value;
        }
        if (result >= 0 && result != index)
            throw std::runtime_error("Conflicting tet owners in group '" + groupName + "'.");
        result = index;
    }
    return result;
}

std::vector<std::string> splitWords(const std::string& s)
{
    std::istringstream is(s);
    std::vector<std::string> out;
    std::string w;
    while (is >> w) out.push_back(w);
    return out;
}

void parseSkinRecord(
    const std::string& line,
    std::unordered_map<int, std::vector<GltfSkinning::Influence>>& skinRecords)
{
    std::istringstream is(line);
    std::string tag;
    is >> tag;
    if (tag == "#")
    {
        std::string sub;
        is >> sub;
        if (sub != "skin") return;
        is >> tag;
        if (tag != "v") return;
    }
    else if (tag != "vw" && tag != "bw" && tag != "skin")
    {
        return;
    }

    // Builder files normally use either
    //     vw <vertex> <bone> <weight> ...
    // or the comment form
    //     # skin v <vertex> <bone> <weight> ...
    // Accept a non-comment "skin v ..." record as well so that small hand-made
    // test files and future exporters do not need a separate parser branch.
    if (tag == "skin")
    {
        const std::streampos before = is.tellg();
        std::string maybeVertexToken;
        if (is >> maybeVertexToken)
        {
            if (maybeVertexToken != "v")
            {
                is.clear();
                if (before != std::streampos(-1)) is.seekg(before);
            }
        }
        else
        {
            is.clear();
        }
    }

    int oneBasedVertex = 0;
    is >> oneBasedVertex;
    if (!is || oneBasedVertex <= 0) return;

    std::vector<GltfSkinning::Influence> inf;
    bool explicitZero = false;
    while (true)
    {
        int bone = 0;
        float weight = 0.0f;
        is >> bone >> weight;
        if (!is) break;
        if (weight == 0.0f) explicitZero = true;
        if (weight > 0.0f) inf.push_back({ bone, weight });
    }
    float sum = 0.0f;
    for (const auto& x : inf) sum += x.weight;
    if (sum > 0.0f)
    {
        for (auto& x : inf) x.weight /= sum;
        skinRecords[oneBasedVertex - 1] = std::move(inf);
    }
    else if (explicitZero)
        skinRecords.emplace(oneBasedVertex - 1,std::vector<GltfSkinning::Influence>{});
}


bool isTetReconstructionErrorTag(const std::string& tag)
{
    // `te` is the current SkinnedTetCageBuilder record. Longer,
    // self-describing spellings are accepted for hand-authored files.
    return tag == "te" || tag == "tet_reconstruction_error" ||
           tag == "tet_reconstruction_rms_error" || tag == "reconstruction_error" ||
           tag == "reconstruction_rms_error";
}


void loadCageObj(
    const std::string& path,
    std::vector<Vec3>& vertices,
    std::vector<Tet>& tets,
    std::vector<float>& tetReconstructionErrors,
    bool& hasTetReconstructionErrors,
    std::vector<std::uint8_t>& cageLodDirectRequiredTets,
    bool& hasSkeletonCageLod,
    std::vector<std::uint8_t>& adaptiveTetReasons,
    bool& hasAdaptiveQuality,
    std::unordered_map<int, std::vector<GltfSkinning::Influence>>& skinRecords,
    tet_cage_sample::RuntimeSkinningModel& skinningModel,
    float& minimumDqRealNorm,
    std::vector<std::uint32_t>& cageVertexDqReferenceBones,
    sample_utilities::SkinningBinding& binding,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Loading cage OBJ geometry and bone assignments");
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open cage OBJ: " + path);
    const std::streamoff byteCount = streamSize(file);

    std::string line;
    std::map<int, std::uint8_t> cageLodDirectRecords;
    std::map<int, std::uint8_t> adaptiveRecords;
    bool adaptiveVersionSeen = false;
    tet_cage_sample::CageDqsMetadata dqsMetadata;
    sample_utilities::ObservedSkinningBinding observedBinding;
    std::size_t sequentialTetErrorIndex = 0;
    std::size_t lineCount = 0u;
    while (std::getline(file, line))
    {
        ++lineCount;
        reportTextFileProgress(
            file,
            byteCount,
            lineCount,
            progress,
            "Loading cage OBJ geometry and bone assignments");
        // Scene-local parser consumes the strict skm, dqmin, and dqr records;
        // all ordinary OBJ/custom records remain owned by this loader.
        tet_cage_sample::parseCageDqsMetadataLine(dqsMetadata, line);
        sample_utilities::parseSkinningBindingLine(observedBinding, line);
        line = trim(line);
        if (line.empty()) continue;
        if (line[0] == '#')
        {
            const std::string uncommented = trim(line.substr(1));
            std::istringstream cis(uncommented);
            std::string ctag;
            cis >> ctag;
            if (isTetReconstructionErrorTag(ctag))
                parseTetReconstructionErrorRecord(cis, sequentialTetErrorIndex, tetReconstructionErrors, hasTetReconstructionErrors);
            else
                parseSkinRecord(line, skinRecords);
            continue;
        }

        std::istringstream is(line);
        std::string tag;
        is >> tag;
        if (tag == "v")
        {
            Vec3 v;
            is >> v.x >> v.y >> v.z;
            if (!is) throw std::runtime_error("Invalid v record in cage OBJ.");
            vertices.push_back(v);
        }
        else if (tag == "rv" || tag == "bp")
            throw std::runtime_error("Cage OBJ requires a single rest-space geometry stream.");
        else if (tag == "t")
        {
            Tet tet;
            for (int k = 0; k < 4; ++k)
            {
                int idx = 0;
                is >> idx;
                if (!is || idx <= 0 || idx > static_cast<int>(vertices.size()))
                    throw std::runtime_error("Invalid t record in cage OBJ.");
                tet.v[k] = idx - 1;
            }
            tets.push_back(tet);
        }
        else if (isTetReconstructionErrorTag(tag))
        {
            parseTetReconstructionErrorRecord(is, sequentialTetErrorIndex, tetReconstructionErrors, hasTetReconstructionErrors);
        }
        else if (tag == "saq_version")
        {
            int version = 0; std::string extra;
            is >> version;
            if (!is || version != 1 || adaptiveVersionSeen || (is >> extra))
                throw std::runtime_error("Invalid or duplicate saq_version in cage OBJ");
            adaptiveVersionSeen = true;
        }
        else if (tag == "saq")
        {
            int index = 0, reasons = -1; std::string extra;
            is >> index >> reasons;
            if (!is || index < 1 || reasons < 0 || !sample_utilities::validSkeletonAdaptiveQualityReasons(reasons) || (is >> extra) ||
                !adaptiveRecords.emplace(index-1,static_cast<std::uint8_t>(reasons)).second)
                throw std::runtime_error("Invalid or duplicate saq record in cage OBJ");
        }
        else if (tag == "sld")
        {
            int oneBasedTet = 0;
            int directRequired = -1;
            is >> oneBasedTet >> directRequired;
            if (!is || oneBasedTet <= 0 ||
                (directRequired != 0 && directRequired != 1))
            {
                throw std::runtime_error("Invalid sld record in cage OBJ.");
            }
            if (!cageLodDirectRecords.emplace(
                    oneBasedTet - 1,
                    static_cast<std::uint8_t>(directRequired)).second)
            {
                throw std::runtime_error("Duplicate sld record in cage OBJ.");
            }
        }
        else if (tag == "vw" || tag == "bw" || tag == "skin")
        {
            parseSkinRecord(line, skinRecords);
        }
    }

    binding = sample_utilities::finishSkinningBinding(observedBinding);
    if (vertices.empty()) throw std::runtime_error("Cage OBJ contains no vertices.");
    if (tets.empty()) throw std::runtime_error("Cage OBJ contains no t records.");
    cageVertexDqReferenceBones =
        tet_cage_sample::validateAndOrderCageDqsMetadata(
            dqsMetadata, vertices.size());
    skinningModel = dqsMetadata.model;
    minimumDqRealNorm =
        tet_cage_sample::usesDualQuaternion(skinningModel)
            ? dqsMetadata.minimumRealBlendNorm : 0.0f;
    hasAdaptiveQuality = adaptiveVersionSeen;
    if (!hasAdaptiveQuality)
    {
        for (auto it = skinRecords.begin(); it != skinRecords.end(); )
            if (it->second.empty()) it = skinRecords.erase(it); else ++it;
    }
    if (tet_cage_sample::usesDualQuaternion(skinningModel))
    {
        if (skinRecords.size() != vertices.size())
        {
            throw std::runtime_error(
                "A DQS cage requires one usable explicit vw record per cage vertex.");
        }
        for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex)
        {
            if (skinRecords.find(static_cast<int>(vertex)) == skinRecords.end())
                throw std::runtime_error(
                    "A DQS cage has a missing indexed vw record.");
        }
    }
    if (!adaptiveVersionSeen && !adaptiveRecords.empty())
        throw std::runtime_error("Cage saq records require saq_version 1");
    if (hasAdaptiveQuality)
    {
        if (adaptiveRecords.size() != tets.size())
            throw std::runtime_error("Incomplete cage saq table");
        adaptiveTetReasons.resize(tets.size());
        for (std::size_t t = 0; t < tets.size(); ++t)
        {
            const auto found = adaptiveRecords.find(static_cast<int>(t));
            if (found == adaptiveRecords.end()) throw std::runtime_error("Missing cage saq tet index");
            adaptiveTetReasons[t] = found->second;
        }
        // Sampled quality reasons apply to the asset-declared LBS or DQS model.
        // Keep complete explicit static rows for either skinning path.
    }
    hasSkeletonCageLod = !cageLodDirectRecords.empty();
    if (hasSkeletonCageLod)
    {
        if (cageLodDirectRecords.size() != tets.size())
        {
            throw std::runtime_error(
                "Cage OBJ has an incomplete sld table; provide exactly one cage-LOD direct flag per t record.");
        }
        cageLodDirectRequiredTets.resize(tets.size(), 0u);
        for (std::size_t tet = 0; tet < tets.size(); ++tet)
        {
            const auto found = cageLodDirectRecords.find(static_cast<int>(tet));
            if (found == cageLodDirectRecords.end())
                throw std::runtime_error("Cage OBJ sld table has a missing tet index.");
            cageLodDirectRequiredTets[tet] = found->second;
        }
    }
    reportStartupProgress(progress, 1.0f, "Cage OBJ loaded");
}


void loadReconstructionErrorObj(
    const std::string& path,
    std::vector<float>& tetReconstructionErrors,
    bool& hasTetReconstructionErrors,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Loading reconstruction-error records");
    if (path.empty())
    {
        reportStartupProgress(progress, 1.0f, "Using reconstruction-error records from cage OBJ");
        return;
    }
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open reconstruction-error OBJ: " + path);
    const std::streamoff byteCount = streamSize(file);

    // This OBJ is usually the visualization written by the builder's
    // --write-reconstruction-error-colors option. It duplicates tet faces for
    // coloring and does not contain the skin/tet data needed for rendering, so
    // this loader intentionally ignores geometry and imports only `te` records.
    // Explicit file + zero imported records is treated as an authoring error.
    std::string line;
    std::size_t sequentialTetErrorIndex = 0;
    bool sawTeRecord = false;
    std::size_t lineCount = 0u;
    while (std::getline(file, line))
    {
        ++lineCount;
        reportTextFileProgress(
            file,
            byteCount,
            lineCount,
            progress,
            "Loading reconstruction-error records");
        line = trim(line);
        if (line.empty()) continue;
        if (line[0] == '#')
        {
            const std::string uncommented = trim(line.substr(1));
            std::istringstream cis(uncommented);
            std::string ctag;
            cis >> ctag;
            if (isTetReconstructionErrorTag(ctag))
            {
                sawTeRecord = true;
                parseTetReconstructionErrorRecord(cis, sequentialTetErrorIndex, tetReconstructionErrors, hasTetReconstructionErrors);
            }
            continue;
        }
        std::istringstream is(line);
        std::string tag;
        is >> tag;
        if (isTetReconstructionErrorTag(tag))
        {
            sawTeRecord = true;
            parseTetReconstructionErrorRecord(is, sequentialTetErrorIndex, tetReconstructionErrors, hasTetReconstructionErrors);
        }
    }

    if (!sawTeRecord)
        throw std::runtime_error("Reconstruction-error OBJ contains no te records: " + path);
    reportStartupProgress(progress, 1.0f, "Reconstruction-error records loaded");
}

void loadFragmentsObj(
    const std::string& path,
    const std::string& cagePath,
    std::vector<MicroMesh>& microMeshes,
    std::size_t expectedTetCount,
    float& clippedSurfacePlaneOffset,
    const sample_utilities::SkinningBinding& binding,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Loading clipped-fragment OBJ geometry and material records");
    clippedSurfacePlaneOffset = 0.0f;
    bool sawClippedSurfacePlaneOffset = false;

    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open clipped-fragment OBJ: " + path);
    const std::streamoff byteCount = streamSize(file);

    std::vector<Vec3> globalVertices;
    std::vector<Vec3> globalNormals;
    std::vector<std::array<float, 2>> globalTexcoords;
    std::unordered_map<int, Vec3> globalColors;
    std::unordered_map<int, std::array<float, 4>> globalTangents;
    struct GlobalGenericAttribute
    {
        int componentCount = 0;
        std::unordered_map<int, std::vector<float>> valuesByVertex;
    };
    std::map<std::string, GlobalGenericAttribute> globalGenericAttributes;
    std::unordered_map<int, std::vector<GltfSkinning::Influence>> globalSkinRecords;

    struct GlobalTriangleRef
    {
        int tetIndex = -1;
        uint32_t localTriangleIndex = 0;
    };

    int currentTet = -1;
    std::vector<std::map<std::tuple<int, int, int>, uint32_t>> remaps;
    std::vector<std::vector<int>> originalObjVertexForLocalVertex;
    std::vector<GlobalTriangleRef> globalTriangleRefs;
    std::size_t emittedFaceCount = 0u;
    std::unordered_map<std::size_t, int> pendingSourceTriangleRecords;
    bool adaptiveVersionSeen = false;
    std::map<std::size_t,std::uint8_t> adaptiveFaceRecords;
    FragmentTriangleProvenance pendingFaceProvenance;
    bool hasPendingFaceProvenance = false;
    std::int8_t pendingTangentFrameStatus = 2;
    bool hasPendingTangentFrameStatus = false;

    auto ensureTet = [&](int tetIndex, const std::string& groupName,
                         std::size_t lineNumber)
    {
        if (tetIndex < 0) tetIndex = 0;
        if (static_cast<std::size_t>(tetIndex) >= expectedTetCount)
        {
            std::ostringstream os;
            os << "Asset-pair mismatch: clipped-fragment OBJ '" << path
               << "' at line " << lineNumber << " references group '"
               << groupName << "' with zero-based tet index " << tetIndex
               << ", which requires at least "
               << (static_cast<std::size_t>(tetIndex) + 1u)
               << " tetrahedra, but rest cage OBJ '" << cagePath
               << "' contains " << expectedTetCount << " t records";
            if (expectedTetCount != 0u)
                os << " (valid tet-index range: 0.."
                   << (expectedTetCount - 1u) << ')';
            os << ". Pass --rest-cage with the cage used to generate this "
                  "fragment OBJ, or regenerate both files from the same "
                  "builder output.";
            throw std::runtime_error(os.str());
        }

        // Builders emit tet_XXXXXX or clipped_tet_N ownership names, possibly
        // on both o and g records. Keep one local-index remap per
        // tet so that repeated OBJ vertex/normal pairs become a single
        // mini-mesh vertex inside that tet's BLAS, but do not deduplicate across
        // tets because adjacent tets can animate the shared source surface
        // differently.
        currentTet = tetIndex;
    };

    microMeshes.resize(expectedTetCount);
    remaps.resize(expectedTetCount);
    originalObjVertexForLocalVertex.resize(expectedTetCount);

    auto assignSourceTriangle = [&](std::size_t oneBasedTriangleOrdinal, int sourceTriangle)
    {
        if (oneBasedTriangleOrdinal == 0u || sourceTriangle < 0)
            throw std::runtime_error("Invalid st record in clipped-fragment OBJ.");

        if (oneBasedTriangleOrdinal > globalTriangleRefs.size())
        {
            const auto inserted = pendingSourceTriangleRecords.emplace(oneBasedTriangleOrdinal, sourceTriangle);
            if (!inserted.second && inserted.first->second != sourceTriangle)
                throw std::runtime_error("Conflicting st records for one clipped-fragment triangle.");
            return;
        }

        const GlobalTriangleRef& ref = globalTriangleRefs[oneBasedTriangleOrdinal - 1u];
        MicroMesh& mesh = microMeshes[static_cast<std::size_t>(ref.tetIndex)];
        if (ref.localTriangleIndex >= mesh.sourceTriangleForTriangle.size())
            throw std::runtime_error("Internal clipped-fragment triangle mapping is out of range.");
        int& destination = mesh.sourceTriangleForTriangle[ref.localTriangleIndex];
        if (destination >= 0 && destination != sourceTriangle)
            throw std::runtime_error("Conflicting st records for one clipped-fragment triangle.");
        destination = sourceTriangle;
    };

    sample_utilities::ObservedSkinningBinding observedBinding;
    std::string line;
    std::size_t lineCount = 0u;
    while (std::getline(file, line))
    {
        ++lineCount;
        reportTextFileProgress(
            file,
            byteCount,
            lineCount,
            progress,
            "Loading clipped-fragment OBJ geometry and material records");
        sample_utilities::parseSkinningBindingLine(observedBinding, line);
        line = trim(line);
        if (line.empty()) continue;
        if (line[0] == '#')
        {
            // Fragment skinning records are normally written as "vw" lines,
            // but accept the same "# skin v ..." comment form supported by the
            // cage loader. The current builder also writes the exact augmented
            // clipping offset used for these fragments.
            parseSkinRecord(line, globalSkinRecords);

            std::istringstream commentStream(trim(line.substr(1)));
            std::string commentTag;
            commentStream >> commentTag;
            if (commentTag == "clipped_surface_plane_offset")
            {
                float value = 0.0f;
                commentStream >> value;
                if (!commentStream || !std::isfinite(value) || value < 0.0f)
                {
                    throw std::runtime_error(
                        "Invalid clipped_surface_plane_offset comment in clipped-fragment OBJ.");
                }
                if (sawClippedSurfacePlaneOffset &&
                    std::fabs(value - clippedSurfacePlaneOffset) >
                        std::max(1.0e-12f, std::max(value, clippedSurfacePlaneOffset) * 1.0e-5f))
                {
                    throw std::runtime_error(
                        "Conflicting clipped_surface_plane_offset comments in clipped-fragment OBJ.");
                }
                clippedSurfacePlaneOffset = value;
                sawClippedSurfacePlaneOffset = true;
            }
            continue;
        }

        std::istringstream is(line);
        std::string tag;
        is >> tag;
        if (tag == "v")
        {
            Vec3 v;
            is >> v.x >> v.y >> v.z;
            if (!is || !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
                throw std::runtime_error("Invalid v record in clipped-fragment OBJ.");
            globalVertices.push_back(v);
            // Static builder/DXR convention: v x y z r g b [a]. Indexed vc
            // records override inline RGB, including when written after faces.
            std::vector<float> extra;
            while (true)
            {
                is >> std::ws;
                if (is.peek() == std::char_traits<char>::eof() || is.peek() == '#') break;
                float component = 0.0f;
                if (!(is >> component) || !std::isfinite(component))
                    throw std::runtime_error("Invalid inline RGB in clipped-fragment OBJ.");
                extra.push_back(component);
                if (extra.size() > 4u)
                    throw std::runtime_error("Too many inline vertex components in clipped-fragment OBJ.");
            }
            if (extra.size() >= 3u)
                globalColors.emplace(static_cast<int>(globalVertices.size() - 1u),
                    Vec3{extra[0], extra[1], extra[2]});
            else if (extra.size() == 2u)
                throw std::runtime_error("Incomplete inline RGB in clipped-fragment OBJ.");
            // A single extra component is OBJ homogeneous w; preserve
            // the established XYZ-only geometry interpretation and white color.

        }
        else if (tag == "rv" || tag == "bp")
            throw std::runtime_error("Fragment OBJ requires a single rest-space geometry stream.");
        else if (tag == "vn")
        {
            Vec3 n;
            is >> n.x >> n.y >> n.z;
            if (!is) throw std::runtime_error("Invalid vn record in clipped-fragment OBJ.");
            n = SampleMath::normalize(n);
            if (!(SampleMath::length(n) > 1.0e-6f))
                n = Vec3{ 0.0f, 1.0f, 0.0f };
            globalNormals.push_back(n);
        }
        else if (tag == "vt")
        {
            std::array<float, 2> uv{};
            is >> uv[0] >> uv[1];
            if (!is) throw std::runtime_error("Invalid vt record in clipped-fragment OBJ.");
            globalTexcoords.push_back(uv);
        }
        else if (tag == "vc")
        {
            int oneBasedVertex = 0;
            Vec3 color;
            is >> oneBasedVertex >> color.x >> color.y >> color.z;
            if (!is || oneBasedVertex <= 0 ||
                oneBasedVertex > static_cast<int>(globalVertices.size()) ||
                !std::isfinite(color.x) || !std::isfinite(color.y) || !std::isfinite(color.z))
            {
                throw std::runtime_error("Invalid vc record in clipped-fragment OBJ.");
            }
            globalColors[oneBasedVertex - 1] = color;
        }
        else if (tag == "tg")
        {
            int oneBasedVertex = 0;
            std::array<float, 4> tangent{};
            is >> oneBasedVertex >> tangent[0] >> tangent[1] >> tangent[2] >> tangent[3];
            if (!is || oneBasedVertex <= 0 ||
                oneBasedVertex > static_cast<int>(globalVertices.size()))
            {
                throw std::runtime_error("Invalid tg record in clipped-fragment OBJ.");
            }
            globalTangents[oneBasedVertex - 1] = tangent;
        }
        else if (tag == "va")
        {
            int oneBasedVertex = 0;
            std::string name;
            int componentCount = 0;
            is >> oneBasedVertex >> name >> componentCount;
            if (!is || oneBasedVertex <= 0 ||
                oneBasedVertex > static_cast<int>(globalVertices.size()) ||
                name.empty() || componentCount <= 0 || componentCount > 64)
            {
                throw std::runtime_error("Invalid va record header in clipped-fragment OBJ.");
            }

            std::vector<float> values(static_cast<std::size_t>(componentCount));
            for (int component = 0; component < componentCount; ++component)
                is >> values[static_cast<std::size_t>(component)];
            if (!is) throw std::runtime_error("Invalid va values in clipped-fragment OBJ.");

            GlobalGenericAttribute& attribute = globalGenericAttributes[name];
            if (attribute.componentCount != 0 &&
                attribute.componentCount != componentCount)
            {
                throw std::runtime_error(
                    "Conflicting component counts for va attribute '" + name + "'.");
            }
            attribute.componentCount = componentCount;
            attribute.valuesByVertex[oneBasedVertex - 1] = std::move(values);
        }
        else if (tag == "vw" || tag == "bw" || tag == "skin")
        {
            // Custom SkinnedTetCageBuilder record:
            //     vw <1-based-obj-vertex> <boneID> <weight> ...
            parseSkinRecord(line, globalSkinRecords);
        }
        else if (tag == "saq_version")
        {
            int version = 0; std::string extra; is >> version;
            if (!is || version != 1 || adaptiveVersionSeen || (is >> extra))
                throw std::runtime_error("Invalid or duplicate saq_version in fragment OBJ");
            adaptiveVersionSeen = true;
        }
        else if (tag == "saf")
        {
            long long ordinal = 0; int reasons = -1; std::string extra;
            is >> ordinal >> reasons;
            if (!is || ordinal < 1 || reasons < 0 || !sample_utilities::validSkeletonAdaptiveQualityReasons(reasons) || (is >> extra) ||
                !adaptiveFaceRecords.emplace(static_cast<std::size_t>(ordinal),static_cast<std::uint8_t>(reasons)).second)
                throw std::runtime_error("Invalid or duplicate saf record in fragment OBJ");
        }
        else if (tag == "st")
        {
            // Sample-side source-triangle mapping written by the builder:
            //     st <1-based-emitted-triangle-ordinal> <0-based-source-triangle>
            std::size_t oneBasedTriangleOrdinal = 0u;
            int sourceTriangle = -1;
            is >> oneBasedTriangleOrdinal >> sourceTriangle;
            if (!is)
                throw std::runtime_error("Invalid st record in clipped-fragment OBJ.");
            assignSourceTriangle(oneBasedTriangleOrdinal, sourceTriangle);
        }
        else if (tag == "fm")
        {
            // fm is intentionally soft-failing. Missing or malformed material
            // provenance must render with the documented diffuse-only fallback
            // instead of preventing otherwise valid geometry from loading.
            std::size_t ignoredOneBasedFaceOrdinal = 0u;
            FragmentTriangleProvenance provenance;
            is >> ignoredOneBasedFaceOrdinal
               >> provenance.sourceTriangleIndex
               >> provenance.sourceMaterialIndex
               >> provenance.sourceNodeIndex
               >> provenance.sourceMeshIndex
               >> provenance.sourcePrimitiveIndex
               >> provenance.sourcePrimitiveTriangleIndex;
            pendingFaceProvenance = is
                ? provenance
                : FragmentTriangleProvenance{};
            hasPendingFaceProvenance = true;
        }
        else if (tag == "tf")
        {
            // Optional source-triangle tangent qualification emitted adjacent
            // to fm/f. A zero status means mixed or undefined source corner
            // signs and deliberately selects the geometric UV frame.
            std::size_t oneBasedFaceOrdinal = 0u;
            int status = 2;
            is >> oneBasedFaceOrdinal >> status;
            if (!is || oneBasedFaceOrdinal == 0u ||
                (status != -1 && status != 0 && status != 1))
            {
                throw std::runtime_error("Invalid tf record in clipped-fragment OBJ.");
            }
            if (hasPendingTangentFrameStatus)
                throw std::runtime_error("Duplicate tf record before clipped-fragment face.");
            const std::size_t expectedOrdinal = emittedFaceCount + 1u;
            if (oneBasedFaceOrdinal != expectedOrdinal)
                throw std::runtime_error("Out-of-order tf record in clipped-fragment OBJ.");
            pendingTangentFrameStatus = static_cast<std::int8_t>(status);
            hasPendingTangentFrameStatus = true;
        }
        else if (tag == "g" || tag == "o")
        {
            std::string groupName;
            std::getline(is, groupName);
            groupName = trim(groupName);
            int tetIndex = -1;
            try
            {
                tetIndex = parseTetIndexFromGroup(groupName);
            }
            catch (const std::exception& error)
            {
                throw std::runtime_error(
                    "Clipped-fragment OBJ '" + path + "' at line " +
                    std::to_string(lineCount) + ": " + error.what());
            }
            // Ordinary object/group labels do not identify a new owning tet.
            // In particular, repeated o/g records must never shift ownership.
            if (tetIndex >= 0) ensureTet(tetIndex, groupName, lineCount);
        }
        else if (tag == "f")
        {
            if (currentTet < 0)
            {
                if (expectedTetCount != 1u)
                    throw std::runtime_error(
                        "Clipped-fragment OBJ '" + path + "' at line " +
                        std::to_string(lineCount) +
                        " has a face without explicit tet ownership. Use "
                        "tet_XXXXXX or clipped_tet_N object/group names.");
                ensureTet(0, "<ungrouped single-tet geometry>", lineCount);
            }
            std::vector<ObjFaceRef> refs;
            std::string tok;
            while (is >> tok)
            {
                refs.push_back(parseObjFaceRef(
                    tok,
                    static_cast<int>(globalVertices.size()),
                    static_cast<int>(globalTexcoords.size()),
                    static_cast<int>(globalNormals.size())));
            }
            if (refs.size() < 3)
            {
                hasPendingFaceProvenance = false;
                pendingFaceProvenance = FragmentTriangleProvenance{};
                hasPendingTangentFrameStatus = false;
                pendingTangentFrameStatus = 2;
                continue;
            }

            MicroMesh& mesh = microMeshes[static_cast<std::size_t>(currentTet)];
            auto& remap = remaps[static_cast<std::size_t>(currentTet)];
            auto& originalVertices = originalObjVertexForLocalVertex[
                static_cast<std::size_t>(currentTet)];

            auto localIndex = [&](const ObjFaceRef& ref, const Vec3& fallbackNormal, int fallbackNormalKey) -> uint32_t
            {
                const int normalKey = ref.normal >= 0 ? ref.normal : fallbackNormalKey;
                const std::tuple<int, int, int> key{
                    ref.vertex, ref.texcoord, normalKey };
                const auto it = remap.find(key);
                if (it != remap.end()) return it->second;

                const uint32_t li = static_cast<uint32_t>(mesh.vertices.size());
                remap[key] = li;
                mesh.vertices.push_back(globalVertices[static_cast<std::size_t>(ref.vertex)]);
                mesh.normals.push_back(ref.normal >= 0 ? globalNormals[static_cast<std::size_t>(ref.normal)] : fallbackNormal);
                mesh.colors.push_back(Vec3{ 1.0f, 1.0f, 1.0f });
                mesh.texcoords.push_back(
                    ref.texcoord >= 0
                        ? globalTexcoords[static_cast<std::size_t>(ref.texcoord)]
                        : std::array<float, 2>{ { 0.0f, 0.0f } });
                mesh.hasExplicitTexcoord.push_back(ref.texcoord >= 0 ? 1u : 0u);
                mesh.tangents.push_back(
                    std::array<float, 4>{ { 1.0f, 0.0f, 0.0f, 1.0f } });
                mesh.hasExplicitTangent.push_back(0u);
                originalVertices.push_back(ref.vertex);

                const auto skinIt = globalSkinRecords.find(ref.vertex);
                if (skinIt == globalSkinRecords.end())
                    mesh.hasCompleteExplicitVertexInfluences = false;
                mesh.vertexInfluences.push_back(
                    skinIt != globalSkinRecords.end()
                        ? skinIt->second
                        : defaultInfluence());
                return li;
            };

            for (std::size_t i = 1; i + 1 < refs.size(); ++i)
            {
                const Vec3& p0 = globalVertices[static_cast<std::size_t>(refs[0].vertex)];
                const Vec3& p1 = globalVertices[static_cast<std::size_t>(refs[i].vertex)];
                const Vec3& p2 = globalVertices[static_cast<std::size_t>(refs[i + 1].vertex)];
                Vec3 fallbackNormal = SampleMath::normalize(SampleMath::cross(p1 - p0, p2 - p0));
                if (SampleMath::length(fallbackNormal) <= 1.0e-6f) fallbackNormal = { 0.0f, 1.0f, 0.0f };
                const int syntheticNormalKey = -1 - static_cast<int>(mesh.triangles.size());

                Triangle tri;
                tri.i = {
                    localIndex(refs[0], fallbackNormal, syntheticNormalKey),
                    localIndex(refs[i], fallbackNormal, syntheticNormalKey),
                    localIndex(refs[i + 1], fallbackNormal, syntheticNormalKey)
                };
                const uint32_t localTriangleIndex = static_cast<uint32_t>(mesh.triangles.size());
                mesh.triangles.push_back(tri);
                // `st` predates the WorldMotion material contract. Prefer an
                // explicit st record when present, but a contract-compliant
                // fm record already carries the same source-triangle ID and
                // is sufficient for the selective seam matcher.
                mesh.sourceTriangleForTriangle.push_back(
                    hasPendingFaceProvenance &&
                    pendingFaceProvenance.sourceTriangleIndex >= 0
                        ? pendingFaceProvenance.sourceTriangleIndex
                        : -1);
                mesh.triangleProvenance.push_back(
                    hasPendingFaceProvenance
                        ? pendingFaceProvenance
                        : FragmentTriangleProvenance{});
                mesh.tangentFrameStatus.push_back(
                    hasPendingTangentFrameStatus
                        ? pendingTangentFrameStatus
                        : static_cast<std::int8_t>(2));
                globalTriangleRefs.push_back(GlobalTriangleRef{ currentTet, localTriangleIndex });

                const std::size_t oneBasedTriangleOrdinal = globalTriangleRefs.size();
                const auto pending = pendingSourceTriangleRecords.find(oneBasedTriangleOrdinal);
                if (pending != pendingSourceTriangleRecords.end())
                {
                    assignSourceTriangle(oneBasedTriangleOrdinal, pending->second);
                    pendingSourceTriangleRecords.erase(pending);
                }
            }
            hasPendingFaceProvenance = false;
            pendingFaceProvenance = FragmentTriangleProvenance{};
            hasPendingTangentFrameStatus = false;
            pendingTangentFrameStatus = 2;
            ++emittedFaceCount;
        }
    }

    if (!adaptiveVersionSeen && !adaptiveFaceRecords.empty())
        throw std::runtime_error("Fragment saf records require saq_version 1");
    for (auto& mesh : microMeshes) mesh.hasAdaptiveQuality = adaptiveVersionSeen;
    if (adaptiveVersionSeen)
    {
        if (adaptiveFaceRecords.size() != globalTriangleRefs.size())
            throw std::runtime_error("Incomplete fragment saf table");
        for (auto& mesh : microMeshes) mesh.adaptiveTriangleReasons.resize(mesh.triangles.size());
        for (std::size_t ordinal = 0; ordinal < globalTriangleRefs.size(); ++ordinal)
        {
            const auto found = adaptiveFaceRecords.find(ordinal+1);
            if (found == adaptiveFaceRecords.end()) throw std::runtime_error("Missing fragment saf triangle ordinal");
            const auto& ref = globalTriangleRefs[ordinal];
            microMeshes[ref.tetIndex].adaptiveTriangleReasons[ref.localTriangleIndex] = found->second;
        }
    }
    if (!pendingSourceTriangleRecords.empty())
        throw std::runtime_error("An st record references a clipped-fragment triangle that was not emitted.");
    if (hasPendingTangentFrameStatus)
        throw std::runtime_error("A tf record references a clipped-fragment face that was not emitted.");
    // The offset comment is a SkinnedTetCageBuilder seam-quality extension,
    // not a required WorldMotion contract record. Zero means that border-edge
    // matching tests the exact shared tet plane.

    if (microMeshes.size() < expectedTetCount) microMeshes.resize(expectedTetCount);

    for (std::size_t tetIndex = 0; tetIndex < microMeshes.size(); ++tetIndex)
    {
        MicroMesh& mesh = microMeshes[tetIndex];
        const std::vector<int>& originalVertices =
            originalObjVertexForLocalVertex[tetIndex];
        if (originalVertices.size() != mesh.vertices.size())
            throw std::runtime_error("Mini-mesh OBJ vertex provenance is inconsistent.");

        if (mesh.normals.size() != mesh.vertices.size()) mesh.normals.assign(mesh.vertices.size(), Vec3{ 0.0f, 1.0f, 0.0f });
        if (mesh.colors.size() != mesh.vertices.size()) mesh.colors.assign(mesh.vertices.size(), Vec3{ 1.0f, 1.0f, 1.0f });
        if (mesh.texcoords.size() != mesh.vertices.size()) mesh.texcoords.assign(mesh.vertices.size(), std::array<float, 2>{ { 0.0f, 0.0f } });
        if (mesh.tangents.size() != mesh.vertices.size()) mesh.tangents.assign(mesh.vertices.size(), std::array<float, 4>{ { 1.0f, 0.0f, 0.0f, 1.0f } });
        if (mesh.hasExplicitTexcoord.size() != mesh.vertices.size()) mesh.hasExplicitTexcoord.assign(mesh.vertices.size(), 0u);
        if (mesh.hasExplicitTangent.size() != mesh.vertices.size()) mesh.hasExplicitTangent.assign(mesh.vertices.size(), 0u);
        if (mesh.vertexInfluences.size() != mesh.vertices.size())
        {
            mesh.hasCompleteExplicitVertexInfluences = false;
            mesh.vertexInfluences.assign(mesh.vertices.size(), defaultInfluence());
        }
        if (!adaptiveVersionSeen)
            for (auto& row : mesh.vertexInfluences)
                if (row.empty())
                {
                    mesh.hasCompleteExplicitVertexInfluences = false;
                    row = defaultInfluence();
                }

        for (std::size_t localVertex = 0; localVertex < originalVertices.size(); ++localVertex)
        {
            const int originalVertex = originalVertices[localVertex];
            const auto color = globalColors.find(originalVertex);
            if (color != globalColors.end()) mesh.colors[localVertex] = color->second;
            const auto tangent = globalTangents.find(originalVertex);
            if (tangent != globalTangents.end())
            {
                mesh.tangents[localVertex] = tangent->second;
                mesh.hasExplicitTangent[localVertex] = 1u;
            }
        }

        mesh.attributes.clear();
        mesh.attributes.reserve(globalGenericAttributes.size());
        for (const auto& namedAttribute : globalGenericAttributes)
        {
            FragmentVertexAttribute attribute;
            attribute.name = namedAttribute.first;
            attribute.componentCount = namedAttribute.second.componentCount;
            attribute.values.assign(
                mesh.vertices.size() * static_cast<std::size_t>(attribute.componentCount),
                0.0f);

            for (std::size_t localVertex = 0; localVertex < originalVertices.size(); ++localVertex)
            {
                const auto values = namedAttribute.second.valuesByVertex.find(
                    originalVertices[localVertex]);
                if (values == namedAttribute.second.valuesByVertex.end()) continue;
                const std::size_t destination =
                    localVertex * static_cast<std::size_t>(attribute.componentCount);
                std::copy(
                    values->second.begin(), values->second.end(),
                    attribute.values.begin() + static_cast<std::ptrdiff_t>(destination));
            }
            mesh.attributes.push_back(std::move(attribute));
        }

        if (mesh.sourceTriangleForTriangle.size() != mesh.triangles.size())
            throw std::runtime_error("Mini-mesh source-triangle record count does not match its triangle count.");
        if (mesh.triangleProvenance.size() != mesh.triangles.size())
            mesh.triangleProvenance.assign(
                mesh.triangles.size(), FragmentTriangleProvenance{});
        if (mesh.tangentFrameStatus.size() != mesh.triangles.size())
            mesh.tangentFrameStatus.assign(mesh.triangles.size(), 2);
        // A triangle without either st or valid fm source provenance remains
        // renderable. Its negative source ID makes the seam matcher skip only
        // that triangle instead of rejecting the complete asset.
        mesh.sharedBorderFaceMask.assign(mesh.vertices.size(), 0u);
    }
    reportStartupProgress(progress, 1.0f, "Clipped-fragment OBJ loaded");
    if (!sample_utilities::sameSkinningBinding(binding, sample_utilities::finishSkinningBinding(observedBinding)))
        throw std::runtime_error("Cage and fragments have different static skinning bindings");

}

CageAnimation loadAnimationFile(
    const std::string& path,
    std::size_t expectedVertexCount,
    const StartupProgressCallback& progress = {})
{
    CageAnimation anim;
    if (path.empty()) return anim;

    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open cage animation file: " + path);

    std::streamoff totalBytes = 0;
    file.seekg(0, std::ios::end);
    const std::streampos endPosition = file.tellg();
    if (endPosition != std::streampos(-1))
        totalBytes = static_cast<std::streamoff>(endPosition);
    file.clear();
    file.seekg(0, std::ios::beg);
    reportStartupProgress(progress, 0.0f, "Opening cage-keyframe animation");

    std::string line;
    std::size_t declaredVertices = 0;
    std::size_t declaredFrames = 0;
    std::vector<Vec3> currentFrame;

    std::size_t lineCount = 0u;
    std::uint64_t processedBytes = 0u;
    std::uint64_t nextByteHeartbeat = 512u * 1024u;

    while (std::getline(file, line))
    {
        ++lineCount;
        processedBytes += static_cast<std::uint64_t>(line.size()) + 1u;
        if (progress &&
            ((lineCount & 4095u) == 0u || processedBytes >= nextByteHeartbeat))
        {
            while (nextByteHeartbeat <= processedBytes)
                nextByteHeartbeat += 512u * 1024u;
            float fraction = 0.5f;
            if (totalBytes > 0)
            {
                fraction = static_cast<float>(std::min(
                    0.99,
                    static_cast<double>(processedBytes) /
                        static_cast<double>(totalBytes)));
            }
            const std::string status =
                "Parsing cage-keyframe animation at line " +
                std::to_string(lineCount);
            reportStartupProgress(progress, fraction, status.c_str());
        }
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        const std::vector<std::string> words = splitWords(line);
        if (words.empty()) continue;

        if (words[0] == "fps" && words.size() >= 2)
        {
            anim.framesPerSecond = std::stof(words[1]);
        }
        else if (words[0] == "vertices" && words.size() >= 2)
        {
            declaredVertices = static_cast<std::size_t>(std::stoull(words[1]));
            if (declaredVertices != expectedVertexCount)
                throw std::runtime_error("Cage animation vertex count does not match cage OBJ.");
        }
        else if (words[0] == "frames" && words.size() >= 2)
        {
            declaredFrames = static_cast<std::size_t>(std::stoull(words[1]));
            anim.frames.reserve(declaredFrames);
        }
        else if (words[0] == "frame")
        {
            if (!currentFrame.empty())
            {
                if (currentFrame.size() != expectedVertexCount)
                    throw std::runtime_error("Cage animation frame has wrong vertex count.");
                anim.frames.push_back(std::move(currentFrame));
                currentFrame.clear();
            }
        }
        else if (words[0] == "v" && words.size() >= 4)
        {
            Vec3 v;
            v.x = std::stof(words[1]);
            v.y = std::stof(words[2]);
            v.z = std::stof(words[3]);
            currentFrame.push_back(v);
        }
    }

    if (!currentFrame.empty())
    {
        if (currentFrame.size() != expectedVertexCount)
            throw std::runtime_error("Cage animation frame has wrong vertex count.");
        anim.frames.push_back(std::move(currentFrame));
    }

    if (declaredVertices != 0 && declaredVertices != expectedVertexCount)
        throw std::runtime_error("Cage animation vertex count mismatch.");
    if (declaredFrames != 0 && declaredFrames != anim.frames.size())
        throw std::runtime_error("Cage animation frame count mismatch.");
    if (anim.framesPerSecond <= 0.0f) anim.framesPerSecond = 24.0f;
    reportStartupProgress(progress, 1.0f, "Cage-keyframe animation loaded");
    return anim;
}


double sceneCoordinateScale(const TetCageScene& scene)
{
    if (cageReferenceVertices(scene).empty()) return 1.0;

    double minX = cageReferenceVertices(scene).front().x;
    double minY = cageReferenceVertices(scene).front().y;
    double minZ = cageReferenceVertices(scene).front().z;
    double maxX = minX;
    double maxY = minY;
    double maxZ = minZ;
    double maxAbs = std::max({ std::fabs(minX), std::fabs(minY), std::fabs(minZ) });
    for (const Vec3& p : cageReferenceVertices(scene))
    {
        minX = std::min(minX, static_cast<double>(p.x));
        minY = std::min(minY, static_cast<double>(p.y));
        minZ = std::min(minZ, static_cast<double>(p.z));
        maxX = std::max(maxX, static_cast<double>(p.x));
        maxY = std::max(maxY, static_cast<double>(p.y));
        maxZ = std::max(maxZ, static_cast<double>(p.z));
        maxAbs = std::max(maxAbs, std::max({
            std::fabs(static_cast<double>(p.x)),
            std::fabs(static_cast<double>(p.y)),
            std::fabs(static_cast<double>(p.z)) }));
    }
    const double dx = maxX - minX;
    const double dy = maxY - minY;
    const double dz = maxZ - minZ;
    const double diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);
    return std::max({ diagonal, maxAbs, 1.0e-6 });
}

double automaticMiniMeshWeldTolerance(const TetCageScene& scene)
{
    // Clipped fragments are stored as floats and are generated independently
    // per source triangle. Equal geometric points can therefore differ by a few
    // ulps. This tolerance is large enough to merge those copies while remaining
    // tiny relative to the cage scale.
    const double scale = sceneCoordinateScale(scene);
    return std::max(
        scale * static_cast<double>(std::numeric_limits<float>::epsilon()) * 16.0,
        1.0e-12);
}


SharedFaceFrame makeSharedFaceFrame(
    const TetCageScene& scene,
    int tetIndex,
    int faceIndex)
{
    if (tetIndex < 0 || static_cast<std::size_t>(tetIndex) >= scene.tets.size() ||
        faceIndex < 0 || faceIndex >= 4)
    {
        throw std::runtime_error("Invalid tet face while matching mini-mesh seams.");
    }

    const Tet& tet = scene.tets[static_cast<std::size_t>(tetIndex)];
    Vec3 p[3];
    for (int corner = 0; corner < 3; ++corner)
    {
        const int cageVertex = tet.v[static_cast<std::size_t>(TetFaceCorners[faceIndex][corner])];
        if (cageVertex < 0 || static_cast<std::size_t>(cageVertex) >= cageReferenceVertices(scene).size())
            throw std::runtime_error("Tet face references a cage vertex outside the affine reference cage.");
        p[corner] = cageReferenceVertices(scene)[static_cast<std::size_t>(cageVertex)];
    }

    const Vec3 edge01 = p[1] - p[0];
    const Vec3 edge02 = p[2] - p[0];
    const Vec3 edge12 = p[2] - p[1];
    const float length01 = SampleMath::length(edge01);
    const Vec3 normal = SampleMath::normalize(SampleMath::cross(edge01, edge02));
    if (!(length01 > 0.0f) || !(SampleMath::length(normal) > 0.0f))
        throw std::runtime_error("Degenerate tet face encountered while matching mini-mesh seams.");

    SharedFaceFrame frame;
    frame.origin = p[0];
    frame.axisU = edge01 / length01;
    frame.axisV = SampleMath::normalize(SampleMath::cross(normal, frame.axisU));
    frame.normal = normal;
    frame.scale = std::max({
        static_cast<double>(length01),
        static_cast<double>(SampleMath::length(edge02)),
        static_cast<double>(SampleMath::length(edge12)) });
    if (!(frame.scale > 0.0) || !std::isfinite(frame.scale))
        throw std::runtime_error("Invalid tet face scale while matching mini-mesh seams.");
    return frame;
}


std::vector<uint32_t> buildReferenceVertexWeldIds(
    const TetCageScene& scene,
    double weldTolerance)
{
    using CellKey = std::array<std::int64_t, 3>;
    const double inverseCellSize = 1.0 / weldTolerance;
    const double toleranceSquared = weldTolerance * weldTolerance;
    const uint32_t invalid = std::numeric_limits<uint32_t>::max();
    std::map<CellKey, std::vector<uint32_t>> buckets;
    std::vector<Vec3> representatives;
    std::vector<uint32_t> ids(cageReferenceVertices(scene).size(), invalid);

    for (std::size_t vertexIndex = 0; vertexIndex < cageReferenceVertices(scene).size(); ++vertexIndex)
    {
        const Vec3& p = cageReferenceVertices(scene)[vertexIndex];
        const CellKey cell = {
            quantizedCellCoordinate(p.x, inverseCellSize),
            quantizedCellCoordinate(p.y, inverseCellSize),
            quantizedCellCoordinate(p.z, inverseCellSize)
        };

        uint32_t best = invalid;
        for (int dz = -1; dz <= 1; ++dz)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const CellKey neighbor = {
                        cell[0] + dx, cell[1] + dy, cell[2] + dz };
                    const auto found = buckets.find(neighbor);
                    if (found == buckets.end()) continue;
                    for (uint32_t candidate : found->second)
                    {
                        if (squaredDistance(p, representatives[candidate]) <= toleranceSquared &&
                            (best == invalid || candidate < best))
                        {
                            best = candidate;
                        }
                    }
                }
            }
        }

        if (best == invalid)
        {
            if (representatives.size() >=
                static_cast<std::size_t>(std::numeric_limits<uint32_t>::max()))
            {
                throw std::runtime_error(
                    "Tet cage has too many geometrically welded vertices for copied-face auditing.");
            }
            best = static_cast<uint32_t>(representatives.size());
            representatives.push_back(p);
            buckets[cell].push_back(best);
        }
        ids[vertexIndex] = best;
    }
    return ids;
}


bool copiedFacesBoundOppositeTetSides(
    const TetCageScene& scene,
    const TetFaceIncidence& a,
    const TetFaceIncidence& b,
    double weldTolerance)
{
    const SharedFaceFrame frame = makeSharedFaceFrame(scene, a.tetIndex, a.faceIndex);
    const Tet& tetA = scene.tets[static_cast<std::size_t>(a.tetIndex)];
    const Tet& tetB = scene.tets[static_cast<std::size_t>(b.tetIndex)];
    const Vec3& apexA = cageReferenceVertices(scene)[static_cast<std::size_t>(
        tetA.v[static_cast<std::size_t>(a.faceIndex)])];
    const Vec3& apexB = cageReferenceVertices(scene)[static_cast<std::size_t>(
        tetB.v[static_cast<std::size_t>(b.faceIndex)])];
    const double sideA = signedDistanceToSharedFace(frame, apexA);
    const double sideB = signedDistanceToSharedFace(frame, apexB);
    return std::isfinite(sideA) && std::isfinite(sideB) &&
        std::fabs(sideA) > weldTolerance &&
        std::fabs(sideB) > weldTolerance &&
        ((sideA < 0.0) != (sideB < 0.0));
}

std::vector<SharedBoundaryEdgeRef> boundaryEdgesOnTetFace(
    const TetCageScene& scene,
    const std::vector<MicroMeshBoundaryTopology>& topologies,
    const TetFaceIncidence& face,
    double faceDistanceTolerance)
{
    const SharedFaceFrame frame = makeSharedFaceFrame(
        scene, face.tetIndex, face.faceIndex);
    const MicroMeshBoundaryTopology& topology =
        topologies[static_cast<std::size_t>(face.tetIndex)];
    std::vector<SharedBoundaryEdgeRef> result;
    for (std::size_t edgeIndex = 0; edgeIndex < topology.boundaryEdges.size(); ++edgeIndex)
    {
        const LocalBoundaryEdge& edge = topology.boundaryEdges[edgeIndex];
        const Vec3& p0 = topology.weldedVertices[edge.weldedVertex0].position;
        const Vec3& p1 = topology.weldedVertices[edge.weldedVertex1].position;
        if (boundaryEdgeLiesOnAugmentedSharedFace(
                frame,
                p0,
                p1,
                static_cast<double>(scene.clippedSurfacePlaneOffset),
                faceDistanceTolerance))
        {
            result.push_back(SharedBoundaryEdgeRef{
                face.tetIndex, face.faceIndex, edgeIndex });
        }
    }
    return result;
}

CopiedFaceInterfaceMatch matchCopiedFaceSurfaceContinuation(
    const TetCageScene& scene,
    const std::vector<MicroMeshBoundaryTopology>& topologies,
    const TetFaceIncidence& a,
    const TetFaceIncidence& b,
    double faceDistanceTolerance,
    double weldTolerance,
    float sharedEdgeRelativeTolerance)
{
    CopiedFaceInterfaceMatch match;
    const std::vector<SharedBoundaryEdgeRef> edgesA = boundaryEdgesOnTetFace(
        scene, topologies, a, faceDistanceTolerance);
    const std::vector<SharedBoundaryEdgeRef> edgesB = boundaryEdgesOnTetFace(
        scene, topologies, b, faceDistanceTolerance);
    if (edgesA.empty() || edgesB.empty()) return match;

    const SharedFaceFrame frame = makeSharedFaceFrame(scene, a.tetIndex, a.faceIndex);
    const double distanceTolerance = std::max(
        frame.scale * static_cast<double>(sharedEdgeRelativeTolerance),
        weldTolerance * 4.0);
    const double overlapTolerance = std::max(
        frame.scale * 1.0e-8,
        weldTolerance * 0.5);

    for (const SharedBoundaryEdgeRef& refA : edgesA)
    {
        const MicroMeshBoundaryTopology& topologyA =
            topologies[static_cast<std::size_t>(refA.tetIndex)];
        const LocalBoundaryEdge& edgeA = topologyA.boundaryEdges[refA.boundaryEdgeIndex];
        const Vec2d a0 = projectToSharedFace(
            frame, topologyA.weldedVertices[edgeA.weldedVertex0].position);
        const Vec2d a1 = projectToSharedFace(
            frame, topologyA.weldedVertices[edgeA.weldedVertex1].position);

        for (const SharedBoundaryEdgeRef& refB : edgesB)
        {
            const MicroMeshBoundaryTopology& topologyB =
                topologies[static_cast<std::size_t>(refB.tetIndex)];
            const LocalBoundaryEdge& edgeB = topologyB.boundaryEdges[refB.boundaryEdgeIndex];
            const Vec2d b0 = projectToSharedFace(
                frame, topologyB.weldedVertices[edgeB.weldedVertex0].position);
            const Vec2d b1 = projectToSharedFace(
                frame, topologyB.weldedVertices[edgeB.weldedVertex1].position);
            if (!projectedSegmentsSharePositiveOverlap(
                    a0, a1, b0, b1, distanceTolerance, overlapTolerance))
            {
                continue;
            }

            if (edgeA.sourceTriangle >= 0 &&
                edgeA.sourceTriangle == edgeB.sourceTriangle)
            {
                ++match.taggedSegmentPairs;
            }
            else if (edgeA.sourceTriangle < 0 || edgeB.sourceTriangle < 0)
            {
                // Missing provenance makes this geometric continuation
                // impossible to classify as intentional empty-space separation.
                // The skinned viewer therefore takes the safe direct path.
                ++match.unclassifiedSegmentPairs;
            }
        }
    }
    return match;
}


void auditCopiedTetFaceInterfaces(
    TetCageScene& scene,
    const std::vector<MicroMeshBoundaryTopology>& topologies,
    double faceDistanceTolerance,
    double weldTolerance,
    float sharedEdgeRelativeTolerance,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Auditing copied cage faces for visible-surface continuity");
    scene.forceDirectSkinningTets.assign(scene.tets.size(), 0u);
    scene.unsafeCoincidentCageVertexPairs.clear();

    const std::vector<uint32_t> referenceVertexWeldIds =
        buildReferenceVertexWeldIds(scene, weldTolerance);
    reportStartupProgress(progress, 0.24f, "Auditing copied cage faces for visible-surface continuity");
    std::map<std::array<uint32_t, 3>, std::vector<TetFaceIncidence>> geometricFaces;
    for (std::size_t tetIndex = 0; tetIndex < scene.tets.size(); ++tetIndex)
    {
        if ((tetIndex & 255u) == 0u)
        {
            const float fraction = scene.tets.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(scene.tets.size());
            reportStartupProgress(
                progress,
                0.24f + 0.26f * fraction,
                "Indexing geometrically coincident cage faces");
        }
        for (int faceIndex = 0; faceIndex < 4; ++faceIndex)
        {
            const TetFaceIncidence face{
                static_cast<int>(tetIndex), faceIndex };
            geometricFaces[geometricTetFaceKey(
                scene, referenceVertexWeldIds, face)].push_back(face);
        }
    }

    std::set<std::array<int, 2>> unsafeVertexPairs;
    std::size_t processedFaceGroupCount = 0u;
    for (const auto& item : geometricFaces)
    {
        if ((processedFaceGroupCount & 255u) == 0u)
        {
            const float fraction = geometricFaces.empty()
                ? 1.0f
                : static_cast<float>(processedFaceGroupCount) /
                    static_cast<float>(geometricFaces.size());
            reportStartupProgress(
                progress,
                0.50f + 0.48f * fraction,
                "Checking copied faces for unsafe visible-surface cuts");
        }
        ++processedFaceGroupCount;
        const std::vector<TetFaceIncidence>& incidences = item.second;
        for (std::size_t i = 0; i < incidences.size(); ++i)
        {
            for (std::size_t j = i + 1; j < incidences.size(); ++j)
            {
                const TetFaceIncidence& a = incidences[i];
                const TetFaceIncidence& b = incidences[j];
                if (a.tetIndex == b.tetIndex) continue;
                if (scene.tetFaceNeighbors[static_cast<std::size_t>(a.tetIndex)]
                        [static_cast<std::size_t>(a.faceIndex)] == b.tetIndex)
                {
                    continue; // Ordinary shared-index face, handled above.
                }
                if (sortedTetFaceVertexIndices(scene, a) ==
                    sortedTetFaceVertexIndices(scene, b))
                {
                    continue;
                }
                if (!copiedFacesBoundOppositeTetSides(
                        scene, a, b, weldTolerance))
                {
                    continue;
                }

                ++scene.seamStats.coincidentCopiedFacePairCount;
                const CopiedFaceInterfaceMatch match =
                    matchCopiedFaceSurfaceContinuation(
                        scene,
                        topologies,
                        a,
                        b,
                        faceDistanceTolerance,
                        weldTolerance,
                        sharedEdgeRelativeTolerance);
                const bool taggedUnsafe = match.taggedSegmentPairs != 0u;
                const bool unclassifiedUnsafe =
                    !taggedUnsafe && match.unclassifiedSegmentPairs != 0u;
                if (!taggedUnsafe && !unclassifiedUnsafe) continue;

                ++scene.seamStats.unsafeVisibleSurfaceInterfaceCount;
                scene.seamStats.unsafeMatchedSegmentPairCount +=
                    match.taggedSegmentPairs + match.unclassifiedSegmentPairs;
                if (unclassifiedUnsafe)
                {
                    ++scene.seamStats.conservativelyForcedUnclassifiedInterfaceCount;
                }
                scene.forceDirectSkinningTets[static_cast<std::size_t>(a.tetIndex)] = 1u;
                scene.forceDirectSkinningTets[static_cast<std::size_t>(b.tetIndex)] = 1u;
                appendUnsafeCopiedFaceVertexPairs(
                    scene, referenceVertexWeldIds, a, b, unsafeVertexPairs);
            }
        }
    }

    scene.unsafeCoincidentCageVertexPairs.assign(
        unsafeVertexPairs.begin(), unsafeVertexPairs.end());
    scene.seamStats.unsafeCoincidentCageVertexPairCount =
        scene.unsafeCoincidentCageVertexPairs.size();
    scene.seamStats.forcedDirectTetCount = static_cast<std::size_t>(std::count_if(
        scene.forceDirectSkinningTets.begin(),
        scene.forceDirectSkinningTets.end(),
        [](std::uint8_t value) { return value != 0u; }));
    reportStartupProgress(progress, 1.0f, "Copied-face safety audit complete");
}


tet_cage_runtime_dqs::RigidTransformd runtimeRigidTransform(
    const GltfSkinning::SkinningAsset::Mat4& matrix)
{
    for (float component : matrix.m)
    {
        if (!std::isfinite(component))
            throw std::runtime_error(
                "Runtime DQS bone matrix contains a non-finite value.");
    }
    constexpr double affineTolerance = 1.0e-3;
    if (std::abs(static_cast<double>(matrix.m[3])) > affineTolerance ||
        std::abs(static_cast<double>(matrix.m[7])) > affineTolerance ||
        std::abs(static_cast<double>(matrix.m[11])) > affineTolerance ||
        std::abs(static_cast<double>(matrix.m[15]) - 1.0) > affineTolerance)
    {
        throw std::runtime_error(
            "Runtime DQS bone matrix has a non-affine final row.");
    }
    tet_cage_runtime_dqs::RigidTransformd transform;
    transform.rotation = {
        matrix.m[0], matrix.m[4], matrix.m[8],
        matrix.m[1], matrix.m[5], matrix.m[9],
        matrix.m[2], matrix.m[6], matrix.m[10] };
    transform.translation = {
        matrix.m[12], matrix.m[13], matrix.m[14] };
    return transform;
}

std::vector<tet_cage_runtime_dqs::DualQuatd> runtimeBoneDualQuaternions(
    const std::vector<GltfSkinning::SkinningAsset::Mat4>& matrices,
    tet_cage_sample::RuntimeSkinningModel model)
{
    std::vector<tet_cage_runtime_dqs::DualQuatd> result;
    result.reserve(matrices.size());
    for (std::size_t bone = 0; bone < matrices.size(); ++bone)
    {
        const auto converted =
            tet_cage_runtime_dqs::rigidTransformToDualQuaternion(
                runtimeRigidTransform(matrices[bone]),
                {1.0e-3, true, model == tet_cage_sample::RuntimeSkinningModel::DualQuaternionUniformScale});
        if (!converted.ok)
        {
            throw std::runtime_error(
                "Runtime bone " + std::to_string(bone) +
                " cannot be represented by DQS: " + converted.diagnostic);
        }
        result.push_back(converted.value);
    }
    return result;
}


} // namespace

void buildMicroMeshSeamAdjacency(
    TetCageScene& scene,
    float additionalFaceDistanceTolerance,
    float sharedEdgeRelativeTolerance,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Building tetrahedron face adjacency");
    if (!std::isfinite(additionalFaceDistanceTolerance) || additionalFaceDistanceTolerance < 0.0f)
        throw std::runtime_error("Mini-mesh seam distance tolerance must be finite and non-negative.");
    if (!std::isfinite(sharedEdgeRelativeTolerance) || sharedEdgeRelativeTolerance < 0.0f)
        throw std::runtime_error("Mini-mesh shared-edge tolerance must be finite and non-negative.");
    if (!std::isfinite(scene.clippedSurfacePlaneOffset) || scene.clippedSurfacePlaneOffset < 0.0f)
        throw std::runtime_error("Clipped surface plane offset must be finite and non-negative.");
    if (scene.microMeshes.size() != scene.tets.size())
        throw std::runtime_error("Mini-mesh count must match tet count before seam adjacency is built.");

    scene.tetFaceNeighbors.assign(
        scene.tets.size(),
        std::array<int, 4>{ { -1, -1, -1, -1 } });
    scene.seamStats = MicroMeshSeamStats{};
    for (MicroMesh& mesh : scene.microMeshes)
        mesh.sharedBorderFaceMask.assign(mesh.vertices.size(), 0u);

    std::map<std::array<int, 3>, std::vector<TetFaceIncidence>> faceIncidences;
    for (std::size_t tetIndex = 0; tetIndex < scene.tets.size(); ++tetIndex)
    {
        if ((tetIndex & 255u) == 0u)
        {
            const float fraction = scene.tets.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(scene.tets.size());
            reportStartupProgress(
                progress,
                0.02f + 0.13f * fraction,
                "Building tetrahedron face adjacency");
        }
        const Tet& tet = scene.tets[tetIndex];
        for (int corner = 0; corner < 4; ++corner)
        {
            const int vertexIndex = tet.v[static_cast<std::size_t>(corner)];
            if (vertexIndex < 0 || static_cast<std::size_t>(vertexIndex) >= scene.restVertices.size())
                throw std::runtime_error("Tet references a cage vertex outside the affine reference cage while building face adjacency.");
        }

        for (int face = 0; face < 4; ++face)
        {
            std::array<int, 3> key = {
                tet.v[static_cast<std::size_t>(TetFaceCorners[face][0])],
                tet.v[static_cast<std::size_t>(TetFaceCorners[face][1])],
                tet.v[static_cast<std::size_t>(TetFaceCorners[face][2])]
            };
            std::sort(key.begin(), key.end());
            faceIncidences[key].push_back(TetFaceIncidence{
                static_cast<int>(tetIndex), face });
        }
    }

    for (const auto& item : faceIncidences)
    {
        const std::vector<TetFaceIncidence>& incidence = item.second;
        if (incidence.size() > 2u)
            throw std::runtime_error("Non-manifold tet cage: more than two tetrahedra share one face.");
        if (incidence.size() != 2u) continue;

        const TetFaceIncidence& a = incidence[0];
        const TetFaceIncidence& b = incidence[1];
        scene.tetFaceNeighbors[static_cast<std::size_t>(a.tetIndex)][static_cast<std::size_t>(a.faceIndex)] = b.tetIndex;
        scene.tetFaceNeighbors[static_cast<std::size_t>(b.tetIndex)][static_cast<std::size_t>(b.faceIndex)] = a.tetIndex;
    }

    const double weldTolerance = automaticMiniMeshWeldTolerance(scene);
    const double coordinateScale = sceneCoordinateScale(scene);
    const double faceDistanceTolerance = std::max({
        static_cast<double>(additionalFaceDistanceTolerance),
        weldTolerance * 4.0,
        coordinateScale * static_cast<double>(std::numeric_limits<float>::epsilon()) * 32.0,
        static_cast<double>(scene.clippedSurfacePlaneOffset) * 0.25,
        1.0e-12 });

    std::vector<MicroMeshBoundaryTopology> topologies(scene.microMeshes.size());
    for (std::size_t tetIndex = 0; tetIndex < scene.microMeshes.size(); ++tetIndex)
    {
        if ((tetIndex & 63u) == 0u)
        {
            const float fraction = scene.microMeshes.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(scene.microMeshes.size());
            reportStartupProgress(
                progress,
                0.20f + 0.18f * fraction,
                "Extracting clipped-fragment boundary topology");
        }
        topologies[tetIndex] = buildMicroMeshBoundaryTopology(
            scene.microMeshes[tetIndex], weldTolerance);
        scene.seamStats.boundaryEdgeCount += topologies[tetIndex].boundaryEdges.size();
    }

    // Group by the reciprocal tet pair and original source triangle. Tet-face
    // adjacency by itself is insufficient: independently clipped fragments can
    // touch the same face without being continuations of one visible triangle.
    // Provenance prevents such unrelated geometry from being snapped together.
    using GroupKey = std::tuple<int, int, int>;
    std::map<GroupKey, SharedBoundaryEdgeGroup> groups;
    for (std::size_t tetIndex = 0; tetIndex < topologies.size(); ++tetIndex)
    {
        if ((tetIndex & 63u) == 0u)
        {
            const float fraction = topologies.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(topologies.size());
            reportStartupProgress(
                progress,
                0.38f + 0.17f * fraction,
                "Grouping cross-tetrahedron fragment borders");
        }
        const MicroMeshBoundaryTopology& topology = topologies[tetIndex];
        for (std::size_t edgeIndex = 0; edgeIndex < topology.boundaryEdges.size(); ++edgeIndex)
        {
            const LocalBoundaryEdge& edge = topology.boundaryEdges[edgeIndex];
            if (edge.sourceTriangle < 0) continue;
            ++scene.seamStats.sourceTaggedBoundaryEdgeCount;

            const Vec3& p0 = topology.weldedVertices[edge.weldedVertex0].position;
            const Vec3& p1 = topology.weldedVertices[edge.weldedVertex1].position;

            for (int face = 0; face < 4; ++face)
            {
                const int neighbor = scene.tetFaceNeighbors[tetIndex][static_cast<std::size_t>(face)];
                if (neighbor < 0) continue;

                const SharedFaceFrame faceFrame = makeSharedFaceFrame(
                    scene, static_cast<int>(tetIndex), face);
                if (!boundaryEdgeLiesOnAugmentedSharedFace(
                        faceFrame,
                        p0,
                        p1,
                        static_cast<double>(scene.clippedSurfacePlaneOffset),
                        faceDistanceTolerance))
                {
                    continue;
                }

                ++scene.seamStats.sharedFaceCandidateEdgeCount;
                const int lowTet = std::min(static_cast<int>(tetIndex), neighbor);
                const int highTet = std::max(static_cast<int>(tetIndex), neighbor);
                const SharedBoundaryEdgeRef ref{
                    static_cast<int>(tetIndex), face, edgeIndex };
                SharedBoundaryEdgeGroup& group = groups[GroupKey{
                    lowTet, highTet, edge.sourceTriangle }];
                if (static_cast<int>(tetIndex) == lowTet)
                    group.lowTetEdges.push_back(ref);
                else
                    group.highTetEdges.push_back(ref);
            }
        }
    }

    std::size_t processedGroupCount = 0u;
    for (const auto& item : groups)
    {
        if ((processedGroupCount & 127u) == 0u)
        {
            const float fraction = groups.empty()
                ? 1.0f
                : static_cast<float>(processedGroupCount) /
                    static_cast<float>(groups.size());
            reportStartupProgress(
                progress,
                0.55f + 0.25f * fraction,
                "Matching visible fragment seams across tetrahedra");
        }
        ++processedGroupCount;
        const SharedBoundaryEdgeGroup& group = item.second;
        if (group.lowTetEdges.empty() || group.highTetEdges.empty())
            continue;

        const SharedBoundaryEdgeRef& frameRef = group.lowTetEdges.front();
        const SharedFaceFrame frame = makeSharedFaceFrame(
            scene, frameRef.tetIndex, frameRef.faceIndex);
        const double distanceTolerance = std::max(
            frame.scale * static_cast<double>(sharedEdgeRelativeTolerance),
            weldTolerance * 4.0);
        const double overlapTolerance = std::max(
            frame.scale * 1.0e-8,
            weldTolerance * 0.5);

        // Compare in a single face-local 2D frame. Positive overlap, rather
        // than endpoint equality, accepts the one-long-to-several-short segment
        // pattern produced when independent tet clips subdivide an edge
        // differently. markSharedBoundaryEdge later expands a welded endpoint
        // back to every render vertex without welding the render topology.
        std::vector<unsigned char> matchedLow(group.lowTetEdges.size(), 0u);
        std::vector<unsigned char> matchedHigh(group.highTetEdges.size(), 0u);
        for (std::size_t lowIndex = 0; lowIndex < group.lowTetEdges.size(); ++lowIndex)
        {
            const SharedBoundaryEdgeRef& lowRef = group.lowTetEdges[lowIndex];
            const MicroMeshBoundaryTopology& lowTopology =
                topologies[static_cast<std::size_t>(lowRef.tetIndex)];
            const LocalBoundaryEdge& lowEdge =
                lowTopology.boundaryEdges[lowRef.boundaryEdgeIndex];
            const Vec2d low0 = projectToSharedFace(
                frame, lowTopology.weldedVertices[lowEdge.weldedVertex0].position);
            const Vec2d low1 = projectToSharedFace(
                frame, lowTopology.weldedVertices[lowEdge.weldedVertex1].position);

            for (std::size_t highIndex = 0; highIndex < group.highTetEdges.size(); ++highIndex)
            {
                const SharedBoundaryEdgeRef& highRef = group.highTetEdges[highIndex];
                const MicroMeshBoundaryTopology& highTopology =
                    topologies[static_cast<std::size_t>(highRef.tetIndex)];
                const LocalBoundaryEdge& highEdge =
                    highTopology.boundaryEdges[highRef.boundaryEdgeIndex];
                const Vec2d high0 = projectToSharedFace(
                    frame, highTopology.weldedVertices[highEdge.weldedVertex0].position);
                const Vec2d high1 = projectToSharedFace(
                    frame, highTopology.weldedVertices[highEdge.weldedVertex1].position);

                if (!projectedSegmentsSharePositiveOverlap(
                        low0, low1, high0, high1,
                        distanceTolerance, overlapTolerance))
                {
                    continue;
                }

                matchedLow[lowIndex] = 1u;
                matchedHigh[highIndex] = 1u;
                ++scene.seamStats.matchedSegmentPairCount;
            }
        }

        bool groupMatched = false;
        for (unsigned char matched : matchedLow) groupMatched = groupMatched || matched != 0u;
        for (unsigned char matched : matchedHigh) groupMatched = groupMatched || matched != 0u;
        if (!groupMatched) continue;
        ++scene.seamStats.matchedSharedEdgeGroupCount;

        for (std::size_t i = 0; i < matchedLow.size(); ++i)
        {
            if (!matchedLow[i]) continue;
            markSharedBoundaryEdge(scene, topologies, group.lowTetEdges[i]);
            ++scene.seamStats.matchedBoundaryEdgeCount;
        }
        for (std::size_t i = 0; i < matchedHigh.size(); ++i)
        {
            if (!matchedHigh[i]) continue;
            markSharedBoundaryEdge(scene, topologies, group.highTetEdges[i]);
            ++scene.seamStats.matchedBoundaryEdgeCount;
        }
    }

    for (const MicroMesh& mesh : scene.microMeshes)
    {
        for (std::uint8_t mask : mesh.sharedBorderFaceMask)
        {
            if (mask != 0u) ++scene.seamStats.markedMicroVertexCount;
        }
    }

    auditCopiedTetFaceInterfaces(
        scene,
        topologies,
        faceDistanceTolerance,
        weldTolerance,
        sharedEdgeRelativeTolerance,
        mapStartupProgress(progress, 0.82f, 0.99f));
    reportStartupProgress(progress, 1.0f, "Fragment seam and copied-face analysis complete");
}

void validateNormalMappedFragmentContract(
    TetCageScene& scene,
    const StartupProgressCallback& progress)
{
    reportStartupProgress(progress, 0.0f, "Validating clipped normal-map UV and tangent records");
    scene.seamStats.normalMappedTriangleCount = 0u;
    scene.seamStats.geometricTangentFallbackTriangleCount = 0u;
    const std::vector<GltfSkinning::Material>& materials =
        scene.skinningAsset.materials();
    constexpr float TangentSignTolerance = 1.0e-4f;

    std::size_t processedMeshCount = 0u;
    for (MicroMesh& mesh : scene.microMeshes)
    {
        if ((processedMeshCount & 63u) == 0u)
        {
            const float fraction = scene.microMeshes.empty()
                ? 1.0f
                : static_cast<float>(processedMeshCount) /
                    static_cast<float>(scene.microMeshes.size());
            reportStartupProgress(
                progress,
                fraction,
                "Validating clipped normal-map UV and tangent records");
        }
        ++processedMeshCount;
        if (mesh.tangentFrameStatus.size() != mesh.triangles.size())
            throw std::runtime_error(
                "Mini-mesh tangent-frame status does not match its triangle count.");

        for (std::size_t triangleIndex = 0;
             triangleIndex < mesh.triangles.size();
             ++triangleIndex)
        {
            const int materialIndex =
                triangleIndex < mesh.triangleProvenance.size()
                    ? mesh.triangleProvenance[triangleIndex].sourceMaterialIndex
                    : -1;
            if (materialIndex < 0 ||
                static_cast<std::size_t>(materialIndex) >= materials.size() ||
                materials[static_cast<std::size_t>(materialIndex)].normalTexture < 0)
            {
                continue;
            }

            ++scene.seamStats.normalMappedTriangleCount;
            const Triangle& triangle = mesh.triangles[triangleIndex];
            int cornerSigns[3] = {};
            for (int corner = 0; corner < 3; ++corner)
            {
                const std::size_t vertexIndex =
                    static_cast<std::size_t>(triangle.i[static_cast<std::size_t>(corner)]);
                if (vertexIndex >= mesh.vertices.size() ||
                    vertexIndex >= mesh.normals.size() ||
                    vertexIndex >= mesh.texcoords.size() ||
                    vertexIndex >= mesh.tangents.size() ||
                    vertexIndex >= mesh.hasExplicitTexcoord.size() ||
                    vertexIndex >= mesh.hasExplicitTangent.size())
                {
                    throw std::runtime_error(
                        "Normal-mapped clipped triangle references an incomplete vertex stream.");
                }
                if (mesh.hasExplicitTexcoord[vertexIndex] == 0u)
                    throw std::runtime_error(
                        "A normal-mapped clipped triangle is missing an explicit vt/TEXCOORD_0 value.");
                if (mesh.hasExplicitTangent[vertexIndex] == 0u)
                    throw std::runtime_error(
                        "A normal-mapped clipped triangle is missing an explicit tg/TANGENT value.");

                const std::array<float, 2>& uv = mesh.texcoords[vertexIndex];
                const std::array<float, 4>& tangent = mesh.tangents[vertexIndex];
                const Vec3& normal = mesh.normals[vertexIndex];
                if (!std::isfinite(uv[0]) || !std::isfinite(uv[1]) ||
                    !std::isfinite(tangent[0]) || !std::isfinite(tangent[1]) ||
                    !std::isfinite(tangent[2]) || !std::isfinite(tangent[3]) ||
                    !std::isfinite(normal.x) || !std::isfinite(normal.y) ||
                    !std::isfinite(normal.z))
                {
                    throw std::runtime_error(
                        "A normal-mapped clipped triangle contains a non-finite UV, tangent, or normal.");
                }
                cornerSigns[corner] = tangent[3] < 0.0f ? -1 : 1;
            }

            std::int8_t& status = mesh.tangentFrameStatus[triangleIndex];
            if (status == 2)
            {
                // Without tf, the clipped corner values are the only available
                // qualification evidence. Use the exported frame only when
                // all three values independently encode the same unit sign.
                // Mixed or interpolated values select the geometric frame;
                // never vote or threshold them into a handedness sign.
                bool allUnit = true;
                for (int corner = 0; corner < 3; ++corner)
                {
                    const std::size_t vertexIndex = static_cast<std::size_t>(
                        triangle.i[static_cast<std::size_t>(corner)]);
                    const float handedness = mesh.tangents[vertexIndex][3];
                    if (std::fabs(std::fabs(handedness) - 1.0f) >
                        TangentSignTolerance)
                    {
                        allUnit = false;
                    }
                }
                status = allUnit &&
                         cornerSigns[0] == cornerSigns[1] &&
                         cornerSigns[0] == cornerSigns[2]
                    ? static_cast<std::int8_t>(cornerSigns[0])
                    : static_cast<std::int8_t>(0);
            }
            else if (status == -1 || status == 1)
            {
                // An explicit nonzero tf record is authoritative only when
                // every clipped corner still carries that exact source sign.
                // This detects stale/misaligned tf records without ever
                // interpolating or majority-voting TANGENT.w.
                for (int corner = 0; corner < 3; ++corner)
                {
                    const std::size_t vertexIndex = static_cast<std::size_t>(
                        triangle.i[static_cast<std::size_t>(corner)]);
                    const float handedness = mesh.tangents[vertexIndex][3];
                    if (std::fabs(handedness - static_cast<float>(status)) >
                        TangentSignTolerance)
                    {
                        throw std::runtime_error(
                            "A normal-mapped triangle's explicit tf sign does not match all clipped TANGENT.w values.");
                    }
                }
            }
            else if (status != -1 && status != 0 && status != 1)
            {
                throw std::runtime_error(
                    "Normal-mapped triangle has an invalid tangent-frame status.");
            }

            if (status == 0)
                ++scene.seamStats.geometricTangentFallbackTriangleCount;
        }
    }
    reportStartupProgress(progress, 1.0f, "Clipped normal-map contract validated");
}

TetCageScene loadTetCageScene(
    const std::string& cageObjPath,
    const std::string& fragmentsObjPath,
    const std::string& gltfPath,
    int animationIndex,
    const std::string& cageAnimationPath,
    const std::string& reconstructionErrorObjPath,
    const StartupProgressCallback& progress,
    GltfSkinning::AssetLoadPolicy assetPolicy,
    bool allowMissingTextures)
{
    reportStartupProgress(progress, 0.0f, "Loading assets");
    TetCageScene scene;
    std::unordered_map<int, std::vector<GltfSkinning::Influence>> explicitSkinRecords;
    loadCageObj(
        cageObjPath,
        scene.restVertices,
        scene.tets,
        scene.tetReconstructionErrors,
        scene.hasTetReconstructionErrors,
        scene.cageLodDirectRequiredTets,
        scene.hasSkeletonCageLod,
        scene.adaptiveTetReasons,
        scene.hasAdaptiveQuality,
        explicitSkinRecords,
        scene.skinningModel,
        scene.minimumDqRealNorm,
        scene.cageVertexDqReferenceBones,
        scene.skinningBinding,
        mapStartupProgress(progress, 0.01f, 0.10f));
    loadReconstructionErrorObj(
        reconstructionErrorObjPath,
        scene.tetReconstructionErrors,
        scene.hasTetReconstructionErrors,
        mapStartupProgress(progress, 0.10f, 0.14f));
    if (scene.tetReconstructionErrors.size() > scene.tets.size())
        throw std::runtime_error("Reconstruction-error te record references a tet index beyond the cage OBJ tet count. Check that --reconstruction-error-obj was generated from the same cage.");
    if (scene.tetReconstructionErrors.size() < scene.tets.size())
        scene.tetReconstructionErrors.resize(scene.tets.size(), 0.0f);
    if (scene.tetReconstructionErrors.size() > scene.tets.size())
        scene.tetReconstructionErrors.resize(scene.tets.size());
    loadFragmentsObj(
        fragmentsObjPath,
        cageObjPath,
        scene.microMeshes,
        scene.tets.size(),
        scene.clippedSurfacePlaneOffset,
        scene.skinningBinding,
        mapStartupProgress(progress, 0.14f, 0.43f));
    buildMicroMeshSeamAdjacency(
        scene,
        0.0f,
        2.0e-4f,
        mapStartupProgress(progress, 0.43f, 0.64f));
    if (scene.hasSkeletonCageLod)
    {
        if (scene.cageLodDirectRequiredTets.size() != scene.tets.size())
            throw std::runtime_error(
                "Internal cage-LOD metadata size does not match the cage tet count.");
        for (std::size_t tet = 0; tet < scene.tets.size(); ++tet)
        {
            if (scene.cageLodDirectRequiredTets[tet] != 0u)
                scene.forceDirectSkinningTets[tet] = 1u;
        }
        scene.cageLodDirectRequiredTetCount = static_cast<std::size_t>(
            std::count_if(
                scene.cageLodDirectRequiredTets.begin(),
                scene.cageLodDirectRequiredTets.end(),
                [](std::uint8_t value) { return value != 0u; }));
    }
    scene.adaptiveDirectRequiredTets.assign(scene.tets.size(),0u);
    std::map<int,std::uint8_t> sourceReasons;
    for (std::size_t t = 0; t < scene.microMeshes.size(); ++t)
    {
        const auto& mesh = scene.microMeshes[t];
        if (mesh.hasAdaptiveQuality != scene.hasAdaptiveQuality)
            throw std::runtime_error("Cage/fragment SkeletonAdaptive quality metadata mismatch; regenerate the matching pair");
        if (!scene.hasAdaptiveQuality) continue;
        scene.adaptiveDirectRequiredTets[t] = scene.adaptiveTetReasons[t] != 0;
        for (std::size_t f = 0; f < mesh.triangles.size(); ++f)
        {
            const int source = mesh.sourceTriangleForTriangle[f];
            const std::uint8_t reasons = mesh.adaptiveTriangleReasons[f];
            if (source < 0 || (reasons & scene.adaptiveTetReasons[t]) != scene.adaptiveTetReasons[t])
                throw std::runtime_error("Adaptive saf record lacks source identity or its owning tet reasons");
            const auto inserted = sourceReasons.emplace(source,reasons);
            if (!inserted.second && inserted.first->second != reasons)
                throw std::runtime_error("Adaptive saf reasons must agree across every fragment of an original triangle");
            if (reasons) scene.adaptiveDirectRequiredTets[t] = 1u;
        }
    }
    const bool adaptiveFallbackNeeded = std::any_of(scene.adaptiveDirectRequiredTets.begin(),
        scene.adaptiveDirectRequiredTets.end(),[](std::uint8_t value) { return value != 0; });
    if (adaptiveFallbackNeeded)
        for (std::size_t t = 0; t < scene.tets.size(); ++t)
        {
            // Both sides of copied-face continuations stay direct at slider
            // zero too, including any unmarked triangles in a promoted mini-mesh.
            if (scene.forceDirectSkinningTets[t]) scene.adaptiveDirectRequiredTets[t] = 1u;
            if (scene.adaptiveDirectRequiredTets[t]) scene.forceDirectSkinningTets[t] = 1u;
        }
    scene.adaptiveDirectRequiredTetCount = static_cast<std::size_t>(std::count_if(
        scene.adaptiveDirectRequiredTets.begin(),scene.adaptiveDirectRequiredTets.end(),
        [](std::uint8_t value) { return value != 0; }));
    if (assetPolicy == GltfSkinning::AssetLoadPolicy::Vulkan && scene.adaptiveDirectRequiredTetCount)
        throw std::runtime_error("Vulkan RT is affine-only and cannot render this SkeletonAdaptive direct-skinning requirement; use SkinnedTetCageDXRSample or rebuild with strict normal quality");
    scene.combinedForcedDirectTetCount = static_cast<std::size_t>(
        std::count_if(
            scene.forceDirectSkinningTets.begin(),
            scene.forceDirectSkinningTets.end(),
            [](std::uint8_t value) { return value != 0u; }));

    if (scene.skinningBinding.enabled() && gltfPath.empty())
        throw std::runtime_error("A static skinning binding requires its matching original glTF skin");
    if (!gltfPath.empty())
    {
        scene.skinningAsset = GltfSkinning::loadSkinningAsset(
            gltfPath,
            animationIndex,
            mapStartupProgress(progress, 0.64f, 0.84f), assetPolicy, allowMissingTextures);
        scene.skinningAsset.configureBinding(scene.skinningBinding);
        if (assetPolicy == GltfSkinning::AssetLoadPolicy::Dxr)
        {
            validateNormalMappedFragmentContract(
                scene,
                mapStartupProgress(progress, 0.84f, 0.90f));
        }
        bool completeExplicitSkin = explicitSkinRecords.size() == scene.restVertices.size();
        for (std::size_t v=0; completeExplicitSkin && v<scene.restVertices.size(); ++v)
            completeExplicitSkin = explicitSkinRecords.count(static_cast<int>(v)) != 0;
        if (scene.skinningBinding.enabled())
        {
            if (!completeExplicitSkin) throw std::runtime_error("A normalized binding requires complete explicit cage weights");
            for (const auto& mesh : scene.microMeshes)
                if (!mesh.triangles.empty() && !mesh.hasCompleteExplicitVertexInfluences)
                    throw std::runtime_error("A normalized binding requires complete explicit fragment weights");
        }
        if (completeExplicitSkin) scene.cageVertexInfluences.resize(scene.restVertices.size());
        else scene.cageVertexInfluences = GltfSkinning::transferNearestSkinningToCage(
            scene.skinningAsset, scene.restVertices, mapStartupProgress(progress, 0.90f, 0.97f));

        if (scene.hasAdaptiveQuality)
        {
            const std::size_t boneCount = scene.skinningAsset.boneCount();
            if (explicitSkinRecords.size() != scene.restVertices.size())
                throw std::runtime_error("SkeletonAdaptive playback requires complete explicit cage vw rows");
            const auto checkRow = [&](const std::vector<GltfSkinning::Influence>& row)
            {
                for (const auto& influence : row)
                    if (influence.weight > 0.0f &&
                        (influence.boneID < 0 || static_cast<std::size_t>(influence.boneID) >= boneCount))
                        throw std::runtime_error("SkeletonAdaptive influences reference a bone outside the matching glTF skin");
            };
            for (std::size_t v = 0; v < scene.restVertices.size(); ++v)
            {
                const auto found = explicitSkinRecords.find(static_cast<int>(v));
                if (found == explicitSkinRecords.end()) throw std::runtime_error("Missing SkeletonAdaptive cage vw vertex");
                checkRow(found->second);
                if (assetPolicy == GltfSkinning::AssetLoadPolicy::Vulkan && found->second.empty())
                    throw std::runtime_error("Vulkan adaptive playback requires weighted cage rows; use SkinnedTetCageDXRSample for explicit static rows");
            }
            for (const auto& mesh : scene.microMeshes)
                for (const auto& row : mesh.vertexInfluences) checkRow(row);
        }

        // Optional non-standard cage OBJ records can override nearest-source
        // transfer for workflows that export optimized tet-cage weights:
        //     vw <1-based-cage-vertex> <boneID> <weight> [<boneID> <weight> ...]
        // or comment form:
        //     # skin v <1-based-cage-vertex> <boneID> <weight> ...
        reportStartupProgress(
            progress,
            0.975f,
            "Applying optimized cage bone assignments and weights");
        for (const auto& kv : explicitSkinRecords)
        {
            if (kv.first >= 0 && kv.first < static_cast<int>(scene.cageVertexInfluences.size()))
                scene.cageVertexInfluences[static_cast<std::size_t>(kv.first)] = kv.second;
        }
        if (tet_cage_sample::usesDualQuaternion(scene.skinningModel))
        {
            const std::size_t boneCount = scene.skinningAsset.boneCount();
            for (std::uint32_t referenceBone :
                 scene.cageVertexDqReferenceBones)
            {
                if (referenceBone >= boneCount)
                    throw std::runtime_error(
                        "DQS cage metadata references a bone outside the loaded glTF skin.");
            }
            std::vector<float> validationTimes =
                scene.skinningAsset.selectedAnimationSampleTimes();
            if (validationTimes.empty()) validationTimes.push_back(0.0f);
            for (float time : validationTimes)
            {
                (void)runtimeBoneDualQuaternions(
                    scene.skinningAsset.sampleBoneMatrices(time), scene.skinningModel);
            }
            for (const MicroMesh& mesh : scene.microMeshes)
            {
                if (!mesh.triangles.empty() &&
                    !mesh.hasCompleteExplicitVertexInfluences)
                {
                    throw std::runtime_error(
                        "DQS runtime playback requires complete explicit fragment vw records.");
                }
            }
        }
    }
    else if (!cageAnimationPath.empty())
    {
        scene.cageAnimation = loadAnimationFile(
            cageAnimationPath,
            scene.restVertices.size(),
            mapStartupProgress(progress, 0.70f, 0.97f));
    }
    else
    {
        reportStartupProgress(progress, 0.97f, "No animation asset requested");
    }
    if (scene.adaptiveDirectRequiredTetCount && !scene.hasSkeletalPlayback())
        throw std::runtime_error("SkeletonAdaptive fallback requires the matching skinned glTF/GLB; cage-keyframe/static playback cannot skin source fragments");
    reportStartupProgress(progress, 0.98f, "Finalizing bone assignments and seam safety diagnostics");
    updateUnsafeCopiedFaceBoneWeightDiagnostics(scene);
    if (scene.hasSkeletalPlayback() &&
        scene.combinedForcedDirectTetCount != 0u)
    {
        std::size_t incompleteForcedTetCount = 0u;
        for (std::size_t tetIndex = 0;
             tetIndex < scene.forceDirectSkinningTets.size();
             ++tetIndex)
        {
            if (scene.forceDirectSkinningTets[tetIndex] == 0u) continue;
            if (tetIndex >= scene.microMeshes.size() ||
                !scene.microMeshes[tetIndex].hasCompleteExplicitVertexInfluences)
            {
                ++incompleteForcedTetCount;
            }
        }
        if (incompleteForcedTetCount != 0u)
        {
            std::ostringstream message;
            message
                << "Cage-LOD/copied-surface safety requires directly skinning "
                << scene.combinedForcedDirectTetCount
                << " tet(s), but " << incompleteForcedTetCount
                << " affected mini-mesh(es) lack complete explicit vw/bw/skin fragment weights. "
                << "Regenerate clipped fragments with SkinnedTetCageBuilder; the bone-0 OBJ fallback "
                << "is not a watertight animation fallback for this cage.";
            throw std::runtime_error(message.str());
        }
    }
    reportStartupProgress(progress, 1.0f, "Asset loading complete");
    return scene;
}

std::string sceneStats(const TetCageScene& scene)
{
    std::size_t triCount = 0;
    std::size_t microVertexCount = 0;
    std::size_t nonEmpty = 0;
    std::size_t validMaterialTriangles = 0;
    std::size_t fallbackMaterialTriangles = 0;
    std::size_t coloredMicroVertices = 0;
    const std::size_t materialCount = scene.materialAsset().materials().size();
    for (const MicroMesh& m : scene.microMeshes)
    {
        triCount += m.triangles.size();
        microVertexCount += m.vertices.size();
        if (!m.triangles.empty()) ++nonEmpty;
        for (const Vec3& color : m.colors)
        {
            if (std::fabs(color.x - 1.0f) > 1.0e-6f ||
                std::fabs(color.y - 1.0f) > 1.0e-6f ||
                std::fabs(color.z - 1.0f) > 1.0e-6f)
            {
                ++coloredMicroVertices;
            }
        }
        for (const FragmentTriangleProvenance& provenance : m.triangleProvenance)
        {
            if (provenance.sourceMaterialIndex >= 0 &&
                static_cast<std::size_t>(provenance.sourceMaterialIndex) < materialCount)
                ++validMaterialTriangles;
            else
                ++fallbackMaterialTriangles;
        }
    }

    std::ostringstream os;
    const float maxTetReconstructionError = scene.tetReconstructionErrors.empty() ? 0.0f : *std::max_element(scene.tetReconstructionErrors.begin(), scene.tetReconstructionErrors.end());
    const std::size_t positiveTetReconstructionErrors = static_cast<std::size_t>(std::count_if(scene.tetReconstructionErrors.begin(), scene.tetReconstructionErrors.end(), [](float s) { return s > 0.0f; }));

    os << "tet vertices=" << scene.restVertices.size()
       << ", affine reference=bind/rest pose"
       << ", tetrahedra=" << scene.tets.size()
       << ", non-empty micro-meshes=" << nonEmpty
       << ", micro vertices=" << microVertexCount
       << ", micro triangles=" << triCount
       << ", GLB materials=" << materialCount
       << ", GLB normal-mapped primitives=" << scene.skinningAsset.normalMappedPrimitiveCount()
       << ", GLB mixed-sign tangent triangles=" << scene.skinningAsset.mixedTangentTriangleCount()
       << ", valid material triangles=" << validMaterialTriangles
       << ", fallback material triangles=" << fallbackMaterialTriangles
       << ", color-modulated vertices=" << coloredMicroVertices
       << ", normal-mapped triangles=" << scene.seamStats.normalMappedTriangleCount
       << ", geometric tangent fallbacks=" << scene.seamStats.geometricTangentFallbackTriangleCount
       << ", direct reconstruction errors=" << (scene.hasTetReconstructionErrors ? "yes" : "no")
       << ", positive reconstruction errors=" << positiveTetReconstructionErrors
       << ", max frame-area-weighted RMS error=" << maxTetReconstructionError
       << ", clipped plane offset=" << scene.clippedSurfacePlaneOffset
       << ", shared-face edge candidates=" << scene.seamStats.sharedFaceCandidateEdgeCount
       << ", matched cross-tet border groups=" << scene.seamStats.matchedSharedEdgeGroupCount
       << ", matched segment pairs=" << scene.seamStats.matchedSegmentPairCount
       << ", selective-snap vertices=" << scene.seamStats.markedMicroVertexCount
       << ", coincident copied face pairs=" << scene.seamStats.coincidentCopiedFacePairCount
       << ", unsafe copied surface interfaces=" << scene.seamStats.unsafeVisibleSurfaceInterfaceCount
       << ", unsafe copied-interface segment pairs=" << scene.seamStats.unsafeMatchedSegmentPairCount
       << ", unclassified copied interfaces forced safe=" << scene.seamStats.conservativelyForcedUnclassifiedInterfaceCount
       << ", forced-direct tets=" << scene.seamStats.forcedDirectTetCount
       << ", cage-LOD direct-required tets=" << scene.cageLodDirectRequiredTetCount
       << ", adaptive mandatory-direct tets=" << scene.adaptiveDirectRequiredTetCount
       << ", combined forced-direct tets=" << scene.combinedForcedDirectTetCount
       << ", unsafe coincident cage-vertex pairs=" << scene.seamStats.unsafeCoincidentCageVertexPairCount
       << ", differing copied cage-weight pairs=" << scene.seamStats.unsafeCoincidentCageVertexPairMismatchCount
       << ", max copied cage-weight TV mismatch=" << scene.seamStats.maximumBoneWeightTotalVariationMismatch
       << ", skeletal=" << (scene.hasSkeletalPlayback() ? "yes" : "no")
       << ", skinning model="
       << tet_cage_sample::runtimeSkinningModelName(scene.skinningModel)
       << ", bones=" << scene.skinningAsset.boneCount()
       << ", cage animation frames=" << scene.cageAnimation.frames.size();
    return os.str();
}

std::vector<Vec3> sampleCageVertices(const TetCageScene& scene, float timeSeconds)
{
    if (scene.hasSkeletalPlayback())
    {
        if (scene.skinningModel ==
            tet_cage_sample::RuntimeSkinningModel::LinearBlend)
        {
            return scene.skinningAsset.skinVertices(
                scene.restVertices,
                scene.cageVertexInfluences,
                timeSeconds);
        }
        if (scene.cageVertexDqReferenceBones.size() !=
            scene.restVertices.size())
        {
            throw std::runtime_error(
                "DQS cage reference-bone count does not match the cage vertex count.");
        }
        const auto boneDqs = runtimeBoneDualQuaternions(
            scene.skinningAsset.sampleBoneMatrices(timeSeconds), scene.skinningModel);
        std::vector<Vec3> result(scene.restVertices.size());
        for (std::size_t vertex = 0; vertex < result.size(); ++vertex)
        {
            result[vertex] = sample_utilities::renderer::skinCagePointDqsCpu(
                scene.restVertices[vertex],
                scene.cageVertexInfluences[vertex],
                boneDqs,
                scene.cageVertexDqReferenceBones[vertex],
                scene.minimumDqRealNorm);
        }
        return result;
    }

    // Without playable animation, hold the affine basis so cage transforms
    // and static mini-BLAS geometry remain coherent.
    if (scene.cageAnimation.frames.empty())
    {
        return cageReferenceVertices(scene);
    }
    if (scene.cageAnimation.frames.size() == 1) return scene.cageAnimation.frames.front();

    const float frameFloat = timeSeconds * scene.cageAnimation.framesPerSecond;
    const int frame0 = static_cast<int>(std::floor(frameFloat)) % static_cast<int>(scene.cageAnimation.frames.size());
    const int frame1 = (frame0 + 1) % static_cast<int>(scene.cageAnimation.frames.size());
    const float t = frameFloat - std::floor(frameFloat);

    std::vector<Vec3> out(scene.restVertices.size());
    for (std::size_t i = 0; i < out.size(); ++i)
        out[i] = SampleMath::lerp(scene.cageAnimation.frames[static_cast<std::size_t>(frame0)][i], scene.cageAnimation.frames[static_cast<std::size_t>(frame1)][i], t);
    return out;
}

MicroMesh makeMicroMeshLocalToReferenceTetV0(
    const TetCageScene& scene,
    uint32_t tetIndex)
{
    if (tetIndex >= scene.tets.size()) throw std::runtime_error("Tet index out of range.");

    MicroMesh out = scene.microMeshes[static_cast<std::size_t>(tetIndex)];
    const Tet& tet = scene.tets[static_cast<std::size_t>(tetIndex)];

    const Vec3 v0 = cageReferenceVertices(scene)[static_cast<std::size_t>(tet.v[0])];

    // The builder may intentionally export mini-mesh vertices that lie slightly
    // outside the exact reference tetrahedron. Those small overlaps come from
    // augmented CPU clipping and are useful for keeping the independently
    // transformed ray-tracing instances visually watertight. Do not clamp or snap these
    // vertices back into the tetrahedron here. The BLAS stores the exported
    // reference-space fragment positions relative to reference v0, and the
    // TLAS transform applies the affine reference-tet-to-animated-tet map.
    for (Vec3& v : out.vertices)
        v = v - v0;

    return out;
}
