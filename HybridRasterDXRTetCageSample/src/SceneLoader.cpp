// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Builds the benchmark's validated CPU Scene from cage/fragment OBJ records and
// the matching glTF/GLB. It preserves one source-triangle/material mapping for
// both representations, constructs consolidated tet raster data, and rejects
// unsafe copied-face inputs that an affine-only tet benchmark cannot repair.
//
// Reading map: parse cage/fragment records; attach source-triangle and material
// provenance from the GLB; validate tangent-frame qualification; pack the shared
// tet raster stream; build face/border continuation data; run the copied-face
// watertightness audit; then compute bounds and representation statistics. No
// stage changes source ownership or creates a D3D12 object.

#include "../../utilities/SkeletonAdaptiveQuality.h"
#include "SceneLoader.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <filesystem>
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
    const std::string texcoordText = s1 == std::string::npos
        ? token.substr(s0 + 1)
        : token.substr(s0 + 1, s1 - s0 - 1);
    if (!texcoordText.empty())
        r.texcoord = parseObjElementIndex(texcoordText, texcoordCount, "texture coordinate");
    if (s1 != std::string::npos)
    {
        const std::string normalText = token.substr(s1 + 1);
        if (!normalText.empty()) r.normal = parseObjElementIndex(normalText, normalCount, "normal");
    }
    return r;
}

struct MicroMeshRemapKey
{
    int vertex = -1;
    int texcoord = -1;
    int normal = -1;
    bool operator==(const MicroMeshRemapKey& other) const
    {
        return vertex == other.vertex && texcoord == other.texcoord && normal == other.normal;
    }
};

struct MicroMeshRemapKeyHash
{
    std::size_t operator()(const MicroMeshRemapKey& key) const
    {
        std::size_t h = std::hash<int>{}(key.vertex);
        h ^= std::hash<int>{}(key.texcoord) + 0x9e3779b9u + (h << 6u) + (h >> 2u);
        h ^= std::hash<int>{}(key.normal) + 0x9e3779b9u + (h << 6u) + (h >> 2u);
        return h;
    }
};

std::vector<GltfSkinning::Influence> defaultInfluence()
{
    return std::vector<GltfSkinning::Influence>{ GltfSkinning::Influence{ 0, 1.0f } };
}

int parseTetIndexFromGroup(const std::string& groupName, int fallback)
{
    const std::string tag = "clipped_tet_";
    const std::size_t p = groupName.find(tag);
    if (p == std::string::npos) return fallback;
    const std::size_t start = p + tag.size();
    std::size_t end = start;
    while (end < groupName.size() && std::isdigit(static_cast<unsigned char>(groupName[end]))) ++end;
    if (end == start) return fallback;
    return std::stoi(groupName.substr(start, end - start));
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
    // Accept the non-comment "skin v ..." record using the same parser.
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
    while (true)
    {
        int bone = 0;
        float weight = 0.0f;
        is >> bone >> weight;
        if (!is) break;
        if (weight > 0.0f) inf.push_back({ bone, weight });
    }
    float sum = 0.0f;
    for (const auto& x : inf) sum += x.weight;
    if (sum > 0.0f)
    {
        for (auto& x : inf) x.weight /= sum;
        skinRecords[oneBasedVertex - 1] = std::move(inf);
    }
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
    std::unordered_map<int, std::vector<GltfSkinning::Influence>>& skinRecords,
    bool& hasAdaptiveQuality,
    const StartupProgressCallback& loadProgress)
{
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open cage OBJ: " + path);

    std::error_code fileSizeError;
    const std::uintmax_t fileSize = std::filesystem::file_size(
        std::filesystem::u8path(path),
        fileSizeError);
    const std::uintmax_t progressStep = fileSizeError
        ? 1024u * 1024u
        : std::max<std::uintmax_t>(1024u * 1024u, fileSize / 100u);
    std::uintmax_t nextProgressByte = 0u;
    std::size_t lineNumber = 0u;
    if (loadProgress)
        loadProgress(0.0f, "Opening the tet-cage OBJ");

    bool adaptiveVersionSeen = false;
    std::map<int,int> adaptiveReasons;
    std::string line;
    std::size_t sequentialTetErrorIndex = 0;
    while (std::getline(file, line))
    {
        ++lineNumber;
        if (loadProgress && (lineNumber % 4096u) == 0u)
        {
            const std::streampos position = file.tellg();
            if (position >= std::streampos(0) &&
                static_cast<std::uintmax_t>(position) >= nextProgressByte)
            {
                const std::uintmax_t bytes =
                    static_cast<std::uintmax_t>(position);
                const float fraction = fileSizeError || fileSize == 0u
                    ? 0.0f
                    : std::min(
                        0.99f,
                        static_cast<float>(bytes) /
                            static_cast<float>(fileSize));
                std::ostringstream status;
                status << "Reading tet-cage OBJ line " << lineNumber;
                loadProgress(fraction, status.str());
                nextProgressByte = bytes + progressStep;
            }
        }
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
        else if (tag == "sbind" || tag == "sbone")
            throw std::runtime_error("Raster/DXR hybrid playback does not support normalized skin bindings; use the skinned DXR or Vulkan sample");
        else if (tag == "skm")
        {
            std::string model, extra;
            is >> model;
            std::transform(model.begin(), model.end(), model.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            const bool lbs = model == "linear-blend" || model == "linear_blend" || model == "lbs";
            const bool dqs = model == "dual-quaternion" || model == "dual_quaternion" || model == "dqs" || model == "dual-quaternion-uniform-scale";
            if (!is || ((is >> extra) && extra.front() != '#') || (!lbs && !dqs))
                throw std::runtime_error("Invalid skm model record in cage OBJ.");
            if (dqs)
                throw std::runtime_error("Raster/DXR hybrid playback uses LBS and cannot animate a DQS cage; use SkinnedTetCageDXRSample or SkinnedTetCageVulkanRTSample");
        }
        else if (tag == "sld")
        {
            int tetIndex = 0, directRequired = -1;std::string extra;
            is >> tetIndex >> directRequired;
            if (!is || tetIndex < 1 || (directRequired != 0 && directRequired != 1) || (is >> extra))
                throw std::runtime_error("Invalid sld direct-render requirement in cage OBJ.");
            if (directRequired != 0)
                throw std::runtime_error("Raster/DXR hybrid playback cannot honor cage-LOD direct-render requirements; use SkinnedTetCageDXRSample or SkinnedTetCageVulkanRTSample");
        }
        else if (tag == "rv" || tag == "bp")
            throw std::runtime_error("Cage OBJ requires a single rest-space geometry stream.");
        else if (tag == "saq_version")
        {
            int version = 0; std::string extra; is >> version;
            if (!is || version != 1 || adaptiveVersionSeen || (is >> extra))
                throw std::runtime_error("Invalid or duplicate SkeletonAdaptive saq_version in cage OBJ");
            adaptiveVersionSeen = true;
        }
        else if (tag == "saq")
        {
            int tetIndex = 0, reasons = -1; std::string extra;
            is >> tetIndex >> reasons;
            if (!is || tetIndex < 1 || reasons < 0 || !sample_utilities::validSkeletonAdaptiveQualityReasons(reasons) || (is >> extra))
                throw std::runtime_error("Invalid SkeletonAdaptive saq record in cage OBJ");
            if (!adaptiveReasons.emplace(tetIndex-1,reasons).second)
                throw std::runtime_error("Duplicate SkeletonAdaptive saq record in cage OBJ");
            if (reasons)
                throw std::runtime_error("Raster/DXR hybrid tet mode is affine-only and cannot satisfy SkeletonAdaptive direct-skinning metadata; use SkinnedTetCageDXRSample or rebuild with strict normal quality");
        }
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
        else if (tag == "vw" || tag == "bw" || tag == "skin")
        {
            parseSkinRecord(line, skinRecords);
        }
    }

    if (vertices.empty()) throw std::runtime_error("Cage OBJ contains no vertices.");
    if (tets.empty()) throw std::runtime_error("Cage OBJ contains no t records.");
    if (loadProgress)
        loadProgress(1.0f, "Tet-cage OBJ loaded");
    if (!adaptiveVersionSeen && !adaptiveReasons.empty())
        throw std::runtime_error("SkeletonAdaptive saq requires saq_version 1");
    if (adaptiveVersionSeen)
    {
        if (adaptiveReasons.size() != tets.size()) throw std::runtime_error("Incomplete SkeletonAdaptive saq table");
        for (std::size_t t = 0; t < tets.size(); ++t)
            if (adaptiveReasons.find(static_cast<int>(t)) == adaptiveReasons.end())
                throw std::runtime_error("Missing SkeletonAdaptive saq tet index");
    }
    hasAdaptiveQuality = adaptiveVersionSeen;

}


void loadReconstructionErrorObj(
    const std::string& path,
    std::vector<float>& tetReconstructionErrors,
    bool& hasTetReconstructionErrors,
    const StartupProgressCallback& loadProgress)
{
    if (path.empty()) return;
    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open reconstruction-error OBJ: " + path);
    if (loadProgress)
        loadProgress(0.0f, "Reading reconstruction-error OBJ records");

    // This OBJ is usually the visualization written by the builder's
    // --write-reconstruction-error-colors option. It duplicates tet faces for
    // coloring and does not contain the skin/tet data needed for rendering, so
    // this loader intentionally ignores geometry and imports only `te` records.
    // Explicit file + zero imported records is treated as an authoring error.
    std::string line;
    std::size_t sequentialTetErrorIndex = 0;
    bool sawTeRecord = false;
    while (std::getline(file, line))
    {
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
    if (loadProgress)
        loadProgress(1.0f, "Reconstruction-error OBJ loaded");
}

void loadFragmentsObj(
    const std::string& path,
    std::vector<MicroMesh>& microMeshes,
    std::size_t expectedTetCount,
    float& clippedSurfacePlaneOffset,
    bool expectedAdaptiveQuality,
    const StartupProgressCallback& loadProgress)
{
    clippedSurfacePlaneOffset = 0.0f;
    bool sawClippedSurfacePlaneOffset = false;

    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open clipped-fragment OBJ: " + path);

    std::error_code fileSizeError;
    const std::uintmax_t fileSize = std::filesystem::file_size(
        std::filesystem::u8path(path),
        fileSizeError);
    const std::uintmax_t progressStep = fileSizeError
        ? 2u * 1024u * 1024u
        : std::max<std::uintmax_t>(2u * 1024u * 1024u, fileSize / 100u);
    std::uintmax_t nextProgressByte = 0u;
    std::size_t lineNumber = 0u;
    if (loadProgress)
        loadProgress(0.0f, "Opening clipped-fragment OBJ");

    std::vector<Vec3> globalVertices;
    std::vector<Vec3> globalNormals;
    std::vector<GltfSkinning::TexCoord2> globalTexcoords;
    std::unordered_map<int, GltfSkinning::Tangent4> globalTangents;
    std::unordered_map<int, std::vector<GltfSkinning::Influence>> globalSkinRecords;

    struct GlobalTriangleRef
    {
        int tetIndex = -1;
        uint32_t localTriangleIndex = 0;
    };

    int currentTet = -1;
    int implicitGroup = 0;
    std::vector<std::unordered_map<MicroMeshRemapKey, uint32_t, MicroMeshRemapKeyHash>> remaps;
    std::vector<GlobalTriangleRef> globalTriangleRefs;
    bool adaptiveVersionSeen = false;
    std::map<std::size_t,int> adaptiveReasons;
    std::unordered_map<std::size_t, int> pendingSourceTriangleRecords;
    std::unordered_map<std::size_t, int> pendingTangentHandednessRecords;

    auto ensureTet = [&](int tetIndex)
    {
        if (tetIndex < 0) tetIndex = 0;
        if (static_cast<std::size_t>(tetIndex) >= expectedTetCount)
        {
            std::ostringstream os;
            os << "Fragment OBJ group references clipped_tet_" << tetIndex
               << ", but the cage has only " << expectedTetCount << " tetrahedra.";
            throw std::runtime_error(os.str());
        }

        // The builder emits one group per tetrahedron, typically named
        // clipped_tet_0, clipped_tet_1, ... . Keep one local-index remap per
        // tet so that repeated OBJ vertex/normal pairs become a single
        // mini-mesh vertex inside that tet's BLAS, but do not deduplicate across
        // tets because adjacent tets can animate the shared source surface
        // differently.
        currentTet = tetIndex;
    };

    microMeshes.resize(expectedTetCount);
    remaps.resize(expectedTetCount);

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

    auto assignTangentHandedness = [&](std::size_t oneBasedTriangleOrdinal, int status)
    {
        if (oneBasedTriangleOrdinal == 0u || status < -1 || status > 1)
            throw std::runtime_error("Invalid tf record in clipped-fragment OBJ.");

        if (oneBasedTriangleOrdinal > globalTriangleRefs.size())
        {
            const auto inserted = pendingTangentHandednessRecords.emplace(
                oneBasedTriangleOrdinal, status);
            if (!inserted.second && inserted.first->second != status)
                throw std::runtime_error("Conflicting tf records for one clipped-fragment triangle.");
            return;
        }

        const GlobalTriangleRef& ref = globalTriangleRefs[oneBasedTriangleOrdinal - 1u];
        MicroMesh& mesh = microMeshes[static_cast<std::size_t>(ref.tetIndex)];
        if (ref.localTriangleIndex >= mesh.tangentHandednessForTriangle.size())
            throw std::runtime_error("Internal clipped-fragment tangent-frame mapping is out of range.");
        std::int8_t& destination =
            mesh.tangentHandednessForTriangle[ref.localTriangleIndex];
        if (destination != 2 && destination != status)
            throw std::runtime_error("Conflicting tf records for one clipped-fragment triangle.");
        destination = static_cast<std::int8_t>(status);
    };

    std::string line;
    while (std::getline(file, line))
    {
        ++lineNumber;
        if (loadProgress && (lineNumber % 4096u) == 0u)
        {
            const std::streampos position = file.tellg();
            if (position >= std::streampos(0) &&
                static_cast<std::uintmax_t>(position) >= nextProgressByte)
            {
                const std::uintmax_t bytes =
                    static_cast<std::uintmax_t>(position);
                const float fraction = fileSizeError || fileSize == 0u
                    ? 0.0f
                    : std::min(
                        0.96f,
                        static_cast<float>(bytes) /
                            static_cast<float>(fileSize));
                std::ostringstream status;
                status << "Reading clipped fragments: line " << lineNumber
                       << ", emitted triangles " << globalTriangleRefs.size();
                loadProgress(fraction, status.str());
                nextProgressByte = bytes + progressStep;
            }
        }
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
            if (!is) throw std::runtime_error("Invalid v record in clipped-fragment OBJ.");
            globalVertices.push_back(v);
        }
        else if (tag == "vn")
        {
            Vec3 n;
            is >> n.x >> n.y >> n.z;
            if (!is) throw std::runtime_error("Invalid vn record in clipped-fragment OBJ.");
            globalNormals.push_back(SampleMath::normalize(n));
        }
        else if (tag == "vt")
        {
            GltfSkinning::TexCoord2 uv;
            is >> uv.u >> uv.v;
            if (!is || !std::isfinite(uv.u) || !std::isfinite(uv.v))
                throw std::runtime_error("Invalid vt record in clipped-fragment OBJ.");
            globalTexcoords.push_back(uv);
        }
        else if (tag == "tg")
        {
            int oneBasedVertex = 0;
            GltfSkinning::Tangent4 tangent;
            is >> oneBasedVertex >> tangent.xyz.x >> tangent.xyz.y >> tangent.xyz.z >> tangent.w;
            if (!is || oneBasedVertex <= 0 ||
                !std::isfinite(tangent.xyz.x) || !std::isfinite(tangent.xyz.y) ||
                !std::isfinite(tangent.xyz.z) || !std::isfinite(tangent.w))
            {
                throw std::runtime_error("Invalid tg record in clipped-fragment OBJ.");
            }
            const auto inserted = globalTangents.emplace(oneBasedVertex - 1, tangent);
            if (!inserted.second)
                throw std::runtime_error("Duplicate tg record for one clipped-fragment OBJ vertex.");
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
                throw std::runtime_error("Invalid or duplicate SkeletonAdaptive saq_version in fragment OBJ");
            adaptiveVersionSeen = true;
        }
        else if (tag == "saf")
        {
            long long ordinal = 0; int reasons = -1; std::string extra;
            is >> ordinal >> reasons;
            if (!is || ordinal < 1 || reasons < 0 || !sample_utilities::validSkeletonAdaptiveQualityReasons(reasons) || (is >> extra))
                throw std::runtime_error("Invalid SkeletonAdaptive saf record in fragment OBJ");
            if (reasons) throw std::runtime_error("Raster/DXR hybrid tet mode cannot skin adaptive-required source fragments; use SkinnedTetCageDXRSample");
            if (!adaptiveReasons.emplace(static_cast<std::size_t>(ordinal-1),reasons).second)
                throw std::runtime_error("Duplicate SkeletonAdaptive saf fragment record");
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
            // Current material provenance begins with the same face ordinal
            // and raw source-triangle ID as st. Accept it as an equivalent
            // authoritative mapping; a following st must agree.
            std::size_t oneBasedTriangleOrdinal = 0u;
            int sourceTriangle = -1;
            is >> oneBasedTriangleOrdinal >> sourceTriangle;
            if (!is)
                throw std::runtime_error("Invalid fm record in clipped-fragment OBJ.");
            assignSourceTriangle(oneBasedTriangleOrdinal, sourceTriangle);
        }
        else if (tag == "tf")
        {
            std::size_t oneBasedTriangleOrdinal = 0u;
            int status = 0;
            is >> oneBasedTriangleOrdinal >> status;
            if (!is)
                throw std::runtime_error("Invalid tf record in clipped-fragment OBJ.");
            assignTangentHandedness(oneBasedTriangleOrdinal, status);
        }
        else if (tag == "g" || tag == "o")
        {
            std::string groupName;
            std::getline(is, groupName);
            groupName = trim(groupName);
            const int tetIndex = parseTetIndexFromGroup(groupName, implicitGroup++);
            ensureTet(tetIndex);
        }
        else if (tag == "f")
        {
            if (currentTet < 0) ensureTet(0);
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
            if (refs.size() < 3) continue;

            MicroMesh& mesh = microMeshes[static_cast<std::size_t>(currentTet)];
            auto& remap = remaps[static_cast<std::size_t>(currentTet)];

            auto localIndex = [&](const ObjFaceRef& ref, const Vec3& fallbackNormal, int fallbackNormalKey) -> uint32_t
            {
                const int normalKey = ref.normal >= 0 ? ref.normal : fallbackNormalKey;
                const MicroMeshRemapKey key{ ref.vertex, ref.texcoord, normalKey };
                const auto it = remap.find(key);
                if (it != remap.end()) return it->second;

                const uint32_t li = static_cast<uint32_t>(mesh.vertices.size());
                remap[key] = li;
                const bool firstLocalVertex = mesh.vertices.empty();
                mesh.vertices.push_back(globalVertices[static_cast<std::size_t>(ref.vertex)]);
                mesh.normals.push_back(ref.normal >= 0 ? globalNormals[static_cast<std::size_t>(ref.normal)] : fallbackNormal);

                const auto tangentIt = globalTangents.find(ref.vertex);
                const bool hasNormalMapAttributes =
                    ref.texcoord >= 0 && tangentIt != globalTangents.end();
                if (firstLocalVertex)
                    mesh.hasNormalMapVertexAttributes = hasNormalMapAttributes;
                else
                    mesh.hasNormalMapVertexAttributes =
                        mesh.hasNormalMapVertexAttributes && hasNormalMapAttributes;
                mesh.texcoords.push_back(ref.texcoord >= 0
                    ? globalTexcoords[static_cast<std::size_t>(ref.texcoord)]
                    : GltfSkinning::TexCoord2{});
                mesh.tangents.push_back(tangentIt != globalTangents.end()
                    ? tangentIt->second
                    : GltfSkinning::Tangent4{});
                mesh.normalMapAttributesPresentForVertex.push_back(
                    hasNormalMapAttributes ? 1u : 0u);

                const auto skinIt = globalSkinRecords.find(ref.vertex);
                mesh.vertexInfluences.push_back(skinIt != globalSkinRecords.end() ? skinIt->second : defaultInfluence());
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
                mesh.sourceTriangleForTriangle.push_back(-1);
                mesh.tangentHandednessForTriangle.push_back(2);
                const bool triangleHasNormalMapAttributes =
                    mesh.normalMapAttributesPresentForVertex[tri.i[0]] != 0u &&
                    mesh.normalMapAttributesPresentForVertex[tri.i[1]] != 0u &&
                    mesh.normalMapAttributesPresentForVertex[tri.i[2]] != 0u;
                mesh.normalMapAttributesPresentForTriangle.push_back(
                    triangleHasNormalMapAttributes ? 1u : 0u);
                globalTriangleRefs.push_back(GlobalTriangleRef{ currentTet, localTriangleIndex });

                const std::size_t oneBasedTriangleOrdinal = globalTriangleRefs.size();
                const auto pending = pendingSourceTriangleRecords.find(oneBasedTriangleOrdinal);
                if (pending != pendingSourceTriangleRecords.end())
                {
                    assignSourceTriangle(oneBasedTriangleOrdinal, pending->second);
                    pendingSourceTriangleRecords.erase(pending);
                }
                const auto pendingTangent =
                    pendingTangentHandednessRecords.find(oneBasedTriangleOrdinal);
                if (pendingTangent != pendingTangentHandednessRecords.end())
                {
                    assignTangentHandedness(
                        oneBasedTriangleOrdinal, pendingTangent->second);
                    pendingTangentHandednessRecords.erase(pendingTangent);
                }
            }
        }
    }

    if (!pendingSourceTriangleRecords.empty())
        throw std::runtime_error("An st record references a clipped-fragment triangle that was not emitted.");
    if (!pendingTangentHandednessRecords.empty())
        throw std::runtime_error("A tf record references a clipped-fragment triangle that was not emitted.");
    if (!sawClippedSurfacePlaneOffset)
    {
        throw std::runtime_error(
            "Clipped-fragment OBJ is missing the clipped_surface_plane_offset metadata. "
            "Regenerate it with the current SkinnedTetCageBuilder sample.");
    }

    if (adaptiveVersionSeen != expectedAdaptiveQuality || (!adaptiveVersionSeen && !adaptiveReasons.empty()))
        throw std::runtime_error("Cage/fragment SkeletonAdaptive metadata mismatch");
    if (adaptiveVersionSeen)
    {
        if (adaptiveReasons.size() != globalTriangleRefs.size())
            throw std::runtime_error("Incomplete SkeletonAdaptive saf fragment table");
        for (std::size_t f = 0; f < globalTriangleRefs.size(); ++f)
            if (adaptiveReasons.find(f) == adaptiveReasons.end())
                throw std::runtime_error("Missing SkeletonAdaptive saf fragment index");
    }
    if (microMeshes.size() < expectedTetCount) microMeshes.resize(expectedTetCount);

    if (loadProgress)
        loadProgress(0.97f, "Validating clipped-fragment attributes");
    for (MicroMesh& mesh : microMeshes)
    {
        if (mesh.normals.size() != mesh.vertices.size()) mesh.normals.assign(mesh.vertices.size(), Vec3{ 0.0f, 1.0f, 0.0f });
        if (mesh.vertexInfluences.size() != mesh.vertices.size()) mesh.vertexInfluences.assign(mesh.vertices.size(), defaultInfluence());
        if (mesh.texcoords.size() != mesh.vertices.size() ||
            mesh.tangents.size() != mesh.vertices.size() ||
            mesh.normalMapAttributesPresentForVertex.size() != mesh.vertices.size())
        {
            throw std::runtime_error("Mini-mesh normal-map vertex attribute counts do not match its vertex count.");
        }
        if (mesh.normalMapAttributesPresentForTriangle.size() !=
            mesh.triangles.size())
        {
            throw std::runtime_error(
                "Mini-mesh normal-map triangle attribute counts do not match its triangle count.");
        }
        if (mesh.sourceTriangleForTriangle.size() != mesh.triangles.size())
            throw std::runtime_error("Mini-mesh source-triangle record count does not match its triangle count.");
        for (int sourceTriangle : mesh.sourceTriangleForTriangle)
        {
            if (sourceTriangle < 0)
            {
                throw std::runtime_error(
                    "Clipped-fragment OBJ is missing an st source-triangle record for an emitted triangle. "
                    "Regenerate it with the current SkinnedTetCageBuilder sample.");
            }
        }
        if (mesh.tangentHandednessForTriangle.size() != mesh.triangles.size())
            throw std::runtime_error("Mini-mesh tf record count does not match its triangle count.");

        // Clipping interpolates tangent.xyz and can legitimately interpolate
        // tangent.w on an ORIGINAL mixed-sign triangle. The builder's tf
        // record is authoritative: zero selects the geometric fallback
        // frame; +/-1 requires every emitted corner to retain that exact unit
        // sign. Without tf, use the exported smooth frame only
        // when all three unit signs agree, otherwise select the same safe
        // geometric fallback. Never vote or interpolate w.
        for (std::size_t triangleIndex = 0u;
             triangleIndex < mesh.triangles.size();
             ++triangleIndex)
        {
            std::int8_t& status =
                mesh.tangentHandednessForTriangle[triangleIndex];
            const Triangle& triangle = mesh.triangles[triangleIndex];
            const bool hasAttributes =
                mesh.normalMapAttributesPresentForTriangle[triangleIndex] != 0u;
            if (!hasAttributes)
            {
                if (status == 1 || status == -1)
                {
                    throw std::runtime_error(
                        "A nonzero tf record requires vt and tg attributes on all three face corners.");
                }
                continue;
            }

            int unanimousUnitSign = 0;
            bool allPositive = true;
            bool allNegative = true;
            for (uint32_t vertexIndex : triangle.i)
            {
                const float handedness = mesh.tangents[vertexIndex].w;
                allPositive = allPositive &&
                    std::fabs(handedness - 1.0f) <= 1.0e-4f;
                allNegative = allNegative &&
                    std::fabs(handedness + 1.0f) <= 1.0e-4f;
            }
            if (allPositive)
                unanimousUnitSign = 1;
            else if (allNegative)
                unanimousUnitSign = -1;

            if (status == 1 || status == -1)
            {
                if (unanimousUnitSign != status)
                {
                    throw std::runtime_error(
                        "A nonzero tf record disagrees with the emitted corner tangent signs.");
                }
            }
            // Keep 2 as an explicit "tf absent" sentinel for diagnostics.
            // The renderer combines that fact with the authoritative original
            // GLB triangle classification before choosing the smooth or
            // geometric frame.
        }
        mesh.sharedBorderFaceMask.assign(mesh.vertices.size(), 0u);
    }
    if (loadProgress)
        loadProgress(1.0f, "Clipped-fragment OBJ loaded and validated");
}

CageAnimation loadAnimationFile(
    const std::string& path,
    std::size_t expectedVertexCount,
    const StartupProgressCallback& loadProgress = StartupProgressCallback{})
{
    CageAnimation anim;
    if (path.empty()) return anim;

    std::ifstream file(path);
    if (!file) throw std::runtime_error("Cannot open cage animation file: " + path);

    std::error_code fileSizeError;
    const std::uintmax_t fileSize = std::filesystem::file_size(
        std::filesystem::u8path(path),
        fileSizeError);
    const std::uintmax_t progressStep = fileSizeError
        ? 1024u * 1024u
        : std::max<std::uintmax_t>(1024u * 1024u, fileSize / 100u);
    std::uintmax_t nextProgressByte = 0u;
    std::size_t lineNumber = 0u;
    if (loadProgress)
        loadProgress(0.0f, "Opening cage-keyframe animation");

    std::string line;
    std::size_t declaredVertices = 0;
    std::size_t declaredFrames = 0;
    std::vector<Vec3> currentFrame;

    while (std::getline(file, line))
    {
        ++lineNumber;
        if (loadProgress && (lineNumber % 4096u) == 0u)
        {
            const std::streampos position = file.tellg();
            if (position >= std::streampos(0) &&
                static_cast<std::uintmax_t>(position) >= nextProgressByte)
            {
                const std::uintmax_t bytes =
                    static_cast<std::uintmax_t>(position);
                const float fraction = fileSizeError || fileSize == 0u
                    ? 0.0f
                    : std::min(
                        0.99f,
                        static_cast<float>(bytes) /
                            static_cast<float>(fileSize));
                std::ostringstream status;
                status << "Reading cage-keyframe animation line " << lineNumber;
                loadProgress(fraction, status.str());
                nextProgressByte = bytes + progressStep;
            }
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
    if (loadProgress)
        loadProgress(1.0f, "Cage-keyframe animation loaded");
    return anim;
}


double sceneCoordinateScale(const TetCageScene& scene)
{
    if (scene.restVertices.empty()) return 1.0;

    double minX = scene.restVertices.front().x;
    double minY = scene.restVertices.front().y;
    double minZ = scene.restVertices.front().z;
    double maxX = minX;
    double maxY = minY;
    double maxZ = minZ;
    double maxAbs = std::max({ std::fabs(minX), std::fabs(minY), std::fabs(minZ) });
    for (const Vec3& p : scene.restVertices)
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
        if (cageVertex < 0 || static_cast<std::size_t>(cageVertex) >= scene.restVertices.size())
            throw std::runtime_error("Tet face references a cage vertex outside the rest cage.");
        p[corner] = scene.restVertices[static_cast<std::size_t>(cageVertex)];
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


std::vector<uint32_t> buildRestVertexWeldIds(
    const TetCageScene& scene,
    double weldTolerance,
    const StartupProgressCallback& progress)
{
    using CellKey = std::array<std::int64_t, 3>;
    const double inverseCellSize = 1.0 / weldTolerance;
    const double toleranceSquared = weldTolerance * weldTolerance;
    const uint32_t invalid = std::numeric_limits<uint32_t>::max();
    std::map<CellKey, std::vector<uint32_t>> buckets;
    std::vector<Vec3> representatives;
    std::vector<uint32_t> ids(scene.restVertices.size(), invalid);
    const std::size_t progressStride = std::max<std::size_t>(
        1u, scene.restVertices.size() / 64u);

    for (std::size_t vertexIndex = 0; vertexIndex < scene.restVertices.size(); ++vertexIndex)
    {
        if (progress && (vertexIndex % progressStride) == 0u)
        {
            const float fraction = scene.restVertices.empty()
                ? 1.0f
                : static_cast<float>(vertexIndex) /
                    static_cast<float>(scene.restVertices.size());
            progress(fraction, "Welding coincident cage vertices for copied-face audit");
        }
        const Vec3& p = scene.restVertices[vertexIndex];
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
    if (progress)
        progress(1.0f, "Coincident cage-vertex weld map ready");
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
    const Vec3& apexA = scene.restVertices[static_cast<std::size_t>(
        tetA.v[static_cast<std::size_t>(a.faceIndex)])];
    const Vec3& apexB = scene.restVertices[static_cast<std::size_t>(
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
    double faceDistanceTolerance,
    const std::function<void()>& heartbeat)
{
    const SharedFaceFrame frame = makeSharedFaceFrame(
        scene, face.tetIndex, face.faceIndex);
    const MicroMeshBoundaryTopology& topology =
        topologies[static_cast<std::size_t>(face.tetIndex)];
    std::vector<SharedBoundaryEdgeRef> result;
    for (std::size_t edgeIndex = 0; edgeIndex < topology.boundaryEdges.size(); ++edgeIndex)
    {
        if (heartbeat && (edgeIndex & 4095u) == 0u)
            heartbeat();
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
    float sharedEdgeRelativeTolerance,
    const std::function<void()>& heartbeat)
{
    CopiedFaceInterfaceMatch match;
    const std::vector<SharedBoundaryEdgeRef> edgesA = boundaryEdgesOnTetFace(
        scene, topologies, a, faceDistanceTolerance, heartbeat);
    const std::vector<SharedBoundaryEdgeRef> edgesB = boundaryEdgesOnTetFace(
        scene, topologies, b, faceDistanceTolerance, heartbeat);
    if (edgesA.empty() || edgesB.empty()) return match;

    const SharedFaceFrame frame = makeSharedFaceFrame(scene, a.tetIndex, a.faceIndex);
    const double distanceTolerance = std::max(
        frame.scale * static_cast<double>(sharedEdgeRelativeTolerance),
        weldTolerance * 4.0);
    const double overlapTolerance = std::max(
        frame.scale * 1.0e-8,
        weldTolerance * 0.5);

    std::size_t comparisonCount = 0u;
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
            if (heartbeat && (comparisonCount & 4095u) == 0u)
                heartbeat();
            ++comparisonCount;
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
    if (progress)
        progress(0.0f, "Preparing copied deformation-region interface audit");
    scene.forceDirectSkinningTets.assign(scene.tets.size(), 0u);
    scene.unsafeCoincidentCageVertexPairs.clear();

    const StartupProgressCallback weldProgress = progress
        ? StartupProgressCallback(
            [progress](float fraction, const std::string& status)
            {
                progress(0.02f + 0.20f * fraction, status);
            })
        : StartupProgressCallback{};
    const std::vector<uint32_t> restVertexWeldIds =
        buildRestVertexWeldIds(scene, weldTolerance, weldProgress);
    if (progress)
        progress(0.23f, "Indexing geometrically coincident cage faces");
    std::map<std::array<uint32_t, 3>, std::vector<TetFaceIncidence>> geometricFaces;
    const std::size_t tetProgressStride = std::max<std::size_t>(
        1u, scene.tets.size() / 64u);
    for (std::size_t tetIndex = 0; tetIndex < scene.tets.size(); ++tetIndex)
    {
        if (progress && (tetIndex % tetProgressStride) == 0u)
        {
            const float fraction = scene.tets.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(scene.tets.size());
            progress(
                0.23f + 0.27f * fraction,
                "Indexing geometrically coincident cage faces");
        }
        for (int faceIndex = 0; faceIndex < 4; ++faceIndex)
        {
            const TetFaceIncidence face{
                static_cast<int>(tetIndex), faceIndex };
            geometricFaces[geometricTetFaceKey(
                scene, restVertexWeldIds, face)].push_back(face);
        }
    }

    std::set<std::array<int, 2>> unsafeVertexPairs;
    std::size_t processedFaceGroupCount = 0u;
    for (const auto& item : geometricFaces)
    {
        const float groupFraction = geometricFaces.empty()
            ? 1.0f
            : static_cast<float>(processedFaceGroupCount) /
                static_cast<float>(geometricFaces.size());
        const float auditProgress = 0.50f + 0.47f * groupFraction;
        if (progress && (processedFaceGroupCount & 255u) == 0u)
            progress(auditProgress, "Matching copied-face surface continuations");
        ++processedFaceGroupCount;
        const std::function<void()> heartbeat = progress
            ? std::function<void()>(
                [progress, auditProgress]()
                {
                    progress(
                        auditProgress,
                        "Matching copied-face surface continuations");
                })
            : std::function<void()>{};
        const std::vector<TetFaceIncidence>& incidences = item.second;
        std::size_t pairCount = 0u;
        for (std::size_t i = 0; i < incidences.size(); ++i)
        {
            for (std::size_t j = i + 1; j < incidences.size(); ++j)
            {
                if (heartbeat && (pairCount & 255u) == 0u)
                    heartbeat();
                ++pairCount;
                const TetFaceIncidence& a = incidences[i];
                const TetFaceIncidence& b = incidences[j];
                if (a.tetIndex == b.tetIndex) continue;
                if (scene.tetFaceNeighbors[static_cast<std::size_t>(a.tetIndex)]
                        [static_cast<std::size_t>(a.faceIndex)] == b.tetIndex)
                {
                    continue;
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
                        sharedEdgeRelativeTolerance,
                        heartbeat);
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
                    scene, restVertexWeldIds, a, b, unsafeVertexPairs);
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
    if (progress)
        progress(1.0f, "Copied deformation-region interface audit complete");
}


} // namespace

void buildMicroMeshSeamAdjacency(
    TetCageScene& scene,
    float additionalFaceDistanceTolerance,
    float sharedEdgeRelativeTolerance,
    const StartupProgressCallback& startupProgress)
{
    const auto reportProgress = [&](float fraction, const std::string& status)
    {
        if (startupProgress)
            startupProgress(fraction, status);
    };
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

    reportProgress(0.0f, "Building tetrahedron face adjacency");
    std::map<std::array<int, 3>, std::vector<TetFaceIncidence>> faceIncidences;
    const std::size_t tetProgressStride = std::max<std::size_t>(
        1u,
        scene.tets.size() / 64u);
    for (std::size_t tetIndex = 0; tetIndex < scene.tets.size(); ++tetIndex)
    {
        if (startupProgress && (tetIndex % tetProgressStride) == 0u)
        {
            std::ostringstream status;
            status << "Building tet-face adjacency " << tetIndex
                   << "/" << scene.tets.size();
            const float fraction = scene.tets.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(scene.tets.size());
            reportProgress(0.15f * fraction, status.str());
        }
        const Tet& tet = scene.tets[tetIndex];
        for (int corner = 0; corner < 4; ++corner)
        {
            const int vertexIndex = tet.v[static_cast<std::size_t>(corner)];
            if (vertexIndex < 0 || static_cast<std::size_t>(vertexIndex) >= scene.restVertices.size())
                throw std::runtime_error("Tet references a cage vertex outside the rest cage while building face adjacency.");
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

    reportProgress(0.15f, "Extracting welded mini-mesh boundary topology");
    std::vector<MicroMeshBoundaryTopology> topologies(scene.microMeshes.size());
    const std::size_t meshProgressStride = std::max<std::size_t>(
        1u,
        scene.microMeshes.size() / 64u);
    for (std::size_t tetIndex = 0; tetIndex < scene.microMeshes.size(); ++tetIndex)
    {
        if (startupProgress && (tetIndex % meshProgressStride) == 0u)
        {
            std::ostringstream status;
            status << "Extracting fragment boundaries " << tetIndex
                   << "/" << scene.microMeshes.size();
            const float fraction = scene.microMeshes.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(scene.microMeshes.size());
            reportProgress(0.15f + 0.30f * fraction, status.str());
        }
        topologies[tetIndex] = buildMicroMeshBoundaryTopology(
            scene.microMeshes[tetIndex], weldTolerance);
        scene.seamStats.boundaryEdgeCount += topologies[tetIndex].boundaryEdges.size();
    }

    using GroupKey = std::tuple<int, int, int>;
    std::map<GroupKey, SharedBoundaryEdgeGroup> groups;
    reportProgress(0.45f, "Classifying shared-face boundary candidates");
    for (std::size_t tetIndex = 0; tetIndex < topologies.size(); ++tetIndex)
    {
        if (startupProgress && (tetIndex % meshProgressStride) == 0u)
        {
            std::ostringstream status;
            status << "Classifying shared boundaries " << tetIndex
                   << "/" << topologies.size();
            const float fraction = topologies.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(topologies.size());
            reportProgress(0.45f + 0.20f * fraction, status.str());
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

    reportProgress(0.65f, "Matching cross-tet source-surface segments");
    std::size_t groupIndex = 0u;
    const std::size_t groupProgressStride = std::max<std::size_t>(
        1u,
        groups.size() / 64u);
    for (const auto& item : groups)
    {
        if (startupProgress && (groupIndex % groupProgressStride) == 0u)
        {
            std::ostringstream status;
            status << "Matching shared boundary groups " << groupIndex
                   << "/" << groups.size();
            const float fraction = groups.empty()
                ? 1.0f
                : static_cast<float>(groupIndex) /
                    static_cast<float>(groups.size());
            reportProgress(0.65f + 0.25f * fraction, status.str());
        }
        ++groupIndex;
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

    reportProgress(0.92f, "Auditing copied deformation-region interfaces");
    auditCopiedTetFaceInterfaces(
        scene,
        topologies,
        faceDistanceTolerance,
        weldTolerance,
        sharedEdgeRelativeTolerance,
        startupProgress
            ? StartupProgressCallback(
                [startupProgress](float fraction, const std::string& status)
                {
                    startupProgress(0.92f + 0.08f * fraction, status);
                })
            : StartupProgressCallback{});
    reportProgress(1.0f, "Cross-tet seam analysis complete");
}

TetCageScene loadTetCageScene(
    const std::string& cageObjPath,
    const std::string& fragmentsObjPath,
    const std::string& gltfPath,
    int animationIndex,
    const std::string& cageAnimationPath,
    const std::string& reconstructionErrorObjPath,
    const StartupProgressCallback& startupProgress)
{
    const auto reportProgress = [&](float fraction, const char* status)
    {
        if (startupProgress)
            startupProgress(fraction, status);
    };

    TetCageScene scene;
    std::unordered_map<int, std::vector<GltfSkinning::Influence>> explicitSkinRecords;
    reportProgress(0.00f, "Reading the tet-cage OBJ");
    const StartupProgressCallback cageProgress = startupProgress
        ? StartupProgressCallback(
            [&](float fraction, const std::string& status)
            {
                startupProgress(0.15f * fraction, status);
            })
        : StartupProgressCallback{};
    bool hasAdaptiveQuality = false;
    loadCageObj(
        cageObjPath,
        scene.restVertices,
        scene.tets,
        scene.tetReconstructionErrors,
        scene.hasTetReconstructionErrors,
        explicitSkinRecords,
        hasAdaptiveQuality,
        cageProgress);
    reportProgress(0.16f, "Reading optional reconstruction-error records");
    const StartupProgressCallback reconstructionProgress = startupProgress
        ? StartupProgressCallback(
            [&](float fraction, const std::string& status)
            {
                startupProgress(0.16f + 0.06f * fraction, status);
            })
        : StartupProgressCallback{};
    loadReconstructionErrorObj(
        reconstructionErrorObjPath,
        scene.tetReconstructionErrors,
        scene.hasTetReconstructionErrors,
        reconstructionProgress);
    if (scene.tetReconstructionErrors.size() > scene.tets.size())
        throw std::runtime_error("Reconstruction-error te record references a tet index beyond the cage OBJ tet count. Check that --reconstruction-error-obj was generated from the same cage.");
    if (scene.tetReconstructionErrors.size() < scene.tets.size())
        scene.tetReconstructionErrors.resize(scene.tets.size(), 0.0f);
    if (scene.tetReconstructionErrors.size() > scene.tets.size())
        scene.tetReconstructionErrors.resize(scene.tets.size());
    reportProgress(0.23f, "Reading clipped fragment geometry and attributes");
    const StartupProgressCallback fragmentProgress = startupProgress
        ? StartupProgressCallback(
            [&](float fraction, const std::string& status)
            {
                startupProgress(0.23f + 0.24f * fraction, status);
            })
        : StartupProgressCallback{};
    loadFragmentsObj(
        fragmentsObjPath,
        scene.microMeshes,
        scene.tets.size(),
        scene.clippedSurfacePlaneOffset,
        hasAdaptiveQuality,
        fragmentProgress);
    reportProgress(0.48f, "Analyzing cross-tet seams and copied interfaces");
    const StartupProgressCallback seamProgress = startupProgress
        ? StartupProgressCallback(
            [&](float fraction, const std::string& status)
            {
                startupProgress(0.48f + 0.17f * fraction, status);
            })
        : StartupProgressCallback{};
    buildMicroMeshSeamAdjacency(scene, 0.0f, 2.0e-4f, seamProgress);

    if (!gltfPath.empty())
    {
        reportProgress(0.66f, "Loading the animated GLB/GLTF and material data");
        const GltfSkinning::LoadProgressCallback gltfProgress = startupProgress
            ? GltfSkinning::LoadProgressCallback(
                [&](float fraction, const std::string& status)
                {
                    startupProgress(
                        0.66f + 0.18f * fraction,
                        std::string("GLB/GLTF: ") + status);
                })
            : GltfSkinning::LoadProgressCallback{};
        scene.skinningAsset = GltfSkinning::loadSkinningAsset(
            gltfPath,
            animationIndex,
            gltfProgress);
        reportProgress(0.84f, "Transferring source skinning to cage vertices");
        const GltfSkinning::LoadProgressCallback transferProgress = startupProgress
            ? GltfSkinning::LoadProgressCallback(
                [&](float fraction, const std::string& status)
                {
                    startupProgress(
                        0.84f + 0.09f * fraction,
                        status);
                })
            : GltfSkinning::LoadProgressCallback{};
        scene.cageVertexInfluences =
            GltfSkinning::transferNearestSkinningToCage(
                scene.skinningAsset,
                scene.restVertices,
                transferProgress);

        if (hasAdaptiveQuality)
        {
            // This affine-only renderer's GPU importer needs positive rows.
            // Never replace confined adaptive bindings with nearest transfer.
            if (explicitSkinRecords.size() != scene.restVertices.size())
                throw std::runtime_error("SkeletonAdaptive hybrid playback requires complete explicit weighted cage rows; use SkinnedTetCageDXRSample for static rows");
            for (std::size_t v = 0; v < scene.restVertices.size(); ++v)
            {
                const auto row = explicitSkinRecords.find(static_cast<int>(v));
                if (row == explicitSkinRecords.end() || row->second.empty())
                    throw std::runtime_error("Missing weighted SkeletonAdaptive cage vw row");
                for (const auto& influence : row->second)
                    if (influence.boneID < 0 || static_cast<std::size_t>(influence.boneID) >= scene.skinningAsset.boneCount())
                        throw std::runtime_error("SkeletonAdaptive cage weights address a bone outside the matching skin");
            }
        }

        // Optional non-standard cage OBJ records can override nearest-source
        // transfer for workflows that export optimized tet-cage weights:
        //     vw <1-based-cage-vertex> <boneID> <weight> [<boneID> <weight> ...]
        // or comment form:
        //     # skin v <1-based-cage-vertex> <boneID> <weight> ...
        for (const auto& kv : explicitSkinRecords)
        {
            if (kv.first >= 0 && kv.first < static_cast<int>(scene.cageVertexInfluences.size()))
                scene.cageVertexInfluences[static_cast<std::size_t>(kv.first)] = kv.second;
        }
    }
    else if (!cageAnimationPath.empty())
    {
        reportProgress(0.72f, "Loading the cage-keyframe animation");
        const StartupProgressCallback animationProgress = startupProgress
            ? StartupProgressCallback(
                [&](float fraction, const std::string& status)
                {
                    startupProgress(0.72f + 0.21f * fraction, status);
                })
            : StartupProgressCallback{};
        scene.cageAnimation = loadAnimationFile(
            cageAnimationPath,
            scene.restVertices.size(),
            animationProgress);
    }
    reportProgress(0.94f, "Validating deformation-region continuity");
    updateUnsafeCopiedFaceBoneWeightDiagnostics(scene);
    if (scene.seamStats.unsafeVisibleSurfaceInterfaceCount != 0u)
    {
        std::ostringstream message;
        message
            << "Unsafe deformation-region cage rejected by the affine-only tet benchmark: "
            << scene.seamStats.unsafeVisibleSurfaceInterfaceCount
            << " geometrically copied tet-face interface(s) are crossed by the composite source surface ("
            << scene.seamStats.unsafeMatchedSegmentPairCount
            << " matching border-segment pair(s), "
            << scene.seamStats.forcedDirectTetCount
            << " affected tet(s), "
            << scene.seamStats.unsafeCoincidentCageVertexPairMismatchCount
            << "/" << scene.seamStats.unsafeCoincidentCageVertexPairCount
            << " coincident copied cage-vertex pair(s) have different bone weights, max total-variation mismatch "
            << scene.seamStats.maximumBoneWeightTotalVariationMismatch
            << "). The affine-only tet path has no directly skinned fragment fallback and would open holes here. "
            << "Rebuild without --separate-deforming-regions, use a repaired cage whose copied faces lie only in empty space, "
            << "or inspect the asset in SkinnedTetCageDXRSample, which forces these tets to direct skinning.";
        throw std::runtime_error(message.str());
    }
    reportProgress(1.00f, "Scene files loaded and validated");
    return scene;
}

std::string sceneStats(const TetCageScene& scene)
{
    std::size_t triCount = 0;
    std::size_t microVertexCount = 0;
    std::size_t nonEmpty = 0;
    for (const MicroMesh& m : scene.microMeshes)
    {
        triCount += m.triangles.size();
        microVertexCount += m.vertices.size();
        if (!m.triangles.empty()) ++nonEmpty;
    }

    std::ostringstream os;
    const float maxTetReconstructionError = scene.tetReconstructionErrors.empty() ? 0.0f : *std::max_element(scene.tetReconstructionErrors.begin(), scene.tetReconstructionErrors.end());
    const std::size_t positiveTetReconstructionErrors = static_cast<std::size_t>(std::count_if(scene.tetReconstructionErrors.begin(), scene.tetReconstructionErrors.end(), [](float s) { return s > 0.0f; }));

    os << "tet vertices=" << scene.restVertices.size()
       << ", tetrahedra=" << scene.tets.size()
       << ", non-empty micro-meshes=" << nonEmpty
       << ", micro vertices=" << microVertexCount
       << ", micro triangles=" << triCount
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
       << ", unclassified copied interfaces=" << scene.seamStats.conservativelyForcedUnclassifiedInterfaceCount
       << ", unsafe coincident cage-vertex pairs=" << scene.seamStats.unsafeCoincidentCageVertexPairCount
       << ", differing copied cage-weight pairs=" << scene.seamStats.unsafeCoincidentCageVertexPairMismatchCount
       << ", max copied cage-weight TV mismatch=" << scene.seamStats.maximumBoneWeightTotalVariationMismatch
       << ", skeletal=" << (scene.hasSkeletalPlayback() ? "yes" : "no")
       << ", bones=" << scene.skinningAsset.boneCount()
       << ", cage animation frames=" << scene.cageAnimation.frames.size();
    return os.str();
}

std::vector<Vec3> sampleCageVertices(const TetCageScene& scene, float timeSeconds)
{
    if (scene.hasSkeletalPlayback())
    {
        return scene.skinningAsset.skinVertices(scene.restVertices, scene.cageVertexInfluences, timeSeconds);
    }

    if (scene.cageAnimation.frames.empty()) return scene.restVertices;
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

MicroMesh makeMicroMeshLocalToRestTetV0(const TetCageScene& scene, uint32_t tetIndex)
{
    if (tetIndex >= scene.tets.size()) throw std::runtime_error("Tet index out of range.");

    MicroMesh out = scene.microMeshes[static_cast<std::size_t>(tetIndex)];
    const Tet& tet = scene.tets[static_cast<std::size_t>(tetIndex)];

    const Vec3 v0 = scene.restVertices[static_cast<std::size_t>(tet.v[0])];

    // The builder may intentionally export mini-mesh vertices that lie slightly
    // outside the exact rest tetrahedron. Those small overlaps come from
    // augmented CPU clipping and are useful for keeping the independently
    // transformed DXR instances visually watertight. Do not clamp or snap these
    // vertices back into the tetrahedron here. The BLAS stores the exported
    // rest-space fragment positions relative to the tet's rest v0, and the TLAS
    // instance transform then applies the affine rest-tet-to-animated-tet map.
    for (Vec3& v : out.vertices)
        v = v - v0;

    return out;
}
