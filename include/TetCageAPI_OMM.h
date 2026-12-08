// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Optional portable opacity-micromap types, validation, conservative rebaking and packing.
// Include TetCageAPI.h so feature selection and dependency ordering are shared.
#if !defined(TETCAGEAPI_INTERNAL_INCLUDE_ACTIVE)
#error "Include TetCageAPI.h instead of this companion header"
#endif

namespace TetCageAPI
{
// =============================================================================
// Optional portable CPU opacity-micromap module
// =============================================================================
namespace omm
{
inline constexpr bool supportEnabled = true;
// Identifies whether one encoded microtriangle uses one state bit or two state bits.
// Values match the D3D12 logical format values but this header does not include D3D12 headers or
// create GPU resources.
enum class OpacityMicromapFormat : std::uint32_t
{
    OC1_2State = 1,
    OC1_4State = 2
};

// Provides platform-neutral state values used while validating, decoding, conservatively rebaking,
// and packing opacity micromaps.
enum class OpacityMicromapState : std::uint8_t
{
    Transparent = 0,
    Opaque = 1,
    UnknownTransparent = 2,
    UnknownOpaque = 3
};

// Selects implicit indexing or an explicit unsigned 8-, 16-, or 32-bit index stream.
// The top five encodings in every explicit width correspond to logical values -1 through -5.
enum class OpacityMicromapIndexFormat : std::uint8_t
{
    None = 0,
    UInt8 = 1,
    UInt16 = 2,
    UInt32 = 4
};

// Represents uniform full-triangle opacity without allocating an OMM descriptor or encoded payload.
// ClusterSkip is decoded so invalid source data can be diagnosed, but it is rejected for this API
// because clipped mini-meshes are ordinary triangle geometry rather than clustered geometry.
enum class OpacityMicromapSpecialIndex : std::int32_t
{
    FullyTransparent = -1,
    FullyOpaque = -2,
    FullyUnknownTransparent = -3,
    FullyUnknownOpaque = -4,
    ClusterSkip = -5
};

// Returns true for all five logical DXR special encodings (-1 through -5).
inline bool isOpacityMicromapSpecialIndex(std::int32_t value)
{
    return value <= static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyTransparent) &&
           value >= static_cast<std::int32_t>(OpacityMicromapSpecialIndex::ClusterSkip);
}

// Ordinary triangle geometry may use only the four uniform references (-1
// through -4). ClusterSkip belongs to clustered geometry and is rejected here.
inline bool isOrdinaryBlasOpacityMicromapSpecialIndex(std::int32_t value)
{
    return value <= static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyTransparent) &&
           value >= static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyUnknownOpaque);
}

// Returns a stable diagnostic name for an OMM payload format.
inline const char* opacityMicromapFormatName(OpacityMicromapFormat format)
{
    switch (format)
    {
    case OpacityMicromapFormat::OC1_2State: return "oc1-2-state";
    case OpacityMicromapFormat::OC1_4State: return "oc1-4-state";
    }
    return "unknown";
}

// Returns a stable diagnostic name for an OMM index format.
inline const char* opacityMicromapIndexFormatName(OpacityMicromapIndexFormat format)
{
    switch (format)
    {
    case OpacityMicromapIndexFormat::None: return "none";
    case OpacityMicromapIndexFormat::UInt8: return "uint8";
    case OpacityMicromapIndexFormat::UInt16: return "uint16";
    case OpacityMicromapIndexFormat::UInt32: return "uint32";
    }
    return "unknown";
}

// Selects the subdivision level of a rebaked clipped-child micromap.
enum class OpacityMicromapSubdivisionPolicy : std::uint8_t
{
    PreserveSourceLevel,
    PreserveSourceDensity,
    FixedLevel
};

// Chooses the conservative unknown state emitted when a destination footprint overlaps incompatible
// families.
enum class OpacityMicromapMixedStatePolicy : std::uint8_t
{
    UnknownTransparent,
    UnknownOpaque
};

// Configures child resolution, conservative fallback behavior, optional source-barycentric output,
// and bounded multithreaded work.
// These settings affect render metadata only. Cage construction, bindings, optimization, and
// non-augmented embedded samples are unchanged.
struct OpacityMicromapClipOptions
{
    OpacityMicromapSubdivisionPolicy subdivisionPolicy =
        OpacityMicromapSubdivisionPolicy::PreserveSourceDensity;
    int fixedSubdivisionLevel = 0;
    int maximumSubdivisionLevel = 12;
    int subdivisionLevelBias = 0;
    OpacityMicromapMixedStatePolicy mixedStatePolicy =
        OpacityMicromapMixedStatePolicy::UnknownOpaque;

    // Maximum positively overlapping source leaves visited while classifying
    // one destination microtriangle. Zero removes the cap. Reaching the cap is
    // correctness-preserving: the destination becomes the configured unknown.
    std::size_t maximumSourceLeavesPerDestinationMicrotriangle = 262144u;

    // Approximate total temporary classification and encoded output bytes in
    // one parallel batch. One oversized child is still allowed to run alone.
    // Zero disables memory-based batching.
    std::size_t maximumParallelRebakeWorkingSetBytes = 128u * 1024u * 1024u;

    // Exposes one original-source barycentric coordinate per generated local
    // vertex. This can support a later application-owned exact alpha test for
    // destination cells conservatively classified as unknown.
    bool outputSourceTriangleBarycentrics = true;
};

// Describes the byte offset, subdivision level, and OC1 format of one encoded source or generated
// opacity micromap.
// The two 16-bit fields deliberately mirror the native eight-byte little-endian upload record.
// Static assertions below guard the ABI.
struct CpuOpacityMicromapDesc
{
    std::uint32_t byteOffset;
    std::uint32_t subdivisionLevel : 16;
    OpacityMicromapFormat format : 16;

    CpuOpacityMicromapDesc()
        : byteOffset(0u),
          subdivisionLevel(0u),
          format(OpacityMicromapFormat::OC1_2State)
    {
    }

    CpuOpacityMicromapDesc(
        std::uint32_t offset,
        std::uint32_t level,
        OpacityMicromapFormat payloadFormat)
        : byteOffset(offset),
          subdivisionLevel(level),
          format(payloadFormat)
    {
    }
};

// Portable twelve-byte descriptor histogram record used when a caller later builds an OMM array
// resource.
struct CpuOpacityMicromapHistogramEntry
{
    std::uint32_t count = 0;
    std::uint32_t subdivisionLevel = 0;
    OpacityMicromapFormat format = OpacityMicromapFormat::OC1_2State;
};

static_assert(sizeof(CpuOpacityMicromapDesc) == 8u,
    "CpuOpacityMicromapDesc must retain its eight-byte upload layout");
static_assert(sizeof(CpuOpacityMicromapHistogramEntry) == 12u,
    "CpuOpacityMicromapHistogramEntry must retain its twelve-byte upload layout");
static_assert(std::is_standard_layout<CpuOpacityMicromapDesc>::value,
    "CpuOpacityMicromapDesc must remain standard-layout");
static_assert(std::is_trivially_copyable<CpuOpacityMicromapDesc>::value,
    "CpuOpacityMicromapDesc must remain trivially copyable");
static_assert(std::is_standard_layout<CpuOpacityMicromapHistogramEntry>::value,
    "CpuOpacityMicromapHistogramEntry must remain standard-layout");
static_assert(std::is_trivially_copyable<CpuOpacityMicromapHistogramEntry>::value,
    "CpuOpacityMicromapHistogramEntry must remain trivially copyable");
static_assert(offsetof(CpuOpacityMicromapDesc, byteOffset) == 0u,
    "CpuOpacityMicromapDesc byteOffset must begin at byte zero");
static_assert(offsetof(CpuOpacityMicromapHistogramEntry, count) == 0u &&
              offsetof(CpuOpacityMicromapHistogramEntry, subdivisionLevel) == 4u &&
              offsetof(CpuOpacityMicromapHistogramEntry, format) == 8u,
    "CpuOpacityMicromapHistogramEntry fields must retain the native CPU layout");

// Non-owning source or staging view over an implicit or explicit per-triangle OMM reference stream.
struct CpuOpacityMicromapIndexBufferView
{
    const void* data = nullptr;
    std::size_t count = 0;
    std::size_t strideBytes = 0;
    OpacityMicromapIndexFormat format = OpacityMicromapIndexFormat::None;
};

// Lets an engine attach already-encoded source OMM data without GPU addresses, D3D12 headers, or
// ownership transfer.
struct CpuOpacityMicromapArrayView
{
    const std::uint8_t* encodedData = nullptr;
    std::size_t encodedDataSize = 0;
    const CpuOpacityMicromapDesc* descs = nullptr;
    std::size_t descCount = 0;
    std::size_t descStrideBytes = sizeof(CpuOpacityMicromapDesc);
    const CpuOpacityMicromapHistogramEntry* histogram = nullptr;
    std::size_t histogramCount = 0;
    std::size_t histogramStrideBytes = sizeof(CpuOpacityMicromapHistogramEntry);
};

// Preserves source geometry grouping while final clipping partitions ordinary and OMM-enabled child
// triangles.
// sourceTriangleIDs always address the original unfiltered source mesh. Explicit indices use
// triangleOmmIndices; format None means primitive i implicitly references i +
// opacityMicromapBaseLocation.
struct CpuSourceOmmGeometryView
{
    const std::uint32_t* sourceTriangleIDs = nullptr;
    std::size_t sourceTriangleCount = 0;
    std::uint32_t sourceGeometryID = 0;
    bool fallbackGeometryOpaque = false;
    bool usesOpacityMicromaps = false;
    CpuOpacityMicromapIndexBufferView triangleOmmIndices;
    std::uint32_t opacityMicromapBaseLocation = 0;
    const CpuOpacityMicromapArrayView* opacityMicromapArray = nullptr;
};

// Attaches source OMM metadata to ClipOptions in the original source triangle domain.
// The default empty view disables all OMM work and OMM-shaped output.
struct CpuSourceBlasOmmView
{
    const CpuSourceOmmGeometryView* geometries = nullptr;
    std::size_t geometryCount = 0;
    std::uint32_t defaultSourceGeometryID = 0;
    bool defaultGeometryOpaque = false;

    bool empty() const
    {
        return geometryCount == 0u;
    }
};

// Owned, mini-mesh-local encoded OMM array data produced after child rebaking and semantic
// deduplication.
struct OwnedOpacityMicromapArrayData
{
    std::vector<std::uint8_t> encodedData;
    std::vector<CpuOpacityMicromapDesc> descs;
    std::vector<CpuOpacityMicromapHistogramEntry> histogram;
};

// One ordinary geometry partition referencing the shared local vertex pool in ClippedTetMesh::mesh.
struct ClippedTetOrdinaryGeometryPart
{
    std::uint32_t sourceGeometryID = 0;
    bool geometryOpaque = false;
    std::vector<int> triangleIndices;
    std::vector<int> sourceTriangleForTriangle;
};

// One OMM-enabled geometry partition with stable primitive order and logical local-array/special
// references.
struct ClippedTetOmmGeometryPart
{
    std::uint32_t sourceGeometryID = 0;
    bool fallbackGeometryOpaque = false;
    std::vector<int> triangleIndices;
    std::vector<int> sourceTriangleForTriangle;
    std::vector<std::int32_t> logicalOmmReferences;
    OpacityMicromapIndexFormat recommendedIndexFormat = OpacityMicromapIndexFormat::UInt8;
};

// Owned explicit R8/R16/R32 staging bytes for one ClippedTetOmmGeometryPart.
struct OwnedOpacityMicromapIndexData
{
    std::vector<std::uint8_t> bytes;
    std::size_t count = 0;
    OpacityMicromapIndexFormat format = OpacityMicromapIndexFormat::UInt8;

    CpuOpacityMicromapIndexBufferView view() const
    {
        CpuOpacityMicromapIndexBufferView out;
        out.data = bytes.empty() ? nullptr : bytes.data();
        out.count = count;
        out.strideBytes = static_cast<std::size_t>(format);
        out.format = format;
        return out;
    }
};

// Portable CPU OMM output and diagnostics owned by one clipped tet mini-mesh.
struct ClippedTetOpacityMicromapData
{
    bool enabled = false;
    OwnedOpacityMicromapArrayData array;
    std::vector<ClippedTetOrdinaryGeometryPart> ordinaryGeometryParts;
    std::vector<ClippedTetOmmGeometryPart> ommGeometryParts;

    std::size_t ommTriangleCount = 0;
    std::size_t specialReferenceCount = 0;
    std::size_t generatedNonuniformOmmCount = 0;
    std::size_t deduplicatedReferenceCount = 0;
    std::size_t promotedToFourStateCount = 0;
    std::size_t unknownMicrotriangleCount = 0;
    std::size_t conservativeFallbackMicrotriangleCount = 0;
};

// Creates a non-owning staging view over owned generated OMM array vectors.
inline CpuOpacityMicromapArrayView makeCpuOpacityMicromapArrayView(
    const OwnedOpacityMicromapArrayData& owned)
{
    CpuOpacityMicromapArrayView view;
    view.encodedData = owned.encodedData.empty() ? nullptr : owned.encodedData.data();
    view.encodedDataSize = owned.encodedData.size();
    view.descs = owned.descs.empty() ? nullptr : owned.descs.data();
    view.descCount = owned.descs.size();
    view.descStrideBytes = sizeof(CpuOpacityMicromapDesc);
    view.histogram = owned.histogram.empty() ? nullptr : owned.histogram.data();
    view.histogramCount = owned.histogram.size();
    view.histogramStrideBytes = sizeof(CpuOpacityMicromapHistogramEntry);
    return view;
}

// Selects the smallest legal explicit output width without colliding with reserved special
// encodings.
inline OpacityMicromapIndexFormat chooseOpacityMicromapIndexFormat(
    const std::vector<std::int32_t>& logicalReferences)
{
    std::uint32_t maximumRegular = 0u;
    for (std::int32_t reference : logicalReferences)
    {
        if (reference < 0)
        {
            if (!isOrdinaryBlasOpacityMicromapSpecialIndex(reference))
            {
                throw std::runtime_error(
                    "OMM output special index must be one of -1 through -4; cluster skip is not legal");
            }
            continue;
        }
        maximumRegular = std::max(maximumRegular, static_cast<std::uint32_t>(reference));
    }

    if (maximumRegular <= 250u) return OpacityMicromapIndexFormat::UInt8;
    if (maximumRegular <= 65530u) return OpacityMicromapIndexFormat::UInt16;
    return OpacityMicromapIndexFormat::UInt32;
}

// Serializes signed logical OMM references into a width-specific little-endian unsigned index
// stream.
inline std::vector<std::uint8_t> packOpacityMicromapIndices(
    const std::vector<std::int32_t>& logicalReferences,
    OpacityMicromapIndexFormat format)
{
    std::uint64_t maximumRegular = 0u;
    std::uint64_t modulus = 0u;
    std::size_t width = 0u;
    switch (format)
    {
    case OpacityMicromapIndexFormat::UInt8:
        maximumRegular = 250u;
        modulus = std::uint64_t(1) << 8u;
        width = 1u;
        break;
    case OpacityMicromapIndexFormat::UInt16:
        maximumRegular = 65530u;
        modulus = std::uint64_t(1) << 16u;
        width = 2u;
        break;
    case OpacityMicromapIndexFormat::UInt32:
        maximumRegular = 0xfffffffau;
        modulus = std::uint64_t(1) << 32u;
        width = 4u;
        break;
    case OpacityMicromapIndexFormat::None:
    default:
        throw std::runtime_error("Generated OMM index output must use UInt8, UInt16, or UInt32");
    }

    if (logicalReferences.size() > std::numeric_limits<std::size_t>::max() / width)
        throw std::runtime_error("Packed OMM index byte count exceeds size_t");
    std::vector<std::uint8_t> bytes(logicalReferences.size() * width, 0u);
    for (std::size_t i = 0; i < logicalReferences.size(); ++i)
    {
        const std::int32_t logical = logicalReferences[i];
        std::uint64_t encoded = 0u;
        if (logical < 0)
        {
            if (!isOrdinaryBlasOpacityMicromapSpecialIndex(logical))
            {
                throw std::runtime_error(
                    "OMM output special index must be one of -1 through -4; cluster skip is not legal");
            }
            encoded = modulus - static_cast<std::uint64_t>(-static_cast<std::int64_t>(logical));
        }
        else
        {
            encoded = static_cast<std::uint32_t>(logical);
            if (encoded > maximumRegular)
                throw std::runtime_error("Regular OMM output index collides with a reserved special encoding");
        }

        const std::size_t offset = i * width;
        for (std::size_t byte = 0; byte < width; ++byte)
            bytes[offset + byte] = static_cast<std::uint8_t>((encoded >> (8u * byte)) & 0xffu);
    }
    return bytes;
}

// Chooses a legal width and creates owned staging bytes for one OMM geometry part.
inline OwnedOpacityMicromapIndexData packOpacityMicromapGeometryIndices(
    const ClippedTetOmmGeometryPart& part,
    OpacityMicromapIndexFormat format = OpacityMicromapIndexFormat::None)
{
    if (!part.triangleIndices.empty())
    {
        if ((part.triangleIndices.size() % 3u) != 0u)
            throw std::runtime_error("OMM geometry part triangle index count is not divisible by three");
        const std::size_t primitiveCount = part.triangleIndices.size() / 3u;
        if (part.logicalOmmReferences.size() != primitiveCount)
            throw std::runtime_error("OMM geometry part reference count does not match its primitive count");
    }
    if (format == OpacityMicromapIndexFormat::None)
        format = chooseOpacityMicromapIndexFormat(part.logicalOmmReferences);

    OwnedOpacityMicromapIndexData out;
    out.count = part.logicalOmmReferences.size();
    out.format = format;
    out.bytes = packOpacityMicromapIndices(part.logicalOmmReferences, format);
    return out;
}


} // namespace omm


using omm::OpacityMicromapFormat;
using omm::OpacityMicromapState;
using omm::OpacityMicromapIndexFormat;
using omm::OpacityMicromapSpecialIndex;
using omm::OpacityMicromapSubdivisionPolicy;
using omm::OpacityMicromapMixedStatePolicy;
using omm::OpacityMicromapClipOptions;
using omm::CpuOpacityMicromapDesc;
using omm::CpuOpacityMicromapHistogramEntry;
using omm::CpuOpacityMicromapArrayView;
using omm::CpuOpacityMicromapIndexBufferView;
using omm::CpuSourceOmmGeometryView;
using omm::CpuSourceBlasOmmView;
using omm::OwnedOpacityMicromapArrayData;
using omm::OwnedOpacityMicromapIndexData;
using omm::ClippedTetOrdinaryGeometryPart;
using omm::ClippedTetOmmGeometryPart;
using omm::ClippedTetOpacityMicromapData;
using omm::isOpacityMicromapSpecialIndex;
using omm::isOrdinaryBlasOpacityMicromapSpecialIndex;
using omm::opacityMicromapFormatName;
using omm::opacityMicromapIndexFormatName;
using omm::makeCpuOpacityMicromapArrayView;
using omm::chooseOpacityMicromapIndexFormat;
using omm::packOpacityMicromapIndices;
using omm::packOpacityMicromapGeometryIndices;
} // namespace TetCageAPI

namespace TetCageAPI
{
namespace omm
{
namespace detail
{
using TetCageAPI::detail::core::Vec3;
using TetCageAPI::detail::core::dot;
using TetCageAPI::detail::core::parallelForRanges;

using TetCageAPI::detail::core::normalizeSourceBarycentric;

// -----------------------------------------------------------------------------
// OMM validation, indexing, conservative classification, rebaking, and packing
// -----------------------------------------------------------------------------

static OpacityMicromapFormat opacityMicromapDescriptorFormat(
    const CpuOpacityMicromapDesc& desc)
{
    switch (desc.format)
    {
    case OpacityMicromapFormat::OC1_2State:
    case OpacityMicromapFormat::OC1_4State:
        return desc.format;
    default:
        throw std::runtime_error("Opacity micromap descriptor has an unknown format");
    }
}

// Validates OMM rebake policies and supported subdivision limits.
static void validateOpacityMicromapClipOptions(
    const OpacityMicromapClipOptions& options)
{
    switch (options.subdivisionPolicy)
    {
    case OpacityMicromapSubdivisionPolicy::PreserveSourceLevel:
    case OpacityMicromapSubdivisionPolicy::PreserveSourceDensity:
    case OpacityMicromapSubdivisionPolicy::FixedLevel:
        break;
    default:
        throw std::runtime_error("OpacityMicromapClipOptions::subdivisionPolicy is invalid");
    }
    switch (options.mixedStatePolicy)
    {
    case OpacityMicromapMixedStatePolicy::UnknownTransparent:
    case OpacityMicromapMixedStatePolicy::UnknownOpaque:
        break;
    default:
        throw std::runtime_error("OpacityMicromapClipOptions::mixedStatePolicy is invalid");
    }
    if (options.fixedSubdivisionLevel < 0 || options.fixedSubdivisionLevel > 12)
        throw std::runtime_error("Opacity micromap fixed subdivision level must be in [0,12]");
    if (options.maximumSubdivisionLevel < 0 || options.maximumSubdivisionLevel > 12)
        throw std::runtime_error("Opacity micromap maximum subdivision level must be in [0,12]");
}

// Returns 4^level, the number of microtriangles in one OMM descriptor.
static std::uint64_t opacityMicromapMicrotriangleCount(
    std::uint32_t subdivisionLevel)
{
    if (subdivisionLevel > 12u)
        throw std::runtime_error("Opacity micromap subdivision level must be in [0,12]");
    return std::uint64_t(1) << (2u * subdivisionLevel);
}

// Returns the packed byte count for one descriptor's format and subdivision level.
static std::size_t opacityMicromapEncodedByteCount(
    std::uint32_t subdivisionLevel,
    OpacityMicromapFormat format)
{
    const std::uint64_t count = opacityMicromapMicrotriangleCount(subdivisionLevel);
    std::uint64_t bits = 0u;
    if (format == OpacityMicromapFormat::OC1_2State) bits = 1u;
    else if (format == OpacityMicromapFormat::OC1_4State) bits = 2u;
    else throw std::runtime_error("Opacity micromap format is invalid");
    const std::uint64_t byteCount = (count * bits + 7u) / 8u;
    if (byteCount > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max()))
        throw std::runtime_error("Opacity micromap encoded byte count exceeds size_t");
    return static_cast<std::size_t>(byteCount);
}

// Reads one possibly-strided OMM record without assuming natural alignment.
template <class RecordT>
static RecordT readStridedOpacityMicromapRecord(
    const void* records,
    std::size_t recordCount,
    std::size_t strideBytes,
    std::size_t index,
    const char* recordName)
{
    if (!records || index >= recordCount)
        throw std::runtime_error(std::string("Opacity micromap ") + recordName + " read is out of range");

    const std::size_t stride = strideBytes == 0u ? sizeof(RecordT) : strideBytes;
    if (stride < sizeof(RecordT))
        throw std::runtime_error(std::string("Opacity micromap ") + recordName + " stride is too small");
    if (index > std::numeric_limits<std::size_t>::max() / stride)
        throw std::runtime_error(std::string("Opacity micromap ") + recordName + " offset overflows size_t");

    RecordT record{};
    const std::uint8_t* bytes = reinterpret_cast<const std::uint8_t*>(records);
    std::memcpy(&record, bytes + index * stride, sizeof(record));
    return record;
}

// Reads one CPU OMM descriptor from a non-owning array view.
static CpuOpacityMicromapDesc readCpuOpacityMicromapDesc(
    const CpuOpacityMicromapArrayView& view,
    std::size_t index)
{
    return readStridedOpacityMicromapRecord<CpuOpacityMicromapDesc>(
        view.descs,
        view.descCount,
        view.descStrideBytes,
        index,
        "descriptor");
}

// Reads one CPU OMM histogram entry from a non-owning array view.
static CpuOpacityMicromapHistogramEntry readCpuOpacityMicromapHistogramEntry(
    const CpuOpacityMicromapArrayView& view,
    std::size_t index)
{
    return readStridedOpacityMicromapRecord<CpuOpacityMicromapHistogramEntry>(
        view.histogram,
        view.histogramCount,
        view.histogramStrideBytes,
        index,
        "histogram");
}

// Decodes an explicit OMM index, including the reserved negative special values.
static std::int64_t decodeCpuOpacityMicromapIndex(
    const CpuOpacityMicromapIndexBufferView& view,
    std::size_t index)
{
    std::size_t width = 0u;
    std::uint64_t modulus = 0u;
    std::uint64_t firstSpecial = 0u;
    switch (view.format)
    {
    case OpacityMicromapIndexFormat::UInt8:
        width = 1u; modulus = std::uint64_t(1) << 8u; firstSpecial = 251u; break;
    case OpacityMicromapIndexFormat::UInt16:
        width = 2u; modulus = std::uint64_t(1) << 16u; firstSpecial = 65531u; break;
    case OpacityMicromapIndexFormat::UInt32:
        width = 4u; modulus = std::uint64_t(1) << 32u; firstSpecial = 0xfffffffbu; break;
    case OpacityMicromapIndexFormat::None:
    default:
        throw std::runtime_error("Explicit OMM index decode requires UInt8, UInt16, or UInt32");
    }
    if (!view.data || index >= view.count)
        throw std::runtime_error("Opacity micromap index read is out of range");
    const std::size_t stride = view.strideBytes == 0u ? width : view.strideBytes;
    if (stride < width)
        throw std::runtime_error("Opacity micromap index stride is smaller than its format width");
    if (index > std::numeric_limits<std::size_t>::max() / stride)
        throw std::runtime_error("Opacity micromap index offset overflows size_t");
    const std::uint8_t* source = reinterpret_cast<const std::uint8_t*>(view.data) + index * stride;
    std::uint64_t encoded = 0u;
    for (std::size_t byte = 0; byte < width; ++byte)
        encoded |= static_cast<std::uint64_t>(source[byte]) << (8u * byte);
    if (encoded >= firstSpecial)
        return static_cast<std::int64_t>(encoded) - static_cast<std::int64_t>(modulus);
    return static_cast<std::int64_t>(encoded);
}

// Reads one logical microtriangle state from the packed source payload.
static OpacityMicromapState readOpacityMicromapState(
    const std::uint8_t* encodedData,
    std::size_t encodedDataSize,
    const CpuOpacityMicromapDesc& desc,
    std::uint64_t microtriangleIndex)
{
    const OpacityMicromapFormat format = opacityMicromapDescriptorFormat(desc);
    const std::uint64_t count = opacityMicromapMicrotriangleCount(desc.subdivisionLevel);
    if (microtriangleIndex >= count)
        throw std::runtime_error("Opacity micromap state index is out of range");
    const std::uint32_t bits = format == OpacityMicromapFormat::OC1_2State ? 1u : 2u;
    const std::uint64_t bitOffset = microtriangleIndex * bits;
    const std::uint64_t relativeByte = bitOffset >> 3u;
    const std::uint64_t absoluteByte = static_cast<std::uint64_t>(desc.byteOffset) + relativeByte;
    if (!encodedData || absoluteByte >= encodedDataSize)
        throw std::runtime_error("Opacity micromap state read exceeds encoded data");
    const std::uint32_t shift = static_cast<std::uint32_t>(bitOffset & 7u);
    const std::uint32_t mask = (1u << bits) - 1u;
    const std::uint32_t value =
        (static_cast<std::uint32_t>(encodedData[static_cast<std::size_t>(absoluteByte)]) >> shift) & mask;
    return static_cast<OpacityMicromapState>(value);
}

// Maps a uniform logical state to the corresponding negative OMM special index.
static std::int32_t opacityMicromapSpecialIndexForState(
    OpacityMicromapState state)
{
    switch (state)
    {
    case OpacityMicromapState::Transparent:
        return static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyTransparent);
    case OpacityMicromapState::Opaque:
        return static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyOpaque);
    case OpacityMicromapState::UnknownTransparent:
        return static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyUnknownTransparent);
    case OpacityMicromapState::UnknownOpaque:
        return static_cast<std::int32_t>(OpacityMicromapSpecialIndex::FullyUnknownOpaque);
    }
    throw std::runtime_error("Opacity micromap state is invalid");
}

// Validated source OMM array with copied descriptors and cached uniform-state detection.
struct ResolvedOpacityMicromapArray
{
    const std::uint8_t* encodedData = nullptr;
    std::size_t encodedDataSize = 0;
    std::vector<CpuOpacityMicromapDesc> descs;
    std::vector<std::int32_t> uniformSpecialValues;
};

// Resolved OMM assignment for one original source triangle.
struct ResolvedSourceTriangleOpacity
{
    bool assignedExplicitly = false;
    bool usesOpacityMicromap = false;
    std::uint32_t sourceGeometryID = 0;
    bool fallbackGeometryOpaque = false;
    std::uint32_t arrayID = 0;
    std::int64_t ommIndexOrSpecial =
        static_cast<std::int64_t>(OpacityMicromapSpecialIndex::FullyOpaque);
};

// Canonical source-triangle OMM table shared by both clipping workflows.
struct ResolvedOpacityMicromapInput
{
    bool enabled = false;
    std::vector<ResolvedSourceTriangleOpacity> sourceTriangles;
    std::vector<ResolvedOpacityMicromapArray> arrays;
};

// Validates one source OMM array and materializes its strided descriptor records.
static ResolvedOpacityMicromapArray resolveOpacityMicromapArray(
    const CpuOpacityMicromapArrayView& view)
{
    if (view.encodedDataSize > 0u && !view.encodedData)
        throw std::runtime_error("Opacity micromap encodedData is null while encodedDataSize is nonzero");
    if (view.descCount > 0u && !view.descs)
        throw std::runtime_error("Opacity micromap descriptors are null while descCount is nonzero");
    if (view.histogramCount > 0u && !view.histogram)
        throw std::runtime_error("Opacity micromap histogram is null while histogramCount is nonzero");

    ResolvedOpacityMicromapArray out;
    out.encodedData = view.encodedData;
    out.encodedDataSize = view.encodedDataSize;
    out.descs.reserve(view.descCount);
    out.uniformSpecialValues.reserve(view.descCount);

    std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint64_t> expectedHistogram;
    for (std::size_t i = 0; i < view.descCount; ++i)
    {
        const CpuOpacityMicromapDesc desc = readCpuOpacityMicromapDesc(view, i);
        if (desc.subdivisionLevel > 12u)
            throw std::runtime_error("Opacity micromap descriptor subdivision level must be in [0,12]");
        const OpacityMicromapFormat format = opacityMicromapDescriptorFormat(desc);
        const std::size_t byteCount = opacityMicromapEncodedByteCount(desc.subdivisionLevel, format);
        const std::uint64_t end = static_cast<std::uint64_t>(desc.byteOffset) + byteCount;
        if (byteCount > 0u && !view.encodedData)
            throw std::runtime_error("Opacity micromap encoded data is null for a nonempty descriptor");
        if (end > view.encodedDataSize)
            throw std::runtime_error("Opacity micromap descriptor range exceeds encodedDataSize");

        out.descs.push_back(desc);
        expectedHistogram[{ desc.subdivisionLevel, static_cast<std::uint32_t>(format) }] += 1u;

        const std::uint64_t stateCount = opacityMicromapMicrotriangleCount(desc.subdivisionLevel);
        const OpacityMicromapState first = readOpacityMicromapState(
            view.encodedData, view.encodedDataSize, desc, 0u);
        bool uniform = true;
        for (std::uint64_t stateIndex = 1u; stateIndex < stateCount; ++stateIndex)
        {
            if (readOpacityMicromapState(
                    view.encodedData, view.encodedDataSize, desc, stateIndex) != first)
            {
                uniform = false;
                break;
            }
        }
        out.uniformSpecialValues.push_back(
            uniform
                ? opacityMicromapSpecialIndexForState(first)
                : std::numeric_limits<std::int32_t>::min());
    }

    std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint64_t> actualHistogram;
    for (std::size_t i = 0; i < view.histogramCount; ++i)
    {
        const CpuOpacityMicromapHistogramEntry entry =
            readCpuOpacityMicromapHistogramEntry(view, i);
        if (entry.subdivisionLevel > 12u)
            throw std::runtime_error("Opacity micromap histogram subdivision level must be in [0,12]");
        if (entry.format != OpacityMicromapFormat::OC1_2State &&
            entry.format != OpacityMicromapFormat::OC1_4State)
        {
            throw std::runtime_error("Opacity micromap histogram format is invalid");
        }
        const auto key = std::make_pair(
            entry.subdivisionLevel,
            static_cast<std::uint32_t>(entry.format));
        actualHistogram[key] += static_cast<std::uint64_t>(entry.count);
    }
    if (view.histogramCount > 0u && actualHistogram != expectedHistogram)
        throw std::runtime_error("Opacity micromap histogram does not exactly match supplied descriptors");

    return out;
}

// Resolves geometry-local OMM references into one original-triangle-domain table.
static ResolvedOpacityMicromapInput resolveOpacityMicromapInput(
    const CpuSourceBlasOmmView& input,
    std::size_t sourceTriangleCount)
{
    ResolvedOpacityMicromapInput resolved;
    resolved.enabled = !input.empty();
    resolved.sourceTriangles.resize(sourceTriangleCount);
    for (ResolvedSourceTriangleOpacity& assignment : resolved.sourceTriangles)
    {
        assignment.sourceGeometryID = input.defaultSourceGeometryID;
        assignment.fallbackGeometryOpaque = input.defaultGeometryOpaque;
    }
    if (!resolved.enabled)
        return resolved;
    if (!input.geometries)
        throw std::runtime_error("Source OMM geometry pointer is null while geometryCount is nonzero");

    std::unordered_map<const CpuOpacityMicromapArrayView*, std::uint32_t> arrayIDs;
    auto resolveArray = [&](const CpuOpacityMicromapArrayView* view) -> std::uint32_t
    {
        if (!view)
            throw std::runtime_error("A regular source OMM reference requires a non-null OMM array view");
        auto found = arrayIDs.find(view);
        if (found != arrayIDs.end()) return found->second;
        if (resolved.arrays.size() >= static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
            throw std::runtime_error("Too many distinct source OMM arrays");
        const std::uint32_t id = static_cast<std::uint32_t>(resolved.arrays.size());
        resolved.arrays.push_back(resolveOpacityMicromapArray(*view));
        arrayIDs.emplace(view, id);
        return id;
    };

    for (std::size_t geometryIndex = 0; geometryIndex < input.geometryCount; ++geometryIndex)
    {
        const CpuSourceOmmGeometryView& geometry = input.geometries[geometryIndex];
        if (geometry.sourceTriangleCount > 0u && !geometry.sourceTriangleIDs)
            throw std::runtime_error("Source OMM geometry triangle IDs are null while count is nonzero");

        const CpuOpacityMicromapIndexBufferView& indexView = geometry.triangleOmmIndices;
        if (!geometry.usesOpacityMicromaps)
        {
            if (indexView.format != OpacityMicromapIndexFormat::None ||
                indexView.data != nullptr || indexView.count != 0u ||
                indexView.strideBytes != 0u ||
                geometry.opacityMicromapBaseLocation != 0u ||
                geometry.opacityMicromapArray != nullptr)
            {
                throw std::runtime_error(
                    "Ordinary source geometry must not provide OMM indices, base location, or an OMM array");
            }
        }
        else
        {
            if (indexView.format == OpacityMicromapIndexFormat::None)
            {
                if (indexView.data || indexView.count != 0u || indexView.strideBytes != 0u)
                    throw std::runtime_error("Implicit source OMM indexing must not provide explicit index bytes");
            }
            else
            {
                if (indexView.format != OpacityMicromapIndexFormat::UInt8 &&
                    indexView.format != OpacityMicromapIndexFormat::UInt16 &&
                    indexView.format != OpacityMicromapIndexFormat::UInt32)
                {
                    throw std::runtime_error("Source OMM index format is invalid");
                }
                if (indexView.count != geometry.sourceTriangleCount)
                    throw std::runtime_error("Explicit source OMM index count must match geometry triangle count");
                if (indexView.count > 0u && !indexView.data)
                    throw std::runtime_error("Explicit source OMM index data is null");
                const std::size_t width = static_cast<std::size_t>(indexView.format);
                if (indexView.strideBytes != 0u && indexView.strideBytes < width)
                    throw std::runtime_error("Explicit source OMM index stride is too small");
            }
        }

        for (std::size_t localTriangle = 0; localTriangle < geometry.sourceTriangleCount; ++localTriangle)
        {
            const std::uint32_t sourceTriangleID = geometry.sourceTriangleIDs[localTriangle];
            if (static_cast<std::size_t>(sourceTriangleID) >= sourceTriangleCount)
                throw std::runtime_error("Source OMM geometry triangle ID is outside the source mesh");
            ResolvedSourceTriangleOpacity& assignment =
                resolved.sourceTriangles[static_cast<std::size_t>(sourceTriangleID)];
            if (assignment.assignedExplicitly)
                throw std::runtime_error("A source triangle is assigned to more than one OMM geometry view");
            assignment.assignedExplicitly = true;
            assignment.sourceGeometryID = geometry.sourceGeometryID;
            assignment.fallbackGeometryOpaque = geometry.fallbackGeometryOpaque;
            assignment.usesOpacityMicromap = geometry.usesOpacityMicromaps;
            if (!geometry.usesOpacityMicromaps)
                continue;

            std::int64_t reference = 0;
            if (indexView.format == OpacityMicromapIndexFormat::None)
            {
                const std::uint64_t implicit = static_cast<std::uint64_t>(localTriangle) +
                    static_cast<std::uint64_t>(geometry.opacityMicromapBaseLocation);
                if (implicit > static_cast<std::uint64_t>(
                        std::numeric_limits<std::uint32_t>::max()))
                    throw std::runtime_error("Implicit source OMM index plus base location exceeds UInt32");
                reference = static_cast<std::int64_t>(implicit);
            }
            else
            {
                reference = decodeCpuOpacityMicromapIndex(indexView, localTriangle);
                if (reference >= 0)
                {
                    const std::uint64_t shifted = static_cast<std::uint64_t>(reference) +
                        static_cast<std::uint64_t>(geometry.opacityMicromapBaseLocation);
                    if (shifted > 0xfffffffau)
                        throw std::runtime_error("Source OMM index plus base location collides with special encodings");
                    reference = static_cast<std::int64_t>(shifted);
                }
            }

            if (reference < 0)
            {
                if (reference == static_cast<std::int64_t>(OpacityMicromapSpecialIndex::ClusterSkip))
                    throw std::runtime_error("ClusterSkip (-5) is not legal for ordinary clipped mini-mesh geometry");
                if (!isOrdinaryBlasOpacityMicromapSpecialIndex(
                        static_cast<std::int32_t>(reference)))
                {
                    throw std::runtime_error("Source OMM special index must be one of -1 through -4");
                }
                assignment.ommIndexOrSpecial = reference;
                continue;
            }

            const std::uint32_t arrayID = resolveArray(geometry.opacityMicromapArray);
            const ResolvedOpacityMicromapArray& array = resolved.arrays[arrayID];
            if (static_cast<std::uint64_t>(reference) >= array.descs.size())
                throw std::runtime_error("Source OMM reference is outside the supplied descriptor array");
            assignment.arrayID = arrayID;
            const std::int32_t uniform =
                array.uniformSpecialValues[static_cast<std::size_t>(reference)];
            assignment.ommIndexOrSpecial =
                uniform == std::numeric_limits<std::int32_t>::min()
                    ? reference
                    : static_cast<std::int64_t>(uniform);
        }
    }
    return resolved;
}

// Minimal 2D coordinate used for microtriangle overlap in barycentric space.
struct OmmVec2
{
    double x = 0.0;
    double y = 0.0;

    OmmVec2() = default;
    OmmVec2(double xx, double yy) : x(xx), y(yy) {}
    OmmVec2 operator+(const OmmVec2& other) const { return { x + other.x, y + other.y }; }
    OmmVec2 operator-(const OmmVec2& other) const { return { x - other.x, y - other.y }; }
    OmmVec2 operator*(double scalar) const { return { x * scalar, y * scalar }; }
};

// Returns the signed 2D cross product used by OMM overlap tests.
static double ommCross(const OmmVec2& a, const OmmVec2& b)
{
    return a.x * b.y - a.y * b.x;
}

// Converts source triangle barycentrics to the OMM's two-coordinate domain.
static OmmVec2 sourceBarycentricToOmm2(const Vec3& barycentric)
{
    return OmmVec2(barycentric.y, barycentric.z);
}

// Maps one child-triangle OMM point back into the source triangle domain.
static OmmVec2 mapChildOmmPointToSource(
    const Vec3 childSourceBarycentrics[3],
    const OmmVec2& childPoint)
{
    const double w0 = 1.0 - childPoint.x - childPoint.y;
    const Vec3 source = normalizeSourceBarycentric(
        childSourceBarycentrics[0] * w0 +
        childSourceBarycentrics[1] * childPoint.x +
        childSourceBarycentrics[2] * childPoint.y);
    return sourceBarycentricToOmm2(source);
}

// Deinterleaves the even bits used by the standard OMM microtriangle indexing map.
static std::uint32_t ommExtractEvenBits(std::uint32_t value)
{
    value &= 0x55555555u;
    value = (value | (value >> 1u)) & 0x33333333u;
    value = (value | (value >> 2u)) & 0x0f0f0f0fu;
    value = (value | (value >> 4u)) & 0x00ff00ffu;
    value = (value | (value >> 8u)) & 0x0000ffffu;
    return value;
}

// Computes the prefix-XOR transform used by OMM microtriangle decoding.
static std::uint32_t ommPrefixXor(std::uint32_t value)
{
    value ^= value >> 1u;
    value ^= value >> 2u;
    value ^= value >> 4u;
    value ^= value >> 8u;
    return value;
}

// Decodes one OMM microtriangle index to its three barycentric-domain corners [DirectXRaytracingSpec].
static void opacityMicromapMicrotriangleCoordinates(
    std::uint32_t index,
    std::uint32_t subdivisionLevel,
    OmmVec2 outTriangle[3])
{
    const std::uint64_t count = opacityMicromapMicrotriangleCount(subdivisionLevel);
    if (static_cast<std::uint64_t>(index) >= count)
        throw std::runtime_error("Opacity micromap microtriangle coordinate index is out of range");
    if (subdivisionLevel == 0u)
    {
        outTriangle[0] = OmmVec2(0.0, 0.0);
        outTriangle[1] = OmmVec2(1.0, 0.0);
        outTriangle[2] = OmmVec2(0.0, 1.0);
        return;
    }

    const std::uint32_t mask = (std::uint32_t(1) << subdivisionLevel) - 1u;
    const std::uint32_t b0 = ommExtractEvenBits(index);
    const std::uint32_t b1 = ommExtractEvenBits(index >> 1u);
    const std::uint32_t fx = ommPrefixXor(b0);
    const std::uint32_t fy = ommPrefixXor(b0 & ~b1);
    const std::uint32_t t = fy ^ b1;
    std::uint32_t iu = ((fx & ~t) | (b0 & ~t) | (~b0 & ~fx & t)) & mask;
    std::uint32_t iv = (fy ^ b0) & mask;
    const std::uint32_t iw = ((~fx & ~t) | (b0 & ~t) | (~b0 & fx & t)) & mask;
    const bool upright = ((iu & 1u) ^ (iv & 1u) ^ (iw & 1u)) != 0u;
    if (!upright)
    {
        ++iu;
        ++iv;
    }
    const double scale = 1.0 / static_cast<double>(std::uint32_t(1) << subdivisionLevel);
    const double du = upright ? scale : -scale;
    const double dv = upright ? scale : -scale;
    const double u = static_cast<double>(iu) * scale;
    const double v = static_cast<double>(iv) * scale;
    outTriangle[0] = OmmVec2(u, v);
    outTriangle[1] = OmmVec2(u + du, v);
    outTriangle[2] = OmmVec2(u, v + dv);
}

// Tests whether two 2D triangles overlap with positive area.
static bool positiveOmmTriangleOverlap(
    const OmmVec2 a[3],
    const OmmVec2 b[3])
{
    double aminX = a[0].x, amaxX = a[0].x, aminY = a[0].y, amaxY = a[0].y;
    double bminX = b[0].x, bmaxX = b[0].x, bminY = b[0].y, bmaxY = b[0].y;
    for (int i = 1; i < 3; ++i)
    {
        aminX = std::min(aminX, a[i].x); amaxX = std::max(amaxX, a[i].x);
        aminY = std::min(aminY, a[i].y); amaxY = std::max(amaxY, a[i].y);
        bminX = std::min(bminX, b[i].x); bmaxX = std::max(bmaxX, b[i].x);
        bminY = std::min(bminY, b[i].y); bmaxY = std::max(bmaxY, b[i].y);
    }
    const double coordinateEpsilon = 2.0e-15;
    if (amaxX < bminX - coordinateEpsilon || bmaxX < aminX - coordinateEpsilon ||
        amaxY < bminY - coordinateEpsilon || bmaxY < aminY - coordinateEpsilon)
        return false;

    std::array<OmmVec2, 8> input{};
    std::array<OmmVec2, 8> output{};
    std::size_t inputCount = 3u;
    input[0] = a[0]; input[1] = a[1]; input[2] = a[2];
    const double orientation = ommCross(b[1] - b[0], b[2] - b[0]);
    if (std::fabs(orientation) <= 1e-30) return false;
    const double orientationSign = orientation > 0.0 ? 1.0 : -1.0;

    for (int edge = 0; edge < 3; ++edge)
    {
        const OmmVec2 edgeStart = b[edge];
        const OmmVec2 edgeEnd = b[(edge + 1) % 3];
        const OmmVec2 edgeVector = edgeEnd - edgeStart;
        std::size_t outputCount = 0u;
        OmmVec2 previous = input[inputCount - 1u];
        double previousDistance = orientationSign * ommCross(edgeVector, previous - edgeStart);
        bool previousInside = previousDistance >= -coordinateEpsilon;
        for (std::size_t i = 0; i < inputCount; ++i)
        {
            const OmmVec2 current = input[i];
            const double currentDistance = orientationSign * ommCross(edgeVector, current - edgeStart);
            const bool currentInside = currentDistance >= -coordinateEpsilon;
            if (previousInside != currentInside)
            {
                const double denominator = previousDistance - currentDistance;
                if (std::fabs(denominator) > 1e-30)
                {
                    double t = previousDistance / denominator;
                    t = std::max(0.0, std::min(1.0, t));
                    output[outputCount++] = previous + (current - previous) * t;
                }
            }
            if (currentInside) output[outputCount++] = current;
            previous = current;
            previousDistance = currentDistance;
            previousInside = currentInside;
        }
        if (outputCount < 3u) return false;
        inputCount = outputCount;
        for (std::size_t i = 0; i < outputCount; ++i) input[i] = output[i];
    }

    double doubledArea = 0.0;
    for (std::size_t i = 0; i < inputCount; ++i)
        doubledArea += ommCross(input[i], input[(i + 1u) % inputCount]);
    return std::fabs(doubledArea) > 1e-24;
}

// Accumulates the opacity-state families touched by one destination microtriangle.
struct OmmStateAggregate
{
    bool transparent = false;
    bool opaque = false;
    bool unknownTransparent = false;
    bool unknownOpaque = false;

    void add(OpacityMicromapState state)
    {
        switch (state)
        {
        case OpacityMicromapState::Transparent: transparent = true; break;
        case OpacityMicromapState::Opaque: opaque = true; break;
        case OpacityMicromapState::UnknownTransparent: unknownTransparent = true; break;
        case OpacityMicromapState::UnknownOpaque: unknownOpaque = true; break;
        }
    }

    bool hasTransparentFamily() const { return transparent || unknownTransparent; }
    bool hasOpaqueFamily() const { return opaque || unknownOpaque; }
    bool irreduciblyMixed() const { return hasTransparentFamily() && hasOpaqueFamily(); }
};

// Traversal state for conservative source-leaf classification of one destination cell.
struct OmmClassificationContext
{
    const ResolvedOpacityMicromapArray* sourceArray = nullptr;
    const CpuOpacityMicromapDesc* sourceDesc = nullptr;
    OmmVec2 destinationTriangle[3];
    std::size_t maximumLeaves = 0u;
    std::size_t visitedLeaves = 0u;
    bool capExceeded = false;
    OmmStateAggregate aggregate;
};

// Traverses the source OMM hierarchy and accumulates every positively overlapping leaf.
static void traverseSourceOpacityMicromap(
    OmmClassificationContext& context,
    const std::array<OmmVec2, 3>& sourceNode,
    std::uint32_t remainingLevels,
    std::uint64_t firstLeaf,
    std::uint64_t leafSpan)
{
    if (context.capExceeded || context.aggregate.irreduciblyMixed()) return;
    if (!positiveOmmTriangleOverlap(context.destinationTriangle, sourceNode.data())) return;
    if (remainingLevels == 0u)
    {
        if (context.maximumLeaves != 0u && context.visitedLeaves >= context.maximumLeaves)
        {
            context.capExceeded = true;
            return;
        }
        ++context.visitedLeaves;
        context.aggregate.add(readOpacityMicromapState(
            context.sourceArray->encodedData,
            context.sourceArray->encodedDataSize,
            *context.sourceDesc,
            firstLeaf));
        return;
    }

    const OmmVec2& w = sourceNode[0];
    const OmmVec2& u = sourceNode[1];
    const OmmVec2& v = sourceNode[2];
    const OmmVec2 wu = (w + u) * 0.5;
    const OmmVec2 uv = (u + v) * 0.5;
    const OmmVec2 vw = (v + w) * 0.5;
    const std::array<std::array<OmmVec2, 3>, 4> children = {{
        {{ w, wu, vw }},
        {{ vw, uv, wu }},
        {{ wu, u, uv }},
        {{ uv, vw, v }}
    }};
    const std::uint64_t childSpan = leafSpan / 4u;
    for (std::uint64_t child = 0u; child < 4u; ++child)
    {
        traverseSourceOpacityMicromap(
            context,
            children[static_cast<std::size_t>(child)],
            remainingLevels - 1u,
            firstLeaf + child * childSpan,
            childSpan);
        if (context.capExceeded || context.aggregate.irreduciblyMixed()) break;
    }
}

// Classification result for one destination microtriangle, including cap fallback status.
struct ClassifiedOpacityMicrotriangle
{
    OpacityMicromapState state = OpacityMicromapState::UnknownOpaque;
    bool conservativeFallback = false;
};

// Chooses the configured conservative unknown state for mixed or capped classification.
static OpacityMicromapState configuredMixedOpacityState(
    const OpacityMicromapClipOptions& options)
{
    return options.mixedStatePolicy == OpacityMicromapMixedStatePolicy::UnknownTransparent
        ? OpacityMicromapState::UnknownTransparent
        : OpacityMicromapState::UnknownOpaque;
}

// Conservatively classifies one destination cell from all overlapping source OMM leaves.
static ClassifiedOpacityMicrotriangle classifyDestinationOpacityMicrotriangle(
    const ResolvedOpacityMicromapArray& sourceArray,
    const CpuOpacityMicromapDesc& sourceDesc,
    const Vec3 childSourceBarycentrics[3],
    std::uint32_t destinationIndex,
    std::uint32_t destinationLevel,
    const OpacityMicromapClipOptions& options)
{
    OmmVec2 local[3];
    opacityMicromapMicrotriangleCoordinates(destinationIndex, destinationLevel, local);
    OmmClassificationContext context;
    context.sourceArray = &sourceArray;
    context.sourceDesc = &sourceDesc;
    context.maximumLeaves = options.maximumSourceLeavesPerDestinationMicrotriangle;
    for (int corner = 0; corner < 3; ++corner)
        context.destinationTriangle[corner] = mapChildOmmPointToSource(
            childSourceBarycentrics,
            local[corner]);

    const double destinationArea = std::fabs(ommCross(
        context.destinationTriangle[1] - context.destinationTriangle[0],
        context.destinationTriangle[2] - context.destinationTriangle[0]));
    if (!std::isfinite(destinationArea) || destinationArea <= 1e-30)
        return { configuredMixedOpacityState(options), true };

    const std::array<OmmVec2, 3> root = {{
        OmmVec2(0.0, 0.0), OmmVec2(1.0, 0.0), OmmVec2(0.0, 1.0)
    }};
    const std::uint64_t sourceLeafCount =
        opacityMicromapMicrotriangleCount(sourceDesc.subdivisionLevel);
    traverseSourceOpacityMicromap(
        context,
        root,
        sourceDesc.subdivisionLevel,
        0u,
        sourceLeafCount);

    if (context.capExceeded ||
        (!context.aggregate.hasTransparentFamily() && !context.aggregate.hasOpaqueFamily()))
    {
        return { configuredMixedOpacityState(options), true };
    }
    if (context.aggregate.irreduciblyMixed())
        return { configuredMixedOpacityState(options), false };
    if (context.aggregate.hasTransparentFamily())
    {
        return {
            context.aggregate.unknownTransparent
                ? OpacityMicromapState::UnknownTransparent
                : OpacityMicromapState::Transparent,
            false
        };
    }
    return {
        context.aggregate.unknownOpaque
            ? OpacityMicromapState::UnknownOpaque
            : OpacityMicromapState::Opaque,
        false
    };
}

// Detects the unchanged source triangle, enabling a direct payload-copy fast path.
static bool isIdentitySourceBarycentricTriangle(const Vec3 sourceBarycentrics[3])
{
    const Vec3 expected[3] = {
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 1.0, 0.0),
        Vec3(0.0, 0.0, 1.0)
    };
    for (int i = 0; i < 3; ++i)
    {
        const Vec3 delta = sourceBarycentrics[i] - expected[i];
        if (dot(delta, delta) > 1.0e-24) return false;
    }
    return true;
}

// Restores canonical source-corner order after clipping leaves an identity triangle.
template <class PolygonT>
static bool canonicalizeIdentityClippedTriangle(
    PolygonT& clipped)
{
    if (clipped.size() != 3u) return false;
    const Vec3 expected[3] = {
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 1.0, 0.0),
        Vec3(0.0, 0.0, 1.0)
    };
    std::array<int, 3> sourceCornerForOutput = {{ -1, -1, -1 }};
    for (int output = 0; output < 3; ++output)
    {
        for (int source = 0; source < 3; ++source)
        {
            const Vec3 delta = clipped[static_cast<std::size_t>(output)].sourceBarycentric -
                expected[source];
            if (dot(delta, delta) <= 1.0e-24)
            {
                sourceCornerForOutput[static_cast<std::size_t>(output)] = source;
                break;
            }
        }
        if (sourceCornerForOutput[static_cast<std::size_t>(output)] < 0)
            return false;
    }
    if (sourceCornerForOutput[0] == sourceCornerForOutput[1] ||
        sourceCornerForOutput[0] == sourceCornerForOutput[2] ||
        sourceCornerForOutput[1] == sourceCornerForOutput[2])
    {
        return false;
    }
    for (int source = 0; source < 3; ++source)
    {
        int output = source;
        while (sourceCornerForOutput[static_cast<std::size_t>(output)] != source) ++output;
        if (output != source)
        {
            std::swap(clipped[static_cast<std::size_t>(source)], clipped[static_cast<std::size_t>(output)]);
            std::swap(sourceCornerForOutput[static_cast<std::size_t>(source)],
                sourceCornerForOutput[static_cast<std::size_t>(output)]);
        }
    }
    return true;
}

// Returns ceil(log2(value)) for positive linear-resolution estimates.
static int ceilLog2Positive(double value)
{
    if (!(value > 1.0)) return 0;
    int level = 0;
    double current = 1.0;
    while (current + 1.0e-12 < value && level < 30)
    {
        current *= 2.0;
        ++level;
    }
    return level;
}

// Chooses child OMM subdivision from the configured level or density policy.
static int chooseClippedOpacityMicromapSubdivisionLevel(
    const Vec3 childSourceBarycentrics[3],
    int sourceLevel,
    const OpacityMicromapClipOptions& options)
{
    int level = sourceLevel;
    if (options.subdivisionPolicy == OpacityMicromapSubdivisionPolicy::FixedLevel)
    {
        level = options.fixedSubdivisionLevel;
    }
    else if (options.subdivisionPolicy == OpacityMicromapSubdivisionPolicy::PreserveSourceDensity)
    {
        const OmmVec2 points[3] = {
            sourceBarycentricToOmm2(childSourceBarycentrics[0]),
            sourceBarycentricToOmm2(childSourceBarycentrics[1]),
            sourceBarycentricToOmm2(childSourceBarycentrics[2])
        };
        const double areaFraction = std::fabs(
            ommCross(points[1] - points[0], points[2] - points[0]));
        const double sourceLinearResolution =
            static_cast<double>(std::uint32_t(1) << sourceLevel);
        double maximumGridEdgeLength = 0.0;
        for (int edge = 0; edge < 3; ++edge)
        {
            const OmmVec2 delta = points[(edge + 1) % 3] - points[edge];
            const double gridMetric = std::max(
                std::fabs(delta.x),
                std::max(std::fabs(delta.y), std::fabs(delta.x + delta.y)));
            maximumGridEdgeLength = std::max(
                maximumGridEdgeLength,
                gridMetric * sourceLinearResolution);
        }
        const double areaMicrotriangleTarget = areaFraction *
            static_cast<double>(opacityMicromapMicrotriangleCount(
                static_cast<std::uint32_t>(sourceLevel)));
        const int areaLevel = ceilLog2Positive(
            std::sqrt(std::max(1.0, areaMicrotriangleTarget)));
        const int linearLevel = ceilLog2Positive(
            std::max(1.0, maximumGridEdgeLength));
        level = std::max(areaLevel, linearLevel);
    }

    const long long biasedLevel = static_cast<long long>(level) +
        static_cast<long long>(options.subdivisionLevelBias);
    const long long clampedLevel = std::max<long long>(
        0,
        std::min<long long>(options.maximumSubdivisionLevel, biasedLevel));
    return static_cast<int>(clampedLevel);
}

// Writes one logical OMM state into a packed one- or two-bit payload.
static void writeOpacityMicromapState(
    std::vector<std::uint8_t>& encodedData,
    OpacityMicromapFormat format,
    std::uint32_t microtriangleIndex,
    OpacityMicromapState state)
{
    const std::uint32_t bits =
        format == OpacityMicromapFormat::OC1_2State ? 1u :
        format == OpacityMicromapFormat::OC1_4State ? 2u : 0u;
    if (bits == 0u)
        throw std::runtime_error("Opacity micromap state write uses an invalid format");
    const std::uint32_t value = static_cast<std::uint32_t>(state);
    if (format == OpacityMicromapFormat::OC1_2State && value > 1u)
        throw std::runtime_error("Unknown state cannot be encoded in an OC1 2-state micromap");
    const std::uint64_t bitOffset = static_cast<std::uint64_t>(microtriangleIndex) * bits;
    const std::size_t byteOffset = static_cast<std::size_t>(bitOffset >> 3u);
    const std::uint32_t shift = static_cast<std::uint32_t>(bitOffset & 7u);
    if (byteOffset >= encodedData.size())
        throw std::runtime_error("Opacity micromap state write exceeds encoded data");
    const std::uint32_t mask = ((1u << bits) - 1u) << shift;
    encodedData[byteOffset] = static_cast<std::uint8_t>(
        (static_cast<std::uint32_t>(encodedData[byteOffset]) & ~mask) |
        ((value << shift) & mask));
}

// Clears unused bits in the final byte so semantic hashes remain canonical.
static void canonicalizeOpacityMicromapPaddingBits(
    std::vector<std::uint8_t>& bytes,
    std::uint32_t subdivisionLevel,
    OpacityMicromapFormat format)
{
    if (bytes.empty()) return;
    const std::uint64_t bitsPerState =
        format == OpacityMicromapFormat::OC1_2State ? 1u : 2u;
    const std::uint64_t usedBits =
        opacityMicromapMicrotriangleCount(subdivisionLevel) * bitsPerState;
    const std::uint32_t remainder = static_cast<std::uint32_t>(usedBits & 7u);
    if (remainder != 0u)
        bytes.back() &= static_cast<std::uint8_t>((1u << remainder) - 1u);
}

// Temporary rebaked child OMM before special-state folding and local deduplication.
struct GeneratedOpacityMicromap
{
    bool special = false;
    std::int32_t specialValue = static_cast<std::int32_t>(
        OpacityMicromapSpecialIndex::FullyUnknownOpaque);
    OpacityMicromapFormat format = OpacityMicromapFormat::OC1_2State;
    std::uint16_t subdivisionLevel = 0;
    std::vector<std::uint8_t> encodedBytes;
    // Reference view used by the shared OMM helpers; storage is owned by encodedBytes.
    std::vector<std::uint8_t>& encodedData;
    std::size_t unknownMicrotriangleCount = 0u;

    GeneratedOpacityMicromap() : encodedData(encodedBytes) {}
    GeneratedOpacityMicromap(const GeneratedOpacityMicromap& other)
        : special(other.special), specialValue(other.specialValue),
          format(other.format), subdivisionLevel(other.subdivisionLevel),
          encodedBytes(other.encodedBytes), encodedData(encodedBytes),
          unknownMicrotriangleCount(other.unknownMicrotriangleCount),
          conservativeFallbackMicrotriangleCount(other.conservativeFallbackMicrotriangleCount),
          promotedToFourState(other.promotedToFourState) {}
    GeneratedOpacityMicromap(GeneratedOpacityMicromap&& other) noexcept
        : special(other.special), specialValue(other.specialValue),
          format(other.format), subdivisionLevel(other.subdivisionLevel),
          encodedBytes(std::move(other.encodedBytes)), encodedData(encodedBytes),
          unknownMicrotriangleCount(other.unknownMicrotriangleCount),
          conservativeFallbackMicrotriangleCount(other.conservativeFallbackMicrotriangleCount),
          promotedToFourState(other.promotedToFourState) {}
    GeneratedOpacityMicromap& operator=(const GeneratedOpacityMicromap& other)
    {
        if (this != &other)
        {
            special = other.special; specialValue = other.specialValue;
            format = other.format; subdivisionLevel = other.subdivisionLevel;
            encodedBytes = other.encodedBytes;
            unknownMicrotriangleCount = other.unknownMicrotriangleCount;
            conservativeFallbackMicrotriangleCount = other.conservativeFallbackMicrotriangleCount;
            promotedToFourState = other.promotedToFourState;
        }
        return *this;
    }
    GeneratedOpacityMicromap& operator=(GeneratedOpacityMicromap&& other) noexcept
    {
        if (this != &other)
        {
            special = other.special; specialValue = other.specialValue;
            format = other.format; subdivisionLevel = other.subdivisionLevel;
            encodedBytes = std::move(other.encodedBytes);
            unknownMicrotriangleCount = other.unknownMicrotriangleCount;
            conservativeFallbackMicrotriangleCount = other.conservativeFallbackMicrotriangleCount;
            promotedToFourState = other.promotedToFourState;
        }
        return *this;
    }
    std::size_t conservativeFallbackMicrotriangleCount = 0u;
    bool promotedToFourState = false;
};

// Rebakes one clipped child triangle in the source-triangle OMM domain.
static GeneratedOpacityMicromap rebakeClippedOpacityMicromap(
    const ResolvedOpacityMicromapArray& sourceArray,
    std::size_t sourceIndex,
    const Vec3 childSourceBarycentrics[3],
    const OpacityMicromapClipOptions& options,
    int threadCount = 1)
{
    if (sourceIndex >= sourceArray.descs.size())
        throw std::runtime_error("Internal source OMM index is out of range");
    const CpuOpacityMicromapDesc& sourceDesc = sourceArray.descs[sourceIndex];
    const OpacityMicromapFormat sourceFormat = opacityMicromapDescriptorFormat(sourceDesc);
    const int destinationLevel = chooseClippedOpacityMicromapSubdivisionLevel(
        childSourceBarycentrics,
        static_cast<int>(sourceDesc.subdivisionLevel),
        options);

    GeneratedOpacityMicromap generated;
    generated.subdivisionLevel = static_cast<std::uint16_t>(destinationLevel);
    if (isIdentitySourceBarycentricTriangle(childSourceBarycentrics) &&
        destinationLevel == static_cast<int>(sourceDesc.subdivisionLevel))
    {
        generated.format = sourceFormat;
        const std::size_t byteCount = opacityMicromapEncodedByteCount(
            sourceDesc.subdivisionLevel,
            sourceFormat);
        const std::size_t begin = static_cast<std::size_t>(sourceDesc.byteOffset);
        generated.encodedBytes.assign(
            sourceArray.encodedData + begin,
            sourceArray.encodedData + begin + byteCount);
        canonicalizeOpacityMicromapPaddingBits(
            generated.encodedBytes,
            sourceDesc.subdivisionLevel,
            sourceFormat);
        return generated;
    }

    const std::uint64_t count64 = opacityMicromapMicrotriangleCount(
        static_cast<std::uint32_t>(destinationLevel));
    if (count64 > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max()))
        throw std::runtime_error("Destination OMM classification count exceeds size_t");
    const std::size_t count = static_cast<std::size_t>(count64);
    std::vector<std::uint8_t> classifications(count, 0u);
    parallelForRanges(
        count,
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t i = begin; i < end; ++i)
            {
                const ClassifiedOpacityMicrotriangle classified =
                    classifyDestinationOpacityMicrotriangle(
                        sourceArray,
                        sourceDesc,
                        childSourceBarycentrics,
                        static_cast<std::uint32_t>(i),
                        static_cast<std::uint32_t>(destinationLevel),
                        options);
                classifications[i] = static_cast<std::uint8_t>(classified.state) |
                    (classified.conservativeFallback ? 4u : 0u);
            }
        });

    const OpacityMicromapState first = static_cast<OpacityMicromapState>(classifications[0] & 3u);
    bool uniform = true;
    bool containsUnknown = false;
    for (std::uint8_t classification : classifications)
    {
        const OpacityMicromapState state = static_cast<OpacityMicromapState>(classification & 3u);
        if (state != first) uniform = false;
        if (state == OpacityMicromapState::UnknownTransparent ||
            state == OpacityMicromapState::UnknownOpaque)
        {
            containsUnknown = true;
            ++generated.unknownMicrotriangleCount;
        }
        if ((classification & 4u) != 0u)
            ++generated.conservativeFallbackMicrotriangleCount;
    }
    if (uniform)
    {
        generated.special = true;
        generated.specialValue = opacityMicromapSpecialIndexForState(first);
        return generated;
    }

    generated.format = containsUnknown
        ? OpacityMicromapFormat::OC1_4State
        : OpacityMicromapFormat::OC1_2State;
    generated.promotedToFourState =
        sourceFormat == OpacityMicromapFormat::OC1_2State &&
        generated.format == OpacityMicromapFormat::OC1_4State;
    generated.encodedBytes.assign(
        opacityMicromapEncodedByteCount(
            generated.subdivisionLevel,
            generated.format),
        0u);
    for (std::size_t i = 0; i < classifications.size(); ++i)
    {
        writeOpacityMicromapState(
            generated.encodedBytes,
            generated.format,
            static_cast<std::uint32_t>(i),
            static_cast<OpacityMicromapState>(classifications[i] & 3u));
    }
    canonicalizeOpacityMicromapPaddingBits(
        generated.encodedBytes,
        generated.subdivisionLevel,
        generated.format);
    return generated;
}

// Handles both uniform special references and nonuniform child rebaking.
static GeneratedOpacityMicromap generateClippedTriangleOpacityMicromap(
    const ResolvedSourceTriangleOpacity& assignment,
    const ResolvedOpacityMicromapInput& resolvedInput,
    const Vec3 childSourceBarycentrics[3],
    const OpacityMicromapClipOptions& options,
    int threadCount)
{
    if (!assignment.usesOpacityMicromap)
        throw std::runtime_error("Internal OMM generation requested for ordinary source geometry");
    if (assignment.ommIndexOrSpecial < 0)
    {
        const std::int32_t special = static_cast<std::int32_t>(assignment.ommIndexOrSpecial);
        if (!isOrdinaryBlasOpacityMicromapSpecialIndex(special))
            throw std::runtime_error("Internal source OMM special value is invalid");
        GeneratedOpacityMicromap generated;
        generated.special = true;
        generated.specialValue = special;
        return generated;
    }
    if (assignment.arrayID >= resolvedInput.arrays.size())
        throw std::runtime_error("Internal source OMM array ID is out of range");
    return rebakeClippedOpacityMicromap(
        resolvedInput.arrays[assignment.arrayID],
        static_cast<std::size_t>(assignment.ommIndexOrSpecial),
        childSourceBarycentrics,
        options,
        threadCount);
}

// Estimates temporary classification storage for bounded parallel OMM batching.
static std::size_t estimateClippedTriangleOpacityMicromapWorkingSetBytes(
    const ResolvedSourceTriangleOpacity& assignment,
    const ResolvedOpacityMicromapInput& resolvedInput,
    const Vec3 childSourceBarycentrics[3],
    const OpacityMicromapClipOptions& options)
{
    if (!assignment.usesOpacityMicromap || assignment.ommIndexOrSpecial < 0)
        return 0u;
    if (assignment.arrayID >= resolvedInput.arrays.size())
        throw std::runtime_error("Internal source OMM array ID is out of range while estimating memory");
    const ResolvedOpacityMicromapArray& array = resolvedInput.arrays[assignment.arrayID];
    const std::size_t sourceIndex = static_cast<std::size_t>(assignment.ommIndexOrSpecial);
    if (sourceIndex >= array.descs.size())
        throw std::runtime_error("Internal source OMM index is out of range while estimating memory");
    const CpuOpacityMicromapDesc& desc = array.descs[sourceIndex];
    const int destinationLevel = chooseClippedOpacityMicromapSubdivisionLevel(
        childSourceBarycentrics,
        desc.subdivisionLevel,
        options);
    if (isIdentitySourceBarycentricTriangle(childSourceBarycentrics) &&
        static_cast<std::uint32_t>(destinationLevel) == desc.subdivisionLevel)
    {
        return opacityMicromapEncodedByteCount(
            desc.subdivisionLevel,
            opacityMicromapDescriptorFormat(desc));
    }
    const std::uint64_t count = opacityMicromapMicrotriangleCount(
        static_cast<std::uint32_t>(destinationLevel));
    const std::uint64_t total = count + (count * 2u + 7u) / 8u;
    return total > static_cast<std::uint64_t>(std::numeric_limits<std::size_t>::max())
        ? std::numeric_limits<std::size_t>::max()
        : static_cast<std::size_t>(total);
}

// Hashes a canonical generated OMM payload for local semantic deduplication.
static std::size_t hashGeneratedOpacityMicromap(
    const GeneratedOpacityMicromap& generated)
{
    std::uint64_t hash = 1469598103934665603ull;
    auto mix = [&](std::uint8_t value)
    {
        hash ^= value;
        hash *= 1099511628211ull;
    };
    mix(static_cast<std::uint8_t>(static_cast<std::uint32_t>(generated.format)));
    mix(static_cast<std::uint8_t>(generated.subdivisionLevel & 0xffu));
    mix(static_cast<std::uint8_t>((generated.subdivisionLevel >> 8u) & 0xffu));
    for (std::uint8_t byte : generated.encodedBytes) mix(byte);
    return static_cast<std::size_t>(hash);
}

// Deduplicates generated OMMs within one mini-mesh while preserving first occurrence order.
class MiniMeshOmmDeduplicator
{
public:
    std::pair<std::int32_t, bool> commit(
        const GeneratedOpacityMicromap& generated,
        OwnedOpacityMicromapArrayData& output)
    {
        if (generated.special)
            return { generated.specialValue, false };
        const std::size_t hash = hashGeneratedOpacityMicromap(generated);
        auto& candidates = m_hashBuckets[hash];
        for (std::size_t index : candidates)
        {
            const CpuOpacityMicromapDesc& desc = output.descs[index];
            if (desc.subdivisionLevel != generated.subdivisionLevel ||
                opacityMicromapDescriptorFormat(desc) != generated.format)
                continue;
            const std::size_t byteCount = opacityMicromapEncodedByteCount(
                desc.subdivisionLevel,
                generated.format);
            if (byteCount != generated.encodedBytes.size()) continue;
            const std::size_t offset = static_cast<std::size_t>(desc.byteOffset);
            if (offset + byteCount <= output.encodedData.size() &&
                std::equal(
                    generated.encodedBytes.begin(),
                    generated.encodedBytes.end(),
                    output.encodedData.begin() + static_cast<std::ptrdiff_t>(offset)))
            {
                return { static_cast<std::int32_t>(index), true };
            }
        }

        if (output.descs.size() > static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max()))
            throw std::runtime_error("Mini-mesh OMM array exceeds signed logical index capacity");
        if (output.encodedData.size() > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()) ||
            generated.encodedBytes.size() >
                static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()) - output.encodedData.size())
        {
            throw std::runtime_error("Mini-mesh OMM encoded array exceeds UInt32 descriptor offsets");
        }
        const std::size_t newIndex = output.descs.size();
        const std::uint32_t byteOffset = static_cast<std::uint32_t>(output.encodedData.size());
        output.descs.emplace_back(
            byteOffset,
            generated.subdivisionLevel,
            generated.format);
        output.encodedData.insert(
            output.encodedData.end(),
            generated.encodedBytes.begin(),
            generated.encodedBytes.end());
        candidates.push_back(newIndex);
        return { static_cast<std::int32_t>(newIndex), false };
    }

    // Rebuilds the exact descriptor histogram after local OMM deduplication.
    static void rebuildHistogram(OwnedOpacityMicromapArrayData& output)
    {
        std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> counts;
        for (const CpuOpacityMicromapDesc& desc : output.descs)
        {
            counts[{ desc.subdivisionLevel,
                static_cast<std::uint32_t>(opacityMicromapDescriptorFormat(desc)) }] += 1u;
        }
        output.histogram.clear();
        output.histogram.reserve(counts.size());
        for (const auto& item : counts)
        {
            CpuOpacityMicromapHistogramEntry entry;
            entry.count = item.second;
            entry.subdivisionLevel = item.first.first;
            entry.format = static_cast<OpacityMicromapFormat>(item.first.second);
            output.histogram.push_back(entry);
        }
    }

private:
    std::unordered_map<std::size_t, std::vector<std::size_t>> m_hashBuckets;
};


#if defined(TETCAGEAPI_ENABLE_SKINNED)
// Resolves source OMM input and optionally prints concise assignment statistics.
static ResolvedOpacityMicromapInput resolveOpacityMicromapInput(
    const CpuSourceBlasOmmView& input,
    std::size_t sourceTriangleCount,
    bool verbose)
{
    ResolvedOpacityMicromapInput resolved = resolveOpacityMicromapInput(
        input, sourceTriangleCount);
    if (verbose && resolved.enabled)
    {
        std::size_t ommTriangles = 0u;
        std::size_t specialTriangles = 0u;
        std::size_t ordinaryTriangles = 0u;
        for (const ResolvedSourceTriangleOpacity& triangle : resolved.sourceTriangles)
        {
            if (!triangle.usesOpacityMicromap)
            {
                ++ordinaryTriangles;
            }
            else
            {
                ++ommTriangles;
                if (triangle.ommIndexOrSpecial < 0) ++specialTriangles;
            }
        }
        std::cout << "Source opacity micromaps:\n"
                  << "  source geometries = " << input.geometryCount
                  << ", distinct arrays = " << resolved.arrays.size()
                  << ", OMM triangles = " << ommTriangles
                  << ", special-reference triangles = " << specialTriangles
                  << ", ordinary triangles = " << ordinaryTriangles << "\n";
    }
    return resolved;
}
#endif


} // namespace detail
} // namespace omm
} // namespace TetCageAPI
